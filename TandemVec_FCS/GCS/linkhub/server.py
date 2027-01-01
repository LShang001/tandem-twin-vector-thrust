# -*- coding: utf-8 -*-
"""LinkHub 服务：REST + WebSocket + 静态前端，功能按模块开关挂载。

@file    linkhub/server.py
@module  GCS/LinkHub（链路中枢）HTTP 服务
@brief   把 LinkCore 的能力按模块暴露成 REST/WS 接口并托管多页前端；
         串口、地址、端口都支持 auto（自动识别/自动避让）与运行时切换。
@details 输入：HTTP 请求、WS 连接；处理：调用 LinkCore 读写串口/UDP；
         输出：JSON 状态与遥测、10 Hz 快照与按需波形增量、静态页面。
@theory  N/A（服务封装）
@ref     linkhub/README.md、linkhub/modules.py、GCS/docs/GCS-扩展指南.md
@frame   N/A
@units   见各字段
@note    串口被本进程独占；GCS/匿名助手请走 UDP（udp:19001@127.0.0.1:19000）。
         配置存 %APPDATA%\\UniGNC\\linkhub\\config.json，下次启动自动沿用。
用法：
    py -3.12 -m linkhub.server --port auto --host 0.0.0.0 --http-port auto
    py -3.12 -m linkhub.server --profile relay-only      # 纯中转
    curl http://127.0.0.1:8092/api/status
"""
from __future__ import annotations

import argparse
import asyncio
import csv
import ipaddress
import json
import logging
import math
import os
import secrets
import shutil
import socket
import struct
import subprocess
import tempfile
import time
import threading
from pathlib import Path
import sys
from typing import Literal
from urllib.parse import urlsplit

from starlette.concurrency import run_in_threadpool

from fastapi import FastAPI, File, Request, UploadFile, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'server'))
import anocom  # noqa: E402
import params as pm  # noqa: E402

from . import __version__ as APP_VERSION  # noqa: E402
from .core import LinkCore, parse_unicast_targets  # noqa: E402
from .gcs_control import GcsLink  # noqa: E402
from . import discovery  # noqa: E402
from . import maps  # noqa: E402
from . import twin, mission, mission_plan  # noqa: E402
from . import modules as M  # noqa: E402
from . import plugins as PL  # noqa: E402
from . import mavlink_out as MAV  # noqa: E402
from .mavlink_input import PROTOCOLS
from .build_info import load_build_info

WEB_DIR = Path(__file__).resolve().parent / 'web'


def _app_data_dir() -> Path:
    """@brief 返回 LinkHub 用户可写数据目录。"""
    base = (os.environ.get('APPDATA') or os.environ.get('XDG_CONFIG_HOME')
            or str(Path.home() / '.config'))
    return Path(base) / 'UniGNC' / 'linkhub'


if getattr(sys, 'frozen', False) or os.getenv('LINKHUB_INSTALLED')=='1':
    OUTPUT_DIR = _app_data_dir() / 'output'
else:
    OUTPUT_DIR = Path(__file__).resolve().parents[1] / 'output'
OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
app = FastAPI(title='UniGNC LinkHub', version=APP_VERSION)
BUILD_INFO = load_build_info(APP_VERSION)
core: LinkCore | None = None
runtime: dict = {'http_port': 8092, 'host': '127.0.0.1', 'config': {}, 'server': None, 'access_mode': 'paired'}
LOOPBACK_HOSTS = ('127.0.0.1', '::1', 'localhost')
# Windows 下子进程不弹控制台窗口（Tauri 壳以无控制台方式拉起服务）
NO_WINDOW = 0x08000000 if sys.platform == 'win32' else 0


# ---------- 配置 ----------
_config_lock = threading.RLock()
_link_lock = threading.Lock()
# 任务/虚拟摇杆接口专用串行锁：不与参数扫描等慢操作的 _link_lock 互斥
_mission_api_lock = threading.RLock()
gcs_link = GcsLink()
from . import param_ops as PO  # noqa: E402
from . import param_ops as PO  # noqa: E402
from . import param_ops as PO  # noqa: E402


def _config_path() -> Path:
    return _app_data_dir() / 'config.json'


def load_config() -> dict:
    with _config_lock:
        try:
            cfg = json.loads(_config_path().read_text(encoding='utf-8'))
        except (OSError, ValueError):
            return {}
        return cfg if isinstance(cfg, dict) else {}


def update_config(changes: dict, *, section: str | None = None) -> dict | None:
    """@brief 序列化配置合并与落盘，写完整临时文件后再替换旧配置。"""
    with _config_lock:
        cfg = load_config()
        if section is None:
            cfg.update(changes)
        else:
            previous = cfg.get(section)
            cfg[section] = {**(previous if isinstance(previous, dict) else {}), **changes}
        path = _config_path()
        staged = None
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                             prefix='.config-', suffix='.tmp', delete=False) as output:
                staged = Path(output.name)
                json.dump(cfg, output, ensure_ascii=False, indent=2)
            staged.replace(path)
        except OSError as exc:
            logging.getLogger(__name__).warning('LinkHub 配置保存失败: %s', exc)
            return None
        finally:
            if staged is not None:
                try:
                    staged.unlink(missing_ok=True)
                except OSError as exc:
                    logging.getLogger(__name__).warning('LinkHub 临时配置清理失败: %s', exc)
        return cfg


# ---------- 请求模型 ----------
class RawReq(BaseModel):
    hex: str


class SendReq(BaseModel):
    func: int
    payload_hex: str = ''


class ParamSetReq(BaseModel):
    value: float
    is_float: bool | None = None


class ConnectReq(BaseModel):
    port: str
    baud: int = 921600
    protocol: Literal['anocom', 'mavlink'] | None = None


class ModulesReq(BaseModel):
    modules: list[str] | None = None
    profile: str | None = None


class DbgCmdReq(BaseModel):
    line: str


class RecordReq(BaseModel):
    file: str = ''


class RecordStartReq(RecordReq):
    format: Literal['csv', 'ulg', 'tlog'] | None = None


class ReplayControlReq(BaseModel):
    id: str
    position_ms: float | None = None
    speed: float | None = None
    paused: bool | None = None
    step: Literal[-1, 1] | None = None


class ReplayReq(BaseModel):
    file: str
    speed: float = 0.5


class CalibStepReq(BaseModel):
    id: str
    token: int | None = None
    values: list | None = None
    confirm: bool = False


# ---------- 工具 ----------
def _err(msg: str, code: int = 400) -> JSONResponse:
    return JSONResponse({'ok': False, 'error': msg}, status_code=code)


def _need(mod: str):
    """@brief 模块门禁：没开就 403，并告诉用户去哪里开"""
    if core is None:
        return _err('LinkHub 未初始化', 503)
    if mod not in (_display() if mod in ('monitor', 'record', 'alarm', 'analysis') else core).modules:
        info = M.MODULES.get(mod, {})
        return _err(f"模块「{info.get('name', mod)}」未启用（设置 → 功能模块里打开）", 403)
    return None


def _display():
    """HIL 会话只替换观测源，实板写入与权限判断绝不能使用虚拟上锁或模拟位置。"""
    return pilot.monitor or core


def _linked():
    """@brief 链路门禁"""
    if pilot.monitor or pilot.switching:
        return _err('HIL 监控期间禁止操作其他实机链路', 409)
    if core and core.mirror:
        return _err('当前使用同机只读镜像，实机操作请先完成串口交接',409)
    if core is None or not core.running:
        return _err('链路未连接（顶栏选串口后点连接）', 503)
    return None


# ---------- MAVLink 出口 ----------
# 模块开 → 起出口；模块关 → 停。GCS/QGC 连 udp:<本机IP>:14550 即可看到飞控。
mavout: MAV.MavlinkOut | None = None
_mav_lock = threading.Lock()      # 启停串行化：模块切换与 /api/mavlink/* 可能并发


def _mav_targets(raw) -> list:
    """解析配置里的固定发送目标 'ip:port,ip:port'"""
    out = []
    for item in str(raw or '').split(','):
        item = item.strip()
        if not item or ':' not in item:
            continue
        ip, _, port = item.rpartition(':')
        try:
            out.append((ip, int(port)))
        except ValueError:
            continue
    return out


def sync_mavlink() -> dict:
    """@brief 按模块开关与配置启停 MAVLink 出口（幂等）"""
    global mavout
    with _mav_lock:
        want = bool(core and 'mavlink' in core.modules)
        if want and (mavout is None or not mavout.running):
            cfg = load_config()
            port = int(cfg.get('mavlink_port') or 14550)
            try:
                mavout = MAV.MavlinkOut(core, port=port,
                                        extra_targets=_mav_targets(cfg.get('mavlink_targets')),
                                        native_uplink=cfg.get('mavlink_native_uplink') is True)
                mavout.start()
                if mavout.port != port:
                    update_config({'mavlink_port': mavout.port})
                print(f'MAVLink 出口已启动：udp 0.0.0.0:{mavout.port}', flush=True)
            except Exception as exc:
                mavout = None
                print(f'MAVLink 出口启动失败：{exc}', flush=True)
                return {'ok': False, 'error': str(exc)}
        elif not want and mavout is not None:
            mavout.stop()
            mavout = None
            print('MAVLink 出口已停止（模块关闭）', flush=True)
    return {'ok': True}


@app.get('/api/mavlink')
def api_mavlink():
    """@brief MAVLink 出口状态：端口、已学到的客户端、各消息发送计数"""
    st = mavout.status() if mavout else {
        'running': False, 'port': int(load_config().get('mavlink_port') or 14550),
        'clients': [], 'sent': {}, 'sent_age_s': {}, 'rx_pkts': 0,
        'tx_pkts': 0, 'tx_bytes': 0, 'home': None, 'error': '',
        'sysid': 1, 'compid': 1, 'rate_hz': 20, 'uptime_s': 0,
        'extra_targets': [], 'enabled': False, 'errors': [],
        'stale': True, 'link_age_ms': None}
    st['enabled'] = bool(core and 'mavlink' in core.modules)
    st['native'] = bool(core and core.protocol == 'mavlink')
    st['native_uplink'] = load_config().get('mavlink_native_uplink') is True
    st['udp_hint'] = f'udp:<本机IP>:{st["port"]}'
    # MAVLink 的 UDP 监听独立于 HTTP，即使桌面 HTTP 只开放回环也可列出候选 IP。
    st['lan_ips'] = [item['ip'] for item in discovery.local_ipv4s()] if st['running'] else []
    return {'ok': True, **st}


@app.post('/api/mavlink/config')
def api_mavlink_config(req: dict):
    """@brief 改 MAVLink 端口 / 固定发送目标，并重启出口"""
    global mavout
    upd = {}
    if req.get('port') is not None:
        upd['mavlink_port'] = int(req['port'])
    if req.get('targets') is not None:
        upd['mavlink_targets'] = str(req['targets'])
    if 'native_uplink' in req:
        if not isinstance(req['native_uplink'], bool):
            return _err('native_uplink 必须是布尔值')
        upd['mavlink_native_uplink'] = req['native_uplink']
    if update_config(upd) is None:
        return _err('MAVLink 配置保存失败', 500)
    if mavout is not None:
        mavout.stop()
        mavout = None
    r = sync_mavlink()
    return {'ok': r.get('ok', False), 'error': r.get('error', ''),
            'status': (mavout.status() if mavout else {'running': False})}


@app.post('/api/mavlink/restart')
def api_mavlink_restart():
    """@brief 重启出口（换网/客户端全掉时手动救一下）"""
    global mavout
    if mavout is not None:
        mavout.stop()
        mavout = None
    return {'ok': True, **sync_mavlink()}


def _param_value(frames, pid: int):
    for f in frames:
        p = f.payload
        if len(p) >= 3 and (p[0] | (p[1] << 8)) == pid:
            if len(p) >= 6:
                return struct.unpack('<f', p[2:6])[0]
            return p[2]
    return None


def _read_param(pid: int, timeout: float = 0.8):
    return PO.read_one(core, pid, timeout)


# ---------- 基础 ----------
@app.get('/api/status')
def api_status():
    if core is None:
        return _err('LinkHub 未初始化', 503)
    link = _display()
    st = link.status()
    st['version'] = APP_VERSION
    st['build'] = BUILD_INFO
    st['gateway'] = runtime.get('gateway', False)
    st['access_mode'] = runtime.get('access_mode', 'paired')
    st['urls'] = discovery.advertise_urls(runtime['http_port'], runtime['host'])
    st['record'] = link.record_state()
    st['replay'] = link.replay_state()
    return {'ok': True, **st}


@app.get('/api/telemetry')
def api_telemetry():
    """@brief 最新遥测快照；ages 为各功能码距最近有效帧的毫秒数"""
    stamp = time.time()
    active = _display()
    return {'ok': True, 'ts': stamp,
            'telemetry': active.telemetry() if active else {},
            'ages': active.ages(stamp) if active else {}}


@app.get('/api/packets')
def api_packets(watch: str = '[]'):
    link = _display()
    if not link or 'monitor' not in link.modules:
        return _err('监控模块未启用', 409)
    selected = {}
    try:
        if len(watch) > 4096:
            raise ValueError
        pairs = json.loads(watch)
        if not isinstance(pairs, list) or len(pairs) > 8:
            raise ValueError
        for pair in pairs:
            if not isinstance(pair, list) or len(pair) != 2 or not all(isinstance(x, str) for x in pair):
                raise ValueError
            selected.setdefault(pair[0], set()).add(pair[1])
    except (ValueError, RecursionError):
        return _err('波形选择无效，一次最多查看 8 个字段')
    return JSONResponse({'ok': True, **link.packet_snapshot(selected)}, headers={'Cache-Control':'no-store'})


@app.post('/api/packets/clear')
def api_clear_packets(body: dict):
    link = _display()
    if not link or not link.clear_packets(body.get('generation')):
        return _err('接收来源已切换，请刷新后重试', 409)
    return {'ok': True}


@app.get('/api/functions')
def api_functions():
    return {'ok': True, 'functions': _display().functions() if core else {}}


@app.get('/api/history')
def api_history(n: int = 600):
    """@brief 最近采样点（10Hz，最多 1200 点），供前端回填曲线"""
    if core is None:
        return {'ok': True, 'history': []}
    return {'ok': True, 'history': _display().history(max(1, min(n, 1200)))}


@app.get('/api/discover')
def api_discover(probe: bool = False, baud: int = 921600,
                 protocol: Literal['anocom', 'mavlink'] | None = None):
    """@brief 环境发现：串口候选（可选实测帧率）、本机地址、端口占用"""
    busy = {core.port} if (core and core.running) else set()
    if pilot_port := pilot.busy_port():
        busy.add(pilot_port)
    serials = discovery.list_serial_ports()
    if runtime.get('gateway'):
        ports = {d['port'] for d in pilot.devices('local')}
        serials = [x for x in serials if x['device'] in ports]
        probe = False  # 网关不主动探测或重开正在交接的串口
    if probe:
        for item in serials:
            if item['device'] in busy:
                item.update(ok=True, frames=-1, fps=-1, error='本进程正在使用')
                continue
            item.update(discovery.probe_port(item['device'], baud, protocol=protocol or serial_protocol(None, load_config())))
    ipv4 = discovery.local_ipv4s()
    ports = {}
    if core is not None:
        ports = {
            'local': core.udp_local, 'assistant': core.udp_assistant,
            'broadcast': core.udp_broadcast, 'cmd': core.udp_cmd,
        }
    return {
        'ok': True, 'serial': serials, 'ipv4': ipv4, 'ports': ports,
        'http_port': runtime['http_port'], 'config_path': str(_config_path()),
        'current': core.status() if core else None,
    }


@app.get('/api/ports')
def api_ports():
    serials = discovery.list_serial_ports()
    if runtime.get('gateway'):
        ports = {d['port'] for d in pilot.devices('local')}
        serials = [x for x in serials if x['device'] in ports]
    return {'ok': True, 'ports': serials}


# 只有本机可读写的配置键：配对码是局域网写权限本身，写保护开关决定要不要配对码
_LOCAL_ONLY_KEYS = ('pairing_code', 'write_protect', maps.CREDENTIAL_SECTION)
_HIDDEN_CONFIG_KEYS = ('pairing_code', maps.CREDENTIAL_SECTION)


def _public_config(cfg: dict) -> dict:
    """@brief 对外返回配置时隐藏配对码和地图服务凭据。"""
    return {k: v for k, v in cfg.items() if k not in _HIDDEN_CONFIG_KEYS}


def _is_loopback(request: Request) -> bool:
    host = request.client.host if request.client else ''
    return host in LOOPBACK_HOSTS


def _open_access() -> bool:
    """@brief 开放全权限模式：显式 access_mode=open 时放开局域网写保护、来源与操控接口限制。"""
    return runtime.get('access_mode') == 'open'


@app.get('/api/config')
def api_config_get():
    return {'ok': True, 'config': _public_config(load_config()), 'path': str(_config_path())}


@app.post('/api/config')
async def api_config_set(cfg: dict, request: Request):
    if maps.CREDENTIAL_SECTION in cfg:
        return _err('请通过地图面板保存地图服务配置', 400)
    open_now = _open_access() or cfg.get('access_mode') == 'open'
    if 'access_mode' in cfg and cfg['access_mode'] not in ('paired', 'open'):
        return _err('access_mode 须为 paired 或 open', 400)
    if 'udp_unicast_targets' in cfg:
        try:
            targets = parse_unicast_targets(cfg['udp_unicast_targets'])
        except (TypeError, ValueError) as exc:
            return _err(str(exc), 400)
        cfg = dict(cfg, udp_unicast_targets=[f'{ip}:{port}' for ip, port in targets])
    if runtime.get('gateway') and cfg.get('write_protect') is False and not open_now:
        return _err('机载网关配对模式下强制开启局域网写保护（可切换 access_mode=open 开放全权限）',403)
    if not _is_loopback(request) and not open_now and any(k in cfg for k in _LOCAL_ONLY_KEYS):
        return _err('配对码与写保护开关只能在本机修改', 403)
    if 'pairing_code' in cfg:
        code = cfg['pairing_code']
        if not isinstance(code, str) or len(code) != 6 or not code.isascii() or not code.isdigit():
            return _err('配对码须为 6 位数字')
    merged = update_config(cfg)
    if merged is None:
        return _err('配置保存失败', 500)
    if 'access_mode' in merged:
        runtime['access_mode'] = merged['access_mode']
        if core is not None:
            core.open_uplink = _open_access()
    if core is not None and 'udp_unicast_targets' in merged:
        core.udp_unicast = parse_unicast_targets(merged['udp_unicast_targets'])
    return {'ok': True, 'config': _public_config(merged), 'path': str(_config_path())}


@app.post('/api/link/connect')
def api_link_connect(req: ConnectReq):
    """@brief 切换串口并重连（切换后沿用原 UDP 端口与模块开关）"""
    with _link_lock:
        if pilot.monitor or pilot.switching:
            return _err('HIL 正在独占监控源',409)
        return _connect_link(req)


def _connect_link(req: ConnectReq):
    global core, mavout
    if (pilot.busy_port() or '').casefold() == req.port.casefold():
        return _err('该 USB 口正在进行真遥控训练，请先在数字孪生页结束训练', 409)
    cfg = load_config()
    old = core
    old_running = bool(old and old.running)
    stopped_old = False
    new_core = None
    protocol = req.protocol or (old.protocol if old else serial_protocol(None, cfg))
    try:
        new_core = LinkCore(
            port=req.port, baud=req.baud,
            udp_local=old.udp_local if old else cfg.get('udp_local', 19001),
            udp_assistant=old.udp_assistant if old else cfg.get('udp_assistant', 19003),
            udp_broadcast=old.udp_broadcast if old else cfg.get('udp_broadcast', 19002),
            udp_cmd=old.udp_cmd if old else cfg.get('udp_cmd', 19000),
            enable_broadcast=old.enable_broadcast if old else True,
            agg_ms=old.agg_ms if old else 10.0,
            poll_ms=old.poll_ms if old else 1.0, protocol=protocol,
            udp_unicast=(list(old.udp_unicast) if old else cfg.get('udp_unicast_targets')),
            open_uplink=_open_access())
        new_core.gateway = runtime.get('gateway',False)
        new_core.gateway_serial = runtime.get('gateway_serial')
        if new_core.gateway:
            allowed_protos = ('anocom', 'mavlink') if _open_access() else ('anocom',)
            if req.baud!=4000000 or protocol not in allowed_protos or not any(
                    d['port']==req.port and d['serial']==new_core.gateway_serial for d in pilot.devices('local')):
                return _err('机载网关配对模式仅允许 UART8 AnoCom · 4000000（开放模式可切 MAVLink）',409)
        if old and old.mirror:
            if old.record_state()['on'] or old.replay_state()['on'] or mission_station.sid:
                return _err('请先结束录放与虚拟任务',409)
            if old._latest.get(6,{}).get('unlocked'):
                return _err('飞控报告已解锁，不能切换直连',409)
            from .usb_guard import require_free
            try:
                require_free(req.port)
            except (OSError,RuntimeError,subprocess.SubprocessError) as exc:
                return _err(f'原服务仍持有 UART8，继续保留只读镜像。{exc}',409)
        proto_switched = bool(old and protocol != old.protocol)
        if old and proto_switched:
            if old.gateway and old_running and not old.mirror and not old._known_disarmed():
                return _err('切换 UART8 协议需要新鲜的上锁遥测', 409)
            # 通知固件延时切换 UART8 串口协议（回执发出后 100ms 生效），再释放旧串口句柄
            try:
                gcs_link.switch_serial_protocol(old, protocol)
            except Exception as exc:
                if old.gateway and old_running and not old.mirror:
                    return _err(f'飞控未确认切换，保留原链路。{exc}', 504)
                logging.getLogger(__name__).warning('通知固件切换协议未获确认（继续重连）: %s', exc)
        if old:
            mods = sorted(old.modules)
            old.stop()
            stopped_old = True
            new_core.set_modules(mods)
        else:
            new_core.set_modules(M.profile_modules('ultimate' if _open_access() else 'full'))
        if proto_switched:
            time.sleep(0.35)
        new_core.start()
    except Exception as exc:
        if new_core is not None:
            new_core.stop()
        if stopped_old and old_running:
            try:
                old.start()
            except Exception as restore_exc:
                return _err(f'连接 {req.port} 失败: {exc}；恢复原链路失败: {restore_exc}', 500)
        return _err(f'连接 {req.port} 失败: {exc}', 500)
    core = new_core
    if old:
        # 出口只换数据源：客户端表/端口/计数保留，QGC 不会因为换串口掉线
        if mavout is not None:
            if 'mavlink' in new_core.modules:
                mavout.set_core(new_core)
            else:
                mavout.stop()
                mavout = None
    sync_mavlink()
    update_config({'port': req.port, 'baud': req.baud, 'protocol': protocol,
                 'udp_local': core.udp_local, 'udp_assistant': core.udp_assistant,
                 'udp_broadcast': core.udp_broadcast, 'udp_cmd': core.udp_cmd,
                 'udp_last': [core.udp_cmd, core.udp_local,
                              core.udp_broadcast, core.udp_assistant],
                 'modules': sorted(core.modules)})
    return {'ok': True, **core.status()}


@app.post('/api/link/disconnect')
def api_link_disconnect():
    with _link_lock:
        if pilot.monitor or pilot.switching:
            return _err('HIL 正在独占监控源',409)
        if core:
            core.stop()
    return {'ok': True, 'running': False}


# ---------- 模块 ----------
@app.get('/api/modules')
def api_modules():
    """@brief 全部功能模块、运行模式预设与当前启用状态"""
    state = _display().modules_state() if core else {'enabled': [], 'all': M.describe()}
    return {'ok': True, **state}


@app.post('/api/modules')
def api_modules_set(req: ModulesReq):
    """@brief 切换模块组合或应用运行模式预设"""
    if core is None:
        return _err('LinkHub 未初始化', 503)
    wanted = req.modules
    if req.profile:
        wanted = M.profile_modules(req.profile)
    if wanted is None:
        return _err('需要 modules 或 profile')
    result = core.set_modules(wanted)
    if 'agent' not in core.modules:
        agent_hub.close()
    update_config({'modules': result['modules'], 'profile': req.profile or ''})
    PL.HOST.sync_modules(set(result['modules']))
    sync_mavlink()
    return {'ok': True, **result, 'state': core.modules_state()}


# ---------- 参数 ----------
@app.get('/api/params')
def api_params():
    names = pm.expected_names()
    items = []
    for pid, name in enumerate(names):
        meta = pm.meta_for(name) or {}
        items.append({
            'id': pid, 'name': name,
            'group': meta.get('group', ''), 'unit': meta.get('unit', ''),
            'is_float': pm.is_float_name(name),
            'min': meta.get('min'), 'max': meta.get('max'),
        })
    return {'ok': True, 'count': len(items), 'params': items,
            'groups': pm.group_order()}


@app.get('/api/param/{pid}')
def api_param_get(pid: int):
    gate = _need('params') or _linked()
    if gate:
        return gate
    try:
        name, meta, is_float = PO.param_meta(core, pid)
    except PO.ParamError as exc:
        return _err(str(exc), exc.status)
    val = PO.read_one(core, pid)
    if val is None:
        return _err(f'参数 {pid} 读取超时', 504)
    return {'ok': True, 'id': pid, 'name': name, 'value': val,
            'is_float': is_float,
            'group': meta.get('group', ''), 'unit': meta.get('unit', ''),
            'min': meta.get('min'), 'max': meta.get('max')}


@app.post('/api/param/{pid}')
def api_param_set(pid: int, req: ParamSetReq):
    """@brief 写参数：包线校验 → E2 身份核对 → 0xE1 写入 → 0xE0/0x02 独立读回

    @note 固件 0xE1 只回 0x00 链路校验帧（且在业务校验之前发出），不能当作生效凭据；
          必须独立读回参数值一致才报 ok=True。全程要求 2 秒内的上锁状态。
    """
    gate = _need('params') or _linked()
    if gate:
        return gate
    try:
        with _link_lock:
            result = PO.set_param(core, pid, req.value, req.is_float)
        return result
    except PO.ParamError as exc:
        body = _err(str(exc), exc.status)
        payload = json.loads(body.body)
        payload.update(exc.extra)
        return JSONResponse(payload, status_code=exc.status)


@app.get('/api/params/scan')
def api_param_scan(start: int = 0, end: int = -1, batch: int = 24):
    gate = _need('params') or _linked()
    if gate:
        return gate
    try:
        with _link_lock:
            items = PO.scan(core, start, end, batch)
        total_names = len(pm.expected_names())
        req_n = max(0, (total_names if end < 0 or end > total_names else end) - max(0, start))
        return {'ok': True, 'read': len(items), 'requested': req_n, 'params': items}
    except PO.ParamError as exc:
        return _err(str(exc), exc.status)


@app.post('/api/params/restore')
def api_param_restore():
    gate = _need('params') or _linked()
    if gate:
        return gate
    try:
        with _link_lock:
            return PO.restore_defaults(core)
    except PO.ParamError as exc:
        return _err(str(exc), exc.status)


@app.post('/api/params/save')
def api_param_save():
    gate = _need('params') or _linked()
    if gate:
        return gate
    try:
        with _link_lock:
            return PO.save_flash(core)
    except PO.ParamError as exc:
        return _err(str(exc), exc.status)
    except (RuntimeError, OSError, ValueError) as exc:
        return _err(f'参数保存到 Flash 失败: {exc}', 409)


# ---------- 分析 ----------
@app.get('/api/analysis/channels')
def api_channels(min_len: int = 20):
    gate = _need('analysis')
    if gate:
        return gate
    return {'ok': True, 'channels': _display().hist_channels(min_len)}


@app.get('/api/analysis/series')
def api_series(channels: str = '', n: int = 2000, since: float | None = None):
    """@brief 取若干通道的历史点：channels 用逗号分隔；since 为 Unix 秒，只返回更新的点"""
    gate = _need('monitor')
    if gate:
        return gate
    names = [c for c in (channels or '').split(',') if c]
    link = _display()
    generation, _ = link.wave_cursor()
    series = link.hist_series(names, max(1, min(n, 20000)), since)
    if link is not _display() or generation != link.wave_cursor()[0]:
        return _err('链路或回放已切换，请刷新波形', 409)
    return {'ok': True, 'ts': time.time(), 'gen': generation, 'series': series}


@app.get('/api/analysis/spectrum')
def api_spectrum(channel: str, nperseg: int = 256):
    gate = _need('analysis')
    if gate:
        return gate
    from spectrum import spectrum_summary
    series = _display().hist_raw(channel)
    if len(series) < 64:
        return _err(f'通道 {channel} 样本不足（{len(series)} 点，至少 64）')
    if len(series) < nperseg * 2:
        nperseg = max(32, len(series) // 2)
    try:
        return {'ok': True, 'channel': channel, **spectrum_summary(series, nperseg=nperseg)}
    except Exception as exc:
        return _err(f'频谱计算失败: {exc}')


@app.get('/api/analysis/spectrum_multi')
def api_spectrum_multi(channels: str, nperseg: int = 256):
    gate = _need('analysis')
    if gate:
        return gate
    from spectrum import compare_channels
    names = [c for c in channels.split(',') if c][:4]
    link = _display()
    chans = {n: link.hist_raw(n) for n in names}
    chans = {n: s for n, s in chans.items() if len(s) >= 64}
    if not chans:
        return _err('所选通道样本都不足')
    lens = [len(s) for s in chans.values()]
    if min(lens) < nperseg * 2:
        nperseg = max(32, min(lens) // 2)
    try:
        return {'ok': True, **compare_channels(chans, nperseg=nperseg)}
    except Exception as exc:
        return _err(f'多通道频谱失败: {exc}')


@app.get('/api/analysis/spectrogram')
def api_spectrogram(channel: str, nperseg: int = 128, hop: int = 64, max_cols: int = 160):
    gate = _need('analysis')
    if gate:
        return gate
    from spectrum import spectrogram
    series = _display().hist_raw(channel)
    if len(series) < 32:
        return _err(f'通道 {channel} 样本不足')
    if len(series) < nperseg + hop:
        nperseg = max(16, len(series) // 2)
        hop = max(8, nperseg // 2)
    try:
        return {'ok': True, 'channel': channel,
                **spectrogram(series, nperseg=nperseg, hop=hop, max_cols=max_cols)}
    except Exception as exc:
        return _err(f'时频图失败: {exc}')


@app.get('/api/analysis/stats')
def api_stats(channel: str, t0: float | None = None, t1: float | None = None):
    """@brief 选区统计：RMS/峰峰值/均值/标准差/峰因素 + 主频与频带"""
    gate = _need('analysis')
    if gate:
        return gate
    from stats import series_stats
    from spectrum import spectrum_summary
    series = _display().hist_raw(channel)
    if len(series) < 4:
        return _err(f'通道 {channel} 样本不足')
    try:
        r = series_stats(series, t0, t1)
    except Exception as exc:
        return _err(f'统计失败: {exc}')
    if r.get('ok'):
        try:
            seg = [(tt, vv) for tt, vv in series
                   if r['t0'] <= tt <= r['t1']]
            nper = max(64, min(256, len(seg) // 2))
            sp = spectrum_summary(seg, nperseg=nper)
            if sp.get('ok'):
                peaks = sp.get('peaks') or []
                banks = sp.get('bands') or {}
                low = banks.get('low_lt1hz_pct') or 0.0
                if low >= 80.0:
                    r['main_freq_hz'] = None
                    r['dominant_band'] = 'low'
                    r['main_freq_note'] = (
                        f'能量 {low:.1f}% 在 <1 Hz（低于 {sp.get("resolution_hz")} Hz '
                        f'分辨率，主成分是慢漂）')
                    r['main_freq_share_pct'] = low
                else:
                    r['main_freq_hz'] = peaks[0]['freq_hz'] if peaks else None
                    r['main_freq_share_pct'] = peaks[0]['share_pct'] if peaks else None
                    r['dominant_band'] = 'peak'
                r['bands'] = banks
                r['spectrum_fs'] = sp.get('fs')
        except Exception as exc:
            r['spectrum_reason'] = str(exc)
    return {'ok': True, 'channel': channel, **r}


@app.get('/api/analysis/step')
def api_step(cmd_ch: str, fb_ch: str, min_delta: float = 0.0, window_s: float = 3.0):
    """@brief 阶跃响应分析：上升时间/超调/稳态误差 + 振动候选频段"""
    gate = _need('analysis')
    if gate:
        return gate
    from stepresponse import analyze_pair
    from spectrum import spectrum_summary
    link = _display()
    cmd = link.hist_raw(cmd_ch)
    fb = link.hist_raw(fb_ch)
    if len(cmd) < 20 or len(fb) < 20:
        return _err(f'通道样本不足：{cmd_ch}={len(cmd)} {fb_ch}={len(fb)}')
    try:
        out = analyze_pair(cmd, fb, min_delta=min_delta, window_s=window_s)
    except Exception as exc:
        return _err(f'阶跃分析失败: {exc}')
    waves = {n: [[t, v] for t, v in link.hist_raw(n)[-4000:]]
             for n in (cmd_ch, fb_ch)}
    try:
        if len(fb) >= 128:
            sp = spectrum_summary(fb, nperseg=min(512, max(64, len(fb) // 4)))
            if sp.get('ok'):
                cand = [pk for pk in (sp.get('peaks') or [])
                        if pk['freq_hz'] >= 2.0 and pk['share_pct'] >= 0.01]
                if cand:
                    top = cand[0]
                    out['vibration'] = {
                        'freq_hz': top['freq_hz'],
                        'share_pct': top['share_pct'],
                        'n_candidates': len(cand),
                        'candidates': cand[:3],
                        'hint': (f'该段数据在 {top["freq_hz"]:.1f} Hz 有清晰成分'
                                 f'（占 {top["share_pct"]}%），超调可能被它抬高'
                                 f'——先排除结构/电气振动，再考虑降增益'),
                    }
                out['spectrum_bands'] = sp.get('bands')
    except Exception:
        pass
    return {'ok': True, **out, 'waves': waves}


# ---------- 记录与回放 ----------
@app.get('/api/record/list')
def api_record_list():
    gate = _need('record')
    if gate:
        return gate
    from datalog import list_recordings
    link = _display()
    return {'ok': True, 'files': list_recordings(str(OUTPUT_DIR), ('.csv', '.ulg', '.tlog')),
            'state': link.record_state(), 'replay': link.replay_state()}


_inspect_lock = threading.Lock()


@app.post('/api/record/inspect')
def api_record_inspect(req: RecordReq):
    """@brief 按需扫描单个 ULog，不启停当前录制、回放、DBG 或串口。"""
    gate = _need('record')
    if gate:
        return gate
    name = Path(req.file)
    if name.name != req.file or ':' in req.file or name.suffix.lower() != '.ulg':
        return _err('请在记录列表中选择 .ulg 文件')
    path = OUTPUT_DIR / name
    if not path.is_file() or path.resolve().parent != OUTPUT_DIR.resolve():
        return _err('未找到所选日志', 404)
    if not _inspect_lock.acquire(blocking=False):
        return _err('已有日志正在检查', 409)
    try:
        from flight_ulog import inspect_ulog
        return {'ok': True, 'name': name.name, **inspect_ulog(path)}
    except ValueError as exc:
        return _err(str(exc))
    except ImportError:
        return _err('请安装 GCS/requirements.txt 中的 pyulog 依赖', 503)
    except Exception:
        return _err('无法解析 ULog，请检查文件是否损坏或不完整')
    finally:
        _inspect_lock.release()


@app.post('/api/record/start')
def api_record_start(req: RecordStartReq):
    with _link_lock:
        link = _display()
        gate = _need('record') or (None if (pilot.monitor or link.mirror) and link.running else _linked())
        if gate:
            return gate
        fn = req.file.strip() or time.strftime('rec_%Y%m%d_%H%M%S')
        if Path(fn).name != fn or ':' in fn or fn in ('.', '..'):
            return _err('请使用单个文件名')
        ext = Path(fn).suffix.lower()
        fmt = req.format or (ext[1:] if ext in ('.ulg', '.tlog') else 'csv')
        if ext in ('.csv', '.ulg', '.tlog'):
            fn = Path(fn).stem
        try:
            link.record_start(str(OUTPUT_DIR / f'{fn}.{fmt}'))
        except (ValueError, RuntimeError, OSError) as exc:
            return _err(str(exc), 409)
        return {'ok': True, **link.record_state()}


@app.post('/api/record/stop')
def api_record_stop():
    with _link_lock:
        gate = _need('record')
        if gate:
            return gate
        link = _display()
        link.record_stop()
        return {'ok': True, **link.record_state()}


@app.post('/api/record/replay')
def api_record_replay(req: ReplayReq):
    with _link_lock:
        gate = _need('record')
        if gate:
            return gate
        p = Path(req.file)
        path = p if p.is_absolute() else OUTPUT_DIR / p.name
        if runtime.get('gateway') and path.resolve().parent != OUTPUT_DIR.resolve() and not _open_access():
            return _err('网关只回放已导入的记录',403)
        try:
            return {'ok': True, **core.replay_start(str(path), req.speed)}
        except RuntimeError as exc:
            return _err(str(exc), 409)
        except Exception as exc:
            return _err(f'回放失败：{exc}')


@app.post('/api/record/replay_control')
def api_replay_control(req: ReplayControlReq):
    with _link_lock:
        gate = _need('record')
        if gate:
            return gate
        try:
            state = core.replay_control(req.id, position_ms=req.position_ms, speed=req.speed,
                                        paused=req.paused, step=req.step)
            return {'ok': True, **state}
        except RuntimeError as exc:
            return _err(str(exc), 409)
        except ValueError as exc:
            return _err(str(exc))


@app.post('/api/record/replay_stop')
def api_record_replay_stop(session_id: str | None = None):
    with _link_lock:
        gate = _need('record')
        if gate:
            return gate
        try:
            core.replay_stop(session_id)
        except RuntimeError as exc:
            return _err(str(exc), 409)
        return {'ok': True, **core.replay_state()}


def _store_upload(source, name: str) -> dict:
    """先在同一目录写临时文件，检查通过后原子发布。不阻塞 WebSocket 事件循环。"""
    safe = Path(''.join(c for c in Path(name).name if c.isalnum() or c in '._- '))
    suffix = safe.suffix.lower()
    if suffix not in ('.csv', '.ulg', '.tlog', '.bin', '.log'):
        raise ValueError('请选择 .ulg、.csv、.tlog 或板载 UGL3 文件')
    with tempfile.TemporaryDirectory(dir=OUTPUT_DIR, prefix='.import-') as tmp:
        incoming = Path(tmp) / 'data'
        with incoming.open('wb') as f:
            shutil.copyfileobj(source, f, length=1 << 20)
        with incoming.open('rb') as f:
            head = f.read(4096)
        if not head:
            raise ValueError('上传的文件为空')
        report = {}
        if head.startswith(b'UGL3'):
            import nand_log
            converted = Path(tmp) / 'converted.ulg'
            report = nand_log.decode(incoming, converted)
            incoming, suffix = converted, '.ulg'
        elif suffix in ('.csv', '.log'):
            if 't_ms' not in next(csv.reader([head.splitlines()[0].decode('utf-8-sig')])):
                raise ValueError('CSV 文件缺少 t_ms 毫秒时间列')
            suffix = '.csv'
        elif suffix == '.ulg' and not head.startswith(b'ULog\x01\x12\x35'):
            raise ValueError('无法识别 ULog 文件头')
        elif suffix == '.bin':
            raise ValueError('仅支持 UGL3 原始页，MAVLink 遥测记录请使用 .tlog')
        index = 0
        while True:
            stem = safe.stem if not index else f'{safe.stem}_{index}'
            dest = OUTPUT_DIR / (stem + suffix)
            try:
                # Windows rename 以目标已存在报错，POSIX 用独占硬链接实现相同语义。
                if os.name == 'nt':
                    incoming.rename(dest)
                else:
                    os.link(incoming, dest)
                return {'ok': True, 'name': dest.name, 'bytes': dest.stat().st_size, **report}
            except FileExistsError:
                index += 1


@app.post('/api/record/upload')
async def api_record_upload(file: UploadFile = File(...)):
    gate = _need('record')
    if gate:
        return gate
    try:
        return await run_in_threadpool(_store_upload, file.file, file.filename or 'upload.log')
    except (OSError, ValueError) as exc:
        return _err(f'导入失败：{exc}')


@app.get('/download/{name}')
def download(name: str):
    safe = Path(name).name
    p = OUTPUT_DIR / safe
    if not p.exists():
        return JSONResponse({'error': 'not found'}, status_code=404)
    return FileResponse(str(p), filename=safe)


# ---------- 诊断 ----------
@app.post('/api/dbg/enter')
def api_dbg_enter():
    gate = _need('diag') or _linked()
    if gate:
        return gate
    try:
        core.dbg_enter()
    except Exception as exc:
        return _err(str(exc))
    return {'ok': True, 'mode': core.mode}


@app.post('/api/dbg/exit')
def api_dbg_exit():
    if core is None:
        return _err('LinkHub 未初始化', 503)
    core.dbg_exit()
    return {'ok': True, 'mode': core.mode}


@app.post('/api/dbg/cmd')
def api_dbg_cmd(req: DbgCmdReq):
    gate = _need('diag') or _linked()
    if gate:
        return gate
    if not core.dbg_cmd(req.line):
        return _err('当前不在 DBG 模式（先点「进入 DBG」）')
    return {'ok': True}


@app.get('/api/dbg/log')
def api_dbg_log(n: int = 200):
    if core is None:
        return _err('LinkHub 未初始化', 503)
    return {'ok': True, 'mode': core.mode, 'lines': core.dbg_lines(max(1, min(n, 2000)))}


@app.post('/api/dbg/clear')
def api_dbg_clear():
    if core:
        core.dbg_clear()
    return {'ok': True}


class FlightSelection(BaseModel):
    flight: int
    generation: int
    start_ms: int
    format: Literal['ulg', 'csv'] = 'ulg'


def _board_log(selection=None):
    gate = _need('record') or _need('diag') or _linked()
    if gate:
        return gate
    from .board_logs import fetch
    try:
        return {'ok': True, **fetch(core, OUTPUT_DIR, selection)}
    except (RuntimeError, OSError, ValueError) as exc:
        return _err(f'板载日志读取失败: {exc}', 409)


@app.post('/api/flash/flights')
def api_board_flights():
    return _board_log()


@app.post('/api/flash/download')
def api_board_download(req: FlightSelection):
    return _board_log(req)


@app.get('/api/flash/progress')
def api_board_progress():
    gate = _need('record') or _need('diag')
    return gate or {'ok': True, **core.board_progress}


@app.post('/api/flash/cancel')
def api_board_cancel():
    gate = _need('record') or _need('diag')
    if gate:
        return gate
    port = core._board_port
    if port:
        port.cancel.set()
    return {'ok': True}


@app.post('/api/flash/stat')
def api_flash_stat():
    gate = _need('diag') or _linked()
    if gate:
        return gate
    if core.mode != 'dbg':
        core.dbg_enter()
        time.sleep(0.4)
    core.dbg_cmd('flash stat')
    return {'ok': True}


@app.post('/api/flash/findseg')
def api_flash_findseg():
    gate = _need('diag') or _linked()
    if gate:
        return gate
    if core.mode != 'dbg':
        core.dbg_enter()
        time.sleep(0.4)
    core.dbg_cmd('flash findseg')
    return {'ok': True}


@app.post('/api/flash/export')
def api_flash_export(start: int = 0, count: int = 2048):
    """@brief 分片导出 Flash 记录并解码成行列"""
    gate = _need('diag') or _linked()
    if gate:
        return gate
    import blackbox as bb
    if core.mode != 'dbg':
        core.dbg_enter()
        time.sleep(0.4)
    try:
        raw = core.flash_export(start, count)
    except Exception as exc:
        return _err(f'导出失败: {exc}')
    if not raw:
        return _err('导出失败：无数据（链路丢包或页码超出范围）')
    frames = bb.extract_frames(raw)
    if not frames:
        return _err('导出数据无有效帧')
    rows, segments, columns = bb.decode_frames(frames)
    step = max(1, len(rows) // 3000)
    preview = [[r[0], r[1]] + [round(v, 4) for v in r[2]] + [r[3]]
               for r in rows[::step]]
    return {'ok': True, 'rows': preview, 'row_count': len(rows),
            'sample_step': step, 'columns': columns, 'segments': segments,
            'pages': len(raw) // 2048}


@app.post('/api/hex/on')
def api_hex_on():
    if core is None:
        return _err('LinkHub 未初始化', 503)
    core.hex_watch(True)
    return {'ok': True, 'on': True}


@app.post('/api/hex/off')
def api_hex_off():
    if core is None:
        return _err('LinkHub 未初始化', 503)
    core.hex_watch(False)
    return {'ok': True, 'on': False}


@app.get('/api/hex/take')
def api_hex_take(max_bytes: int = 512):
    if core is None:
        return _err('LinkHub 未初始化', 503)
    return {'ok': True, **core.hex_take(max(1, min(max_bytes, 4096)))}


@app.get('/api/device_info')
def api_device_info():
    gate = _linked()
    if gate:
        return gate
    if core.protocol == 'mavlink':
        return _err('当前串口使用 MAVLink，请通过 MAVLink 地面站读取设备信息', 409)
    info = core.request_device_info()
    if info is None:
        return _err('设备信息读取超时', 504)
    return {'ok': True, **info}


# ---------- 校准 ----------
@app.get('/api/calib/wizard')
def api_calib_wizard():
    gate = _need('calib')
    if gate:
        return gate
    return {'ok': True, 'steps': core.calib_wizard()}


@app.post('/api/calib/step')
def api_calib_step(req: CalibStepReq):
    gate = _need('calib') or _linked()
    if gate:
        return gate
    try:
        with _link_lock:
            gate = _linked()
            if gate:
                return gate
            return {'ok': True, **core.calib_step(req.id, token=req.token, values=req.values, confirm=req.confirm)}
    except Exception as exc:
        return _err(str(exc))


@app.get('/api/calib/state')
def api_calib_state():
    gate = _need('calib')
    if gate:
        return gate
    return {'ok': True, **core.calib_state()}


@app.post('/api/calib/reset')
def api_calib_reset():
    if core:
        core.calib_reset()
    return {'ok': True}


# ---------- 报警 ----------
@app.get('/api/alarms')
def api_alarms():
    gate = _need('alarm')
    if gate:
        return gate
    return {'ok': True, **_display().alarms_state()}


@app.post('/api/alarms/clear')
def api_alarms_clear():
    if core:
        _display().alarms_clear()
    return {'ok': True}


# ---------- 写保护 / 配对码 ----------
# 非回环来源的写操作（POST/PUT/DELETE /api/*）要带配对码；回环（本机界面/CLI）豁免。
# 调试阶段的初始值。只在首次配置时写入，后续以用户在服务主机设置的值为准。
DEFAULT_PAIRING_CODE = '123456'


def _pairing_code() -> str | None:
    with _config_lock:
        code = load_config().get('pairing_code')
        if not code:
            code = DEFAULT_PAIRING_CODE
            if update_config({'pairing_code': code}) is None:
                return None
        return code


def _write_guard(request: Request):
    if _open_access():
        return None
    cfg = load_config()
    if cfg.get('write_protect', True) is False and not runtime.get('gateway'):
        return None
    host = request.client.host if request.client else ''
    if host in LOOPBACK_HOSTS:
        return None
    code = cfg.get('pairing_code')
    given = request.headers.get('x-linkhub-code', '')
    if code and given and given.isascii() and secrets.compare_digest(str(given), str(code)):
        return None
    return JSONResponse({'ok': False, 'need_code': True,
                         'error': '局域网写操作需要配对码（在本机设置页查看）'},
                        status_code=403)


def _local_names() -> set[str]:
    """@brief 本机主机名与各网卡地址（小写），用于 Host 头校验，结果缓存在 runtime"""
    cached = runtime.get('_local_names')
    if cached is not None and time.time() - cached[0] < 60:
        return cached[1]
    names = {'localhost', socket.gethostname().lower()}
    try:
        names.add(socket.getfqdn().lower())
    except OSError:
        pass
    runtime['_local_names'] = (time.time(), names)
    return names


def _host_allowed(host_header: str) -> bool:
    """@brief Host 必须是 IP 字面量、localhost 或本机主机名

    @note 防 DNS 重绑定：恶意网站把自己的域名解析到 127.0.0.1 后，
          浏览器会认为请求同源，Host 头仍是它的域名，按此拒绝。
    """
    host = (host_header or '').strip().lower()
    if not host:
        return False
    if host.startswith('['):                    # IPv6 字面量 [::1]:port
        host = host[1:host.find(']')] if ']' in host else host[1:]
    elif host.count(':') == 1:
        host = host.rsplit(':', 1)[0]
    try:
        ipaddress.ip_address(host)
        return True
    except ValueError:
        pass
    return host in _local_names()


def _gateway_client(client):
    if not client:
        return False
    try:
        address = ipaddress.ip_address(client.host)
        return address.is_loopback or any(address in ipaddress.ip_network(net) for net in
            ('10.0.0.0/8','172.16.0.0/12','192.168.0.0/16','fc00::/7','fe80::/10'))
    except ValueError:
        return False


def _origin_allowed(request: Request) -> bool:
    """@brief 有 Origin 时检查同源，保留无 Origin 的本机 CLI 请求。"""
    if request.headers.get('sec-fetch-site') in ('cross-site', 'same-site'):
        return False
    origin = request.headers.get('origin')
    if origin is None:
        return True
    try:
        parts = urlsplit(origin)
        return (parts.scheme == {'ws':'http','wss':'https'}.get(request.url.scheme, request.url.scheme) and not parts.path
                and not parts.query and not parts.fragment
                and parts.netloc.lower() == request.headers.get('host', '').lower())
    except ValueError:
        return False


# 页面只加载同源资源；瓦片走 /tiles 同源缓存，不需要放行外网
CSP = ("default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; "
       "img-src 'self' data: blob:; connect-src 'self' ws: wss:; font-src 'self' data:; "
       "object-src 'none'; base-uri 'self'; frame-ancestors 'self'")


@app.middleware('http')
async def _security(request: Request, call_next):
    """@brief Host 校验、写请求同源校验与配对码写保护；HTML 响应加 CSP"""
    if runtime.get('gateway') and not _gateway_client(request.client) and not _open_access():
        return _err('机载服务仅面向本机和私有网络',403)
    if not _host_allowed(request.headers.get('host', '')):
        return JSONResponse({'ok': False, 'error': 'Host 不被允许'}, status_code=421)
    path = request.url.path
    # 读接口也必须鉴权。网关显式开放同机台架，地面站的台架入口仍限回环。
    if core and getattr(core,'mirror',False) and request.method=='POST':
        if path != '/api/link/connect' and path.startswith(('/api/link/', '/api/pilot/', '/api/flash/', '/api/dbg/', '/api/params/',
                            '/api/calib/', '/api/mission/archive', '/api/mission/dispatch', '/api/raw', '/api/send')):
            return _err('仅镜像同机遥测，串口仍由原服务持有',409)
    if runtime.get('gateway') and not _is_loopback(request) and path in ('/api/raw','/api/send') and not _open_access():
        return _err('机载网关只允许使用结构化命令面板',403)
    if _open_access():
        request.state.paired = True
    elif not _is_loopback(request) and path.startswith(('/api/agent/', '/api/pilot/', '/api/twin/sil', '/api/twin/plan', '/api/mission/archive')):
        if path.startswith('/api/pilot/') and not runtime.get('gateway'):
            return _err('地面站的 HIL 入口只在本机开放',403)
        if not _origin_allowed(request):
            return _err('拒绝跨站设备请求',403)
        code = load_config().get('pairing_code')
        given = request.headers.get('x-linkhub-code','')
        if not code or not given.isascii() or not secrets.compare_digest(str(code), given):
            return JSONResponse({'ok':False,'need_code':True,'error':'请先输入 LinkHub 配对码'}, status_code=403)
        request.state.paired = True
    if request.method in ('POST', 'PUT', 'DELETE', 'PATCH') and path.startswith('/api/'):
        if not _origin_allowed(request):
            return JSONResponse({'ok': False, 'error': '跨站写请求被拒绝'}, status_code=403)
        g = _write_guard(request)
        if g is not None:
            return g
        if (pilot.monitor or pilot.switching) and path.startswith((
                '/api/mission/', '/api/link/', '/api/dbg/', '/api/flash/', '/api/record/replay',
                '/api/calib/', '/api/param/', '/api/params/', '/api/send', '/api/raw', '/api/modules', '/api/profile')):
            return _err('HIL 正在独占监控源，请先结束仿真或切换流程', 409)
        if (core and core._board_port and path != '/api/flash/cancel' and
                path.startswith(('/api/dbg/', '/api/flash/', '/api/record/start', '/api/record/replay',
                                 '/api/params/', '/api/calib/', '/api/modules', '/api/profile'))):
            return _err('板载日志读取中，请先取消或等待读取完成', 409)
    resp = await call_next(request)
    ctype = resp.headers.get('content-type', '')
    if path.startswith(('/js/', '/css/')) or ctype.startswith('text/html'):
        resp.headers['Cache-Control'] = 'no-cache'
    if ctype.startswith('text/html'):
        resp.headers['Content-Security-Policy'] = CSP
        resp.headers['X-Content-Type-Options'] = 'nosniff'
    return resp


@app.get('/api/pairing')
def api_pairing(request: Request):
    """@brief 配对码与写保护开关：仅回环可看，避免局域网读走写权限"""
    if not _is_loopback(request) and not _open_access():
        return _err('配对码仅本机可看', 403)
    code = _pairing_code()
    if code is None:
        return _err('配对码保存失败', 500)
    return {'ok': True, 'code': code,
            'enabled': False if _open_access() else (runtime.get('gateway',False) or load_config().get('write_protect', True))}


# ---------- 布局跨设备同步 ----------
@app.get('/api/layout')
def api_layout_get():
    """@brief 服务端布局存档：换设备/换浏览器打开同一套面板摆法"""
    return {'ok': True, 'layouts': load_config().get('layouts', {})}


@app.post('/api/layout')
def api_layout_set(req: dict):
    page = str(req.get('page', ''))
    items = req.get('items')
    if not page or not isinstance(items, list):
        return _err('需要 page 与 items')
    # 键带网格档位（overview@72 / overview@24）：桌面和平板各存一份，互相不覆盖
    cols = req.get('cols')
    key = f'{page}@{cols}' if cols else page
    record = {'v': req.get('v', 1), 'cols': cols,
              'items': items, 'ts': round(time.time(), 3)}
    if update_config({key: record}, section='layouts') is None:
        return _err('布局保存失败', 500)
    return {'ok': True, 'page': page, 'key': key}


# ---------- 接入自检 ----------
@app.get('/api/link/doc')
def api_link_doc():
    """@brief 接入自检：各 UDP 目标发送计数 + 端口占用者 + 助手应填配置"""
    st = core.status() if core else {}
    udp = st.get('udp', {})
    ports = [udp.get(k) for k in ('cmd', 'local', 'broadcast', 'assistant') if udp.get(k)]
    owners: dict = {}
    if ports:
        try:
            cmd = ('Get-NetUDPEndpoint | Where-Object {$_.LocalPort -in @('
                   + ','.join(str(p) for p in ports)
                   + ')} | ForEach-Object { "$($_.LocalPort)|$($_.OwningProcess)|'
                   + '$((Get-Process -Id $_.OwningProcess -ErrorAction SilentlyContinue).ProcessName)" }')
            ps = subprocess.run(['powershell', '-NoProfile', '-Command', cmd],
                                capture_output=True, timeout=8, creationflags=NO_WINDOW)
            for line in ps.stdout.decode('gbk', 'ignore').splitlines():
                parts = line.strip().split('|')
                if len(parts) == 3 and parts[0]:
                    owners.setdefault(parts[0], []).append(
                        {'pid': parts[1], 'name': parts[2]})
        except Exception:
            pass
    return {'ok': True, 'udp': udp, 'udp_tx': st.get('udp_tx', {}),
            'directed': st.get('directed', []), 'owners': owners,
            'link_state': st.get('link_state'), 'reconnects': st.get('reconnects'),
            'assistant_cfg': {'bind': udp.get('assistant'),
                              'remote': f"127.0.0.1:{udp.get('cmd')}", 'auto': True}}


# ---------- 能力清单 ----------
@app.get('/api/caps')
def api_caps():
    """@brief 机器可读的能力清单：模块、REST 端点、CLI 子命令"""
    endpoints = []
    # FastAPI 新版本保留嵌套路由对象，旧版本则直接展开到 app.routes。
    routes=list(app.routes)
    for route in routes:
        nested=getattr(route,'original_router',None)
        if nested is not None:
            routes.extend(nested.routes)
        path = getattr(route, 'path', '')
        if not path.startswith('/api/'):
            continue
        methods = sorted(getattr(route, 'methods', []) - {'HEAD', 'OPTIONS'})
        if not methods:
            continue
        endpoints.append({'path': path, 'methods': methods,
                          'summary': getattr(route, 'summary', '') or ''})
    return {
        'ok': True, 'version': APP_VERSION,
        'modules': M.describe(),
        'enabled': sorted(core.modules) if core else [],
        'http': sorted(endpoints, key=lambda e: e['path']),
    }


# ---------- 局部任务：已配对的前台独占操作。天枢仅可提交单次固定航线 ----------
from .assistant.flight import FlightGrant
from .mission_transport import gps_transfer
flight_grants = FlightGrant()
mission_station = mission.Workstation()


@app.post('/api/mission/plan')
def api_mission_plan(spec: dict):
    gate = _need('monitor')
    if gate:
        return gate
    try:
        return {'ok': True, **mission_plan.plan(spec)}
    except ValueError as exc:
        return _err(str(exc))


@app.post('/api/mission/dispatch')
def api_mission_dispatch(request: Request, body: dict):
    if (not _is_loopback(request) and not _open_access()) or set(body)!={'grant'}:
        return _err('天枢只能在本机交接经确认的任务',403)
    with _link_lock:
        if pilot.monitor or pilot.switching:
            return _err('请先结束硬件在环仿真',409)
        station=mission_station
        opened=False
        try:
            target,spec=flight_grants.take(body['grant'],sys.modules[__name__])
            result=station.request(core,'simulate' if target=='simulate' else 'connect',
                                   data=None if target=='simulate' else {'confirm':'UART8' if runtime.get('gateway') else 'UART6'})
            opened=True
            if result['state']['phase']!=1:
                raise RuntimeError('飞手尚未在稳定悬停下授予控制权，本次授权已作废')
            reply=station.request(core,'start',result['sid'],spec)
            if reply['state']['phase']!=2 or reply['rejection']:
                raise RuntimeError(reply['rejection'] or '任务未启动')
            return {**reply,'spec':spec,'plan':mission_plan.plan(spec)}
        except (ValueError,RuntimeError,OSError) as exc:
            if opened:
                station.close()
            return _err(str(exc),409)


@app.post('/api/mission/archive')
def api_mission_archive(request: Request, body: dict):
    if not _is_loopback(request) and not runtime.get('gateway') and not _open_access():
        return _err('航线库需要本机或已配对的机载网关',403)
    with _link_lock:
        gate=_need('monitor') or _linked()
        if gate:return gate
        if mission_station.sid:
            return _err('先退出任务会话',409)
        try:
            if body=={'action':'read'}:
                result=gps_transfer(core)
            elif body.get('action')=='write' and body.get('confirm')==core.protocol and body.get('points'):
                result=gps_transfer(core,body['points'],body.get('home'))
            else:
                return _err('航点库操作需要明确目标协议与非空列表')
            return dict(ok=True,protocol=core.protocol,**result)
        except (ValueError,RuntimeError,OSError) as exc:
            return _err(str(exc),409)


@app.post('/api/mission/control')
def api_mission_control(request: Request, body: dict):
    if not _is_loopback(request) and not _open_access():
        # 飞行会话即使在普通写保护关闭时也必须配对。无配对码时只由本机生成。
        code=load_config().get('pairing_code','')
        given=request.headers.get('x-linkhub-code','')
        if not code or not given.isascii() or not secrets.compare_digest(str(code),given):
            return JSONResponse({'ok':False,'need_code':True,'error':'任务操作需要本机配对码'},status_code=403)
    if set(body) - {'action', 'sid', 'data'} or type(body.get('action')) is not str:
        return _err('任务请求格式错误')
    action = body['action']
    with _mission_api_lock:
        if action=='connect' and core and core.mirror:
            return _err('镜像模式仅支持虚拟飞行',409)
        if action != 'close':
            if pilot.monitor or pilot.switching:
                return _err('请先结束硬件在环仿真',409)
            gate = _need('monitor')
            if gate:
                return gate
        try:
            return mission_station.request(core, action, body.get('sid', ''), body.get('data'))
        except ValueError as exc:
            return _err(str(exc))
        except (RuntimeError, OSError) as exc:
            return _err(str(exc), 409)


# ---------- 原始帧 ----------
def _is_param_mutation_frame(func: int, payload: bytes) -> bool:
    if func == anocom.FUNC_PARAM_WRITE_READ:
        return True
    return func == anocom.FUNC_PARAM_CMD and bool(payload) and payload[0] == 0x10


@app.post('/api/raw')
def api_raw(req: RawReq):
    gate = _linked()
    if gate:
        return gate
    try:
        data = bytes.fromhex(req.hex.replace(' ', ''))
    except ValueError:
        return _err('hex 格式错误')
    if not _open_access():
        if b'runmode' in data.lower():
            return _err('启动模式仅可从本机专用面板选择', 403)
        if core.protocol=='mavlink':
            from .mission_transport import reserved_mav
            if reserved_mav(data):
                return _err('任务帧不能从原始接口发送', 403)
        if core.protocol == 'anocom' and anocom.reserved_mission_bytes(data):
            return _err('任务帧不能从原始接口发送', 403)
        frames, _ = anocom.extract_frames(data)
        if any(_is_param_mutation_frame(f.func, f.payload) for f in frames) and not core._known_disarmed():
            if core._latest.get(int(anocom.FUNC_FLIGHT_MODE), {}).get('unlocked') is True:
                return _err('飞控当前已解锁，禁止通过原始帧写入或恢复参数', 409)
    return {'ok': True, 'sent': core.send_raw(data)}


@app.post('/api/send')
def api_send(req: SendReq):
    gate = _linked()
    if gate:
        return gate
    if core.protocol != 'anocom':
        return _err('当前串口使用 MAVLink，匿名帧无法发送', 409)
    try:
        payload = bytes.fromhex(req.payload_hex.replace(' ', '')) if req.payload_hex else b''
    except ValueError:
        return _err('payload_hex 格式错误')
    if not _open_access():
        if req.func in (anocom.FUNC_MISSION, anocom.FUNC_MISSION_STATUS, 0x61):
            return _err('任务帧仅限本机任务面板', 403)
        if _is_param_mutation_frame(req.func, payload) and core._latest.get(int(anocom.FUNC_FLIGHT_MODE), {}).get('unlocked') is True:
            return _err('飞控当前已解锁，禁止写入或恢复参数', 409)
    if req.func == anocom.FUNC_PARAM_WRITE_READ:
        try:
            p = payload
            if len(p) < 3:
                return _err('参数写入帧长度不足（需 ID u16 + 值）')
            pid = p[0] | (p[1] << 8)
            _n, _m, isf = PO.param_meta(core, pid)
            val = struct.unpack('<f', p[2:6])[0] if len(p) >= 6 and isf else p[2]
            PO.validate_value(_n, _m, isf, val)
            payload = anocom.cmd_write_param(pid, val, isf)[6:-2]
        except PO.ParamError as exc:
            return _err(str(exc), exc.status)
    frame = core.send_func(req.func, payload)
    return {'ok': True, 'frame': frame.hex(' ')}


class GcsCmdReq(BaseModel):
    cmd: str | int
    a: float = 0.0
    b: float = 0.0
    c: float = 0.0
    d: float = 0.0


@app.get('/api/gcs/status')
def api_gcs_status():
    """@brief 地面站全权限控制面板状态（最近 GCS 回执、协议与连接状态）。"""
    link = core
    connected = bool(link and link.running)
    available = connected and not (pilot.monitor or pilot.switching)
    return {
        'ok': True,
        'protocol': link.protocol if link else None,
        'connected': connected,
        'port': link.port if link else '',
        'last': gcs_link.recent(link) if available else None,
    }


@app.post('/api/gcs/cmd')
def api_gcs_cmd(req: GcsCmdReq):
    """@brief 发送地面站会话/解锁/推进/目标给定指令（AnoCom 0xC4 或 MAVLink TUNNEL 0x4743）。

    权限走统一 _security / _write_guard：open 模式免配对码，paired 模式按原配对契约保护。
    """
    link = core
    gate = _need('monitor') or _linked()
    if gate:
        return gate
    if link is None or core is not link:
        return _err('连接已变化，请重新核对飞控状态', 409)
    try:
        out = gcs_link.execute(link, req.cmd, req.a, req.b, req.c, req.d)
        if core is not link:
            return _err('设备已切换，指令结果未知，请重新核对飞控状态', 409)
        return {'ok': True, **out, 'command_ok': out.get('ok_cmd', False)}
    except ValueError as exc:
        return _err(str(exc), 400)
    except TimeoutError as exc:
        return _err(str(exc), 504)
    except Exception as exc:
        return _err(str(exc), 409)


# ---------- 地图源与同源瓦片 ----------
TILE_UA = f'UniGNC-LinkHub/{APP_VERSION} (+https://github.com/LShang001/tandem-twin-vector-thrust)'


class MapCredentialReq(BaseModel):
    provider: Literal['tianditu', 'carto', 'maptiler']
    key: str


@app.get('/api/maps')
def api_maps(request: Request):
    """@brief 返回地图源、图层能力和配置状态。"""
    return {'ok': True, 'local': _is_loopback(request), **maps.catalog(load_config())}


@app.post('/api/maps/credentials')
def api_map_credentials(req: MapCredentialReq, request: Request):
    """@brief 在本机写入或清除地图源凭据。"""
    if not _is_loopback(request) and not _open_access():
        return _err('地图服务配置只能在 LinkHub 所在电脑修改', 403)
    if os.getenv(maps.CREDENTIALS[req.provider][1], '').strip():
        return _err('该地图服务由环境变量配置', 409)
    value = req.key.strip()
    if len(value) > 512 or any(not (ch.isascii() and (ch.isalnum() or ch in '_.~-')) for ch in value):
        return _err('地图服务 Key 格式无效')
    cfg = update_config({req.provider: value}, section=maps.CREDENTIAL_SECTION)
    if cfg is None:
        return _err('保存地图服务配置失败', 500)
    return {'ok': True, 'local': True, **maps.catalog(cfg)}


@app.get('/tiles/{src}/{z}/{x}/{y}')
def tile(src: str, z: int, x: int, y: int, request: Request, scale: int = 1):
    """@brief 请求可见区域的标准或原生高像素密度瓦片。"""
    source = maps.SOURCES.get(src)
    cfg = load_config() if source and source.credential else {}
    referer = request.headers.get('referer', '')
    if not referer.startswith(('http://', 'https://')) or len(referer) > 1024:
        referer = ''
    try:
        data, media, policy = maps.tile_image(cfg, _app_data_dir() / 'tiles', TILE_UA, src, z, x, y, scale, referer)
    except maps.TileError as exc:
        return JSONResponse({'ok': False, 'error': str(exc)}, status_code=exc.status,
                            headers={'Cache-Control': 'no-store'})
    return Response(content=data, media_type=media, headers={'Cache-Control': policy})


# ---------- 停止服务 ----------
@app.post('/api/shutdown')
def api_shutdown(request: Request):
    """@brief 本机请求优雅退出：先关录制与串口，再让 HTTP 服务退出

    @note 桌面壳关窗时先调它，等子进程自行退出，超时才强杀；
          直接强杀会让正在录的 CSV 丢掉尾部缓冲。
    """
    if not _is_loopback(request):
        return _err('只允许本机停止服务', 403)
    threading.Thread(target=_graceful_stop, name='linkhub-shutdown', daemon=True).start()
    return {'ok': True}


def _graceful_stop() -> None:
    time.sleep(0.1)            # 让 HTTP 响应先发出去
    _stop_runtime()
    srv = runtime.get('server')
    if srv is not None:
        srv.should_exit = True


def _stop_runtime() -> None:
    """@brief 停 MAVLink 出口与链路（含 CSV 刷盘关闭）；可重复调用"""
    global mavout
    pilot.close()
    mission_station.close()
    agent_hub.close()
    try:
        if mavout is not None:
            mavout.stop()
            mavout = None
    except Exception:
        pass
    try:
        if core is not None:
            core.stop()
    except Exception:
        pass


# ---------- WebSocket ----------
# 单一广播任务：每 100 ms 组装一次快照，序列化一次，发给全部客户端。
# 原来每个连接各自组装，N 个客户端就有 N 份枚举网卡、N 份 JSON 和 N 次插件钩子。
WS_PERIOD_S = 0.1
# 高频波形推送上限（250 Hz，最小合批间隔 4 ms）：仅发给显式发送 wave_sub 订阅帧的客户端。
# 平时按串口解码到达事件即时推送（无定时轮询等待），不足 4 ms 的连续碎批合并到 4 ms 边界发送。
# 未订阅的旧客户端、外部脚本和测试只收到原有 10 Hz tick，完全兼容。
WAVE_MIN_INTERVAL_S = 0.004
WS_ALARM_EVENTS = 50
_ws_clients: dict[WebSocket, _Client] = {}
_ws_state: dict = {'task': None, 'last': None}
_wave_source: LinkCore | None = None


def _build_tick() -> dict:
    """@brief 组装一拍推送内容（在线程池里执行，不占事件循环）"""
    c = _display()
    st = c.status() if c else {'running': False}
    st['version'] = APP_VERSION
    st['build'] = BUILD_INFO
    st['gateway'] = runtime.get('gateway', False)
    st['wave_gen'] = c.wave_cursor()[0] if c else None
    st['urls'] = discovery.advertise_urls(runtime['http_port'], runtime['host'])
    st['record'] = c.record_state() if c else {'on': False}
    st['replay'] = c.replay_state() if c else {'on': False}
    stamp = time.time()
    return {
        'type': 'tick',
        'ts': stamp,
        'status': st,
        'telemetry': c.telemetry() if c else {},
        'ages': c.ages(stamp) if c else {},
        'functions': c.functions() if c else {},
        'alarms': (c.alarms_state(WS_ALARM_EVENTS) if (c and 'alarm' in c.modules)
                   else None),
        'dbg': (c.dbg_lines(60) if (c and c.mode == 'dbg') else None),
    }


def _tick_once() -> str:
    payload = _build_tick()
    PL.HOST.tick(payload)       # 插件钩子每拍只调一次，与客户端数量无关
    return json.dumps(payload, ensure_ascii=False)


class _Client:
    """每连接一个发送协程。等待网络时只保留最新快照和读游标，增量共享核心环。"""

    def __init__(self, ws: WebSocket):
        self.ws = ws
        self.ready = asyncio.Event()
        self.tick = None
        self.channels = None
        self.cursor = None
        self.wave_ready = False

    def subscribe(self, msg: dict) -> None:
        enabled = msg.get('on') is True
        names = msg.get('channels')
        self.channels = ({k for k in names if isinstance(k, str)} if isinstance(names, list) else None)
        if not enabled:
            self.cursor = None
            self.wave_ready = False
        elif self.cursor is None:
            self.cursor = _display().wave_cursor() if core else (-1, 0)
        _bind_wave_source()

    async def send(self) -> None:
        while True:
            await self.ready.wait()
            self.ready.clear()
            if self.tick is not None:
                text, self.tick = self.tick, None
                await self._send(text)
            if not self.wave_ready or self.cursor is None or core is None:
                continue
            self.wave_ready = False
            delta = _display().wave_delta(*self.cursor, channels=self.channels)
            self.cursor = delta['gen'], delta['seq']
            if delta['f'] or delta['reset']:
                await self._send(json.dumps(delta, separators=(',', ':')))

    async def _send(self, text: str) -> None:
        await asyncio.wait_for(self.ws.send_text(text), timeout=1.0)


def _bind_wave_source() -> None:
    """首个订阅、切串口和最后一个取消订阅时重绑，所有状态切换都在事件循环内执行。"""
    global _wave_source
    link = _display() if any(c.cursor is not None for c in _ws_clients.values()) else None
    if link is _wave_source:
        return
    if _wave_source is not None:
        _wave_source.set_wave_wake(None)
    _wave_source = link
    if link is None:
        return
    loop = asyncio.get_running_loop()
    queued = False
    last = 0.0

    def publish():
        nonlocal queued, last
        if link is not _wave_source:
            return
        delay = WAVE_MIN_INTERVAL_S - (loop.time() - last)
        if delay > 0:
            loop.call_later(delay, publish)
            return
        queued = False
        last = loop.time()
        for client in _ws_clients.values():
            if client.cursor is not None:
                client.wave_ready = True
                client.ready.set()

    def wake():
        # 同一串口读取批次可能解出多帧，只跨线程通知一次。关闭期间允许最后一次通知失效。
        nonlocal queued
        if not queued:
            queued = True
            try:
                loop.call_soon_threadsafe(publish)
            except RuntimeError:
                queued = False

    link.set_wave_wake(wake)
    publish()


async def _ws_broadcaster() -> None:
    """@brief 有客户端时每拍广播；发送超时或失败的客户端被剔除，不拖慢其他客户端"""
    loop = asyncio.get_running_loop()
    next_t = loop.time()
    while _ws_clients:
        try:
            text = await asyncio.to_thread(_tick_once)
        except Exception as exc:
            logging.getLogger(__name__).warning('WebSocket 快照组装失败: %s', exc)
            text = None
        if text is not None:
            _ws_state['last'] = text
            _bind_wave_source()
            for client in _ws_clients.values():
                client.tick = text
                client.ready.set()
        next_t += WS_PERIOD_S
        delay = next_t - loop.time()
        if delay < 0:
            next_t = loop.time()
            delay = 0
        await asyncio.sleep(delay)
    _ws_state['task'] = None


async def _ws_commands(client: _Client) -> None:
    while True:
        raw = await client.ws.receive_text()
        try:
            msg = json.loads(raw)
        except ValueError:
            continue
        if isinstance(msg, dict) and msg.get('type') == 'wave_sub':
            client.subscribe(msg)


@app.websocket('/ws')
async def ws_endpoint(ws: WebSocket):
    if (runtime.get('gateway') and not _gateway_client(ws.client)) or not _host_allowed(ws.headers.get('host', '')) or not _origin_allowed(ws):
        await ws.close(code=1008)
        return
    await ws.accept()
    client = _ws_clients[ws] = _Client(ws)
    task = _ws_state['task']
    if task is None or task.done():
        _ws_state['task'] = asyncio.create_task(_ws_broadcaster())
    elif _ws_state['last']:
        client.tick = _ws_state['last']
        client.ready.set()
    workers = [asyncio.create_task(client.send()), asyncio.create_task(_ws_commands(client))]
    try:
        done, _ = await asyncio.wait(workers, return_when=asyncio.FIRST_COMPLETED)
        for worker in done:
            worker.result()
    except (WebSocketDisconnect, OSError, TimeoutError):
        pass
    finally:
        _ws_clients.pop(ws, None)
        _bind_wave_source()
        for worker in workers:
            worker.cancel()
        await asyncio.gather(*workers, return_exceptions=True)


# ---------- 插件层 ----------
# builtin 适配器：把现有端点组登记成统一 manifest，路由仍走上面的原实现。
for _mid, _name, _desc in (
    ('relay', '链路中转', '串口独占 + 三路 UDP 分发 + 回程命令'),
    ('monitor', '飞行监控', '遥测解码 / 面板 / 历史缓冲'),
    ('params', '参数读写', '固件参数在线读写与持久化'),
    ('record', '记录回放', '板载日志下载、ULog 与 CSV 回放'),
    ('analysis', '频谱分析', '频谱 / 阶跃 / 选区统计'),
    ('alarm', '报警引擎', '规则阈值与事件历史'),
    ('diag', '诊断维护', 'DBG 控制台 / 黑匣子 / 原始字节'),
    ('calib', '磁标定', '磁标定向导与评估'),
):
    PL.HOST.register_builtin(_mid, _name, _desc)
PL.HOST.load_dirs(load_config().get('plugins_enabled', {}))


@app.get('/api/plugins')
def api_plugins():
    """@brief 插件清单：manifest + 启停 + 来源路径（信任边界可见）"""
    return {'ok': True, 'plugins': PL.HOST.describe(),
            'dirs': {'repo': str(PL.REPO_PLUGINS),
                     'user': str(PL.user_plugins_dir())}}


@app.post('/api/plugins/{mid}/enable')
def api_plugin_enable(mid: str):
    ok, msg = PL.HOST.set_enabled(mid, True, set(core.modules) if core else set())
    if not ok:
        return _err(msg, 403)
    update_config({mid: True}, section='plugins_enabled')
    return {'ok': True, 'id': mid, 'enabled': True}


@app.post('/api/plugins/{mid}/disable')
def api_plugin_disable(mid: str):
    ok, msg = PL.HOST.set_enabled(mid, False, set())
    if not ok:
        return _err(msg, 404)
    update_config({mid: False}, section='plugins_enabled')
    return {'ok': True, 'id': mid, 'enabled': False}


@app.get('/api/widgets')
def api_widgets():
    """@brief 面板清单：内置扫目录 + 插件声明，前端据此动态 import（丢文件即扩展）"""
    builtin = []
    wdir = WEB_DIR / 'js' / 'widgets'
    if wdir.is_dir():
        for f in sorted(wdir.glob('*.js')):
            builtin.append({'id': f.stem, 'url': f'/js/widgets/{f.name}',
                            'source': 'builtin'})
    return {'ok': True, 'widgets': PL.HOST.widgets(builtin)}


@app.api_route('/api/ext/{mid}/{sub:path}', methods=['GET', 'POST', 'PUT', 'DELETE'])
async def api_ext(mid: str, sub: str, request: Request):
    """@brief 插件接口分发：query + JSON body 合并成 req，handler(req, core) -> dict"""
    body = {}
    if request.method in ('POST', 'PUT'):
        try:
            body = await request.json()
        except Exception:
            body = {}
    req = {**dict(request.query_params), **(body if isinstance(body, dict) else {})}
    out, msg = await run_in_threadpool(PL.HOST.dispatch, mid, sub, request.method, req, core)
    if out is None:
        return _err(msg, 404)
    return {'ok': True, **(out if isinstance(out, dict) else {'result': out})}


# 插件静态资源必须先于 '/'  catch-all 挂载
for _p in PL.HOST.describe():
    _web = Path(_p['path']) / 'web' if _p['path'] else None
    if _web and _web.is_dir():
        app.mount(f'/plugins/{_p["id"]}',
                  StaticFiles(directory=str(_web), html=True),
                  name=f'plugin_{_p["id"]}')


twin.install(app)
from .pilot import install as install_pilot
pilot = install_pilot(sys.modules[__name__])
from .assistant.routes import install as install_pi
agent_hub = install_pi(sys.modules[__name__])
app.mount('/', StaticFiles(directory=str(WEB_DIR), html=True), name='web')


# 前端是无构建的 ES 模块，文件名不带版本号；WebView2 桌面窗和浏览器各自缓存，
# 不声明 no-cache 时桌面窗会一直用旧 JS/CSS，看起来和浏览器"不一样"。
# no-cache = 每次带 ETag/Last-Modified 回源校验，没变就 304：既保证新鲜又省流量。
@app.middleware('http')
async def _web_no_cache(request, call_next):
    resp = await call_next(request)
    p = request.url.path
    if request.method == 'GET' and (p == '/' or p.endswith('.html')
                                    or p.startswith(('/js/', '/css/', '/twin-assets/', '/api/twin/'))):
        resp.headers['Cache-Control'] = 'no-cache'
    return resp


# ---------- 启动 ----------
def resolve_ports(args, cfg: dict) -> dict:
    """@brief 端口解析：auto 时优先沿用上次端口块（重启不换口，外部配置不失效），
    上次块被占才整体顺延避让，并把结果写回配置"""
    if str(args.udp).lower() == 'auto':
        # 只有 cmd 是 LinkHub 自己要绑定的收包口；local/assistant/broadcast 都是
        # 发送目的口——助手绑在 assistant 口上是正常状态，不能因它被占就整组顺延。
        base = int(cfg.get('udp_base', 19000))
        last = cfg.get('udp_last') or []
        cands = []
        if len(last) == 4 and all(isinstance(x, int) for x in last):
            cands.append(tuple(last))
        cands += [tuple(range(b, b + 4)) for b in range(base, base + 40)]
        block = next((blk for blk in cands if discovery.udp_port_free(blk[0])),
                     cands[-1])
        # 约定顺序：回程入口在起始端口，其余顺延（便于外部固定配置）
        udp_cmd, udp_local, udp_broadcast, udp_assistant = block
    else:
        base = int(args.udp)
        udp_cmd, udp_local, udp_broadcast, udp_assistant = (
            base, base + 1, base + 2, base + 3)
    if str(args.http_port).lower() == 'auto':
        http_port = next(p for p in range(cfg.get('http_port', 8092), 8200)
                         if discovery.tcp_port_free(p))
    else:
        http_port = int(args.http_port)
    return {'udp_local': udp_local, 'udp_assistant': udp_assistant,
            'udp_broadcast': udp_broadcast, 'udp_cmd': udp_cmd,
            'http_port': http_port}


def serial_protocol(protocol: str | None, cfg: dict) -> str:
    selected = protocol or cfg.get('protocol')
    return selected if selected in PROTOCOLS else 'anocom'


def resolve_serial(args, cfg: dict) -> tuple[str, dict]:
    """@brief 串口解析：auto 时探测选口，返回 (端口, 探测证据)"""
    if args.port is None:
        return '', {'reason': '以离线模式启动'}
    if str(args.port).lower() != 'auto':
        return args.port, {'reason': '命令行指定'}
    last = cfg.get('port')
    protocol = serial_protocol(getattr(args, 'protocol', None), cfg)
    if last:
        probe = discovery.probe_port(last, args.baud, protocol=protocol)
        if probe.get('fps', 0) > 0:
            return last, {'reason': f'沿用上次端口（{probe["fps"]} fps）', **probe}
    picked = discovery.auto_pick_port(args.baud, protocol=protocol)
    return picked['port'] or '', {'reason': picked['reason'],
                                  'candidates': picked['candidates']}


def build_parser(description: str = 'UniGNC LinkHub（AnoCom / MAVLink 链路中枢）',
                 default_host: str = '127.0.0.1') -> argparse.ArgumentParser:
    """@brief 服务、pywebview 桌面版与 Tauri 内置服务共用的命令行参数"""
    ap = argparse.ArgumentParser(description=description)
    ap.add_argument('--port', default='auto',
                    help="串口名或 auto（自动探测帧率选口，默认 auto）")
    ap.add_argument('--offline', dest='port', action='store_const', const=None,
                    help='启动时跳过串口探测，仍可在界面手动连接')
    ap.add_argument('--baud', type=int, help='串口波特率，默认沿用上次选择')
    ap.add_argument('--protocol', choices=PROTOCOLS, help='串口输入协议，默认沿用上次选择')
    ap.add_argument('--host', default=default_host,
                    help='HTTP 监听地址；0.0.0.0 允许局域网访问界面')
    ap.add_argument('--http-port', default='auto', help='HTTP 端口或 auto')
    ap.add_argument('--udp', default='auto',
                    help='UDP 基准端口或 auto（自动分配 4 个连续端口）')
    ap.add_argument('--udp-local', type=int, default=None, help='覆盖本机 GCS 端口')
    ap.add_argument('--udp-assistant', type=int, default=None, help='覆盖本机匿名助手端口')
    ap.add_argument('--udp-broadcast', type=int, default=None, help='覆盖局域网广播端口')
    ap.add_argument('--udp-cmd', type=int, default=None, help='覆盖回程命令端口')
    ap.add_argument('--udp-unicast', default=None,
                    help='定向单播 UDP 转发目标列表（逗号分隔 ip:port），覆盖配置 udp_unicast_targets')
    ap.add_argument('--access-mode', choices=['paired', 'open'], default=None,
                    help='访问权限模式：paired=默认配对安全模式 / open=开放全部读写与操控权限（仅限可信网络）')
    ap.add_argument('--profile', default=None,
                    choices=list(M.PROFILES.keys()),
                    help='运行模式：relay-only=纯中转 / monitor=地面站监控 / full=全功能')
    ap.add_argument('--modules', default=None,
                    help='直接指定模块列表（逗号分隔），优先于 --profile')
    ap.add_argument('--no-broadcast', action='store_true')
    ap.add_argument('--agg-ms', type=float, default=10.0)
    ap.add_argument('--poll-ms', type=float, default=1.0)
    ap.add_argument('--open-browser', action='store_true',
                    help='服务就绪后用系统默认浏览器打开界面（浏览器版启动器用）')
    ap.add_argument('--mirror-local',type=int,help='机载端仅接收同机 LinkHub 的 UDP 遥测，禁止实机控制')
    ap.add_argument('--gateway-serial', help='机载 CH343 的 USB 序列号，防止重枚举后误接设备')
    ap.add_argument('--gateway', action='store_true', help='机载网关，局域网写入强制配对，允许已配对操作者管理本机 USB 台架')
    ap.add_argument('--open-pilot', action='store_true', help='在系统浏览器打开真遥控训练页，保持待机')
    ap.add_argument('--open-twin', action='store_true', help='在系统浏览器打开飞行数字孪生工作台')
    return ap


def bootstrap(args, *, log=print) -> dict:
    """@brief 统一启动流程：解析端口与串口、建 LinkCore、套模块、启链路与 MAVLink 出口、写回配置

    @param args 由 build_parser() 解析出的参数
    @param log  启动信息输出函数（无控制台宿主传入安全打印）
    @return {'http_port', 'port', 'evidence', 'modules', 'rejected'}
    @note  server.main 与 app.py 共用这一份，避免两处各写一遍后漂移
           （此前 app.py 不写 udp_last，重启后 UDP 端口块会换掉）。
    """
    global core
    runtime['gateway'] = bool(getattr(args,'gateway',False))
    mirror=getattr(args,'mirror_local',None)
    if mirror is not None and (not runtime['gateway'] or args.port is not None or not 1024<=mirror<=65535):
        raise RuntimeError('只读镜像需 --gateway --offline 和有效的本机 UDP 端口')
    if not _pairing_code():
        raise RuntimeError('无法初始化 LinkHub 配对，请检查配置目录权限')
    if runtime['gateway']:
        if not args.gateway_serial or args.port=='auto':
            raise RuntimeError('机载网关必须指定 --gateway-serial 及 --port 或 --offline')
        runtime['gateway_serial']=args.gateway_serial
        args.baud,args.protocol=4000000,'anocom'
        args.no_broadcast=True
    cfg = load_config()
    mode = args.access_mode or cfg.get('access_mode') or 'paired'
    if mode not in ('paired', 'open'):
        raise ValueError(f'不支持的 access_mode: {mode}')
    runtime['access_mode'] = mode
    unicast_raw = args.udp_unicast.split(',') if args.udp_unicast else cfg.get('udp_unicast_targets', [])
    unicast_targets = parse_unicast_targets(unicast_raw)
    if args.baud is None:
        args.baud = int(cfg.get('baud') or 921600)
    ports = resolve_ports(args, cfg)
    for key in ('udp_local', 'udp_assistant', 'udp_broadcast', 'udp_cmd'):
        override = getattr(args, key, None)
        if override:
            ports[key] = override

    port, evidence = resolve_serial(args, cfg)
    protocol = serial_protocol(args.protocol, cfg)
    runtime['http_port'] = ports['http_port']
    runtime['host'] = args.host
    runtime['config'] = cfg

    core = LinkCore(
        port=port or 'auto', baud=args.baud,
        udp_local=ports['udp_local'], udp_assistant=ports['udp_assistant'],
        udp_broadcast=ports['udp_broadcast'], udp_cmd=ports['udp_cmd'],
        enable_broadcast=not args.no_broadcast,
        agg_ms=args.agg_ms, poll_ms=args.poll_ms, protocol=protocol,
        udp_unicast=unicast_targets, open_uplink=_open_access())

    core.gateway = runtime['gateway']
    if mirror:
        core.mirror=mirror
        core.port=f'UDP · {mirror}'
    core.gateway_serial = runtime.get('gateway_serial')
    # 模块：命令行 > 配置 > 默认全功能
    if args.modules:
        wanted = [m.strip() for m in args.modules.split(',') if m.strip()]
    elif args.profile:
        wanted = M.profile_modules(args.profile)
    elif cfg.get('modules'):
        wanted = list(cfg['modules'])
    else:
        wanted = M.profile_modules('full')
    mod_result = core.set_modules(wanted)
    if 'alarm' in core.modules:
        core.enable_alarms()

    if port or mirror:
        try:
            core.start()
        except Exception as exc:
            if core.gateway:
                raise
            log(f'链路启动失败（界面仍可用，可稍后在网页里切换串口）: {exc}')
    if mirror:
        evidence={'reason':'同机 UDP 只读镜像，不打开飞控串口'}
    PL.HOST.sync_modules(set(core.modules))
    sync_mavlink()

    update_config({'port': port or cfg.get('port', ''), 'baud': args.baud, 'protocol': protocol,
                 'http_port': ports['http_port'],
                 'udp_base': ports['udp_cmd'],
                 'udp_last': [ports['udp_cmd'], ports['udp_local'],
                              ports['udp_broadcast'], ports['udp_assistant']],
                 'udp_local': ports['udp_local'], 'udp_assistant': ports['udp_assistant'],
                 'udp_broadcast': ports['udp_broadcast'], 'udp_cmd': ports['udp_cmd'],
                 'udp_unicast_targets': [f'{ip}:{port}' for ip, port in core.udp_unicast],
                 'access_mode': runtime['access_mode'],
                 'modules': mod_result['modules'], 'profile': args.profile or ''})

    log(f"LinkHub {APP_VERSION} | 串口 {port or '未连接'}@{args.baud} | "
        f"UDP local={ports['udp_local']} assistant={ports['udp_assistant']} "
        f"broadcast={ports['udp_broadcast']} cmd={ports['udp_cmd']}")
    log(f"选口依据: {evidence.get('reason', '')}")
    log(f"功能模块: {', '.join(mod_result['modules'])}"
        + (f"（被拒绝: {mod_result['rejected']}）" if mod_result['rejected'] else ''))
    for url in discovery.advertise_urls(ports['http_port'], args.host):
        log(f'  界面 {url}')
    log(f"  API  http://127.0.0.1:{ports['http_port']}/api/status")
    return {'http_port': ports['http_port'], 'port': port, 'evidence': evidence,
            'modules': mod_result['modules'], 'rejected': mod_result['rejected']}


def setup_logging() -> None:
    """@brief 服务日志轮转：5MB×3 份，跟配置同目录；有控制台时同时输出到控制台"""
    from logging.handlers import RotatingFileHandler
    logp = _config_path().parent / 'service.log'
    logp.parent.mkdir(parents=True, exist_ok=True)
    handlers: list[logging.Handler] = [RotatingFileHandler(
        logp, maxBytes=5 * 1024 * 1024, backupCount=3, encoding='utf-8')]
    if sys.stderr is not None:
        handlers.append(logging.StreamHandler())
    logging.basicConfig(level=logging.INFO, handlers=handlers,
                        format='%(asctime)s %(levelname)s %(name)s %(message)s')


def make_server(host: str, port: int):
    """@brief 建 uvicorn 服务对象并登记到 runtime，供 /api/shutdown 让它退出"""
    import uvicorn
    # timeout_graceful_shutdown：退出时最多等 2 s 未完成的连接（例如浏览器异常断开留下的
    # 半开连接、正在回源的瓦片请求），超时直接关闭，避免桌面壳 3 s 后强杀
    server = uvicorn.Server(uvicorn.Config(app, host=host, port=port, proxy_headers=False,
                                           log_level='warning', log_config=None,
                                           timeout_graceful_shutdown=2))
    runtime['server'] = server
    return server


def main() -> int:
    args = build_parser().parse_args()
    setup_logging()
    info = bootstrap(args, log=lambda m: print(m, flush=True))
    if args.open_browser or args.open_twin or args.open_pilot:
        # 浏览器版：控制台是可见的服务管理器（关控制台即停服务释放串口），
        # 界面交给系统浏览器——标签页/多窗口/开发者工具/扩展全都可用
        import webbrowser
        url = f'http://127.0.0.1:{info["http_port"]}/'
        if args.open_pilot:
            url += 'twin.html?source=pilot'
        elif args.open_twin:
            url += 'twin.html'
        threading.Timer(1.2, webbrowser.open, args=(url,)).start()
    server = make_server(args.host, info['http_port'])
    try:
        server.run()
    finally:
        _stop_runtime()          # Ctrl+C、/api/shutdown 或异常退出都先关录制与串口
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
