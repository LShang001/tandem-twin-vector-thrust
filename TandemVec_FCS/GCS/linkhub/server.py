# -*- coding: utf-8 -*-
"""LinkHub 服务：REST + WebSocket + 静态前端，功能按模块开关挂载。

@file    linkhub/server.py
@module  GCS/LinkHub（链路中枢）HTTP 服务
@brief   把 LinkCore 的能力按模块暴露成 REST/WS 接口并托管多页前端；
         串口、地址、端口都支持 auto（自动识别/自动避让）与运行时切换。
@details 输入：HTTP 请求、WS 连接；处理：调用 LinkCore 读写串口/UDP；
         输出：JSON 状态与遥测、10Hz WS 推送、静态页面。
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
import json
import logging
import os
import secrets
import struct
import subprocess
import tempfile
import time
import threading
from pathlib import Path
import sys
from typing import Literal

from fastapi import FastAPI, File, Request, UploadFile, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'server'))
import anocom  # noqa: E402
import params as pm  # noqa: E402

from .core import LinkCore  # noqa: E402
from . import discovery  # noqa: E402
from . import modules as M  # noqa: E402
from . import plugins as PL  # noqa: E402
from . import mavlink_out as MAV  # noqa: E402
from .mavlink_input import PROTOCOLS

WEB_DIR = Path(__file__).resolve().parent / 'web'


def _app_data_dir() -> Path:
    """@brief 返回 LinkHub 用户可写数据目录。"""
    base = (os.environ.get('APPDATA') or os.environ.get('XDG_CONFIG_HOME')
            or str(Path.home() / '.config'))
    return Path(base) / 'UniGNC' / 'linkhub'


if getattr(sys, 'frozen', False):
    OUTPUT_DIR = _app_data_dir() / 'output'
else:
    OUTPUT_DIR = Path(__file__).resolve().parents[1] / 'output'
OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
APP_VERSION = '0.6.0'
app = FastAPI(title='UniGNC LinkHub', version=APP_VERSION)
core: LinkCore | None = None
runtime: dict = {'http_port': 8092, 'host': '127.0.0.1', 'config': {}}


# ---------- 配置 ----------
_config_lock = threading.RLock()
_link_lock = threading.Lock()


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


class ReplayReq(BaseModel):
    file: str
    speed: float = 0.5


class CalibStepReq(BaseModel):
    id: str


# ---------- 工具 ----------
def _err(msg: str, code: int = 400) -> JSONResponse:
    return JSONResponse({'ok': False, 'error': msg}, status_code=code)


def _need(mod: str):
    """@brief 模块门禁：没开就 403，并告诉用户去哪里开"""
    if core is None:
        return _err('LinkHub 未初始化', 503)
    if mod == 'params' and core.protocol == 'mavlink':
        return _err('当前串口使用 MAVLink，请通过 MAVLink 地面站读写参数', 409)
    if mod not in core.modules:
        info = M.MODULES.get(mod, {})
        return _err(f"模块「{info.get('name', mod)}」未启用（设置 → 功能模块里打开）", 403)
    return None


def _linked():
    """@brief 链路门禁"""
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
    got = core.request_many(
        [anocom.cmd_read_param_value(pid)], [anocom.FUNC_PARAM_WRITE_READ], timeout)
    return _param_value(got.get(anocom.FUNC_PARAM_WRITE_READ, []), pid)


# ---------- 基础 ----------
@app.get('/api/status')
def api_status():
    if core is None:
        return _err('LinkHub 未初始化', 503)
    st = core.status()
    st['version'] = APP_VERSION
    st['urls'] = discovery.advertise_urls(runtime['http_port'], runtime['host'])
    st['record'] = core.record_state()
    st['replay'] = core.replay_state()
    return {'ok': True, **st}


@app.get('/api/telemetry')
def api_telemetry():
    return {'ok': True, 'telemetry': core.telemetry() if core else {}}


@app.get('/api/functions')
def api_functions():
    return {'ok': True, 'functions': core.functions() if core else {}}


@app.get('/api/history')
def api_history(n: int = 600):
    """@brief 最近采样点（10Hz，最多 1200 点），供前端回填曲线"""
    if core is None:
        return {'ok': True, 'history': []}
    return {'ok': True, 'history': core.history(max(1, min(n, 1200)))}


@app.get('/api/discover')
def api_discover(probe: bool = False, baud: int = 921600,
                 protocol: Literal['anocom', 'mavlink'] | None = None):
    """@brief 环境发现：串口候选（可选实测帧率）、本机地址、端口占用"""
    busy = {core.port} if (core and core.running) else set()
    serials = discovery.list_serial_ports()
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
    return {'ok': True, 'ports': discovery.list_serial_ports()}


@app.get('/api/config')
def api_config_get():
    return {'ok': True, 'config': load_config(), 'path': str(_config_path())}


@app.post('/api/config')
async def api_config_set(cfg: dict):
    merged = update_config(cfg)
    if merged is None:
        return _err('配置保存失败', 500)
    return {'ok': True, 'config': merged, 'path': str(_config_path())}


@app.post('/api/link/connect')
def api_link_connect(req: ConnectReq):
    """@brief 切换串口并重连（切换后沿用原 UDP 端口与模块开关）"""
    with _link_lock:
        return _connect_link(req)


def _connect_link(req: ConnectReq):
    global core, mavout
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
            poll_ms=old.poll_ms if old else 1.0, protocol=protocol)
        if old:
            mods = sorted(old.modules)
            old.stop()
            stopped_old = True
            new_core.set_modules(mods)
        else:
            new_core.set_modules(M.profile_modules('full'))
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
        if core:
            core.stop()
    return {'ok': True, 'running': False}


# ---------- 模块 ----------
@app.get('/api/modules')
def api_modules():
    """@brief 全部功能模块、运行模式预设与当前启用状态"""
    state = core.modules_state() if core else {'enabled': [], 'all': M.describe()}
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
    val = _read_param(pid)
    if val is None:
        return _err(f'参数 {pid} 读取超时', 504)
    names = pm.expected_names()
    name = names[pid] if pid < len(names) else f'#{pid}'
    meta = pm.meta_for(name) or {}
    return {'ok': True, 'id': pid, 'name': name, 'value': val,
            'is_float': pm.is_float_name(name),
            'group': meta.get('group', ''), 'unit': meta.get('unit', ''),
            'min': meta.get('min'), 'max': meta.get('max')}


@app.post('/api/param/{pid}')
def api_param_set(pid: int, req: ParamSetReq):
    """@brief 写参数：先过包线再下发

    @note 固件侧只拒 NaN/Inf、不做范围校验，超范围值会真的写进 RAM 并立刻
          生效（例如直接改掉控制权限），所以包线必须在上位机拦。
    """
    gate = _need('params') or _linked()
    if gate:
        return gate
    names = pm.expected_names()
    name = names[pid] if pid < len(names) else f'#{pid}'
    meta = pm.meta_for(name) or {}
    if 'min' in meta and 'max' in meta:
        if req.value < meta['min'] or req.value > meta['max']:
            return _err(
                f'{name}={req.value} 超出包线 [{meta["min"]}, {meta["max"]}]，未发送')
    is_float = req.is_float if req.is_float is not None else pm.is_float_name(name)
    frame = anocom.cmd_write_param(pid, req.value, is_float)
    got = core.request_many([frame], [anocom.FUNC_PARAM_WRITE_READ], 1.0)
    readback = _param_value(got.get(anocom.FUNC_PARAM_WRITE_READ, []), pid)
    return {'ok': readback is not None, 'id': pid, 'name': name,
            'value': readback, 'requested': req.value}


@app.get('/api/params/scan')
def api_param_scan(start: int = 0, end: int = -1, batch: int = 24):
    gate = _need('params') or _linked()
    if gate:
        return gate
    names = pm.expected_names()
    end = len(names) if end < 0 or end > len(names) else end
    end = min(end, len(names))
    out = {}
    pid = start
    while pid < end:
        chunk = list(range(pid, min(pid + batch, end)))
        frames = [anocom.cmd_read_param_value(i) for i in chunk]
        got = core.request_many(frames, [anocom.FUNC_PARAM_WRITE_READ], 1.6,
                                expect=len(chunk))
        replies = got.get(anocom.FUNC_PARAM_WRITE_READ, [])
        for i in chunk:
            v = _param_value(replies, i)
            if v is not None:
                out[i] = v
        pid += batch
    items = []
    for i in sorted(out):
        name = names[i]
        meta = pm.meta_for(name) or {}
        items.append({'id': i, 'name': name, 'value': out[i],
                      'group': meta.get('group', ''), 'unit': meta.get('unit', ''),
                      'min': meta.get('min'), 'max': meta.get('max')})
    return {'ok': True, 'read': len(items), 'requested': end - start, 'params': items}


@app.post('/api/params/restore')
def api_param_restore():
    gate = _need('params') or _linked()
    if gate:
        return gate
    core.send_raw(anocom.cmd_param_restore_defaults())
    return {'ok': True, 'note': '已发恢复默认请求'}


@app.post('/api/params/save')
def api_param_save():
    gate = _need('params') or _linked()
    if gate:
        return gate
    core.send_raw(anocom.cmd_param_save())
    return {'ok': True, 'note': '固件只回校验帧、不写 Flash；持久化请到诊断页 DBG 发 param save'}


# ---------- 分析 ----------
@app.get('/api/analysis/channels')
def api_channels(min_len: int = 20):
    gate = _need('analysis')
    if gate:
        return gate
    return {'ok': True, 'channels': core.hist_channels(min_len)}


@app.get('/api/analysis/series')
def api_series(channels: str = '', n: int = 2000):
    """@brief 取若干通道的历史点：channels 用逗号分隔"""
    gate = _need('monitor')
    if gate:
        return gate
    names = [c for c in (channels or '').split(',') if c]
    return {'ok': True, 'series': core.hist_series(names, max(1, min(n, 20000)))}


@app.get('/api/analysis/spectrum')
def api_spectrum(channel: str, nperseg: int = 256):
    gate = _need('analysis')
    if gate:
        return gate
    from spectrum import spectrum_summary
    series = core.hist_raw(channel)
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
    chans = {n: core.hist_raw(n) for n in names}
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
    series = core.hist_raw(channel)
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
    series = core.hist_raw(channel)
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
    cmd = core.hist_raw(cmd_ch)
    fb = core.hist_raw(fb_ch)
    if len(cmd) < 20 or len(fb) < 20:
        return _err(f'通道样本不足：{cmd_ch}={len(cmd)} {fb_ch}={len(fb)}')
    try:
        out = analyze_pair(cmd, fb, min_delta=min_delta, window_s=window_s)
    except Exception as exc:
        return _err(f'阶跃分析失败: {exc}')
    waves = {n: [[t, v] for t, v in core.hist_raw(n)[-4000:]]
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
    return {'ok': True, 'files': list_recordings(str(OUTPUT_DIR)),
            'state': core.record_state(), 'replay': core.replay_state()}


@app.post('/api/record/start')
def api_record_start(req: RecordReq):
    gate = _need('record') or _linked()
    if gate:
        return gate
    fn = req.file or f'rec_{time.strftime("%Y%m%d_%H%M%S")}.csv'
    core.record_start(str(OUTPUT_DIR / Path(fn).name))
    return {'ok': True, **core.record_state()}


@app.post('/api/record/stop')
def api_record_stop():
    gate = _need('record')
    if gate:
        return gate
    core.record_stop()
    return {'ok': True, **core.record_state()}


@app.post('/api/record/replay')
def api_record_replay(req: ReplayReq):
    gate = _need('record')
    if gate:
        return gate
    p = Path(req.file)
    path = p if p.is_absolute() else (OUTPUT_DIR / p.name)
    try:
        return {'ok': True, **core.replay_start(str(path), req.speed)}
    except Exception as exc:
        return _err(f'回放失败: {exc}')


@app.post('/api/record/replay_stop')
def api_record_replay_stop():
    gate = _need('record')
    if gate:
        return gate
    core.replay_stop()
    return {'ok': True, **core.replay_state()}


@app.post('/api/record/upload')
async def api_record_upload(file: UploadFile = File(...)):
    """@brief 上传日志（tlog/bin/csv）到录制目录，供回放使用"""
    gate = _need('record')
    if gate:
        return gate
    name = Path(file.filename or 'upload.log').name
    safe = ''.join(c for c in name if c.isalnum() or c in '._-') or 'upload.log'
    dest = OUTPUT_DIR / safe
    n = 1
    while dest.exists():
        dest = OUTPUT_DIR / f'{Path(safe).stem}_{n}{Path(safe).suffix}'
        n += 1
    size = 0
    try:
        with dest.open('wb') as f:
            while True:
                chunk = await file.read(1 << 20)
                if not chunk:
                    break
                f.write(chunk)
                size += len(chunk)
    except Exception as exc:
        return _err(f'上传失败: {exc}', 500)
    return {'ok': True, 'name': dest.name, 'bytes': size}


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
        return {'ok': True, **core.calib_step(req.id)}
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
    return {'ok': True, **core.alarms_state()}


@app.post('/api/alarms/clear')
def api_alarms_clear():
    if core:
        core.alarms_clear()
    return {'ok': True}


# ---------- 写保护 / 配对码 ----------
# 非回环来源的写操作（POST/PUT/DELETE /api/*）要带配对码；回环（本机界面/CLI）豁免。
# 读操作全开放：监控数据本来就要给局域网看。配对码在设置页本机可见、可复制。
def _pairing_code() -> str | None:
    with _config_lock:
        code = load_config().get('pairing_code')
        if not code:
            code = str(secrets.randbelow(900000) + 100000)
            if update_config({'pairing_code': code}) is None:
                return None
        return code


def _write_guard(request: Request):
    cfg = load_config()
    if cfg.get('write_protect', True) is False:
        return None
    host = request.client.host if request.client else ''
    if host in ('127.0.0.1', '::1', 'localhost'):
        return None
    if request.headers.get('x-linkhub-code', '') == cfg.get('pairing_code'):
        return None
    return JSONResponse({'ok': False, 'error': '非回环写操作需要配对码（本机设置页可见）'},
                        status_code=403)


@app.middleware('http')
async def _write_protect(request: Request, call_next):
    if (request.method in ('POST', 'PUT', 'DELETE')
            and request.url.path.startswith('/api/')):
        g = _write_guard(request)
        if g is not None:
            return g
    return await call_next(request)


@app.get('/api/pairing')
def api_pairing(request: Request):
    """@brief 配对码与写保护开关：仅回环可看，避免局域网读走写权限"""
    host = request.client.host if request.client else ''
    if host not in ('127.0.0.1', '::1', 'localhost'):
        return _err('配对码仅本机可看', 403)
    code = _pairing_code()
    if code is None:
        return _err('配对码保存失败', 500)
    return {'ok': True, 'code': code,
            'enabled': load_config().get('write_protect', True)}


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
                                capture_output=True, timeout=8)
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
    for route in app.routes:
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


# ---------- 原始帧 ----------
@app.post('/api/raw')
def api_raw(req: RawReq):
    gate = _linked()
    if gate:
        return gate
    try:
        data = bytes.fromhex(req.hex.replace(' ', ''))
    except ValueError:
        return _err('hex 格式错误')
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
    frame = core.send_func(req.func, payload)
    return {'ok': True, 'frame': frame.hex(' ')}


# ---------- WebSocket ----------
@app.websocket('/ws')
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    try:
        while True:
            st = core.status() if core else {'running': False}
            st['version'] = APP_VERSION
            st['urls'] = discovery.advertise_urls(runtime['http_port'], runtime['host'])
            st['record'] = core.record_state() if core else {'on': False}
            st['replay'] = core.replay_state() if core else {'on': False}
            payload = {
                'type': 'tick',
                'ts': round(time.time(), 3),
                'status': st,
                'telemetry': core.telemetry() if core else {},
                'functions': core.functions() if core else {},
                'alarms': (core.alarms_state() if (core and 'alarm' in core.modules)
                           else None),
                'dbg': (core.dbg_lines(60) if (core and core.mode == 'dbg') else None),
            }
            await ws.send_text(json.dumps(payload, ensure_ascii=False))
            PL.HOST.tick(payload)
            await asyncio.sleep(0.1)
    except WebSocketDisconnect:
        return
    except Exception:
        return


# ---------- 插件层 ----------
# builtin 适配器：把现有端点组登记成统一 manifest，路由仍走上面的原实现。
for _mid, _name, _desc in (
    ('relay', '链路中转', '串口独占 + 三路 UDP 分发 + 回程命令'),
    ('monitor', '飞行监控', '遥测解码 / 面板 / 历史缓冲'),
    ('params', '参数读写', '固件参数在线读写与持久化'),
    ('record', '记录回放', 'CSV 记录与回放灌数据'),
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
    out, msg = PL.HOST.dispatch(mid, sub, request.method, req, core)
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


app.mount('/', StaticFiles(directory=str(WEB_DIR), html=True), name='web')


# 前端是无构建的 ES 模块，文件名不带版本号；WebView2 桌面窗和浏览器各自缓存，
# 不声明 no-cache 时桌面窗会一直用旧 JS/CSS，看起来和浏览器"不一样"。
# no-cache = 每次带 ETag/Last-Modified 回源校验，没变就 304：既保证新鲜又省流量。
@app.middleware('http')
async def _web_no_cache(request, call_next):
    resp = await call_next(request)
    p = request.url.path
    if request.method == 'GET' and (p == '/' or p.endswith('.html')
                                    or p.startswith(('/js/', '/css/'))):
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


def main() -> int:
    global core, runtime
    ap = argparse.ArgumentParser(description='UniGNC LinkHub（AnoCom / MAVLink 链路中枢）')
    ap.add_argument('--port', default='auto',
                    help="串口名或 auto（自动探测帧率选口，默认 auto）")
    ap.add_argument('--offline', dest='port', action='store_const', const=None,
                    help='启动时跳过串口探测，仍可在界面手动连接')
    ap.add_argument('--baud', type=int, help='串口波特率，默认沿用上次选择')
    ap.add_argument('--protocol', choices=PROTOCOLS, help='串口输入协议，默认沿用上次选择')
    ap.add_argument('--host', default='127.0.0.1',
                    help='HTTP 监听地址；0.0.0.0 允许局域网访问界面')
    ap.add_argument('--http-port', default='auto', help='HTTP 端口或 auto')
    ap.add_argument('--udp', default='auto',
                    help='UDP 基准端口或 auto（自动分配 4 个连续端口）')
    ap.add_argument('--udp-local', type=int, default=None, help='覆盖本机 GCS 端口')
    ap.add_argument('--udp-assistant', type=int, default=None, help='覆盖本机匿名助手端口')
    ap.add_argument('--udp-broadcast', type=int, default=None, help='覆盖局域网广播端口')
    ap.add_argument('--udp-cmd', type=int, default=None, help='覆盖回程命令端口')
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
    args = ap.parse_args()

    cfg = load_config()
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
        agg_ms=args.agg_ms, poll_ms=args.poll_ms, protocol=protocol)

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

    if port:
        try:
            core.start()
        except Exception as exc:
            print(f'链路启动失败（界面仍可用，可稍后在网页里切换串口）: {exc}', flush=True)
    sync_mavlink()

    update_config({'port': port or cfg.get('port', ''), 'baud': args.baud, 'protocol': protocol,
                 'http_port': ports['http_port'],
                 'udp_base': ports['udp_cmd'],
                 'udp_last': [ports['udp_cmd'], ports['udp_local'],
                              ports['udp_broadcast'], ports['udp_assistant']],
                 'udp_local': ports['udp_local'], 'udp_assistant': ports['udp_assistant'],
                 'udp_broadcast': ports['udp_broadcast'], 'udp_cmd': ports['udp_cmd'],
                 'modules': mod_result['modules'], 'profile': args.profile or ''})

    print(f"LinkHub {APP_VERSION} | 串口 {port or '未连接'}@{args.baud} | "
          f"UDP local={ports['udp_local']} assistant={ports['udp_assistant']} "
          f"broadcast={ports['udp_broadcast']} cmd={ports['udp_cmd']}", flush=True)
    print(f"选口依据: {evidence.get('reason', '')}", flush=True)
    print(f"功能模块: {', '.join(mod_result['modules'])}"
          + (f"（被拒绝: {mod_result['rejected']}）" if mod_result['rejected'] else ''),
          flush=True)
    for url in discovery.advertise_urls(ports['http_port'], args.host):
        print(f'  界面 {url}', flush=True)
    print(f"  API  http://127.0.0.1:{ports['http_port']}/api/status", flush=True)

    import uvicorn
    if args.open_browser:
        # 浏览器版：控制台是可见的服务管理器（关控制台即停服务释放串口），
        # 界面交给系统浏览器——标签页/多窗口/开发者工具/扩展全都可用
        import threading
        import webbrowser
        url = f'http://127.0.0.1:{ports["http_port"]}/'
        threading.Timer(1.2, webbrowser.open, args=(url,)).start()
    # 服务日志轮转：5MB×3 份，跟配置同目录；控制台仍可见（壳/控制台是生命周期负责人）
    import logging
    from logging.handlers import RotatingFileHandler
    logp = _config_path().parent / 'service.log'
    logging.basicConfig(
        level=logging.INFO,
        handlers=[RotatingFileHandler(logp, maxBytes=5 * 1024 * 1024,
                                      backupCount=3, encoding='utf-8'),
                  logging.StreamHandler()],
        format='%(asctime)s %(levelname)s %(name)s %(message)s')
    uvicorn.run(app, host=args.host, port=ports['http_port'], log_level='warning',
                log_config=None)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
