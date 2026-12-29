# -*- coding: utf-8 -*-
"""LinkHub 命令行：Agent 可直接调用，做状态查询、参数读写、原始帧发送。

@file    linkhub/cli.py
@module  GCS/LinkHub（链路中枢）CLI
@brief   一条命令走完发现/状态/参数/发送；默认连本机运行的 LinkHub 服务，
         也可用 --url 连远端。服务没起来时 discover 走本地探测。
@details 输入：子命令与参数；处理：HTTP 调 /api/*，或本地 discovery；
         输出：终端表格或 JSON（--json）。
@theory  N/A（运维入口）
@ref     linkhub/README.md
@frame   N/A
@units   见输出字段
@note    只看不改的命令不需要串口；param/send 需要 LinkHub 已在跑并占着串口。
用法：
    py -3.12 -m linkhub.cli discover --probe
    py -3.12 -m linkhub.cli status --json
    py -3.12 -m linkhub.cli param get att_roll.kp
    py -3.12 -m linkhub.cli param set att_roll.kp 4.25
    py -3.12 -m linkhub.cli watch --seconds 5
    py -3.12 -m linkhub.cli send 00 --payload '01 02'
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path
from urllib import error, request

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'server'))
from . import discovery  # noqa: E402


def _default_url() -> str:
    """默认服务地址：优先读本机配置的 http_port（Tauri 壳用 8093），读不到才用 8092。

    @note 以前写死 8092，壳起在 8093 时 CLI 全部命令都连不上，属于实测踩过的坑。
    """
    try:
        p = Path(os.environ.get('APPDATA', '')) / 'UniGNC' / 'linkhub' / 'config.json'
        cfg = json.loads(p.read_text(encoding='utf-8'))
        port = int(cfg.get('http_port') or 0)
        if port:
            return f'http://127.0.0.1:{port}'
    except Exception:
        pass
    return 'http://127.0.0.1:8092'


DEFAULT_URL = _default_url()

# 远端写保护配对码（--code）；回环不需要
_CODE = ''


def _headers() -> dict:
    h = {'Content-Type': 'application/json'}
    if _CODE:
        h['X-LinkHub-Code'] = _CODE
    return h


def _get(url: str, path: str, timeout: float = 5.0):
    req = request.Request(url.rstrip('/') + path, headers=_headers())
    with request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode('utf-8'))


def _post(url: str, path: str, body: dict | None = None, timeout: float = 10.0):
    data = json.dumps(body or {}).encode('utf-8')
    req = request.Request(url.rstrip('/') + path, data=data,
                          headers=_headers())
    try:
        with request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode('utf-8'))
    except error.HTTPError as exc:
        payload = exc.read().decode('utf-8', 'ignore')
        try:
            return json.loads(payload)
        except Exception:
            return {'ok': False, 'error': payload}


def _print(obj, as_json: bool) -> None:
    if as_json:
        print(json.dumps(obj, ensure_ascii=False, indent=2))
        return
    if isinstance(obj, dict) and obj.get('ok') is False:
        print(f"✗ {obj.get('error', '未知错误')}")
        return
    print(json.dumps(obj, ensure_ascii=False, indent=2))


# ---------- 子命令 ----------
def cmd_discover(a) -> int:
    try:
        query = f'probe={str(a.probe).lower()}&baud={a.baud}'
        if a.protocol:
            query += '&protocol=' + a.protocol
        data = _get(a.url, '/api/discover?' + query)
    except Exception:
        data = None
    if data is None:
        # 服务未运行：本地探测
        serials = discovery.list_serial_ports()
        if a.probe:
            for item in serials:
                item.update(discovery.probe_port(item['device'], a.baud, protocol=a.protocol or 'anocom'))
        data = {'ok': True, 'serial': serials, 'ipv4': discovery.local_ipv4s(),
                'http_port': None, 'config_path': '(服务未运行，本地探测)'}
    if a.json:
        _print(data, True)
        return 0
    print('串口:')
    for it in data.get('serial', []):
        fps = it.get('fps')
        tag = f"{fps} fps" if isinstance(fps, (int, float)) and fps >= 0 else '未探测'
        print(f"  {it['device']:<8} {tag:<10} {it.get('desc', '')}  {it.get('hwid', '')}")
    print('本机地址:')
    for it in data.get('ipv4', []):
        star = '*' if it.get('default_route') else ' '
        print(f"  {star} {it['ip']:<16} 广播 {it.get('broadcast', '')}")
    if data.get('http_port'):
        print(f"界面端口: {data['http_port']}  配置: {data.get('config_path', '')}")
    return 0


def cmd_status(a) -> int:
    try:
        data = _get(a.url, '/api/status')
    except Exception as exc:
        print(f'✗ 连不上 LinkHub（{a.url}）: {exc}')
        return 1
    if a.json:
        _print(data, True)
        return 0
    print(f"版本 {data.get('version')}  串口 {data.get('port')}@{data.get('baud')}  "
          f"运行 {data.get('running')}  在线 {data.get('uptime_s')} s")
    print(f"帧率 {data.get('fps')} fps（平均 {data.get('fps_avg')}）  "
          f"帧 {data.get('frames_total')}  校验失败 {data.get('bad_total')}  "
          f"回程 {data.get('cmd_written')}")
    udp = data.get('udp', {})
    print(f"UDP local={udp.get('local')} assistant={udp.get('assistant')} "
          f"broadcast={udp.get('broadcast')} cmd={udp.get('cmd')}")
    if data.get('last_error'):
        print(f"最近告警: {data['last_error']}")
    for url in data.get('urls', []):
        print(f"界面 {url}")
    return 0


def cmd_ports(a) -> int:
    data = _get(a.url, '/api/ports') if _alive(a.url) else {'ports': discovery.list_serial_ports()}
    if a.json:
        _print(data, True)
        return 0
    for it in data.get('ports', []):
        print(f"{it['device']:<8} {it.get('desc', '')}  {it.get('hwid', '')}")
    return 0


def cmd_watch(a) -> int:
    t0 = time.time()
    last = {}
    try:
        while a.seconds <= 0 or time.time() - t0 < a.seconds:
            tel = _get(a.url, '/api/telemetry').get('telemetry', {})
            st = _get(a.url, '/api/status')
            euler = tel.get('3', {})
            alt = tel.get('5', {})
            vel = tel.get('7', {})
            mode = tel.get('6', {})
            line = (f"[{time.strftime('%H:%M:%S')}] {st.get('fps')} fps "
                    f"roll={euler.get('roll_deg', 0):7.2f} pitch={euler.get('pitch_deg', 0):7.2f} "
                    f"yaw={euler.get('heading_deg', 0):7.2f} "
                    f"alt={alt.get('alt_fu_m', 0):7.2f}m vz={vel.get('vel_up_ms', 0):6.2f} "
                    f"mode={mode.get('flight_mode', '?')}")
            print(line, flush=True)
            time.sleep(a.interval)
    except KeyboardInterrupt:
        pass
    return 0


def _resolve_param(a, spec: str) -> int:
    try:
        int(spec)
        return int(spec)
    except ValueError:
        pass
    data = _get(a.url, '/api/params')
    for item in data.get('params', []):
        if item['name'] == spec:
            return item['id']
    raise SystemExit(f'未知参数名: {spec}')


def cmd_param(a) -> int:
    if a.action == 'list':
        if a.from_device:
            data = _get(a.url, '/api/params/scan?start=0&end=-1', timeout=120)
            for it in data.get('params', []):
                meta = f"{it['value']:.6g}" if it.get('is_float', True) else str(int(it['value']))
                print(f"{it['id']:>3}  {it['name']:<28} {meta:>12}  {it.get('unit', '')}")
        else:
            data = _get(a.url, '/api/params')
            for it in data.get('params', []):
                print(f"{it['id']:>3}  {it['name']:<28} {it.get('group', ''):<16} {it.get('unit', '')}")
        return 0
    if a.action == 'get':
        pid = _resolve_param(a, a.spec)
        _print(_get(a.url, f'/api/param/{pid}'), a.json)
        return 0
    if a.action == 'set':
        pid = _resolve_param(a, a.spec)
        body = {'value': float(a.value)}
        data = _post(a.url, f'/api/param/{pid}', body)
        _print(data, a.json)
        return 0 if data.get('ok') else 1
    if a.action == 'save':
        data = _post(a.url, '/api/params/save', {}, timeout=20)
        _print(data, a.json)
        return 0 if data.get('persisted') else 1
    if a.action == 'restore':
        data = _post(a.url, '/api/params/restore', {}, timeout=15)
        _print(data, a.json)
        return 0 if data.get('ok') else 1
    if a.action == 'scan':
        data = _get(a.url, f'/api/params/scan?start={a.start}&end={a.end}', timeout=120)
        if a.json:
            _print(data, True)
        else:
            for it in data.get('params', []):
                print(f"{it['id']:>3}  {it['name']:<28} {it['value']}")
        return 0
    raise SystemExit('param 用法: list [--from-device]|get|set|scan|save|restore')


def cmd_send(a) -> int:
    func = int(a.func, 16) if not a.func.isdigit() else int(a.func)
    payload = (a.payload or '').replace(' ', '')
    _print(_post(a.url, '/api/send', {'func': func, 'payload_hex': payload}), a.json)
    return 0


def cmd_raw(a) -> int:
    _print(_post(a.url, '/api/raw', {'hex': a.hex.replace(' ', '')}), a.json)
    return 0


def cmd_connect(a) -> int:
    _print(_post(a.url, '/api/link/connect', {'port': a.port, 'baud': a.baud, 'protocol': a.protocol}), a.json)
    return 0


def cmd_config(a) -> int:
    if a.set:
        body = {}
        for kv in a.set:
            if '=' not in kv:
                raise SystemExit(f'--set 需要 k=v: {kv}')
            k, v = kv.split('=', 1)
            body[k] = int(v) if v.isdigit() else v
        _print(_post(a.url, '/api/config', body), a.json)
    else:
        _print(_get(a.url, '/api/config'), a.json)
    return 0


def cmd_doctor(a) -> int:
    ok = True
    print('== LinkHub 自检 ==')
    try:
        import serial  # noqa: F401
        print('✓ pyserial')
    except ImportError:
        print('✗ pyserial 未安装（py -3.12 -m pip install pyserial）')
        ok = False
    try:
        import fastapi  # noqa: F401
        import uvicorn  # noqa: F401
        print('✓ fastapi/uvicorn')
    except ImportError:
        print('✗ fastapi/uvicorn 未安装')
        ok = False
    ports = discovery.list_serial_ports()
    print(f"✓ 串口 {len(ports)} 个: " + ', '.join(p['device'] for p in ports) if ports else '✗ 未发现串口')
    ips = discovery.local_ipv4s()
    print(f"✓ 本机地址: " + ', '.join(i['ip'] for i in ips) if ips else '✗ 未取得本机地址')
    alive = _alive(a.url)
    print(f"{'✓' if alive else '·'} 服务 {a.url} {'在运行' if alive else '未运行'}")
    print("· 配置文件路径由服务端维护（/api/config 可查）")
    return 0 if ok else 1


def cmd_modules(a) -> int:
    """@brief 查看或切换功能模块 / 运行模式"""
    if a.profile or a.set:
        body = {'profile': a.profile} if a.profile else {
            'modules': [m.strip() for m in a.set.split(',') if m.strip()]}
        try:
            d = _post(a.url, '/api/modules', body)
        except Exception as exc:
            print(f'✗ 切换失败: {exc}')
            return 1
        if a.json:
            _print(d, True)
            return 0
        print(f"✓ 已启用: {', '.join(d.get('modules', []))}")
        if d.get('rejected'):
            print(f"✗ 被拒绝: {'; '.join(d['rejected'])}")
        return 0
    d = _get(a.url, '/api/modules')
    if a.json:
        _print(d, True)
        return 0
    enabled = set(d.get('enabled', []))
    print(f"当前启用 {len(enabled)} 个模块：{', '.join(sorted(enabled))}")
    print('\n运行模式预设：')
    for p in (d.get('all', {}).get('profiles') or []):
        mark = '✓' if set(p['modules']) == enabled else ' '
        print(f"  {mark} {p['id']:<12} {p['name']} —— {p['desc'][:48]}")
    print('\n全部模块：')
    for m in (d.get('all', {}).get('modules') or []):
        mark = '✓' if m['id'] in enabled else '·'
        req = '（必需）' if m.get('required') else ''
        print(f"  {mark} {m['id']:<10} {m['name']}{req}  [{m.get('cost', '')}]")
    return 0


def cmd_spectrum(a) -> int:
    """@brief 单通道频谱"""
    d = _get(a.url, f'/api/analysis/spectrum?channel={a.channel}&nperseg={a.nperseg}')
    if a.json:
        _print(d, True)
        return 0
    b = d.get('bands') or {}
    print(f"{a.channel}: fs={d.get('fs')} Hz  分辨率={d.get('resolution_hz')} Hz")
    print(f"  <1Hz {b.get('low_lt1hz_pct', 0):.1f}%  1-10Hz {b.get('mid_1_10hz_pct', 0):.1f}%"
          f"  >10Hz {b.get('high_gt10hz_pct', 0):.1f}%")
    for pk in (d.get('peaks') or [])[:5]:
        print(f"  峰 {pk['freq_hz']:.2f} Hz  占 {pk['share_pct']}%")
    return 0


def cmd_stats(a) -> int:
    """@brief 选区统计"""
    q = f'channel={a.channel}'
    if a.t0 is not None:
        q += f'&t0={a.t0}'
    if a.t1 is not None:
        q += f'&t1={a.t1}'
    d = _get(a.url, f'/api/analysis/stats?{q}')
    if a.json:
        _print(d, True)
        return 0
    print(f"{a.channel}: n={d.get('n')}  时长={d.get('duration_s')} s")
    print(f"  RMS={d.get('rms')}  峰峰值={d.get('peak_to_peak')}  均值={d.get('mean')}"
          f"  标准差={d.get('std')}  峰因素={d.get('crest_factor')}")
    if d.get('main_freq_hz') is None:
        print(f"  主频：{d.get('main_freq_note', '低频主导')}")
    else:
        print(f"  主频={d['main_freq_hz']} Hz（占 {d.get('main_freq_share_pct')}%）")
    return 0


def cmd_step(a) -> int:
    """@brief 阶跃响应分析"""
    d = _get(a.url, f'/api/analysis/step?cmd_ch={a.cmd}&fb_ch={a.fb}'
                    f'&min_delta={a.min_delta}&window_s={a.window}')
    if a.json:
        _print(d, True)
        return 0
    steps = d.get('steps') or []
    if not steps:
        print('未检测到阶跃（确认指令通道有方波）')
        return 0
    print(f'检测到 {len(steps)} 个阶跃：')
    for s in steps[:5]:
        print(f"  t={s.get('t_step', 0):.2f}s  上升={s.get('rise_time_s')}s"
              f"  超调={s.get('overshoot_pct')}%  稳态误差={s.get('steady_error')}")
    v = d.get('vibration')
    if v:
        print(f"振动候选：{v['freq_hz']:.1f} Hz（占 {v['share_pct']}%）—— {v.get('hint', '')}")
    return 0


def cmd_record(a) -> int:
    """@brief 记录与回放"""
    if a.action == 'list':
        d = _get(a.url, '/api/record/list')
        if a.json:
            _print(d, True)
            return 0
        st = d.get('state', {})
        print(f"录制: {'进行中 ' + str(st.get('file')) if st.get('on') else '未录制'}")
        for f in d.get('files', []):
            name = f if isinstance(f, str) else f.get('name')
            size = '' if isinstance(f, str) else f"{(f.get('size', 0) / 1024):.0f} KB"
            print(f'  {name}  {size}')
        return 0
    if a.action == 'start':
        _print(_post(a.url, '/api/record/start', {'file': a.file or '', 'format': a.format}), a.json)
    elif a.action == 'stop':
        _print(_post(a.url, '/api/record/stop', {}), a.json)
    elif a.action == 'replay':
        _print(_post(a.url, '/api/record/replay',
                     {'file': a.file, 'speed': a.speed}), a.json)
    elif a.action in ('pause', 'resume', 'seek', 'speed', 'next', 'prev'):
        state = _get(a.url, '/api/record/list')['replay']
        if not state['on'] or (a.action == 'seek' and a.seconds is None):
            print('请先开始回放，定位需指定 --seconds')
            return 1
        body = {'id': state['id']}
        if a.action == 'seek':
            body['position_ms'] = a.seconds * 1000
        elif a.action == 'speed':
            body['speed'] = a.speed
        elif a.action in ('next', 'prev'):
            body['step'] = 1 if a.action == 'next' else -1
        else:
            body['paused'] = a.action == 'pause'
        _print(_post(a.url, '/api/record/replay_control', body), a.json)
    elif a.action == 'replay-stop':
        _print(_post(a.url, '/api/record/replay_stop', {}), a.json)
    return 0


def cmd_dbg(a) -> int:
    """@brief DBG 控制台"""
    if a.action == 'enter':
        _print(_post(a.url, '/api/dbg/enter', {}), a.json)
    elif a.action == 'exit':
        _print(_post(a.url, '/api/dbg/exit', {}), a.json)
    elif a.action == 'cmd':
        _post(a.url, '/api/dbg/cmd', {'line': a.line})
        time.sleep(a.wait)
        d = _get(a.url, '/api/dbg/log?n=60')
        for line in d.get('lines', []):
            print(line)
    elif a.action == 'log':
        d = _get(a.url, f'/api/dbg/log?n={a.n}')
        for line in d.get('lines', []):
            print(line)
    return 0


def cmd_mavlink(a) -> int:
    """@brief MAVLink 出口：状态 / 改端口 / 重启"""
    if a.port is not None or a.targets is not None or a.uplink is not None:
        body = {}
        if a.port is not None:
            body['port'] = a.port
        if a.targets is not None:
            body['targets'] = a.targets
        if a.uplink is not None:
            body['native_uplink'] = a.uplink
        d = _post(a.url, '/api/mavlink/config', body)
        _print(d if a.json else {'ok': d.get('ok'), 'port': d.get('status', {}).get('port')}, a.json)
        return 0 if d.get('ok') else 1
    if a.restart:
        d = _post(a.url, '/api/mavlink/restart')
        print('已重启' if d.get('ok') else f"失败：{d.get('error')}")
        return 0 if d.get('ok') else 1
    d = _get(a.url, '/api/mavlink')
    if a.json:
        _print(d, True)
        return 0
    flag = '运行中' if d.get('running') else '未启动'
    print(f"MAVLink 出口 {flag}  udp 0.0.0.0:{d.get('port')}  "
          f"sysid={d.get('sysid')} compid={d.get('compid')}  "
          f"客户端 {len(d.get('clients') or [])} 个  "
          f"发 {d.get('tx_pkts')} 包 / 收 {d.get('rx_pkts')} 包")
    for c in (d.get('clients') or [])[:5]:
        print(f"  ← {c['addr']}  {c['age_s']}s 前")
    for name, n in sorted((d.get('sent') or {}).items()):
        age = (d.get('sent_age_s') or {}).get(name)
        print(f"  {name:<20} {n:>6} 条" + (f"  最近 {age}s 前" if age is not None else ''))
    if d.get('home'):
        h = d['home']
        print(f"  home {h['lat']:.7f}, {h['lon']:.7f}, {h['alt_m']:.1f} m")
    if d.get('error'):
        print(f"  ✗ {d['error']}")
    return 0


def cmd_alarms(a) -> int:
    d = _get(a.url, '/api/alarms')
    if a.clear:
        _post(a.url, '/api/alarms/clear', {})
        print('事件已清空')
        return 0
    if a.json:
        _print(d, True)
        return 0
    act = d.get('active') or []
    print(f"活动告警 {len(act)} 条" + (f"：{'、'.join(x.get('title', '') for x in act)}" if act else ''))
    evs = d.get('events') or []
    print(f'事件历史 {len(evs)} 条')
    for e in evs[-10:]:
        print(f"  {time.strftime('%H:%M:%S', time.localtime(e.get('ts', 0)))}"
              f"  [{e.get('level', '')}] {e.get('title', '')} {e.get('detail', '')}")
    return 0


def _alive(url: str) -> bool:
    try:
        _get(url, '/api/status', timeout=2.0)
        return True
    except Exception:
        return False


# ---------- 入口 ----------
def cmd_plugins(a) -> int:
    """@brief 插件清单 / 启停：linkhub plugins [--enable ID | --disable ID]"""
    if a.enable:
        _print(_post(a.url, f'/api/plugins/{a.enable}/enable'), a.json)
        return 0
    if a.disable:
        _print(_post(a.url, f'/api/plugins/{a.disable}/disable'), a.json)
        return 0
    d = _get(a.url, '/api/plugins')
    if a.json:
        _print(d, True)
        return 0
    for p in d.get('plugins', []):
        flag = '开' if p['enabled'] else '关'
        print(f"[{flag}] {p['id']:<12} {p['source']:<8} v{p['version']:<8} {p['name']}")
        if p['path']:
            print(f"     {p['path']}")
    return 0


def cmd_ext(a) -> int:
    """@brief 透传调用插件接口：linkhub ext <id> <subpath> [--data JSON] [--method M]"""
    body = json.loads(a.data) if a.data else None
    if (a.method or 'GET').upper() in ('POST', 'PUT') or body is not None:
        d = _post(a.url, f'/api/ext/{a.id}/{a.sub}', body or {})
    else:
        d = _get(a.url, f'/api/ext/{a.id}/{a.sub}')
    _print(d, a.json)
    return 0 if d.get('ok') else 1


def main() -> int:
    ap = argparse.ArgumentParser(prog='linkhub', description='UniGNC LinkHub CLI')
    ap.add_argument('--url', default=DEFAULT_URL, help='LinkHub 服务地址')
    ap.add_argument('--json', action='store_true', help='JSON 输出')
    ap.add_argument('--code', default='', help='远端写保护配对码（本机可省略）')
    sub = ap.add_subparsers(dest='cmd', required=True)

    p = sub.add_parser('discover', help='发现串口/地址/端口')
    p.add_argument('--protocol', choices=('anocom', 'mavlink'), help='探测协议')
    p.add_argument('--probe', action='store_true', help='实测每个串口的帧率')
    p.add_argument('--baud', type=int, default=921600)
    p.set_defaults(fn=cmd_discover)

    p = sub.add_parser('status', help='链路状态')
    p.set_defaults(fn=cmd_status)

    p = sub.add_parser('ports', help='列出串口')
    p.set_defaults(fn=cmd_ports)

    p = sub.add_parser('watch', help='实时打印遥测')
    p.add_argument('--interval', type=float, default=1.0)
    p.add_argument('--seconds', type=float, default=0, help='0=一直看')
    p.set_defaults(fn=cmd_watch)

    p = sub.add_parser('param', help='参数读写')
    p.add_argument('action', choices=['list', 'get', 'set', 'scan', 'save', 'restore'])
    p.add_argument('spec', nargs='?', default='')
    p.add_argument('value', nargs='?', default='')
    p.add_argument('--start', type=int, default=0)
    p.add_argument('--end', type=int, default=-1)
    p.add_argument('--from-device', action='store_true', help='list 时从飞控实读当前值（默认仅列本地目录）')
    p.set_defaults(fn=cmd_param)

    p = sub.add_parser('send', help='发一帧（func 十六进制或十进制）')
    p.add_argument('func')
    p.add_argument('--payload', default='', help='十六进制负载，如 "01 02"')
    p.set_defaults(fn=cmd_send)

    p = sub.add_parser('raw', help='发原始帧（十六进制）')
    p.add_argument('hex')
    p.set_defaults(fn=cmd_raw)

    p = sub.add_parser('connect', help='切换串口')
    p.add_argument('port')
    p.add_argument('--baud', type=int, default=921600)
    p.add_argument('--protocol', choices=('anocom', 'mavlink'), help='串口输入协议')
    p.set_defaults(fn=cmd_connect)

    p = sub.add_parser('config', help='查看/修改配置')
    p.add_argument('--set', nargs='*', help='k=v 形式，可多个')
    p.set_defaults(fn=cmd_config)

    p = sub.add_parser('doctor', help='自检')
    p.set_defaults(fn=cmd_doctor)

    p = sub.add_parser('modules', help='查看/切换功能模块与运行模式')
    p.add_argument('--profile', choices=['relay-only', 'monitor', 'full'],
                   help='切到某个运行模式预设')
    p.add_argument('--set', help='直接指定模块列表（逗号分隔）')
    p.set_defaults(fn=cmd_modules)

    p = sub.add_parser('spectrum', help='单通道频谱')
    p.add_argument('channel')
    p.add_argument('--nperseg', type=int, default=256)
    p.set_defaults(fn=cmd_spectrum)

    p = sub.add_parser('stats', help='选区统计')
    p.add_argument('channel')
    p.add_argument('--t0', type=float, default=None)
    p.add_argument('--t1', type=float, default=None)
    p.set_defaults(fn=cmd_stats)

    p = sub.add_parser('step', help='阶跃响应分析')
    p.add_argument('cmd', help='指令通道')
    p.add_argument('fb', help='反馈通道')
    p.add_argument('--min-delta', type=float, default=0.0)
    p.add_argument('--window', type=float, default=3.0)
    p.set_defaults(fn=cmd_step)

    p = sub.add_parser('record', help='记录与回放')
    p.add_argument('action', choices=['list', 'start', 'stop', 'replay', 'replay-stop',
                                        'pause', 'resume', 'seek', 'speed', 'next', 'prev'])
    p.add_argument('--format', choices=['csv', 'ulg', 'tlog'])
    p.add_argument('--seconds', type=float)
    p.add_argument('--file', default='')
    p.add_argument('--speed', type=float, default=0.5)
    p.set_defaults(fn=cmd_record)

    p = sub.add_parser('dbg', help='DBG 控制台')
    p.add_argument('action', choices=['enter', 'exit', 'cmd', 'log'])
    p.add_argument('line', nargs='?', default='')
    p.add_argument('--wait', type=float, default=0.8, help='发命令后等多久读输出')
    p.add_argument('--n', type=int, default=40)
    p.set_defaults(fn=cmd_dbg)

    p = sub.add_parser('alarms', help='报警与事件')
    p.add_argument('--clear', action='store_true')
    p.set_defaults(fn=cmd_alarms)

    p = sub.add_parser('mavlink', help='MAVLink 出口状态与控制')
    p.add_argument('--port', type=int, help='改监听端口并重启出口')
    p.add_argument('--targets', help='固定发送目标 ip:port,ip:port')
    p.add_argument('--uplink', action=argparse.BooleanOptionalAction, help='允许 MAVLink 原帧回程')
    p.add_argument('--restart', action='store_true', help='重启出口')
    p.set_defaults(fn=cmd_mavlink)

    p = sub.add_parser('plugins', help='插件清单与启停')
    p.add_argument('--enable', metavar='ID')
    p.add_argument('--disable', metavar='ID')
    p.set_defaults(fn=cmd_plugins)

    p = sub.add_parser('ext', help='透传调用插件接口')
    p.add_argument('id')
    p.add_argument('sub')
    p.add_argument('--data', help='JSON body')
    p.add_argument('--method', default='GET')
    p.set_defaults(fn=cmd_ext)

    a = ap.parse_args()
    global _CODE
    _CODE = a.code or ''
    return a.fn(a) or 0


if __name__ == '__main__':
    raise SystemExit(main())
