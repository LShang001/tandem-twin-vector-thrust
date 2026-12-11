# -*- coding: utf-8 -*-
"""LinkHub 自动发现：串口候选、本机地址、可用端口。

@file    linkhub/discovery.py
@module  GCS/LinkHub（链路中枢）环境发现
@brief   不把串口名、IP、端口写死：自动枚举串口并实测帧率选口，自动取本机
         可达地址并生成访问 URL，端口被占用时自动顺延。
@details 输入：无（读系统状态）；处理：枚举/探测/绑定测试；输出：候选列表与推荐值。
@theory  N/A（环境探测）
@ref     linkhub/README.md
@frame   N/A
@units   帧率 Hz、超时 s
@note    ★ 串口独占：探测会短暂占用端口，LinkHub 运行中不对已占用口做探测。
  ★ 判定「是飞控数传」的判据是 AnoCom 帧率，不是 VID/PID（同款 CH340/CP210x
    到处都在用，靠芯片识别不可靠）。
"""
from __future__ import annotations

import socket
import time
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'server'))
import anocom  # noqa: E402
from .mavlink_input import MavlinkStream, mavlink2
# 探测与实时链路共用同一套切帧规则（双校验 + 坏帧 1 字节重同步）；core 不依赖 discovery，无循环导入
from .core import split_frames

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    serial = None
    list_ports = None


# ---------- 串口 ----------
def list_serial_ports() -> list[dict]:
    """@brief 枚举所有串口（含描述与硬件 ID）"""
    if list_ports is None:
        return []
    return [
        {'device': p.device, 'desc': p.description or '', 'hwid': p.hwid or '',
         'vid': p.vid, 'pid': p.pid}
        for p in list_ports.comports()
    ]


def probe_port(device: str, baud: int = 921600, seconds: float | None = None,
               *, protocol: str = 'anocom') -> dict:
    """@brief 打开串口读一小段，按选定协议统计可校验的飞控帧。

    @return {device, ok, frames, fps, bad, error}
    """
    result = {'device': device, 'protocol': protocol, 'ok': False, 'frames': 0, 'fps': 0.0,
              'bad': 0, 'error': ''}
    if serial is None:
        result['error'] = '缺少 pyserial'
        return result
    if protocol == 'mavlink' and mavlink2 is None:
        result['error'] = '缺少 pymavlink'
        return result
    mav = MavlinkStream() if protocol == 'mavlink' else None
    if seconds is None:
        seconds = 1.2 if mav else 0.9
    buf = b''
    frames = bad = 0
    t0 = time.time()
    try:
        ser = serial.Serial(device, baud, timeout=0.05)
    except Exception as exc:
        result['error'] = str(exc)
        return result
    try:
        while time.time() - t0 < seconds:
            chunk = ser.read(512)
            if not chunk:
                continue
            if mav:
                frames += sum(not msg.get_type().startswith('UNKNOWN_') for msg in mav.feed(chunk))
                bad = mav.bad
                continue
            buf += chunk
            fs, bad_now, consumed = split_frames(buf)
            buf = buf[consumed:]
            frames += len(fs)
            bad += bad_now
    finally:
        try:
            ser.close()
        except Exception:
            pass
    dt = max(1e-6, time.time() - t0)
    result.update(ok=frames > 0, frames=frames, fps=round(frames / dt, 1),
                  bad=bad)
    return result


def auto_pick_port(baud: int = 921600, min_fps: float | None = None,
                   exclude: set[str] | None = None, *, protocol: str = 'anocom') -> dict:
    """@brief 逐个探测串口，返回帧率最高的候选

    @param min_fps 低于该帧率不认定为飞控遥测
    @param exclude 正在被本进程占用的串口（不重复探测）
    @return {port, candidates, reason}
    """
    exclude = exclude or set()
    if min_fps is None:
        min_fps = 0.5 if protocol == 'mavlink' else 50.0
    candidates = []
    for item in list_serial_ports():
        dev = item['device']
        if dev in exclude:
            continue
        probe = probe_port(dev, baud, protocol=protocol)
        candidates.append({**item, **probe})
    candidates.sort(key=lambda c: c.get('fps', 0), reverse=True)
    best = candidates[0] if candidates else None
    if best and best.get('fps', 0) >= min_fps:
        return {'port': best['device'], 'candidates': candidates,
                'reason': f"帧率 {best['fps']} fps 最高"}
    return {'port': '', 'candidates': candidates,
            'reason': '没有串口达到遥测帧率阈值' if candidates else '未发现串口'}


# ---------- 网络 ----------
def local_ipv4s() -> list[dict]:
    """@brief 枚举本机 IPv4 地址（含默认路由出口），排序把私网地址放前"""
    ips: dict[str, dict] = {}
    # 默认路由出口
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('114.114.114.114', 53))
        ip = s.getsockname()[0]
        s.close()
        if ip and not ip.startswith('127.'):
            ips[ip] = {'ip': ip, 'default_route': True}
    except Exception:
        pass
    # 主机名解析出的其余地址
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip and not ip.startswith('127.'):
                ips.setdefault(ip, {'ip': ip, 'default_route': False})
    except Exception:
        pass
    items = list(ips.values())
    items.sort(key=lambda x: (not _is_private(x['ip']), not x['default_route'], x['ip']))
    for it in items:
        it['private'] = _is_private(it['ip'])
        it['broadcast'] = _guess_broadcast(it['ip'])
    return items


def _is_private(ip: str) -> bool:
    parts = ip.split('.')
    if len(parts) != 4:
        return False
    a, b = int(parts[0]), int(parts[1])
    return a == 10 or (a == 172 and 16 <= b <= 31) or (a == 192 and b == 168)


def _guess_broadcast(ip: str) -> str:
    """@brief 按 /24 猜子网广播地址（足够覆盖常见实验室网）"""
    parts = ip.split('.')
    if len(parts) == 4:
        return f'{parts[0]}.{parts[1]}.{parts[2]}.255'
    return '255.255.255.255'


_URL_CACHE: dict = {'key': None, 'ts': 0.0, 'urls': []}


def advertise_urls(http_port: int, host: str, max_age_s: float = 30.0) -> list[str]:
    """@brief 生成可访问的界面 URL 列表（本机 + 各网卡地址）

    @note 结果缓存 max_age_s 秒：WebSocket 每 100 ms 推一次状态，
          每次都枚举网卡（getaddrinfo + socket）会阻塞事件循环。
    """
    key = (http_port, host)
    now = time.time()
    if _URL_CACHE['key'] == key and now - _URL_CACHE['ts'] < max_age_s:
        return list(_URL_CACHE['urls'])
    urls = [f'http://127.0.0.1:{http_port}/']
    if host in ('0.0.0.0', '::'):
        for it in local_ipv4s():
            urls.append(f"http://{it['ip']}:{http_port}/")
    _URL_CACHE.update(key=key, ts=now, urls=urls)
    return list(urls)


# ---------- 端口 ----------
def udp_port_free(port: int) -> bool:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(('', port))
        return True
    except OSError:
        return False
    finally:
        try:
            s.close()
        except Exception:
            pass


def tcp_port_free(port: int) -> bool:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(('', port))
        return True
    except OSError:
        return False
    finally:
        try:
            s.close()
        except Exception:
            pass


def pick_block(base: int, count: int = 4, tries: int = 40,
               kind: str = 'udp') -> list[int]:
    """@brief 从 base 起找一组连续可用端口

    @param kind 'udp' 或 'tcp'
    @return 端口列表；找不到时抛 RuntimeError
    """
    checker = udp_port_free if kind == 'udp' else tcp_port_free
    for offset in range(tries):
        start = base + offset
        block = list(range(start, start + count))
        if all(checker(p) for p in block):
            return block
    raise RuntimeError(f'在 {base}..{base + tries} 内找不到 {count} 个连续可用端口')
