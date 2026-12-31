# -*- coding: utf-8 -*-
"""LinkHub 核心：独占串口，解析 AnoCom 帧，多路 UDP 分发，回程写串口。

@file    linkhub/core.py
@module  GCS/LinkHub（链路中枢）
@brief   单进程独占串口，把 AnoCom 帧同时分发给本机 GCS、本机匿名助手、
         局域网广播，并保留 UDP->串口 的回程命令通道；对外提供状态/遥测快照。
@details 输入：串口字节流、UDP 命令包；处理：按 AB 帧边界切帧、聚合、分发；
         输出：UDP 数据报、帧率/校验/回程统计、按功能码解码的最新遥测。
@theory  N/A（链路转发与协议解码，不做物理建模）
@ref     PROTOCOL-001 §1（帧格式）、COMM-001 §3（频率表）、
         GCS/docs/GCS-扩展指南.md（UDP 链路）
@frame   N/A
@units   帧率 Hz、字节率 B/s、聚合 ms
@note    ★ 串口只能有一个读者：本进程运行期间，匿名助手与 GCS 都不能直接开 COM。
  ★ Windows 上向无人监听的端口 sendto 会收到 ICMP Port Unreachable，之后每次
    recvfrom 抛 WSAECONNRESET；收发必须分两个 socket（收只收、发只发）。
  ★ 回程源端口不固定，消费端需显式指定目标 127.0.0.1:<cmd_port>，
    例如 GCS 用 udp:19001@127.0.0.1:19000。
"""
from __future__ import annotations

import itertools
import math
import socket
import threading
import time
from collections import deque
from pathlib import Path
import sys

# 复用 GCS 的协议正本与解码表（PC 侧唯一事实源）
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'server'))
import anocom  # noqa: E402

from .mavlink_input import AnoTelemetry, MavlinkStream, PROTOCOLS
from .recording import Recording
from .packets import PacketCache, expand
from .replay import Timeline, check_speed

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None


def parse_unicast_targets(items) -> list[tuple[str, int]]:
    """@brief 解析定向单播目标（'ip:port' 或 (ip, port)），去重保序，供配置与 LinkCore 共用。"""
    out: list[tuple[str, int]] = []
    seen = set()
    for item in items or []:
        if isinstance(item, str):
            text = item.strip()
            if not text or ':' not in text:
                raise ValueError(f'单播目标须为 ip:port 格式: {item!r}')
            host, port_s = text.rsplit(':', 1)
            host = host.strip()
            port = int(port_s.strip())
        elif isinstance(item, (tuple, list)) and len(item) == 2:
            host, port = str(item[0]).strip(), int(item[1])
        else:
            raise ValueError(f'无效的单播目标: {item!r}')
        if not host or len(host) > 64 or not host.isascii() or ' ' in host:
            raise ValueError(f'无效的单播地址: {host!r}')
        if not 1024 <= port <= 65535:
            raise ValueError(f'单播端口须在 1024–65535: {port}')
        if (host, port) not in seen:
            seen.add((host, port))
            out.append((host, port))
    return out


def _subnet_broadcasts(pairs) -> list[str]:
    """@brief 由 (ip, mask) 计算各子网定向广播地址，剔除回环与受限广播 255.255.255.255。

    @formula 广播地址 = 子网地址位按位或子网掩码反码（b = a | (~m & 0xff)）
    """
    found = []
    for ip_s, mask_s in pairs:
        try:
            a = [int(x) for x in str(ip_s).split('.')]
            m = [int(x) for x in str(mask_s).split('.')]
            if len(a) != 4 or len(m) != 4 or any(not 0 <= v <= 255 for v in a + m):
                continue
            if a[0] == 127:
                continue
            b = [(a[i] | (~m[i] & 255)) for i in range(4)]
            s = '.'.join(str(x) for x in b)
            if s in ('255.255.255.255', '0.0.0.0'):
                continue
            if s not in found:
                found.append(s)
        except (TypeError, ValueError):
            continue
    return sorted(found)


def _local_ipv4_pairs() -> list[tuple[str, str]]:
    """@brief 跨平台枚举启用中的非回环、非点到点接口 (IPv4, 掩码)。

    Windows 读 ipconfig；Linux/macOS 走 socket ioctl 读取接口标志、地址与掩码，
    排除 WireGuard 等点到点隧道，避免向隧道内灌入遥测广播。
    """
    if sys.platform == 'win32':
        import re
        import subprocess
        # CREATE_NO_WINDOW：无控制台宿主（Tauri 子进程）下不闪黑窗
        flags = 0x08000000
        out = subprocess.run(['ipconfig'], capture_output=True, timeout=5, creationflags=flags)
        text = out.stdout.decode('gbk', 'ignore')
        ips = re.findall(r'IPv4[^\n:]*:\s*([\d.]+)', text)
        masks = re.findall(r'(?:子网掩码|Subnet Mask)[^\n:]*:\s*([\d.]+)', text)
        return list(zip(ips, masks))
    import fcntl
    pairs = []
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        for _, name in socket.if_nameindex():
            nb = name.encode('utf-8')[:15]
            buf = bytearray(32)
            buf[:len(nb)] = nb
            try:
                fcntl.ioctl(s.fileno(), 0x8913, buf, True)  # SIOCGIFFLAGS
                flags_v = int.from_bytes(bytes(buf[16:18]), sys.byteorder)
                # IFF_UP=0x1、IFF_BROADCAST=0x2；排除 IFF_LOOPBACK=0x8 与 IFF_POINTOPOINT=0x10
                if (flags_v & 0x1) == 0 or (flags_v & (0x8 | 0x10)) or not (flags_v & 0x2):
                    continue
                fcntl.ioctl(s.fileno(), 0x8915, buf, True)  # SIOCGIFADDR
                ip = socket.inet_ntoa(bytes(buf[20:24]))
                fcntl.ioctl(s.fileno(), 0x891B, buf, True)  # SIOCGIFNETMASK
                mask = socket.inet_ntoa(bytes(buf[20:24]))
                pairs.append((ip, mask))
            except OSError:
                continue
    finally:
        s.close()
    return pairs


# 单帧负载上限：与固件 AnoComProtocol.h 的 ANO_MAX_DATA_LEN 一致（发送端超长会截断）。
# 长度字段被干扰成大数时，不设上限会一直等满约 64 KB 才继续，921600 波特率下约 0.7 s 不出帧。
MAX_FRAME_PAYLOAD = 256
# 链路陈旧阈值（毫秒）：状态灯、报警和 MAVLink 出口统一使用。
LINK_STALE_MS = 2000.0
# CSV 记录最小行间隔（秒）：50 Hz，与固件遥测推送周期一致（COMM-001 §4）。
RECORD_PERIOD_S = 0.02


def split_frames(buf: bytes):
    """按 AnoCom 帧边界切完整帧。

    @brief  返回 (完整帧 bytes 列表, 校验失败数, 已消费字节数)
    @note   和校验与附加校验都通过才算完整帧。校验失败或长度超限时只前移
            1 字节重新找帧头，避免把紧跟在坏帧后面的好帧一起跳过。
            半帧留在缓冲等下一块。
    """
    out, bad, i, n = [], 0, 0, len(buf)
    while i + 8 <= n:
        if buf[i] != 0xAB:
            i += 1
            continue
        length = buf[i + 4] | (buf[i + 5] << 8)
        if length > MAX_FRAME_PAYLOAD:
            bad += 1
            i += 1
            continue
        end = i + 6 + length + 2
        if end > n:
            break
        body = buf[i:end - 2]
        if anocom.sum_check(body) == buf[end - 2] and anocom.add_check(body) == buf[end - 1]:
            out.append(bytes(buf[i:end]))
            i = end
        else:
            bad += 1
            i += 1
    return out, bad, i


# 不同串口实例以及同实例换源均分配新代号，防止一次重连后序号从头开始时拼入旧样本。
_wave_generations = itertools.count(1)


def display_altitude(frame):
    """与 web/js/altitude.js 一致。状态位不存在时兼容旧记录和无位图协议。"""
    bits = frame.get('alt_sta')
    if bits is None:
        bits = 3
    if not isinstance(bits, int):
        return None
    for bit, key in ((2, 'alt_fu_m'), (1, 'alt_bar_m')):
        value = frame.get(key)
        if bits & bit and isinstance(value, (int, float)) and math.isfinite(value):
            return value
    return None


class LinkCore:
    """链路中枢：串口 -> 解析 -> 多路 UDP；UDP 命令 -> 串口。"""

    def __init__(
        self,
        port: str,
        baud: int = 921600,
        udp_local: int = 19001,
        udp_assistant: int = 19003,
        udp_broadcast: int = 19002,
        udp_cmd: int = 19000,
        enable_broadcast: bool = True,
        agg_ms: float = 10.0,
        poll_ms: float = 1.0,
        protocol: str = 'anocom',
        udp_unicast: list | None = None,
        open_uplink: bool = False,
    ):
        self.port = port
        self.baud = baud
        self.udp_local = udp_local
        self.udp_assistant = udp_assistant
        self.udp_broadcast = udp_broadcast
        self.udp_cmd = udp_cmd
        self.enable_broadcast = enable_broadcast
        self.udp_unicast: list[tuple[str, int]] = parse_unicast_targets(udp_unicast)
        self.open_uplink = bool(open_uplink)
        self.agg_ms = agg_ms
        self.poll_ms = poll_ms
        if protocol not in PROTOCOLS:
            raise ValueError(f'不支持的串口输入协议: {protocol}')
        self.protocol = protocol
        self._mav_input = MavlinkStream() if protocol == 'mavlink' else None
        self._mav_convert = AnoTelemetry()
        self._mav_pending: deque[tuple[str, bytes]] = deque(maxlen=1024)
        self._mav_types: dict[str, int] = {}
        self._mission_wait = None
        self._mission_codec = None

        self._ser = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._serial_write_lock = threading.RLock()
        self.gateway = False
        self.mirror = False
        self.gateway_serial = None
        self._park = threading.Event()
        self._parked = threading.Event()
        self._bench_owner = None  # HIL 期间真实链路可被动接收，但不能向其透传或发调试命令。
        self._board_job = threading.Lock()
        self._board_port = None
        self.board_progress = {'phase': 'idle'}

        # 统计
        self._packets = PacketCache()
        self._bytes_total = 0
        self._uplink_blocked = 0
        self._frames_total = 0
        self._bad_total = 0
        self._pkt_total = 0
        self._cmd_written = 0
        self._started_at = 0.0
        self._fps_window: deque[float] = deque(maxlen=4000)

        # 最新解码值：功能码 -> dict
        self._latest: dict[int, dict] = {}
        self._funcs: dict[int, int] = {}
        # 各功能码最近一次有效帧的接收时刻（Unix 秒），供前端逐类判断数据是否过期
        self._func_rx: dict[int, float] = {}
        self._last_rx_ms = 0.0
        self._last_error = ''

        # 参数请求等待：命令发出后由读线程把匹配帧塞进来
        self._waiters: list[dict] = []
        self._mav_waiters: list[dict] = []

        # 历史采样（10Hz，供前端刷新/重连后回填曲线）
        self._history: deque[dict] = deque(maxlen=1200)

        # 全通道时序缓冲：字段名 -> deque[(t, v)]，供频谱/统计/阶跃响应分析。
        # 容量 20000：实时 50Hz 下约 400 s，回放灌数据时能装下一次完整飞行。
        self._hist: dict[str, deque] = {}
        self._hist_maxlen = 20000
        # 只为有订阅的窗口保留短增量。慢客户端从 _hist 补历史，收串口的线程不做序列化。
        self._wave_ring: deque = deque(maxlen=1024)
        self._wave_seq = 0
        self._wave_gen = next(_wave_generations)
        self._wave_wake = None

        # 运行模式：telemetry（AnoCom 帧）| dbg（固件文本台，二者互斥）
        self._mode = 'telemetry'
        self._dbg = None
        self._dbg_lines: deque[str] = deque(maxlen=2000)
        self._calib: dict = {}
        self._calib_assess: dict = {}

        # 功能模块开关（见 modules.py）；relay 恒开
        self.modules: set[str] = {'relay'}

        # hex 原始字节监听（诊断用，独立于模块开关）
        self._hex_on = False
        self._hex_buf = bytearray()

        # 报警引擎（复用 GCS 的规则与阈值，事件历史在服务端，切页不丢）
        self._alarms = None
        self._alarm_events: deque[dict] = deque(maxlen=500)

        # 记录器（CSV）与回放源。读线程写行、HTTP 线程启停，用独立锁串行化。
        self._media_lock = threading.RLock()
        self._recorder = None
        self._last_record = {}
        self._rec_last = 0.0
        self._replay = None
        self._replay_thread = None
        self._playback = threading.Condition()
        self._replay_snap: dict = {}

        self._rx_sock = None
        self._tx_sock = None
        self._threads: list[threading.Thread] = []

        # 断链自愈：读线程驱动异常不再退出，退避重开串口；状态供顶栏灯与报警
        self._link_state = 'down'      # down | reconnecting | ok（stalled 由 status 派生）
        self._reconnects = 0
        # 各 UDP 目标发送计数（接入自检用）：local/assistant/broadcast/directed:<ip>
        self._tx_counts: dict[str, dict] = {}
        # 逐子网定向广播地址（不受接口 metric 选路影响），30s 刷新一次
        self._directed: list[str] = []
        self._directed_ts = 0.0

    # ---------- 生命周期 ----------
    def _open_port(self):
        if not self.gateway:
            port = serial.Serial(self.port, self.baud, timeout=.05)
            try:
                port.rts = port.dtr = True
            except Exception:
                pass
            return port
        # 机载网关固定使用设备身份，禁止自动重连到重枚举后的 DAP 或其它串口。
        from serial.tools.list_ports import comports
        target = next((p for p in comports() if p.device == self.port and
                       (p.vid,p.pid)==(0x1a86,0x55d3) and p.serial_number),None)
        if not target or target.serial_number != self.gateway_serial:
            raise RuntimeError('网关 USB 身份已改变，请检查连接')
        from .usb_guard import require_free
        require_free(self.port)
        opts = {'exclusive':True} if sys.platform.startswith('linux') else {}
        port = serial.Serial(port=None, baudrate=self.baud, timeout=.05, write_timeout=.2, **opts)
        port.port = self.port
        port.dtr = port.rts = False
        port.open()
        return port

    def start(self) -> None:
        """@brief 打开串口与 UDP 端口，启动读线程与回程线程"""
        if serial is None:
            raise RuntimeError('缺少 pyserial：py -3.12 -m pip install pyserial')
        if self._ser and self._ser.is_open:
            return

        if self.mirror:
            self._ser = socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
            try:
                self._ser.bind(('127.0.0.1',self.mirror))
                self._ser.settimeout(.15)
            except BaseException:
                self._ser.close()
                self._ser=None
                raise
            self._stop.clear()
            self._started_at=time.time()
            self._threads=[threading.Thread(target=fn,daemon=True) for fn in (self._mirror_loop,self._hist_loop)]
            for thread in self._threads: thread.start()
            return
        self._ser = self._open_port()

        self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._rx_sock.bind(('127.0.0.1' if self.gateway and not self.open_uplink else '', self.udp_cmd))
        self._rx_sock.settimeout(0.2)

        self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._tx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

        self._packets = PacketCache()
        self._stop.clear()
        self._started_at = time.time()
        self._threads = [
            threading.Thread(target=self._read_loop, name='link-read', daemon=True),
            threading.Thread(target=self._cmd_loop, name='link-cmd', daemon=True),
            threading.Thread(target=self._hist_loop, name='link-hist', daemon=True),
        ]
        for t in self._threads:
            t.start()

    def stop(self) -> None:
        """@brief 停止线程并释放串口与 UDP 端口；正在录制的 CSV 先刷盘关闭"""
        port = self._board_port
        if port:
            port.cancel.set()
            port.done.wait(port.timeout + 0.5)
        self.record_stop()
        self.replay_stop()
        self._stop.set()
        for t in self._threads:
            t.join(timeout=1.0)
        self._threads = []
        for s in (self._rx_sock, self._tx_sock):
            try:
                if s:
                    s.close()
            except Exception:
                pass
        self._rx_sock = self._tx_sock = None
        try:
            if self._ser:
                self._ser.close()
        except Exception:
            pass
        self._ser = None
        with self._lock:
            self._mav_pending.clear()

    @property
    def running(self) -> bool:
        return bool(self._ser and (self._ser.fileno()>=0 if self.mirror else self._ser.is_open))

    def _mirror_loop(self):
        """同机已有 LinkHub 持有串口时仅收其 UDP 完整帧，不建立任何回程。"""
        while not self._stop.is_set():
            try:
                block = self._ser.recv(65535)
            except socket.timeout:
                continue
            except OSError:
                return
            if 'monitor' in self.modules:
                frames,bad,_ = split_frames(block)
                self._accept_ano(block,frames,bad)


    # ---------- 读线程 ----------
    def _read_loop(self) -> None:
        buf = b''
        pending: list[bytes] = []
        pending_bytes = 0
        last_flush = time.perf_counter()
        agg = self.agg_ms / 1000.0

        while not self._stop.is_set():
            if self._park.is_set():
                # 旧半帧、队列及窗口都不能跨过 UART8 的所有权交接。
                pending.clear()
                pending_bytes, buf = 0, b''
                self._parked.set()
                while self._park.is_set() and not self._stop.wait(.005):
                    pass
                self._parked.clear()
                continue
            try:
                n = self._ser.in_waiting if self.poll_ms > 0 else 0
                chunk = self._ser.read(n) if n else (b'' if self.poll_ms > 0 else self._ser.read(512))
                if not chunk and self.poll_ms > 0:
                    time.sleep(self.poll_ms / 1000.0)
                    chunk = b''
            except Exception as exc:  # 驱动层异常：退避重开串口，不再退出读线程
                with self._lock:
                    self._last_error = f'读串口异常: {exc}'
                    self._link_state = 'reconnecting'
                    self._alarm_events.append({
                        'kind': 'link', 'level': 'warn', 'ts': round(time.time(), 3),
                        'msg': f'串口读异常，开始自动重连: {exc}'})
                self._reconnect_serial()
                buf = b''
                if self._mav_input is not None:
                    self._mav_input = MavlinkStream()
                    self._mav_convert = AnoTelemetry()
                with self._lock:
                    self._mav_pending.clear()
                    if self._replay is None:
                        self._packets = PacketCache()
                    self._latest.clear()
                    self._func_rx.clear()
                pending.clear()
                pending_bytes = 0
                continue

            if not chunk:
                if pending and time.perf_counter() - last_flush >= agg:
                    last_flush = self._flush(pending)
                    pending.clear()
                    pending_bytes = 0
                continue

            # hex 监听：累积原始字节（诊断用，与解析路径无关）
            if self._hex_on:
                with self._lock:
                    if len(self._hex_buf) < 65536:
                        self._hex_buf.extend(chunk)

            # ---- DBG 模式：固件发的是文本行，不是 AnoCom 帧，不能切帧也不分发 ----
            if self._mode == 'dbg':
                if pending:
                    pending.clear()
                    pending_bytes = 0
                with self._lock:
                    self._bytes_total += len(chunk)
                    self._last_rx_ms = time.time() * 1000.0
                port = self._board_port
                if port:
                    port.chunks.put(chunk)
                else:
                    self._dbg_feed(chunk)
                continue

            if self._mav_input is not None:
                frames = self._ingest_mavlink(chunk)
                pending.extend(frames)
                pending_bytes += sum(map(len, frames))
                if pending and (agg <= 0 or time.perf_counter() - last_flush >= agg or pending_bytes >= 900):
                    last_flush = self._flush(pending)
                    pending.clear()
                    pending_bytes = 0
                continue

            # ---- 匿名纯中转（monitor 关）：不切帧不解码，字节直接聚合转发 ----
            if 'monitor' not in self.modules:
                pending.append(chunk)
                pending_bytes += len(chunk)
                with self._lock:
                    self._bytes_total += len(chunk)
                    self._last_rx_ms = time.time() * 1000.0
                now = time.perf_counter()
                if (agg <= 0 or now - last_flush >= agg or pending_bytes >= 900):
                    last_flush = self._flush(pending)
                    pending.clear()
                    pending_bytes = 0
                continue

            buf += chunk
            frames, bad, consumed = split_frames(buf)
            buf = buf[consumed:]
            self._accept_ano(chunk,frames,bad)
            pending.extend(frames)
            pending_bytes += sum(map(len, frames))

            now = time.perf_counter()
            fire = bool(pending) and (
                agg <= 0 or now - last_flush >= agg or pending_bytes >= 900
            )
            if fire:
                last_flush = self._flush(pending)
                pending.clear()
                pending_bytes = 0

    def _accept_ano(self, chunk, frames, bad):
        now_s = time.time()
        with self._lock:
            self._bad_total += bad
            if 'monitor' in self.modules and self._replay is None:
                self._packets.bad += bad
                received = time.monotonic()
                for raw in frames:
                    self._packets.ano(raw, received)
            self._bytes_total += len(chunk)
            self._frames_total += len(frames)
            if frames:
                self._last_rx_ms = now_s * 1000.0
            for _ in frames:
                self._fps_window.append(now_s)
        for raw in frames:
            self._ingest_frame(raw)

    def _reconnect_serial(self) -> bool:
        """@brief 退避重开串口（0.5s 起翻倍封顶 8s），成功记次数与报警事件"""
        try:
            if self._ser:
                self._ser.close()
        except Exception:
            pass
        self._ser = None
        delay = 0.5
        while not self._stop.is_set():
            try:
                ser = self._open_port()
                self._ser = ser
                with self._lock:
                    self._reconnects += 1
                    self._link_state = 'ok'
                    self._last_error = ''
                    self._alarm_events.append({
                        'kind': 'link', 'level': 'info', 'ts': round(time.time(), 3),
                        'msg': f'串口重连成功（第 {self._reconnects} 次）'})
                return True
            except Exception as exc:
                with self._lock:
                    self._last_error = f'重连失败: {exc}'
                # 小步 sleep，stop 时能立刻退出
                deadline = time.time() + delay
                while time.time() < deadline and not self._stop.is_set():
                    time.sleep(0.1)
                delay = min(8.0, delay * 2)
        return False

    def _refresh_directed(self) -> None:
        """@brief 解析本机各 IPv4 子网的定向广播地址（跨平台接口枚举，30s 缓存）

        受限广播 255.255.255.255 只走接口 metric 选中的一张网卡；逐子网定向
        广播（如 192.168.0.255）按路由表逐网段发，虚拟网卡 metric 再低也漏不掉
        真实局域网。解析失败保持旧列表，不影响主分发。
        """
        now = time.time()
        if now - self._directed_ts < 30:
            return
        self._directed_ts = now
        try:
            self._directed = _subnet_broadcasts(_local_ipv4_pairs())
        except Exception:
            pass

    def _send_to(self, payload: bytes, target: tuple, kind: str) -> None:
        """@brief 发一个 UDP 数据报并记各目标计数（接入自检看得到每路发没发）"""
        try:
            self._tx_sock.sendto(payload, target)
            with self._lock:
                c = self._tx_counts.setdefault(kind, {'pkts': 0, 'bytes': 0, 'err': 0})
                c['pkts'] += 1
                c['bytes'] += len(payload)
        except OSError as exc:
            with self._lock:
                self._last_error = f'UDP 发送失败: {exc}'
                c = self._tx_counts.setdefault(kind, {'pkts': 0, 'bytes': 0, 'err': 0})
                c['err'] += 1

    def _flush(self, pending: list) -> float:
        """@brief 聚合 flush：本机/助手/受限广播/逐子网定向广播 + 定向单播目标"""
        payload = b''.join(pending)
        self._send_to(payload, ('127.0.0.1', self.udp_local), 'local')
        self._send_to(payload, ('127.0.0.1', self.udp_assistant), 'assistant')
        if self.enable_broadcast:
            self._send_to(payload, ('255.255.255.255', self.udp_broadcast), 'broadcast')
            # 定向广播地址由历史采样线程刷新；读线程里跑 ipconfig 会让转发停顿十几到几十毫秒
            for ip in self._directed:
                self._send_to(payload, (ip, self.udp_broadcast), f'directed:{ip}')
        # 单播目标不依赖广播开关，机载网关禁用广播时也可定点投递给地面电脑
        for tip, tport in list(self.udp_unicast):
            self._send_to(payload, (tip, tport), f'unicast:{tip}:{tport}')
        with self._lock:
            self._pkt_total += 1
        return time.perf_counter()

    def _targets(self):
        targets = [('127.0.0.1', self.udp_local), ('127.0.0.1', self.udp_assistant)]
        if self.enable_broadcast:
            targets.append(('255.255.255.255', self.udp_broadcast))
        return targets

    # ---------- 回程线程 ----------
    def _cmd_loop(self) -> None:
        while not self._stop.is_set():
            try:
                data, sender = self._rx_sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError as exc:
                with self._lock:
                    self._last_error = f'回程接收告警: {exc}'
                continue
            if (not data or self.protocol != 'anocom' or self._mode == 'dbg'
                    or self._board_port is not None):
                continue
            if not self.uplink_frame_allowed(data, sender):
                with self._lock:
                    self._uplink_blocked += 1
                continue
            try:
                self.send_raw(data)
                with self._lock:
                    self._cmd_written += 1
            except Exception as exc:
                with self._lock:
                    self._last_error = f'回程写串口失败: {exc}'


    def uplink_frame_allowed(self, data: bytes, sender) -> bool:
        """@brief 校验 UDP 回程数据报是否允许写入串口

        @param data  收到的完整 UDP 数据报
        @param sender (ip, port) 来源地址
        @return True = 允许透传；False = 丢弃并计入 uplink_blocked
        """
        if self.open_uplink:
            # 开放全权限模式：不按来源/帧类型拦截，仅保留 HIL 独占期间的运行时互斥
            return self._bench_owner is None
        host = str(sender[0]) if isinstance(sender, (tuple, list)) and sender else ''
        is_local = host.startswith('127.')
        if self._bench_owner is not None or anocom.reserved_mission_bytes(data):
            return False
        frames, consumed = anocom.extract_frames(data)
        tail = data[consumed:]
        for f in frames:
            if not f.valid:
                return False
            if f.func == anocom.FUNC_PARAM_WRITE_READ:
                if not is_local or not self._known_disarmed():
                    return False
            if f.func == anocom.FUNC_PARAM_CMD:
                if not f.payload or f.payload[0] == 0x10:
                    return False
                if not is_local and f.payload[0] != 0x00 and f.payload[0] not in (0x01, 0x02, 0x03):
                    return False
        if tail:
            if not is_local or not tail.endswith(b'\n') or not all(32 <= b < 127 or b in (9, 10, 13) for b in tail):
                return False
            if self._uplink_text_blocked(tail):
                return False
        return True

    @staticmethod
    def _uplink_text_blocked(tail: bytes) -> bool:
        for line in tail.decode('ascii', 'ignore').lower().splitlines():
            parts = line.strip().split()
            if parts and parts[0] == 'param' and len(parts) > 1 and parts[1] in ('set', 'save', 'load', 'erase'):
                return True
            if parts and parts[0] in ('reset', 'hil', 'runmode'):
                return True
        return False

    def _known_disarmed(self) -> bool:
        """最近 2 秒内 0x06 帧确认上锁才返回 True。"""
        with self._lock:
            mode = self._latest.get(int(anocom.FUNC_FLIGHT_MODE))
            stamp = self._func_rx.get(int(anocom.FUNC_FLIGHT_MODE), 0.0)
        if not mode or not stamp:
            return False
        age = time.time() - stamp
        return 0.0 <= age < 2.0 and mode.get('unlocked') is False

    # ---------- 历史采样 ----------
    def _hist_loop(self) -> None:
        """@brief 10Hz 采样姿态/高度/速度，供前端刷新或重连后回填曲线

        @note 同一线程还负责：10 Hz 评估报警（链路断开时没有新帧，只有定时评估
              才能报「遥测中断」）、30 s 刷新定向广播地址。
        """
        while not self._stop.is_set():
            time.sleep(0.1)
            if self.enable_broadcast:
                self._refresh_directed()
            if 'alarm' in self.modules and self._replay is None:
                self._feed_alarms()
            with self._lock:
                att = self._latest.get(anocom.FUNC_ATTITUDE_EULER, {})
                alt = self._latest.get(anocom.FUNC_ALTITUDE_DATA, {})
                vel = self._latest.get(anocom.FUNC_FLIGHT_SPEED, {})
                cutoff = time.time() - 1.0
                while self._fps_window and self._fps_window[0] < cutoff:
                    self._fps_window.popleft()
                fps = float(len(self._fps_window))
                alt_m = display_altitude(alt)
                if self._replay is not None:
                    continue
                self._history.append({
                    'ts': round(time.time(), 3),
                    'roll': att.get('roll_deg'),
                    'pitch': att.get('pitch_deg'),
                    'yaw': att.get('heading_deg'),
                    'alt': alt_m,
                    'vz': vel.get('vel_up_ms'),
                    'fps': fps,
                })

    def history(self, n: int = 600) -> list:
        """@brief 返回最近 n 个采样点（时间顺序）"""
        with self._lock:
            return list(self._history)[-n:]

    # ---------- 帧入库 ----------
    def _ingest_mavlink(self, chunk: bytes) -> list[bytes]:
        invalid = self._mav_input.bad
        messages = list(self._mav_input.feed(chunk))
        stamp = time.time()
        with self._lock:
            self._bytes_total += len(chunk)
            self._bad_total += self._mav_input.bad - invalid
            if 'monitor' in self.modules and self._replay is None:
                self._packets.bad += self._mav_input.bad - invalid
                received = time.monotonic()
                for msg in messages:
                    self._packets.mav(msg, received)
            self._frames_total += len(messages)
            if messages:
                self._last_rx_ms = stamp * 1000
            for msg in messages:
                kind = msg.get_type()
                self._mav_types[kind] = self._mav_types.get(kind, 0) + 1
                self._fps_window.append(stamp)
                for w in list(self._mav_waiters):
                    try:
                        if w['msg'] is None and w['match'](msg):
                            w['msg'] = msg
                            w['event'].set()
                    except Exception:
                        continue
                if 'mavlink' in self.modules:
                    self._mav_pending.append((kind, bytes(msg.get_msgbuf())))
        rec = self._recorder
        if rec is not None and rec.format == 'tlog':
            for msg in messages:
                rec.submit(None, bytes(msg.get_msgbuf()))
        frames = []
        if 'monitor' in self.modules:
            for msg in messages:
                if msg.get_type() in ('TUNNEL','MISSION_COUNT','MISSION_ACK','MISSION_ITEM_INT','MISSION_REQUEST_INT'):
                    from .mission_transport import ingest_mav
                    ingest_mav(self, msg)
                for raw in self._mav_convert.frames(msg):
                    self._ingest_frame(raw)
                    frames.append(raw)
        return frames

    def take_mavlink_frames(self) -> list[tuple[str, bytes]]:
        with self._lock:
            frames = list(self._mav_pending)
            self._mav_pending.clear()
            return frames

    def mavlink_request(self, raw_frame: bytes, match, timeout: float = 0.5):
        """@brief 发送一条 MAVLink 帧并在单读线程流中匹配一条回复（参数/控制扩展通用）。"""
        if self.protocol != 'mavlink':
            raise RuntimeError('当前串口未处于 MAVLink 模式')
        w = {'match': match, 'msg': None, 'event': threading.Event()}
        with self._lock:
            self._mav_waiters.append(w)
        try:
            # send_raw 按帧原子写锁写出；调用方负责传入标准/授权消息
            self.send_raw(raw_frame)
            deadline = time.monotonic() + max(0.01, float(timeout))
            while not w['event'].wait(min(0.02, max(0.0, deadline - time.monotonic()))):
                if time.monotonic() >= deadline:
                    break
            return w['msg']
        finally:
            with self._lock:
                if w in self._mav_waiters:
                    self._mav_waiters.remove(w)

    def send_mavlink(self, data: bytes) -> int:
        if self.protocol != 'mavlink' or self._mode != 'telemetry':
            raise RuntimeError('串口未处于 MAVLink 遥测模式')
        from .mission_transport import reserved_mav
        if reserved_mav(data):
            raise RuntimeError('任务控制必须通过已授权的 LinkHub 会话')
        count = self.send_raw(data)
        with self._lock:
            self._cmd_written += 1
        return count

    def _ingest_frame(self, raw: bytes) -> None:
        """@brief 记录功能码计数与解码快照，写时序缓冲与记录器，
        并唤醒等待中的参数请求

        @param raw 一帧完整且两项校验都已通过的匿名帧（split_frames 或
                   MAVLink 转换器产出），这里直接取字段，不再重新切帧。
        @note  报警不在这里评估，改由 _hist_loop 按 10 Hz 定时评估。
        """
        # 与 anocom.extract_frames 一致：只认飞控(0x05)发往地面站(0xFF)的帧，其余照常转发但不解码
        if len(raw) < 8 or raw[1] != anocom.LOCAL_ADDR:
            return
        if raw[2] != anocom.GND_ADDR and not (raw[2]==0xfe and raw[3] in (0,0x60,0x61,0xf7)):
            return
        f = anocom.Frame(raw[3], bytes(raw[6:-2]), raw[-2], raw[-1], True)
        try:
            dec = anocom.decode_frame(f)
        except Exception:
            dec = None
        now = time.time()
        with self._lock:
            self._funcs[f.func] = self._funcs.get(f.func, 0) + 1
            if dec:
                self._func_rx[f.func] = now
                self._latest[f.func] = dec
            # 唤醒参数请求（持续收集，批量读参数时要收多帧）；match 在入队时过滤，隔离并发请求
            for w in self._waiters:
                if w['func'] == f.func:
                    predicate = w.get('match')
                    if predicate is not None:
                        try:
                            if not predicate(f.payload):
                                continue
                        except Exception:
                            continue
                    w['frames'].append(f)
                    w['hit'] = True
                    w['event'].set()
        if dec:
            if 'monitor' in self.modules and self._replay is None:
                self._record_hist(dec, ts=now, func=f.func)
            rec = self._recorder
            if rec is not None and 'record' in self.modules:
                if rec.format == 'ulg':
                    rec.submit(f.func, f.payload if f.func == anocom.FUNC_ACTUATOR_OUT else dec)
                elif rec.format == 'csv':
                    self._write_record(now)

    def packet_snapshot(self, watch):
        with self._lock:
            replay = self._replay is not None
            hil = self.protocol.startswith('hil-') and not replay
            snapshot = self._packets.capture(watch, 350 if hil else 2000)
            snapshot.update(source='replay' if replay else self.protocol, port='' if replay else self.port,
                            mode=self._mode, running=self.running or replay,
                            paused=bool(replay and (self._replay.paused or self._replay.exited)))
        return expand(snapshot, watch)

    def clear_packets(self, generation):
        # 只重置本页的接收统计与原帧。换源后到达的旧请求不得清空新链路。
        with self._lock:
            if generation != self._packets.generation:
                return False
            previous, self._packets = self._packets, PacketCache()
        del previous
        return True

    # ---------- 时序缓冲 ----------
    def _record_hist(self, dec: dict, ts: float | None = None, func: int = 0,
                     *, replay_source=None) -> None:
        """@brief 实时和回放分别按接收时间和日志原始时间入库，单位为秒。"""
        now = time.time() if ts is None else float(ts)
        pairs = [(k, float(v)) for k, v in dec.items()
                 if not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(v)]
        if not pairs or not math.isfinite(now):
            return
        with self._lock:
            # 入锁前可能刚发生切源或旧回放线程才结束等待。
            if self._replay is not replay_source:
                return
            for k, val in pairs:
                dq = self._hist.get(k)
                if dq is None:
                    dq = deque(maxlen=self._hist_maxlen)
                    self._hist[k] = dq
                dq.append((now, val))
            wake = self._wave_wake
            if wake is None:
                return
            self._wave_seq += 1
            self._wave_ring.append((now, func, pairs))
        wake()

    def _reset_wave_locked(self) -> None:
        self._wave_ring.clear()
        self._wave_gen = next(_wave_generations)
        self._wave_seq = 0

    def set_wave_wake(self, callback) -> None:
        """@brief 首个波形窗口启用通知，最后一个离开时释放增量缓冲。"""
        with self._lock:
            self._wave_wake = callback
            if callback is None:
                self._wave_ring.clear()

    def wave_cursor(self) -> tuple[int, int]:
        with self._lock:
            return self._wave_gen, self._wave_seq

    def wave_delta(self, gen: int, after_seq: int, max_items: int = 512,
                   channels: set[str] | None = None) -> dict:
        """@brief 从队尾反向取增量，持锁时间只与新行数有关。每个连接单独推进游标。"""
        with self._lock:
            current, seq = self._wave_gen, self._wave_seq
            replay = self._replay is not None
            count = seq - after_seq
            reset = gen != current or not 0 <= count <= min(len(self._wave_ring), max_items)
            # 超过单包预算时及时发送最新一小段，缺失区间由历史接口补齐。
            take = min(seq, len(self._wave_ring), max(1, max_items), 32) if reset else count
            rows = list(itertools.islice(reversed(self._wave_ring), take))
        groups = []
        for stamp, func, pairs in reversed(rows):
            # 只合并相邻同构帧。多主题 ULog 会在同一功能码下交错出现不同的列。
            if channels is not None:
                pairs = [(k, v) for k, v in pairs if k in channels]
                if not pairs:
                    continue
            keys = [k for k, _ in pairs]
            if not groups or groups[-1]['func'] != func or groups[-1]['k'] != keys:
                groups.append({'func': func, 'k': keys, 'r': []})
            groups[-1]['r'].append([stamp, *(v for _, v in pairs)])
        return {'type': 'wave', 'gen': current, 'seq': seq, 'reset': reset,
                'replay': replay, 'f': groups}

    def hist_series(self, channels: list[str], n: int = 2000,
                    since: float | None = None) -> dict:
        """@brief 取若干通道最近 n 个点：{通道: [[t, v], ...]}

        @param since 只取时间戳大于 since（Unix 秒）的点；前端增量拉取用，
                     从尾部向前扫，追平后每次只复制几十个点，不再在锁内复制整条缓冲
        """
        # 锁内仅拷贝所需样本的引用。HTTP 和 wave 共用相同的浮点时标，避免舍入形成重影。
        selected = {}
        with self._lock:
            for name in channels:
                dq = self._hist.get(name)
                if not dq:
                    continue
                tail = itertools.islice(reversed(dq), max(0, n))
                if since is not None:
                    tail = itertools.takewhile(lambda point: point[0] > since, tail)
                selected[name] = list(tail)
        return {key: [[t, v] for t, v in reversed(rows)] for key, rows in selected.items()}

    def hist_raw(self, channel: str) -> list:
        """@brief 取单通道原始 [(t, v)] 序列（分析模块用）"""
        with self._lock:
            dq = self._hist.get(channel)
            return list(dq) if dq else []

    def hist_channels(self, min_len: int = 20) -> list[dict]:
        """@brief 列出样本数足够的通道"""
        with self._lock:
            return [{'name': k, 'n': len(dq)}
                    for k, dq in sorted(self._hist.items()) if len(dq) >= min_len]

    def clear_hist(self) -> None:
        """@brief 清空时序缓冲（开始回放前必须清，否则新旧数据混在一起没法分析）"""
        with self._lock:
            self._hist.clear()
            self._history.clear()
            self._reset_wave_locked()

    # ---------- 报警 ----------
    def flat_snapshot(self) -> dict:
        """@brief 把按功能码分组的最新解码值合并成一层字段字典

        @note 报警引擎和 CSV 记录器按 roll_deg、gps_sats 这类字段名取值，
              直接传 {功能码: {...}} 会让它们一个字段都读不到。
              同名字段按功能码升序覆盖。
        """
        with self._lock:
            flat: dict = {}
            for func in sorted(self._latest):
                flat.update(self._latest[func])
        return flat

    def _feed_alarms(self) -> None:
        """@brief 定时评估报警；link_age_s 取距最近一次收到串口字节的秒数"""
        alarms = self._alarms
        if alarms is None:
            return
        now = time.time()
        with self._lock:
            last_rx_ms = self._last_rx_ms
        link_age = (now - last_rx_ms / 1000.0) if last_rx_ms else None
        try:
            evs = alarms.feed(self.flat_snapshot(), link_age_s=link_age, now=now)
        except Exception:
            evs = []
        if evs:
            with self._lock:
                for ev in evs:
                    self._alarm_events.append({**ev, 'ts': round(now, 3)})

    def alarms_state(self, events_limit: int | None = None) -> dict:
        """@brief 报警引擎状态 + 事件历史（切页不丢）

        @param events_limit 只返回最近若干条事件；None 返回全部。
                            WebSocket 每拍推送只带最近 50 条，完整历史走 /api/alarms。
        """
        if self._alarms is None:
            return {'enabled': False, 'events': [], 'events_total': 0,
                    'active': [], 'thresholds': {}}
        try:
            snap = self._alarms.snapshot()
        except Exception:
            snap = {}
        with self._lock:
            total = len(self._alarm_events)
            if events_limit is None:
                events = list(self._alarm_events)
            else:
                events = list(itertools.islice(reversed(self._alarm_events), max(0, events_limit)))
                events.reverse()
        return {'enabled': True, **snap, 'events': events, 'events_total': total}

    def alarms_clear(self) -> None:
        with self._lock:
            self._alarm_events.clear()
        if self._alarms is not None:
            try:
                self._alarms.clear_events()
            except Exception:
                pass

    def enable_alarms(self) -> None:
        """@brief 启用报警引擎（复用 GCS 的规则与阈值）"""
        try:
            import alarms as gcs_alarms
            self._alarms = gcs_alarms.AlarmEngine()
        except Exception as exc:
            self._last_error = f'报警引擎不可用: {exc}'

    # ---------- 记录 ----------
    def _write_record(self, now: float | None = None) -> None:
        """@brief 兼容 CSV 快照模式，只采集最近两秒内有效的功能码，逐帧模式独立记录。"""
        rec = self._recorder
        if rec is None or rec.format != 'csv':
            return
        now = time.time() if now is None else now
        if now - self._rec_last < RECORD_PERIOD_S:
            return
        snap = {'t_ms': round(now * 1000.0, 1)}
        with self._lock:
            for code in sorted(self._latest):
                age = now - self._func_rx.get(code, 0)
                if 0 <= age <= LINK_STALE_MS / 1000:
                    snap.update(self._latest[code])
        rec.submit(None, snap)
        self._rec_last = now

    def record_start(self, path: str) -> str:
        """@brief 扩展名决定记录格式，重名时返回独占创建的实际路径。"""
        with self._media_lock, self._serial_write_lock:
            self._check_idle()
            if self._replay is not None:
                raise RuntimeError('请先结束回放再录制实时数据')
            self._rec_last = 0.0
            self._recorder = Recording(Path(path), self.protocol)
            return str(self._recorder.path)

    def _check_idle(self):
        if self._bench_owner is not None:
            raise RuntimeError('HIL 正在独占监控源')
        if self._board_port or self.mode != 'telemetry':
            raise RuntimeError('请先退出板载读取或调试模式')
        if self._recorder is not None:
            if self._recorder.thread.is_alive():
                raise RuntimeError('正在录制，请先停止并保存当前记录')
            self.record_stop()

    def record_stop(self) -> None:
        with self._media_lock:
            rec = self._recorder
            if rec is not None:
                rec.stop()
                self._last_record = rec.state()
                self._recorder = None

    def record_state(self) -> dict:
        rec = self._recorder
        if rec is not None:
            return rec.state()
        return {'on': False, 'file': None, 'last': self._last_record}

    # ---------- 回放 ----------
    def replay_start(self, path: str, speed: float = 0.5) -> dict:
        """@brief 解析成功才替换当前会话。所有回放数据只进入显示和分析缓冲。"""
        with self._media_lock:
            self._check_idle()
            timeline = Timeline(Path(path), speed)
            with self._serial_write_lock, self._playback:
                self._check_idle()
                self._seek_locked(timeline, 0)
                self._launch_replay(timeline)
                return timeline.status()

    def _seek_locked(self, timeline: Timeline, index: int) -> None:
        # 持有回放条件锁，索引重建期间串口锁仍可用于接收与转发。
        history, snapshot = timeline.window(index, self._hist_maxlen)
        with self._lock:
            self._hist = history
            self._history.clear()
            self._reset_wave_locked()
            self._replay = timeline
            self._packets = PacketCache()
            self._packets.put(f'LOG:{timeline.layout_index[index]}', time.monotonic(), timeline.row(index), '回放记录')
            self._replay_snap = snapshot
            timeline.index = index
        timeline.reanchor()
        self._playback.notify_all()

    def _launch_replay(self, timeline):
        timeline.exited = False
        self._replay_thread = threading.Thread(target=self._replay_loop, args=(timeline,),
                                               name='link-replay', daemon=True)
        self._replay_thread.start()

    def replay_control(self, session_id: str, *, position_ms=None, speed=None,
                       paused=None, step=None) -> dict:
        """@brief 同一次请求可原子地定位、调速、暂停。单步按原始行定位并暂停。"""
        with self._media_lock, self._playback:
            timeline = self._replay
            if timeline is None or timeline.id != session_id:
                raise RuntimeError('回放已切换，请刷新后重试')
            if speed is not None:
                check_speed(speed)
            if step is not None and (position_ms is not None or step not in (-1, 1)):
                raise ValueError('单步与定位不能同时操作')
            index = timeline.index if position_ms is None else timeline.target(position_ms)
            if step is not None:
                index = max(0, min(len(timeline.times) - 1, index + step))
                paused = True
            if index != timeline.index:
                self._seek_locked(timeline, index)
            if speed is not None:
                timeline.speed = speed
            if paused is not None:
                timeline.paused = paused
            timeline.reanchor()
            if not timeline.finished and timeline.exited:
                self._launch_replay(timeline)
            self._playback.notify_all()
            return timeline.status()

    def replay_stop(self, session_id=None) -> None:
        with self._media_lock:
            with self._playback:
                if session_id is not None and getattr(self._replay, 'id', None) != session_id:
                    raise RuntimeError('回放已切换，请刷新后重试')
                with self._lock:
                    if self._replay is not None:
                        self._packets = PacketCache()
                        self._hist.clear()
                        self._history.clear()
                        self._reset_wave_locked()
                    self._replay = None
                    self._replay_snap = {}
                self._playback.notify_all()
                thread = self._replay_thread
                self._replay_thread = None
            if thread:
                thread.join()

    def replay_state(self) -> dict:
        with self._playback:
            if isinstance(self._replay, Timeline):
                return self._replay.status()
            return {'on': self._replay is not None, 'file': None, 'speed': 0.5}

    def _replay_loop(self, timeline: Timeline) -> None:
        try:
            while True:
                with self._playback:
                    if self._replay is not timeline:
                        return
                    if timeline.finished:
                        timeline.exited = True
                        return
                    if timeline.paused:
                        self._playback.wait()
                        continue
                    if timeline.speed == 0:
                        self._seek_locked(timeline, len(timeline.times) - 1)
                        timeline.exited = True
                        return
                    delay = timeline.wait_seconds()
                    if delay > 0:
                        self._playback.wait(min(delay, 1))
                        continue
                    index = timeline.index + 1
                    row = timeline.row(index)
                    self._record_hist(row, ts=row['t_ms'] / 1000, func=-1, replay_source=timeline)
                    with self._lock:
                        self._packets.put(f'LOG:{timeline.layout_index[index]}', time.monotonic(), row, '回放记录')
                        if timeline.multi:
                            self._replay_snap.update(row)
                        else:
                            self._replay_snap = row
                        timeline.index = index
        except Exception as exc:
            with self._playback:
                timeline.error = f'回放失败：{exc}'
                timeline.paused = True
                timeline.exited = True

    # ---------- 模块开关 ----------
    def set_modules(self, requested: list[str]) -> dict:
        """@brief 切换功能模块组合（自动补齐或拒绝依赖）

        @param requested 想要的模块 id 列表
        @return {'modules': [...], 'rejected': [...]}
        """
        from . import modules as M
        final, rejected = M.resolve(list(requested or []))
        self.modules = set(final)
        # 关闭 monitor 时清空解码态，避免界面显示冻结的旧数据
        if 'monitor' not in self.modules:
            with self._lock:
                self._packets = PacketCache()
                self._latest.clear()
                self._func_rx.clear()
                self._hist.clear()
                self._history.clear()
                self._reset_wave_locked()
        if 'record' not in self.modules:
            self.record_stop()
            self.replay_stop()
        if 'alarm' not in self.modules:
            self._alarms = None
        elif self._alarms is None:
            self.enable_alarms()
        if 'diag' not in self.modules and self._mode == 'dbg':
            self.dbg_exit()
        return {'modules': final, 'rejected': rejected}

    def modules_state(self) -> dict:
        from . import modules as M
        return {'enabled': [m for m in M.ALL_IDS if m in self.modules],
                'all': M.describe()}

    # ---------- 校准（磁标定向导） ----------
    def calib_wizard(self) -> list[dict]:
        from .mag_panel import ACTIONS
        names = ('读取 RAM 与 Flash','判读本轮','三轴引导','自由采集','停止','拟合并应用',
                 '保存到 Flash 并读回','从 Flash 恢复','写入 RAM 并读回','朝北复核','朝东复核')
        return [dict(id=key,title=title) for key,title in zip(ACTIONS,names)]

    def calib_step(self, step_id: str, **kwargs) -> dict:
        from .mag_panel import execute
        return execute(self, step_id, **kwargs)

    def calib_state(self) -> dict:
        with self._lock:
            return {'data': dict(self._calib), 'assess': dict(self._calib_assess)}

    def calib_reset(self) -> None:
        with self._lock:
            self._calib = {}
            self._calib_assess = {}

    # ---------- hex 原始字节监听 ----------
    def hex_watch(self, on: bool) -> None:
        """@brief 开关原始字节转储（排障用：一眼分清没数据/乱码/DBG 文本/AnoCom 帧）"""
        self._hex_on = bool(on)
        with self._lock:
            self._hex_buf.clear()

    def hex_take(self, max_bytes: int = 512) -> dict:
        """@brief 取走累积的原始字节，返回 hex 与 ASCII 转储"""
        with self._lock:
            chunk = bytes(self._hex_buf[:max_bytes])
            del self._hex_buf[:max_bytes]
        return {
            'hex': ' '.join(f'{b:02x}' for b in chunk),
            'ascii': ''.join(chr(b) if 32 <= b < 127 else '·' for b in chunk),
            'n': len(chunk),
        }

    # ---------- 设备信息 ----------
    def request_device_info(self, timeout: float = 1.0) -> dict | None:
        """@brief 读设备信息帧（0xE0 CMD 0x00 → 固件回 0xE3）"""
        if not self.running:
            return None
        frame = anocom.encode_frame(anocom.FUNC_PARAM_CMD, bytes([0x00, 0, 0, 0, 0]))
        got = self.request_many([frame], [anocom.FUNC_DEVICE_INFO], timeout)
        frames = got.get(anocom.FUNC_DEVICE_INFO, [])
        for f in frames:
            dec = anocom.decode_device_info(f.payload)
            if dec:
                return dec
        return None

    # ---------- DBG 文本台 ----------
    @property
    def mode(self) -> str:
        return self._mode

    def dbg_enter(self) -> bool:
        """@brief 进入固件 DBG 文本台（此后固件停发遥测，UDP 分发同步暂停）"""
        if not self.running:
            return False
        if 'diag' not in self.modules:
            raise RuntimeError('诊断模块未启用（设置 → 功能模块里打开「固件诊断」）')
        from blackbox import DbgSession
        with self._serial_write_lock:
            if self._board_port:
                raise RuntimeError('板载日志读取中')
            if self._dbg is None:
                self._dbg = DbgSession(self.send_raw)
            self._dbg.reset_export()
            self._dbg.enter()
            self._mode = 'dbg'
        return True

    def dbg_exit(self) -> bool:
        """@brief 退出 DBG 回到遥测"""
        with self._serial_write_lock:
            if self._board_port:
                return False
            if self._dbg is not None:
                self._dbg.reset_export()
                self._dbg.exit()
            self._mode = 'telemetry'
        return True

    def dbg_cmd(self, line: str) -> bool:
        if any('runmode' in part.lower() for part in line.splitlines()) or '\x00' in line:
            return False  # 仅本机专用流程申请复位；拒绝通用控制台或助手代发
        if self._board_port or self._mode != 'dbg' or self._dbg is None:
            return False
        self._dbg.send_cmd(line)
        return True

    def _dbg_feed(self, chunk: bytes) -> None:
        sess = self._dbg
        if sess is None:
            return
        try:
            sess.feed(chunk)
            text = sess.drain_text()
        except Exception:
            return
        if not text:
            return
        with self._lock:
            for line in text.split('\n'):
                if line.strip():
                    self._dbg_lines.append(line.rstrip('\r'))
        # 校准向导由专用会话消费完整应答，通用控制台的历史行不能覆盖本轮状态。

    def dbg_lines(self, n: int = 200) -> list[str]:
        with self._lock:
            return list(self._dbg_lines)[-n:]

    def dbg_clear(self) -> None:
        with self._lock:
            self._dbg_lines.clear()

    # ---------- 黑匣子 ----------
    def flash_export(self, start: int, count: int, timeout: float = 0.0) -> bytes:
        """@brief 分片导出 Flash 记录（每片 16 页，失败重试 3 次）

        @param start 起始页；count 页数
        @return 原始页字节；失败返回已取到的部分（可能为空）
        @note  DAP-Link VCP 在大流量下会丢字节，实测 32 页以上必丢，
                所以必须分片 + 按 n×2048B 长度校验。
        """
        if self._board_port or self._mode != 'dbg' or self._dbg is None:
            raise RuntimeError('需要先进入 DBG 模式')
        CHUNK = 16
        total = bytearray()
        page, remaining = start, count
        while remaining > 0:
            n = min(remaining, CHUNK)
            got = None
            for _ in range(3):
                done = threading.Event()
                piece: list[bytes] = []
                self._dbg.start_export(
                    page, n,
                    lambda raw, p=piece, d=done: (p.append(raw), d.set()))
                if done.wait(timeout or (2 + n * 0.02)) and piece and len(piece[0]) == n * 2048:
                    got = piece[0]
                    break
            if got is None:
                break
            total.extend(got)
            page += n
            remaining -= n
        return bytes(total)

    # ---------- 对外查询 ----------
    def status(self) -> dict:
        now = time.time()
        with self._lock:
            uptime = max(0.0, now - self._started_at) if self._started_at else 0.0
            # 最近 1 秒帧率
            cutoff = now - 1.0
            while self._fps_window and self._fps_window[0] < cutoff:
                self._fps_window.popleft()
            fps = float(len(self._fps_window))
            frames = self._frames_total
            head = {
                'running': self.running,
                'mirror': bool(self.mirror),
                'port': self.port,
                'baud': self.baud,
                'mode': self._mode,
                'protocol': self.protocol,
                'mavlink_rx': dict(self._mav_types),
                'modules': sorted(self.modules),
                'uptime_s': round(uptime, 1),
                'bytes_total': self._bytes_total,
                'frames_total': frames,
                'bad_total': self._bad_total,
                'fps': round(fps, 1),
                'fps_avg': round(frames / uptime, 1) if uptime > 1 else 0.0,
                'pkts_total': self._pkt_total,
                'cmd_written': self._cmd_written,
                'uplink_blocked': self._uplink_blocked,
                'last_rx_age_ms': round(now * 1000.0 - self._last_rx_ms, 1) if self._last_rx_ms else None,
                'last_error': self._last_error,
                'link_state': ('reconnecting' if self._link_state == 'reconnecting'
                               else ('down' if not self.running
                                     else ('stalled' if (self._last_rx_ms
                                           and now * 1000.0 - self._last_rx_ms > LINK_STALE_MS)
                                           else 'ok'))),
                'reconnects': self._reconnects,
                'udp_tx': {k: dict(v) for k, v in self._tx_counts.items()},
                'directed': list(self._directed),
                'open_uplink': self.open_uplink,
                'udp': {
                    'local': self.udp_local,
                    'assistant': self.udp_assistant,
                    'broadcast': self.udp_broadcast if self.enable_broadcast else None,
                    'unicast': [f'{ip}:{port}' for ip, port in self.udp_unicast],
                    'cmd': self.udp_cmd if self.protocol == 'anocom' else None,
                },
            }
            return head

    def telemetry(self) -> dict:
        """@brief 返回按功能码分组的最新解码值；回放中附加 replay 快照"""
        with self._lock:
            out = {str(k): v for k, v in sorted(self._latest.items())}
            if self._replay_snap:
                out['replay'] = dict(self._replay_snap)
            return out

    def ages(self, now: float | None = None) -> dict:
        """@brief 各功能码距最近一次有效帧的毫秒数：{"3": 12.5, ...}

        @note 前端据此逐类判断数据是否过期。整条链路在线不代表每类帧都在更新，
              例如姿态帧单独断流时，其余帧仍在刷新。
        """
        with self._lock:
            stamp = time.time() if now is None else now
            return {str(k): round(max(0.0, stamp - t) * 1000.0, 3)
                    for k, t in sorted(self._func_rx.items())}

    def func_age_ms(self, func: int) -> float | None:
        """@brief 单个功能码距最近一次有效帧的毫秒数；从未收到返回 None"""
        with self._lock:
            t = self._func_rx.get(func)
        return None if t is None else (time.time() - t) * 1000.0

    def functions(self) -> dict:
        with self._lock:
            out = {}
            for func, count in sorted(self._funcs.items()):
                out[str(func)] = {
                    'count': count,
                    'name': anocom.FUNC_NAMES.get(func, f'0x{func:02X}'),
                }
            return out

    # ---------- 发送 ----------
    def park_usb(self, owner):
        """先让唯一读线程确认静默，再把串口交给独占子进程。"""
        with self._serial_write_lock:
            if (owner is None or self._bench_owner is not owner or self.protocol!='anocom' or self.baud!=4000000
                    or not self.running or self._parked.is_set() or self._waiters):
                raise RuntimeError('串口未空闲或不是 4M AnoCom USB 连接')
            self._park.set()
            if not self._parked.wait(.6):
                self._park.clear()
                raise RuntimeError('接收线程未确认暂停，不接管 USB')
            try:
                with self._lock:
                    if self._latest.get(6,{}).get('unlocked') or self._waiters:
                        raise RuntimeError('飞控曾报告解锁或仍有待处理请求')
                    self._latest.clear()
                    self._func_rx.clear()
                    self._last_rx_ms=0
                    self._packets=PacketCache()
                    self._fps_window.clear()
                    self._history.clear()
                    self._hist.clear()
                    self._reset_wave_locked()
                    self._hex_buf.clear()
                self._ser.close()
                self._ser=None
            except BaseException:
                self._park.clear()
                raise

    def resume_usb(self, owner):
        with self._serial_write_lock:
            if owner is None or self._bench_owner is not owner or not self._park.is_set():
                return
            try:
                if not self._stop.is_set():
                    self._ser=self._open_port()
            except Exception as exc:
                # 原读线程会按原身份退避重连，不为恢复遥测发任何模式指令。
                self._last_error=f'恢复 USB 监控失败：{exc}'
            finally:
                self._park.clear()

    def reserve_for_bench(self, owner):
        """与录放、板载下载、写串口共用互斥。保留原链路句柄及普通接收缓存。"""
        with self._media_lock, self._serial_write_lock:
            if (self._bench_owner is not None or self._board_port or self._recorder or
                    self._replay is not None or self._mode != 'telemetry'):
                raise RuntimeError('请先结束日志、回放、板载下载或诊断会话')
            self._bench_owner = owner

    def release_bench(self, owner):
        with self._serial_write_lock:
            if self._bench_owner is owner:
                self._bench_owner = None

    def send_raw(self, data: bytes) -> int:
        """@brief 原始字节写串口（调用方保证是完整帧）"""
        if self.mirror:
            raise RuntimeError('当前只读镜像不允许写串口')
        with self._serial_write_lock:
            if self._bench_owner is not None:
                raise RuntimeError('HIL 监控期间真实串口为只读')
            if self._board_port:
                raise RuntimeError('板载日志读取中，串口已独占')
            ser = self._ser
            if not ser or not ser.is_open:
                raise RuntimeError('链路未连接')
            ser.write(data)
            ser.flush()
        return len(data)

    def send_func(self, func: int, payload: bytes = b'') -> bytes:
        if self.protocol != 'anocom':
            raise RuntimeError('当前串口使用 MAVLink，请通过 MAVLink 地面站操作')
        frame = anocom.encode_frame(func, payload)
        self.send_raw(frame)
        return frame

    def request(self, frame: bytes, want_func: int, timeout: float = 1.0, match=None):
        """@brief 发一帧并等待指定功能码（且满足 match）的回应"""
        got = self.request_many([frame], [want_func], timeout, match=match)
        frames = got.get(want_func, [])
        return frames[0] if frames else None

    def request_many(self, frames: list[bytes], funcs: list[int],
                     timeout: float = 1.0, expect: int | None = None, match=None) -> dict[int, list]:
        """@brief 连发多帧并收集匹配回应（参数批量读用）

        @param frames 要依次发送的完整帧
        @param funcs  期待的回应功能码列表
        @param expect 期望收到的回帧总数；None 表示收到任一帧即可返回
        @param match  可选的 payload 过滤函数，在收帧线程入队时即执行，隔离并发请求
        @return {func: [Frame, ...]}
        """
        if self.protocol != 'anocom':
            raise RuntimeError('当前串口使用 MAVLink，请通过 MAVLink 地面站操作')
        frames = list(frames)
        predicates = {}
        if match is not None:
            predicates = {func: match for func in funcs}
        elif frames and list(funcs) == [anocom.FUNC_PARAM_WRITE_READ]:
            # 批量读参数时按请求帧 ID 精确匹配，避免其它请求的迟到值帧触发提前退出
            wanted_ids = set()
            for f in frames:
                if len(f) >= 14 and f[3] == anocom.FUNC_PARAM_CMD and f[6] == 0x02:
                    wanted_ids.add(f[7] | (f[8] << 8))
            if wanted_ids and len(wanted_ids) == len(frames):
                predicates[anocom.FUNC_PARAM_WRITE_READ] = (
                    lambda p, ids=frozenset(wanted_ids): len(p) >= 2 and (p[0] | (p[1] << 8)) in ids)

        waiters = []
        for func in funcs:
            pred = predicates.get(func)
            w = {'func': func, 'frames': [], 'hit': False, 'match': pred,
                 'event': threading.Event()}
            waiters.append(w)
        with self._lock:
            self._waiters.extend(waiters)
        try:
            for frame in frames:
                self.send_raw(frame)
            deadline = time.monotonic() + max(0.0, float(timeout))
            while True:
                with self._lock:
                    got = sum(len(w['frames']) for w in waiters)
                if expect is not None and got >= expect:
                    break
                if expect is None and got > 0:
                    break
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                time.sleep(min(0.005, remaining))
            with self._lock:
                out = {}
                for w in waiters:
                    out.setdefault(w['func'], []).extend(w['frames'])
                return out
        finally:
            with self._lock:
                for w in waiters:
                    if w in self._waiters:
                        self._waiters.remove(w)
