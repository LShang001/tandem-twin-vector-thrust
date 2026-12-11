# -*- coding: utf-8 -*-
"""MAVLink v2 出口：把 AnoCom 解码遥测翻译成 MAVLink，供 QGC / Mission Planner 接入。

@file    linkhub/mavlink_out.py
@module  GCS/LinkHub（MAVLink 出口）
@brief   以「飞控」身份（sysid=1/compid=1）把 AnoCom 遥测编码为 MAVLink v2，
         UDP 单播给已学习到的地面站客户端；客户端发来任何包即被记为对端。
@details 输入：core.telemetry() 的解码快照（0x01/0x03/0x05/0x06/0x07/0x08/
         0x0D/0x0F 等）；处理：按 20Hz 基拍分频编码 HEARTBEAT/SYS_STATUS/
         ATTITUDE/RAW_IMU/GLOBAL_POSITION_INT/VFR_HUD/GPS_RAW_INT/RC_CHANNELS/
         HOME_POSITION，并响应 TIMESYNC/PING/REQUEST_DATA_STREAM；
         输出：UDP 数据报到客户端，状态字典给 REST/界面/CLI。
@theory  N/A（协议适配层）
@ref     REF-116
@ref     TandemVec_FCS/GCS/server/mavlink_service.py
@frame   MAVLink v2（0xFD 起始），飞控 sysid=1 compid=1
@units   MAVLink 原生单位：rad、rad/s、mrad/s、mG、degE7、mm、cm/s、cdeg、mV、cA
@note    ★ GCS 里的 mavlink_service 是「地面站角色」实现（sysid=255，收遥测）；
           本模块是「飞控角色」实现，两者方向相反、不能互相替代。
         ★ pymavlink 只是打包器：缺它时本模块启动失败并明确报错，AnoCom 主链路不受影响。
         ★ 端口含义：本机绑定 mavlink_port（默认 14550）收客户端请求，
           发往「最近收到过包的客户端地址」；QGC 连 udp:14550 即可。
"""
from __future__ import annotations

import math
import socket
import threading
import time
from collections import deque

from .core import LINK_STALE_MS
from .mavlink_input import complete_mavlink_datagram, mavlink2


RAD = math.pi / 180.0
G = 9.80665

INT32_MIN, INT32_MAX = -2147483648, 2147483647
UINT8_MAX, UINT16_MAX = 255, 65535


def _pick(d: dict, *keys, default=0.0):
    """按顺序取第一个"存在"的字段：只有缺失(None)才跳过，0 是合法读数。"""
    for k in keys:
        v = d.get(k)
        if v is not None:
            return v
    return default


def _f(v, default: float = 0.0) -> float:
    """转 float 并挡掉 NaN/Inf —— 非有限值原样发出会让 QGC 仪表乱跳或报错。"""
    try:
        x = float(v)
    except (TypeError, ValueError):
        return default
    return x if math.isfinite(x) else default


def _i32(v) -> int:
    return max(INT32_MIN, min(INT32_MAX, int(round(v))))


def _u16(v, unknown: int = UINT16_MAX) -> int:
    return max(0, min(unknown, int(round(v))))


def _u8(v) -> int:
    return max(0, min(UINT8_MAX, int(round(v))))


def _deg_e7(v, limit: float) -> int:
    """经纬度按 ±limit 钳制后转 1e7 定标整数。"""
    return _i32(max(-limit, min(limit, _f(v))) * 1e7)


def _wrap_pi(a: float) -> float:
    """角度归一到 [-π, π]：MAVLink 的 ATTITUDE 角以此为准，超界值会让 QGC 画到反方向。"""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _clamp_pi(a: float) -> float:
    """滚转/俯仰限在 ±π（物理上到不了更大，越界必是坏帧）。"""
    return max(-math.pi, min(math.pi, a))


class _Sink:
    """pymavlink 把编码后的字节写到这里，由发送循环取出。"""

    def __init__(self):
        self.buf = bytearray()

    def write(self, data):
        self.buf.extend(data)
        return len(data)


class MavlinkOut:
    """在同一个 UDP 端口提供 AnoCom 遥测镜像或 MAVLink 原帧中转。"""

    def __init__(self, core, port: int = 14550, sysid: int = 1,
                 compid: int = 1, rate_hz: float = 20.0,
                 extra_targets: list | None = None, native_uplink: bool = False):
        if mavlink2 is None:
            raise RuntimeError('MAVLink 出口需要 pymavlink')
        self.core = core
        self.port = int(port)
        self.sysid = int(sysid)
        self.compid = int(compid)
        self.rate_hz = max(1.0, min(50.0, float(rate_hz)))
        self.extra_targets = [tuple(t) for t in (extra_targets or [])]
        self.native_uplink = native_uplink

        self.sink = _Sink()
        self.mav = mavlink2.MAVLink(self.sink)
        self.mav.srcSystem = self.sysid
        self.mav.srcComponent = self.compid
        self.mav.robust_parsing = True

        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._threads: list[threading.Thread] = []
        self._sock: socket.socket | None = None

        # 客户端表：addr -> 最近收包时刻；只发给自己冒过泡的对端
        self._clients: dict[tuple, float] = {}
        # 各消息发送计数与最后时刻（界面看"发了什么、发多少"）
        self.sent: dict[str, int] = {}
        self.last_sent: dict[str, float] = {}
        self.rx_pkts = 0
        self.tx_pkts = 0
        self.tx_bytes = 0
        self.error = ''
        # 最近若干条编码错误（只留最后一条会掩盖前几条）
        self.errors: deque[str] = deque(maxlen=5)
        self.started_at = 0.0
        # 起始时刻：time_boot_ms 用 boot 基准而不是 epoch（MAVLink 规范如此）
        self._t0 = 0.0
        self._tick = 0
        self._home: dict | None = None
        # 状态文本去重：解锁/模式/链路通断变化时才发 STATUSTEXT
        self._last_hb_state: tuple | None = None
        self._last_link_ok: bool | None = None

    # ---------- 生命周期 ----------
    def start(self) -> None:
        if self._sock is not None:
            return
        # 端口顺延：QGC 常自己占 14550，绑定失败时试后续 9 个，实际端口写回 self.port
        # ★ 不设 SO_REUSEADDR：Windows 下它允许两个 socket 绑同一端口但只把包交给其中一个，
        #   会造成"绑成功却收不到客户端心跳、一个包都不发"的静默故障。
        last_err = ''
        sock = None
        for p in range(self.port, self.port + 10):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            # 允许把镜像发给子网定向广播地址（extra_targets 里写 x.x.x.255 时不过 EACCES）
            s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            try:
                s.bind(('0.0.0.0', p))
                sock = s
                self.port = s.getsockname()[1]
                break
            except OSError as exc:
                last_err = str(exc)
                try:
                    s.close()
                except Exception:
                    pass
        if sock is None:
            raise RuntimeError(f'MAVLink UDP 端口不可用（{self.port}起 10 个都被占）: {last_err}')
        sock.setblocking(False)
        self._sock = sock
        self._stop.clear()
        self.started_at = time.time()
        self._t0 = time.perf_counter()
        self._tick = 0
        self.errors.clear()
        self._last_hb_state = None
        self._last_link_ok = None
        self._threads = [
            threading.Thread(target=self._send_loop, name='mavlink-out', daemon=True),
        ]
        for t in self._threads:
            t.start()

    def stop(self) -> None:
        self._stop.set()
        for t in self._threads:
            t.join(timeout=1.5)
        self._threads = []
        if self._sock is not None:
            try:
                self._sock.close()
            except Exception:
                pass
        self._sock = None

    def set_core(self, core) -> None:
        """串口重连后只换数据源，保留客户端表/计数/端口——地面站不必重连。

        @note 原来走 stop+start，换口会把已学到的客户端全部丢掉，
               QGC 要等下一次心跳（最多 1s）才恢复，期间界面会断一下。
        """
        self.core = core

    @property
    def running(self) -> bool:
        return self._sock is not None and not self._stop.is_set()

    # ---------- 客户端与收发 ----------
    @property
    def native(self) -> bool:
        return getattr(self.core, 'protocol', 'anocom') == 'mavlink'

    def _learn(self, budget: int = 32) -> None:
        """非阻塞收包：任何来源都视为地面站，记下地址并响应握手类请求。

        budget 限制单拍最多处理的包数——客户端狂发时不把发送节拍饿死。
        """
        for _ in range(budget):
            try:
                data, addr = self._sock.recvfrom(4096)
            except (BlockingIOError, socket.error):
                return
            except Exception:
                return
            if not data:
                return
            with self._lock:
                self._clients[addr] = time.time()
                self.rx_pkts += 1
            try:
                if self.native:
                    if (self.native_uplink and (addr[0].startswith('127.') or addr in self.extra_targets)
                            and complete_mavlink_datagram(data)):
                        self.core.send_mavlink(data)
                else:
                    self._handle_incoming(data, addr)
            except Exception as exc:
                self.error = f'MAVLink 回程失败: {exc}'

    def _handle_incoming(self, data: bytes, addr: tuple) -> None:
        """解析客户端请求：TIMESYNC/PING/REQUEST_DATA_STREAM 需要答复，
        其余（心跳、参数请求、命令）记录但不转发——只读镜像不接管控制。"""
        msg = self.mav.parse_char(data)
        if not isinstance(msg, mavlink2.MAVLink_message):
            return
        tname = msg.get_type()
        if tname == 'TIMESYNC':
            # 规范：tc1 原样回传（请求方的发送时刻），ts1 填本端回包时刻。
            # 原来把 now 当 tc1、0 当 ts1，QGC 会把时钟偏差算成两倍传输时延。
            self.mav.timesync_send(msg.tc1, int(time.time() * 1e9))
        elif tname == 'PING':
            # 回给发问方，不是自己
            self.mav.ping_send(int(time.time() * 1e6), msg.seq,
                               msg.get_srcSystem(), msg.get_srcComponent())
        elif tname == 'REQUEST_DATA_STREAM':
            # 旧客户端用这个请求流；v2 下我们本来就持续发，无需额外处理
            pass
        self._flush(keep=True)

    def _targets(self) -> list:
        now = time.time()
        # 30s 没消息的客户端剔除，避免往已断开地址持续打
        with self._lock:
            dead = [a for a, ts in self._clients.items() if now - ts > 30]
            for a in dead:
                self._clients.pop(a, None)
            return list(dict.fromkeys([*self._clients, *self.extra_targets]))

    def _flush(self, keep: bool = False) -> None:
        """把 sink 里已编码的字节发给所有对端。

        @param keep 无对端时是否保留（握手回包用）：周期性遥测没有对端就该丢，
                    回包丢了客户端会一直等；保留上限 8KB 防极端堆积。
        """
        if not self.sink.buf:
            return
        targets = self._targets()
        if not targets:
            if keep and len(self.sink.buf) < 8192:
                return
            self.sink.buf.clear()
            return
        payload = bytes(self.sink.buf)
        self.sink.buf.clear()
        self._send_payload(payload, targets)

    def _send_payload(self, payload: bytes, targets: list) -> None:
        for addr in targets:
            try:
                self._sock.sendto(payload, addr)
                with self._lock:
                    self.tx_pkts += 1
                    self.tx_bytes += len(payload)
            except OSError as exc:
                self.error = f'MAVLink 发送失败: {exc}'

    def _count(self, name: str) -> None:
        self.sent[name] = self.sent.get(name, 0) + 1
        self.last_sent[name] = time.time()

    def _safe(self, name: str, fn, *args) -> None:
        """单条消息编码失败只记错不中断整拍（签名不符/字段越界都在这里显形）"""
        try:
            fn(*args)
        except Exception as exc:
            msg = f'{name} 编码失败: {exc}'
            self.error = msg
            self.errors.append(msg)

    def _boot_ms(self) -> int:
        """自启动以来的毫秒数：MAVLink 的 time_boot_ms 语义。"""
        return int((time.perf_counter() - self._t0) * 1000) & 0xFFFFFFFF

    def _age_ms(self) -> float | None:
        """距链路最近一次收到 AnoCom 字节的毫秒数；取不到返回 None。

        真 core 有 _last_rx_ms；测试替身没有该属性时返回 0（视为新鲜）。
        """
        raw = getattr(self.core, '_last_rx_ms', None)
        if raw is None:
            return 0.0
        try:
            raw = float(raw)
        except (TypeError, ValueError):
            return 0.0
        if raw <= 0:
            return None           # 真链路还没收到过任何字节
        return max(0.0, time.time() * 1000.0 - raw)

    def _stale(self) -> bool:
        """链路是否陈旧：2s 没有任何 AnoCom 帧就别再发假姿态了。"""
        age = self._age_ms()
        return age is None or age > LINK_STALE_MS

    def _fresh(self, func_key: str) -> bool:
        """单类帧是否新鲜：整条链路在线时，某一类帧也可能单独断流。

        真 core 提供 func_age_ms；测试替身没有该方法时视为新鲜。
        """
        getter = getattr(self.core, 'func_age_ms', None)
        if getter is None:
            return True
        try:
            age = getter(int(func_key))
        except (TypeError, ValueError):
            return True
        return age is not None and age <= LINK_STALE_MS

    def _statustext(self, text: str, severity: int = 6) -> None:
        self.mav.statustext_send(severity, text.encode('utf-8')[:50])
        self._count('STATUSTEXT')

    # ---------- 遥测取数 ----------
    def _tele(self) -> dict:
        try:
            return self.core.telemetry() if self.core else {}
        except Exception:
            return {}

    def _home_point(self, gps: dict) -> dict | None:
        """首次拿到 3D 以上定位就记住 home（MAVLink HOME_POSITION 语义）。"""
        if self._home is not None:
            return self._home
        fix = int(_pick(gps, 'gps_fix', default=0))
        lat, lon = _f(gps.get('gps_lat')), _f(gps.get('gps_lon'))
        # 合法性：0/0 与越界都是坏帧，不能当起飞点
        if (fix >= 3 and -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0
                and (lat or lon)):
            self._home = {'lat': lat, 'lon': lon,
                          'alt': _f(gps.get('gps_alt_m')), 'ts': time.time()}
        return self._home

    # ---------- 编码 ----------
    def _emit_heartbeat(self, mode: dict, stale: bool) -> None:
        fm = int(_pick(mode, 'flight_mode', default=0)) & 0xFF
        armed = bool(mode.get('unlocked'))
        base = mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if armed:
            base |= mavlink2.MAV_MODE_FLAG_SAFETY_ARMED
        if stale:
            state = mavlink2.MAV_STATE_CRITICAL     # 没数据就别声称飞控正常
        elif armed:
            state = mavlink2.MAV_STATE_ACTIVE
        else:
            state = mavlink2.MAV_STATE_STANDBY
        self.mav.heartbeat_send(
            mavlink2.MAV_TYPE_VTOL_DUOROTOR,      # 纵列双发矢量推力＝双旋翼 VTOL
            mavlink2.MAV_AUTOPILOT_GENERIC,
            base, fm, state, 3)
        self._count('HEARTBEAT')
        # 解锁/模式/链路通断变化时才发状态文本（QGC 消息栏能看见）
        sig = (armed, fm, bool(stale))
        if sig != self._last_hb_state:
            self._last_hb_state = sig
            if stale:
                self._statustext('LINK LOST: no AnoCom frame >2s',
                                 mavlink2.MAV_SEVERITY_WARNING)
            else:
                self._statustext(f"{'ARMED' if armed else 'DISARMED'} mode={fm}",
                                 mavlink2.MAV_SEVERITY_INFO)

    def _emit_sys_status(self, vc: dict) -> None:
        volt_mv = int(round(_f(vc.get('bat_voltage_v')) * 1000))
        curr_ca = int(round(_f(vc.get('bat_current_a')) * 100))
        self.mav.sys_status_send(
            0, 0, 0,
            0,                                            # load
            _u16(volt_mv, UINT16_MAX - 1) if volt_mv > 0 else UINT16_MAX,
            max(-32768, min(32767, curr_ca)) if curr_ca != 0 else -1,
            -1, 0, 0, 0, 0, 0, 0)                         # 剩余电量 + 4 个错误计数
        self._count('SYS_STATUS')

    def _emit_attitude(self, att: dict, imu: dict) -> None:
        self.mav.attitude_send(
            self._boot_ms(),
            _clamp_pi(_f(att.get('roll_deg')) * RAD),
            _clamp_pi(_f(att.get('pitch_deg')) * RAD),
            _wrap_pi(_f(att.get('heading_deg')) * RAD),
            _f(imu.get('gyro_x_dps')) * RAD,
            _f(imu.get('gyro_y_dps')) * RAD,
            _f(imu.get('gyro_z_dps')) * RAD)
        self._count('ATTITUDE')

    def _emit_raw_imu(self, imu: dict) -> None:
        # MAVLink RAW_IMU：加速度 mG、角速度 mrad/s（int16 定标，必须钳位）
        def i16(v):
            return max(-32768, min(32767, int(round(v))))
        self.mav.raw_imu_send(
            int(time.time() * 1e6),                       # uint64，不截断
            i16(_f(imu.get('acc_x_ms2')) / G * 1000),
            i16(_f(imu.get('acc_y_ms2')) / G * 1000),
            i16(_f(imu.get('acc_z_ms2')) / G * 1000),
            i16(_f(imu.get('gyro_x_dps')) * RAD * 1000),
            i16(_f(imu.get('gyro_y_dps')) * RAD * 1000),
            i16(_f(imu.get('gyro_z_dps')) * RAD * 1000),
            0, 0, 0)
        self._count('RAW_IMU')

    def _emit_quaternion(self, quat: dict, imu: dict) -> None:
        values = [_f(quat.get(axis)) for axis in ('qw', 'qx', 'qy', 'qz')]
        length = math.hypot(*values)
        if length == 0:
            return
        rates = [math.radians(_f(imu.get('gyro_' + axis + '_dps'))) for axis in 'xyz']
        self.mav.attitude_quaternion_send(self._boot_ms(), *(v / length for v in values), *rates)
        self._count('ATTITUDE_QUATERNION')

    def _emit_global_position(self, gps: dict, pos: dict, alt: dict,
                              vel: dict, att: dict) -> None:
        rel_m = pos.get('rel_h_m')
        if rel_m is None:
            rel_m = _pick(alt, 'alt_fu_m', 'alt_bar_m')
        hdg = int(round(_f(att.get('heading_deg')) * 100)) % 36000
        self.mav.global_position_int_send(
            self._boot_ms(),
            _deg_e7(gps.get('gps_lat'), 90.0),
            _deg_e7(gps.get('gps_lon'), 180.0),
            _i32(_f(gps.get('gps_alt_m')) * 1000),
            _i32(_f(rel_m) * 1000),
            _i32(_f(vel.get('vel_n_ms')) * 100),
            _i32(_f(vel.get('vel_e_ms')) * 100),
            _i32(-_f(vel.get('vel_up_ms')) * 100),
            hdg)
        self._count('GLOBAL_POSITION_INT')

    def _emit_vfr_hud(self, gps: dict, vel: dict, alt: dict, act: dict) -> None:
        gs = math.hypot(_f(vel.get('vel_n_ms')), _f(vel.get('vel_e_ms')))
        # 融合高度存在就用它（0 也是合法读数），没有才退回气压高度——两者基准不同，不能互相顶替
        alt_m = _f(_pick(alt, 'alt_fu_m', 'alt_bar_m'))
        thr = _f(act.get('motor_front_pct'))
        rear = _f(act.get('motor_rear_pct'))
        if rear:
            thr = (thr + rear) / 2.0
        self.mav.vfr_hud_send(
            float(gs), float(gs),
            int(round(_f(_pick(act, 'heading_deg')))) % 360,
            int(max(0, min(100, round(thr)))),
            float(alt_m), float(_f(vel.get('vel_up_ms'))))
        self._count('VFR_HUD')

    def _emit_gps_raw(self, gps: dict) -> None:
        fix = int(_pick(gps, 'gps_fix', default=0))
        # AnoCom fix 与 MAVLink GPS_FIX_TYPE 同构（0/1 无、2 2D、3 3D、4 DGPS、5 浮点、6 固定）
        fix_type = fix if 0 <= fix <= 6 else 3
        # 匿名帧只给 PDOP。MAVLink eph/epv 要求 HDOP/VDOP，均按未知发送。
        # gps_sacc 是速度精度 m/s，进 vel_acc；gps_vacc 是垂直位置精度 m，进 v_acc。
        # 匿名帧的精度字段为 0 时，表示未提供。
        sacc = _f(gps.get('gps_sacc'))
        vacc = _f(gps.get('gps_vacc'))
        vn, ve = _f(gps.get('gps_vel_n')), _f(gps.get('gps_vel_e'))
        vel_cms = math.hypot(vn, ve) * 100.0
        # 速度为 0 时航迹角无意义，按规范给 UINT16_MAX（未知）
        cog = (int(round(math.degrees(math.atan2(ve, vn)) * 100)) % 36000
               if vel_cms > 1.0 else UINT16_MAX)
        self.mav.gps_raw_int_send(
            int(time.time() * 1e6),
            fix_type,
            _deg_e7(gps.get('gps_lat'), 90.0),
            _deg_e7(gps.get('gps_lon'), 180.0),
            _i32(_f(gps.get('gps_alt_m')) * 1000),
            UINT16_MAX,
            UINT16_MAX,
            _u16(vel_cms) if vel_cms > 0 else 0,
            cog,
            _u8(_pick(gps, 'gps_sats', default=0)),
            0,                                            # alt_ellipsoid：未提供
            0,                                            # h_acc：匿名帧没有水平位置精度
            min(0xFFFFFFFF, int(round(vacc * 1000))) if vacc > 0 else 0,   # v_acc mm
            min(0xFFFFFFFF, int(round(sacc * 1000))) if sacc > 0 else 0,   # vel_acc mm/s
            0, 0)                                         # hdg_acc、yaw：未提供
        self._count('GPS_RAW_INT')

    def _emit_local_position(self, pos: dict, vel: dict) -> None:
        self.mav.local_position_ned_send(
            self._boot_ms(), _f(pos.get('rel_n_m')), _f(pos.get('rel_e_m')),
            -_f(pos.get('rel_h_m')), _f(vel.get('vel_n_ms')),
            _f(vel.get('vel_e_ms')), -_f(vel.get('vel_up_ms')))
        self._count('LOCAL_POSITION_NED')

    def _emit_rc(self, rc: dict) -> None:
        # rc_channels 固定 18 个通道位：AnoCom 只给 10 路，余下填 UINT16_MAX（未接）
        ch = []
        for i in range(1, 19):
            raw = rc.get(f'rc{i}')
            ch.append(_u16(int(_f(raw) or 0)) if raw and _f(raw) > 0 else UINT16_MAX)
        self.mav.rc_channels_send(self._boot_ms(), 10, *ch, 0)
        self._count('RC_CHANNELS')

    def _emit_home(self, home: dict) -> None:
        # home 点的 x/y/z 是本地 NED 位移（原点自身为 0），q 是 home 处姿态，固定单位四元数
        self.mav.home_position_send(
            _deg_e7(home['lat'], 90.0),
            _deg_e7(home['lon'], 180.0),
            _i32(_f(home['alt']) * 1000),
            0.0, 0.0, 0.0,
            [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0)
        self._count('HOME_POSITION')

    # ---------- 主循环 ----------
    def _send_loop(self) -> None:
        interval = 1.0 / self.rate_hz
        next_t = time.perf_counter()
        while not self._stop.is_set():
            try:
                self._learn()
            except Exception:
                pass
            # 捕获这拍的数据源，串口切换时下一拍再读新源。
            core = self.core
            if getattr(core, 'protocol', 'anocom') == 'mavlink':
                targets = self._targets()
                for name, frame in core.take_mavlink_frames():
                    if targets:
                        self._send_payload(frame, targets)
                        self._count(name)
                self._stop.wait(interval)
                next_t = time.perf_counter()
                continue
            # 逐类剔除超过 2 s 未更新的帧：冻结的旧姿态比不发更容易误导地面站操作者
            tele = {k: v for k, v in self._tele().items() if self._fresh(k)}
            stale = self._stale()
            att = tele.get('3') or {}
            quat = tele.get('4') or {}
            imu = tele.get('1') or {}
            alt = tele.get('5') or {}
            mode = tele.get('6') or {}
            vel = tele.get('7') or {}
            pos = tele.get('8') or {}
            vc = tele.get('13') or {}
            gps = tele.get('48') or {}
            rc = tele.get('64') or {}
            act = tele.get('241') or {}

            t = self._tick
            rate = self.rate_hz
            # 每类消息独立兜底：某一条编码失败不能拖哑整拍其余消息
            if t % int(rate) == 0:                       # 1 Hz
                self._safe('HEARTBEAT', self._emit_heartbeat, mode, stale)
                if not stale:
                    if vc:
                        self._safe('SYS_STATUS', self._emit_sys_status, vc)
                    if gps:
                        self._safe('GPS_RAW_INT', self._emit_gps_raw, gps)
                    home = self._home_point(gps)
                    if home:
                        self._safe('HOME_POSITION', self._emit_home, home)
            if stale:
                # 链路断了只留心跳（QGC 靠心跳判断飞控在线），其余一律停发——
                # 发 0 值姿态比不发更糟，地面站操作者会当成真实姿态。
                self._flush()
            else:
                if t % max(1, int(rate / 2)) == 0:       # 2 Hz
                    if vel or alt:
                        self._safe('VFR_HUD', self._emit_vfr_hud,
                                   gps, vel, alt, {**act, **att})
                if t % max(1, int(rate / 5)) == 0:       # 5 Hz
                    if gps or pos or alt:
                        self._safe('GLOBAL_POSITION_INT', self._emit_global_position,
                                   gps, pos, alt, vel, att)
                    if pos and vel:
                        self._safe('LOCAL_POSITION_NED', self._emit_local_position, pos, vel)
                    if rc:
                        self._safe('RC_CHANNELS', self._emit_rc, rc)
                if t % max(1, int(rate / 10)) == 0:      # 10 Hz
                    if att:
                        self._safe('ATTITUDE', self._emit_attitude, att, imu)
                    if quat:
                        self._safe('ATTITUDE_QUATERNION', self._emit_quaternion, quat, imu)
                    if imu:
                        self._safe('RAW_IMU', self._emit_raw_imu, imu)
                self._flush()

            self._tick += 1
            next_t += interval
            sleep_s = next_t - time.perf_counter()
            if sleep_s > 0:
                self._stop.wait(sleep_s)
            else:
                next_t = time.perf_counter()   # 落后太多就重新对齐，不追帧

    # ---------- 状态 ----------
    def status(self) -> dict:
        now = time.time()
        with self._lock:
            clients = [{'addr': f'{a[0]}:{a[1]}', 'age_s': round(now - ts, 1)}
                       for a, ts in sorted(self._clients.items(),
                                           key=lambda kv: -kv[1])]
            sent = dict(self.sent)
            last = {k: round(now - v, 2) for k, v in self.last_sent.items()}
        return {
            'running': self.running,
            'port': self.port,
            'sysid': self.sysid,
            'compid': self.compid,
            'rate_hz': self.rate_hz,
            'uptime_s': round(now - self.started_at, 1) if self.started_at else 0,
            'clients': clients,
            'extra_targets': [f'{a[0]}:{a[1]}' for a in self.extra_targets],
            'sent': sent,
            'sent_age_s': last,
            'rx_pkts': self.rx_pkts,
            'tx_pkts': self.tx_pkts,
            'tx_bytes': self.tx_bytes,
            'home': ({'lat': self._home['lat'], 'lon': self._home['lon'],
                      'alt_m': self._home['alt']} if self._home else None),
            # 链路新鲜度：stale=True 时出口只发心跳，界面应显示「链路中断」
            'link_age_ms': (None if self._age_ms() is None
                            else round(self._age_ms(), 1)),
            'stale': self._stale(),
            'error': self.error,
            'errors': list(self.errors),
        }
