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
@ref     https://mavlink.io/en/messages/common.html ；GCS/server/mavlink_service.py（对向实现）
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

# pymavlink 必须在设置 dialect 之后再导入（与 GCS 同口径，避免 XML 回退路径）
import os
os.environ.setdefault('MAVLINK20', '1')
os.environ.setdefault('MAVLINK_DIALECT', 'common')

try:
    from pymavlink.dialects.v20 import common as mavlink2
except Exception as _err:  # pragma: no cover - 无 pymavlink 时主链路仍可用
    mavlink2 = None
    _PYMAVLINK_ERROR = f'{type(_err).__name__}: {_err}'
else:
    _PYMAVLINK_ERROR = ''


RAD = math.pi / 180.0
G = 9.80665


def _pick(d: dict, *keys, default=0.0):
    """按顺序取第一个"存在"的字段：只有缺失(None)才跳过，0 是合法读数。"""
    for k in keys:
        v = d.get(k)
        if v is not None:
            return v
    return default


class _Sink:
    """pymavlink 把编码后的字节写到这里，由发送循环取出。"""

    def __init__(self):
        self.buf = bytearray()

    def write(self, data):
        self.buf.extend(data)
        return len(data)


class MavlinkOut:
    """AnoCom → MAVLink v2 单向出口（只读镜像，不接受控制指令改写飞控）。"""

    def __init__(self, core, port: int = 14550, sysid: int = 1,
                 compid: int = 1, rate_hz: float = 20.0,
                 extra_targets: list | None = None):
        if mavlink2 is None:
            raise RuntimeError(f'pymavlink 不可用，无法启用 MAVLink 出口：{_PYMAVLINK_ERROR}')
        self.core = core
        self.port = int(port)
        self.sysid = int(sysid)
        self.compid = int(compid)
        self.rate_hz = max(1.0, min(50.0, float(rate_hz)))
        self.extra_targets = [tuple(t) for t in (extra_targets or [])]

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
        self.started_at = 0.0
        # 起始时刻对齐基拍：tick 序号 = 整秒数 × rate
        self._t0 = 0
        self._tick = 0
        self._home: dict | None = None

    # ---------- 生命周期 ----------
    def start(self) -> None:
        if self._sock is not None:
            return
        # 端口顺延：QGC 常自己占 14550，绑定失败时试后续 9 个，实际端口写回 self.port
        last_err = ''
        sock = None
        for p in range(self.port, self.port + 10):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.bind(('0.0.0.0', p))
                sock = s
                self.port = p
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

    @property
    def running(self) -> bool:
        return self._sock is not None and not self._stop.is_set()

    # ---------- 客户端与收发 ----------
    def _learn(self) -> None:
        """非阻塞收包：任何来源都视为地面站，记下地址并响应握手类请求。"""
        while True:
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
                self._handle_incoming(data, addr)
            except Exception:
                pass

    def _handle_incoming(self, data: bytes, addr: tuple) -> None:
        """解析客户端请求：TIMESYNC/PING/REQUEST_DATA_STREAM 需要答复，
        其余（心跳、参数请求、命令）记录但不转发——只读镜像不接管控制。"""
        msg = self.mav.parse_char(data)
        if not isinstance(msg, mavlink2.MAVLink_message):
            return
        tname = msg.get_type()
        if tname == 'TIMESYNC':
            now_ns = int(time.time() * 1e9)
            self.mav.timesync_send(now_ns, 0)
        elif tname == 'PING':
            self.mav.ping_send(int(time.time() * 1e6), 0, self.sysid, self.compid)
        elif tname == 'REQUEST_DATA_STREAM':
            # 旧客户端用这个请求流；v2 下我们本来就持续发，答复 ENCODER 即可
            pass
        self._flush()

    def _targets(self) -> list:
        now = time.time()
        # 30s 没消息的客户端剔除，避免往已断开地址持续打
        with self._lock:
            dead = [a for a, ts in self._clients.items() if now - ts > 30]
            for a in dead:
                self._clients.pop(a, None)
            return list(self._clients.keys()) + self.extra_targets

    def _flush(self) -> None:
        if not self.sink.buf:
            return
        payload = bytes(self.sink.buf)
        self.sink.buf.clear()
        targets = self._targets()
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
            self.error = f'{name} 编码失败: {exc}'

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
        fix = int(gps.get('gps_fix') or 0)
        lat, lon = gps.get('gps_lat'), gps.get('gps_lon')
        if fix >= 3 and lat and lon:
            self._home = {'lat': float(lat), 'lon': float(lon),
                          'alt': float(gps.get('gps_alt_m') or 0.0),
                          'ts': time.time()}
        return self._home

    # ---------- 编码 ----------
    def _emit_heartbeat(self, mode: dict) -> None:
        fm = int(mode.get('flight_mode') or 0)
        armed = bool(mode.get('unlocked'))
        base = mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if armed:
            base |= mavlink2.MAV_MODE_FLAG_SAFETY_ARMED
        self.mav.heartbeat_send(
            mavlink2.MAV_TYPE_VTOL_DUOROTOR,      # 纵列双发矢量推力＝双旋翼 VTOL
            mavlink2.MAV_AUTOPILOT_GENERIC,
            base, fm,
            mavlink2.MAV_STATE_ACTIVE if armed else mavlink2.MAV_STATE_STANDBY,
            3)
        self._count('HEARTBEAT')

    def _emit_sys_status(self, vc: dict) -> None:
        volt_mv = int(round(float(vc.get('bat_voltage_v') or 0.0) * 1000))
        curr_ca = int(round(float(vc.get('bat_current_a') or 0.0) * 100))
        self.mav.sys_status_send(
            0, 0, 0,
            0,                                    # load
            volt_mv if volt_mv > 0 else 0xFFFF,   # 未知用 UINT16_MAX
            curr_ca if curr_ca != 0 else -1,      # 未接采样用 -1
            -1, 0, 0, 0, 0, 0, 0)                 # battery_remaining + 4 个错误计数
        self._count('SYS_STATUS')

    def _emit_attitude(self, att: dict, imu: dict) -> None:
        self.mav.attitude_send(
            int(time.time() * 1000) & 0xFFFFFFFF,
            float(att.get('roll_deg') or 0.0) * RAD,
            float(att.get('pitch_deg') or 0.0) * RAD,
            float(att.get('heading_deg') or 0.0) * RAD,
            float(imu.get('gyro_x_dps') or 0.0) * RAD,
            float(imu.get('gyro_y_dps') or 0.0) * RAD,
            float(imu.get('gyro_z_dps') or 0.0) * RAD)
        self._count('ATTITUDE')

    def _emit_raw_imu(self, imu: dict) -> None:
        # MAVLink RAW_IMU：加速度 mG、角速度 mrad/s、磁 mT×1000（这里只填前六项）
        self.mav.raw_imu_send(
            int(time.time() * 1e6) & 0xFFFFFFFF,
            int(round(float(imu.get('acc_x_ms2') or 0.0) / G * 1000)),
            int(round(float(imu.get('acc_y_ms2') or 0.0) / G * 1000)),
            int(round(float(imu.get('acc_z_ms2') or 0.0) / G * 1000)),
            int(round(float(imu.get('gyro_x_dps') or 0.0) * RAD * 1000)),
            int(round(float(imu.get('gyro_y_dps') or 0.0) * RAD * 1000)),
            int(round(float(imu.get('gyro_z_dps') or 0.0) * RAD * 1000)),
            0, 0, 0)
        self._count('RAW_IMU')

    def _emit_global_position(self, gps: dict, pos: dict, alt: dict,
                              vel: dict, att: dict) -> None:
        lat_e7 = int(round(float(gps.get('gps_lat') or 0.0) * 1e7))
        lon_e7 = int(round(float(gps.get('gps_lon') or 0.0) * 1e7))
        alt_mm = int(round(float(gps.get('gps_alt_m') or 0.0) * 1000))
        rel_m = pos.get('rel_h_m')
        if rel_m is None:
            rel_m = _pick(alt, 'alt_fu_m', 'alt_bar_m')
        rel_mm = int(round(float(rel_m or 0.0) * 1000))
        vn = float(vel.get('vel_n_ms') or 0.0)
        ve = float(vel.get('vel_e_ms') or 0.0)
        vu = float(vel.get('vel_up_ms') or 0.0)
        hdg = int(round(float(att.get('heading_deg') or 0.0) * 100)) % 36000
        self.mav.global_position_int_send(
            int(time.time() * 1000) & 0xFFFFFFFF,
            lat_e7, lon_e7, alt_mm, rel_mm,
            int(round(vn * 100)), int(round(ve * 100)), int(round(-vu * 100)),
            hdg)
        self._count('GLOBAL_POSITION_INT')

    def _emit_vfr_hud(self, gps: dict, vel: dict, alt: dict, act: dict) -> None:
        gn = float(vel.get('vel_n_ms') or 0.0)
        ge = float(vel.get('vel_e_ms') or 0.0)
        gs = math.hypot(gn, ge)
        # 融合高度存在就用它（0 也是合法读数），没有才退回气压高度——两者基准不同，不能互相顶替
        alt_m = float(_pick(alt, 'alt_fu_m', 'alt_bar_m'))
        up = float(vel.get('vel_up_ms') or 0.0)
        thr = float(act.get('motor_front_pct') or 0.0)
        rear = float(act.get('motor_rear_pct') or 0.0)
        if rear:
            thr = (thr + rear) / 2.0
        self.mav.vfr_hud_send(
            float(gs), float(gs),
            int(round(float(_pick(act, 'heading_deg', default=0.0)))) % 360,
            int(max(0, min(100, round(thr)))),
            float(alt_m), float(up))
        self._count('VFR_HUD')

    def _emit_gps_raw(self, gps: dict) -> None:
        fix = int(gps.get('gps_fix') or 0)
        # AnoCom fix 与 MAVLink GPS_FIX_TYPE 同构（0/1 无、2 2D、3 3D、4 DGPS、5 浮点、6 固定）
        fix_type = fix if 0 <= fix <= 6 else 3
        eph = int(round(float(gps.get('gps_sacc') or 0.0) * 100))     # cm
        epv = int(round(float(gps.get('gps_vacc') or 0.0) * 100))
        vel = int(round(math.hypot(float(gps.get('gps_vel_n') or 0.0),
                                   float(gps.get('gps_vel_e') or 0.0)) * 100))
        cog = int(round(math.degrees(math.atan2(
            float(gps.get('gps_vel_e') or 0.0),
            float(gps.get('gps_vel_n') or 0.0)))) * 100) % 36000
        self.mav.gps_raw_int_send(
            int(time.time() * 1e6) & 0xFFFFFFFF,
            fix_type,
            int(round(float(gps.get('gps_lat') or 0.0) * 1e7)),
            int(round(float(gps.get('gps_lon') or 0.0) * 1e7)),
            int(round(float(gps.get('gps_alt_m') or 0.0) * 1000)),
            eph if eph > 0 else 0xFFFF,
            epv if epv > 0 else 0xFFFF,
            vel if vel > 0 else 0,
            cog if cog > 0 else 0xFFFF,
            int(gps.get('gps_sats') or 0))
        self._count('GPS_RAW_INT')

    def _emit_rc(self, rc: dict) -> None:
        # rc_channels 固定 18 个通道位：AnoCom 只给 10 路，余下填 UINT16_MAX（未接）
        ch = [int(rc.get(f'rc{i}') or 0) for i in range(1, 19)]
        ch = [c if c > 0 else 0xFFFF for c in ch]
        self.mav.rc_channels_send(
            int(time.time() * 1000) & 0xFFFFFFFF,
            10, *ch, 0)
        self._count('RC_CHANNELS')

    def _emit_home(self, home: dict, att: dict) -> None:
        # home_position 的 x/y/z 是本地 NED 米，q 是四元数（w,x,y,z）；这里只给原点
        r = float(att.get('roll_deg') or 0.0) * RAD
        p = float(att.get('pitch_deg') or 0.0) * RAD
        y = float(att.get('heading_deg') or 0.0) * RAD
        cr, sr = math.cos(r / 2), math.sin(r / 2)
        cp, sp = math.cos(p / 2), math.sin(p / 2)
        cy, sy = math.cos(y / 2), math.sin(y / 2)
        q = [cr * cp * cy + sr * sp * sy,
             sr * cp * cy - cr * sp * sy,
             cr * sp * cy + sr * cp * sy,
             cr * cp * sy - sr * sp * cy]
        self.mav.home_position_send(
            int(round(home['lat'] * 1e7)),
            int(round(home['lon'] * 1e7)),
            int(round(home['alt'] * 1000)),
            0.0, 0.0, 0.0,
            q, 0.0, 0.0, 0.0)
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
            tele = self._tele()
            att = tele.get('3') or {}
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
                self._safe('HEARTBEAT', self._emit_heartbeat, mode)
                self._safe('SYS_STATUS', self._emit_sys_status, vc)
                if gps:
                    self._safe('GPS_RAW_INT', self._emit_gps_raw, gps)
            if t % max(1, int(rate / 2)) == 0:           # 2 Hz
                self._safe('VFR_HUD', self._emit_vfr_hud,
                           gps, vel, alt, {**act, **att})
            if t % max(1, int(rate / 5)) == 0:           # 5 Hz
                if gps or pos or alt:
                    self._safe('GLOBAL_POSITION_INT', self._emit_global_position,
                               gps, pos, alt, vel, att)
                if rc:
                    self._safe('RC_CHANNELS', self._emit_rc, rc)
            if t % max(1, int(rate / 10)) == 0:          # 10 Hz
                self._safe('ATTITUDE', self._emit_attitude, att, imu)
                self._safe('RAW_IMU', self._emit_raw_imu, imu)
                home = self._home_point(gps)
                if home:
                    self._safe('HOME_POSITION', self._emit_home, home, att)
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
            'error': self.error,
        }