"""@file gcs_control.py
@module LinkHub/地面站全权限控制客户端
@brief 通过 AnoCom 0xC4/0xC5 或 MAVLink TUNNEL(0x4743) 统一发送会话/解锁/目标给定指令并匹配状态回执。
@details 与固件 include/GsPilotPlan.h 字节布局严格一一对应；不占用 _link_lock，支持实时监测全双工并发。
@frame 位置/水平速度 NED（北、东），高度/垂速向上为正；roll/pitch deg（同遥测），yaw 速率 deg/s。
@units m、m/s、deg、deg/s、ms
@ref GsPilotPlan.h、PROTOCOL-001
"""
from __future__ import annotations

import math
import struct
import threading
import time

import anocom
from .mavlink_input import mavlink2
from . import mission_transport

REQ_FUNC = 0xC4
RESP_FUNC = 0xC5
TUNNEL_PAYLOAD_TYPE = 0x4743
VER = 1
# 按 GsPilotPlan.h 的 kLinkTimeoutMs 限制状态展示；查询缓存不续租。
STATUS_MAX_AGE_MS = 350

REQ_STRUCT = struct.Struct('<BBH4f')    # 20 B：与 GsPilotPlan.h rdF32(buf+4/8/12/16) 一致
RESP_STRUCT = struct.Struct('<BBH4B6f') # 32 B：ver,cmd,seq,result,flags,ctrl_mode,fc_mode + 6 floats

assert REQ_STRUCT.size == 20 and RESP_STRUCT.size == 32

RESULT_TEXT = {
    0: 'ok',
    1: '参数/模式码无效',
    2: '地面站会话未开启',
    3: '被固件安全门拒绝（地面导航门/空中禁上锁/未解锁等）',
}

# 常用命令名 -> (cmd_code, 使用的浮点参数个数)
NAMED_CMDS = {
    'session_start': (1, 1),
    'session_stop': (1, 0),
    'arm': (2, 1),
    'disarm': (2, 0),
    'ignite_on': (3, 1),
    'ignite_off': (3, 0),
    'mode': (4, 1),           # a: 0 hold / 1 attitude / 2 velocity / 3 position / 4 altitude
    'attitude': (10, 3),      # a roll_deg, b pitch_deg, c yaw_dps
    'velocity': (11, 4),      # a vn北 m/s, b ve东 m/s, c vz上 m/s, d yaw_dps
    'position': (12, 4),      # a N m, b E m, c 高度 m, d yaw_dps
    'altitude': (13, 2),      # a 高度 m, b yaw_dps
    'mode_hold': (14, 0),     # 释放直接给定回位置悬停
    'heartbeat': (99, 0),     # 仅续会话租约（不刷新设定值保鲜）
    'status': (99, 0),
    'proto_anocom': (200, 1), # 传输层专用（a 值在底层用 0/1 编码）
    'proto_mavlink': (200, 1),
}


def pack_request(cmd: int, seq: int, a: float = 0.0, b: float = 0.0,
                 c: float = 0.0, d: float = 0.0) -> bytes:
    vals = (float(a), float(b), float(c), float(d))
    for v in vals:
        if v != v or v in (float('inf'), float('-inf')):
            raise ValueError('参数不能为 NaN/Inf')
    return REQ_STRUCT.pack(VER, int(cmd) & 0xFF, int(seq) & 0xFFFF, *vals)


def parse_reply(payload: bytes) -> dict:
    if len(payload) != RESP_STRUCT.size:
        raise ValueError(f'GCS 回执长度异常: {len(payload)}（期望 32B）')
    (ver, cmd, seq, result, flags, ctrl_mode, fc_mode,
     height, sa, sb, sc, sd, sp_age_ms) = RESP_STRUCT.unpack(bytes(payload[:32]))
    if ver != VER:
        raise ValueError(f'GCS 回执版本不支持: {ver}')
    if not all(map(math.isfinite, (height, sa, sb, sc, sd, sp_age_ms))):
        raise ValueError('GCS 回执含非有限测量值')
    return {
        'ver': ver, 'cmd': cmd, 'seq': seq, 'result': result,
        'ok_cmd': result == 0,
        'result_text': RESULT_TEXT.get(result, f'未知码 {result}'),
        'flags': flags,
        'session_active': bool(flags & 0x01),
        'armed': bool(flags & 0x02),
        'ignite': bool(flags & 0x04),
        'airborne': bool(flags & 0x08),
        'arm_req': bool(flags & 0x10),
        'sp_fresh': bool(flags & 0x20),
        'ctrl_mode': ctrl_mode, 'fc_mode': fc_mode,
        'height_m': round(height, 3),
        'setpoint': [round(sa, 5), round(sb, 5), round(sc, 5), round(sd, 5)],
        'setpoint_age_ms': round(sp_age_ms, 1),
    }


class GcsLink:
    """有状态序号发生器；命令本身无会话外副作用，超时由固件租约兜底。"""

    def __init__(self):
        self._seq = 0
        self._lock = threading.Lock()
        self._latest = None
        self._request = None
        self.last_error = ''

    def recent(self, core) -> dict | None:
        """只展示同一串口实例的近期回执，同名端口重开、台架接管后均不可沿用。"""
        with self._lock:
            if self._latest is None:
                return None
            port, start, reply = self._latest
            age = (time.monotonic() - start) * 1000
            if (port is None or core is None or core._ser is not port or
                    core.protocol != reply['transport'] or not 0 <= age <= STATUS_MAX_AGE_MS):
                return None
            return dict(reply, request_age_ms=round(age, 2))

    @staticmethod
    def _mav_pack(msg) -> bytes:
        # 独立编码器实例，避免改动任务通道共享编码器的序号
        enc_obj = mavlink2.MAVLink(None, srcSystem=mission_transport.SOURCE[0],
                                  srcComponent=mission_transport.SOURCE[1])
        return bytes(msg.pack(enc_obj))

    def command(self, core, code: int, a: float = 0.0, b: float = 0.0,
                c: float = 0.0, d: float = 0.0, timeout: float = 0.45,
                proto_switch_value: float | None = None) -> dict:
        # 在途或失败期间状态未知。用独立令牌处理乱序，避免 16 位序号回绕。
        with self._lock:
            self._seq = seq = self._seq % 65535 + 1
            self._request = token = object()
            self._latest = None
            port = core._ser
        va = float(a) if proto_switch_value is None else float(proto_switch_value)
        payload = pack_request(code, seq, va, b, c, d)
        t0 = time.monotonic()
        proto = getattr(core, 'protocol', 'anocom')

        if proto == 'anocom':
            frame = anocom.encode_frame(REQ_FUNC, payload)
            def match(p):
                return len(p) == RESP_STRUCT.size and p[:4] == payload[:4]

            frame_rx = core.request(frame, RESP_FUNC, timeout=timeout, match=match)
            if frame_rx is None:
                raise TimeoutError('飞控未回 0xC5：请确认固件已编译 BFS_GS_ONLY_MISSION_ARM 且处于遥测态')
            body = bytes(frame_rx.payload[:32])
        elif proto == 'mavlink':
            m2 = mavlink2
            if m2 is None:
                raise RuntimeError('MAVLink 需要 pymavlink')
            payload128 = payload.ljust(128, b'\x00')
            tm = m2.MAVLink_tunnel_message(
                target_system=1, target_component=1, payload_type=TUNNEL_PAYLOAD_TYPE,
                payload_length=20, payload=payload128)
            raw = self._mav_pack(tm)
            def mmatch(m):
                return (m.get_type() == 'TUNNEL' and m.payload_type == TUNNEL_PAYLOAD_TYPE
                        and (m.get_srcSystem(), m.get_srcComponent()) == mission_transport.TARGET
                        and (m.target_system, m.target_component) == mission_transport.SOURCE
                        and m.payload_length == RESP_STRUCT.size and bytes(m.payload[:4]) == payload[:4])

            rx = core.mavlink_request(raw, mmatch, timeout=timeout)
            if rx is None:
                raise TimeoutError('飞控未回 MAVLink TUNNEL(0x4743) GCS 回执（检查固件模式与协议切换状态）')
            body = bytes(list(rx.payload)[:32])
        else:
            raise RuntimeError(f'当前串口协议 {proto} 不支持 GCS 目标给定')

        out = parse_reply(body)
        out['rtt_ms'] = round((time.monotonic() - t0) * 1000.0, 2)
        out['transport'] = proto
        with self._lock:
            if core._ser is not port or core.protocol != proto:
                raise RuntimeError('等待回执期间连接发生变化，指令结果未知，请重新核对飞控状态')
            if self._request is token:
                self._latest = port, t0, out
        self.last_error = ''
        return out

    def execute(self, core, cmd_name, a=0.0, b=0.0, c=0.0, d=0.0) -> dict:
        if isinstance(cmd_name, str) and cmd_name in NAMED_CMDS:
            code, n_float = NAMED_CMDS[cmd_name]
            if cmd_name == 'proto_anocom':
                return self.command(core, 200, proto_switch_value=0.0)
            if cmd_name == 'proto_mavlink':
                return self.command(core, 200, proto_switch_value=1.0)
            # 离散开关动作自带 1/0 参数，不受调用方默认 a=0 影响
            if cmd_name in ('arm', 'ignite_on', 'session_start'):
                return self.command(core, code, 1.0, 0.0, 0.0, 0.0)
            if cmd_name in ('disarm', 'ignite_off', 'session_stop', 'mode_hold'):
                return self.command(core, code, 0.0, 0.0, 0.0, 0.0)
            if n_float == 0:
                return self.command(core, code, 0.0, 0.0, 0.0, 0.0)
            args = (a, b, c, d)[:n_float]
            return self.command(core, code, *args)
        code = int(cmd_name)
        return self.command(core, code, a, b, c, d)

    def switch_serial_protocol(self, core, target_proto: str) -> None:
        """通知固件在回执发出后延时切换 UART8 串口协议（target_proto: 'anocom'/'mavlink'）。"""
        if target_proto == 'mavlink':
            self.command(core, 200, proto_switch_value=1.0, timeout=0.5)
        elif target_proto == 'anocom':
            self.command(core, 200, proto_switch_value=0.0, timeout=0.5)
        else:
            raise ValueError(f'未知协议: {target_proto}')
