"""MAVLink v1/v2 串口解帧，以及与 AnoCom 遥测框架共有的字段转换。

@file mavlink_input.py
@module LinkHub/协议转换
@brief 解码 MAVLink 原帧，并向现有匿名遥测视图提供可映射的字段。
@details 输入串口字节流，输出 pymavlink 消息和完整的匿名遥测帧。
@ref TandemVec_FCS/docs/PROTOCOL-001-AnoCom官方通信协议.md
@ref REF-116
@frame 姿态和 IMU 用固件存档系，导航分量见 MOD-002 §0。
@units 协议内各字段的缩放以对应消息定义为准。
@theory N/A
"""

from __future__ import annotations

import math
import struct

import anocom as ano

try:
    from pymavlink.dialects.v20 import common as mavlink2
except ImportError:  # pragma: no cover - 匿名链路不依赖 pymavlink
    mavlink2 = None

PROTOCOLS = ('anocom', 'mavlink')


def complete_mavlink_datagram(data: bytes) -> bool:
    """确认 UDP 包由完整原帧组成，保留飞控负责 CRC、签名与方言校验。"""
    offset = 0
    while offset + 2 <= len(data):
        magic = data[offset]
        if magic == 0xFE:
            overhead = 8
        elif magic == 0xFD and offset + 3 <= len(data):
            overhead = 25 if data[offset + 2] & 1 else 12
        else:
            return False
        offset += overhead + data[offset + 1]
    return bool(data) and offset == len(data)


class MavlinkStream:
    """保留跨读取分片的 MAVLink v1/v2 解析状态。"""

    def __init__(self):
        if mavlink2 is None:
            raise RuntimeError('MAVLink 接入需要 pymavlink')
        self.parser = mavlink2.MAVLink(None)
        self.parser.robust_parsing = True
        self.bad = 0

    def feed(self, chunk: bytes):
        """返回本次拼出的消息，并累计解析失败次数。"""
        msg = self.parser.parse_char(chunk)
        while msg is not None:
            if msg.get_type() == 'BAD_DATA':
                self.bad += 1
            else:
                yield msg
            msg = self.parser.parse_char(b'')


def _bounded(value, low: int, high: int) -> int:
    return min(high, max(low, round(value))) if math.isfinite(value) else 0


def _i16(value) -> int:
    return _bounded(value, -32768, 32767)


def _i32(value) -> int:
    return _bounded(value, -2147483648, 2147483647)


def _wire(func: int, fmt: str, *values) -> bytes:
    return ano.encode_frame(func, struct.pack('<' + fmt, *values))


class AnoTelemetry:
    """每个串口只将一个飞行器的遥测写入匿名视图，保留其他系统的 MAVLink 原帧。"""

    def __init__(self):
        self.sysid = None

    def frames(self, msg) -> list[bytes]:
        """把受支持的自动驾驶仪消息转换成零个或多个匿名遥测帧。"""
        name = msg.get_type()
        handler = getattr(self, '_from_' + name, None)
        if handler is None:
            return []
        if msg.get_srcComponent() != mavlink2.MAV_COMP_ID_AUTOPILOT1:
            return []
        sysid = msg.get_srcSystem()
        if self.sysid is None:
            self.sysid = sysid
        return handler(msg) if self.sysid == sysid else []

    def _from_ATTITUDE(self, msg):
        angles = (msg.roll, msg.pitch, msg.yaw)
        if not all(map(math.isfinite, angles)):
            return []
        return [_wire(ano.FUNC_ATTITUDE_EULER, '3hB',
                      *(_i16(math.degrees(value) * 100) for value in angles), 0)]

    def _from_ATTITUDE_QUATERNION(self, msg):
        values = (msg.q1, msg.q2, msg.q3, msg.q4)
        length = math.hypot(*values)
        if not math.isfinite(length) or length == 0:
            return []
        return [_wire(ano.FUNC_ATTITUDE_QUAT, '4hB', *(_i16(q / length * 10000) for q in values), 0)]

    def _from_RAW_IMU(self, msg):
        return self._imu(msg, 9.80665 / 1000, 0.001)

    _from_SCALED_IMU = _from_RAW_IMU

    def _from_HIGHRES_IMU(self, msg):
        if msg.fields_updated & 0x3F != 0x3F:
            return []
        return self._imu(msg, 1, 1)

    @staticmethod
    def _imu(msg, acceleration_scale, rate_scale):
        if not all(map(math.isfinite, (msg.xacc, msg.yacc, msg.zacc, msg.xgyro, msg.ygyro, msg.zgyro))):
            return []
        acceleration = [_i16(value * acceleration_scale * 100) for value in (msg.xacc, msg.yacc, msg.zacc)]
        rate = [_i16(math.degrees(value * rate_scale) * 16.384) for value in (msg.xgyro, msg.ygyro, msg.zgyro)]
        return [_wire(ano.FUNC_IMU_DATA, '6hB', *acceleration, *rate, 0)]

    def _from_HEARTBEAT(self, msg):
        armed = bool(msg.base_mode & mavlink2.MAV_MODE_FLAG_SAFETY_ARMED)
        mode = 255  # 没有约定的 custom_mode 使用未知状态。
        if (msg.type == mavlink2.MAV_TYPE_ROCKET and msg.autopilot == mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA
                and msg.base_mode & mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED):
            # 与 UniGNC Serial6 HEARTBEAT 的 ArduCopter 枚举对应。
            mode = {0: 0, 2: 2, 4: 3, 5: 1}.get(msg.custom_mode, 255)
        return [_wire(ano.FUNC_FLIGHT_MODE, '5B', mode, armed, 0, 0, 0)]

    def _from_GLOBAL_POSITION_INT(self, msg):
        return [
            _wire(ano.FUNC_ALTITUDE_DATA, '3iB', 0, 0, _i32(msg.relative_alt / 10), 0),
            _wire(ano.FUNC_FLIGHT_SPEED, '3h', msg.vx, msg.vy, _i16(-msg.vz)),
        ]

    def _from_LOCAL_POSITION_NED(self, msg):
        position = (msg.x, msg.y, -msg.z)
        velocity = (msg.vx, msg.vy, -msg.vz)
        frames = []
        if all(map(math.isfinite, position)):
            frames.append(_wire(ano.FUNC_POS_OFFSET, '3i', *(_i32(x * 100) for x in position)))
        if all(map(math.isfinite, velocity)):
            frames.append(_wire(ano.FUNC_FLIGHT_SPEED, '3h', *(_i16(x * 100) for x in velocity)))
        return frames

    def _from_GPS_RAW_INT(self, msg):
        # GPS_RAW_INT 只给对地速度和航迹角，垂向 GPS 速度与 PDOP 无对应字段。
        n = e = 0
        if msg.vel != 65535 and msg.cog != 65535:
            track = math.radians(msg.cog / 100)
            n, e = _i16(msg.vel * math.cos(track)), _i16(msg.vel * math.sin(track))
        # MAVLink 只给 HDOP 和 VDOP，匿名协议的 PDOP 字段保留为未提供。
        return [_wire(ano.FUNC_GPS_INFO1, '2B3i3h3B',
                      min(msg.fix_type, 6), msg.satellites_visible if msg.satellites_visible != 255 else 0,
                      msg.lon, msg.lat, _i32(msg.alt / 10), n, e, 0,
                      0, _bounded(msg.vel_acc / 100, 0, 255), _bounded(msg.v_acc / 100, 0, 255))]

    def _from_SYS_STATUS(self, msg):
        if msg.voltage_battery == 65535 and msg.current_battery < 0:
            return []
        voltage = _bounded(msg.voltage_battery / 10, 0, 65535) if msg.voltage_battery != 65535 else 0
        current = max(0, msg.current_battery)
        return [_wire(ano.FUNC_VOLT_CURR, '5H', voltage, current, 0, 0, 0)]

    def _from_RC_CHANNELS(self, msg):
        values = [getattr(msg, f'chan{n}_raw') if n <= msg.chancount else 0 for n in range(1, 11)]
        return [_wire(ano.FUNC_RC_DATA, '10h', *(value if value < 32768 else 0 for value in values))]

    def _from_RC_CHANNELS_RAW(self, msg):
        if msg.port != 0:
            return []
        values = [getattr(msg, f'chan{n}_raw') for n in range(1, 9)]
        return [_wire(ano.FUNC_RC_DATA, '10h', *(value if value < 32768 else 0 for value in values), 0, 0)]
