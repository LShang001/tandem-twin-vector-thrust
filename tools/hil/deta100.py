#!/usr/bin/env python3
"""
@file    deta100.py
@brief   DETA100 协议编解码（未采用，保留作对比参考）
@module  tools/hil/deta100

协议来源：TandemVec_FCS/include/DETA100_module.h 与 src/deta100_types.h。
本模块只做帧构造与解析，不碰串口；串口时序见 hil_runner.py。

帧结构（代码事实，非推测）：
    byte 0      : 0xFC 帧头
    byte 1      : 类型（TYPE_IMU=0x40 / AHRS=0x41 / INS_GNSS=0x42 / GEODETIC=0x5C / STATUS=0x53）
    byte 2      : 载荷长度（IMU=56 / AHRS=48 / INS_GNSS=72 / GEODETIC=32 / STATUS=4）
    byte 3      : 保留（0x00；被 CRC8 覆盖、不被 CRC16 覆盖）
    byte 4      : CRC8 = CRC8(byte0..byte3)
    byte 5..    : 载荷
    末 3 字节前 : CRC16（大端），覆盖 byte5 起共 (总长-8) 字节
    末字节      : 0xFD 帧尾

载荷内的字段偏移从整帧算（固件用 parseFloatFromData(帧, 偏移)），
所以 float 起点比载荷起点晚 2 字节。载荷前 2 字节固件未使用，填 0。

时间戳注意：固件 parseTimestamp(&IMU_Data[55]) 读 8 字节（55..62），
会跨进 CRC16 区域。这里只写 55..58 的低 4 字节，高 4 字节是 CRC16——
固件的时间戳读数因此不精确，仅作粗看，不影响控制与估计。
"""

from __future__ import annotations

import struct

FRAME_HEAD = 0xFC
FRAME_END = 0xFD

TYPE_IMU = 0x40
TYPE_AHRS = 0x41
TYPE_INS_GNSS = 0x42
TYPE_GEODETIC_POS = 0x5C
TYPE_STATUS = 0x53

IMU_LEN = 0x38          # 56
AHRS_LEN = 0x30         # 48
INS_GNSS_LEN = 0x48     # 72
GEODETIC_POS_LEN = 0x20 # 32
STATUS_LEN = 0x04       # 4

# CRC8 查找表（DETA100_module.h 原样拷贝）
_CRC8 = [
    0, 94, 188, 226, 97, 63, 221, 131, 194, 156, 126, 32, 163, 253, 31, 65,
    157, 195, 33, 127, 252, 162, 64, 30, 95, 1, 227, 189, 62, 96, 130, 220,
    35, 125, 159, 193, 66, 28, 254, 160, 225, 191, 93, 3, 128, 222, 60, 98,
    190, 224, 2, 92, 223, 129, 99, 61, 124, 34, 192, 158, 29, 67, 161, 255,
    70, 24, 250, 164, 39, 121, 155, 197, 132, 218, 56, 102, 229, 187, 89, 7,
    219, 133, 103, 57, 186, 228, 6, 88, 25, 71, 165, 251, 120, 38, 196, 154,
    101, 59, 217, 135, 4, 90, 184, 230, 167, 249, 27, 69, 198, 152, 122, 36,
    248, 166, 68, 26, 153, 199, 37, 123, 58, 100, 134, 216, 91, 5, 231, 185,
    140, 210, 48, 110, 237, 179, 81, 15, 78, 16, 242, 172, 47, 113, 147, 205,
    17, 79, 173, 243, 112, 46, 204, 146, 211, 141, 111, 49, 178, 236, 14, 80,
    175, 241, 19, 77, 206, 144, 114, 44, 109, 51, 209, 143, 12, 82, 176, 238,
    50, 108, 142, 208, 83, 13, 239, 177, 240, 174, 76, 18, 145, 207, 45, 115,
    202, 148, 118, 40, 171, 245, 23, 73, 8, 86, 180, 234, 105, 55, 213, 139,
    87, 9, 235, 181, 54, 104, 138, 212, 149, 203, 41, 119, 244, 170, 72, 22,
    233, 183, 85, 11, 136, 214, 52, 106, 43, 117, 151, 201, 74, 20, 246, 168,
    116, 42, 200, 150, 21, 75, 169, 247, 182, 232, 10, 84, 215, 137, 107, 53,
]

# CRC16 查找表（CCITT 0x1021，DETA100_module.h 原样拷贝）
_CRC16 = [
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
    0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE,
    0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485,
    0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D,
    0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4,
    0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC,
    0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823,
    0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B,
    0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12,
    0xDBFD, 0xCBDC, 0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
    0x6CA6, 0x7C87, 0x4CE4, 0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41,
    0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD, 0xAD2A, 0xBD0B, 0x8D68, 0x9D49,
    0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13, 0x2E32, 0x1E51, 0x0E70,
    0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A, 0x9F59, 0x8F78,
] + [0] * 128
# ★ 实测：固件 CRC16Table 声明为 [256]，但源文件只填了前 128 项，
#   C 语言把其余 128 项自动补 0。所以固件的 CRC16 不是标准 CCITT 表，
#   是「截断表」版本。这里必须原样补 0 才能与固件算出同样的校验值；
#   按标准 CRC16 补齐会让每一帧都被固件拒收（CRC16 不符 → 整帧丢弃）。
#   若将来固件补齐该表，这里同步改回标准表，两侧一起换。


def crc8(data: bytes) -> int:
    """DETA100 帧头 CRC8（初值 0，查表）。"""
    c = 0
    for b in data:
        c = _CRC8[c ^ b]
    return c


def crc16(data: bytes) -> int:
    """DETA100 载荷 CRC16（初值 0，CCITT 0x1021 查表）。"""
    c = 0
    for b in data:
        c = _CRC16[((c >> 8) ^ b) & 0xFF] ^ ((c << 8) & 0xFFFF)
    return c


def build_frame(type_code: int, payload_len: int, payload: bytes) -> bytes:
    """按 DETA100 合同组装整帧。

    @param type_code   帧类型常量
    @param payload_len 协议声明的载荷长度（必须与类型匹配，固件会核对）
    @param payload     载荷字节（长度必须等于 payload_len）
    """
    if len(payload) != payload_len:
        raise ValueError(f"载荷长度 {len(payload)} != 声明 {payload_len}")
    total = payload_len + 8
    buf = bytearray(total)
    buf[0] = FRAME_HEAD
    buf[1] = type_code
    buf[2] = payload_len
    buf[3] = 0  # 保留，被 CRC8 覆盖
    buf[4] = crc8(bytes(buf[0:4]))
    buf[5:5 + payload_len] = payload
    c = crc16(bytes(buf[5:5 + payload_len]))
    buf[total - 3] = (c >> 8) & 0xFF
    buf[total - 2] = c & 0xFF
    buf[total - 1] = FRAME_END
    return bytes(buf)


def _f(v: float) -> bytes:
    """float32 小端。"""
    return struct.pack("<f", float(v))


def build_imu(gyro, accel, mag, temperature, pressure, pressure_temperature,
              timestamp_us: int = 0) -> bytes:
    """IMU 帧（0x40，64 字节）。

    @param gyro   (x,y,z) rad/s，机体系
    @param accel  (x,y,z) m/s²，机体系
    @param mag    (x,y,z) µT，机体系
    @param temperature     ℃
    @param pressure        Pa
    @param pressure_temperature ℃
    @param timestamp_us    微秒（实际只写低 32 位，见模块头注）
    """
    p = bytearray(IMU_LEN)
    # 载荷偏移 2 起是第一个 float（整帧偏移 7）
    p[2:6] = _f(gyro[0]);      p[6:10] = _f(gyro[1]);      p[10:14] = _f(gyro[2])
    p[14:18] = _f(accel[0]);   p[18:22] = _f(accel[1]);    p[22:26] = _f(accel[2])
    p[26:30] = _f(mag[0]);     p[30:34] = _f(mag[1]);      p[34:38] = _f(mag[2])
    p[38:42] = _f(temperature)
    p[42:46] = _f(pressure)
    p[46:50] = _f(pressure_temperature)
    # 整帧偏移 55 对应载荷偏移 50；只写低 4 字节
    p[50:54] = struct.pack("<I", timestamp_us & 0xFFFFFFFF)
    return build_frame(TYPE_IMU, IMU_LEN, bytes(p))


def build_ahrs(rates, angles, quat, timestamp_us: int = 0) -> bytes:
    """AHRS 帧（0x41，56 字节）。

    @param rates  (RollSpeed, PitchSpeed, HeadingSpeed) rad/s
    @param angles (Roll, Pitch, Heading) rad
    @param quat   (Qw, Qx, Qy, Qz)
    """
    p = bytearray(AHRS_LEN)
    p[2:6] = _f(rates[0]);   p[6:10] = _f(rates[1]);   p[10:14] = _f(rates[2])
    p[14:18] = _f(angles[0]); p[18:22] = _f(angles[1]); p[22:26] = _f(angles[2])
    p[26:30] = _f(quat[0]);  p[30:34] = _f(quat[1]);  p[34:38] = _f(quat[2]); p[38:42] = _f(quat[3])
    p[42:46] = struct.pack("<I", timestamp_us & 0xFFFFFFFF)
    return build_frame(TYPE_AHRS, AHRS_LEN, bytes(p))


def build_ins_gnss(body_vel, body_acc, loc_ned, vel_ned, acc_ned,
                   pressure_altitude: float, timestamp_us: int = 0) -> bytes:
    """INS/GNSS 帧（0x42，80 字节）。"""
    p = bytearray(INS_GNSS_LEN)
    p[2:6] = _f(body_vel[0]);  p[6:10] = _f(body_vel[1]);  p[10:14] = _f(body_vel[2])
    p[14:18] = _f(body_acc[0]); p[18:22] = _f(body_acc[1]); p[22:26] = _f(body_acc[2])
    p[26:30] = _f(loc_ned[0]); p[30:34] = _f(loc_ned[1]); p[34:38] = _f(loc_ned[2])
    p[38:42] = _f(vel_ned[0]); p[42:46] = _f(vel_ned[1]); p[46:50] = _f(vel_ned[2])
    p[50:54] = _f(acc_ned[0]); p[54:58] = _f(acc_ned[1]); p[58:62] = _f(acc_ned[2])
    p[62:66] = _f(pressure_altitude)
    p[66:70] = struct.pack("<I", timestamp_us & 0xFFFFFFFF)
    return build_frame(TYPE_INS_GNSS, INS_GNSS_LEN, bytes(p))


def build_geodetic(latitude_rad: float, longitude_rad: float, height_m: float,
                   h_acc: float, v_acc: float = 0.0) -> bytes:
    """大地坐标帧（0x5C，40 字节，经纬高为 float64 小端）。

    ★ 实测：固件声明载荷 32 字节，但字段布局越界且自相矛盾——
      hAcc 在整帧 31..34（载荷 26..29，刚好压线），
      vAcc 在整帧 35..38，而 CRC16 也在整帧 37..38，两者重叠。
      所以 vAcc 无论怎么写都会破坏校验。HIL 用 INS_GNSS 的 NED 相对位置，
      不依赖经纬高，本函数只写前三个 double 与 hAcc，vAcc 固定 0。
    """
    p = bytearray(GEODETIC_POS_LEN)
    p[2:10] = struct.pack("<d", latitude_rad)
    p[10:18] = struct.pack("<d", longitude_rad)
    p[18:26] = struct.pack("<d", height_m)
    p[26:30] = _f(h_acc)
    return build_frame(TYPE_GEODETIC_POS, GEODETIC_POS_LEN, bytes(p))


def build_status(system_status: int = 0, filter_status: int = 0x07) -> bytes:
    """状态帧（0x53，12 字节）。

    ★ 实测：固件把 filterStatus 放在整帧 9..10，而 CRC16 也在 9..10，
      两者完全重叠——filterStatus 任何非零值都会破坏校验。
      因此本函数只写 systemStatus（整帧 7..8），filterStatus 参数保留但不下发。
      HIL 不依赖状态帧（姿态/导航/航向初始化位由飞控自身状态决定）。
    """
    p = bytearray(STATUS_LEN)
    p[2] = (system_status >> 8) & 0xFF
    p[3] = system_status & 0xFF
    return build_frame(TYPE_STATUS, STATUS_LEN, bytes(p))


def verify_frame(frame: bytes) -> bool:
    """自检：复核帧头/长度/CRC/帧尾，用于 `python deta100.py` 自测。"""
    if len(frame) < 8 or frame[0] != FRAME_HEAD or frame[-1] != FRAME_END:
        return False
    plen = frame[2]
    if len(frame) != plen + 8:
        return False
    if crc8(frame[0:4]) != frame[4]:
        return False
    c = (frame[-3] << 8) | frame[-2]
    return crc16(frame[5:5 + plen]) == c


if __name__ == "__main__":
    # 自测：构造全部帧类型并复核
    tests = {
        "IMU": build_imu((0.1, 0.2, 0.3), (0.0, 0.0, -9.80665), (30.0, 0.0, 40.0),
                         25.0, 101325.0, 25.0, 123456),
        "AHRS": build_ahrs((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), 123456),
        "INS_GNSS": build_ins_gnss((0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0), 0.0),
        "GEODETIC": build_geodetic(0.5, 1.9, 100.0, 0.01, 0.02),
        "STATUS": build_status(),
    }
    ok = True
    for name, fr in tests.items():
        good = verify_frame(fr)
        ok &= good
        print(f"  {name:<10} {len(fr):>3} B  {'PASS' if good else 'FAIL'}")
    print("自测通过" if ok else "自测失败")
    raise SystemExit(0 if ok else 1)
