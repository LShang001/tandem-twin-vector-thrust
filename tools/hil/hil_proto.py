#!/usr/bin/env python3
"""
@file    hil_proto.py
@brief   HIL 链路协议编解码（与固件 hil_link.h 严格对应）
@module  tools/hil/hil-proto

为什么不用 DETA100：那份协议的 CRC16 表在源文件里只填 128 项（C 自动补 0，
不是标准 CCITT），且 IMU timestamp / Geodetic vAcc / Status filterStatus 三处
字段与 CRC16 存储区重叠。复用它等于把缺陷继承进台架。本协议自带标准
CRC16-CCITT 全表，帧头 0xAA 0x55 与 DBG 的 ASCII 文本天然可区分，上下行对称。

帧格式：
    上行（电脑→飞控）：AA 55 01 18 <6×float32 LE> CRC16(大端)
    下行（飞控→电脑）：AA 55 81 28 <10×float32 LE> CRC16(大端)
CRC16 覆盖范围：type + len + payload（不含两个帧头字节），与固件一致。
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

HEAD0 = 0xAA
HEAD1 = 0x55
TYPE_UP_IMU = 0x01
TYPE_UP_RC = 0x02
TYPE_UP_GNSS = 0x03
TYPE_DOWN_STATUS = 0x81
UP_IMU_LEN = 24    # 6 x float32
UP_RC_LEN = 32     # 16 x uint16（PWM 微秒）
UP_GNSS_LEN = 46   # 见 build_up_gnss 字段表
DOWN_LEN = 40      # 10 x float32

# 与固件 hil_link.h 的 kDownLen 字段顺序严格一致
DOWN_FIELDS = [
    "tvc_front_deg", "tvc_rear_deg", "mot_front_pct", "mot_rear_pct",
    "dw", "roll_rad", "pitch_rad", "yaw_rad", "height_m", "dw_raw",
]


def crc16(data: bytes) -> int:
    """标准 CRC16-CCITT（多项式 0x1021，初值 0），逐位实现与固件一致。"""
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def build_up_imu(gyro, accel) -> bytes:
    """上行 IMU 帧。

    @param gyro  (x,y,z) rad/s，机体系 FRD
    @param accel (x,y,z) m/s^2，机体系 FRD，含重力（静止时约 (0,0,-9.80665)）
    """
    payload = struct.pack("<6f", *gyro, *accel)
    body = bytes([TYPE_UP_IMU, UP_IMU_LEN]) + payload
    c = crc16(body)
    return bytes([HEAD0, HEAD1]) + body + bytes([(c >> 8) & 0xFF, c & 0xFF])


def build_up_rc(ch: list[int]) -> bytes:
    """上行遥控帧：16 通道 PWM 微秒（988-2012）。

    与固件 raw_rc_values 同口径。解锁判据是 CH5（索引 4）> 1500；
    通道语义见 FailsafeLinkLossPlan.h：kChThrottle=2、kChArm=4、kChMode=6。
    """
    if len(ch) != 16:
        raise ValueError(f"需要 16 通道，给了 {len(ch)}")
    payload = struct.pack("<16H", *[max(0, min(65535, int(v))) for v in ch])
    body = bytes([TYPE_UP_RC, UP_RC_LEN]) + payload
    c = crc16(body)
    return bytes([HEAD0, HEAD1]) + body + bytes([(c >> 8) & 0xFF, c & 0xFF])


def build_up_gnss(lat_rad: float, lon_rad: float, alt_wgs84_m: float,
                  vel_ned: tuple[float, float, float],
                  acc=(5.0, 5.0, 5.0), fix: int = 3, num_sv: int = 12) -> bytes:
    """上行 GNSS 帧：让固件 EKF 走真实的 GNSS 观测路径。

    字段与固件 bfs::UbxEpoch 的消费面对齐：经纬（double，不能降精度）、
    WGS84 椭球高、NED 速度、三项精度、fix 类型、卫星数。
    固件侧只替换 ubx.PopEpoch 这一处取数点，质量门限与降级融合不动。

    @param lat_rad      纬度（弧度）
    @param lon_rad      经度（弧度）
    @param alt_wgs84_m  WGS84 椭球高（米）
    @param vel_ned      (北, 东, 地) 速度，地向下为正
    @param acc          (水平, 垂直, 速度) 精度，米/[m/s]
    @param fix          UBX fix 类型，3 = 3D
    @param num_sv       参与解算卫星数
    """
    payload = struct.pack("<dd7fbb", lat_rad, lon_rad, alt_wgs84_m,
                          vel_ned[0], vel_ned[1], vel_ned[2],
                          acc[0], acc[1], acc[2], fix, num_sv)
    assert len(payload) == UP_GNSS_LEN, f"载荷 {len(payload)} != {UP_GNSS_LEN}"
    body = bytes([TYPE_UP_GNSS, UP_GNSS_LEN]) + payload
    c = crc16(body)
    return bytes([HEAD0, HEAD1]) + body + bytes([(c >> 8) & 0xFF, c & 0xFF])


@dataclass
class StatusFrame:
    tvc_front_deg: float = 0.0
    tvc_rear_deg: float = 0.0
    mot_front_pct: float = 0.0
    mot_rear_pct: float = 0.0
    dw: float = 0.0
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0
    height_m: float = 0.0
    dw_raw: float = 0.0


class DownParser:
    """下行状态帧增量解析器（串口字节流可能被 DBG 文本打断，靠帧头重同步）。"""

    def __init__(self):
        self.buf = bytearray()
        self.frames = 0
        self.crc_errors = 0
        self.dropped_bytes = 0

    def feed(self, data: bytes) -> list[StatusFrame]:
        self.buf.extend(data)
        out: list[StatusFrame] = []
        while True:
            # 找帧头
            i = self.buf.find(bytes([HEAD0, HEAD1]))
            if i < 0:
                # 只保留最后一个字节（可能是下一个 0xAA）
                self.dropped_bytes += max(0, len(self.buf) - 1)
                self.buf = self.buf[-1:] if self.buf else bytearray()
                return out
            if i > 0:
                self.dropped_bytes += i
                del self.buf[:i]
            # 至少要有 头2 + 类型1 + 长度1
            if len(self.buf) < 4:
                return out
            typ, ln = self.buf[2], self.buf[3]
            if typ != TYPE_DOWN_STATUS or ln != DOWN_LEN:
                # 不是我们要的帧（或长度非法），跳过这个头继续找
                self.dropped_bytes += 2
                del self.buf[:2]
                continue
            total = 6 + ln
            if len(self.buf) < total:
                return out
            body = bytes(self.buf[2:4 + ln])
            recv = (self.buf[4 + ln] << 8) | self.buf[5 + ln]
            if crc16(body) != recv:
                self.crc_errors += 1
                del self.buf[:2]
                continue
            vals = struct.unpack("<10f", bytes(self.buf[4:4 + ln]))
            out.append(StatusFrame(*vals))
            self.frames += 1
            del self.buf[:total]


if __name__ == "__main__":
    # 自测：构造上行帧并回解，验证与固件同一 CRC
    fr = build_up_imu((0.0, 0.0, 0.0), (0.0, 0.0, -9.80665))
    assert len(fr) == 2 + 2 + UP_IMU_LEN + 2, f"上行帧长 {len(fr)} 不符"
    body = fr[2:4 + UP_IMU_LEN]
    assert crc16(body) == (fr[-2] << 8 | fr[-1]), "上行 CRC 自洽失败"
    g = struct.unpack("<6f", fr[4:4 + UP_IMU_LEN])
    assert abs(g[5] + 9.80665) < 1e-4, "载荷回读不符"

    # 下行：构造一条状态帧并解析
    vals = [1.5, -2.5, 30.0, 28.0, 0.01, 0.1, -0.05, 1.57, 10.2, 0.02]
    payload = struct.pack("<10f", *vals)
    b = bytes([TYPE_DOWN_STATUS, DOWN_LEN]) + payload
    c = crc16(b)
    frame = bytes([HEAD0, HEAD1]) + b + bytes([(c >> 8) & 0xFF, c & 0xFF])
    # 遥控帧：16 通道，解锁通道（索引 4）拉高
    ch = [1500] * 16
    ch[4] = 1800
    rc = build_up_rc(ch)
    assert len(rc) == 2 + 2 + UP_RC_LEN + 2, f"遥控帧长 {len(rc)} 不符"
    rb = rc[2:4 + UP_RC_LEN]
    assert crc16(rb) == (rc[-2] << 8 | rc[-1]), "遥控帧 CRC 自洽失败"
    assert struct.unpack("<16H", rc[4:4 + UP_RC_LEN])[4] == 1800, "解锁通道回读不符"

    # GNSS 帧：46 字节载荷，经纬为 double
    gn = build_up_gnss(0.5, 1.9, 100.0, (0.0, 0.0, 0.0))
    assert len(gn) == 2 + 2 + UP_GNSS_LEN + 2, f"GNSS 帧长 {len(gn)} 不符"
    gb = gn[2:4 + UP_GNSS_LEN]
    assert crc16(gb) == (gn[-2] << 8 | gn[-1]), "GNSS 帧 CRC 自洽失败"
    lat, lon = struct.unpack("<dd", gn[4:20])
    assert abs(lat - 0.5) < 1e-12 and abs(lon - 1.9) < 1e-12, "经纬回读不符"

    p = DownParser()
    got = p.feed(b"noise" + frame + b"more")
    assert len(got) == 1, f"下行解析得到 {len(got)} 帧"
    assert abs(got[0].height_m - 10.2) < 1e-4
    print(f"上行帧 {len(fr)} B / 下行帧 {len(frame)} B，CRC 与解析自测通过")
