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
TYPE_UP_CRSF = 0x04
TYPE_UP_BARO = 0x05
TYPE_DOWN_STATUS = 0x81
TYPE_DOWN_DIAG = 0x82
TYPE_DOWN_RC = 0x83        # 遥控注入诊断（10 x float32，同构）
UP_IMU_LEN = 24    # 6 x float32
UP_RC_LEN = 32     # 16 x uint16（PWM 微秒）
UP_GNSS_LEN = 46   # 见 build_up_gnss 字段表
DOWN_LEN = 40      # 10 x float32
DIAG_LEN = 40      # 垂直环诊断帧，同为 10 x float32

# 转发到同一串口的另外两种帧
ANO_FRAME_HEAD = 0xAB        # AnoCom 帧头
ANO_FLEX_DATA_START = 0xF1   # 0xF1 执行器帧
S5_FLOAT_COUNT = 18          # Serial5 下行 18 个 float
S5_FRAME_LEN = 1 + S5_FLOAT_COUNT * 4 + 3 * 8 + 1   # 98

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


# ---------------------------------------------------------------- CRSF 组帧
# CRSF 通道帧（RC_CHANNELS_PACKED，0x16）：
#   0xC8 | LEN(=24) | TYPE(0x16) | payload 22B | CRC8-DVB-S2
# payload 是 16 通道 × 11 bit 的位流，低位先出，与真实 CrsfSerial 解码一致。
# 通道值域 172–1811 对应 PWM 988–2012 µs，映射公式与固件 sendCrsfRcChannels 一致。
CRSF_SYNC_BYTE = 0xC8
CRSF_TYPE_RC_CHANNELS = 0x16
CRSF_CRC_POLY = 0xD5


def crc8_dvb_s2(data) -> int:
    """CRSF 的 CRC8：多项式 0xD5，初值 0，不反转、不异或输出。"""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ CRSF_CRC_POLY) & 0xFF if (crc & 0x80) else ((crc << 1) & 0xFF)
    return crc


def pwm_to_crsf(pwm_us: int) -> int:
    """PWM 988–2012 µs → CRSF 172–1811，与固件同一公式（含四舍五入）。"""
    x = max(988, min(2012, int(pwm_us)))
    return int(round((x - 988.0) * 1638.0 / 1024.0 + 172.0)) & 0x07FF


def build_up_baro(alt_up_m: float) -> bytes:
    """上行气压帧：单个 float，语义同固件 baro_altitude（相对起飞点向上为正）。

    HIL 用它取代真实 DPS310：真实器件静止在桌面上读数恒 0，而气压观测在
    EKF 里对 GNSS 高度是 73:1 的权重，会把高度死死压在 0。
    """
    payload = struct.pack('<f', float(alt_up_m))
    body = bytes([TYPE_UP_BARO, len(payload)]) + payload
    c = crc16(body)
    return bytes([HEAD0, HEAD1]) + body + bytes([(c >> 8) & 0xFF, c & 0xFF])


def build_up_crsf(channels) -> bytes:
    """组一帧 CRSF 通道帧，包进 HIL 上行 0x04 透传帧。

    @param channels 16 个 PWM 微秒值（不足补 1500）
    @return HIL 上行帧：AA 55 04 LEN <CRSF 原始字节> CRC16
    """
    ch = list(channels)[:16]
    ch += [1500] * (16 - len(ch))

    # 22B 位流：每通道 11 bit，从最低有效位开始发送。
    acc = 0
    nbits = 0
    payload = bytearray()
    for pwm in ch:
        acc |= pwm_to_crsf(pwm) << nbits
        nbits += 11
        while nbits >= 8:
            payload.append(acc & 0xFF)
            acc >>= 8
            nbits -= 8

    body = bytes([CRSF_SYNC_BYTE, 24, CRSF_TYPE_RC_CHANNELS]) + bytes(payload)
    crsf_frame = body + bytes([crc8_dvb_s2(body[2:])])
    assert len(crsf_frame) == 26, f'CRSF 帧长 {len(crsf_frame)} != 26'

    # 外层是 HIL 透传帧：长度可变，所以 LEN 字段就是 CRSF 帧长
    hbody = bytes([TYPE_UP_CRSF, len(crsf_frame)]) + crsf_frame
    c = crc16(hbody)
    return bytes([HEAD0, HEAD1]) + hbody + bytes([(c >> 8) & 0xFF, c & 0xFF])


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
class F1Frame:
    """0xF1 执行器帧载荷（12B，AnoCom 帧内）。

    字段与固件 `uint8_t act[12]` 逐一对应：
      前摆角 deg×100 int16｜下摆角 deg×100 int16｜
      前电机 %×10 u16｜尾电机 %×10 u16｜差速 ×1000 int16｜饱和标记 u8｜预留 u8
    """
    tvc_front_deg: float = 0.0
    tvc_rear_deg: float = 0.0
    mot_front_pct: float = 0.0
    mot_rear_pct: float = 0.0
    dw: float = 0.0
    sat: int = 0


@dataclass
class S5Frame:
    """Serial5 下行（98B = 0xAA | 18×float32 LE | 3×float64 LE | 0x55）。

    字段顺序按 communication.cpp 的注释表，位置固定：
      [0] auto_flag [1] fire_flag [2] fc_time
      [3..5] p_n/p_e/p_u（U 向上）
      [6..8] v_n/v_e/v_u
      [9..11] roll/pitch/yaw
      [12..14] wx/wy/wz
      [15..17] acc_u/acc_e/acc_n
    """
    auto_flag: float = 0.0
    fire_flag: float = 0.0
    fc_time: float = 0.0
    pos_n: float = 0.0
    pos_e: float = 0.0
    pos_u: float = 0.0
    vel_n: float = 0.0
    vel_e: float = 0.0
    vel_u: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    wx: float = 0.0
    wy: float = 0.0
    wz: float = 0.0
    acc_u: float = 0.0
    acc_e: float = 0.0
    acc_n: float = 0.0
    origin_lon: float = 0.0
    origin_lat: float = 0.0
    origin_alt: float = 0.0


def parse_f1(payload: bytes) -> F1Frame:
    """解析 0xF1 的 12B 载荷。"""
    f = F1Frame()
    f.tvc_front_deg = struct.unpack_from("<h", payload, 0)[0] / 100.0
    f.tvc_rear_deg = struct.unpack_from("<h", payload, 2)[0] / 100.0
    f.mot_front_pct = struct.unpack_from("<H", payload, 4)[0] / 10.0
    f.mot_rear_pct = struct.unpack_from("<H", payload, 6)[0] / 10.0
    f.dw = struct.unpack_from("<h", payload, 8)[0] / 1000.0
    f.sat = payload[10]
    return f


def parse_s5(frame: bytes) -> S5Frame:
    """解析 98B 的 Serial5 下行帧。"""
    if len(frame) != S5_FRAME_LEN or frame[0] != 0xAA or frame[-1] != 0x55:
        raise ValueError("S05 状态帧长度或定界错误")
    vals = struct.unpack_from("<18f3d", frame, 1)
    return S5Frame(*vals)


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


@dataclass
class DiagFrame:
    """垂直环诊断帧（0x82）：看控制环内部到底卡在哪。"""
    ekf_vel_d: float = 0.0        # EKF 垂速（NED，向下正）
    est_velocity: float = 0.0     # 控制实际用的（向上正）
    ekf_pos_d: float = 0.0
    est_height: float = 0.0
    baro_alt: float = 0.0
    baro_innov: float = 0.0       # 气压创新项
    baro_test_ratio: float = 0.0  # NIS/门限，>1 被拒
    baro_fused: float = 0.0       # 本帧是否融合
    throttle_pct: float = 0.0
    static_flag: float = 0.0


@dataclass
class ParsedDown:
    """一次 feed 解出的三种帧。三者共用一条串口，靠首字节区分。"""
    hil: list = None       # StatusFrame（自定义下行，含执行器/姿态摘要）
    diag: list = None      # DiagFrame（0x82 垂直环诊断）
    rc_diag: list = None   # 0x83 遥控注入诊断（与 0x82 同构，字段语义不同）
    f1: list = None        # F1Frame（AnoCom 0xF1 执行器帧）
    s5: list = None        # S5Frame（Serial5 下行 98B）

    def __post_init__(self):
        self.hil = self.hil or []
        self.diag = self.diag or []
        self.rc_diag = self.rc_diag or []
        self.f1 = self.f1 or []
        self.s5 = self.s5 or []

    def __len__(self):
        return len(self.hil) + len(self.f1) + len(self.s5)


class DownParser:
    """下行增量解析器：一条串口上解 HIL / Serial5 / AnoCom 三种帧。

    串口字节流里混着 DBG 文本，靠帧头重同步：
        0xAA 0x55 -> HIL 自定义帧
        0xAA 其他 -> Serial5 下行（98B）
        0xAB      -> AnoCom 帧（0xF1 起）
        其他      -> 丢掉继续找
    """

    def __init__(self):
        self.buf = bytearray()
        self.frames = 0        # HIL 帧计数
        self.f1_frames = 0
        self.diag_frames = 0
        self.s5_frames = 0
        self.crc_errors = 0
        self.ano_errors = 0
        self.dropped_bytes = 0

    # ---- 三种帧的解析 ----
    def _try_hil(self):
        """0x81 状态帧 / 0x82 诊断帧，同构，靠类型码分流。"""
        if len(self.buf) < 4:
            return None
        typ, ln = self.buf[2], self.buf[3]
        if (typ != TYPE_DOWN_STATUS or ln != DOWN_LEN) and \
           (typ != TYPE_DOWN_DIAG or ln != DIAG_LEN) and \
           (typ != TYPE_DOWN_RC or ln != DIAG_LEN):
            self.dropped_bytes += 2
            del self.buf[:2]
            return None
        total = 6 + ln
        if len(self.buf) < total:
            return None
        body = bytes(self.buf[2:4 + ln])
        recv = (self.buf[4 + ln] << 8) | self.buf[5 + ln]
        if crc16(body) != recv:
            self.crc_errors += 1
            del self.buf[:2]
            return None
        vals = struct.unpack("<10f", bytes(self.buf[4:4 + ln]))
        del self.buf[:total]
        if typ == TYPE_DOWN_DIAG:
            self.diag_frames += 1
            return ("diag", DiagFrame(*vals))
        if typ == TYPE_DOWN_RC:
            self.diag_frames += 1
            return ("rc", DiagFrame(*vals))
        self.frames += 1
        return ("hil", StatusFrame(*vals))

    def _try_s5(self) -> S5Frame | None:
        if len(self.buf) < S5_FRAME_LEN:
            return None
        if self.buf[S5_FRAME_LEN - 1] != 0x55:
            # 帧尾不对，说明不是 Serial5 帧，跳过这个 0xAA
            self.dropped_bytes += 1
            del self.buf[:1]
            return None
        frame = bytes(self.buf[:S5_FRAME_LEN])
        del self.buf[:S5_FRAME_LEN]
        self.s5_frames += 1
        return parse_s5(frame)

    def _try_ano(self) -> F1Frame | None:
        # 0xAB | local | dest | func | lenL | lenH | data... | sum | add
        if len(self.buf) < 6:
            return None
        ln = self.buf[4] | (self.buf[5] << 8)
        if ln > 256:
            self.ano_errors += 1
            del self.buf[:1]
            return None
        total = ln + 8
        if len(self.buf) < total:
            return None
        frame = bytes(self.buf[:total])
        # 校验：sum/add 覆盖前 6+ln 字节
        s = 0
        a = 0
        for b in frame[:6 + ln]:
            s = (s + b) & 0xFF
            a = (a + s) & 0xFF
        if s != frame[6 + ln] or a != frame[7 + ln]:
            self.ano_errors += 1
            del self.buf[:1]
            return None
        func = frame[3]
        data = frame[6:6 + ln]
        del self.buf[:total]
        if func == ANO_FLEX_DATA_START and ln == 12:
            self.f1_frames += 1
            return parse_f1(data)
        return None

    def feed(self, data: bytes) -> ParsedDown:
        self.buf.extend(data)
        out = ParsedDown()
        while self.buf:
            head = self.buf[0]
            if head == HEAD0:
                if len(self.buf) < 2:
                    break
                if self.buf[1] == HEAD1:
                    r = self._try_hil()
                    if r is not None:
                        kind, frame = r
                        if kind == "diag":
                            out.diag.append(frame)
                        elif kind == "rc":
                            out.rc_diag.append(frame)
                        else:
                            out.hil.append(frame)
                else:
                    r = self._try_s5()
                    if r is not None:
                        out.s5.append(r)
            elif head == ANO_FRAME_HEAD:
                r = self._try_ano()
                if r is not None:
                    out.f1.append(r)
            else:
                self.dropped_bytes += 1
                del self.buf[:1]
            # 没进展时退出，等更多字节
            if len(self.buf) and self.buf[0] in (HEAD0, ANO_FRAME_HEAD):
                if self._no_progress():
                    break
        return out

    def _no_progress(self) -> bool:
        """帧头在但字节不够时返回 True，避免死循环。"""
        if len(self.buf) < 2:
            return True
        head = self.buf[0]
        if head == HEAD0:
            if self.buf[1] == HEAD1:
                if len(self.buf) < 4:
                    return True
                ln = self.buf[3]
                if self.buf[2] == TYPE_DOWN_STATUS and ln == DOWN_LEN:
                    return len(self.buf) < 6 + ln
                if self.buf[2] in (TYPE_DOWN_DIAG, TYPE_DOWN_RC) and ln == DIAG_LEN:
                    return len(self.buf) < 6 + ln
                return False
            return len(self.buf) < S5_FRAME_LEN
        if head == ANO_FRAME_HEAD:
            if len(self.buf) < 6:
                return True
            ln = self.buf[4] | (self.buf[5] << 8)
            return len(self.buf) < ln + 8
        return False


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
    assert len(got.hil) == 1, f"HIL 帧解析得到 {len(got.hil)} 帧"
    assert abs(got.hil[0].height_m - 10.2) < 1e-4

    # 0xF1（AnoCom 帧）：12B 载荷 + 双校验
    f1pay = struct.pack("<hhHHhB B", 150, -200, 300, 280, 10, 0, 0)
    assert len(f1pay) == 12
    abody = bytes([0xAB, 0x00, 0x00, 0xF1, 12, 0]) + f1pay
    s = a = 0
    for b in abody:
        s = (s + b) & 0xFF
        a = (a + s) & 0xFF
    ano = abody + bytes([s, a])
    got2 = DownParser().feed(ano)
    assert len(got2.f1) == 1, f"0xF1 解析得到 {len(got2.f1)} 帧"
    assert abs(got2.f1[0].tvc_front_deg - 1.5) < 1e-6
    assert abs(got2.f1[0].mot_front_pct - 30.0) < 1e-6

    # Serial5 下行：98B
    s5 = bytes([0xAA]) + struct.pack("<18f3d", *[float(x) for x in range(18)], 112.9, 28.2, 50.67) + bytes([0x55])
    got3 = DownParser().feed(s5)
    assert len(got3.s5) == 1, f"Serial5 解析得到 {len(got3.s5)} 帧"
    assert abs(got3.s5[0].pos_n - 3.0) < 1e-6
    assert abs(got3.s5[0].acc_n - 17.0) < 1e-6
    assert got3.s5[0].origin_alt == 50.67
    print(f"上行帧 {len(fr)} B / 下行帧 {len(frame)} B，CRC 与解析自测通过")
