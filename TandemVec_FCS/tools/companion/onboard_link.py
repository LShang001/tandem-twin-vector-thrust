#!/usr/bin/env python3
"""onboard_link.py —— 机载电脑（香橙派）与飞控的链路参考实现。

@file    onboard_link.py
@module  工具/机载链路
@brief   S05 双帧探测、解析与只读监视，支持独立 MAVLink v2 通道。
@details 默认串口速度 921600。--probe / --monitor 只接收，--demo 是明确请求的台架发送。
@frame   FRD，局部位置速度 NEU，指令 UEN。扩展保留未扣臂的天线定位。
@units   Hz、字节、s、ms、m、m/s、m/s²、rad、deg
@ref     TandemVec_FCS/docs/S05-机载制导协议.md
"""

from __future__ import annotations

import argparse
import binascii
import math
import struct
import time

# ============================================================
# S05 小端二进制，98 字节原点经度在前，96 字节天线纬度在前。
STATE = struct.Struct("<B18f3dB")
NAV = struct.Struct("<4sIIBB2d16fH")
PREFIX = bytes.fromhex("d391015a")
STATE_FIELDS = [
    "auto_intent",
    "fire",
    "time_s",
    "pos_n",
    "pos_e",
    "pos_u",
    "vel_n",
    "vel_e",
    "vel_u",
    "roll",
    "pitch",
    "heading",
    "gyro_x",
    "gyro_y",
    "gyro_z",
    "acc_u",
    "acc_e",
    "acc_n",
    "origin_lon",
    "origin_lat",
    "origin_alt",
]
NAV_FIELDS = [
    "ms",
    "tow",
    "fix",
    "flags",
    "lat",
    "lon",
    "alt",
    "ve",
    "vn",
    "vu",
    "hacc",
    "vacc",
    "sacc",
    "roll",
    "pitch",
    "yaw",
    "arm_x",
    "arm_y",
    "arm_z",
    "echo_u",
    "echo_e",
    "echo_n",
]


def pack_s05_up(acc_up, acc_east, acc_north, *, echo=False):
    """0xAB 为诊断回显，禁止用它续期制导。检查线上实际 float32 数值。"""
    data = struct.pack(
        "<B3fB", 0xAB if echo else 0xAA, acc_up, acc_east, acc_north, 0x55
    )
    if not all(abs(v) < 10.0 for v in struct.unpack_from("<3f", data, 1)):
        raise ValueError("每轴加速度必须有限且绝对值小于 10 m/s²")
    return data


def unpack_s05_down(buf: bytes) -> dict | None:
    if len(buf) != STATE.size or buf[0] != 0xAA or buf[-1] != 0x55:
        return None
    values = STATE.unpack(buf)[1:-1]
    if not all(map(math.isfinite, values)) or not all(
        v in (0.0, 1.0) for v in values[:2]
    ):
        return None
    if abs(values[-3]) > 180 or abs(values[-2]) > 90:
        return None
    return dict(zip(STATE_FIELDS, values, strict=True))


def unpack_nav(buf):
    if len(buf) != NAV.size or not buf.startswith(PREFIX):
        return None
    _, *values, crc = NAV.unpack(buf)
    if binascii.crc_hqx(buf[:-2], 0xFFFF) != crc or not all(map(math.isfinite, values)):
        return None
    if (
        values[1] >= 604800000
        or values[3] & ~31
        or abs(values[4]) > 90
        or abs(values[5]) > 180
    ):
        return None
    return dict(zip(NAV_FIELDS, values, strict=True))


class S05Reader:
    """分片和粘包共用同一个缓冲。损坏的帧逐字节重同步，扩展不当作状态。"""

    def __init__(self):
        self.buffer = bytearray()
        self.bad = 0

    def feed(self, data):
        b = self.buffer
        b.extend(data)
        start = 0
        packets = []
        while start < len(b):
            if b[start] == 0xAA:
                size, decoder = STATE.size, unpack_s05_down
            elif b[start] == PREFIX[0]:
                size, decoder = NAV.size, unpack_nav
                if len(b) - start >= 4 and not b.startswith(PREFIX, start):
                    start += 1
                    continue
            else:
                start += 1
                continue
            if len(b) - start < size:
                break
            row = decoder(b[start : start + size])
            if row is None:
                self.bad += 1
                start += 1
                continue
            packets.append(row)
            start += size
        del b[:start]
        return packets


#  安全层
# ============================================================
ACC_LIMIT = 9.999  # m/s²，与固件 handleGuidanceCommands 的限幅一致


def sanitize(
    acc_up: float, acc_east: float, acc_north: float
) -> tuple[float, float, float]:
    """示例发送留出 float32 舍入裕量，实际控制必须在发送前检查输入。"""
    out = []
    for v in (acc_up, acc_east, acc_north):
        if not math.isfinite(v):
            v = 0.0
        out.append(max(-ACC_LIMIT, min(ACC_LIMIT, v)))
    return out[0], out[1], out[2]


# ============================================================
#  MAVLink（惰性导入：没装 pymavlink 时S05仍可用）
# ============================================================
def _import_mav():
    try:
        from pymavlink.dialects.v20 import common as m

        return m
    except ImportError:
        return None


def pack_mavlink_cmd(m, acc_n: float, acc_e: float, acc_d: float) -> bytes:
    """打包 SET_POSITION_TARGET_LOCAL_NED，只让加速度位生效。

    位置、速度各有三个忽略位，另忽略航向和航向率。力模式位保持 0。
    """
    mask = 0x0C3F
    msg = m.MAVLink_set_position_target_local_ned_message(
        time_boot_ms=int(time.time() * 1000) & 0xFFFFFFFF,
        target_system=1,
        target_component=1,
        coordinate_frame=m.MAV_FRAME_LOCAL_NED,
        type_mask=mask,
        x=0.0,
        y=0.0,
        z=0.0,
        vx=0.0,
        vy=0.0,
        vz=0.0,
        afx=acc_n,
        afy=acc_e,
        afz=acc_d,
        yaw=0.0,
        yaw_rate=0.0,
    )
    return msg.pack(m.MAVLink(0, 0))


# ============================================================
#  串口读写
# ============================================================
def make_serial(port: str, baud: int):
    import serial

    s = serial.Serial(port, baud, timeout=0.01)
    s.reset_input_buffer()
    return s


def probe(port: str, baud: int, secs: float = 3.0) -> str:
    """探测串口上是哪种协议。返回 's05' / 'mavlink' / 'unknown'。"""
    s = make_serial(port, baud)
    buf = b""
    t0 = time.time()
    while time.time() - t0 < secs:
        d = s.read(8192)
        if d:
            buf += d
    s.close()

    if not buf:
        print(f"[probe] {port} @ {baud}: {secs:.0f} 秒内 0 字节")
        return "unknown"

    frames = S05Reader().feed(buf)
    nstate = sum("time_s" in row for row in frames)
    nnav = len(frames) - nstate
    print(
        f"[probe] {port} @ {baud}  收到 {len(buf)} 字节，S05 状态 {nstate}，有效扩展 {nnav}"
    )
    if nstate >= 3 and nnav:
        return "s05"
    # 数据载荷也会有 0xFD。只凭帧头计数可能把损坏的 S05 识别为 MAVLink。
    m = _import_mav()
    if m is not None:
        decoder = m.MAVLink(None)
        decoder.robust_parsing = True
        if (
            sum(msg.get_type() != "BAD_DATA" for msg in decoder.parse_buffer(buf) or [])
            >= 3
        ):
            return "mavlink"
    return "unknown"


def monitor_s05(port, baud, secs):
    reader = S05Reader()
    latest = {}
    states = nav = fresh = 0
    start = time.monotonic()
    with make_serial(port, baud) as s:
        while time.monotonic() - start < secs:
            for row in reader.feed(s.read(8192)):
                if "flags" in row:
                    nav += 1
                    fresh += row["flags"] & 1
                    latest["nav"] = row
                else:
                    states += 1
                    latest["state"] = row
    dt = max(time.monotonic() - start, 1e-6)
    print(
        f"[S05] 状态 {states / dt:.1f} Hz，扩展 {nav / dt:.1f} Hz，新历元 {fresh}，坏候选帧 {reader.bad}"
    )
    for key, row in latest.items():
        print(key, row)


def monitor_mavlink(port: str, baud: int, secs: float) -> None:
    m = _import_mav()
    if m is None:
        print(
            "[monitor] 没装 pymavlink，无法解析 MAVLink。用 ~/venvs/base/bin/python 跑。"
        )
        return
    from pymavlink import mavutil

    conn = mavutil.mavlink_connection(port, baud=baud, source_system=255)
    counts: dict[str, int] = {}
    latest: dict[str, object] = {}
    t0 = time.time()
    while time.time() - t0 < secs:
        msg = conn.recv_match(blocking=True, timeout=0.2)
        if msg is None:
            continue
        t = msg.get_type()
        counts[t] = counts.get(t, 0) + 1
        latest[t] = msg
    conn.close()

    dt = max(time.time() - t0, 1e-6)
    print(f"[monitor] MAVLink {sum(counts.values())} 帧 / {dt:.1f}s")
    for t, c in sorted(counts.items(), key=lambda kv: -kv[1]):
        print(f"    {t:<26} {c / dt:>7.2f} Hz")
    for t in ("LOCAL_POSITION_NED", "ATTITUDE"):
        if t in latest:
            print(f"[monitor] {t}: {latest[t]}")


def demo(port: str, baud: int, proto: str, secs: float) -> None:
    """台架发送演示。S05 使用诊断回显，无控制权限。

    MAVLink 演示会下发真实指令，只能在断动力环境使用。
    """
    s = make_serial(port, baud)
    action = "回显 0xAB" if proto == "s05" else "发送实际加速度指令"
    print(f"[demo] 协议={proto}，{secs:.0f}s，{action}")
    t0 = time.time()
    sent = 0
    try:
        while time.time() - t0 < secs:
            t = time.time() - t0
            acc = 0.3 * math.sin(0.5 * t)
            au, ae, an = sanitize(acc, 0.0, 0.0)

            if proto == "s05":
                s.write(pack_s05_up(au, ae, an, echo=True))
            else:
                m = _import_mav()
                if m is None:
                    print("[demo] 没装 pymavlink")
                    return
                s.write(pack_mavlink_cmd(m, acc_n=an, acc_e=ae, acc_d=-au))
            sent += 1

            # 顺手把下行读掉，避免缓冲堆积
            s.read(8192)
            time.sleep(0.004)  # 250 Hz
    finally:
        s.close()
    print(f"[demo] 共发 {sent} 帧，{sent / max(time.time() - t0, 1e-6):.0f} Hz")


def main() -> int:
    ap = argparse.ArgumentParser(description="机载电脑 ↔ 飞控 链路参考实现")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--proto", choices=("auto", "s05", "mavlink"), default="auto")
    ap.add_argument("--probe", action="store_true", help="探测串口上是哪种协议")
    ap.add_argument("--monitor", action="store_true", help="解析并统计下行帧")
    ap.add_argument(
        "--demo",
        action="store_true",
        help="台架验证，S05 仅发送 0xAB 回显，MAVLink 会发加速度指令",
    )
    ap.add_argument("--seconds", type=float, default=5.0)
    args = ap.parse_args()

    if args.probe:
        detected = probe(args.port, args.baud, args.seconds)
        print(detected)
        return 2 if detected == "unknown" else 0

    proto = args.proto
    if proto == "auto":
        proto = probe(args.port, args.baud, max(args.seconds, 3.0))
        print(f"[auto] 采用协议: {proto}")
        if proto == "unknown":
            return 2

    if args.monitor:
        if proto == "s05":
            monitor_s05(args.port, args.baud, args.seconds)
        else:
            monitor_mavlink(args.port, args.baud, args.seconds)
        return 0

    if args.demo:
        demo(args.port, args.baud, proto, args.seconds)
        return 0

    print("请指定 --probe / --monitor / --demo 之一")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
