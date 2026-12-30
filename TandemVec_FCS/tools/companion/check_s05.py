#!/usr/bin/env python3
"""@file check_s05.py
@module 测试/Serial5 对端一致性
@brief 在宿主串口中重放飞控固件，按需对接机载端原始 Python 模块，绝不开真实串口。
@details 真实 UART4 PVT/EOE、Serial1 CRSF、Serial5 原始字节、Serial8 DBG 分路输入。
@frame 位置 NEU，指令 UEN，天线 FRD @units m、m/s、m/s²、ms @ref VER-014
"""

import argparse
import binascii
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
import itertools

from tools.hil.hil_proto import build_up_crsf, crc8_dvb_s2


def packet(mid, payload):
    raw = struct.pack("<BBH", 1, mid, len(payload)) + payload
    a = b = 0
    for x in raw:
        a = (a + x) & 255
        b = (b + a) & 255
    return b"\xb5\x62" + raw + bytes([a, b])


def gnss(tow, fixed=True):
    """合成 10 Hz 静止航迹。椭球高和海拔刻意不同，检出高程基准混淆。"""
    p = bytearray(92)
    struct.pack_into("<IH6B", p, 0, tow, 2026, 12, 30, 2, 0, 0, 7)
    struct.pack_into(
        "<4B4i2I",
        p,
        20,
        3,
        0x83 if fixed else 0x01,
        0xE0,
        18,
        1129000001,
        282000003,
        51000,
        42000,
        12,
        24,
    )
    struct.pack_into("<I", p, 68, 40)
    struct.pack_into("<H", p, 76, 110)
    return packet(7, p) + packet(0x61, struct.pack("<I", tow))


class Board:
    def __init__(self, binary):
        self.p = subprocess.Popen(
            [str(binary.resolve()), "s05"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
        )
        self.step = 0
        self.rc = [1500, 1500, 1000, 1500] + [1000] * 12

    def tick(self, serial5=b"", dbg=b"", fixed=True, rc=True, throttle_code=None):
        p = self.p
        uart4 = (
            gnss(40000 + self.step * 10, fixed)
            if self.step % 10 == 0 and fixed is not None
            else b""
        )
        radio = build_up_crsf(self.rc)[4:-2] if rc else b""
        if throttle_code is not None:
            # 宿主端点夹具只替换 CH3 的 11 位原码并重算 CRC。生产接收机仍按完整 CRSF 串口帧解码。
            assert rc and 0 <= throttle_code < 2048
            bits = int.from_bytes(radio[3:-1], "little")
            bits = (bits & ~(2047 << 22)) | (throttle_code << 22)
            body = radio[:3] + bits.to_bytes(22, "little")
            radio = body + bytes([crc8_dvb_s2(body[2:])])
        parts = (radio, uart4, serial5, dbg)
        p.stdin.write(struct.pack("<4H", *map(len, parts)) + b"".join(parts))
        p.stdin.flush()
        n, m, *self.meta = struct.unpack("<12I", p.stdout.read(48))
        self.motors = struct.unpack("<2I4f", p.stdout.read(24))
        assert n <= 8192 and m <= 8192
        raw = p.stdout.read(n)
        self.debug = p.stdout.read(m).decode("utf8", errors="ignore")
        self.step += 1
        return raw

    def console(self, line):
        self.tick(dbg=line.encode() + b"\n")
        s = self.debug
        for _ in range(3):
            self.tick()
            s += self.debug
        return s

    def close(self):
        self.p.stdin.close()
        if self.p.wait(timeout=10):
            raise RuntimeError("宿主桥异常退出")
        self.p.stdout.close()


def unpack(data):
    """与固件定义分开的 struct 格式和 CRC 检查，不能仅按包长计数。"""
    assert len(data) in (98, 194) and data[0] == 0xAA and data[97] == 0x55, (
        len(data),
        data[:4],
    )
    fields = struct.unpack("<18f3d", data[1:97])
    assert fields[0] in (0.0, 1.0) and fields[1] in (0.0, 1.0)
    assert abs(fields[18] - 112.9000001) < 1e-4 and abs(fields[19] - 28.2000003) < 1e-4
    assert abs(fields[20] - 50.67) < 0.003, fields[18:]
    if len(data) == 98:
        return fields, None
    nav = data[98:]
    assert nav[:4] == b"\xd3\x91\x01\x5a" and binascii.crc_hqx(
        nav[:94], 0xFFFF
    ) == int.from_bytes(nav[94:], "little")
    g = struct.unpack("<IIBB2d16f", nav[4:-2])
    assert abs(fields[2] * 1000 - g[0]) < 0.02
    assert g[3] < 32 and g[3] & 8 and tuple(g[13:16]) == tuple(fields[9:12])
    if g[3] & 1:
        assert abs(g[4] - 28.2000003) < 1e-9 and abs(g[5] - 112.9000001) < 1e-9
        assert (
            abs(g[6] - 51) < 1e-4
            and abs(g[10] - 0.012) < 1e-6
            and abs(g[11] - 0.024) < 1e-6
        )
        assert abs(g[12] - 0.04) < 1e-6
    assert all(abs(v - e) < 1e-6 for v, e in zip(g[16:19], (0.01, 0.0, -0.33)))
    return fields, g


def command(*values, head=0xAA):
    return struct.pack("<B3fB", head, *values, 0x55)


def pump(b, count, **kw):
    return [unpack(b.tick(**kw)) for _ in range(count)]


def echo_check(b):
    original = b.meta[4], b.meta[6]
    for value in ((0.125, -0.25, 0.375), (0.0, 0.0, 0.0)):
        packet = command(*value, head=0xAB)
        for chunk in (packet[:3], packet[3:9], packet[9:]):
            b.tick(chunk)
        frames = pump(b, 23)
        assert any(nav and nav[19:] == value for _, nav in frames), "0xAB echo"
        assert (b.meta[4], b.meta[6]) == original
    print("PASS 0xAB split echo, cleared without refreshing guidance")


def assert_wire(b):
    frames = pump(b, 120)
    nav = [g for _, g in frames if g]
    assert len(nav) == 12 and all(g[2:4] == (6, 9) for g in nav)
    assert all(second[1] - first[1] == 100 for first, second in itertools.pairwise(nav))
    assert b.meta[0] == 2 and b.meta[7:] == [1, 1, 1], b.meta
    print("PASS 100 Hz states, 10 Hz fresh PVT/EOE, CRC, precise origins, lever")
    echo_check(b)
    denied = command(0.125, -0.25, 0.375)
    b.tick(denied)
    assert b.meta[4] == 0
    b.rc[4] = 1900
    pump(b, 10)
    b.rc[6] = 1900
    b.rc[2] = 1500
    stable = pump(b, 30)
    assert stable[-1][0][:2] == (1.0, 0.0) and b.meta[1:4] == [1, 1, 0]
    b.tick(denied)
    assert b.meta[4] == 0
    b.rc[5] = 1900
    # 只有明确送出新请求后才接收首帧。CH6 拉高本拍到达的旧指令无权接管。
    b.tick(denied)
    assert b.meta[4] == 0
    requested = pump(b, 19)
    assert any(g and g[3] == 27 for _, g in requested) and b.meta[1] == 1
    bad = b.meta[5]
    for raw in [
        command(float("nan"), 0.0, 0.0),
        command(0.0, 10.0, 0.0),
        command(0.0, 0.0, -10.0),
        denied[:-1] + b"!",
    ]:
        b.tick(raw)
    assert b.meta[4:6] == [0, bad + 4]
    b.tick(denied[:7])
    b.tick(denied[7:])
    active = pump(b, 13)
    assert b.meta[1:5] == [3, 1, 0, 1] and any(g and g[3] == 31 for _, g in active), (
        b.meta
    )
    assert active[-1][0][15:18] == (0.125, -0.25, 0.375)
    last = b.meta[6]
    for _ in range(42):
        b.tick(command(0.01, 0.02, 0.03, head=0xAB))
    assert b.meta[6] == last and b.meta[1] == 1
    b.tick(denied)
    assert b.meta[4] == 1 and b.meta[3] == 0
    print(
        "PASS request before ACK, UEN, delayed first frame, 500 ms fallback, no held-switch reentry"
    )
    for fault in (
        "switch",
        "CH10",
        "tilt override",
        "lost fix",
        "UART backlog",
        "stale GNSS",
        "link loss",
    ):
        b.rc[5] = b.rc[7] = b.rc[9] = 1000
        pump(b, 24)
        b.rc[5] = 1900
        assert any(g and g[3] == 27 for _, g in pump(b, 19)), (fault, b.meta)
        b.tick(denied)
        pump(b, 3)
        assert b.meta[1] == 3, (fault, b.meta)
        if fault == "switch":
            b.rc[5] = 1000
        elif fault == "CH10":
            b.rc[9] = 1900
        elif fault == "tilt override":
            b.rc[7] = 1900
        elif fault == "lost fix":
            pump(b, 15, fixed=False)
        elif fault == "UART backlog":
            b.tick(denied * 6)
        elif fault == "stale GNSS":
            pump(b, 39, fixed=None)
        else:
            pump(b, 36, rc=False)
        pump(b, 3)
        assert b.meta[1] != 3 and b.meta[3] == 0, (fault, b.meta)
        print("PASS release", fault, "mode", b.meta[1])


class Wire:
    """串口替身，供原版 Python 帧阅读器、握手和策略使用。只访问内存。"""

    def __init__(self):
        self.incoming = bytearray()
        self.outgoing = b""

    @property
    def in_waiting(self):
        return len(self.incoming)

    def read(self, n):
        data = self.incoming[:n]
        del self.incoming[:n]
        return bytes(data)

    def write(self, data):
        assert len(data) == 14 and not self.outgoing
        self.outgoing = bytes(data)
        return len(data)


def peer_check(b, peer):
    from types import SimpleNamespace
    from unittest.mock import patch

    sys.path.insert(0, str(peer.resolve()))
    import mobile
    import nav_link
    import rl_landing as rl
    from check_link import echo
    from platform_state import Platform

    port = Wire()
    reader = nav_link.FrameReader(port, 98)
    tx = mobile.GuidanceTx()
    policy = rl.GuidanceCore()
    clock = SimpleNamespace(monotonic=lambda: tick / 100.0)
    # 合成平台和几何只用于内存中的正反例，绝不替换对端标定文件。
    platform = {
        "version": 1,
        "basis": "ANT1->ANT2",
        "fru_m": [0.0, 0.0, 0.0],
        "baseline_m": 0.67,
    }
    matched = Platform(dict(platform, air_frd_m=[0.01, 0.0, -0.33]))
    incompatible = Platform(dict(platform, air_frd_m=[0.02, 0.07, -0.04]))
    pairs = nav_link.Pairer()
    acknowledged = sent = paired = predicted = mismatch = accepted = revoked = 0
    last = None
    # 由仿真时钟驱动通信状态机。此项不测量真实计算时延。
    with patch.object(mobile, "time", clock), patch.object(nav_link, "time", clock):
        for tick in range(340):
            if tick == 32:
                b.rc[4] = 1900
            if tick == 52:
                b.rc[6] = 1900
                b.rc[2] = 1500
            if tick == 116:
                b.rc[5] = 1900
            if tick == 307:
                b.rc[5] = 1000
            before = b.meta[4]
            raw = b.tick(port.outgoing)
            if port.outgoing:
                if tick == 307:
                    # 飞手撤销与上一拍在途命令同时抵达。只允许拒绝这最后一条。
                    assert b.meta[4] == before and b.meta[1] != 3
                    revoked += 1
                else:
                    assert b.meta[4] == before + 1 and b.meta[1] == 3, (tick, b.meta)
                    accepted += 1
            port.outgoing = b""
            port.incoming.extend(raw)
            f = reader.read()
            assert f and not reader.bad and b.meta[3] == 0
            g = reader.nav
            if not g:
                continue
            assert echo(g) == (0.0, 0.0, 0.0)
            t = clock.monotonic()
            if g is not last:
                last = g
                car = {
                    "tow": g["tow"],
                    "week": 2400,
                    "lat": g["lat"],
                    "lon": g["lon"],
                    "alt": g["alt"],
                    "q": 4,
                    "ve": 0.0,
                    "vn": 0.0,
                    "vu": 0.0,
                    "vok": True,
                    "hok": True,
                    "hfix": "L1_INT",
                    "baseline": 0.67,
                    "hs": 0.2,
                    "hdg": 0.0,
                    "pitch": 0.0,
                    "ha": 0.01,
                    "va": 0.02,
                    "age_ms": 0,
                    "rx": t,
                }
                pair = pairs.take(
                    reader, SimpleNamespace(history=lambda row=car: [row])
                )
                assert pair
                paired += 1
                try:
                    incompatible.update(*pair)
                except ValueError as exc:
                    assert "antenna configuration changed" in str(exc), exc
                    mismatch += 1
                try:
                    matched.update(*pair)
                except ValueError as exc:
                    assert "warming up" in str(exc), exc
                if g["flags"] & 4:
                    acknowledged += 1
            if matched.anchor is None:
                continue
            air, ref = matched.at(f, t)
            predicted += 1
            out = policy.step(air.__getitem__, t, ref)
            tx.step(f, g, out["cmd"], True, t, port)
            if port.outgoing:
                sent += 1
                assert port.outgoing == command(*out["cmd"])
        assert (
            tx.writes == sent == accepted + revoked
            and accepted == b.meta[4]
            and revoked == 1
        )
        assert sent > 140 and acknowledged > 10 and tx.phase == "ready", (
            sent,
            tx.phase,
            b.meta,
        )
        assert (
            not reader.bad
            and reader.states == 340
            and predicted > 200
            and paired == mismatch >= 32
        )
        print(
            "PASS original peer: states",
            reader.states,
            "nav",
            reader.packets,
            "paired",
            paired,
            "calibration rejects",
            mismatch,
            "platform predictions",
            predicted,
            "policy obs",
            policy.pol.n_obs,
            "sent",
            sent,
            "accepted",
            accepted,
            "revoked",
            revoked,
            "acknowledged epochs",
            acknowledged,
            "bad",
            reader.bad,
        )


def esc_travel(b):
    """只在宿主的虚拟引脚试验，独立反算两路实际占空比，验证 RC 和电调量程没有混用。"""

    def sample(label, expected, armed, code=None):
        for _ in range(25):
            b.tick(throttle_code=code)
        assert b.meta[2] == armed, (label, b.meta)
        pulses = []
        for motor in range(2):
            duty, raw, pct = b.motors[motor::2]
            # @formula 脉宽 = 占空计数 × 10⁶ / (333 × 65535)，允许不足一个计数的向下取整。
            # @ref CTL-003 §2，端口 PA2/PA3 在主循环使用 333 Hz、16 位。
            us = duty * 1e6 / (333 * 65535)
            assert abs(us - raw) < 0.05 and abs(raw - (900 + 13 * pct if armed else 800)) < 0.002, (
                label,
                b.motors,
            )
            assert abs(raw - expected) < 0.003, (label, expected, b.motors)
            pulses.append(round(raw, 2))
        print("PASS ESC", label, "OUT3/4 us", pulses)

    b.rc[2] = 988
    sample("locked", 800, False)
    b.rc[4] = 1900
    # 切至手动 TVC，去掉姿态控制器对静止传感器噪声产生的真实微小差速。
    b.rc[7] = 1900
    sample("idle", 900, True)
    # CRSF_to_US = floor(code × 5/8) + 880。保留真实整数取整，并覆盖低/高端外侧钳位。
    for code, us in [
        (172, 900),
        (173, 900),
        (583, 1225),
        (992, 1550),
        (1402, 1875),
        (1811, 2198.73046875),
        (1812, 2200),
        (1900, 2200),
    ]:
        sample(f"CRSF={code}", us, True, code)
    b.rc[2] = 2012
    sample("normal encoder", 2198.73046875, True)
    # 按生产解码器的整数映射穷举标准范围，并多取一个可到精确上限的码点。
    worst = 0.0
    seen = set()
    for code in range(172, 1813):
        for _ in range(2):
            b.tick(throttle_code=code)
        ch3 = max(988, min(2012, code * 5 // 8 + 880))
        target = 900 + (ch3 - 988) * 1300 / 1024
        seen.add(ch3)
        assert b.meta[2] == 1
        for motor in range(2):
            duty, raw, pct = b.motors[motor::2]
            assert abs(raw - target) < 0.002 and abs(raw - (900 + 13 * pct)) < 0.002, (
                code,
                b.motors,
            )
            worst = max(worst, abs(duty * 1e6 / (333 * 65535) - target))
    assert worst < 0.05 and len(seen) == 1025, (worst, len(seen))
    print(
        "PASS 1641 CRSF codes, 1025 throttle values, peak PWM quantization error (us)",
        worst,
    )
    b.rc[4] = 1000
    sample("locked high stick", 800, False)


def selection(b):
    """不经过模式选择也必须启动 S05。原命令不得静默切换或当作有效值。"""
    before = pump(b, 12)[-1][0][18:]
    # 水平静止时，原点到天线的水平距离应为 1 cm，与航向无关。弧度转角度的 float 常数会引入分米误差。
    dn = (before[1] - 28.2000003) * 110820.0
    de = (before[0] - 112.9000001) * 98170.0
    assert abs((dn * dn + de * de) ** 0.5 - 0.01) < 0.002, (before, dn, de)
    b.console("DBG")
    b.console("onboard private")
    assert b.meta[0] == 2, b.meta
    b.rc[2] = 1550
    for _ in range(7):
        b.tick()
    b.console("onboard mavlink")
    assert b.meta[0] == 2
    for i in [2, 4, 5, 7]:
        b.rc[i] = 1050
    for _ in range(45):
        b.tick()
    b.console("onboard mavlink")
    assert b.meta[0] == 1, b.meta
    mav = b"".join(b.tick() for _ in range(10))
    assert mav[:1] == bytes([0xFD]), mav[:6]
    b.console("onboard private")
    assert b.meta[0] == 1
    b.console("onboard s05")
    b.console("exit")
    assert b.meta[0] == 2 and b.meta[4] == 0
    after = pump(b, 35)[-1][0][18:]
    assert before == after, (before, after)
    print(
        "PASS default S05, retired command refused, throttle gate, MAVLink roundtrip, IMU origin",
        before,
    )


def main():
    if not __debug__:
        raise SystemExit("此测试不能以 -O 跳过断言")
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("binary", type=Path)
    cli.add_argument(
        "--peer", type=Path, help="已核对的机载 Python 工程副本，含匹配的策略文件"
    )
    args = cli.parse_args()
    for test in [esc_travel, selection, assert_wire] + (
        [peer_check] if args.peer else []
    ):
        b = Board(args.binary)
        try:
            for _ in range(600):
                b.tick()
            assert b.meta[0] == 2, b.meta
            if test == peer_check:
                peer_check(b, args.peer)
            else:
                test(b)
        finally:
            b.close()


if __name__ == "__main__":
    main()
