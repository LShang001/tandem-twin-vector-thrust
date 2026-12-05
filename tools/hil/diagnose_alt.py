#!/usr/bin/env python3
"""
@file    diagnose_alt.py
@brief   诊断 HIL 闭环下 estimated_height 不跟随 plant 的原因
@module  tools/hil/diagnose-alt

判据链条：
  estimated_height 恒 0 → 可能 (a) EKF 位置通道没积分、(b) GNSS 被质量门限拒、
  (c) 飞控不在定高模式、(d) plant 位置没喂回去。

做法：先跑一段 HIL 闭环让飞控进稳态，再切回 DBG 读 vars dump，
直接从飞控内部判据下结论，不靠猜。

用法：
    py -3.12 tools/hil/diagnose_alt.py --port COM13 --seconds 6
"""

from __future__ import annotations

import argparse
import re
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import hil_proto  # noqa: E402
from hil_runner import (FwSilPlant, HilRunner, RC_MID,  # noqa: E402
                        default_channels)

# 关心的变量（与 ano_vars.cpp 注册名一致）
KEY_VARS = [
    "mode", "unlocked", "height", "est_alt", "vel_z",
    "gnss_fix", "gnss_sv", "gnss_hacc", "gnss_ok", "gnss_used",
    "gnss_rej", "gnss_reason", "ekf_init", "ekf_conv",
    "ekf_pos_n", "ekf_pos_e", "ekf_pos_d", "ekf_vel_n", "ekf_vel_e", "ekf_vel_d",
]


def run_closedloop(port: str, baud: int, seconds: float) -> None:
    """跑一段闭环，让飞控进入稳态。"""
    r = HilRunner(port, baud)
    if not r.open():
        raise SystemExit("进 HIL 失败")
    plant = FwSilPlant()
    channels = default_channels(True, RC_MID, 2000)
    dt = 0.005
    t0 = time.time()
    last_rc = 0.0
    gyro, accel = (0.0, 0.0, 0.0), (0.0, 0.0, -plant.g)
    prev = [None, None, None]
    prev_gnss_t = None
    last_gnss = 0.0
    frames = 0
    while time.time() - t0 < seconds:
        now = time.time()
        rc = channels if (now - last_rc) >= 0.02 else None
        if rc is not None:
            last_rc = now
        st = r.step(gyro, accel, rc)
        if st is not None:
            frames += 1
            gyro, accel = plant.step(st, dt)
            if (now - last_gnss) >= 0.1:
                last_gnss = now
                from hil_runner import ned_to_lla
                o = plant.out
                lat, lon, alt = ned_to_lla(o[9], o[10], o[11], (28.2, 112.9, 50.0))
                # GNSS 速度按真实采样间隔差分，不能拿 plant 步长 dt（会把噪声放大 20 倍）
                gdt = (now - prev_gnss_t) if prev_gnss_t is not None else 0.0
                if gdt > 0.001 and prev[0] is not None:
                    vn = (o[9] - prev[0]) / gdt
                    ve = (o[10] - prev[1]) / gdt
                    vd = (o[11] - prev[2]) / gdt
                else:
                    vn = ve = vd = 0.0
                prev = [o[9], o[10], o[11]]
                prev_gnss_t = now
                r.ser.write(hil_proto.build_up_gnss(lat, lon, alt, (vn, ve, vd),
                                                   acc=(0.5, 1.0, 0.1), fix=3, num_sv=16))
    print(f"  闭环 {frames} 帧状态，plant pos_d={plant.out[11]:.3f} m")
    r.close()


def read_vars(port: str, baud: int) -> dict[str, str]:
    """切回 DBG 读 vars dump。"""
    import serial
    s = serial.Serial()
    s.port = port
    s.baudrate = baud
    s.timeout = 0.2
    s.dsrdtr = False
    s.rtscts = False
    s.open()
    # 等板子静默（HIL 刚退出，可能有残留）
    t0 = time.time()
    while time.time() - t0 < 1.5:
        if not s.read(4096):
            break
        time.sleep(0.01)
    s.reset_input_buffer()
    # 进 DBG（必须裸 LF）
    s.write(b"DBG\n")
    time.sleep(0.6)
    ack = s.read(4096)
    if b"Debug mode ON" not in ack:
        print(f"  [WARN] 未进 DBG：{ack[-120:]!r}")
    s.write(b"vars dump\n")
    time.sleep(1.0)
    buf = s.read(65536)
    # 分片未完就继续读
    for _ in range(6):
        more = s.read(65536)
        if not more:
            break
        buf += more
    s.close()
    txt = buf.decode("utf-8", "replace")
    out = {}
    for m in re.finditer(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(-?[\d.eE+-]+|true|false)", txt, re.M):
        out[m.group(1)] = m.group(2)
    return out


def main(argv):
    ap = argparse.ArgumentParser(description="诊断 HIL 下高度不跟随")
    ap.add_argument("--port", default="COM13")
    ap.add_argument("--baud", type=int, default=4000000)
    ap.add_argument("--seconds", type=float, default=6.0)
    args = ap.parse_args(argv)

    print(f"1) 跑闭环 {args.seconds}s（{args.port} @ {args.baud}）")
    run_closedloop(args.port, args.baud, args.seconds)

    print("\n2) 切回 DBG 读 vars dump")
    v = read_vars(args.port, args.baud)
    if not v:
        print("  [FAIL] 没读到任何变量")
        return 1
    print(f"  读到 {len(v)} 个变量")

    print("\n3) 关键量")
    found = 0
    for k in KEY_VARS:
        if k in v:
            print(f"   {k:<14} = {v[k]}")
            found += 1
    if found == 0:
        print("   [WARN] KEY_VARS 一个都没命中，实际可用名举例：")
        for k in list(v.keys())[:20]:
            print(f"     {k} = {v[k]}")

    print("\n4) 判读")
    def num(k):
        try:
            return float(v.get(k, "nan"))
        except ValueError:
            return float("nan")

    mode = v.get("mode", "?")
    unlocked = v.get("unlocked", "?")
    height = num("height")
    ekf_pd = num("ekf_pos_d")
    print(f"   mode={mode} unlocked={unlocked} height={height} ekf_pos_d={ekf_pd}")
    if ekf_pd == 0.0 and height == 0.0:
        print("   → EKF 位置通道恒 0：可能是无有效 GNSS 解，EKF 只做姿态不积分位置")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
