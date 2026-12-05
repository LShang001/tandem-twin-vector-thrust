#!/usr/bin/env python3
"""
@file    sim_closedloop.py
@brief   离线闭环验证：用 fw_sil 同款 plant + 简化 PD 模拟飞控，验证闭环能收敛
@module  tools/hil/sim-closedloop

**这不是实机验证**。这里的"飞控"是简化 PD，不是固件控制律，目的是回答
「plant + 协议 + 控制回路这套接线在数学上能不能闭环」，上板前先排除接线错误。

判据：
  1. 定高从 0 收敛到目标高度（稳态误差 < 5%）
  2. 无发散、无 NaN
  3. 摆角与电机全程在物理限幅内

用法：
    py -3.12 tools/hil/sim_closedloop.py
    py -3.12 tools/hil/sim_closedloop.py --target 2.0 --seconds 20
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from hil_proto import StatusFrame  # noqa: E402
from hil_runner import FwSilPlant  # noqa: E402


def run(target_m: float, seconds: float, dt: float, kp: float, kd: float,
        verbose: bool = True) -> dict:
    plant = FwSilPlant()
    hover = plant.hover_pct()

    # 状态：plant 只导出位置与比力/角速度，速度用位置差分估计（dt 固定）
    prev_d = None
    vz = 0.0
    st = StatusFrame(mot_front_pct=0.0, mot_rear_pct=0.0)
    nan_hit = False
    vane_max = 0.0
    mot_min, mot_max = 1e9, -1e9
    trace = []

    steps = int(seconds / dt)
    for i in range(steps):
        # ★ st.height_m 已经是「向上为正」的高度（= -pos_d），不要再取负。
        #   取错一次就变成正反馈：油门大→alt 更负→误差更大→油门更大。
        alt = st.height_m
        if prev_d is not None:
            vz = (alt - prev_d) / dt
        prev_d = alt

        err = target_m - alt
        cmd = hover + kp * err - kd * vz
        cmd = max(0.0, min(100.0, cmd))

        st = StatusFrame(
            tvc_front_deg=0.0,
            tvc_rear_deg=0.0,
            mot_front_pct=cmd,
            mot_rear_pct=cmd,
            height_m=st.height_m,
        )
        gyro, accel = plant.step(st, dt)
        plant.dll.hil_plant_read(plant.out)
        o = plant.out
        # 用 plant 真值更新高度（飞控回传的 height 在本验证里直接用 plant 位置，
        # 因为这里没有 EKF；真实 HIL 走的是固件 estimated_height）
        st.height_m = -o[11]
        vane_max = max(vane_max, abs(st.tvc_front_deg), abs(st.tvc_rear_deg))
        mot_min, mot_max = min(mot_min, cmd), max(mot_max, cmd)
        if any(not math.isfinite(v) for v in (o[0], o[1], o[2], o[9], o[10], o[11])):
            nan_hit = True
            break
        if i % int(1.0 / dt) == 0:
            trace.append((i * dt, alt, vz, cmd))

    final_alt = -plant.out[11]
    err_pct = abs(final_alt - target_m) / target_m * 100 if target_m > 1e-6 else 0.0

    if verbose:
        print(f"\n{'t(s)':>6} {'alt(m)':>8} {'vz(m/s)':>9} {'mot%':>7}")
        for t, a, v, c in trace[::max(1, len(trace) // 10)]:
            print(f"{t:6.1f} {a:8.3f} {v:9.3f} {c:7.1f}")
        print(f"\n终值: alt={final_alt:.3f} m（目标 {target_m}），误差 {err_pct:.1f}%")
        print(f"摆角峰值 {vane_max:.2f}°，油门范围 [{mot_min:.1f}, {mot_max:.1f}]%")

    ok = (not nan_hit) and err_pct < 5.0 and vane_max <= 15.01
    return {"ok": ok, "final_alt": final_alt, "err_pct": err_pct,
            "nan": nan_hit, "vane_max": vane_max, "hover": hover}


def main(argv):
    ap = argparse.ArgumentParser(description="HIL plant 离线闭环验证（非实机）")
    ap.add_argument("--target", type=float, default=1.0, help="目标高度 m")
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--dt", type=float, default=0.005)
    ap.add_argument("--kp", type=float, default=8.0, help="高度比例增益（%m）")
    ap.add_argument("--kd", type=float, default=12.0, help="高度微分增益（%·s/m）")
    args = ap.parse_args(argv)

    print(f"离线闭环：plant=fw_sil 同款，目标 {args.target} m，{args.seconds}s，"
          f"dt={args.dt}，kp={args.kp} kd={args.kd}")
    r = run(args.target, args.seconds, args.dt, args.kp, args.kd)
    print()
    if r["nan"]:
        print("[FAIL] 出现非有限值，闭环数值发散")
    elif r["vane_max"] > 15.0:
        print(f"[FAIL] 摆角 {r['vane_max']:.2f}° 超限幅 ±15°")
    elif r["err_pct"] >= 5.0:
        print(f"[FAIL] 稳态误差 {r['err_pct']:.1f}% ≥ 5%")
    else:
        print(f"[PASS] 闭环收敛：稳态误差 {r['err_pct']:.1f}%，无发散，摆角未超限")
    return 0 if r["ok"] else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
