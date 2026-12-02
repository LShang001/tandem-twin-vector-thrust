#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""@file    run_tracker_opt.py
@module  测试/宿主机（跟踪律参数优化与 MPC 对照）
@brief   figure8 轨迹下扫 kp/kd 增益 + 线性 MPC，对轨迹参考算 RMS/沉降并对照
@details 逐配置并发跑 fw_sil_guidance + guidance_bridge（--planner minsnap），
         增益组用前馈+PD，MPC 组用 --tracker mpc。隔离固件内环滞后下的外环跟踪律
         差异。plant 参数未标定，不外推实飞。
@frame   NED，误差三维欧氏模
@units   m、s

用法（TandemVec_FCS 目录）：
    py -3.12 test_host/fw_sil/run_tracker_opt.py --bin <fw_sil_guidance.exe>
"""
import argparse
import csv
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import minsnap_planner  # noqa: E402

# (名称, kp, kd, tracker)
CONFIGS = [
    ("pd_1.2_0.9", 1.2, 0.9, "pd"),
    ("pd_2.0_1.4", 2.0, 1.4, "pd"),
    ("pd_3.0_2.0", 3.0, 2.0, "pd"),
    ("pd_4.0_2.5", 4.0, 2.5, "pd"),
    ("mpc",        0.0, 0.0, "mpc"),
]


def load(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def run_case(bin_path, name, kp, kd, tracker, outdir):
    wp, st = minsnap_planner.figure8_waypoints()
    tf = float(np.sum(st))
    csv_path = os.path.join(outdir, f"opt_{name}.csv")
    sil = subprocess.Popen([bin_path, "7001", "7002", "1", "1", "0", "0", "0", "0",
                            "auto", str(tf + 12)],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2.0)
    cmd = [sys.executable, os.path.join(HERE, "guidance_bridge.py"),
           "--rx-port", "7002", "--tx-port", "7001",
           "--planner", "minsnap", "--path", "figure8",
           "--kp", str(kp), "--kd", str(kd), "--tracker", tracker,
           "--duration", str(tf + 8), "--out", csv_path]
    try:
        subprocess.run(cmd, capture_output=True, text=True, timeout=tf + 40)
    finally:
        sil.terminate()
        try:
            sil.wait(timeout=5)
        except subprocess.TimeoutExpired:
            sil.kill()
    tr = load(csv_path)
    t = tr["t_rel"]
    r = np.column_stack([tr["r_up"], tr["r_e"], tr["r_n"]])
    ref = np.column_stack([tr["rref_up"], tr["rref_e"], tr["rref_n"]])
    err = np.linalg.norm(r - ref, axis=1)
    act = t <= tf
    rms = float(np.sqrt(np.mean(err[act] ** 2)))
    mx = float(np.max(err[act]))
    settle = float(np.mean(err[t > tf + 3])) if (t > tf + 3).any() else float("nan")
    return tr, err, tf, rms, mx, settle


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--outdir", default=os.path.join(HERE, "..", "..", "tmp", "modesweep"))
    a = ap.parse_args()
    outdir = os.path.abspath(a.outdir)
    os.makedirs(outdir, exist_ok=True)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    results, curves = [], {}
    for name, kp, kd, tracker in CONFIGS:
        tr, err, tf, rms, mx, settle = run_case(a.bin, name, kp, kd, tracker, outdir)
        curves[name] = (tr["t_rel"], err, tf)
        results.append((name, tracker, rms, mx, settle))
        print(f"[run] {name:12s} {tracker:4s} RMS={rms:.3f} max={mx:.3f} 沉降={settle:.3f}")

    print("\n=== figure8 跟踪律对照（对参考，活动段）===")
    print(f"{'配置':12s} {'跟踪律':6s} {'RMS(m)':>8s} {'最大(m)':>8s} {'沉降(m)':>8s}")
    for name, tracker, rms, mx, settle in results:
        print(f"{name:12s} {tracker:6s} {rms:8.3f} {mx:8.3f} {settle:8.3f}")
    with open(os.path.join(outdir, "tracker_opt_summary.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["配置", "跟踪律", "RMS_m", "最大_m", "沉降_m"])
        w.writerows(results)

    fig, ax = plt.subplots(figsize=(11, 5.5))
    colors = {"pd_1.2_0.9": "tab:gray", "pd_2.0_1.4": "tab:orange",
              "pd_3.0_2.0": "tab:green", "pd_4.0_2.5": "tab:red", "mpc": "tab:blue"}
    for name, kp, kd, tracker in CONFIGS:
        t, err, tf = curves[name]
        ax.plot(t, err, lw=1.2, color=colors[name], label=name)
    ax.set_title("figure8 跟踪误差：增益优化 + MPC 对照（真实固件 GUIDED 环）")
    ax.set_xlabel("t (s)"); ax.set_ylabel("跟踪误差 (m)")
    ax.grid(alpha=0.3); ax.legend(fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "fig_tracker_opt.png"), dpi=130)
    plt.close(fig)
    print(f"\n[out] 图与汇总 -> {outdir}（fig_tracker_opt.png / tracker_opt_summary.csv）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
