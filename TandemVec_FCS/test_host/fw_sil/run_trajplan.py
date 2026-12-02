#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""@file    run_trajplan.py
@module  测试/宿主机（高级轨迹规划联仿验收）
@brief   minimum-snap 动态轨迹跟踪对照：前馈+PD vs 纯PD无前馈，真实固件 GUIDED 环
@details 逐案例并发跑 fw_sil_guidance（auto）+ guidance_bridge（--planner minsnap），
         对轨迹参考 rref 算 RMS/最大跟踪误差（活动段 t_rel≤tf），绘实际 vs 参考轨迹与
         误差曲线。前馈贡献由 figure8 有/无前馈对照隔离。plant 参数未标定，不外推实飞。
@frame   NED（up/east/north），误差取三维欧氏模
@units   m、s

用法（TandemVec_FCS 目录）：
    py -3.12 test_host/fw_sil/run_trajplan.py --bin <fw_sil_guidance.exe> [--outdir tmp/modesweep]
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

# (案例名, 航路, 是否关闭前馈)
CASES = [
    ("circle_ff",    "circle",  False),
    ("figure8_ff",   "figure8", False),
    ("square_ff",    "square",  False),
    ("figure8_noff", "figure8", True),   # 基线：纯 PD 无前馈
]


def load(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def run_case(bin_path, name, path, no_ff, outdir):
    wp, st = minsnap_planner.PATHS[path]()
    tf = float(np.sum(st))
    csv_path = os.path.join(outdir, f"traj_{name}.csv")
    sil_dur = tf + 12.0
    bridge_dur = tf + 8.0
    sil = subprocess.Popen([bin_path, "7001", "7002", "1", "1", "0", "0", "0", "0",
                            "auto", str(sil_dur)],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2.0)
    cmd = [sys.executable, os.path.join(HERE, "guidance_bridge.py"),
           "--rx-port", "7002", "--tx-port", "7001",
           "--planner", "minsnap", "--path", path,
           "--duration", str(bridge_dur), "--out", csv_path]
    if no_ff:
        cmd.append("--no-ff")
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=bridge_dur + 30)
    finally:
        sil.terminate()
        try:
            sil.wait(timeout=5)
        except subprocess.TimeoutExpired:
            sil.kill()
    if not os.path.isfile(csv_path):
        raise RuntimeError(f"{name} 无 CSV\n{r.stdout[-500:]}\n{r.stderr[-500:]}")
    return load(csv_path), tf


def metrics(tr, tf):
    t = tr["t_rel"]
    r = np.column_stack([tr["r_up"], tr["r_e"], tr["r_n"]])
    ref = np.column_stack([tr["rref_up"], tr["rref_e"], tr["rref_n"]])
    err = np.linalg.norm(r - ref, axis=1)
    act = t <= tf
    rms = float(np.sqrt(np.mean(err[act] ** 2))) if act.any() else float("nan")
    mx = float(np.max(err[act])) if act.any() else float("nan")
    settle = float(np.mean(err[t > tf + 3.0])) if (t > tf + 3.0).any() else float("nan")
    return rms, mx, settle, err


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

    results = []
    traces = {}
    for name, path, no_ff in CASES:
        tr, tf = run_case(a.bin, name, path, no_ff, outdir)
        rms, mx, settle, err = metrics(tr, tf)
        traces[name] = (tr, tf, err)
        results.append((name, path, "纯PD" if no_ff else "前馈+PD", rms, mx, settle))
        print(f"[run] {name:14s} {path:8s} {'纯PD' if no_ff else '前馈+PD':6s} "
              f"RMS={rms:.3f} max={mx:.3f} 沉降={settle:.3f}")

    print("\n=== 动态轨迹跟踪对照（对轨迹参考 rref，活动段）===")
    print(f"{'案例':14s} {'航路':8s} {'跟踪律':8s} {'RMS(m)':>8s} {'最大(m)':>8s} {'沉降(m)':>8s}")
    for name, path, law, rms, mx, settle in results:
        print(f"{name:14s} {path:8s} {law:8s} {rms:8.3f} {mx:8.3f} {settle:8.3f}")
    with open(os.path.join(outdir, "trajplan_summary.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["案例", "航路", "跟踪律", "RMS_m", "最大_m", "沉降_m"])
        w.writerows(results)

    # 图 1：各航路实际 vs 参考水平轨迹
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.8))
    for ax, (name, path, _) in zip(axes, CASES[:3]):
        tr, tf, err = traces[name]
        ax.plot(tr["rref_e"], tr["rref_n"], "r--", lw=1.0, label="参考轨迹")
        ax.plot(tr["r_e"], tr["r_n"], lw=1.4, label="实际（前馈+PD）")
        ax.set_title(f"{path}（RMS={results[[c[0] for c in CASES].index(name)][3]:.3f} m）")
        ax.set_xlabel("东向 (m)"); ax.set_ylabel("北向 (m)")
        ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.legend(fontsize=8)
    fig.suptitle("minimum-snap 动态轨迹跟踪（真实固件 GUIDED 环）")
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "fig_trajplan_track.png"), dpi=130)
    plt.close(fig)

    # 图 2：前馈贡献对照（figure8 有/无前馈误差曲线）
    fig, ax = plt.subplots(figsize=(10, 5))
    for name, label, color in [("figure8_ff", "前馈+PD（高级）", "tab:blue"),
                               ("figure8_noff", "纯PD无前馈（基线）", "tab:red")]:
        tr, tf, err = traces[name]
        ax.plot(tr["t_rel"], err, lw=1.3, color=color, label=label)
    ax.axvline(traces["figure8_ff"][1], color="gray", ls=":", lw=1)
    ax.set_title("figure8 跟踪误差对照：加速度前馈的作用")
    ax.set_xlabel("t (s)"); ax.set_ylabel("跟踪误差 (m)")
    ax.grid(alpha=0.3); ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "fig_trajplan_ff.png"), dpi=130)
    plt.close(fig)

    print(f"\n[out] 图与汇总 -> {outdir}")
    print("  fig_trajplan_track.png  fig_trajplan_ff.png  trajplan_summary.csv")
    return 0


if __name__ == "__main__":
    sys.exit(main())
