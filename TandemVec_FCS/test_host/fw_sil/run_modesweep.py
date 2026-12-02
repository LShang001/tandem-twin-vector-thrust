#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""@file    run_modesweep.py
@module  测试/宿主机
@brief   飞行模式 × 控制指令 × 轨迹扫描驱动：跑 fw_sil_modesweep 全场景、落 CSV、绘图、汇总
@details 真实固件 runGNCExecutive() 闭环；覆盖 手动姿态/角速率、定高悬停/阶梯、
         定点阶跃/方形航路；GUIDED 轨迹由 guidance_bridge 联仿产出 guided.csv 后一并绘制。
         plant 参数为未标定仿真值，不外推实飞性能。手动模式油门直通不控高，高度/位置
         漂移属设计行为，汇总只判姿态峰值与解锁。
@frame   NED（北/东/地），CSV 高度取 Up+
@units   m、m/s、deg、s

用法（TandemVec_FCS 目录）：
    py -3.12 test_host/fw_sil/run_modesweep.py [--bin <exe>] [--outdir <dir>]
"""
import argparse
import csv
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))

# 场景 -> (时长 s, 关注量, 说明)
SCENARIOS = {
    "hover":       (30.0, "alt",  "定高 10 m 悬停（基线）"),
    "alt_ladder":  (36.0, "alt",  "定高阶梯 5→10→15→10 m"),
    "manual_att":  (40.0, "att",  "手动姿态 roll/pitch/yaw 阶跃"),
    "manual_rate": (25.0, "att",  "手动角速率 roll 阶跃"),
    "pos_step":    (35.0, "pos",  "定点北向阶跃 +5 m"),
    "pos_square":  (40.0, "pos",  "定点方形航路 5 m 边"),
}


def load_trace(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise RuntimeError(f"轨迹为空: {path}")
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def run_scenario(bin_path, name, dur, outdir):
    csv_path = os.path.join(outdir, f"{name}.csv")
    r = subprocess.run([bin_path, name, str(dur), csv_path],
                       capture_output=True, text=True, timeout=120)
    summary = ""
    for line in r.stdout.splitlines():
        if line.startswith("[modesweep-summary]"):
            summary = line
    if r.returncode != 0:
        raise RuntimeError(f"{name} 退出码 {r.returncode}\n{r.stdout[-800:]}\n{r.stderr[-800:]}")
    return load_trace(csv_path), summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", default=None, help="fw_sil_modesweep 可执行文件")
    ap.add_argument("--outdir", default=os.path.join(ROOT, "tmp", "modesweep"))
    args = ap.parse_args()
    os.makedirs(args.outdir, exist_ok=True)

    bin_path = args.bin
    if not bin_path:
        cand = os.path.join(os.environ.get("BIN_DIR", ""), "fw_sil_modesweep.exe")
        bin_path = cand if os.path.isfile(cand) else None
    if not bin_path or not os.path.isfile(bin_path):
        print("[ERR] 需要 --bin 指向已构建的 fw_sil_modesweep（先跑 build_modesweep.sh）", file=sys.stderr)
        return 2

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    traces, summaries = {}, []
    for name, (dur, focus, desc) in SCENARIOS.items():
        tr, summ = run_scenario(bin_path, name, dur, args.outdir)
        traces[name] = tr
        summaries.append((name, desc, summ))
        print(f"[run] {name:12s} {desc}")

    # ---- 汇总表 ----
    print("\n=== 模式扫描汇总 ===")
    print(f"{'场景':12s} {'末高度m':>8s} {'末北向m':>8s} {'末东向m':>8s} "
          f"{'roll峰°':>8s} {'pitch峰°':>8s} {'末模式':>6s} {'解锁':>4s}")
    rows = []
    for name, (dur, focus, desc) in SCENARIOS.items():
        tr = traces[name]
        alt_end, n_end, e_end = tr["alt"][-1], tr["north"][-1], tr["east"][-1]
        roll_pk = np.max(np.abs(tr["roll_deg"]))
        pitch_pk = np.max(np.abs(tr["pitch_deg"]))
        mode_end, arm_end = int(tr["mode"][-1]), int(tr["arm"][-1])
        print(f"{name:12s} {alt_end:8.3f} {n_end:8.3f} {e_end:8.3f} "
              f"{roll_pk:8.2f} {pitch_pk:8.2f} {mode_end:6d} {arm_end:4d}")
        rows.append([name, desc, f"{alt_end:.3f}", f"{n_end:.3f}", f"{e_end:.3f}",
                     f"{roll_pk:.2f}", f"{pitch_pk:.2f}", str(mode_end), str(arm_end)])
    with open(os.path.join(args.outdir, "summary.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["场景", "说明", "末高度m", "末北向m", "末东向m", "roll峰deg", "pitch峰deg", "末模式", "解锁"])
        w.writerows(rows)

    # ---- 图 1：定高类高度响应 ----
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    for ax, name in zip(axes.flat, ["hover", "alt_ladder", "pos_step", "pos_square"]):
        tr = traces[name]
        ax.plot(tr["t"], tr["alt"], lw=1.4, label="实际高度")
        ax.plot(tr["t"], tr["target_alt"], "--", lw=1.0, label="目标高度")
        ax.set_title(SCENARIOS[name][2])
        ax.set_xlabel("t (s)"); ax.set_ylabel("高度 (m)")
        ax.grid(alpha=0.3); ax.legend(fontsize=8)
    fig.suptitle("定高 / 定点模式高度响应（真实固件闭环）")
    fig.tight_layout()
    fig.savefig(os.path.join(args.outdir, "fig_altitude.png"), dpi=130)
    plt.close(fig)

    # ---- 图 2：定点水平轨迹（阶跃用北向-时间，方形用二维航路）----
    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    tr = traces["pos_step"]
    axes[0].plot(tr["t"], tr["north"], lw=1.4, label="实际北向")
    axes[0].plot(tr["t"], tr["target_n"], "r--", lw=1.0, label="目标北向")
    axes[0].set_title(SCENARIOS["pos_step"][2])
    axes[0].set_xlabel("t (s)"); axes[0].set_ylabel("北向 (m)")
    axes[0].grid(alpha=0.3); axes[0].legend(fontsize=8)
    tr = traces["pos_square"]
    axes[1].plot(tr["east"], tr["north"], lw=1.4)
    axes[1].plot(tr["target_e"], tr["target_n"], "r--", lw=1.0, label="目标航路")
    axes[1].plot(tr["east"][0], tr["north"][0], "go", ms=6, label="起点")
    axes[1].plot(tr["east"][-1], tr["north"][-1], "rs", ms=6, label="终点")
    axes[1].set_title(SCENARIOS["pos_square"][2])
    axes[1].set_xlabel("东向 (m)"); axes[1].set_ylabel("北向 (m)")
    axes[1].set_aspect("equal"); axes[1].grid(alpha=0.3); axes[1].legend(fontsize=8)
    fig.suptitle("定点模式水平轨迹（NED，真实固件闭环）")
    fig.tight_layout()
    fig.savefig(os.path.join(args.outdir, "fig_position.png"), dpi=130)
    plt.close(fig)

    # ---- 图 3：手动模式姿态响应 ----
    fig, axes = plt.subplots(2, 1, figsize=(12, 8))
    for ax, name in zip(axes, ["manual_att", "manual_rate"]):
        tr = traces[name]
        ax.plot(tr["t"], tr["roll_deg"], lw=1.2, label="roll")
        ax.plot(tr["t"], tr["pitch_deg"], lw=1.2, label="pitch")
        ax.plot(tr["t"], tr["yaw_deg"], lw=1.2, label="yaw")
        ax.set_title(SCENARIOS[name][2])
        ax.set_xlabel("t (s)"); ax.set_ylabel("姿态 (deg)")
        ax.grid(alpha=0.3); ax.legend(fontsize=8)
    fig.suptitle("手动模式姿态响应（姿态 / 角速率）")
    fig.tight_layout()
    fig.savefig(os.path.join(args.outdir, "fig_attitude.png"), dpi=130)
    plt.close(fig)

    # ---- 图 4：GUIDED 外部制导轨迹（若 guided.csv 存在，由 guidance_bridge 联仿产出）----
    guided_csv = os.path.join(args.outdir, "guided.csv")
    if os.path.isfile(guided_csv):
        g = load_trace(guided_csv)
        fig, axes = plt.subplots(1, 2, figsize=(12, 5))
        axes[0].plot(g["r_e"], g["r_n"], lw=1.4, label="实际轨迹")
        axes[0].plot(g["rref_e"], g["rref_n"], "r--", lw=1.0, label="制导目标")
        axes[0].plot(g["r_e"][0], g["r_n"][0], "go", ms=6, label="起点")
        axes[0].plot(g["r_e"][-1], g["r_n"][-1], "rs", ms=6, label="终点")
        axes[0].set_title("GUIDED 水平轨迹（PD 制导 → 固件 GUIDED 环）")
        axes[0].set_xlabel("东向 (m)"); axes[0].set_ylabel("北向 (m)")
        axes[0].set_aspect("equal"); axes[0].grid(alpha=0.3); axes[0].legend(fontsize=8)
        axes[1].plot(g["t_rel"], g["r_up"], lw=1.4, label="实际高度")
        axes[1].plot(g["t_rel"], g["rref_up"], "r--", lw=1.0, label="目标高度")
        axes[1].set_title("GUIDED 高度保持")
        axes[1].set_xlabel("t (s)"); axes[1].set_ylabel("高度 (m)")
        axes[1].grid(alpha=0.3); axes[1].legend(fontsize=8)
        fig.suptitle("GUIDED 模式轨迹（真实固件闭环，外部指令经 UDP）")
        fig.tight_layout()
        fig.savefig(os.path.join(args.outdir, "fig_guided.png"), dpi=130)
        plt.close(fig)
        err = float(np.sqrt((g["r_up"][-1]-g["rref_up"][-1])**2 +
                            (g["r_e"][-1]-g["rref_e"][-1])**2 +
                            (g["r_n"][-1]-g["rref_n"][-1])**2))
        print(f"[guided] 末端位置误差 {err:.4f} m（目标 up={g['rref_up'][-1]:.1f} "
              f"e={g['rref_e'][-1]:.1f} n={g['rref_n'][-1]:.1f}）")

    print(f"\n[out] 轨迹 CSV / 汇总 / 图 已写入 {args.outdir}")
    print("  fig_altitude.png  fig_position.png  fig_attitude.png  fig_guided.png  summary.csv")
    return 0


if __name__ == "__main__":
    sys.exit(main())
