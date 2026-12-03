#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""@file    run_robustness.py
@module  测试/宿主机（跟踪律鲁棒性对照）
@brief   模型失配 + 传感器噪声/延迟下，最优 PD 与 MPC 的跟踪性能对照
@details 控制器始终用标称模型，plant 真值按档注入偏差（质量、推力、加速度噪声、
         陀螺零偏、传感器延迟），构成真实失配。目的：判定 SIL 理想条件下 MPC 的
         大幅领先在工程扰动下还剩多少，避免用无扰动数据支持上机结论。
         每档跑 figure8，对参考轨迹算 RMS/最大/沉降。
@frame   NED，误差三维欧氏模
@units   m、s；mass_scale/thrust_scale 无量纲；noise m/s²；delay s；bias deg/s
@ref     skill control-plant-mismatch-sweep（失配对照纪律：真值与标称两套参数）
@note    plant 参数未标定，结果只用于 PD 与 MPC 的相对比较，不外推实飞性能。

用法（TandemVec_FCS 目录）：
    py -3.12 test_host/fw_sil/run_robustness.py --bin <fw_sil_guidance.exe>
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

# 扰动档：质量缩放、推力缩放、加速度噪声 m/s²、传感器延迟 s、陀螺零偏 deg/s
# ★ 必须分离变量：传感器扰动（噪声/延迟/零偏）不影响静平衡，可公平比较跟踪律；
#   质量/推力失配会破坏悬停力平衡——GUIDED 高度是开环推力换算、且
#   BFS_GUIDED_THRUST_ADAPT / BFS_GUIDED_ACCEL_TRIM 默认未定义，失配直接掉高。
#   两类混在一起测会让"掉高"掩盖"跟踪精度"，无法归因（第一版即栽在此）。
DISTURB = [
    ("clean",  1.00, 1.00, 0.0, 0.00, 0.0),
    # 标定后残余量级：陀螺零偏 0.1 deg/s、加速度计噪声 0.1 m/s²、延迟 10 ms
    ("sensor", 1.00, 1.00, 0.1, 0.01, 0.1),
    ("sag",    1.15, 0.92, 0.0, 0.00, 0.0),   # 只扰力平衡：看开环换算的下沉量
]

# 加速度噪声扫描：真实旋翼/发动机振动下原始 RMS 可达数 m/s²，
# 白噪声是最坏情况（比窄带振动更难滤），因此作为保守上限使用。
NOISE_SWEEP = [
    ("n10", 1.00, 1.00, 1.0, 0.0, 0.0),
    ("n20", 1.00, 1.00, 2.0, 0.0, 0.0),
    ("n40", 1.00, 1.00, 4.0, 0.0, 0.0),
    # 决定性组合：真实振动噪声 + 推力失配同时存在（真实工况）
    ("n40sag", 1.15, 0.92, 4.0, 0.0, 0.0),
    # 边界探测：更严苛振动，找补偿失效阈值
    ("n80", 1.00, 1.00, 8.0, 0.0, 0.0),
    ("n80sag", 1.15, 0.92, 8.0, 0.0, 0.0),
]

# k̂ 精度扫描：不同「推力/质量」组合对应不同真值 k=thrust_scale/mass_scale。
# 判据是估计值能否收敛到真值，而不只是"轨迹看起来更好"。
K_SWEEP = [
    ("k10", 1.00, 1.00, 0.0, 0.0, 0.0),   # k_true=1.00 无失配
    ("k08", 1.15, 0.92, 0.0, 0.0, 0.0),   # k_true=0.80 电池加重 + 推力偏小
    ("k08t", 1.00, 0.80, 0.0, 0.0, 0.0),  # k_true=0.80 纯推力偏差（质量/惯量不变）
    ("k06", 1.50, 0.90, 0.0, 0.0, 0.0),   # k_true=0.60 限幅下沿
    ("k12", 0.83, 1.00, 0.0, 0.0, 0.0),   # k_true=1.20 电池减重
    ("k15", 0.67, 1.00, 0.0, 0.0, 0.0),   # k_true=1.49 大幅减重
]
# 跟踪律：最优 PD 增益 vs MPC
TRACKERS = [
    ("pd_opt", 4.0, 2.5, "pd"),
    ("mpc",    0.0, 0.0, "mpc"),
]


def load(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def run_case(bin_path, tag, dist, trk, outdir, obs_noise=0.0, obs_delay=0.0,
             vert_qa=0.0, vib_hz=0.0, vscale=0.3, prefc=-1.0):
    _, mass, thrust, noise, delay, bias = dist
    name, kp, kd, tracker = trk
    wp, st = minsnap_planner.figure8_waypoints()
    tf = float(np.sum(st))
    csv_path = os.path.join(outdir, f"rob_{tag}_{name}.csv")
    klog_path = os.path.join(outdir, f"k_{tag}_{name}.csv")
    alog_path = os.path.join(outdir, f"a_{tag}_{name}.csv")
    sil = subprocess.Popen(
        [bin_path, "7001", "7002", f"{mass}", f"{thrust}", f"{noise}",
         f"{delay}", f"{bias}", "0", "auto", str(tf + 12),
         f"{obs_noise}", f"{obs_delay}", klog_path, alog_path, f"{vert_qa}",
         f"{vib_hz}", f"{vscale}", f"{prefc}"],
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
    if not os.path.isfile(csv_path):
        raise RuntimeError(f"{tag}/{name} 无 CSV 输出")
    tr = load(csv_path)
    t = tr["t_rel"]
    r = np.column_stack([tr["r_up"], tr["r_e"], tr["r_n"]])
    ref = np.column_stack([tr["rref_up"], tr["rref_e"], tr["rref_n"]])
    err = np.linalg.norm(r - ref, axis=1)
    act = t <= tf
    rms = float(np.sqrt(np.mean(err[act] ** 2)))
    mx = float(np.max(err[act]))
    settle = float(np.mean(err[t > tf + 3])) if (t > tf + 3).any() else float("nan")
    alt_end = float(tr["r_up"][-1])   # 末高度：区分"跟踪误差"与"掉高"
    # k̂ 精度：末段 20% 的估计均值对真值（判"估计器是否真的估准"，而非只是巧合有效）
    k_est_end = k_true = float("nan")
    if os.path.isfile(klog_path):
        with open(klog_path, newline="", encoding="utf-8") as fh:
            kl = list(csv.DictReader(fh))
        if kl:
            kk = np.array([float(r["k_est"]) for r in kl])
            kt = np.array([float(r["k_true"]) for r in kl])
            n = max(1, len(kk) // 5)
            k_est_end = float(np.mean(kk[-n:]))
            k_true = float(kt[-1])
    return tr["t_rel"], err, tf, rms, mx, settle, alt_end, (k_est_end, k_true)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--only", default=None,
                    help="只跑指定扰动档（逗号分隔，如 sag），用于替换验证")
    ap.add_argument("--trackers", default=None,
                    help="只跑指定跟踪律（逗号分隔，如 pd_opt），用于归因")
    ap.add_argument("--obs-noise", type=float, default=0.0,
                    help="导航高度观测噪声 σ(m)，0=真值直通；垂速按 0.3 倍折算")
    ap.add_argument("--obs-delay", type=float, default=0.0,
                    help="导航观测滞后(s)")
    ap.add_argument("--noise-sweep", action="store_true",
                    help="改用加速度噪声扫描档（1/2/4 m/s²），验证大振动噪声下补偿是否被带偏")
    ap.add_argument("--k-sweep", action="store_true",
                    help="改用 k̂ 精度扫描档，验证估计值能否收敛到真值")
    ap.add_argument("--vert-qa", type=float, default=0.0,
                    help="垂直轴加速度过程噪声 q_a（扫参用，0=用固件默认）")
    ap.add_argument("--prefc", type=float, default=-1.0,
                    help="比力观测预处理截止频率Hz（-1=默认3Hz，0=旁路）")
    ap.add_argument("--vscale", type=float, default=0.3,
                    help="垂速观测噪声/位置噪声比例（0.3保守，0.1近似RTK）")
    ap.add_argument("--vib-hz", type=float, default=0.0,
                    help="窄带振动基频 Hz（转频+2次谐波，真实谱）；0=宽带白噪声")
    ap.add_argument("--outdir", default=os.path.join(HERE, "..", "..", "tmp", "modesweep"))
    a = ap.parse_args()
    if a.noise_sweep:
        DISTURB[:] = NOISE_SWEEP
    if a.k_sweep:
        DISTURB[:] = K_SWEEP
    if a.only:
        keep = set(a.only.split(","))
        DISTURB[:] = [d for d in DISTURB if d[0] in keep]
    if a.trackers:
        keep_t = set(a.trackers.split(","))
        TRACKERS[:] = [t for t in TRACKERS if t[0] in keep_t]
    outdir = os.path.abspath(a.outdir)
    os.makedirs(outdir, exist_ok=True)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    rows, curves = [], {}
    for dist in DISTURB:
        tag = dist[0]
        for trk in TRACKERS:
            t, err, tf, rms, mx, settle, alt_end, kstat = run_case(
                a.bin, tag, dist, trk, outdir, a.obs_noise, a.obs_delay,
                a.vert_qa, a.vib_hz, a.vscale, a.prefc)
            curves[(tag, trk[0])] = (t, err, tf)
            k_est, k_true = kstat
            rows.append((tag, trk[0], f"{rms:.3f}", f"{mx:.3f}", f"{settle:.3f}",
                         f"{alt_end:.2f}", f"{k_est:.4f}", f"{k_true:.4f}"))
            kmsg = (f" k̂={k_est:.4f}/{k_true:.4f}" if not np.isnan(k_est) else "")
            print(f"[run] {tag:6s} {trk[0]:7s} RMS={rms:.3f} max={mx:.3f} "
                  f"沉降={settle:.3f} 末高度={alt_end:.2f}{kmsg}")

    print("\n=== 扰动档 × 跟踪律（figure8，对参考轨迹）===")
    print(f"{'扰动档':8s} {'跟踪律':8s} {'RMS(m)':>8s} {'最大(m)':>8s} "
          f"{'沉降(m)':>8s} {'末高度m':>8s} {'k̂':>8s} {'k真值':>8s}")
    for r_ in rows:
        print(f"{r_[0]:8s} {r_[1]:8s} {r_[2]:>8s} {r_[3]:>8s} {r_[4]:>8s} "
              f"{r_[5]:>8s} {r_[6]:>8s} {r_[7]:>8s}")
    print("\n=== MPC 相对最优 PD 的 RMS 改善 ===")
    for tag, *_ in DISTURB:
        pd_l = [r_[2] for r_ in rows if r_[0] == tag and r_[1] == "pd_opt"]
        mp_l = [r_[2] for r_ in rows if r_[0] == tag and r_[1] == "mpc"]
        if not pd_l or not mp_l:
            continue
        pd, mp = float(pd_l[0]), float(mp_l[0])
        gain = (pd - mp) / pd * 100.0
        print(f"{tag:8s} PD={pd:.3f}  MPC={mp:.3f}  改善 {gain:+.1f}%")

    with open(os.path.join(outdir, "robustness_summary.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["扰动档", "跟踪律", "RMS_m", "最大_m", "沉降_m", "末高度_m", "k_est", "k_true"])
        w.writerows(rows)

    fig, axes = plt.subplots(1, len(DISTURB), figsize=(5.0 * len(DISTURB), 4.6),
                             sharey=True, squeeze=False)
    axes = axes[0]
    for ax, (tag, *_rest) in zip(axes, DISTURB):
        for name, color in (("pd_opt", "tab:red"), ("mpc", "tab:blue")):
            if (tag, name) not in curves:
                continue
            t, err, tf = curves[(tag, name)]
            ax.plot(t, err, lw=1.2, color=color, label=name)
        ax.set_title(f"扰动档 {tag}")
        ax.set_xlabel("t (s)")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    axes[0].set_ylabel("跟踪误差 (m)")
    fig.suptitle("最优 PD 与 MPC 在模型失配 + 噪声延迟下的跟踪误差")
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "fig_robustness.png"), dpi=130)
    plt.close(fig)
    print(f"\n[out] 图与汇总 -> {outdir}（fig_robustness.png / robustness_summary.csv）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
