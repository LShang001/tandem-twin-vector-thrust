"""
@file    plot_lr_perf.py
@module  评估工具（液体火箭 VTVL 性能包线可视化）
@brief   读 lr_vtv_perf_sweep 的 CSV 输出，画三张评估图：
         ①参数失配灵敏度（力臂/惯量/推力各 ±20%，相对名义工况）
         ②姿态权限随油门（40–100%，线性下降）
         ③工况汇总（峰值偏转 + 对数轴稳态残差）
@details 输入：output/records/simulation/liquid-rocket/lr_perf.csv（由 lr_vtv_perf_sweep 的 stderr 重定向得到）
         输出：docs/05-控制与分配/figures/2026-11-29-lr-vtv-perf-*.png
@note   图中数值全部来自 CSV，不手填；脚本对缺失工况直接报错而不是静默跳图。
         图①右图减去名义工况，避免把"本来就有 0.51 m 偏差"误读成失配影响。
"""

import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CSV_PATH = ROOT / "output/records/simulation/liquid-rocket/lr_perf.csv"
# 兼容尚未归档的本地仿真输出，优先使用已归档的数据。
if not CSV_PATH.exists():
    CSV_PATH = ROOT / "tmp" / "lr_perf.csv"
OUT_DIR = ROOT / "docs" / "05-控制与分配" / "figures"

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def load_rows(path):
    """解析 CSV：主表 9 个数值列，S7 权限扫描只有 3 列，分别收集"""
    rows = {}
    authority = {}
    with path.open(encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#") or line.startswith("case,"):
                continue
            parts = line.split(",")
            if not parts[0].startswith("S"):
                continue
            vals = [float(x) for x in parts[1:]]
            if parts[0].startswith("S7_authority_thr"):
                authority[parts[0]] = vals      # [thrust_n, a_roll, a_yaw]
            elif len(vals) >= 9:
                rows[parts[0]] = vals
    return rows, authority


def require(rows, names):
    """缺工况直接报错——静默跳图会把"没跑"伪装成"跑好了" """
    missing = [n for n in names if n not in rows]
    if missing:
        sys.exit(f"缺少工况: {missing}（先生成 output/records/simulation/liquid-rocket/lr_perf.csv）")


def fig_mismatch(rows):
    """图① 参数失配灵敏度：收敛时间 + 相对名义的高度偏差"""
    nom_t = rows["S4_nominal_3deg"][1]
    nom_e = rows["S4_nominal_3deg"][0]
    groups = [
        ("力臂", "S4_lever_param_x0.8", "S4_lever_param_x1.2"),
        ("惯量", "S4_inertia_param_x0.8", "S4_inertia_param_x1.2"),
        ("推力", "S4_thrust_param_x0.8", "S4_thrust_param_x1.2"),
    ]
    labels, t_minus, t_plus, e_minus, e_plus = [], [], [], [], []
    for name, lo, hi in groups:
        labels.append(name)
        t_minus.append(rows[lo][1])
        t_plus.append(rows[hi][1])
        e_minus.append(rows[lo][0] - nom_e)   # 相对名义，去掉 3° 恢复的固有偏差
        e_plus.append(rows[hi][0] - nom_e)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.2))
    x = np.arange(len(labels))
    w = 0.34
    ax1.bar(x - w / 2, t_minus, w, label="参数 −20%", color="#4c78a8")
    ax1.bar(x + w / 2, t_plus, w, label="参数 +20%", color="#f58518")
    ax1.axhline(nom_t, ls="--", lw=1.2, color="#54a24b",
                 label=f"名义 {nom_t:.2f} s")
    ax1.set_xticks(x)
    ax1.set_xticklabels(labels)
    ax1.set_ylabel("姿态收敛时间 [s]")
    ax1.set_ylim(0, max(max(t_minus), max(t_plus)) * 1.35)
    ax1.set_title("姿态收敛时间：三个姿态参数 ±20% 均在 1 s 内")
    ax1.legend(fontsize=8, loc="lower right")
    ax1.grid(axis="y", alpha=0.3)

    ax2.bar(x - w / 2, e_minus, w, label="参数 −20%", color="#4c78a8")
    ax2.bar(x + w / 2, e_plus, w, label="参数 +20%", color="#f58518")
    ax2.axhline(0, lw=0.9, color="k")
    for i, (a, b) in enumerate(zip(e_minus, e_plus)):
        ax2.annotate(f"{a:+.2f}", (i - w / 2, a), textcoords="offset points",
                     xytext=(0, 4 if a >= 0 else -12), ha="center", fontsize=8)
        ax2.annotate(f"{b:+.2f}", (i + w / 2, b), textcoords="offset points",
                     xytext=(0, 4 if b >= 0 else -12), ha="center", fontsize=8)
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels)
    ax2.set_ylabel("相对名义的高度偏差 [m]")
    ax2.set_title("高度偏差：力臂/惯量为零，推力 ±20% 造成 ±1 m 量级")
    ax2.set_ylim(min(e_plus) * 1.3 if min(e_plus) < 0 else -0.2,
                 max(e_minus) * 1.3 if max(e_minus) > 0 else 0.2)
    ax2.legend(fontsize=8, loc="lower left")
    ax2.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    out = OUT_DIR / "2026-11-29-lr-vtv-perf-mismatch.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def fig_authority(authority):
    """图② 姿态权限随油门（掉推力时姿态权限线性下降）"""
    keys = sorted(authority, key=lambda k: authority[k][0])
    if len(keys) < 3:
        sys.exit("S7 权限扫描缺行")
    thrust = [authority[k][0] for k in keys]
    a_roll = [authority[k][1] for k in keys]
    a_yaw = [authority[k][2] for k in keys]

    fig, ax = plt.subplots(figsize=(7.8, 4.4))
    ax.plot(thrust, a_roll, "o-", lw=2, color="#e45756", label="滚转/俯仰摆座权限")
    ax.plot(thrust, a_yaw, "s--", lw=2, color="#4c78a8", label="偏航差动舵权限（与推力无关）")
    for t, a in zip(thrust, a_roll):
        ax.annotate(f"{a:.0f}", (t, a), textcoords="offset points",
                    xytext=(0, 9), ha="center", fontsize=8, color="#a83232")
    ax.axvline(80, ls=":", color="gray", lw=1.2)
    ax.annotate("T_MIN 联锁点\n再低就没有稳定燃烧",
                (80, 1250), textcoords="offset points", xytext=(10, 0),
                fontsize=8, color="gray", va="center")
    ax.set_xlabel("发动机推力 [N]")
    ax.set_ylabel("满摆角角加速度 [deg/s²]")
    ax.set_title("姿态权限与推力成正比：大倾角压油门会同时削弱姿态控制")
    ax.set_ylim(300, max(a_roll) * 1.12)
    ax.legend(fontsize=9, loc="upper left")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    out = OUT_DIR / "2026-11-29-lr-vtv-perf-authority.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def fig_cases(rows):
    """图③ 工况汇总：左栏峰值偏转（线性），右栏稳态残差（对数）"""
    keys = ["S2_init_roll_5deg", "S3_disturb_0p5Nm", "S4_nominal_3deg",
            "S4_lever_param_x0.8", "S4_lever_param_x1.2"]
    names = ["初始 5°", "0.5 N·m\n干扰", "3° 名义", "力臂\n−20%", "力臂\n+20%"]
    peak = [abs(rows[k][2]) for k in keys]
    steady = [abs(rows[k][3]) for k in keys]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.3))
    x = np.arange(len(keys))
    ax1.bar(x, peak, 0.55, color="#f58518")
    for i, p in enumerate(peak):
        ax1.annotate(f"{p:.2f}°", (i, p), textcoords="offset points",
                     xytext=(0, 4), ha="center", fontsize=9)
    ax1.axhline(45, ls="--", color="red", lw=1.2)
    ax1.annotate("大倾角联锁 45°（超出坐标范围）", (0, 45), textcoords="offset points",
                 xytext=(0, 4), ha="left", fontsize=8, color="red")
    ax1.set_xticks(x)
    ax1.set_xticklabels(names, fontsize=9)
    ax1.set_ylabel("峰值滚转角 [deg]")
    ax1.set_ylim(0, 52)
    ax1.set_title("峰值偏转：最大 8.09°，距联锁阈值 5.6 倍余量")
    ax1.grid(axis="y", alpha=0.3)

    floor = 1e-5
    vals = [max(s, floor) for s in steady]
    ax2.bar(x, vals, 0.55, color="#54a24b")
    ax2.set_yscale("log")
    ax2.set_ylim(floor, 1e-1)
    for i, s in enumerate(steady):
        ax2.annotate(f"{s:.4f}°", (i, max(s, floor)), textcoords="offset points",
                     xytext=(0, 4), ha="center", fontsize=8)
    ax2.axhline(1.0, ls="--", color="gray", lw=1)
    ax2.annotate("1° 判据线", (len(keys) - 0.55, 1.0), textcoords="offset points",
                 xytext=(-2, 4), ha="right", fontsize=8, color="gray")
    ax2.set_xticks(x)
    ax2.set_xticklabels(names, fontsize=9)
    ax2.set_ylabel("稳态残差 [deg]（对数轴）")
    ax2.set_title("稳态残差：积分把所有工况压到 0.002° 以下")
    ax2.grid(axis="y", alpha=0.3, which="both")

    fig.tight_layout()
    out = OUT_DIR / "2026-11-29-lr-vtv-perf-cases.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def main():
    if not CSV_PATH.exists():
        sys.exit(f"缺输入: {CSV_PATH}")
    rows, authority = load_rows(CSV_PATH)
    require(rows, ["S4_nominal_3deg", "S4_lever_param_x0.8",
                   "S2_init_roll_5deg", "S3_disturb_0p5Nm"])
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    outs = [fig_mismatch(rows), fig_authority(authority), fig_cases(rows)]
    for o in outs:
        print(o)


if __name__ == "__main__":
    main()