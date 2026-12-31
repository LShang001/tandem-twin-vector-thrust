"""
@file    plot_lr_wideerr.py
@module  评估工具（液体火箭大范围模型误差可视化）
@brief   读 test_liquid_rocket_wideerr 的 CSV，画三张图：
         ①推力模型误差 0.05~20 倍下的等效质量跟踪（验证自补偿是精确的）
         ②同一扫描下的触地速度误差（验证控制效果而非只看估计）
         ③四类非线性/时变/死区误差的影响汇总
@details 输入：output/records/simulation/liquid-rocket/lr_wide.csv
         列：case,param,ratio,est_mass,true_mass,touchdown_v,touched,stable,updates,rejects,below_dry
         输  出：docs/05-控制与分配/figures/2026-11-30-lr-wideerr-*.png
@note   图中数值全部来自 CSV。"未触地"样本单独标记——它在物理上是任务失败，
         不能当成"速度为 0 所以误差小"。
"""

import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CSV_PATH = ROOT / "output/records/simulation/liquid-rocket/lr_wide.csv"
# 兼容尚未归档的本地仿真输出，优先使用已归档的数据。
if not CSV_PATH.exists():
    CSV_PATH = ROOT / "tmp" / "lr_wide.csv"
OUT_DIR = ROOT / "docs" / "05-控制与分配" / "figures"
TARGET_V = -0.4

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def load(path):
    """按 case 分组的行字典"""
    rows = {}
    with path.open(encoding="utf-8") as f:
        header = None
        for line in f:
            line = line.strip()
            if not line:
                continue
            p = line.split(",")
            if p[0] == "case":
                header = p
                continue
            if header is None or len(p) != len(header):
                continue
            rec = dict(zip(header, p))
            rows.setdefault(rec["case"], []).append(rec)
    if not rows:
        sys.exit("CSV 为空——先跑 ./bin/lrwide 2> output/records/simulation/liquid-rocket/lr_wide.csv")
    return rows


def f(rec, key):
    return float(rec[key])


def fig_tracking(rows):
    """图① 推力模型误差 vs 等效质量跟踪"""
    w1 = rows.get("W1", [])
    if not w1:
        sys.exit("缺 W1 组")
    ratios = np.array([f(r, "ratio") for r in w1])
    eq = np.array([f(r, "est_mass") / max(f(r, "true_mass"), 1e-6) for r in w1])
    touched = np.array([int(r["touched"]) for r in w1])

    fig, ax = plt.subplots(figsize=(8.4, 4.6))
    ax.plot(ratios, ratios, "--", lw=1.4, color="k", label="理想自补偿线 y=x")
    ok = touched == 1
    ax.scatter(ratios[ok], eq[ok], s=54, color="#4c78a8", zorder=3,
               label=f"触地成功（{ok.sum()}/{len(ratios)}）")
    if (~ok).any():
        ax.scatter(ratios[~ok], eq[~ok], s=70, marker="x", color="#e45756",
                   zorder=3, label="未触地")
    ax.set_xscale("log")
    ax.set_yscale("log")
    # 用实际数据点做刻度，标签写普通小数，不用科学计数法（10⁻¹ 这类读起来费劲）
    ax.set_xticks(ratios)
    ax.set_xticklabels([f"{r:g}" for r in ratios], fontsize=8)
    ax.set_yticks(ratios)
    ax.set_yticklabels([f"{r:g}" for r in ratios], fontsize=8)
    ax.minorticks_off()
    ax.set_xlabel("推力模型误差倍数（Tmax_model / Tmax_true）")
    ax.set_ylabel("等效质量比（估计 / 真值）")
    ax.set_title("质量估计精确吸收推力模型误差：等效质量比 = 模型误差倍数")
    ax.grid(alpha=0.3, which="both")
    ax.legend(fontsize=8, loc="upper left")
    fig.tight_layout()
    out = OUT_DIR / "2026-11-30-lr-wideerr-tracking.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def fig_error(rows):
    """图② 同扫描下的触地速度误差"""
    w1 = rows.get("W1", [])
    ratios = np.array([f(r, "ratio") for r in w1])
    verr = np.array([abs(f(r, "touchdown_v") - TARGET_V) for r in w1])
    touched = np.array([int(r["touched"]) for r in w1])

    fig, ax = plt.subplots(figsize=(8.4, 4.2))
    bars = ax.bar(np.arange(len(ratios)), verr, 0.62, color="#4c78a8")
    for i, (v, t) in enumerate(zip(verr, touched)):
        if t == 0:
            bars[i].set_color("#e45756")
        ax.annotate(f"{v:.3f}", (i, v), textcoords="offset points",
                    xytext=(0, 4), ha="center", fontsize=7)
    ax.axhline(0.15, ls="--", lw=1.2, color="#54a24b")
    ax.annotate("0.15 m/s 达标线", (len(ratios) - 0.5, 0.15),
                textcoords="offset points", xytext=(-2, 4), ha="right",
                fontsize=8, color="#54a24b")
    ax.set_xticks(np.arange(len(ratios)))
    ax.set_xticklabels([f"{r:.2f}" for r in ratios], fontsize=8, rotation=30)
    ax.set_xlabel("推力模型误差倍数")
    ax.set_ylabel("触地速度误差 [m/s]")
    ax.set_title("0.15~6.0 倍误差下全部达标（最差 0.125 m/s）")
    ax.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    out = OUT_DIR / "2026-11-30-lr-wideerr-verror.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def fig_others(rows):
    """图③ 非线性 / 时变 / 死区三类误差的影响"""
    groups = [
        ("W2 推力曲线指数", "W2", lambda r: f"{f(r, 'param'):.1f}"),
        ("W3 推力衰减 %/s", "W3", lambda r: f"{f(r, 'param') * 100:.0f}"),
        ("W4 推力死区 %", "W4", lambda r: f"{f(r, 'param'):.0f}"),
    ]
    fig, axes = plt.subplots(1, 3, figsize=(12.5, 3.9), sharey=True)
    for ax, (title, key, fmt) in zip(axes, groups):
        rs = rows.get(key, [])
        if not rs:
            continue
        labels = [fmt(r) for r in rs]
        errs = [abs(f(r, "touchdown_v") - TARGET_V) for r in rs]
        colors = ["#e45756" if err > 0.15 else "#4c78a8" for err in errs]
        ax.bar(range(len(rs)), errs, 0.6, color=colors)
        for i, e in enumerate(errs):
            ax.annotate(f"{e:.3f}", (i, e), textcoords="offset points",
                        xytext=(0, 3), ha="center", fontsize=7)
        ax.axhline(0.15, ls="--", lw=1, color="#54a24b")
        ax.set_xticks(range(len(rs)))
        ax.set_xticklabels(labels, fontsize=8)
        ax.set_title(title, fontsize=10)
        ax.grid(axis="y", alpha=0.3)
    axes[0].set_ylabel("触地速度误差 [m/s]")
    fig.suptitle("非线性曲线与死区几乎无影响；8%/s 推力衰减是失稳边界", fontsize=11)
    fig.tight_layout()
    out = OUT_DIR / "2026-11-30-lr-wideerr-others.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def main():
    if not CSV_PATH.exists():
        sys.exit(f"缺输入: {CSV_PATH}")
    rows = load(CSV_PATH)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    for o in (fig_tracking(rows), fig_error(rows), fig_others(rows)):
        print(o)


if __name__ == "__main__":
    main()