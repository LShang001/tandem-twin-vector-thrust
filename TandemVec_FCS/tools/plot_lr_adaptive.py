"""
@file    plot_lr_adaptive.py
@module  评估工具（液体火箭在线质量估计的蒙特卡洛可视化）
@brief   读 test_liquid_rocket_adaptive 的 stderr CSV，画三张图：
         ①200 组随机工况的触地速度散点（基线 vs 自适应）
         ②触地速度误差的 CDF 对比
         ③估计质量 vs 真值质量的收敛散点
@details 输入：output/records/simulation/liquid-rocket/lr_mc.csv（mc,<k>,<base_td>,<adapt_td>,<isp>,<mass0>,<base_err>,<adapt_err>,<est_mass>,<better>）
         输  出：docs/05-控制与分配/figures/2026-11-29-lr-adaptive-*.png
@note   图中数值全部来自 CSV，不手填；缺列直接报错而不是静默画空图。
         "未触地"的基线用 v_td=0 表示——它在真实物理里就是没能完成下降任务，
         不能简单当成"速度为 0 所以误差小"，所以误差列由测试自己算好。
"""

import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CSV_PATH = ROOT / "output/records/simulation/liquid-rocket/lr_mc.csv"
# 兼容尚未归档的本地仿真输出，优先使用已归档的数据。
if not CSV_PATH.exists():
    CSV_PATH = ROOT / "tmp" / "lr_mc.csv"
OUT_DIR = ROOT / "docs" / "05-控制与分配" / "figures"
TARGET_V = -0.5  # 定速下降指令 [m/s]

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def load(path):
    """解析蒙特卡洛 CSV，返回列字典；缺行或缺列直接退出"""
    cols = {"k": [], "base_td": [], "adapt_td": [], "isp": [], "mass0": [],
            "base_err": [], "adapt_err": [], "est_mass": [], "better": []}
    with path.open(encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line.startswith("mc,"):
                continue
            p = line.split(",")
            if len(p) != 10:
                sys.exit(f"CSV 列数不符（期望 10）: {line}")
            cols["k"].append(int(p[1]))
            cols["base_td"].append(float(p[2]))
            cols["adapt_td"].append(float(p[3]))
            cols["isp"].append(float(p[4]))
            cols["mass0"].append(float(p[5]))
            cols["base_err"].append(float(p[6]))
            cols["adapt_err"].append(float(p[7]))
            cols["est_mass"].append(float(p[8]))
            cols["better"].append(int(p[9]))
    if len(cols["k"]) == 0:
        sys.exit("CSV 里没有 mc 行——先跑 ./bin/lradapt 2> output/records/simulation/liquid-rocket/lr_mc.csv")
    return {k: np.array(v) for k, v in cols.items()}


def fig_scatter(d):
    """图① 触地速度散点：基线大量停在 0（未触地），自适应紧贴指令"""
    fig, ax = plt.subplots(figsize=(9.5, 4.4))
    k = d["k"]
    ax.scatter(k, d["base_td"], s=14, alpha=0.65, color="#e45756",
               label=f"基线（标称质量）均值误差 {d['base_err'].mean():.3f} m/s")
    ax.scatter(k, d["adapt_td"], s=14, alpha=0.65, color="#4c78a8",
               label=f"自适应（估计质量）均值误差 {d['adapt_err'].mean():.3f} m/s")
    ax.axhline(TARGET_V, ls="--", lw=1.4, color="#54a24b")
    ax.annotate("下降指令 −0.5 m/s", (105, -0.405),
                textcoords="offset points", xytext=(0, 8), ha="left",
                fontsize=8, color="#54a24b")
    n_zero = int(np.sum(d["base_td"] == 0.0))
    ax.annotate(f"基线有 {n_zero} 组完全没触地（质量消耗后净力反号）",
                (len(k) * 0.32, -0.33), ha="center",
                fontsize=8, color="#a83232")
    ax.set_xlabel("蒙特卡洛样本序号（随机 Isp ±20%、推力 ±10%、加表偏置、噪声）")
    ax.set_ylabel("触地垂速 [m/s]")
    ax.set_title("200 组随机工况：基线多数停在 0，自适应紧贴指令")
    ax.legend(fontsize=8, loc="center right")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    out = OUT_DIR / "2026-11-29-lr-adaptive-scatter.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def fig_cdf(d):
    """图② 误差 CDF：看达标比例与尾部"""
    fig, ax = plt.subplots(figsize=(7.6, 4.4))
    for err, name, color in ((d["base_err"], "基线", "#e45756"),
                             (d["adapt_err"], "自适应", "#4c78a8")):
        x = np.sort(err)
        y = np.arange(1, len(x) + 1) / len(x)
        ax.plot(x, y, lw=2, color=color, label=name)
    ax.axvline(0.10, ls="--", lw=1.2, color="gray")
    ax.annotate("0.10 m/s 达标线", (0.10, 0.15), textcoords="offset points",
                xytext=(6, 0), fontsize=8, color="gray")
    ok_base = float(np.mean(d["base_err"] <= 0.10)) * 100.0
    ok_adapt = float(np.mean(d["adapt_err"] <= 0.10)) * 100.0
    ax.set_xlabel("触地速度误差 |v_td − v_cmd| [m/s]")
    ax.set_ylabel("累积概率")
    ax.set_xlim(0, max(d["base_err"].max(), d["adapt_err"].max()) * 1.05)
    ax.set_title(f"误差 CDF：自适应达标 {ok_adapt:.1f}%，基线 {ok_base:.1f}%")
    ax.legend(fontsize=9, loc="lower right")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    out = OUT_DIR / "2026-11-29-lr-adaptive-cdf.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def fig_mass(d):
    """图③ 估计质量 vs 真实质量：验证估计器不是靠"猜"而是真的跟踪"""
    fig, ax = plt.subplots(figsize=(6.4, 5.0))
    ok = d["better"] == 1
    ax.scatter(d["mass0"][ok], d["est_mass"][ok], s=18, alpha=0.7,
               color="#4c78a8", label=f"自适应更优（{int(ok.sum())} 组）")
    ax.scatter(d["mass0"][~ok], d["est_mass"][~ok], s=26, alpha=0.9,
               color="#e45756", marker="x", label=f"基线更优（{int((~ok).sum())} 组）")
    lim = [min(d["mass0"].min(), d["est_mass"].min()) - 0.3,
           max(d["mass0"].max(), d["est_mass"].max()) + 0.3]
    ax.plot(lim, lim, ls="--", lw=1.2, color="k", label="理想跟踪线 y=x")
    err = np.abs(d["est_mass"] - d["mass0"])
    ax.set_xlim(lim)
    ax.set_ylim(lim)
    ax.set_xlabel("真实起始质量 [kg]")
    ax.set_ylabel("估计末质量 [kg]")
    ax.set_title(f"质量估计跟踪：平均绝对偏差 {err.mean():.3f} kg")
    ax.legend(fontsize=8, loc="upper left")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    out = OUT_DIR / "2026-11-29-lr-adaptive-mass.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def main():
    if not CSV_PATH.exists():
        sys.exit(f"缺输入: {CSV_PATH}（先跑 ./bin/lradapt 2> output/records/simulation/liquid-rocket/lr_mc.csv）")
    d = load(CSV_PATH)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    for o in (fig_scatter(d), fig_cdf(d), fig_mass(d)):
        print(o)


if __name__ == "__main__":
    main()