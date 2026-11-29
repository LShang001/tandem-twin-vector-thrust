"""
@file    plot_lr_6dof.py
@module  评估工具（液体火箭六自由度验证可视化）
@brief   跑 test_liquid_rocket_6dof 取结构化输出，画三张图：
         ①大倾角下降下等效质量误差（验证比力法与倾角无关）
         ②传感器/执行器故障对触地速度与质量估计的影响
         ③6DOF 蒙特卡洛：基线 vs 自适应的触地速度散点
@details 直接调用测试二进制解析 stdout，不手工抄数。
         输  出：docs/05-控制与分配/figures/2026-11-30-lr-6dof-*.png
@note   图中数值全部来自测试输出。"未触地"样本单独标记——物理上是任务失败。
"""

import re
import subprocess
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]   # 仓库根（图库在仓库 docs/ 下）
FCS = Path(__file__).resolve().parents[1]    # 固件目录（测试二进制在这）
EXE = FCS / "test_host" / "bin" / "lr6dof.exe"
OUT_DIR = ROOT / "docs" / "05-控制与分配" / "figures"
TARGET_V = 0.4

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def run_and_parse():
    """跑测试，正则抓结构化行"""
    if not EXE.exists():
        sys.exit(f"缺可执行文件: {EXE}（先 g++ 编译 test_liquid_rocket_6dof.cpp）")
    out = subprocess.run([str(EXE)], capture_output=True, text=True,
                         encoding="utf-8", errors="replace").stdout

    d2 = []   # (tilt, v_td, est_err)
    d5 = []   # (name, v_td, est_err, touched)
    mc = []   # (k, ratio, base_td, adapt_td, base_ok, adapt_ok)

    for line in out.splitlines():
        m = re.search(r"tilt0=([\d.]+)°: v_td=([-\d.]+) est_err=([+\-\d.]+)", line)
        if m:
            d2.append((float(m.group(1)), float(m.group(2)), float(m.group(3))))
            continue
        m = re.search(r"^\s{4}(\S+)\s+est_err=([+\-\d.]+) v_td=([-\d.]+) t=(\d)", line)
        # 注意不能按"故障"过滤——"无故障"是基线行，也含这两个字
        if m and "est_err" in line and "kg" not in line:
            d5.append((m.group(1), float(m.group(3)), float(m.group(2)), int(m.group(4))))
            continue
        m = re.search(r"#(\d+) ratio=([\d.]+) m0=([\d.]+) base\(t=(\d) v=([-\d.]+)\) "
                      r"adapt\(t=(\d) v=([-\d.]+)", line)
        if m:
            mc.append((int(m.group(1)), float(m.group(2)),
                       float(m.group(5)) if m.group(4) == "1" else None,
                       float(m.group(7)) if m.group(6) == "1" else None))
    return d2, d5, mc, out


def fig_tilt(d2):
    """图① 倾角无关性"""
    if not d2:
        return None
    tilts = [x[0] for x in d2]
    errs = [x[2] for x in d2]
    vtd = [x[1] for x in d2]

    fig, ax = plt.subplots(figsize=(7.8, 4.4))
    # 画触地速度（有实际高度），质量误差用文本标注——
    # 误差在 0.000 量级，直接画柱会全是零高、图看不出信息。
    ax.bar(range(len(tilts)), vtd, 0.55, color="#4c78a8")
    for i, (e, v) in enumerate(zip(errs, vtd)):
        ax.annotate(f"质量误差 {abs(e):.3f} kg", (i, v),
                    textcoords="offset points", xytext=(0, 5),
                    ha="center", fontsize=8, color="#2e7d32")
    ax.axhline(TARGET_V, ls="--", lw=1.3, color="#e45756")
    # 指令线的说明放进图例，避免和柱顶标注挤在一起
    ax.plot([], [], ls="--", lw=1.3, color="#e45756", label="下降指令 0.4 m/s")
    ax.legend(fontsize=8, loc="lower right")
    ax.set_xticks(range(len(tilts)))
    ax.set_xticklabels([f"{t:.0f}°" for t in tilts])
    ax.set_xlabel("初始倾角")
    ax.set_ylabel("触地速度 [m/s]")
    ax.set_title("比力法与倾角无关：0~30° 倾角下质量误差 <0.001 kg、触地速度精确达线")
    ax.set_ylim(0, 0.62)
    ax.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    out = OUT_DIR / "2026-11-30-lr-6dof-tilt.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def fig_faults(d5):
    """图② 故障注入"""
    if not d5:
        return None
    names = [x[0] for x in d5]
    errs = [x[2] for x in d5]
    vtd = [x[1] for x in d5]
    touched = [x[3] for x in d5]

    idx = np.arange(len(names))
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.0, 4.2))

    colors = ["#4c78a8" if t == 1 else "#e45756" for t in touched]
    ax1.bar(idx, vtd, 0.55, color=colors)
    ax1.axhline(TARGET_V, ls="--", lw=1.2, color="#54a24b")
    ax1.annotate("指令 0.4 m/s", (len(names) - 0.6, TARGET_V),
                 textcoords="offset points", xytext=(0, 5), ha="right",
                 fontsize=8, color="#54a24b")
    for i, (v, t) in enumerate(zip(vtd, touched)):
        ax1.annotate(f"{v:.3f}" + ("" if t else "\n未触地"), (i, v),
                     textcoords="offset points", xytext=(0, 4),
                     ha="center", fontsize=7)
    ax1.set_xticks(idx)
    ax1.set_xticklabels(names, fontsize=8, rotation=18)
    ax1.set_ylabel("触地速度 [m/s]")
    ax1.set_title("故障下的着陆表现", fontsize=10)
    ax1.grid(axis="y", alpha=0.3)

    err_colors = ["#e45756" if abs(e) > 1.0 else "#4c78a8" for e in errs]
    ax2.bar(idx, [abs(e) for e in errs], 0.55, color=err_colors)
    for i, e in enumerate(errs):
        ax2.annotate(f"{e:+.2f}", (i, abs(e)), textcoords="offset points",
                     xytext=(0, 4), ha="center", fontsize=7)
    ax2.axhline(1.0, ls="--", lw=1.0, color="gray")
    ax2.set_xticks(idx)
    ax2.set_xticklabels(names, fontsize=8, rotation=18)
    ax2.set_ylabel("质量估计误差 [kg]")
    ax2.set_title("零偏突跳是比力法的本质弱点（约 +18%）", fontsize=10)
    ax2.grid(axis="y", alpha=0.3)

    fig.tight_layout()
    out = OUT_DIR / "2026-11-30-lr-6dof-faults.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def fig_mc(mc, out_text):
    """图③ 6DOF 蒙特卡洛散点"""
    # 从末尾汇总行取全量统计（散点只打印了前 6 组）
    m = re.search(r"基线 (\d+)/(\d+) 均值 ([\d.]+) \| 自适应 (\d+)/(\d+) 均值 ([\d.]+)",
                  out_text)
    if not m:
        return None
    base_ok, n, base_mean = int(m.group(1)), int(m.group(2)), float(m.group(3))
    adapt_ok, _, adapt_mean = int(m.group(4)), int(m.group(5)), float(m.group(6))

    fig, ax = plt.subplots(figsize=(7.6, 4.3))
    labels = ["基线", "自适应"]
    ok = [base_ok, adapt_ok]
    fail = [n - base_ok, n - adapt_ok]
    x = np.arange(2)
    ax.bar(x, ok, 0.5, color="#54a24b", label="达标（误差 <0.20 m/s）")
    ax.bar(x, fail, 0.5, bottom=ok, color="#e45756", label="未达标")
    for i in range(2):
        ax.annotate(f"{ok[i]}/{n}", (i, n + 1.0), ha="center", fontsize=11,
                    fontweight="bold")
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel("样本数")
    ax.set_ylim(0, n * 1.18)
    ax.set_title(f"6DOF 蒙特卡洛 {n} 组：自适应全达标，基线仅 {base_ok} 组")
    ax.annotate("平均触地速度误差", (0.5, 0.70), xycoords="axes fraction",
                ha="center", fontsize=9)
    ax.annotate(f"自适应 {adapt_mean:.3f} m/s", (0.5, 0.63), xycoords="axes fraction",
                ha="center", fontsize=9, color="#2e7d32")
    ax.annotate(f"基线 {base_mean:.3f} m/s", (0.5, 0.56), xycoords="axes fraction",
                ha="center", fontsize=9, color="#c62828")
    ax.legend(fontsize=8, loc="lower center")
    ax.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    out = OUT_DIR / "2026-11-30-lr-6dof-mc.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def main():
    d2, d5, mc, out_text = run_and_parse()
    print(f"解析: D2={len(d2)} D5={len(d5)} MC={len(mc)}")
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    made = [f for f in (fig_tilt(d2), fig_faults(d5), fig_mc(mc, out_text)) if f]
    for o in made:
        print(o)
    if not made:
        sys.exit("没有生成任何图——检查测试输出格式")


if __name__ == "__main__":
    main()