#!/usr/bin/env python3
"""@file lever_sweep.py
@module 测试/GNSS 杆臂仿真
@brief 对两套宿主 EKF 跑相同的理想、噪声、失锁和初始不确定度矩阵，归档逐历元真值误差。
@details 只接受宿主编译的测试程序，拒绝覆盖旧结果。绘图需 numpy、matplotlib。
@frame FRD 安装向量，三维 NED 误差范数 @units m、m/s、s @ref S05-机载制导协议
"""

import argparse
import csv
import math
import subprocess
from pathlib import Path

COLUMNS = [
    "case",
    "seed",
    "axis",
    "noisy",
    "delay_s",
    "fused",
    "rejected",
    "outage",
    "recovered",
    "raw_pos_m",
    "fixed_pos_m",
    "raw_vel_ms",
    "fixed_vel_ms",
    "baseline_ekf_pos_m",
    "ekf_pos_m",
    "baseline_ekf_vel_ms",
    "ekf_vel_ms",
]


def run(binary, group, folder):
    name = binary.stem + "_" + group
    trace = folder / (name + ".csv")
    log = folder / (name + ".log")
    with log.open("xb") as f:
        subprocess.run(
            [binary.resolve(), "--" + group, trace.name],
            cwd=folder,
            stdout=f,
            stderr=subprocess.STDOUT,
            check=True,
            timeout=600,
        )
    lines = log.read_text(encoding="utf8").splitlines()
    replay = int(binary.stem == "lever_replay")
    if (
        not lines
        or "[PASS]" not in lines[-1]
        or f"failures=0, replay={replay}," not in lines[-1]
    ):
        raise ValueError(f"{log} 构型或结果异常")
    rows = [list(map(float, x.split(",")[1:])) for x in lines if x.startswith("CASE,")]
    if len(rows) != 256:
        raise ValueError(f"{log} 缺少工况")
    counts = [0] * 256
    with trace.open(encoding="utf8") as f:
        for row in csv.DictReader(f):
            i = int(row["case"])
            if i not in range(256) or not all(
                math.isfinite(float(x)) for x in row.values()
            ):
                raise ValueError(f"{trace} 时序异常")
            counts[i] += 1
    for i, r in enumerate(rows):
        if (
            len(r) != len(COLUMNS)
            or r[:4] != [i, i // 8, i % 4, i // 4 % 2]
            or counts[i] != sum(r[5:7])
            or not all(map(math.isfinite, r))
        ):
            raise ValueError(f"{log} 工况 {i} 缺失或无效")
    return rows


def plot(folder, results):
    import matplotlib
    import numpy as np

    matplotlib.use("Agg")
    from matplotlib import font_manager
    from matplotlib import pyplot as plt

    fonts = {f.name for f in font_manager.fontManager.ttflist}
    for font in ["Microsoft YaHei", "Noto Sans CJK SC", "SimHei"]:
        if font in fonts:
            plt.rcParams["font.family"] = font
            break
    plt.rcParams.update(
        {
            "axes.unicode_minus": False,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.labelcolor": "#324e61",
            "text.color": "#122e43",
            "axes.edgecolor": "#adc0c9",
            "font.size": 10,
        }
    )
    x = np.array(results["lever_embedded_sweep"])
    noisy = x[x[:, 3] == 1]
    trace = np.genfromtxt(
        folder / "lever_embedded_sweep.csv", delimiter=",", skip_header=1
    )
    # 拿 120 ms、横滚、带噪声、10 Hz 的固定工况。失锁窗口断线，不在空白段插值。
    tr = trace[trace[:, 0] == 116]
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.6))
    fig.subplots_adjust(
        left=0.075, right=0.965, top=0.82, bottom=0.085, hspace=0.48, wspace=0.25
    )
    fig.text(
        0.073, 0.93, "天线杆臂修正  /  共轴飞控外推配置", fontsize=20, weight="bold"
    )
    fig.text(
        0.074,
        0.876,
        "合成 GNSS 与 IMU   ·   左上为工况 116，120 ms 延迟   ·   其余图为常规初始协方差下 128 组带噪工况",
        color="#476375",
        fontsize=11,
    )
    a, b, c, d = axes.flat
    blue, orange = "#007974", "#c16122"
    for ax in [a, b, c]:
        ax.grid(True, alpha=0.18)
        ax.set_axisbelow(True)
    for col, color, label in [(5, orange, "天线观测"), (6, blue, "归算至 IMU")]:
        for j, q in enumerate([tr[tr[:, 1] < 4], tr[tr[:, 1] >= 6.5]]):
            a.plot(
                q[:, 1], q[:, col], color=color, lw=1.5, label=label if j == 0 else None
            )
    a.axvspan(4, 6.5, color="#edf1f4")
    a.text(5.25, 0.48, "失锁", ha="center", color="#526b7a")
    a.set(xlabel="时间 (s)", ylabel="速度误差 (m/s)", xlim=(0, 12))
    a.set_ylim(-0.03, 1.35)
    a.legend(frameon=False, loc="upper center", ncols=2, fontsize=9)
    for col, color, label in [(13, orange, "未校正"), (14, blue, "已校正")]:
        b.step(
            np.sort(noisy[:, col]) * 100,
            np.arange(1, 129) / 128,
            where="post",
            color=color,
            lw=2,
            label=label,
        )
    b.set(xlabel="三维位置 RMSE (cm)", ylabel="累计比例", ylim=(0, 1.04))
    b.legend(frameon=False, loc="center")
    c.scatter(
        noisy[:, 11],
        noisy[:, 12],
        c=noisy[:, 4] * 1000,
        cmap="viridis",
        s=17,
        alpha=0.8,
    )
    c.set(xlabel="校正前 RMSE (m/s)", ylabel="校正后 RMSE (m/s)")
    fig.colorbar(c.collections[0], ax=c, label="延迟 (ms)", pad=0.02)
    heat = np.array(
        [
            [
                max(noisy[(noisy[:, 2] == ax) & (noisy[:, 4] == delay), 16]) * 100
                for delay in [0.025, 0.06, 0.12, 0.20]
            ]
            for ax in range(4)
        ]
    )
    d.imshow(heat, aspect="auto", cmap="GnBu", vmin=0, vmax=heat.max() * 1.25)
    d.set_xticks(range(4), ["25", "60", "120", "200"])
    d.set_yticks(range(4), ["滚转", "俯仰", "偏航", "斜轴"])
    d.set_xlabel("延迟 (ms)")
    for index, value in np.ndenumerate(heat):
        d.text(
            index[1],
            index[0],
            f"{value:.2f}",
            ha="center",
            va="center",
            color="white" if value > 0.85 * heat.max() else "#09253c",
        )
    for ax, title in zip(
        axes.flat,
        [
            "旋转引入的速度误差",
            "EKF 位置误差分布",
            "量测速度误差对比",
            "各组最大 EKF 速度 RMSE (cm/s)",
        ],
    ):
        ax.set_title(title, loc="left", pad=10, weight="bold", fontsize=12)
    fig.savefig(folder / "lever.png", dpi=145)
    plt.close(fig)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("bin", type=Path, help="run_all.sh 的 BIN_DIR")
    cli.add_argument("output", type=Path)
    cli.add_argument("--plot", action="store_true")
    args = cli.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    results = {}
    with (args.output / "cases.csv").open("x", encoding="utf8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["build", "prior", *COLUMNS])
        for build in ["embedded", "replay"]:
            binary = args.bin / ("lever_" + build)
            if not binary.is_file():
                binary = binary.with_suffix(".exe")
            for group in ["sweep", "stress"]:
                rows = run(binary, group, args.output)
                results[binary.stem + "_" + group] = rows
                writer.writerows([build, group, *r] for r in rows)
                noisy = [r for r in rows if r[3]]
                print(
                    build,
                    group,
                    "cases",
                    len(rows),
                    "fused",
                    int(sum(r[5] for r in rows)),
                    "rejected",
                    int(sum(r[6] for r in rows)),
                    "worst noisy EKF position / velocity RMSE",
                    max(r[14] for r in noisy),
                    max(r[16] for r in noisy),
                    flush=True,
                )
    if args.plot:
        plot(args.output, results)


if __name__ == "__main__":
    main()
