#!/usr/bin/env bash
# ============================================================
# 跟踪律鲁棒性对照验收（模型失配 + 传感器扰动）
#
# 目的：run_robustness.py 此前只出表不判定。它要回答的是「SIL 理想条件下 MPC 的大幅领先
#   在工程扰动下还剩多少」，因此判据必须按扰动性质分开，不能混在一起比。
#
# 判据：
#   ★ 分离变量纪律（脚本头已写明）：传感器扰动不影响静平衡，可公平比较跟踪律；
#     质量/推力失配会破坏悬停力平衡，直接掉高。两者混测会让「掉高」掩盖「跟踪精度」。
#   ① clean 档（无扰动）：MPC RMS < 最优 PD RMS（实测 0.210 < 0.322）
#   ② sensor 档（噪声 0.1 m/s² + 延迟 10 ms + 陀螺零偏 0.1°/s）：
#      **MPC 不得优于最优 PD**（实测 0.598 vs 0.510，MPC 差 17.3%）——
#      这条钉的是「MPC 的优势在传感器扰动下消失甚至反转」这一结论，不是要求它差。
#      若将来 MPC 在该档反超，本判据会报红，届时必须同步改文档结论与判据（有意设计）。
#   ③ sag 档（质量 ×1.15、推力 ×0.92，只扰力平衡）：不判跟踪精度，只判
#      「确实复现了失配掉高」——末高度低于目标 10 m 至少 0.3 m，且未触地（末高度 > 0）
#      ★ 该档是「GUIDED 掉高根因」的证据；本脚本构建的制导 SIL 不带
#        BFS_GUIDED_THRUST_KF（补偿由 run_vert_comp_acceptance.sh 单独验收），
#        若将来给本脚本的构建加上 KF，这条判据必须同步改写。
#   ④ 零样本必须判失败：3 档 × 2 跟踪律 = 6 行都要有，且数值有限
#
# 用法（TandemVec_FCS 目录）：
#   bash test_host/fw_sil/run_robustness_acceptance.sh
# 依赖：g++（CXX）、py -3.12（PYTHON_BIN，需 numpy/scipy/matplotlib）
# 退出码：0=全部通过；1=有失败项
# ============================================================
set -u
cd "$(dirname "$0")/../.." || exit 1
BIN_DIR="${BIN_DIR:-tmp/research_bin}"
OUT_DIR="${OUT_DIR:-tmp/research_accept}"
PY="${PYTHON_BIN:-py -3.12}"
CXX="${CXX:-g++}"
export BIN_DIR CXX
mkdir -p "$BIN_DIR" "$OUT_DIR"

# 制导 SIL：缺了就构建（复用既有脚本，不另抄编译参数）。
# ★ 注意 build_and_run_guidance.sh 构建后会自带 60 s 空跑，属预期成本。
GD="$BIN_DIR/fw_sil_guidance.exe"; [ -f "$GD" ] || GD="$BIN_DIR/fw_sil_guidance"
if [ ! -f "$GD" ]; then
  echo "[build] 缺少 fw_sil_guidance，先构建（含 60 s 空跑）"
  if ! bash test_host/fw_sil/build_and_run_guidance.sh 7001 7002 > "$OUT_DIR/build_guidance.log" 2>&1; then
    echo "[FAIL] 制导 SIL 构建失败（见 $OUT_DIR/build_guidance.log）"
    exit 1
  fi
  GD="$BIN_DIR/fw_sil_guidance.exe"; [ -f "$GD" ] || GD="$BIN_DIR/fw_sil_guidance"
fi
if [ ! -f "$GD" ]; then
  echo "[FAIL] 找不到 fw_sil_guidance"
  exit 1
fi

echo "======== 1/2 跑 3 档 × 2 跟踪律（每例约 45 s，实时联仿）========"
if ! $PY test_host/fw_sil/run_robustness.py --bin "$GD" --outdir "$OUT_DIR" \
      > "$OUT_DIR/robust.log" 2>&1; then
  echo "[FAIL] run_robustness.py 失败（见 $OUT_DIR/robust.log）"
  exit 1
fi

echo "======== 2/2 判定 ========"
$PY - "$OUT_DIR" <<'PYEOF'
import csv
import math
import os
import sys

out = sys.argv[1]
p = os.path.join(out, "robustness_summary.csv")
if not os.path.isfile(p):
    print("[FAIL] 缺少 robustness_summary.csv：跑批未产出结果（零样本必须判失败）")
    sys.exit(1)

with open(p, newline="", encoding="utf-8-sig") as fh:
    rows = list(csv.DictReader(fh))
if len(rows) < 6:
    print(f"[FAIL] 汇总只有 {len(rows)} 行，应为 3 档 × 2 跟踪律 = 6 行（缺行必须判失败）")
    sys.exit(1)

data = {}
for r in rows:
    try:
        data[(r["扰动档"], r["跟踪律"])] = {
            "rms": float(r["RMS_m"]),
            "max": float(r["最大_m"]),
            "settle": float(r["沉降_m"]),
            "alt": float(r["末高度_m"]),
        }
    except (KeyError, ValueError):
        print(f"[FAIL] 汇总行字段缺失或非数值：{r}")
        sys.exit(1)

fails = []
print()
print(f"{'扰动档':8s} {'跟踪律':8s} {'RMS(m)':>8s} {'最大(m)':>8s} {'沉降(m)':>8s} {'末高度m':>9s}")
for (tag, trk), v in data.items():
    print(f"{tag:8s} {trk:8s} {v['rms']:8.3f} {v['max']:8.3f} {v['settle']:8.3f} {v['alt']:9.2f}")
    for k, val in v.items():
        if math.isnan(val) or math.isinf(val):
            fails.append(f"{tag}/{trk}: 指标 {k} 为 NaN/Inf")

for tag in ("clean", "sensor", "sag"):
    for trk in ("pd_opt", "mpc"):
        if (tag, trk) not in data:
            fails.append(f"缺少 {tag}/{trk} 行")

if not fails:
    for tag in ("clean", "sensor"):
        pd = data[(tag, "pd_opt")]["rms"]
        mp = data[(tag, "mpc")]["rms"]
        gain = (pd - mp) / pd * 100.0 if pd > 0 else float("nan")
        print(f"[info] {tag:7s} MPC 相对最优 PD 的 RMS 改善 {gain:+.1f}%")
        if tag == "clean" and not mp < pd:
            fails.append(f"clean 档 MPC RMS {mp:.3f} 未优于最优 PD {pd:.3f}")
        if tag == "sensor" and mp < pd:
            fails.append(
                f"sensor 档 MPC RMS {mp:.3f} 反超最优 PD {pd:.3f}："
                f"「传感器扰动下 MPC 优势消失」的结论已被推翻，须同步改文档与本判据"
            )

    for trk in ("pd_opt", "mpc"):
        alt = data[("sag", trk)]["alt"]
        if alt <= 0.0:
            fails.append(f"sag/{trk}: 末高度 {alt:.2f} m 已触地或穿地")
        if alt > 10.0 - 0.3:
            fails.append(
                f"sag/{trk}: 末高度 {alt:.2f} m 未复现失配掉高（应低于目标 10 m 至少 0.3 m）"
            )
    print(f"[info] sag 档掉高：pd_opt 末高度 {data[('sag','pd_opt')]['alt']:.2f} m、"
          f"mpc 末高度 {data[('sag','mpc')]['alt']:.2f} m（目标 10 m）")

print()
if fails:
    for f_ in fails:
        print("[FAIL] " + f_)
    sys.exit(1)
print("[PASS] 跟踪律鲁棒性对照验收通过")
PYEOF
rc=$?
echo "（产物：$OUT_DIR）"
exit $rc
