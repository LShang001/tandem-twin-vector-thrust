#!/usr/bin/env bash
# ============================================================
# minimum-snap 动态轨迹跟踪验收（前馈+PD vs 纯 PD）
#
# 目的：run_trajplan.py 此前只出表不判定，README §0.2 里「前馈使 8 字 RMS 降 31%、沉降降 64%」
#   没有任何东西强制执行。本脚本把它变成判据，并加上绝对界与零样本防护。
#
# 判据：
#   ① 离线自测：minsnap_planner.py --selftest 必须退出 0（航点/连续性/边界/最优性）
#   ② 前馈收益（RMS）：figure8 前馈+PD 的 RMS ≤ 0.85 × 纯 PD 无前馈的 RMS
#      （文档称降 31%，判据取「至少降 15%」留出工程余量）
#   ③ 前馈收益（沉降）：figure8 前馈+PD 沉降 ≤ 0.60 × 纯 PD 无前馈的沉降
#      （文档称降 64%，判据取「至少降 40%」）
#   ④ 绝对界：三条前馈案例 RMS ≤ 0.80 m（文档实测 0.499 / 0.415 / 0.508）
#   ⑤ 绝对界：三条前馈案例沉降 ≤ 0.30 m（文档实测 0.111 / 0.105 / 0.045）
#   ⑥ 零样本必须判失败：四个案例都要有行，且数值有限
#
# 用法（TandemVec_FCS 目录）：
#   bash test_host/fw_sil/run_trajplan_acceptance.sh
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

echo "======== 1/3 离线自测 ========"
if $PY test_host/fw_sil/minsnap_planner.py --selftest > "$OUT_DIR/minsnap_selftest.log" 2>&1; then
  echo "[ok] minsnap 离线自测通过"
else
  echo "[FAIL] minsnap 离线自测未通过（见 $OUT_DIR/minsnap_selftest.log）"
  exit 1
fi

echo "======== 2/3 跑四案例（每案例约 30–45 s，实时联仿）========"
if ! $PY test_host/fw_sil/run_trajplan.py --bin "$GD" --outdir "$OUT_DIR" \
      > "$OUT_DIR/trajplan.log" 2>&1; then
  echo "[FAIL] run_trajplan.py 失败（见 $OUT_DIR/trajplan.log）"
  exit 1
fi

echo "======== 3/3 判定 ========"
$PY - "$OUT_DIR" <<'PYEOF'
import csv
import math
import os
import sys

out = sys.argv[1]
p = os.path.join(out, "trajplan_summary.csv")
if not os.path.isfile(p):
    print("[FAIL] 缺少 trajplan_summary.csv：跑批未产出结果（零样本必须判失败）")
    sys.exit(1)

with open(p, newline="", encoding="utf-8-sig") as fh:
    rows = list(csv.DictReader(fh))
if len(rows) < 4:
    print(f"[FAIL] 汇总只有 {len(rows)} 行，应为 4 个案例（零样本/缺案例必须判失败）")
    sys.exit(1)

data = {}
for r in rows:
    try:
        data[r["案例"]] = (float(r["RMS_m"]), float(r["最大_m"]), float(r["沉降_m"]))
    except (KeyError, ValueError):
        print(f"[FAIL] 汇总行字段缺失或非数值：{r}")
        sys.exit(1)

fails = []
print()
print(f"{'案例':14s} {'RMS(m)':>8s} {'最大(m)':>8s} {'沉降(m)':>8s}")
for name, (rms, mx, settle) in data.items():
    print(f"{name:14s} {rms:8.3f} {mx:8.3f} {settle:8.3f}")
    for v in (rms, mx, settle):
        if math.isnan(v) or math.isinf(v):
            fails.append(f"{name}: 指标为 NaN/Inf")

need = ["circle_ff", "figure8_ff", "square_ff", "figure8_noff"]
for n in need:
    if n not in data:
        fails.append(f"缺少案例 {n}")

if not fails:
    ff = data["figure8_ff"]
    noff = data["figure8_noff"]
    rms_gain = (noff[0] - ff[0]) / noff[0] * 100.0
    settle_gain = (noff[2] - ff[2]) / noff[2] * 100.0
    print()
    print(f"[info] figure8 前馈收益：RMS {rms_gain:.1f}%（判据 ≥15%）、"
          f"沉降 {settle_gain:.1f}%（判据 ≥40%）")
    if rms_gain < 15.0:
        fails.append(f"前馈 RMS 收益仅 {rms_gain:.1f}%（要求 ≥15%）")
    if settle_gain < 40.0:
        fails.append(f"前馈沉降收益仅 {settle_gain:.1f}%（要求 ≥40%）")
    for n in ("circle_ff", "figure8_ff", "square_ff"):
        rms, _mx, settle = data[n]
        if rms > 0.80:
            fails.append(f"{n}: RMS {rms:.3f} m 超过 0.80 m")
        if settle > 0.30:
            fails.append(f"{n}: 沉降 {settle:.3f} m 超过 0.30 m")

print()
if fails:
    for f_ in fails:
        print("[FAIL] " + f_)
    sys.exit(1)
print("[PASS] minimum-snap 轨迹跟踪验收通过")
PYEOF
rc=$?
echo "（产物：$OUT_DIR）"
exit $rc
