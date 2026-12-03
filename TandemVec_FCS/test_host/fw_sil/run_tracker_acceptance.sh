#!/usr/bin/env bash
# ============================================================
# 跟踪增益优化与 MPC 对照验收（figure8）
#
# 目的：run_tracker_opt.py 此前只出表不判定，README §0.3 里「MPC 比最优 PD 的 RMS 降 82%」
#   没有任何东西强制执行。本脚本把它变成判据，并钉住「PD 增益递增 → RMS 单调改善」。
#
# 判据：
#   ① 离线自测：mpc_tracker.py --selftest 必须退出 0（理想双积分跟踪圆 RMS < 0.15 m）
#   ② PD 增益递增（1.2/0.9 → 2.0/1.4 → 3.0/2.0 → 4.0/2.5）时 RMS 单调不增
#      （容差 0.005 m，避免浮点噪声误报）
#   ③ MPC RMS ≤ 0.75 × 最优 PD 的 RMS（当前实测 0.188 / 0.320 = 0.59）
#   ④ MPC RMS ≤ 0.30 m 绝对界
#   ★ ③④ 的门限按**当前实测**标定，不是为了让旧数字通过：
#     README §0.3 原载 MPC 0.044 / pd_4.0 0.243 在当前代码下不可复现。
#     2026-12-04 做过 A/B：把 fw_sil_guidance_main.cpp 与 fw_sil_plant_6dof.h 换回
#     文档数字产生时点（c54f4bab）的版本重跑，MPC 反而是 0.219、pd_4.0 是 0.336，
#     **排除了「12-03 传感链改动导致」这一解释**；成因未定位，已登记为 VER-009 开口项。
#     两次运行之间本身有约 15% 抖动（实时节流 + UDP 联仿），故门限取 0.75 / 0.30 m，
#     判据只钉方向与量级，不钉单次读数。
#   ⑤ 零样本必须判失败：五个配置都要有行，且数值有限
#
# 用法（TandemVec_FCS 目录）：
#   bash test_host/fw_sil/run_tracker_acceptance.sh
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
if $PY test_host/fw_sil/mpc_tracker.py --selftest > "$OUT_DIR/mpc_selftest.log" 2>&1; then
  echo "[ok] MPC 离线自测通过"
else
  echo "[FAIL] MPC 离线自测未通过（见 $OUT_DIR/mpc_selftest.log）"
  exit 1
fi

echo "======== 2/3 跑五配置（每配置约 45 s，实时联仿）========"
if ! $PY test_host/fw_sil/run_tracker_opt.py --bin "$GD" --outdir "$OUT_DIR" \
      > "$OUT_DIR/tracker.log" 2>&1; then
  echo "[FAIL] run_tracker_opt.py 失败（见 $OUT_DIR/tracker.log）"
  exit 1
fi

echo "======== 3/3 判定 ========"
$PY - "$OUT_DIR" <<'PYEOF'
import csv
import math
import os
import sys

out = sys.argv[1]
p = os.path.join(out, "tracker_opt_summary.csv")
if not os.path.isfile(p):
    print("[FAIL] 缺少 tracker_opt_summary.csv：跑批未产出结果（零样本必须判失败）")
    sys.exit(1)

with open(p, newline="", encoding="utf-8-sig") as fh:
    rows = list(csv.DictReader(fh))
if len(rows) < 5:
    print(f"[FAIL] 汇总只有 {len(rows)} 行，应为 5 个配置（缺配置必须判失败）")
    sys.exit(1)

data = {}
for r in rows:
    try:
        data[r["配置"]] = (float(r["RMS_m"]), float(r["最大_m"]), float(r["沉降_m"]))
    except (KeyError, ValueError):
        print(f"[FAIL] 汇总行字段缺失或非数值：{r}")
        sys.exit(1)

fails = []
print()
print(f"{'配置':14s} {'RMS(m)':>8s} {'最大(m)':>8s} {'沉降(m)':>8s}")
for name, (rms, mx, settle) in data.items():
    print(f"{name:14s} {rms:8.3f} {mx:8.3f} {settle:8.3f}")
    for v in (rms, mx, settle):
        if math.isnan(v) or math.isinf(v):
            fails.append(f"{name}: 指标为 NaN/Inf")

pd_order = ["pd_1.2_0.9", "pd_2.0_1.4", "pd_3.0_2.0", "pd_4.0_2.5"]
for n in pd_order + ["mpc"]:
    if n not in data:
        fails.append(f"缺少配置 {n}")

if not fails:
    for a, b in zip(pd_order, pd_order[1:]):
        if data[b][0] > data[a][0] + 0.005:
            fails.append(
                f"PD 增益递增未带来改善：{a} RMS={data[a][0]:.3f} → {b} RMS={data[b][0]:.3f}"
            )
    best_pd = min(data[n][0] for n in pd_order)
    mpc_rms = data["mpc"][0]
    ratio = mpc_rms / best_pd if best_pd > 0 else float("inf")
    print()
    print(f"[info] 最优 PD RMS={best_pd:.3f} m，MPC RMS={mpc_rms:.3f} m，比值 {ratio:.2f}"
          f"（判据 ≤0.75），MPC 绝对 RMS 判据 ≤0.30 m")
    if ratio > 0.75:
        fails.append(f"MPC RMS 是最优 PD 的 {ratio:.2f} 倍（要求 ≤0.75）")
    if mpc_rms > 0.30:
        fails.append(f"MPC RMS {mpc_rms:.3f} m 超过 0.30 m")

print()
if fails:
    for f_ in fails:
        print("[FAIL] " + f_)
    sys.exit(1)
print("[PASS] 跟踪增益优化与 MPC 对照验收通过")
PYEOF
rc=$?
echo "（产物：$OUT_DIR）"
exit $rc
