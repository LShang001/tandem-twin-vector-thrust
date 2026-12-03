#!/usr/bin/env bash
# ============================================================
# 飞行模式 × 控制指令 × 轨迹扫描验收（fw_sil_modesweep）
#
# 目的：run_modesweep.py 此前只出表与图、不判定，README §0.1 里那张「验收」列
#   没有任何东西强制执行。本脚本把那张列变成判据，并补上两处此前无人判的缺口：
#   ① manual_rate（run_all_airframes 的模式包线块只判 5 个场景，漏了它）
#   ② GUIDED 外部制导末端误差（README 写 <0.1 m，此前无人判）
#
# 判据（与 run_all_airframes.sh 的模式包线块同源，不另立一套口径）：
#   hover        末高度 10±0.2 m、mode=AUTO_ALTITUDE(2)、arm=1
#   alt_ladder   5→10→15→10 m 四段，每段末 |alt−target| ≤ 0.5 m，末段 ≤ 0.2 m
#   manual_att   roll 峰 4..8°、arm=1（手动油门直通不控高，不判高度）
#   manual_rate  10–15 s 角速率指令下 roll 近似线性增长（末值比起始高 ≥5°），
#                15 s 后指令回中必须保持（|roll(20s)−roll(16s)| < 1°）
#   pos_step     末北向 5±0.3 m、末高度 10±0.2 m、mode=AUTO_POSITION(1)
#   pos_square   回原点 |n| ≤ 0.5 m、|e| ≤ 0.5 m、末高度 10±0.2 m、mode=1
#   guided       外部 PD 制导 (up,east,north)=(10,5,5)，末端位置误差 < 0.1 m
#   全部场景     轨迹非空、无 NaN
#
# 用法（TandemVec_FCS 目录）：
#   bash test_host/fw_sil/run_modesweep_acceptance.sh
# 依赖：g++（CXX）、py -3.12（PYTHON_BIN，需 numpy/matplotlib）
# 自证可失败：ALT_TOL=0.001 bash test_host/fw_sil/run_modesweep_acceptance.sh
# 退出码：0=全部通过；1=有失败项
# ============================================================
set -u
cd "$(dirname "$0")/../.." || exit 1
BIN_DIR="${BIN_DIR:-tmp/msweep_bin}"
OUT_DIR="${OUT_DIR:-tmp/msweep_accept}"
ALT_TOL="${ALT_TOL:-0.2}"
PY="${PYTHON_BIN:-py -3.12}"
CXX="${CXX:-g++}"
export BIN_DIR CXX
mkdir -p "$BIN_DIR" "$OUT_DIR"

echo "======== 1/4 构建模式扫描 SIL ========"
if ! bash test_host/fw_sil/build_modesweep.sh > "$OUT_DIR/build.log" 2>&1; then
  echo "[FAIL] 构建失败（见 $OUT_DIR/build.log）"
  exit 1
fi
MS="$BIN_DIR/fw_sil_modesweep.exe"; [ -f "$MS" ] || MS="$BIN_DIR/fw_sil_modesweep"

echo "======== 2/4 GUIDED 联仿（外部 PD 制导 → 固件 GUIDED 环）========"
GD="$BIN_DIR/fw_sil_guidance.exe"; [ -f "$GD" ] || GD="$BIN_DIR/fw_sil_guidance"
GUIDED_OK=0
if [ -f "$GD" ]; then
  "$GD" 7001 7002 1 1 0 0 0 0 auto 44 > "$OUT_DIR/guided_sil.log" 2>&1 &
  SIL_PID=$!
  sleep 2
  $PY test_host/fw_sil/guidance_bridge.py --rx-port 7002 --tx-port 7001 \
      --planner pd --target 10 5 5 --duration 40 \
      --out "$OUT_DIR/guided.csv" > "$OUT_DIR/guided_bridge.log" 2>&1
  BRIDGE_RC=$?
  kill "$SIL_PID" 2>/dev/null || true
  wait "$SIL_PID" 2>/dev/null || true
  if [ "$BRIDGE_RC" -eq 0 ] && [ -f "$OUT_DIR/guided.csv" ]; then
    GUIDED_OK=1
    echo "[ok] guided.csv 已生成"
  else
    echo "[FAIL] GUIDED 联仿未产出 guided.csv（bridge rc=$BRIDGE_RC，见 $OUT_DIR/guided_bridge.log）"
  fi
else
  echo "[FAIL] 找不到 fw_sil_guidance（先跑 build_and_run_guidance.sh 或 run_fivemod_acceptance.sh）"
fi

echo "======== 3/4 跑全场景扫描 ========"
if ! $PY test_host/fw_sil/run_modesweep.py --bin "$MS" --outdir "$OUT_DIR" \
      > "$OUT_DIR/modesweep.log" 2>&1; then
  echo "[FAIL] run_modesweep.py 失败（见 $OUT_DIR/modesweep.log）"
  exit 1
fi

echo "======== 4/4 判定 ========"
$PY - "$OUT_DIR" "$ALT_TOL" "$GUIDED_OK" <<'PYEOF'
import csv
import math
import os
import sys

out = sys.argv[1]
tol = float(sys.argv[2])
guided_ok = sys.argv[3] == "1"
fails = []


def load(name):
    p = os.path.join(out, name + ".csv")
    if not os.path.isfile(p):
        return None
    with open(p, newline="", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        return None
    return {k: [float(r[k]) for r in rows] for k in rows[0]}


def at(tr, key, t):
    """取 t 时刻最近的一行值。"""
    ts = tr["t"]
    i = min(range(len(ts)), key=lambda j: abs(ts[j] - t))
    return tr[key][i]


def check(name, cond, msg):
    if not cond:
        fails.append(f"{name}: {msg}")


def has_nan(tr):
    return any(math.isnan(v) or math.isinf(v) for k in tr for v in tr[k])


SC = ["hover", "alt_ladder", "manual_att", "manual_rate", "pos_step", "pos_square"]
traces = {n: load(n) for n in SC}

print()
print(f"{'场景':14s} {'末高度m':>9s} {'末北m':>8s} {'末东m':>8s} {'roll峰°':>9s} {'mode':>5s} {'arm':>4s}  判定")
for n in SC:
    tr = traces[n]
    if tr is None:
        print(f"{n:14s} {'(无轨迹)':>9s} {'':>8s} {'':>8s} {'':>9s} {'':>5s} {'':>4s}  FAIL")
        fails.append(f"{n}: 缺少轨迹 CSV 或轨迹为空（零样本必须判失败）")
        continue
    alt_end = tr["alt"][-1]
    n_end = tr["north"][-1]
    e_end = tr["east"][-1]
    roll_pk = max(abs(v) for v in tr["roll_deg"])
    mode_end = int(tr["mode"][-1])
    arm_end = int(tr["arm"][-1])
    bad = [f for f in fails if f.startswith(n + ":")]
    print(f"{n:14s} {alt_end:9.3f} {n_end:8.3f} {e_end:8.3f} {roll_pk:9.2f} "
          f"{mode_end:5d} {arm_end:4d}  {'FAIL' if bad else 'PASS'}")
    check(n, not has_nan(tr), "轨迹含 NaN/Inf")
    check(n, arm_end == 1, f"未解锁（arm={arm_end}）")

# hover：定高 10±tol
tr = traces["hover"]
if tr:
    check("hover", abs(tr["alt"][-1] - 10.0) <= tol, f"末高度 {tr['alt'][-1]:.3f} 不在 10±{tol}")
    check("hover", int(tr["mode"][-1]) == 2, f"末模式 {int(tr['mode'][-1])} 不是 AUTO_ALTITUDE(2)")

# alt_ladder：四段各自收敛
tr = traces["alt_ladder"]
if tr:
    for t_end, target in ((7.9, 5.0), (15.9, 10.0), (23.9, 15.0)):
        a = at(tr, "alt", t_end)
        check("alt_ladder", abs(a - target) <= 0.5,
              f"t={t_end}s 段末高度 {a:.3f} 偏离目标 {target} 超过 0.5 m")
    check("alt_ladder", abs(tr["alt"][-1] - 10.0) <= tol,
          f"末段高度 {tr['alt'][-1]:.3f} 不在 10±{tol}")

# manual_att：roll 峰 4..8°
tr = traces["manual_att"]
if tr:
    pk = max(abs(v) for v in tr["roll_deg"])
    check("manual_att", 4.0 <= pk <= 8.0, f"roll 峰 {pk:.2f}° 不在 4..8°")

# manual_rate：斜坡后保持
tr = traces["manual_rate"]
if tr:
    r10 = at(tr, "roll_deg", 10.0)
    r15 = at(tr, "roll_deg", 15.0)
    r16 = at(tr, "roll_deg", 16.0)
    r20 = at(tr, "roll_deg", 20.0)
    check("manual_rate", abs(r15) - abs(r10) >= 5.0,
          f"10→15 s roll 只从 {r10:.2f}° 变到 {r15:.2f}°（角速率指令应近似线性增长 ≥5°）")
    check("manual_rate", abs(r20 - r16) < 1.0,
          f"指令回中后 roll 未保持：16 s={r16:.2f}° 20 s={r20:.2f}°")

# pos_step：北向 5±0.3
tr = traces["pos_step"]
if tr:
    check("pos_step", abs(tr["north"][-1] - 5.0) <= 0.3,
          f"末北向 {tr['north'][-1]:.3f} 不在 5±0.3")
    check("pos_step", abs(tr["alt"][-1] - 10.0) <= tol,
          f"末高度 {tr['alt'][-1]:.3f} 不在 10±{tol}")
    check("pos_step", int(tr["mode"][-1]) == 1,
          f"末模式 {int(tr['mode'][-1])} 不是 AUTO_POSITION(1)")

# pos_square：回原点
tr = traces["pos_square"]
if tr:
    check("pos_square", abs(tr["north"][-1]) <= 0.5 and abs(tr["east"][-1]) <= 0.5,
          f"未回原点 n={tr['north'][-1]:.3f} e={tr['east'][-1]:.3f}")
    check("pos_square", abs(tr["alt"][-1] - 10.0) <= tol,
          f"末高度 {tr['alt'][-1]:.3f} 不在 10±{tol}")
    check("pos_square", int(tr["mode"][-1]) == 1,
          f"末模式 {int(tr['mode'][-1])} 不是 AUTO_POSITION(1)")

# guided：末端位置误差 < 0.1 m
if not guided_ok:
    fails.append("guided: 联仿未产出 guided.csv，无法判定")
else:
    g = None
    p = os.path.join(out, "guided.csv")
    if os.path.isfile(p):
        with open(p, newline="", encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
        if rows:
            g = rows
    if g is None:
        fails.append("guided: guided.csv 为空（零样本必须判失败）")
    else:
        last = g[-1]
        err = math.sqrt(sum((float(last[a]) - float(last[b])) ** 2 for a, b in
                            (("r_up", "rref_up"), ("r_e", "rref_e"), ("r_n", "rref_n"))))
        print(f"{'guided':14s} 末端误差 {err:.4f} m（判据 <0.1 m）")
        check("guided", err < 0.1, f"末端位置误差 {err:.4f} m 不小于 0.1 m")

print()
if fails:
    for f_ in fails:
        print("[FAIL] " + f_)
    sys.exit(1)
print("[PASS] 模式包线验收通过：6 场景 + GUIDED 全部在判据内")
PYEOF
rc=$?
echo "（产物：$OUT_DIR）"
exit $rc
