#!/usr/bin/env bash
# GUIDED 垂直加速度补偿验收：三种估计器在真实观测条件下的对照
#
# 目的：判定"要不要开垂直加速度补偿、开哪一种"。
#   ① clean 档三种估计器都必须无副作用（开补偿不能比不开差）；
#   ② 噪声 8 m/s² + 失配档，KF 必须显著优于"不开"（沉降改善 ≥25%）。
#   观测按 EKF 级建模（高度 0.3 m 噪声、50 ms 滞后）——若喂真值，结论会偏乐观。
#
# 用法（TandemVec_FCS 目录）：bash test_host/fw_sil/run_vert_comp_acceptance.sh
# 依赖：g++、python3（可用 PYTHON_BIN 覆盖）
set -u
cd "$(dirname "$0")/../.."
ROOT="$(pwd)"
# 输出用相对路径：MinGW ld 无法写中文绝对路径（仓库在中文目录下），
# 必须保持 cwd 在本目录并用相对路径给 -o。
BIN_DIR="${BIN_DIR:-tmp/vert_comp_bin}"
OUT_DIR="${OUT_DIR:-tmp/vert_comp}"
PY="${PYTHON_BIN:-python3}"
mkdir -p "$BIN_DIR" "$OUT_DIR"

# 编译器探测：优先 $CXX，其次 PATH，最后 Windows 常见安装路径。
# 找不到就直接报错退出——不静默跳过，否则后面会拿到"全部缺失"的假失败。
CXX="${CXX:-}"
if [ -z "$CXX" ]; then
  for c in g++ /c/Strawberry/c/bin/g++.exe /c/msys64/mingw64/bin/g++.exe; do
    if command -v "$c" >/dev/null 2>&1; then CXX="$c"; break; fi
  done
fi
if [ -z "$CXX" ]; then
  echo "[FAIL] 找不到 g++：请设 CXX=/path/to/g++.exe（Windows 常见为 C:/Strawberry/c/bin/g++.exe）" >&2
  exit 1
fi
echo "[env] CXX=$CXX  PY=$PY"

# ── 编译三变体（仅 SIL 验证，不改实飞默认）──────────────────────────
INC="-Itest_host/fw_sil/stub -Iinclude -Isrc -Ilib/ImuAbstraction/src"
INC="$INC -Ilib/navigation-main/src -Ilib/units/src -Ilib/AnoComProtocol -Ilib/MAVLink"
for d in $(find lib -maxdepth 2 -type d); do INC="$INC -I$d"; done

build() {  # $1=变体名 $2=额外宏
  local out="$BIN_DIR/fw_sil_guidance_$1"
  local exe="$out.exe"; [ ! -x "$exe" ] && [ -x "$out" ] && exe="$out"
  "$CXX" -std=c++17 -O2 -DTANDEMVEC_FIRMWARE $2 \
    -Wno-address-of-packed-member -Wno-psabi $INC \
    src/flight_control.cpp src/state_data.cpp \
    test_host/fw_sil/fw_sil_stubs.cpp test_host/fw_sil/fw_sil_guidance_main.cpp \
    lib/DPS310-Pressure-Sensor/src/Dps310.cpp \
    lib/DPS310-Pressure-Sensor/src/DpsClass.cpp \
    lib/MadgwickAHRS-master/src/MadgwickAHRS.cpp \
    -lws2_32 -lwinmm -o "$exe"
  echo "[build] $1 -> $exe"
}

echo "=== 1/3 编译三变体 ==="
build none   ""                                || { echo "[FAIL] none 变体编译失败"; exit 1; }
build thrust "-DBFS_GUIDED_THRUST_ADAPT"       || { echo "[FAIL] thrust 变体编译失败"; exit 1; }
build kf     "-DBFS_GUIDED_THRUST_KF"          || { echo "[FAIL] KF 变体编译失败"; exit 1; }

# ── 跑对照 ───────────────────────────────────────────────────────────
OBS="--obs-noise 0.3 --obs-delay 0.05"
RUN="$ROOT/test_host/fw_sil/run_robustness.py"

run_one() {  # $1=变体 $2=档参数 $3=输出子目录
  pkill -f fw_sil_guidance 2>/dev/null || true
  sleep 1
  "$PY" "$RUN" --bin "$BIN_DIR/fw_sil_guidance_$1.exe" $OBS $2 \
    --trackers pd_opt --outdir "$OUT_DIR/$3" 2>&1 | grep -E "^\[run\]" || true
  sleep 1
}

echo "=== 2/3 跑 clean 档（三条都必须无副作用）==="
run_one none   "--only clean" clean_none
run_one thrust "--only clean" clean_thrust
run_one kf     "--only clean" clean_kf

echo "=== 2/3 跑 噪声8×失配 档（KF 应显著改善）==="
run_one none   "--noise-sweep --only n80sag" n80_none
run_one thrust "--noise-sweep --only n80sag" n80_thrust
run_one kf     "--noise-sweep --only n80sag" n80_kf

# ── 判定 ─────────────────────────────────────────────────────────────
echo "=== 3/3 判定 ==="
"$PY" - "$OUT_DIR" <<'PYDELIM'
import csv, os, sys
out = sys.argv[1]

def settle(sub):
    p = os.path.join(out, sub, "robustness_summary.csv")
    if not os.path.isfile(p):
        return None
    with open(p, newline="", encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            return float(row["沉降_m"]), float(row["k_est"]), float(row["k_true"])
    return None

vals = {k: settle(k) for k in
        ("clean_none", "clean_thrust", "clean_kf", "n80_none", "n80_thrust", "n80_kf")}
missing = [k for k, v in vals.items() if v is None]
if missing:
    print(f"[FAIL] 缺少结果: {missing}")
    sys.exit(1)

def sv(k):
    return vals[k][0]

print(f"{'档位':14s} {'关闭':>8s} {'低通':>8s} {'KF':>8s}")
print(f"{'clean':14s} {sv('clean_none'):8.3f} {sv('clean_thrust'):8.3f} {sv('clean_kf'):8.3f}")
print(f"{'噪声8+失配':14s} {sv('n80_none'):8.3f} {sv('n80_thrust'):8.3f} {sv('n80_kf'):8.3f}")

fail = []
# 判据①：clean 档开补偿不得比不开差超过 0.02 m（零副作用）
for name in ("clean_thrust", "clean_kf"):
    d = sv(name) - sv("clean_none")
    if d > 0.02:
        fail.append(f"{name} 在 clean 档退化 {d:+.3f} m（>0.02）")
# 判据②：噪声8+失配下 KF 沉降须比关闭改善 ≥25%
gain = (sv("n80_none") - sv("n80_kf")) / sv("n80_none")
if gain < 0.25:
    fail.append(f"KF 在 n80sag 仅改善 {gain*100:.1f}%（要求 ≥25%）")
# 判据③：k̂ 必须真的估准（相对误差 <2%），否则"轨迹变好"可能只是巧合。
# 这条能抓住闭环代数回路：把 u_raw 当模型输入时 k_true=0.8 只估到 0.894（误差 12%）。
for sub, expect in (("clean_kf", 1.0), ("n80_kf", 0.7967)):
    _, k_est, k_true = vals[sub]
    if k_true <= 0:
        continue
    rel = abs(k_est - k_true) / k_true
    if rel > 0.02:
        fail.append(f"{sub} 的 k̂={k_est:.4f} 偏离真值 {k_true:.4f} 达 {rel*100:.1f}%（要求 <2%）")
    else:
        print(f"[ok] {sub} k̂={k_est:.4f} / 真值 {k_true:.4f}（误差 {rel*100:.2f}%）")
# 信息项：低通是否反转（不作为失败判据，仅提示）
rev = sv("n80_thrust") > sv("n80_none")
print(f"\n[info] KF 改善 {gain*100:.1f}%；低通相对关闭 "
      f"{'收益反转（负收益）' if rev else '仍为正收益'}")
if fail:
    for f_ in fail:
        print(f"[FAIL] {f_}")
    sys.exit(1)
print("\n[PASS] 垂直补偿验收通过：clean 零副作用 + n80sag KF 显著改善")
PYDELIM
rc=$?
echo "（产物：$OUT_DIR）"
exit $rc