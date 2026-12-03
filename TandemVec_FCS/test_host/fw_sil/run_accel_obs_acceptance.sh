#!/usr/bin/env bash
# 三轴运动加速度观测器精度验收
#
# 目的：判定"给上位机的加速度观测量准不准、能不能用"。
# 观测条件按 EKF 级建模（位置 0.3 m / 速度 0.09 m/s 噪声 + 50 ms 滞后），振动
# 按固件真实滤波链注入（2 kHz 子步 + 16.3 Hz 低通，窄带 100 Hz）——若喂真值或
# 在 200 Hz 上直接生成 100 Hz 正弦，结论会假乐观（后者会混叠成直流）。
#
# 判据（按真值幅度分段：垂直定高时真值仅 ~0.09 m/s²，混在噪声里没有意义）：
#   ① 水平轴：clean <6%，强振 n80 <8%；
#   ② 垂直轴（真值 >0.3 m/s² 段）：clean <8%，n80 <12%；
#   ③ 滞后 ≤60 ms（alog 每 10 拍一行，分辨率 50 ms，判据取一格）。
#
# 用法（TandemVec_FCS 目录）：bash test_host/fw_sil/run_accel_obs_acceptance.sh
# 依赖：g++、python3（可用 PYTHON_BIN 覆盖）
set -u
cd "$(dirname "$0")/../.."
ROOT="$(pwd)"
BIN_DIR="${BIN_DIR:-tmp/accobs_bin}"
OUT_DIR="${OUT_DIR:-tmp/accobs_accept}"

# ── python 探测（Windows 常见 py 启动器，Unix 为 python3）───────────
PY="${PYTHON_BIN:-}"
if [ -z "$PY" ]; then
  for c in python3 py python; do
    if command -v "$c" >/dev/null 2>&1; then PY="$c"; break; fi
  done
fi
if [ -z "$PY" ]; then
  echo "[FAIL] 找不到 python：请设 PYTHON_BIN=/path/to/python" >&2
  exit 1
fi
PY_CMD="$PY"
case "$(basename "$PY")" in
  py) PY_CMD="$PY -3.12" ;;
esac

# ── 编译器探测（与既有验收脚本一致，找不到直接报错）────────────────
CXX="${CXX:-}"
if [ -z "$CXX" ]; then
  for c in g++ /c/Strawberry/c/bin/g++.exe /c/msys64/mingw64/bin/g++.exe; do
    if command -v "$c" >/dev/null 2>&1; then CXX="$c"; break; fi
  done
fi
if [ -z "$CXX" ]; then
  echo "[FAIL] 找不到 g++：请设 CXX=/path/to/g++.exe" >&2
  exit 1
fi
echo "[env] CXX=$CXX  PY=$PY_CMD"

mkdir -p "$BIN_DIR" "$OUT_DIR"

# ── 编译带 KF 的 guidance SIL（仅验证用，不改实飞默认）───────────────
INC="-Itest_host/fw_sil/stub -Iinclude -Isrc -Ilib/ImuAbstraction/src -Itest_host/stub"
INC="$INC -Ilib/navigation-main/src -Ilib/units/src -Ilib/AnoComProtocol -Ilib/MAVLink"
for d in $(find lib -maxdepth 2 -type d); do INC="$INC -I$d"; done

BIN="$BIN_DIR/fw_sil_guidance_accobs"
EXE="$BIN.exe"; [ ! -x "$EXE" ] && [ -x "$BIN" ] && EXE="$BIN"
echo "[build] $EXE"
if ! "$CXX" -std=c++17 -O2 -DTANDEMVEC_FIRMWARE -DBFS_GUIDED_THRUST_KF \
  -Wno-address-of-packed-member -Wno-psabi $INC \
  src/flight_control.cpp src/state_data.cpp \
  test_host/fw_sil/fw_sil_stubs.cpp \
  test_host/fw_sil/fw_sil_guidance_main.cpp \
  lib/DPS310-Pressure-Sensor/src/Dps310.cpp \
  lib/DPS310-Pressure-Sensor/src/DpsClass.cpp \
  lib/MadgwickAHRS-master/src/MadgwickAHRS.cpp \
  -lws2_32 -lwinmm -o "$EXE" 2>&1 | tail -20; then
  echo "[FAIL] 编译失败" >&2
  exit 1
fi

# ── 跑批：clean + 强振 n80 + 强振失配 n80sag ────────────────────────
echo "[run] 窄带 100 Hz 振动、观测 0.3 m + 50 ms"
RUN_FAIL=0
for tag in clean n80 n80sag; do
  # clean 在默认扰动档集合里；n80/n80sag 属 --noise-sweep 那一组
  case "$tag" in
    clean)    SWEEP="" ;;
    *)        SWEEP="--noise-sweep" ;;
  esac
  if ! "$PY_CMD" test_host/fw_sil/run_robustness.py --bin "$EXE" \
      $SWEEP --only "$tag" --obs-noise 0.3 --obs-delay 0.05 \
      --trackers pd_opt --vib-hz 100 --outdir "$OUT_DIR" 2>&1 | grep -E "^\[run\]"; then
    echo "[FAIL] 跑批 $tag 无输出（可能进程未起来）" >&2
    RUN_FAIL=$((RUN_FAIL + 1))
  fi
  sleep 1
done

# ── 精度判定（内联，避免依赖 tmp/ 下的一次性脚本）───────────────────
"$PY_CMD" - "$OUT_DIR" <<'PY'
import csv, glob, math, os, sys

outdir = sys.argv[1]
LIM = {
    # (轴, 分段, 档位): 上限百分比
    ("水平", "all", "clean"): 6.0,
    ("水平", "all", "n80"): 8.0,
    ("水平", "all", "n80sag"): 8.0,
    ("垂直", "big", "clean"): 8.0,
    ("垂直", "big", "n80"): 12.0,
    ("垂直", "big", "n80sag"): 12.0,
}
LAG_MAX_MS = 60.0

def load(p):
    with open(p, newline="", encoding="utf-8-sig") as fh:
        rows = list(csv.DictReader(fh))
    return [r for r in rows if all(r.get(k) for k in
            ("t", "an_est", "an_true", "ae_est", "ae_true", "aup_est", "aup_true"))]

def rmse(e, t):
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(e, t)) / len(e)) if e else float("nan")

def rms(x):
    return math.sqrt(sum(v * v for v in x) / len(x)) if x else float("nan")

def lag_ms(est, true, dt):
    n, best, best_r = len(est), 0, -2.0
    if n < 40:
        return 0.0
    me, mt = sum(est) / n, sum(true) / n
    de = [v - me for v in est]
    dtv = [v - mt for v in true]
    se = math.sqrt(sum(v * v for v in de))
    st = math.sqrt(sum(v * v for v in dtv))
    if se < 1e-9 or st < 1e-9:
        return 0.0
    for lag in range(0, min(20, n // 4) + 1):
        num = sum(de[i + lag] * dtv[i] for i in range(n - lag))
        r = num / (se * st)
        if r > best_r:
            best_r, best = r, lag
    return best * dt * 1000.0

fails = []
print("\n=== 加速度观测器精度验收 ===")
paths = sorted(glob.glob(os.path.join(outdir, "a_*_pd_opt.csv")))
# 防假绿：没有数据就直接失败。此前出现过「跑批全失败、零样本仍打印 PASS」的
# 情形——空列表让循环不执行，等于零判据全部通过。
if not paths:
    print("[FAIL] 未找到任何 alog 文件：跑批未产生数据，无法判定")
    sys.exit(1)
print(f"{'档位':8s} {'轴':6s} {'真值RMS':>8s} {'RMSE':>8s} {'相对':>7s} {'上限':>6s} {'滞后ms':>7s} {'判定':>4s}")
for path in paths:
    tag = os.path.basename(path)[2:-len("_pd_opt.csv")]
    rows = load(path)
    if len(rows) < 100:
        print(f"[FAIL] {tag}: 样本不足 {len(rows)} 行")
        fails.append(tag)
        continue
    dt = float(rows[1]["t"]) - float(rows[0]["t"])
    # 机动段：跳过起飞暂态
    act = [r for r in rows if float(r["t"]) > 8.0] or rows
    # 垂直大信号段：定高静默时真值仅 0.09，相对误差无意义
    big = [r for r in rows if abs(float(r["aup_true"])) > 0.3] or rows

    for name, seg, ae, at in (("水平N", act, "an_est", "an_true"),
                              ("水平E", act, "ae_est", "ae_true"),
                              ("垂直big", big, "aup_est", "aup_true")):
        est = [float(r[ae]) for r in seg]
        true = [float(r[at]) for r in seg]
        tr, er = rms(true), rmse(est, true)
        rel = er / tr * 100.0 if tr > 1e-6 else float("nan")
        lag = lag_ms(est, true, dt)
        key = ("水平", "all", tag) if name.startswith("水平") else ("垂直", "big", tag)
        lim = LIM.get(key)
        ok = True
        if lim is not None and not (rel < lim):
            ok = False
        if lag > LAG_MAX_MS:
            ok = False
        print(f"{tag:8s} {name:6s} {tr:8.3f} {er:8.3f} {rel:6.1f}% "
              f"{('%.0f' % lim) if lim else '-':>6s} {lag:7.1f} {'PASS' if ok else 'FAIL':>4s}")
        if not ok:
            fails.append(f"{tag}/{name}")

print()
if fails:
    print(f"[FAIL] 加速度观测器验收未通过：{', '.join(fails)}")
    sys.exit(1)
print("[PASS] 加速度观测器验收通过")
PY
RC=$?
if [ $RC -ne 0 ]; then
  echo "[FAIL] 精度判定未通过（退出码 $RC）" >&2
  exit 1
fi
if [ "$RUN_FAIL" -ne 0 ]; then
  echo "[FAIL] 有 $RUN_FAIL 个档位跑批未产生输出" >&2
  exit 1
fi
echo "[done] 产物目录：$OUT_DIR"