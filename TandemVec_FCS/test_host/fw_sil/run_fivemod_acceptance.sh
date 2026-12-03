#!/usr/bin/env bash
# ============================================================
# 五模块公共运行器（sil_runner.h）验收
#
# 目的：2026-12-03 把 6 个 SIL 入口的手抄循环收敛到 sil_runner.h 之后，架构层有
#   tools/check-sil-runner.py 守卫，但「重构没有改变行为」此前没有任何数值判据。
#   本脚本补上：
#   ① 结构守卫实跑（入口必须走 runSilLoop，固件调用顺序与次数由运行器保证）
#   ② 六个闭环入口全部构建通过
#   ③ 确定性：无外部输入的入口同参数连跑两次，stdout 逐字节相同
#   ④ 不变量：退出码 0、无 NaN、解锁成立
#   ⑤ 基线：与既有三机型判据同源（定高 10±0.2 m、手动 roll 峰 4..8°）
#
# ★ guidance 入口不参与确定性判定：它有 UDP 外部输入 + 实时节流（Sleep 4 ms），
#   两次运行不可能逐字节相同。它的数值行为由 run_trajplan_acceptance.sh /
#   run_tracker_acceptance.sh / run_robustness_acceptance.sh 三套验收驱动，
#   本脚本对它只要求「构建通过 + 空跑无 NaN」。
#
# 用法（TandemVec_FCS 目录）：
#   bash test_host/fw_sil/run_fivemod_acceptance.sh
# 依赖：g++（CXX 可覆盖）、py -3.12（PYTHON_BIN 可覆盖）
# 自证可失败：ALT_TOL=0.001 bash test_host/fw_sil/run_fivemod_acceptance.sh
#   （把定高容差收紧到 1 mm，必须报 FAIL 并退出 1）
# 退出码：0=全部通过；1=有失败项
# ============================================================
set -u
cd "$(dirname "$0")/../.." || exit 1
ROOT="$(pwd)"
BIN_DIR="${BIN_DIR:-tmp/fivemod_bin}"
OUT_DIR="${OUT_DIR:-tmp/fivemod}"
ALT_TOL="${ALT_TOL:-0.2}"
PY="${PYTHON_BIN:-py -3.12}"
CXX="${CXX:-g++}"
export BIN_DIR CXX
mkdir -p "$BIN_DIR" "$OUT_DIR"

fail=0
declare -a RESULTS=()
add() {
  RESULTS+=("$1")
  case "$1" in
    FAIL*) fail=1 ;;
  esac
}

echo "======== 0/5 结构守卫 ========"
if $PY ../tools/check-sil-runner.py > "$OUT_DIR/runner_guard.log" 2>&1; then
  add "PASS  结构守卫：入口全部走 runSilLoop，固件调用顺序与次数由 sil_runner.h 保证"
else
  add "FAIL  结构守卫未通过（见 $OUT_DIR/runner_guard.log）"
fi

echo "======== 1/5 构建 + 首跑（复用既有 build_and_run 脚本，不另抄编译参数）========"
build_one() {
  local tag="$1"; shift
  local script="$1"; shift
  if bash "$script" "$@" > "$OUT_DIR/build_$tag.log" 2>&1; then
    add "PASS  构建+首跑 $tag"
  else
    add "FAIL  构建或首跑失败 $tag（见 $OUT_DIR/build_$tag.log）"
  fi
}
build_one main      test_host/fw_sil/build_and_run.sh
build_one singleedf test_host/fw_sil/build_and_run_singleedf.sh
build_one failsafe  test_host/fw_sil/build_and_run_failsafe.sh
build_one modesweep test_host/fw_sil/build_modesweep.sh
build_one env       test_host/fw_sil/build_and_run_env.sh
build_one guidance  test_host/fw_sil/build_and_run_guidance.sh 7001 7002

resolve() {
  local b="$1"
  if [ -x "$b.exe" ]; then echo "$b.exe"
  elif [ -x "$b" ]; then echo "$b"
  else echo ""
  fi
}
MAIN="$(resolve "$BIN_DIR/fw_sil")"
SEDF="$(resolve "$BIN_DIR/fw_sedf")"
FS="$(resolve "$BIN_DIR/fw_failsafe")"
MS="$(resolve "$BIN_DIR/fw_sil_modesweep")"
ENVB="$(resolve "$BIN_DIR/fw_env")"
GD="$(resolve "$BIN_DIR/fw_sil_guidance")"

echo "======== 2/5 确定性（同参数连跑两次，stdout 逐字节比对）========"
run_twice() {
  local tag="$1"; shift
  local bin="$1"; shift
  if [ -z "$bin" ]; then
    add "FAIL  $tag：找不到可执行文件（构建失败）"
    return
  fi
  "$bin" "$@" > "$OUT_DIR/${tag}_a.log" 2>&1
  local rc_a=$?
  "$bin" "$@" > "$OUT_DIR/${tag}_b.log" 2>&1
  local rc_b=$?
  if [ "$rc_a" -ne 0 ] || [ "$rc_b" -ne 0 ]; then
    add "FAIL  $tag：退出码 a=$rc_a b=$rc_b（数值失效或崩溃）"
    return
  fi
  if cmp -s "$OUT_DIR/${tag}_a.log" "$OUT_DIR/${tag}_b.log"; then
    add "PASS  $tag：两次运行 stdout 逐字节相同"
  else
    add "FAIL  $tag：两次运行输出不同（非确定性）"
  fi
}
run_twice main_hover      "$MAIN"
run_twice main_manual     "$MAIN" --manual
run_twice singleedf_hover "$SEDF"
run_twice singleedf_manual "$SEDF" --manual
run_twice failsafe        "$FS"
run_twice modesweep_hover "$MS" hover 35 "$OUT_DIR/ms_hover.csv"
run_twice env_default     "$ENVB"

echo "======== 3/5 不变量 + 基线判定 ========"
$PY - "$OUT_DIR" "$ALT_TOL" <<'PYEOF'
import os
import re
import sys

out = sys.argv[1]
tol = float(sys.argv[2])
fails = []


def read(tag):
    p = os.path.join(out, tag + "_a.log")
    if not os.path.isfile(p):
        return None
    with open(p, encoding="utf-8", errors="replace") as fh:
        return fh.read()


# ★ 允许 = 之后有空格：fw_sil_main / fw_sil_singleedf 用 %6.2f / %7.2f 打印，
#   正数会被补空格（"alt= 10.00"）。只写 alt=(-?…) 会漏掉所有正数行、只匹配到
#   负值行——2026-12-04 首跑因此把 10.00 读成 -10.3 而误报 FAIL（确定性比对全过）。
def last_num(text, key):
    m = re.findall(r"(?:^|\s)" + re.escape(key) + r"=\s*(-?[0-9.]+)", text)
    return float(m[-1]) if m else None


def peak_abs(text, key):
    vals = [abs(float(v)) for v in re.findall(r"(?:^|\s)" + re.escape(key) + r"=\s*(-?[0-9.]+)", text)]
    return max(vals) if vals else None


def has_nan(text):
    return re.search(r"(?<![A-Za-z])nan(?![A-Za-z])", text, re.IGNORECASE) is not None


def require(cond, msg):
    if not cond:
        fails.append(msg)


TAGS = ["main_hover", "main_manual", "singleedf_hover", "singleedf_manual",
        "failsafe", "modesweep_hover", "env_default"]
texts = {t: read(t) for t in TAGS}
for t, txt in texts.items():
    if txt is None:
        fails.append(f"{t}: 缺少运行日志（未跑起来）")
        continue
    require(not has_nan(txt), f"{t}: 输出里出现 NaN")

# 定高基线：末高度 10±tol 且已解锁
for tag in ("main_hover", "singleedf_hover"):
    txt = texts.get(tag)
    if not txt:
        continue
    alt = last_num(txt, "alt")
    unlock = last_num(txt, "unlock")
    require(alt is not None and abs(alt - 10.0) <= tol,
            f"{tag}: 末高度 {alt} 不在 10±{tol} m")
    require(unlock == 1.0, f"{tag}: 未解锁（unlock={unlock}）")

# 手动阶跃：roll 峰 4..8°（手动油门直通不控高，不判高度）
for tag in ("main_manual", "singleedf_manual"):
    txt = texts.get(tag)
    if not txt:
        continue
    pk = peak_abs(txt, "roll")
    require(pk is not None and 4.0 <= pk <= 8.0,
            f"{tag}: roll 峰 {pk}° 不在 4..8°")

# 模式扫描悬停：末高度 10±tol、mode=2（AUTO_ALTITUDE）、arm=1
txt = texts.get("modesweep_hover")
if txt:
    alt = last_num(txt, "alt")
    mode = last_num(txt, "mode")
    arm = last_num(txt, "arm")
    require(alt is not None and abs(alt - 10.0) <= tol,
            f"modesweep_hover: 末高度 {alt} 不在 10±{tol} m")
    require(mode == 2.0, f"modesweep_hover: 末模式 {mode} 不是 AUTO_ALTITUDE(2)")
    require(arm == 1.0, f"modesweep_hover: 未解锁（arm={arm}）")

# 断链保护：入口自带逐场景判定
txt = texts.get("failsafe")
if txt:
    require("[FAIL]" not in txt, "failsafe: 出现 [FAIL] 场景")
    require("全部通过" in txt, "failsafe: 未见「全部通过」")

# env 默认路径（runner + 固定 seed）
txt = texts.get("env_default")
if txt:
    require("[fw_sil_env]" in txt, "env_default: 未见 [fw_sil_env] 汇总行")
    fa = last_num(txt, "final_alt")
    require(fa is not None, "env_default: 汇总行缺 final_alt")

print()
print(f"{'检查项':28s} {'实测':>12s}  判定")
for tag in TAGS:
    txt = texts.get(tag)
    if not txt:
        print(f"{tag:28s} {'(无日志)':>12s}  FAIL")
        continue
    alt = last_num(txt, "alt")
    pk = peak_abs(txt, "roll")
    shown = f"alt={alt}" if alt is not None else (f"roll峰={pk}" if pk is not None else "-")
    bad = [f for f in fails if f.startswith(tag + ":")]
    print(f"{tag:28s} {shown:>12s}  {'FAIL' if bad else 'PASS'}")

print()
if fails:
    for f_ in fails:
        print("[FAIL] " + f_)
    sys.exit(1)
print("[PASS] 五模块验收通过：结构守卫 + 六入口构建 + 确定性 + 不变量 + 基线")
PYEOF
rc=$?
if [ "$rc" -ne 0 ]; then
  fail=1
fi

echo "======== 4/5 guidance 入口（只判构建与空跑无 NaN）========"
if [ -n "$GD" ]; then
  if grep -qiE "(^|[^A-Za-z])nan([^A-Za-z]|$)" "$OUT_DIR/build_guidance.log"; then
    add "FAIL  guidance：空跑输出出现 NaN"
  else
    add "PASS  guidance：构建通过且 60 s 空跑无 NaN（确定性不判，理由见脚本头）"
  fi
else
  add "FAIL  guidance：找不到可执行文件"
fi

echo
echo "======== 5/5 汇总 ========"
for line in "${RESULTS[@]}"; do
  echo "$line"
done
echo
if [ "$fail" = "0" ]; then
  echo "=== 五模块运行器验收全部通过 ==="
else
  echo "=== 存在失败项，见上方 FAIL 行 ==="
fi
exit "$fail"
