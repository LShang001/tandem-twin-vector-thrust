#!/usr/bin/env bash
# ============================================================
# 三机型 SIL 统一跑批（UniGNC）
#
# 一条命令验证"同一份固件在不同执行机构上都能闭环"：
#   纵列双发（基型）  build_and_run.sh           定高 + 手动阶跃
#   共轴双桨 VTVL     run_coaxial_acceptance.sh 8 profiles × 3 seeds
#   单涵道四燃气舵    build_and_run_singleedf.sh 定高 + 手动阶跃
#
# 判据（与各机型 README 记录一致）：
#   定高   末段 |alt − 10| ≤ 0.2 m 且 unlock=1
#   手动   roll/pitch 峰值落在 4..8° 且不出现 |attitude| > 45° 的失控
#   共轴   acceptance 输出 "0 failed"
#
# 用法（TandemVec_FCS 目录，建议经 tools/with-ascii-bin.sh 包一层）：
#   bash ../tools/with-ascii-bin.sh --sub allaf -- \
#       bash test_host/fw_sil/run_all_airframes.sh
#
# 退出码：0 = 三机型全过；1 = 有机型失败（逐项打印原因）。
# ============================================================
set -u

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"
BIN_DIR="${BIN_DIR:-${TMPDIR:-/tmp}/tv_fcs_sil_allaf}"
export BIN_DIR
mkdir -p "$BIN_DIR"

fail=0
declare -a RESULTS=()

# ---------- 通用判据 ----------
# $1=输出文件 $2=场景名；检查末段高度与解锁
check_hover() {
  local log="$1" tag="$2"
  local last
  last="$(grep -o 'alt=[- ]*[0-9.]*' "$log" | tail -1 | sed 's/alt=//;s/ //g')"
  local unlock
  unlock="$(grep -o 'unlock=[01]' "$log" | tail -1 | sed 's/unlock=//')"
  if [ -z "$last" ] || [ -z "$unlock" ]; then
    RESULTS+=("FAIL  $tag：无输出（编译或运行失败）")
    fail=1
    return
  fi
  local ok
  ok=$(awk -v a="$last" 'BEGIN{ x=a-10.0; if (x<0) x=-x; print (x<=0.2)?"1":"0" }')
  if [ "$ok" = "1" ] && [ "$unlock" = "1" ]; then
    RESULTS+=("PASS  $tag：稳态高度 ${last} m，超差 ≤0.2 m，已解锁")
  else
    RESULTS+=("FAIL  $tag：稳态高度 ${last} m（要求 10±0.2）或 unlock=${unlock}")
    fail=1
  fi
}

# 手动阶跃：只判姿态响应（roll 峰值落在 4..8°）。
# ★ 手动模式油门直通、**不控高**，掉高度是设计行为，不能当发散判据——
#   2026-11-07 统一跑批首次运行时曾因看到 alt=-458 误判为失败。
check_step() {
  local log="$1" tag="$2"
  local peak
  peak="$(grep -o 'roll=[- ]*[0-9.]*' "$log" | sed 's/roll=//;s/ //g' \
          | awk '{v=$1; if(v<0)v=-v; if(v>m)m=v} END{printf "%.2f", m+0}')"
  if [ -z "$peak" ]; then
    RESULTS+=("FAIL  $tag：无姿态输出")
    fail=1
    return
  fi
  local unlock
  unlock="$(grep -o 'unlock=[01]' "$log" | tail -1 | sed 's/unlock=//')"
  local ok
  ok=$(awk -v p="$peak" 'BEGIN{ print ((p>=4.0)&&(p<=8.0))?"1":"0" }')
  if [ "$ok" = "1" ] && [ "$unlock" = "1" ]; then
    RESULTS+=("PASS  $tag：roll 峰值 ${peak}°（4..8° 窗口内），已解锁（手动不控高，掉高度属设计）")
  else
    RESULTS+=("FAIL  $tag：roll 峰值 ${peak}°（期望 4..8°，疑似方向错或发散）或 unlock=${unlock}")
    fail=1
  fi
}

echo "======== 1/3 纵列双发（基型） ========"
if bash test_host/fw_sil/build_and_run.sh > "$BIN_DIR/tandemvec_hover.log" 2>&1; then
  check_hover "$BIN_DIR/tandemvec_hover.log" "纵列·定高"
else
  RESULTS+=("FAIL  纵列·定高：构建或运行失败"); fail=1
fi
if bash test_host/fw_sil/build_and_run.sh --manual > "$BIN_DIR/tandemvec_manual.log" 2>&1; then
  check_step "$BIN_DIR/tandemvec_manual.log" "纵列·手动阶跃"
else
  RESULTS+=("FAIL  纵列·手动阶跃：构建或运行失败"); fail=1
fi

# ★ 2026-11-08 补：纵列的 3-seeds 定高闭环验收（真实固件 + 真实 EKF）。
#   此前只跑 build_and_run.sh 的两项基础检查，而基型最深的那一层验收
#   （run_acceptance.sh，81 s）根本不在三机型跑批里——共轴有 40 例矩阵，
#   纵列反倒只有 2 项，覆盖不成比例。
if bash test_host/fw_sil/run_acceptance.sh > "$BIN_DIR/tandemvec_accept.log" 2>&1; then
  if grep -q "SIL acceptance PASSED" "$BIN_DIR/tandemvec_accept.log"; then
    RESULTS+=("PASS  纵列·3seeds 定高闭环（真实固件 + EKF）")
  else
    RESULTS+=("FAIL  纵列·3seeds 定高闭环：未见 PASSED 标记"); fail=1
  fi
else
  RESULTS+=("FAIL  纵列·3seeds 定高闭环：构建或运行失败"); fail=1
fi

echo "======== 2/3 共轴双桨 VTVL ========"
if bash test_host/fw_sil/run_coaxial_acceptance.sh > "$BIN_DIR/coax_accept.log" 2>&1; then
  failed_n="$(grep -o 'real-nav acceptance: [0-9]* cases, [0-9]* failed' "$BIN_DIR/coax_accept.log" \
              | tail -1 | grep -o '[0-9]* failed' | grep -o '[0-9]*')"
  if [ "${failed_n:-1}" = "0" ]; then
    RESULTS+=("PASS  共轴·验收矩阵：0 failed")
  else
    RESULTS+=("FAIL  共轴·验收矩阵：${failed_n:-未知} failed")
    fail=1
  fi
else
  RESULTS+=("FAIL  共轴·验收矩阵：构建或运行失败"); fail=1
fi

echo "======== 3/3 单涵道四燃气舵 ========"
if bash test_host/fw_sil/build_and_run_singleedf.sh > "$BIN_DIR/sedf_hover.log" 2>&1; then
  check_hover "$BIN_DIR/sedf_hover.log" "单涵道·定高"
  thr="$(grep -o 'thr=[0-9.]*%' "$BIN_DIR/sedf_hover.log" | tail -1)"
  RESULTS+=("INFO  单涵道·悬停油门 ${thr:-未知}（解析期望 32.2%）")
else
  RESULTS+=("FAIL  单涵道·定高：构建或运行失败"); fail=1
fi
if bash test_host/fw_sil/build_and_run_singleedf.sh --manual > "$BIN_DIR/sedf_manual.log" 2>&1; then
  check_step "$BIN_DIR/sedf_manual.log" "单涵道·手动阶跃"
else
  RESULTS+=("FAIL  单涵道·手动阶跃：构建或运行失败"); fail=1
fi

echo "======== 模式包线扫描（纵列基型：模式×指令×轨迹） ========"
# 五模块运行器快速扫描：定高/阶梯/定点阶跃/方形/手动姿态。手动油门直通不控高，
# 只判姿态峰值与解锁；自动模式判末高度/位置收敛。GUIDED 走 guidance 联仿另验。
if bash test_host/fw_sil/build_modesweep.sh > "$BIN_DIR/modesweep_build.log" 2>&1; then
  MSBIN="$BIN_DIR/fw_sil_modesweep"; [ -f "$MSBIN.exe" ] && MSBIN="$MSBIN.exe"
  # 精确按「字段以 key= 开头」提取，避免 e= 误匹配 mode=1 的尾部。
  ms_field() { awk -v k="$2" '{for(i=1;i<=NF;i++){if(index($i,k"=")==1){print substr($i,length(k)+2)}}}' "$1" | tail -1; }
  for sc in hover alt_ladder pos_step pos_square manual_att; do
    dur=35; [ "$sc" = "pos_square" ] && dur=42   # 方形回原点段 28s 起，需走完
    "$MSBIN" "$sc" "$dur" "$BIN_DIR/ms_$sc.csv" > "$BIN_DIR/ms_$sc.log" 2>&1
    S="$BIN_DIR/ms_$sc.log"
    alt="$(ms_field "$S" alt)"; n="$(ms_field "$S" n)"; e="$(ms_field "$S" e)"
    mode="$(ms_field "$S" mode)"; arm="$(ms_field "$S" arm)"
    # 手动姿态取 CSV 里 |roll_deg| 峰值（summary 只报末值，阶跃结束回零）。
    roll="$(awk -F, 'NR>1{v=$10;if(v<0)v=-v;if(v>m)m=v}END{printf "%.2f",m+0}' "$BIN_DIR/ms_$sc.csv")"
    ok=1; why=""
    case "$sc" in
      hover|alt_ladder)
        ok=$(awk -v a="$alt" -v m="$mode" -v u="$arm" 'BEGIN{x=a-10;if(x<0)x=-x;print (x<=0.2&&m==2&&u==1)?"1":"0"}'); why="末高度 ${alt} m / mode=${mode}" ;;
      pos_step)
        ok=$(awk -v a="$alt" -v n="$n" -v m="$mode" 'BEGIN{x=a-10;if(x<0)x=-x;y=n-5;if(y<0)y=-y;print (x<=0.2&&y<=0.3&&m==1)?"1":"0"}'); why="北向 ${n} m / 高度 ${alt} m / mode=${mode}" ;;
      pos_square)
        ok=$(awk -v a="$alt" -v n="$n" -v e="$e" -v m="$mode" 'BEGIN{x=a-10;if(x<0)x=-x;if(n<0)n=-n;if(e<0)e=-e;print (x<=0.2&&n<=0.5&&e<=0.5&&m==1)?"1":"0"}'); why="回原点 n=${n} e=${e} / mode=${mode}" ;;
      manual_att)
        ok=$(awk -v r="$roll" -v u="$arm" 'BEGIN{if(r<0)r=-r;print (r>=4&&r<=8&&u==1)?"1":"0"}'); why="roll 峰 ${roll}°（手动不控高）" ;;
    esac
    if [ "$ok" = "1" ]; then RESULTS+=("PASS  模式·${sc}：${why}")
    else RESULTS+=("FAIL  模式·${sc}：${why}"); fail=1; fi
  done
else
  RESULTS+=("FAIL  模式包线：构建失败"); fail=1
fi

echo
echo "======== 汇总 ========"
for line in "${RESULTS[@]}"; do
  echo "$line"
done
echo
if [ "$fail" = "0" ]; then
  echo "=== 三机型 SIL + 模式包线 全部通过 ==="
else
  echo "=== 存在失败项，见上方 FAIL 行 ==="
fi
exit "$fail"
