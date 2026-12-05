#!/usr/bin/env bash
# 用 ASCII 盘符运行需要宿主 g++ 的命令（MinGW ld 不能写中文输出路径）
#
# 背景：本项目在中文路径下。实测 MinGW-W64 的 ld.exe 写非 ASCII 输出路径会报
#   `cannot open output file ...: Invalid argument`；读中文源文件、bash 重定向、
#   Python 写文件都正常。所以只有“链接产物落盘”这一步需要 ASCII 路径。
#
# 做法：把 <repo>/tmp 临时映射到一个空闲盘符（T..Z），导出 BIN_DIR=<盘符>:/<sub>，
#       命令结束后自动解除映射；中途被 kill 也会在下次运行时自愈（清理指向本仓库
#       tmp 的残留映射）。不会长期多出一个盘符。
#
# 用法（在仓库根目录）：
#   bash tools/with-ascii-bin.sh --sub runall -- bash TandemVec_FCS/test_host/run_all.sh
#   bash tools/with-ascii-bin.sh --sub matrix -- bash TandemVec_FCS/test_host/fw_sil/run_failsafe_matrix.sh
#   bash tools/with-ascii-bin.sh --sub demo -- bash -c 'echo "$BIN_DIR"; echo hi > "$BIN_DIR/x"'
#
# 选项：
#   --sub NAME   产物子目录名（默认取被调用命令的 basename）
#   --drive X    指定盘符（默认自动挑空闲的 T..Z）
#   --keep       保留映射（调试用；正常不要加，会留下盘符）
#
# 退出码：透传被调用命令；2=参数错误；4=没有可用盘符/映射失败。
set -eu

# PATH 卫生（2026-12-05）：Windows 的 App Execution Alias 目录里有同名 bash.exe，
# 那是 WSL 启动器。本脚本要 spawn 用户命令，命令里常写 `bash xxx`；PATH 顺序不
# 对就会静默掉回 WSL，而本脚本的 pwd -W 与 subst 在 WSL 下都不可用（表现为
# subst 收到 /mnt/d/... 路径直接失败）。用 cygpath 判断当前确实是 MSYS2/Cygwin
# 再清理，Linux/macOS 不动。
if command -v cygpath >/dev/null 2>&1; then
  PATH="$(printf '%s' "$PATH" | tr ':' '\n' | grep -v -i '/Microsoft/WindowsApps' | paste -sd: -)"
  export PATH
fi

# 跑在 WSL 里时直接拒跑：pwd -W 与 subst 都是 Windows 侧能力，WSL 两者都没有。
# 不这么做的话会先做一堆正常步骤、最后在 subst 上失败，报「subst T: -> /mnt/d/...
# 失败」这种看不出根因的错误（实测过）。
if [ -n "${WSL_DISTRO_NAME:-}" ] || grep -qi microsoft /proc/version 2>/dev/null; then
  echo "[ascii-bin] 检测到运行在 WSL 里。本脚本依赖 pwd -W 与 subst，必须在 Git Bash 下运行。" >&2
  echo "            Windows 用法: \"C:/Program Files/Git/bin/bash.exe\" -l \"$(basename "$0")\" ..." >&2
  echo "            或直接跑 py -3.12 tools/verify-all.py --include-sil（会自动选 Git Bash）。" >&2
  exit 4
fi

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
TARGET_WIN="$(cd "$ROOT/tmp" && pwd -W 2>/dev/null || printf '%s' "$ROOT/tmp")"
LOCK_PREFIX="$ROOT/tmp/.ascii-bin-lock-"
normpath() { printf '%s' "$1" | tr '\\' '/' | tr 'A-Z' 'a-z'; }
TARGET_NORM="$(normpath "$TARGET_WIN")"
SUB=""
WANT_DRIVE=""
KEEP=0

while [ $# -gt 0 ]; do
  case "$1" in
    --sub)   SUB="${2:?--sub 需要名称}"; shift 2 ;;
    --drive) WANT_DRIVE="${2:?--drive 需要盘符}"; WANT_DRIVE="${WANT_DRIVE%:}"; shift 2 ;;
    --keep)  KEEP=1; shift ;;
    --)      shift; break ;;
    -h|--help) sed -n '2,26p' "$0"; exit 0 ;;
    *) break ;;
  esac
done

if [ $# -eq 0 ]; then
  echo "用法: bash tools/with-ascii-bin.sh [--sub NAME] [--drive X] -- <命令...>" >&2
  exit 2
fi

# 自愈：清理指向本仓库 tmp 的残留映射（上次被 kill -9 / 中途崩溃留下）。
# 若该盘符的锁文件仍指向活着的进程，说明另一个包装器正在用，不能抢。
subst 2>/dev/null | sed -n 's/^\([A-Za-z]\):.*=> *\(.*\)$/\1|\2/p' |
while IFS='|' read -r drv path; do
  if [ "$(normpath "$path")" = "$TARGET_NORM" ]; then
    lock="${LOCK_PREFIX}${drv}"
    if [ -f "$lock" ] && kill -0 "$(cat "$lock" 2>/dev/null)" 2>/dev/null; then
      continue
    fi
    MSYS2_ARG_CONV_EXCL='*' subst "$drv:" /D >/dev/null 2>&1 || true
    rm -f "$lock"
  fi
done

# 选盘符：优先指定值，否则 T..Z 里第一个未占用的。
DRIVE=""
if [ -n "$WANT_DRIVE" ]; then
  if [ -e "$WANT_DRIVE:/" ]; then
    echo "[ascii-bin] 盘符 $WANT_DRIVE: 已被占用（subst 或物理盘），换一个" >&2
  else
    DRIVE="$WANT_DRIVE"
  fi
fi
if [ -z "$DRIVE" ]; then
  for d in T U V W X Y Z; do
    if [ ! -e "$d:/" ]; then DRIVE="$d"; break; fi
  done
fi
if [ -z "$DRIVE" ]; then
  echo "[ascii-bin] T..Z 都已被占用，无法建立 ASCII 映射" >&2
  exit 4
fi

if ! MSYS2_ARG_CONV_EXCL='*' subst "$DRIVE:" "$TARGET_WIN" >/dev/null 2>&1; then
  echo "[ascii-bin] subst $DRIVE: -> $TARGET_WIN 失败" >&2
  exit 4
fi
# 锁文件：让并发的另一个包装器知道这个盘符有人正在用（自愈时跳过）。
printf '%s\n' "$$" > "${LOCK_PREFIX}${DRIVE}"

if [ -z "$SUB" ]; then
  SUB="$(basename "${1%%/}")"
  SUB="${SUB:-bin}"
fi
export BIN_DIR="$DRIVE:/$SUB"
mkdir -p "$BIN_DIR"

cleanup() {
  rm -f "${LOCK_PREFIX}${DRIVE}"
  if [ "$KEEP" = "0" ]; then
    MSYS2_ARG_CONV_EXCL='*' subst "$DRIVE:" /D >/dev/null 2>&1 || true
  fi
}
trap cleanup EXIT INT TERM

echo "[ascii-bin] $DRIVE: -> $TARGET_WIN；BIN_DIR=$BIN_DIR" >&2
set +e
"$@"
rc=$?
set -e
exit "$rc"
