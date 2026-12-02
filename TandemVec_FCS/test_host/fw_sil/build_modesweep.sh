#!/usr/bin/env bash
# ============================================================
# 飞行模式 × 控制指令 × 轨迹扫描 SIL：构建入口
#
# 链接：src/flight_control.cpp（真实固件控制律）+ src/state_data.cpp
# 入口：test_host/fw_sil/fw_sil_modesweep_main.cpp（五模块运行器 + 轨迹 CSV）
#
# 用法（TandemVec_FCS 目录）：
#   BIN_DIR=<ascii_dir> bash test_host/fw_sil/build_modesweep.sh
# 产物：$BIN_DIR/fw_sil_modesweep[.exe]；运行与绘图见 run_modesweep.py
# ============================================================
set -eu

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"
BIN_DIR="${BIN_DIR:-${TMPDIR:-/tmp}/tv_fcs_fw_sil}"
mkdir -p "$BIN_DIR"

INC="-Itest_host/fw_sil/stub -Iinclude -Isrc -Ilib/ImuAbstraction/src -Itest_host/stub"
INC="$INC -Ilib/navigation-main/src -Ilib/units/src -Ilib/AnoComProtocol -Ilib/MAVLink"
for d in $(find lib -maxdepth 2 -type d); do
  INC="$INC -I$d"
done

CXX="${CXX:-g++}"
OUT_BASE="$BIN_DIR/fw_sil_modesweep"

case "$(uname -s)" in
  MINGW*|MSYS*|CYGWIN*) PLAT_LIBS="-lws2_32 -lwinmm" ;;
  *)
    PLAT_LIBS=""
    if ! command -v "$CXX" >/dev/null 2>&1; then
      echo "[ERR] 没找到 $CXX。Windows 上请用 Git Bash 运行本脚本。" >&2
      exit 2
    fi
    ;;
esac

echo "== 编译模式扫描 SIL =="
$CXX -std=c++17 -O2 -DTANDEMVEC_FIRMWARE \
  -Wno-address-of-packed-member -Wno-psabi \
  $INC \
  src/flight_control.cpp \
  src/state_data.cpp \
  test_host/fw_sil/fw_sil_stubs.cpp \
  test_host/fw_sil/fw_sil_modesweep_main.cpp \
  lib/DPS310-Pressure-Sensor/src/Dps310.cpp \
  lib/DPS310-Pressure-Sensor/src/DpsClass.cpp \
  lib/MadgwickAHRS-master/src/MadgwickAHRS.cpp \
  $PLAT_LIBS \
  -o "$OUT_BASE"

OUT="$OUT_BASE"
if [ -f "$OUT_BASE.exe" ]; then OUT="$OUT_BASE.exe"; fi
echo "built: $OUT"
