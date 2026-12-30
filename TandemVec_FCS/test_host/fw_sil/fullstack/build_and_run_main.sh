#!/usr/bin/env bash
# ============================================================
# 全链路数字孪生 · 阶段 P2：真实 main.cpp 初始化与主循环
#
# 链接 11 个固件源文件（含 main.cpp / navigation_task.cpp / sensor_imu.cpp /
# communication.cpp 等），只替换最底层 SPI 与时钟。
#
# 用法（仓库根目录）：
#   bash TandemVec_FCS/test_host/fw_sil/fullstack/build_and_run_main.sh
# ============================================================
set -eu
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "$ROOT" || exit 2

export BIN_DIR="${BIN_DIR:-/tmp/unignc_fullstack}"
export OBJ_NAME=fs_main
export INC="-Itest_host/fw_sil/stub -Iinclude -Isrc -Itest_host/stub"
for d in $(find lib -maxdepth 2 -type d); do
  INC="$INC -I$d"
done
export INC
export CXXFLAGS="-std=c++17 -O0 -g -DTANDEMVEC_FIRMWARE -DBFS_REAL_UBX -DFW_SIL_REAL_IMU -DFW_SIL_REAL_LIBS \
 -DARDUINO=10819 -Wno-address-of-packed-member -Wno-psabi \
 -DEIGEN_DONT_VECTORIZE -DEIGEN_DONT_PARALLELIZE \
 -DBFS_TASK_FRACTIONAL_INTERVALS -DBFS_DISABLE_IWDG"
case "$(uname -s)" in
  MINGW*|MSYS*|CYGWIN*)
    # MinGW 默认位域布局会改变 CRSF 净荷，普通 COFF 的节数也装不下导航调试符号。
    CXXFLAGS="$CXXFLAGS -mno-ms-bitfields -Wa,-mbig-obj"
    ;;
esac

case "${1:-}" in
  --pilot-hil|--s05)
    # 专门构建双串口宿主桥。由 tools/hil/check_pilot_loop.py 驱动，不能在真板上注入遥控。
    export OBJ_NAME=fs_pilot
    CXXFLAGS="$CXXFLAGS -g0 -DBFS_COAXIAL_VTVL -DBFS_DBG_USB_SERIAL8 -DBFS_ANOCOM_ON_USB -DBFS_LINKHUB_MISSION -DBFS_UNIFIED_RUN_MODE"
    if [ "$1" = --s05 ]; then
      # 和共轴统一镜像相同的量测外推、GNSS 标称延迟及协方差精度，避免只测宿主整状态回放。
      export OBJ_NAME=fs_s05
      CXXFLAGS="$CXXFLAGS -DBFS_NAVIGATION_EMBEDDED_DISABLE_GNSS_DELAY_REPLAY=1 -DBFS_NAVIGATION_GNSS_MEAS_EXTRAPOLATE=1 -DBFS_NAVIGATION_GNSS_DELAY_S=0.12f -DBFS_NAVIGATION_EMBEDDED_FLOAT_COVARIANCE=1"
    fi
    ;;
  "") ;;
  *) echo "Usage: $0 [--pilot-hil|--s05]" >&2; exit 2 ;;
esac
OUTPUT=$(bash test_host/fw_sil/fullstack/build_incremental.sh "$OBJ_NAME" \
  src/main.cpp \
  src/gnss_receiver.cpp \
  src/state_data.cpp \
  src/task_scheduler.cpp \
  src/navigation_task.cpp \
  src/sensor_imu.cpp \
  src/sensor_imu_init.cpp \
  src/imu_factory.cpp \
  src/sensor_peripheral.cpp \
  src/sensor_baro.cpp \
  src/communication.cpp \
  src/elrs_telemetry.cpp \
  src/ano_params.cpp \
  src/ano_vars.cpp \
  src/flight_control.cpp \
  src/ubx_config.cpp \
  src/mavlink_bridge.cpp \
  src/mavlink_rc.cpp \
  src/rc_receiver.cpp \
  src/rc_mav_telem.cpp \
  lib/ublox-main/src/ubx.cpp \
  lib/ublox-main/src/minmea.c \
  lib/AnoComProtocol/AnoComProtocol.cpp \
  lib/CrsfSerial/CrsfSerial.cpp \
  lib/crc8/crc8.cpp \
  lib/crsf/crsf.cpp \
  lib/crsf/common_rc.cpp \
  lib/units/src/convang.cpp \
  lib/W25N01GV/src/W25N01GV.cpp \
  lib/W25N01GV/src/W25N01GV_log.cpp \
  lib/ICM42688/src/ICM42688.cpp \
  lib/ICM42688/src/ICM42688_ImuDevice.cpp \
  lib/DPS310-Pressure-Sensor/src/Dps310.cpp \
  lib/DPS310-Pressure-Sensor/src/DpsClass.cpp \
  lib/MadgwickAHRS-master/src/MadgwickAHRS.cpp \
  lib/MagSensor/MagSensor.cpp \
  lib/IST8310/IST8310.cpp \
  lib/QMC5883L/QMC5883L.cpp \
  lib/LQS48_Flow/LQS48_Flow.cpp \
  lib/MTF02P/MTF02P.cpp \
  test_host/fw_sil/fw_sil_stubs.cpp \
  test_host/fw_sil/fullstack/fs_peripheral_stubs.cpp \
  test_host/fw_sil/fullstack/fs_main_main.cpp)

if [ "$OBJ_NAME" = fs_pilot ] || [ "$OBJ_NAME" = fs_s05 ]; then
  echo "$OUTPUT"
  exit 0
fi
if command -v timeout >/dev/null 2>&1; then timeout 120 "$OUTPUT"; else "$OUTPUT"; fi
