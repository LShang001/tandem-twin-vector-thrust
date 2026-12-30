/**
 * @file    fw_sil_stubs.cpp
 * @module  固件/宿主 SIL 桩（fw-tests：真实固件源码的链接替身）
 * @brief   为链接真实 src/flight_control.cpp + src/state_data.cpp 提供最小硬件/胶水符号
 * @details 被测：无（本文件是替身层，不是被测对象）。
 *          输入：无；处理：定义串口/SPI/I2C 全局对象、各传感器与日志类构造函数、
 *          以及导航/MAVLink 空实现；输出：可链接的目标文件。
 *          与真实硬件差异：所有外设方法为空实现或返回常量，不产生时序、不读写寄存器、
 *          不做 CRC 校验；SIL 主程序把状态直接注入 `state_data` 全局量。
 * @theory  N/A（替身代码，无控制/导航算法）
 * @frame   N/A（不解释姿态/位置；坐标系由注入方 fw_sil_main/fw_sil_env_main 负责）
 * @units   N/A（无物理量计算）
 * @note    替身只补齐链接所需的符号，任何“行为”断言都不能落在本文件上；
 *          若新增固件全局对象，需要在此补桩，否则 SIL 链接失败。
 * @see     TandemVec_FCS/test_host/fw_sil/fw_sil_main.cpp、
 *          TandemVec_FCS/test_host/fw_sil/fw_sil_env_main.cpp
 */
#include "state_data.h"
#include "flight_control.h"
#include "sensor_baro.h"
#include "rc_receiver.h"
#include "FailsafeLinkLossPlan.h"  // 断链判据与固件共用同一份实现（勿在本文件重写）
#include "ins_vibration_hf.h"      // InsHfVibrationMonitor（g_ins_hf_vibration 的定义需要完整类型）
#include <cstdio>
#include <ctime>

#ifdef _WIN32
// MinGW 的 libminmea 使用 timegm；MSVC 运行时对应 _mkgmtime。
extern "C" time_t timegm(struct tm *tm) { return _mkgmtime(tm); }
#endif
uint32_t g_sil_time_us = 0;  // 仿真虚拟时钟（由 SIL 主循环推进）
// delay() 时间推进钩子：默认空，保持既有 SIL 行为不变；全链路模式由主程序安装。
SilDelayHook g_sil_delay_hook = nullptr;
// ★全链路目标链接真实 navigation_task.cpp / main.cpp 时，以下三个符号由其提供。// 高频振动监测全局实例。固件里定义在 src/navigation_task.cpp:1012；
// 全链路目标若只链接 sensor_imu.cpp（不接导航任务），需要在这里补定义。
// ★FW_SIL_REAL_NAV 的构建链**一定**链接 navigation_task.cpp（定义在其 1012 行），
//   再补桩会 multiple definition（2026-11-29 修复：经典 SIL/直调库均因此编不过）。
#ifndef FW_SIL_REAL_LIBS
#ifndef FW_SIL_REAL_NAV
InsHfVibrationMonitor g_ins_hf_vibration;
#endif
#endif
HardwareSerial Serial;
SPIClass SPI;
TwoWire Wire;
#ifndef FW_SIL_REAL_IMU
// 真实 main.cpp 参与链接时该全局由其提供（src/main.cpp:103）。
Vector3 current_omega_dps_body_filtered(0.0, 0.0, 0.0);
#endif

#ifndef FW_SIL_REAL_IMU
// 真实导航任务参与链接时，该函数由 navigation_task.cpp 提供，避免重复定义。
// FW_SIL_REAL_NAV 构建链必链 navigation_task.cpp（定义在其 688 行）；只在
// 不接导航任务的最小 SIL（如 fw_sil_main）里才需要本桩。
#ifndef FW_SIL_REAL_NAV
void setNavigationOriginFromLlaRad(double, double, double) {}
#endif
#ifndef FW_SIL_REAL_NAV
// 室内气压相对高度/解锁收敛接口的桩（定义于真实 navigation_task.cpp）：
// 不接导航任务的纯控制律 SIL 返回 false/空操作，使 navReadyForGroundArm 退化为
// 原有通用 g_ekf_converged 判据，保持纯控制律测试与改前行为逐位一致。
bool indoorBaroRelativeHeightValid() { return false; }
bool indoorBaroRelativeArmReady() { return false; }
void resetIndoorBaroRelativeHeightOrigin() {}
#endif
#endif
// 全链路目标链接真实 src/sensor_baro.cpp；普通 SIL 从 plant 直接注入气压状态。
#ifndef FW_SIL_REAL_IMU
bool resetBaroAltitudeReference() { return false; }
#endif

// ★2026-11-12：flight_control.cpp GNC 前无条件调用 readIMUData() 排空 IMU ring
//   （2026-11-10 控制延迟修复新增）。SIL 不链接 sensor_imu.cpp，IMU 数据由
//   fw_sil_env_main 直接注入 IMU_Packet/icm_*，故此处为空操作替身（返回 true
//   表示数据就绪）。不补此桩则全机型 SIL 链接报 undefined reference to readIMUData()。
// ★全链路数字孪生：链接真实 src/sensor_imu.cpp 时必须定义 FW_SIL_REAL_IMU，
//   否则会与该文件里的真实实现重复定义。
#ifndef FW_SIL_REAL_IMU
bool readIMUData() { return true; }
#endif

// 普通 SIL 不链接 rc_receiver.cpp，这里提供链接替身。
// ★2026-10-31：断链/复链判据改为直接调用固件同一份实现
//   `include/FailsafeLinkLossPlan.h`（`rc_receiver.cpp::linkDownCallback` 也调用它）。
//   此前这里手抄旧判据（CH5>1500 && CH3>1100、CH3 落 988），与固件不同源 ——
//   真实导航 SIL 实际测到的是桩而不是固件行为，P1-2/P1-3 的修复在该 SIL 中不可见。
//   现在两边共用同一纯函数，编译器保证不会再次漂移。
// ★全链路目标链接真实 src/rc_receiver.cpp 时，这两个回调由其提供
//   （唯一真实实现），本桩必须让路，否则重复定义。
#ifndef FW_SIL_REAL_IMU
void linkUpCallback()
{
  isLinkUp = true;
  failsafe_in_flight = false;
}

void linkDownCallback()
{
  isLinkUp = false;

  bfs::failsafe::Inputs in;
  in.arm_us = raw_rc_values[bfs::failsafe::kChArm];
  in.throttle_us = raw_rc_values[bfs::failsafe::kChThrottle];
  in.estimated_height_m = estimated_height;

  const bfs::failsafe::Plan plan = bfs::failsafe::makeLinkLossPlan(in);
  failsafe_in_flight = plan.in_flight;
  for (int i = 0; i < RC_INPUT_MAX_CHANNELS; ++i)
  {
    raw_rc_values[i] = plan.channels[i];
  }
}
#endif  // FW_SIL_REAL_LIBS
// 真实 src/mavlink_bridge.cpp 提供该实现时不再保留本桩。
#ifndef FW_SIL_REAL_LIBS
void mavlinkSendStatustext(unsigned char, const char*) {}
#endif

// 全链路目标链接真实 lib/MagSensor/MagSensor.cpp 时，构造函数由其提供。
#ifndef FW_SIL_REAL_IMU
MagSensor::MagSensor() {}
#endif
// ★2026-11-01：state_data 的 IMU 已改为型号无关指针（ImuDevice*），SIL 不再
//   构造 ICM42688 对象，故删除该构造函数桩；保留会导致“ICM42688 未定义类型”
//   （头文件已不再被 state_data.h 引入）。
// Madgwick 由真实 lib/MadgwickAHRS-master 提供（SIL 需复现生产 AHRS，
// 不能再用空构造桩；否则 backup_ahrs_* 恒为 0，会伪造“姿态被拉平”）。
#ifndef FW_SIL_REAL_LIBS
W25N01GV::W25N01GV(SPIClass& bus, uint8_t cs)
    : _bus(bus), _cs(cs), _manId(0), _devId(0), _devId2(0), _present(false),
      _lastEcc(0), _lastProgErr(0) {}
#endif
// 全链路目标链接真实 lib/W25N01GV、lib/AnoComProtocol 时由其提供实现。
// FW_SIL_REAL_IMU 是"链接真实驱动/库"的统一开关（含 IMU、磁芯片、CRSF、NAND、
// 协议库、流量计），因为全链路目标一次性把这一层真实源码全部接进来。
#ifndef FW_SIL_REAL_LIBS
MTF02P::MTF02P() {}
LQS48_Flow::LQS48_Flow() {}
// W25N01GVLog 构造函数已在头文件内定义，桩只替代底层芯片。
AnoComProtocol::AnoComProtocol(Stream*) {}
#endif
// 全链路目标链接真实 lib/CrsfSerial 时由其提供构造。
#ifndef FW_SIL_REAL_LIBS
CrsfSerial::CrsfSerial(HardwareSerial& port, uint32_t baud)
    : _port(port), _crc(0xd5), _baud(baud), _lastReceive(0),
      _lastChannelsPacket(0), _linkIsUp(false), _passthroughBaud(0) {}
// 只有不链接接收机解析器的纯算法目标可以用桩。真实串口目标必须用库内的 DVB-S2 校验。
Crc8::Crc8(uint8_t) {}
uint8_t Crc8::calc(uint8_t*, uint8_t) { return 0; }
#endif
// 全链路目标链接真实磁芯片驱动（lib/IST8310、lib/QMC5883L）时，构造函数由其提供。
// ★这里用 IMU 级开关而不是 LIBS 级：fs_sensor 目标会链接真实磁库但不接 NAND/协议库。
#ifndef FW_SIL_REAL_IMU
IST8310::IST8310() {}
QMC5883L::QMC5883L() {}
#endif

// 参数注册表（ano_params.cpp）引用 sendData 回传 0xE1 应答；宿主直调库只读写
// 参数值、不跑协议收发，因此这里给空实现满足链接。
// ★链接真实 lib/AnoComProtocol 时不能保留本桩，否则与库实现重复定义。
#ifndef FW_SIL_REAL_LIBS
void AnoComProtocol::sendData(uint8_t, uint8_t, uint8_t *, uint16_t) {}
#endif
