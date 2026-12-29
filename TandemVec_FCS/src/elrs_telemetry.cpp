/**
 * @file    elrs_telemetry.cpp
 * @module  固件/通信/ELRS 遥测
 * @brief   将飞控状态编码为 CRSF 传感器帧并非阻塞发送
 * @details 调度器调用各传感器回传入口；本模块检查 CRSF 协议所有权与 TX 缓冲，
 *          编码所需状态后提交给 CrsfSerial。无缓冲时跳过整帧并累计诊断计数。
 *          帧频率由 main.cpp 注册周期决定，内容与协议缩放沿用原实现。
 * @theory  N/A（CRSF 协议编码）
 * @ref     elrs_telemetry.h；include/ElrsFlightModeText.h
 * @frame   姿态字段由 FRD 姿态状态编码，GNSS 地速按 NED 北/东分量计算
 * @units   物理字段缩放见各回传函数，时间 ms，TX 空间 bytes
 * @see     communication.cpp（CRSF 遥控与链路状态）、main.cpp（任务周期）
 */
#include "elrs_telemetry.h"

#include "rc_receiver.h"
#include "rc_position.h"
#include "CrsfTelemetryPayload.h"
#include "FlyingRcIna226.h"
#include "ElrsFlightModeText.h"
#include "math_utils.h"
#include "navigation_task.h"
#include "state_data.h"

#include <math.h>

static uint32_t elrs_tx_skipped = 0;
static ElrsTxStats s_tx;
const ElrsTxStats &elrsTxStats() { return s_tx; }

// 各任务先检查完整线帧可用空间，单线程提交。只统计送入 UART 队列的帧，不把跳帧算成功。
static void sendSensor(uint8_t type,const void *data,uint8_t size,uint32_t &count)
{
  if (crsf.getPassthroughMode()) { ++elrs_tx_skipped;return; }
  crsf.queuePacket(type,data,size);
  ++count;
  s_tx.bytes+=size+4u;
}
static constexpr uint32_t kElrsModeKeepaliveMs = 1000;
static constexpr uint32_t kElrsGpsInvalidIntervalMs = 1000;

uint32_t elrsTelemetryTxSkipCount()
{
  return elrs_tx_skipped;
}

/**
 * @brief ELRS 电池数据回传任务 (25Hz)
 *
 * 将电池电压/电流映射到 CRSF BATTERY_SENSOR 协议字段，遥控器电量显示。
 * - voltage   = 电压 mV / 100 (协议实际单位 0.1V，EdgeTX precision=1)
 * - current   = 放电电流 (0.1A)，累计耗电量 mAh，未接入时保持 0
 * - remaining = 电池剩余百分比 — 需容量监测，未接入时保持 0
 *
 * 数据源：INA226 新鲜样本或 ADC_BATT (PC5) 电压，见 updateBatteryMonitor()。
 * 注：2026-08-08 移除原氧压映射（液体火箭项目遗留，不适用于当前电动 VTOL）。
 * 注：CRSF 协议头注释 "mv*100" 为过时错误注释，EdgeTX/ELRS 实际按 0.1V 解释
 *     （EdgeTX crossfire.cpp: CS(...,UNIT_VOLTS,1)，precision=1 → 显示值 = 原始值/10）。
 */
void sendElrsBatteryData()
{
  if (!crsfTelemetryAllowed()) { return; }  // MAVLink 模式下 CRSF 遥测让位（见 rcMavTelemLoop）
  // 非阻塞保护：Serial1 (ELRS) TX 缓冲不足时跳过本帧，避免阻塞控制环。
  // CRSF BATTERY_SENSOR 帧净荷 8 字节 + 帧头/CRC 共 12 字节，保守上限 20 字节。
  if (Serial1.availableForWrite() < 20)
  {
    elrs_tx_skipped++;
    return;
  }

  const auto battery = flyingrc::batteryFrame();
  const auto payload = bfs::crsf::batteryPayload(
      battery.mv, battery.deci_a, constrain(battery.mah, 0, 0xFFFFFF), 0);
  sendSensor(CRSF_FRAMETYPE_BATTERY_SENSOR, payload.data(), payload.size(), s_tx.battery);
}

/**
 * @brief ELRS 姿态回传任务 (25Hz)
 *
 * 将飞控姿态欧拉角映射到 CRSF ATTITUDE 协议字段，遥控器姿态球显示。
 * - pitch = AHRS_Packet.Pitch (rad) → rad × 10000（CRSF 标准编码）
 * - roll  = AHRS_Packet.Roll  (rad) → rad × 10000
 * - yaw   = AHRS_Packet.Heading (rad) → 先绕 [-π,π) 再 × 10000
 *
 * ★ 2026-11-24 改回标准编码 rad×10000：2026-08-08 改成的"度×100"是非标准线格式，
 *   EdgeTX 主线按标准解析（value/10 后按 UNIT_RADIANS precision=3 显示），度×100
 *   在遥控器上显示为 rad 标签配错误数值（用户 2026-11-24 实测确认）。
 *   标准编码下 int16 量程 ±32767 = ±3.2767 rad > ±π，三个轴都不溢出；
 *   三轴统一先 wrapAnglePi 是为了覆盖 AHRS 输出跨 ±π 边界的瞬间。
 *   Betaflight/INAV/ArduPilot 均按此标准发送；遥控器上若之前按旧注释手动改过
 *   PITCH/ROLL/YAW 传感器的精度，重新"发现传感器"后会自动回到 precision=3。
 */
void sendElrsAttitudeData()
{
  if (!crsfTelemetryAllowed()) { return; }  // MAVLink 模式下 CRSF 遥测让位（见 rcMavTelemLoop）
  // 非阻塞保护：ATTITUDE 帧净荷 6 字节 + 帧头/CRC 共 10 字节
  if (Serial1.availableForWrite() < 16)
  {
    elrs_tx_skipped++;
    return;
  }

  const auto payload = bfs::crsf::attitudePayload(
      wrapAnglePi(AHRS_Packet.Pitch), wrapAnglePi(AHRS_Packet.Roll),
      wrapAnglePi(AHRS_Packet.Heading));
  sendSensor(CRSF_FRAMETYPE_ATTITUDE, payload.data(), payload.size(), s_tx.attitude);
}

/**
 * @brief ELRS 气压高度+垂直速度回传任务 (25Hz)
 *
 * 将 DPS310 气压高度和 EKF 垂直速度映射到 CRSF BARO_ALTITUDE 字段：
 * - altitude    = baro_altitude (m) × 10 + 10000dm 基准（高比特位=0 表示分米）
 * - verticalspd = estimated_velocity (m/s) × 100 (cm/s)
 *
 * @note 垂直速度只经本帧回传，不另发 VARIO 帧（2026-11-24 移除原 25Hz 的独立 VARIO
 *       回传）：EdgeTX 在本帧净荷不少于 4 字节时直接从中取垂直速度，与 VARIO 帧写进
 *       同一个 VSpd 传感器；两帧同发只是让接收端多排一帧、挤占高度/姿态的刷新。
 */
void sendElrsBaroAltitudeData()
{
  if (!crsfTelemetryAllowed()) { return; }  // MAVLink 模式下 CRSF 遥测让位（见 rcMavTelemLoop）
  // 非阻塞保护：BARO_ALTITUDE 帧净荷 4 字节 + 帧头/CRC 共 8 字节
  if (Serial1.availableForWrite() < 12)
  {
    elrs_tx_skipped++;
    return;
  }

  const auto payload = bfs::crsf::baroPayload(baro_altitude, estimated_velocity);
  sendSensor(CRSF_FRAMETYPE_BARO_ALTITUDE, payload.data(), payload.size(), s_tx.baro);
}

// ElrsFlightModeText.h 的 Mode 与 ControlMode 之间只做 static_cast，两者必须同序
static_assert(static_cast<int>(bfs::elrs::Mode::kManual) == static_cast<int>(MANUAL) &&
                  static_cast<int>(bfs::elrs::Mode::kAutoPosition) ==
                      static_cast<int>(AUTO_POSITION) &&
                  static_cast<int>(bfs::elrs::Mode::kAutoAltitude) ==
                      static_cast<int>(AUTO_ALTITUDE) &&
                  static_cast<int>(bfs::elrs::Mode::kGuided) == static_cast<int>(GUIDED),
              "bfs::elrs::Mode must mirror ControlMode");

/**
 * @brief ELRS 飞行模式回传任务（100ms 轮询；文本变化即发，不变时 1Hz 保活）
 *
 * 把飞控【实际生效】的模式、解锁状态和降级标记写成文本，经 CRSF FLIGHT_MODE
 * 字段（16 字符净荷）回传，遥控器 FM 传感器显示：
 * - 未解锁：`DISARM`
 * - 已解锁：`MANUAL` / `ALTHOLD` / `POSHOLD` / `GUIDED`，取 g_current_flight_mode
 * - 本拍发生模式降级（航向不可观 / GNSS 长失联 / 制导超时回落手动）：追加 `-DEG`
 * 文本生成规则与不变量见 ElrsFlightModeText.h（宿主回归 test_elrs_flight_mode_text.cpp）。
 *
 * 2026-11-24 修改：原实现按 CH7 通道值用 getControlMode() 推算模式且固定 10Hz 发送。
 * 按通道推算在 determine_control_mode() 改写模式（制导超时→MANUAL、航向不可观→ALTHOLD）
 * 时会报出并未生效的模式，且未解锁也显示 MANUAL；AnoCom 0x06 帧一直用实际模式。
 * 改成变化即发，是因为 ELRS 接收端每种帧只留最新一帧并按到达顺序轮转出队，
 * FLIGHT_MODE 帧要拆 4 个空中遥测包，常发会拖慢高度/姿态在遥控器上的刷新。
 * @note EdgeTX 对该帧只显示前 13 个字符。
 */
void sendElrsFlightModeData()
{
  if (!crsfTelemetryAllowed()) { return; }  // MAVLink 模式下 CRSF 遥测让位（见 rcMavTelemLoop）
  // 取实际模式而非通道推算；三个降级原因与 determine_control_mode() 的改写分支一一对应
  bfs::elrs::FlightModeInput modeInput{};
  modeInput.armed = g_is_unlocked;
  modeInput.actual_mode = static_cast<bfs::elrs::Mode>(g_current_flight_mode);
  modeInput.degraded_heading = g_mode_degraded_heading;
  modeInput.degraded_gnss = g_mode_degraded_gnss;
  // 制导超时：通道请求 GUIDED、实际回落 MANUAL，且制导指令已超过超时窗。
  // 带上超时判据是为了排除“刚切到 GUIDED、实际模式还差一拍才更新”的瞬态。
  modeInput.degraded_guidance =
      g_is_unlocked && (g_current_flight_mode == MANUAL) &&
      (getControlMode(static_cast<float>(raw_rc_values[6])) == GUIDED) &&
      (millis() - last_guidance_command_millis > GUIDANCE_CMD_TIMEOUT_MS);

  // 零填充后比较整份待发净荷，避免把未初始化的尾部误判为文本变化。
  auto modeText = bfs::elrs::buildFlightModePayload(modeInput);

#ifdef BFS_PILOT_HIL_ONLY
  // 训练镜像从待机开始标明 SIM；EdgeTX 最多显示 13 字符，不以锁定或请求模式代替实际模式。
  const char *state=!g_hil_mode ? "SIM IDLE" : !isLinkUp ? "SIM NO RC" : !g_is_unlocked ? "SIM LOCK" :
      g_current_flight_mode==AUTO_POSITION ? "SIM POS" : g_current_flight_mode==AUTO_ALTITUDE ? "SIM ALT" :
      g_current_flight_mode==MANUAL ? "SIM MAN" : "SIM AUTO";
  if (g_hil_mode && failsafe_in_flight) state="SIM FAILSAFE";
  else if (g_hil_mode && g_is_unlocked && (modeInput.degraded_heading || modeInput.degraded_gnss)) state="SIM ALT-DEG";
  modeText.fill(0);
  for (unsigned i=0;state[i] && i+1<modeText.size();++i) modeText[i]=state[i];
#endif
  static decltype(modeText) s_sentText{};
  static uint32_t s_last_tx_ms = 0;
  static bool s_has_sent = false;
  const uint32_t now = millis();
  if (s_has_sent && modeText == s_sentText &&
      ((now - s_last_tx_ms) < kElrsModeKeepaliveMs))
  {
    return;
  }

  // 非阻塞保护：FLIGHT_MODE 帧净荷最多 16 字节，另加帧头和 CRC。
  // 放在变化判定之后：因无缓冲而跳过的那一拍不记为已发，下一拍重试，变化不会丢。
  if (Serial1.availableForWrite() < 24)
  {
    elrs_tx_skipped++;
    return;
  }

  // 发送以零结尾的有效字符串，省掉填充字节。EdgeTX 会在长度字段限定的位置再次截断。
  uint8_t length=1;
  while (length<modeText.size() && modeText[length-1]) ++length;
  sendSensor(CRSF_FRAMETYPE_FLIGHT_MODE, modeText.data(), length, s_tx.mode);

  s_sentText = modeText;
  s_last_tx_ms = now;
  s_has_sent = true;
}

/**
 * @brief ELRS GNSS 位置回传任务（100ms 轮询；有 3D 定位 10Hz，否则 1Hz）
 *
 * 将 UBX GNSS 定位数据映射到 CRSF GPS 协议字段，遥控器地图/位置显示：
 * - latitude/longitude   = 经纬度 × 1e7（1e-7 度分辨率）
 * - groundspeed          = 北/东速度合成地速 (km/h × 10)
 * - heading              = 运动方向 (度 × 100)
 * - altitude             = 实机 MSL 高度 + 1000m 偏移；专用仿真镜像用注入高度
 * - satellites           = 参与解算卫星数
 *
 * 只有新鲜 3D 定位可用；无定位时星数、坐标、速度为零，高度字段编码 0 m。
 *
 * 2026-11-24 修改：无有效定位时全零帧从 10Hz 降到 1Hz（任务周期仍是 100ms）。
 * 全零帧的作用只是让遥控器知道定位丢失（Sats=0），10Hz 重复发没有信息量；
 * ELRS 接收端每种帧只留最新一帧并按到达顺序轮转出队，GPS 帧要拆 4 个空中遥测包。
 */
void sendElrsGpsData()
{
  if (!crsfTelemetryAllowed()) { return; }  // MAVLink 模式下 CRSF 遥测让位（见 rcMavTelemLoop）
  const auto fix = rc_position::latest();
  const bool gnss_valid = fix.valid();

  // 无有效定位时降到 1Hz。先判频率再看缓冲：因无缓冲而跳过的那一拍下一拍重试。
  static uint32_t s_last_invalid_tx_ms = 0;
  static bool s_has_sent_invalid = false;
  if (!gnss_valid && s_has_sent_invalid &&
      ((millis() - s_last_invalid_tx_ms) < kElrsGpsInvalidIntervalMs))
  {
    return;
  }

  // 非阻塞保护：GPS 帧净荷 15 字节 + 帧头/CRC 共 19 字节
  if (Serial1.availableForWrite() < 24)
  {
    elrs_tx_skipped++;
    return;
  }

  // 即使无定位也要按协议编码 0 m 的 +1000 偏移。全零线帧会令 EdgeTX 误显示 −1000 m。
  const auto payload=bfs::crsf::gpsPayload(fix.lat,fix.lon,fix.speed(),fix.course(),fix.alt,fix.sv);
  if (!gnss_valid)
  {
    s_last_invalid_tx_ms = millis();
    s_has_sent_invalid = true;
  }

  sendSensor(CRSF_FRAMETYPE_GPS, payload.data(), payload.size(), s_tx.gps);
}

/**
 * @brief ELRS 温度回传任务 (1Hz)
 *
 * 将 DPS310 气压计温度映射到 CRSF TEMP 协议字段，遥控器温度显示。
 * - source_id       = 0 (FC 本体)
 * - temperature[0]  = temperature × 10 (0.1°C)
 *
 * 2026-11-24 修改：净荷从固定 41 字节（source_id + 20 槽）缩为 3 字节（source_id + 1 槽），
 * 周期从 10Hz 降到 1Hz。CRSF TEMP 帧的槽数由帧长决定（EdgeTX：i*2 < 帧长字节 - 4），
 * 本机只有 1 路温度，其余 19 槽恒 0；原写法整帧 45 字节要拆 9 个空中遥测包，
 * 占一轮的 35%，还会在遥控器上带出一串恒为 0 的温度传感器。
 */
void sendElrsTempData()
{
  if (!crsfTelemetryAllowed()) { return; }  // MAVLink 模式下 CRSF 遥测让位（见 rcMavTelemLoop）
  // 非阻塞保护：净荷 3 字节 + 帧头/CRC 共 7 字节
  if (Serial1.availableForWrite() < 12)
  {
    elrs_tx_skipped++;
    return;
  }

  // HIL 暂停读取真实 DPS310。不能把进入前最后的温度当作新样本。
  if (g_hil_mode || !std::isfinite(temperature)) return;
  const auto payload = bfs::crsf::temperaturePayload(0U, temperature);  // 0 = 飞控
  sendSensor(CRSF_FRAMETYPE_TEMP, payload.data(), payload.size(), s_tx.temp);
}
