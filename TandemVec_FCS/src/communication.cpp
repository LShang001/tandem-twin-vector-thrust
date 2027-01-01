/**
 * @file    communication.cpp
 * @module  固件/通信（AnoCom 遥测、CRSF/ELRS、MAVLink、黑匣子、DBG 控制台）
 * @brief   实现地面站/遥控/黑匣子各链路的收发、帧组包与调试命令解释
 * @details 输入：各串口字节流（Serial1 CRSF、Serial6 AnoCom/MAVLink、Serial5 上位机、
 *          Serial3 黑匣子、Serial2 发动机）；
 *          处理：帧同步→校验→字段缩放→全局状态；下行按 200Hz tick 双环分档组帧；
 *          输出：AnoCom/MAVLink/CRSF/Serial5/Serial3 字节流与 DBG 文本。
 *          不变量：协议帧格式/字段缩放/命令编号零改动（`AnoComProtocol` 组包）；
 *          所有下行写串口前查 availableForWrite，缓冲不足整帧跳过（绝不阻塞控制环）。
 * @theory  N/A（协议实现与链路调度，非理论模型）
 * @ref     PROTOCOL-001 §1（帧格式 AB|src|dst|func|len(LE)|data|SC|AC）；
 *          PROTOCOL-001 §一.2（0x00 校验帧）、§六（0xF1~0xFA 灵活格式帧）、
 *          PROTOCOL-001 §四（0xE0~0xE3 参数链路）；COMM-001 §3（频率表）、§4（双环/组模式）；
 *          GCS-001 §2（参数在线读写）；AGENTS.md 踩坑记录（遥测双环、AnoVars 三坑、MAVLink 切换）
 * @frame   协议帧本身与坐标系无关 N/A；帧内位置/速度为 NED（北/东/地向），
 *          姿态字段由弧度转角度后发送（见各 sendXxx 调用点的换算注释）
 * @units   帧内缩放逐帧标注：0x01 加计 cm/s²、陀螺 32768↔2000 deg/s；0x03 度×100；
 *          0x05/0x08/0x0B/0x30 速度 cm/s、位置 cm；0x21 角加速度 rad/s²×10；0xF1 见发送块
 * @note    MAVLink 与 AnoCom 共用 Serial6，靠 `s_mav_active`（DBG `proto`）保证互斥；
 *          同一 tick 多帧必须走 `AnoComProtocol::beginGroup/endGroup` 合并成单次 write。
 * @see     src/state_data.h（SERIAL6_BAUDRATE 唯一波特率源）、src/ano_params.cpp、
 *          src/ano_vars.cpp、src/mavlink_bridge.cpp、test_host/test_anocom_packing.cpp
 */
#include "communication.h"
#ifdef BFS_GS_ONLY_MISSION_ARM
#include "ArmGatePlan.h"
#include "GsPilotPlan.h"   // 0xC4 地面站控制上行 / 0xC5 状态回执
#endif
#include "DbgEntryScanPlan.h"   // AnoCom 残帧自愈与 DBG 文本扫描仲裁
#include "FlyingRcIna226.h"
#include "rc_receiver.h"
#include "rc_mav_telem.h"
#include "elrs_telemetry.h"
#include "hil_link.h"     // HIL 注入链路
#include "math_utils.h"
#include "navigation_task.h"
#include "sensor_peripheral.h"
#include "sensor_baro.h"
#include "ins_altitude_reference.h"
#include "sensor_imu.h"
#include "mag_reference.h" // 站点磁偏运行时副本（DBG magdec，2026-11-07）
#include "MAVLink.h"
#include "s05_link.h"
#include "S05Protocol.h"
#include "OnboardMavProtocol.h" // 机载链帧语义纯函数层（宿主测试共用同一份判定）
#include "crash_log.h"      // HardFault 崩溃现场（RTC 备份寄存器）
#include "param_store.h"  // 参数 Flash 持久化（bank2 扇区 0，2026-12-05） // RC=MAVLink 时的遥测下行（ELRS 翻译白名单消息）
#include "ano_params.h"   // AnoCom 参数在线读写（0xE0/0xE1 完整实现）
#include "ano_vars.h"     // 通用变量上报（0xF2 值帧 / 0xF3 清单 / DBG vars）
#include "mavlink_bridge.h" // MAVLink 双向（QGC 参数读写/命令/STATUSTEXT）
#include "task_scheduler.h" // 调度统计 DBG `tasks` 命令
#include "ubx_config.h"      // UBX 接收机自动配置（DBG `ubxcfg`）
#include "MagCalPanel.h"
#include "MagCalStore.h"     // 磁力计标定持久化（DBG `magcal` 命令）
#include "mag_measurement_gate.h" // DBG magcal 状态：上层磁门控拒绝原因

#include "W25N01GV_export.h"

// ========================================================================
// 通信模块局部定义
// ========================================================================

// ---- 机载电脑链路串口选择（2026-11-07）----
// 默认 UART5（Serial5，PD2/PC12）＝正式的上位机轨迹规划接口。
// 定义 BFS_ONBOARD_LINK_ON_UART8 时改走 UART8（Serial8，PE0/PE1，USB Type-C 口）。
//   ★ 仅用于 UART5 未接线时的临时协议验证；接线到位后必须改回默认。
//   ★ 该 env 不能同时开 BFS_DBG_USB_SERIAL8——DBG 文本会和二进制帧混流。
#ifdef BFS_ONBOARD_LINK_ON_UART8
#define ONBOARD_LINK_UART Serial8
#else
#define ONBOARD_LINK_UART Serial5
#endif

// 调试用黑匣子强制记录超时（datalog 命令置位，DataLog 超时复位）
static uint32_t s_dbgLogUntil = 0;
static bool s_dbgLogCsv = false;
static uint32_t s_flashMaxUs = 0;
static uint32_t s_flashTotalUs = 0;
// 诊断计数：logService 调用次数（flash stat 显示，验证后台任务是否在跑）
static uint32_t s_flashServiceCount = 0;
// 诊断计数：logPush 调用次数（验证黑匣子产帧是否进入 ring）
static uint32_t s_flashPushCount = 0;
// 调试模式标志（文件级，handleDebugTask 置位，handleAnoCom 读取跳过遥测）
static bool s_dbg_mode = false;
static W25N01GVExport s_pageExport;
static bool s_flashQuiet = false;
static uint16_t s_indexNext = 0, s_indexEnd = 0;
static uint32_t s_exportMaxUs = 0;
static uint32_t s_exportBlockedUntil = 0;

bool flashExportPending() { return s_pageExport.pending() || s_indexEnd != 0; }
static void cancelFlashExport() { s_pageExport.cancel(); s_indexEnd = 0; }

// DBG 空闲计时（2026-12-05）：最后一次收到命令字节的时刻。
// 上位机崩溃、拔线或用户忘记退出时，固件在 BFS_DBG_IDLE_TIMEOUT_MS 无输入后
// 自动退出并恢复遥测——这是对"解锁退出"的补充：解锁管飞行安全，本项管上位机异常。
static uint32_t s_dbg_last_activity_ms = 0;
static constexpr uint32_t BFS_DBG_IDLE_TIMEOUT_MS = 600000UL; // 10 分钟

// 诊断帧运行时开关（2026-12-05）：控制 0xF4/0xF5 是否发送，默认开启（保持原有行为）。
// 关闭可省约 250 B/s 带宽；DBG `diag off` 关闭、`diag on` 恢复。
static bool s_anoComDiagEnabled = true;
// USB 调试口（Serial8）AnoCom 遥测下行开关：默认开启，DBG `usbtele on|off` 运行时切换。
// 开启时与 Serial6 同组采样、同分频组包，DBG/Flash 导出/HIL 期间自动暂停。
static bool s_usbTeleEnabled = true;
// I2C 总线诊断（DBG `i2cscan`）：定义在文件后部，命令分发处先用前向声明
static void debugI2cScan(Uart &serial);
// ★ 2026-11-05：DBG 控制台的当前串口。默认 Serial6（数传）；编译期开启
//   BFS_DBG_USB_SERIAL8 时，USB 调试口（Serial8）收到 "DBG\n" 也能进控制台，
//   命令回显与打印走进入时的那个口——没有数传接线时也能做参数/健康检查。
static Uart *s_dbg_port = &Serial6;
// ★ 2026-11-05：AnoCom 应答口的当前实例。默认指向 Serial6（数传）上的 AnoCom；
//   开启 BFS_ANOCOM_ON_USB 时，处理 USB 口帧期间临时切到 AnoComUsb、处理完切回。
//   回调 onAnoRxFrame 是全局函数指针（无上下文），靠这个指针把应答发回来源口。
// ★ 2026-11-06：定义必须**无条件编译**——onAnoRxFrame 在三种机型下都参与编译，
//   曾把定义裹进 BFS_ANOCOM_ON_USB，导致共轴 env（无此宏）报 s_ano_port 未声明。
static AnoComProtocol *s_ano_port = &AnoCom;
#ifdef BFS_LINKHUB_MISSION
#include "MissionArchive.h"
#endif
// 遥测协议切换标志：false=AnoCom（GCS 默认）/ true=MAVLink v2（QGC/MP 可连）。
// 两种设置方式：
//   ① 编译时定默认值——platformio env 里加 -DBFS_DEFAULT_PROTO_MAVLINK，
//      开机即 MAVLink，适合固定接 QGC/MP 的机器；
//   ② 运行时切换——DBG 命令 `proto mavlink` / `proto anocom`，不重烧。
// MAVLink 模式下若要回 AnoCom/DBG，往数传口发 4 字节 "DBG\n" 即可（见下方
// 转义识别），无需物理复位。
#if defined(BFS_DEFAULT_PROTO_MAVLINK)
static bool s_mav_active = true;
#else
static bool s_mav_active = false;
#endif
#ifdef BFS_GS_ONLY_MISSION_ARM
static bool s_uart8_mav = false;              // UART8（Serial8）MAVLink 模式：与 UART8 AnoCom 严格二选一读取
static uint32_t g_gs_uart8_switch_ms = 0;     // 延时切换截止时刻（先让协议切换回执完整发出）
static uint8_t g_gs_uart8_switch_to = 255;    // 255=无挂起切换；0=AnoCom；1=MAVLink
void gsScheduleUart8ProtoSwitch(uint8_t target) {
  g_gs_uart8_switch_to = target ? 1 : 0;
  g_gs_uart8_switch_ms = millis() + 100;
}

static void applyPendingUart8Switch() {
  if (g_gs_uart8_switch_to == 255) return;
  if ((int32_t)(millis() - g_gs_uart8_switch_ms) < 0) return;
  const uint8_t to = g_gs_uart8_switch_to;
  g_gs_uart8_switch_to = 255;
  while (Serial8.available()) Serial8.read();
  mavlink_reset_channel_status(MAVLINK_COMM_0);
  if (to == 1) {
    s_mav_active = false;
    s_uart8_mav = true;
    mavlinkBridgeSetUart(&Serial8);
  } else {
    s_uart8_mav = false;
    mavlinkBridgeSetUart(nullptr);
    AnoComUsb.rxReset();
  }
}
#endif

// MAVLink 遥测发送（定义在 handleMavlink 处，handleAnoCom 的 proto 切换先调用）
static void mavlinkSendTelemetry();
// MAVLink 遥测发送调用次数（本文件定义，供 DBG proto 显示）
uint32_t mavlinkTelemetryCallCount();
// MAVLink 下行帧/字节累计（定义在 mavlink_bridge.cpp，供 DBG `proto` 显示）
uint32_t mavlinkTxFrameCount();
uint32_t mavlinkTxByteCount();

/**
 * @brief 日志批次之间也暂停周期画像文本，避免混入二进制数据或挤占串口。
 */
bool debugProfileOutputAllowed()
{
  return s_dbg_mode && !s_flashQuiet;
}
// Flash 写页互斥标志（logService 写页时置位，CAN 任务跳过避免 SPI 冲突）
// ★ 2026-08-08：Flash 2048B 写页关中断 655µs 会让 CAN 任务延迟 → MCP2515
//   超时触发 reset → SPI2 transfer 卡死（OVR）→ 主循环冻结。互斥后消除。
volatile bool s_flashWriting = false;
volatile uint32_t s_flashWritingUntil = 0;

// ========================================================================
// 共同的前 14 个数据列。Serial3 另有 t_ms，NAND 用 I 帧的整数时间戳，
// 避免重复存储 float 毫秒。列名和取值从同一张表展开，保持顺序一致。
#define BB_COMMON(X) \
  X(roll_deg, AHRS_Packet.Roll * RAD_TO_DEG) \
  X(pitch_deg, AHRS_Packet.Pitch * RAD_TO_DEG) \
  X(heading_deg, AHRS_Packet.Heading * RAD_TO_DEG) \
  X(gyro_x_dps, IMU_Packet.gyroscope_x * RAD_TO_DEG) \
  X(gyro_y_dps, IMU_Packet.gyroscope_y * RAD_TO_DEG) \
  X(gyro_z_dps, IMU_Packet.gyroscope_z * RAD_TO_DEG) \
  X(pwm1_us, pwm.ch1) X(pwm2_us, pwm.ch2) X(pwm3_us, pwm.ch3) \
  X(pwm4_us, pwm.ch4) X(pwm7_us, pwm.ch7) \
  X(rc3, raw_rc_values[2]) X(target_roll_deg, rollTarget) X(target_pitch_deg, pitchTarget)
#define BB_EXTRA(X) \
  X(alt_fu_m, estimated_height) X(vel_n_ms, INS_GNSS_Packet.velocity_north) \
  X(vel_e_ms, INS_GNSS_Packet.velocity_east) X(vel_up_ms, -INS_GNSS_Packet.velocity_down) \
  X(flight_mode, static_cast<uint8_t>(g_current_flight_mode)) \
  X(bat_voltage_v, bat_voltage_mv * 0.001f) X(imu_flags, g_imu_health_flags) X(armed, g_is_unlocked)
#define BB_NAME(name, value) "," #name
static constexpr char kSerialFields[] = "#FIELDS,t_ms" BB_COMMON(BB_NAME);
static constexpr char kFlashFields[] = BB_COMMON(BB_NAME) BB_EXTRA(BB_NAME);
#undef BB_NAME
static_assert(sizeof(kFlashFields) - 2 <= W25N01GV_LOG_CHNAME_MAX, "NAND column names too long");
const char *bbSegmentNames() { return kFlashFields + 1; } // 跳过前导逗号

static bool s_dropOnboardBacklog=false;

// 单次最大处理字节数，防止串口缓冲区积压时阻塞主循环过久
static const uint8_t MAX_BYTES_PER_LOOP = 64;

// 加速度安全阈值 (单位: m/s^2)，防止解析出错误的大数导致炸机
static constexpr float MAX_SAFE_ACCEL_XY=s05::kMaxAcceleration;
static constexpr float MAX_SAFE_ACCEL_Z=s05::kMaxAcceleration;
static_assert(GUIDANCE_CMD_FRAME_LEN==s05::kInputBytes && GUIDANCE_CMD_HEADER==s05::kCommand &&
              GUIDANCE_CMD_TAIL==s05::kEnd,"onboard command layout");

// ---- 机载链路 MAVLink 解析器通道（2026-12-03）----
// MAVLink 的解析器状态按 channel 独立保存（MAVLINK_COMM_NUM_BUFFERS=4）。
//   COMM_0 = Serial6 地面站（mavlink_bridge.cpp）
//   COMM_1 = Serial1 MAVLink 遥控输入（mavlink_rc.cpp）
//   COMM_2 = GNSS UBX 解析（sensor_peripheral.cpp）
//   COMM_3 = 本机载链路（Serial5）
// 机载链曾用 COMM_1，与 MAVLink RC 共用同一份解析器状态：两条串口同时开
// MAVLink 时帧头会互相打断，两边都解不出。改用空闲的 COMM_3 彻底隔离。
static constexpr uint8_t kOnboardMavChan = MAVLINK_COMM_3;

// 串口发送非阻塞保护：TX 缓冲剩余空间不足时跳过本帧发送，避免阻塞控制环。
// 统计各通道跳过次数，供调试参考（可通过 Serial8 查看）。
static uint32_t ano_tx_skipped = 0;
static uint32_t s_usb_tele_skipped = 0;
static uint32_t s_mav_tx_skipped = 0;

uint32_t anoTelemetryTxSkipCount()
{
  return ano_tx_skipped;
}
/**
 * @brief MAVLink 遥测因串口无空间而丢弃的帧数
 * @note 与 mavlinkTxFrameCount() 对照：丢弃数上涨说明下行带宽不足或对端读得慢。
 */
uint32_t mavTelemetryTxSkipCount()
{
  return s_mav_tx_skipped;
}
/** 电池电压一阶低通系数（10Hz 采样，时间常数约 0.3 s） */
static const float kBatteryVoltageLpfAlpha = 0.25f;
// g_posvel_tx_skipped 定义在 state_data.cpp，供 DBG health 观测

// 未提供机型配置时沿用现有 3S 显示阈值。无告警电压源的构建可设为 0。
#ifndef BFS_LED_BATTERY_CELLS
#define BFS_LED_BATTERY_CELLS 3
#endif
static_assert(BFS_LED_BATTERY_CELLS >= 0 && BFS_LED_BATTERY_CELLS <= 8,
              "WS2812 电池串数须在 0–8 范围内");
static FcsLedPolicy s_led_policy(BFS_LED_BATTERY_CELLS);
static FcsLedIndication s_led_indication;
static bool s_led_battery_sample_valid = false;

/**
 * @brief 解析发动机控制器回传帧（15 字节定长）
 *
 * 帧格式：`0xA5 | LEN(0x0C=12) | payload 3×float32(小端) | SUM`
 * - SUM = 从 LEN 字节累加到最后一个 payload 字节（uint8 回绕）
 * - payload：receivedP1（氧压 1）、receivedP2（氧压 2）、receivedValveControl（阀门）
 * - 本项目为电动 VTOL：氧压字段被 0x0D 遥测复用为辅助读数，阀门字段不参与控制。
 * @note 长度字段与帧长必须在 `receiveEngineData()` 的分帧状态机里先对齐，
 *       本函数只做“帧头+LEN+校验”复核，不负责重新同步。
 */
void processReceivedEngineData()
{
  // 检查帧头 (0xA5) 和有效载荷长度字段
  if (engineDataReceiveBuffer[0] == 0xA5 &&
      engineDataReceiveBuffer[1] == ENGINE_PAYLOAD_LEN)
  {
    // 计算校验和：从长度字节开始，累加到最后一个有效载荷字节
    uint8_t calculated_checksum = 0;
    for (int i = 1; i < (1 + 1 + ENGINE_PAYLOAD_LEN); i++) // Index 1 (len) to 1+ENGINE_PAYLOAD_LEN (last payload byte)
    {
      calculated_checksum += engineDataReceiveBuffer[i];
    }

    // 获取帧中的校验和字节 (位于有效载荷之后)
    uint8_t received_checksum = engineDataReceiveBuffer[1 + 1 + ENGINE_PAYLOAD_LEN];

    // 校验和匹配
    if (calculated_checksum == received_checksum)
    {
      // 按小端格式直接内存拷贝三个float数据
      memcpy(&receivedP1, &engineDataReceiveBuffer[2], sizeof(receivedP1));                                         // 第一个float从索引2开始
      memcpy(&receivedP2, &engineDataReceiveBuffer[2 + sizeof(float)], sizeof(receivedP2));                         // 第二个float
      memcpy(&receivedValveControl, &engineDataReceiveBuffer[2 + 2 * sizeof(float)], sizeof(receivedValveControl)); // 第三个float

      newEngineDataReceived = true; // 设置新数据接收标志
    }
    // else { Serial8.println("Engine data checksum error!"); } // 可选的调试信息
  }
  // else { Serial8.println("Engine data frame header/len error!"); } // 可选的调试信息
}

/**
 * @brief 从 Serial2 收满一帧发动机数据后交给解析函数（由 handleCrsf 250Hz 调用）
 *
 * 状态机：首字节必须是 0xA5 才入缓冲；收满 `ENGINE_FRAME_LEN`(15) 即解析并复位索引。
 * @note 逐字节读、非阻塞（`while(available())`），残帧不会跨 tick 保留——发动机控制器
 *       以固定周期整帧发送，丢帧只是丢一拍读数，不会错位解析。
 */
void receiveEngineData()
{
  while (transmitterSerial.available()) // 检查串口是否有数据
  {
    uint8_t byte_received = transmitterSerial.read(); // 读取一个字节

    // 如果是帧的第一个字节，但不是帧头 (0xA5)，则丢弃并继续等待帧头
    if (engineDataReceiveIndex == 0 && byte_received != 0xA5)
    {
      continue;
    }

    // 将接收到的字节存入缓冲区
    engineDataReceiveBuffer[engineDataReceiveIndex++] = byte_received;

    // 如果接收到的字节数达到完整一帧的长度
    if (engineDataReceiveIndex == ENGINE_FRAME_LEN)
    {
      processReceivedEngineData(); // 处理接收到的完整数据帧
      engineDataReceiveIndex = 0;  // 重置缓冲区索引，准备接收下一帧
    }
    // 防止缓冲区溢出 (虽然理论上ENGINE_FRAME_LEN会先满足)
    if (engineDataReceiveIndex >= ENGINE_FRAME_LEN)
    {
      engineDataReceiveIndex = 0;
    }
  }
}

/**
 * @brief 组一帧 CRSF RC_CHANNELS_PACKED 并写入 Serial2（转发给发动机/下游设备）
 *
 * 帧结构 26B：`0xC8 | LEN(=24) | TYPE(0x16) | payload 22B | CRC8-DVB-S2`
 * - 每通道 11 bit，PWM 988-2012 → CRSF 172-1811：`raw = (pwm-988)*1638/1024 + 172`
 * - 位打包用 64 位累加器，低字节先出（CRSF 自定义大端位序，勿改）
 * - CRC 覆盖 TYPE+payload（`crc8_dvb_s2_buf(&buf[2], 23)`）
 * @param[in] channels 16 通道 PWM 值（单位 µs，超界被 constrain 到 988/2012）
 * @return true = 写入字节数等于帧长；false = 串口未写完（下游丢一帧）
 * @ref CRSF 协议（ELRS 侧解析）语义见 docs/elrs-telemetry-research.md
 */
bool send_crsf_frame(uint16_t channels[RC_INPUT_MAX_CHANNELS])
{
  if (!run_mode::outputs()) return false;
  // 定义CRSF帧结构相关常量
  const int payload_size = CRSF_PAYLOAD_SIZE_RC_CHANNELS;     // 22字节
  const int header_len = 3;                                   // 同步字节 + 长度字节 + 类型字节
  const int crc_len = 1;                                      // CRC字节
  const int frame_size = header_len + payload_size + crc_len; // 总帧长 26字节
  uint8_t send_buffer[frame_size] = {0};                      // 初始化发送缓冲区

  int offset = 0; // 用于在缓冲区中定位

  // 1. 构建帧头
  send_buffer[offset++] = CRSF_SYNC_BYTE;                     // 同步字节 (0xC8)
  send_buffer[offset++] = payload_size + 1 + 1;               // 长度字段 (类型字节 + 负载字节 + CRC字节) = 1 + 22 + 1 = 24
  send_buffer[offset++] = CRSF_FRAME_TYPE_RC_CHANNELS_PACKED; // 类型字段 (0x16 for RC channels)

  // 2. 构建负载 (22字节, 16个通道，每个通道11位)
  uint8_t payload[payload_size] = {0}; // 初始化负载缓冲区
  int byte_idx_payload = 0;            // 负载缓冲区的当前字节索引
  uint64_t bit_accumulator = 0;        // 64位累加器，用于临时存储通道的位数据
  int bits_in_accumulator = 0;         // 累加器中当前的位数

  // 遍历每个通道，进行映射和打包
  for (int i = 0; i < RC_INPUT_MAX_CHANNELS; ++i)
  {
    // 获取PWM值 (通常988-2012) 并确保在此范围内
    uint16_t pwm_value = channels[i];
    pwm_value = constrain(pwm_value, 988, 2012);

    // 将PWM值映射到CRSF原始通道值 (172-1811)
    // 映射公式：CRSF_raw = ((PWM - 988) * (1811-172) / (2012-988)) + 172
    // ELRS/Betaflight 使用的简化（近似）公式：
    // CRSF_raw = round(((PWM - 988.0) * 1638.0 / 1024.0) + 172.0)
    // 确保使用浮点运算以保持精度，然后转换为uint16_t
    uint16_t crsf_raw_value = static_cast<uint16_t>(roundf(((static_cast<float>(pwm_value) - 988.0f) * 1638.0f / 1024.0f) + 172.0f));
    crsf_raw_value &= 0x07FF; // 确保值在11位范围内 (0-2047)

    // 将11位CRSF值添加到64位累加器的低位
    bit_accumulator |= (static_cast<uint64_t>(crsf_raw_value) << bits_in_accumulator);
    bits_in_accumulator += 11; // 已添加11位

    // 从累加器中提取完整的字节 (8位) 并存入负载缓冲区
    while (bits_in_accumulator >= 8)
    {
      if (byte_idx_payload < payload_size)
      {                                                       // 确保不超出负载缓冲区
        payload[byte_idx_payload++] = bit_accumulator & 0xFF; // 提取最低8位
      }
      bit_accumulator >>= 8;    // 右移8位，移除已处理的位
      bits_in_accumulator -= 8; // 减少8位
    }
  }

  // 处理累加器中剩余的不足一个字节的位 (理论上最后应该填满或剩少量位)
  if (bits_in_accumulator > 0 && byte_idx_payload < payload_size)
  {
    payload[byte_idx_payload++] = bit_accumulator & 0xFF;
  }

  // 确保负载长度为22字节，不足则用0填充 (理论上应该刚好填满)
  while (byte_idx_payload < payload_size)
  {
    payload[byte_idx_payload++] = 0;
  }

  // 将构建好的负载复制到发送缓冲区
  memcpy(&send_buffer[offset], payload, payload_size);
  offset += payload_size;

  // 3. 计算CRC校验和
  // CRC计算范围是从类型字段(Type)开始，到负载(Payload)的最后一个字节结束。
  // 即 send_buffer[2] 到 send_buffer[2 + (payload_size + 1) - 1]
  // 长度为 (payload_size + 1) 字节
  uint8_t crc_val = crc8_dvb_s2_buf(&send_buffer[2], payload_size + 1); // Type (1 byte) + Payload (22 bytes)
  send_buffer[offset++] = crc_val;

  // 4. 通过串口发送CRSF帧
  size_t bytesSent = transmitterSerial.write(send_buffer, offset); // offset 此时应等于 frame_size

  // 返回发送是否成功 (发送的字节数是否等于期望的帧大小)
  return bytesSent == static_cast<size_t>(offset);
}

void setup_transmitter_uart()
{
  transmitterSerial.begin(921600); // 根据通信对象调整波特率
  while (!transmitterSerial)
  {
    ; // 等待串口初始化完成
  }
  Serial8.println("Transmitter Serial2 Initialized at 921600 baud.");
}

void setup_led()
{
  pinMode(LED_yellow, OUTPUT);
  pinMode(LED_green, OUTPUT);
  pinMode(ignition, OUTPUT);      // 点火控制引脚
  digitalWrite(LED_yellow, HIGH); // 初始黄灯亮
  digitalWrite(LED_green, LOW);   // 初始绿灯灭
  digitalWrite(ignition, LOW);    // 初始点火关闭
}

// ========================================================================
// AnoCom 上行帧处理 (第一层: 接收 + 校验帧回传 + 设备信息返回)
// ========================================================================

// 设备信息常量 (供 0xE3 设备信息返回帧使用)
static const char ANO_DEVICE_NAME[] = "VTVL_DualRotor_FCS";
static const uint8_t ANO_DEVICE_ID = ANO_LOCAL_ADDR; // 0x05
static const int16_t ANO_HW_VERSION = 1;             // 硬件版本 V1.0
static const int16_t ANO_SW_VERSION = 5;             // 软件版本 Rev 5.0
static const int16_t ANO_BL_VERSION = 0;             // 无 Bootloader
static const int16_t ANO_PT_VERSION = 1;             // 通信协议版本 V1

// 统计: 收到的上行帧数 (按功能码分类, 供调试参考)
static uint32_t ano_rx_total = 0;
static uint32_t ano_rx_check_sent = 0;
static uint32_t ano_rx_device_info_sent = 0;

/**
 * @brief AnoCom 上行帧回调 (由 AnoComProtocol::parseData 在校验通过后调用)
 *
 * 安全协议 + 参数读写（2026-08-08 完整实现）：
 *   - 收到需要回传校验的帧 (0xE0 参数命令 / 0xE1 参数写入) → 回传 0x00 校验帧
 *     （scGet/acGet 为源帧真实校验值，取代原占位恒 0 —— parseData 回调
 *     签名扩展后由 AnoComProtocol 传入）
 *   - 收到 0xE0 读取设备信息命令 → 返回 0xE3 设备信息帧
 *   - 其余参数命令（0xE0 CMD 0x01/0x02/0x03/0x10）与 0xE1 参数写入
 *     → anoParamsHandleRx（ano_params.cpp，注册表 ANO_PARAMS_COUNT 项 + apply）
 *
 * 本回调不执行任何控制逻辑, 不影响飞控行为。
 * 回调中的 TX 发送带 availableForWrite 非阻塞保护, 避免阻塞控制环。
 *
 * 回传帧字段（官方手册定义，逐字节不变）：
 * - 0x00 校验帧：DATA = `ID_GET(1B) | SC_GET(1B) | AC_GET(1B)`，把源帧的功能码与
 *   两个校验字节原样回传，上位机比对成功才算本次写入完成。@ref PROTOCOL-001 §一.2.1
 * - 0xE3 设备信息：DATA = `DEV_ID u8 | HW_VER i16 | SW_VER i16 | BL_VER i16 |
 *   PT_VER i16 | DEV_NAME nB`（长度 = 9 + nameLen；本机 DEV_NAME 18 字符 → 27B，变长不补零）。@ref PROTOCOL-001 §四.4
 * - 0xF3 变量清单：只读、不回校验帧（仿 0xE2 语义），由 `anoVarsHandleRx` 应答。
 *   应答帧 20B = CMD(1)+ID(2)+TYPE(1)+NAME(16)。@ref AGENTS.md 踩坑记录（AnoVars 三坑③）
 * - 0xF2 为下行值帧，无上行分支。
 */
// 参数/命令应答发往当前请求来源口：余量必须查来源口的串口，不能错查 Serial6。
static int anoReplyTxFree()
{
#ifdef BFS_ANOCOM_ON_USB
  if (s_ano_port == &AnoComUsb) return Serial8.availableForWrite();
#endif
  return Serial6.availableForWrite();
}

static void onAnoRxFrame(uint8_t funcCode, uint8_t *data, uint16_t len,
                         uint8_t rxSumCheck, uint8_t rxAddCheck)
{
  ano_rx_total++;
#ifdef BFS_LINKHUB_MISSION
  // UART8 在台架与注入期间只属于 HIL。自动台架仍允许原 UART6 宿主测试链路。
  if (s_ano_port!=&AnoCom && (run_mode::bench() || g_hil_mode)) return;
  // 手册 §6 的 GPS 航点库只存 RAM，不经任何自动激活路径。
  const uint8_t dst=s_ano_port->rxSource()==0xFE ? 0xFE : ANO_GND_STATION_ADDR;
#ifdef BFS_GS_ONLY_MISSION_ARM
  // 地面站全权限控制帧（目标姿态/速度/位置/高度、会话授权、软件解锁与推进）：独立序号回执，不干扰 0xF6 任务帧
  if (funcCode==bfs::gspilot::kFuncReq) {
    if (anoReplyTxFree()<bfs::gspilot::kRespBytes+16) return;
    if (len==bfs::gspilot::kReqBytes && data[0]==bfs::gspilot::kVersion &&
        data[1]==bfs::gspilot::kCmdProtoSwitch) {
      if (g_is_unlocked || failsafe_in_flight || !std::isfinite(bfs::gspilot::rdF32(data+4))) return;
      uint8_t preply[bfs::gspilot::kRespBytes] = {0};
      preply[0] = bfs::gspilot::kVersion;
      preply[1] = bfs::gspilot::kCmdProtoSwitch;
      bfs::gspilot::wrLe16(preply+2, bfs::gspilot::rdLe16(data+2));
      preply[4] = bfs::gspilot::kOk;
      preply[5] = bfs::gspilot::Session::instance().sessionActive(millis()) ? 1 : 0;
      s_ano_port->sendData(dst, bfs::gspilot::kFuncResp, preply, bfs::gspilot::kRespBytes);
      gsScheduleUart8ProtoSwitch(bfs::gspilot::rdF32(data+4) > 0.5f ? 1 : 0);
      return;
    }
    bfs::gspilot::Env genv;
    genv.on_ground = !bfs::arming::isAirborneAtArmRequest(
        estimated_height, static_cast<float>(INS_GNSS_Packet.velocity_down));
    genv.nav_ready_arm = bfs::arming::navReadyForGroundArm(
        g_ekf_converged, indoorBaroRelativeArmReady(), nav_system_initialized);
    genv.armed = g_is_unlocked;
    genv.cur_u = estimated_height;
    genv.fc_mode = static_cast<uint8_t>(g_current_flight_mode);
    uint8_t greply[bfs::gspilot::kRespBytes];
    if (bfs::gspilot::Session::instance().handle(millis(), data, len, genv, greply)) {
      s_ano_port->sendData(dst, bfs::gspilot::kFuncResp, greply, bfs::gspilot::kRespBytes);
    }
    return;
  }
#endif
  if (funcCode==0x60 || funcCode==0x61) {
    if (anoReplyTxFree()<32) return;
    auto &db=mission::archive();
    if (funcCode==0x60 && len==1) {
      if (data[0]==0xff) s_ano_port->sendData(dst,0x60,&db.count,1);
      else if (data[0]<db.count) {
        uint8_t row[22]; db.points[data[0]].pack(row,data[0]);s_ano_port->sendData(dst,0x61,row,22);
      }
    } else if (funcCode==0x61 && len==22 && !g_is_unlocked && !failsafe_in_flight && !g_hil_mode && db.write(data)) {
      uint8_t ack[3]={0x61,rxSumCheck,rxAddCheck};s_ano_port->sendData(dst,0,ack,3);
    }
    return;
  }
  // 飞行时按请求来源回到 UART6 或 UART8。无周期下行，板端不等待串口；收不到回执时地面端必须停止续租。
  if (funcCode==mission::kRequest) {
    uint8_t reply[mission::kReplyBytes];
    if (anoReplyTxFree()>=mission::kReplyBytes+8) {
      const uint8_t bytes=mission::exchange(mission::controller(),millis(),data,len,reply);
      if (bytes) {
        s_ano_port->sendData(dst,mission::kResponse,reply,bytes);
#ifdef BFS_GS_ONLY_MISSION_ARM
        // 已通过校验的任务心跳/摇杆帧同样给 GCS 会话续租：页面关闭停发心跳后 350ms 会话自动超时
        bfs::gspilot::Session::instance().refreshLink(millis());
#endif
      }
    }
    return;
  }
#endif

  // 需要回传校验帧的功能码 (安全协议要求: 参数写入/命令控制类帧必须返回 0x00 校验帧)
  if (funcCode == ANO_FUNC_PARAM_CMD || funcCode == ANO_FUNC_PARAM_WRITE_READ)
  {
    // 回传源帧真实校验值（SC_GET/AC_GET），地面站据此确认通信完成
    // TX 非阻塞保护: 缓冲不足时跳过回传, 避免阻塞控制环
    if (anoReplyTxFree() >= 12) // 0x00 校验帧 = 8 帧开销 + 3 DATA + 1 余量
    {
      s_ano_port->sendDataCheck(funcCode, rxSumCheck, rxAddCheck);
      ano_rx_check_sent++;
    }

    // 0xE0 参数命令: 检查是否为"读取设备信息"命令
    // 协议定义 DATA[0] 为 CMD 码: 0x00=读取设备信息, 0x01=读取参数个数, 0x02=读取参数值, 0x03=读取参数信息
    if (funcCode == ANO_FUNC_PARAM_CMD && len >= 1 && data[0] == 0x00)
    {
      // 0xE3 设备信息帧 = 8 帧开销 + DATA(9 + nameLen)，本机 27B
      if (anoReplyTxFree() >= 40)
      {
        s_ano_port->sendDeviceInfo(ANO_DEVICE_ID, ANO_HW_VERSION, ANO_SW_VERSION,
                              ANO_BL_VERSION, ANO_PT_VERSION, ANO_DEVICE_NAME);
        ano_rx_device_info_sent++;
      }
    }
    else
    {
      // 其余参数命令 / 参数写入 → 注册表读写（ano_params.cpp）
      anoParamsHandleRx(*s_ano_port, funcCode, data, len);
    }
  }

  // 0xF3 变量清单请求（AnoVars，只读不回 0x00 校验帧——仿 0xE2 语义）
  if (funcCode == 0xF3)
  {
    anoVarsHandleRx(*s_ano_port, funcCode, data, len);
  }
}

/**
 * @brief 调试模式任务（200Hz）
 *
 * ★ 2026-08-08 重构：DBG 检测放回 handleAnoCom 最前（receiveData 之前），
 *   否则 AnoCom 的 receiveData 会把 DBG 字节当协议帧头吃掉。
 *   本任务只在"调试模式已进入"时处理命令；进入检测在 handleAnoCom。
 */
void handleDebugTask()
{
  static char dbg_line[64];
  static uint8_t dbg_line_len = 0;

  // 2026-12-05：解锁瞬间强制退出 DBG，恢复遥测链路（与入口门控构成双保险）。
  // 地面未解锁时正常使用调试台；一旦遥控器解锁，DBG 立即关闭，
  // 避免飞行中遗留调试态导致遥测中断、调度被拉长。
  if (s_dbg_mode && g_is_unlocked) {
    cancelFlashExport();
    s_dbg_port->println(F("[DBG] 已解锁，自动退出调试模式，遥测恢复"));
    s_dbg_mode = false;
    s_dbg_port = &Serial6;
    s_dbg_last_activity_ms = 0;
    anoVarsListCancel();
    return;
  }

  if (!s_dbg_mode) {
#ifdef BFS_UNIFIED_RUN_MODE
    run_mode::ticket().value=0;
#endif
    return;
  }

  // 首次进入（任一入口置 true 后本项为 0）：起算空闲计时。
  // 退出时清零，下次进入自动重新起算，三处入口不必各自维护。
  if (s_dbg_last_activity_ms == 0) {
    s_dbg_last_activity_ms = millis();
  }

  // 2026-12-05：空闲超时兜底。上位机崩溃/拔线/忘关时不会有 exit 命令，
  // 固件在 10 分钟无输入后自行退出并恢复遥测，不会一直占着调试态。
  if (millis() - s_dbg_last_activity_ms > BFS_DBG_IDLE_TIMEOUT_MS) {
    s_dbg_port->println(F("[DBG] 空闲超时，自动退出调试模式，遥测恢复"));
    s_dbg_mode = false;
    s_dbg_port = &Serial6;
    s_dbg_last_activity_ms = 0;
    anoVarsListCancel();
    return;
  }

  // 2026-12-05：长列表分片优先推进（每拍 8 行，约 200B）。若此时有新的用户
  // 输入，则取消分片让交互命令优先，避免用户等待整个列表输出完。
  if (anoVarsListActive()) {
    if (s_dbg_port->available()) {
      anoVarsListCancel();
    } else {
      // 2026-12-05：分片粒度 8 → 32 行/拍。8 行/拍时长输出只有约 37 KB/s，
      // 成为 vars list 的瓶颈；32 行/拍约 150 KB/s（单拍输出 ~770 B、约 200 µs，
      // 仍在 5 ms 拍内且有 CPU 余量）。DBG 只在未解锁时可用，不影响飞行。
      anoVarsListStep(*s_dbg_port, 64);
      return;
    }
  }

  // 新命令（包括 exit）优先，禁止文本应答夹进尚未结束的页流。
  if (flashExportPending() && s_dbg_port->available()) {
    cancelFlashExport();
    s_exportBlockedUntil=millis()+1000u;
  }

  // 有新输入就刷新空闲计时（available 只查询不消费，交给 handleDebugConsole 处理）
  if (s_dbg_port->available()) {
    s_dbg_last_activity_ms = millis();
  }

  handleDebugConsole(*s_dbg_port, dbg_line, &dbg_line_len, sizeof(dbg_line), s_dbg_mode);
}

/**
 * @brief AnoCom 遥测/参数主任务（200Hz = 5ms，分组双环 + 单次 write）
 * @param 无（使用全局传感器/导航/控制状态，就地采集快照）
 * @return 无
 * @details 每次调用分三步：
 *          ① DBG 入口检测（必须在 receiveData 之前，见函数内注释）；
 *          ② 上行：`AnoCom.receiveData()` → `onAnoRxFrame()` 回调（参数/变量/校验帧）；
 *          ③ 下行：按 tick 取模分档组帧，同一 tick 的全部帧在
 *          `AnoComProtocol::beginGroup/endGroup` 之间累积，**一次 write**。
 *
 *          频率表（t = 200Hz tick 计数器，COMM-001 §3 与本实现的唯一对照）：
 *          | 档位 | 频率 | 判定 | 功能码 |
 *          |------|------|------|--------|
 *          | IMU | 100Hz | t%2==0（imu_tick） | 0x01 |
 *          | 姿态 | 100Hz | t%2==1（att_tick，与 IMU 错拍） | 0x03 |
 *          | 辅环 | 50Hz | t%4==1（fast_aux_tick） | 0x0A 0x21 0xF1 |
 *          | 位置 | 50Hz | t%4==0（pos_tick） | 0x08 |
 *          | 状态 | 50Hz | t%4==3（state_tick） | 0x05 0x07 |
 *          | 模式 | 5Hz | t%40==0（mode_tick） | 0x06 |
 *          | 电池 | 10Hz | t%20==4（bat_tick） | 0x0D |
 *          | 遥控 | 10Hz | t%20==6（rc_tick） | 0x40 |
 *          | PWM | 2Hz | t%100==8（pwm_tick） | 0x20 |
 *          | 目标速度 | 5Hz | t%40==8（tspeed_tick） | 0x0B |
 *          | GNSS | ~10Hz | t%10==2 + 新 PVT 去重 | 0x30 |
 *          | 磁力/温度 | 5Hz | t%40==27（mag_tick） | 0x02 |
 *          各档余数全部互不相等 → 同拍最多叠 2 档；0xF2 AnoVars 值帧在双环之外独立节流。
 *          2026-11-19 降载后总量约 9.1 KB/s（20K 档占 46%）。
 * @note   ① 快变字段（IMU/姿态/控制量/执行器）在函数开头**每 tick 采集**，陈旧度 ≤5ms；
 *            慢变字段在各档位分支内读取（GNSS 数据源本身 10Hz，提频只是重复旧值）。
 *         ② 发送前查 `Serial6.availableForWrite() < 190`（最坏同拍组 ≈175B）——
 *            不足则整拍跳过并计数 `ano_tx_skipped`，避免阻塞 5ms 控制周期。
 *         ③ 浮点安全：所有控制量经 `anoCtrlSafe`（isfinite + ±5000 限幅）后才缩放，
 *            因为 `constrain()` 对 NaN 无效。
 *         ④ 参数已按 0xE1 写入并 `applyFlightCtrlParams()` 的实例值发送，遥测即生效值。
 * @ref    COMM-001 §3（目标频率表）、§4 A3（组模式）、§4 B1/B2（双环与采集新鲜度）；
 *          PROTOCOL-001 §一.1（帧格式/小端）；AGENTS.md 踩坑记录（遥测双环结构）
 * @test   test_host/test_anocom_packing.cpp（组模式单次 write 与字节流等价）
 */
void handleAnoCom()
{
#ifdef BFS_GS_ONLY_MISSION_ARM
  applyPendingUart8Switch();
#endif
  if (run_mode::pilot()) {
  // 真遥控台架不接受 UART6 控制或 USB 参数帧。断开注入后的残余二进制同样不能触发调参。
  for (unsigned i=0;i<512 && Serial6.available();++i) Serial6.read();
  if (g_hil_mode || s_dbg_mode) return;
  static unsigned pilotPos=0;
  static constexpr char pilotDbg[]="DBG\n";
  for (unsigned i=0;i<512 && Serial8.available();++i) {
    const int c=Serial8.read();
    if (c=='\n') {
      if (pilotPos==3 && !g_is_unlocked) {
        s_dbg_mode=true;
        s_dbg_port=&Serial8;
        s_dbg_last_activity_ms=0;
        pilotPos=0;
        Serial8.println(F("[DBG] Debug mode ON (USB Serial8). Type 'help' / 'exit'."));
        return;
      }
      pilotPos=0;
    } else if (pilotPos<3 && c==pilotDbg[pilotPos]) ++pilotPos;
    else pilotPos=4;
  }
  return;
  }
  // ---- 调试模式入口检测（必须在 receiveData 之前！）----
  // 否则 AnoCom 的 receiveData 会把 "DBG\n" 字节当协议帧头（非 0xAB）丢弃。
  // 进入调试模式后 s_dbg_mode=true，下方跳过所有遥测逻辑。
  //
  // ★ 2026-08-08 修复（上行帧被吞 bug）：检测必须用 peek 且遇 AnoCom 帧头
  //   （0xAB）立即停止消费——原实现 while(available) 无条件 read() 会把
  //   AnoCom 上行帧字节（0xAB 0x05 0xFF 0xE0...）当 DBG 字符读掉丢弃，
  //   导致 0xE0/0xE1 参数帧永远到不了 receiveData 回调（旧固件参数占位
  //   因此从未真正生效；遥测为下行不受影响）。peek 不消费字节，帧完整
  //   留给下方 receiveData 解析。
  static char dbg_line[64];
  static uint8_t dbg_line_len = 0;
  // ★ 2026-08-10 MAVLink 双向扩展：mavlink 模式下跳过 DBG 扫描——
  //   QGC 上行帧（0xFD 开头）会被扫描器当 DBG 行逐字节吃掉（静默丢弃全部
  //   PARAM_REQUEST/COMMAND）。proto 切换本身在 DBG 模式完成，mavlink 模式
  //   不需要再进 DBG（重启回 anocom）。
  // ★ 2026-09-01 修复（MAJOR）：跨 tick 分片在流期间（rxStalled 未超时）不跑 DBG 扫描，保护续帧。
  // 2026-12-29 修复：100ms 残帧超时自愈前移到 DBG 扫描和 receiveData() 之前。
  // 原逻辑放在 receiveData() 之后，刚满 100ms 的边界拍上 DBG\n 会先被 receiveData() 当残帧字节吞掉。
  // 前移到此处后超时同拍先 rxReset 再扫 DBG；未超时窗口被吞的首包由 LinkHub ver 探针确认自动重发兜底。
  // 保持 100ms 超时保护 LR24 电台跨包参数帧，仅将 rxReset 前移到扫描与 receiveData 之前同拍生效。
  static uint32_t rx_stall_since = 0;
  const auto dbg_scan_decision = bfs::comm::arbitrateAnoRxStall(
      s_dbg_mode, s_mav_active, AnoCom.rxStalled(), millis(), rx_stall_since);
  if (dbg_scan_decision.reset_rx)
  {
    AnoCom.rxReset();
  }
  rx_stall_since = dbg_scan_decision.next_stall_since_ms;

  if (dbg_scan_decision.run_dbg_scan && !s_dbg_mode) {
    while (Serial6.available()) {
      int c = Serial6.peek();
      if (c == ANO_FRAME_HEAD) {
        // AnoCom 帧头：停止消费，未匹配的 DBG 行丢弃
        dbg_line_len = 0;
        break;
      }
      Serial6.read();   // 非帧头字节才消费
      if (c == '\n') {
        if (dbg_line_len == 3 && dbg_line[0] == 'D' && dbg_line[1] == 'B' && dbg_line[2] == 'G') {
          // 2026-12-05：解锁状态下拒绝进入 DBG——飞行中误触发会停遥测、改变时序。
          // 地面（未解锁）调试不受影响；已进 DBG 后解锁由 handleDebugTask 自动退出。
          if (g_is_unlocked) {
            dbg_line_len = 0;
            Serial6.println(F("[DBG] 已解锁，拒绝进入调试模式（保持遥测与时序）"));
            break;
          }
          s_dbg_mode = true;
          s_dbg_port = &Serial6;   // 必须同步绑定命令收发口，避免上次 USB DBG 残留指针指向 Serial8
          s_dbg_last_activity_ms = 0;
          dbg_line_len = 0;
          Serial6.println(F("[DBG] Debug mode ON. Type 'help' for commands, 'exit' to quit."));
          return;
        }
        dbg_line_len = 0;  // 非匹配行，丢弃
      } else if (dbg_line_len < (int)(sizeof(dbg_line) - 1)) {
        dbg_line[dbg_line_len++] = (char)c;
      }
    }
  }


#ifdef BFS_DBG_USB_SERIAL8
   // ★ 2026-11-05：USB 调试口（Serial8）DBG 入口——没有数传接线时也能进控制台。
   // 非 0xAB 帧头字节才可消费作 DBG 文本；遇 0xAB 留给 AnoComUsb.receiveData() 解析。
   // 进入后 s_dbg_port 指向 Serial8 并暂停 USB 遥测，命令回显与打印都走 USB。
  // 两口独立保留文本行。USB 跨拍载荷不能被 DBG 扫描吃掉或被另一口拼成命令。
  static char usbLine[64];
  static uint8_t usbLen=0;
  bool usbScan=true;
#ifdef BFS_ANOCOM_ON_USB
  static uint32_t usbSince=0;
  const auto usbPlan=bfs::comm::arbitrateAnoRxStall(s_dbg_mode || g_hil_mode
#ifdef BFS_GS_ONLY_MISSION_ARM
                                                    || s_uart8_mav
#endif
                                                    , false,
      !run_mode::bench() && !s_mav_active
#ifdef BFS_GS_ONLY_MISSION_ARM
      && !s_uart8_mav
#endif
      && AnoComUsb.rxStalled(), millis(), usbSince);
  if (usbPlan.reset_rx) AnoComUsb.rxReset();
  usbSince=usbPlan.next_stall_since_ms;
  usbScan=usbPlan.run_dbg_scan;
#endif
  if (usbScan && !s_dbg_mode && !g_hil_mode
#ifdef BFS_GS_ONLY_MISSION_ARM
      && !s_uart8_mav
#endif
      ) {
    while (Serial8.available() && !s_dbg_mode) {
      const int c = Serial8.peek();
      // AnoCom 帧头：停止消费，整帧留给 AnoComUsb.receiveData() 解析
      // （BFS_ANOCOM_ON_USB 时该口同时承载参数链路，不能用 DBG 扫描器吞字节）
      if (c == ANO_FRAME_HEAD && !run_mode::bench() && !s_mav_active) {
        usbLen = 0;
        break;
      }
      Serial8.read();
      if (c == '\n') {
        if (usbLen == 3 && usbLine[0] == 'D' && usbLine[1] == 'B' && usbLine[2] == 'G') {
          // 2026-12-05：解锁状态下拒绝进入 DBG（同 Serial6 口径）。
          if (g_is_unlocked) {
            usbLen = 0;
            Serial8.println(F("[DBG] 已解锁，拒绝进入调试模式（保持遥测与时序）"));
            break;
          }
          s_dbg_mode = true;
          s_dbg_port = &Serial8;
          s_dbg_last_activity_ms = 0;
          usbLen = 0;
          Serial8.println(F("[DBG] Debug mode ON (USB Serial8). Type 'help' / 'exit'."));
          return;
        }
        usbLen = 0;
      } else if (usbLen < (int)(sizeof(usbLine) - 1)) {
        usbLine[usbLen++] = (char)c;
      }
    }
  }
#endif

  // 调试模式下跳过所有遥测逻辑（RX/TX 都由 handleDebugTask 接管）
  if (s_dbg_mode) {
    return;
  }

  // ---- 遥测协议切换（DBG `proto` 命令）----
  // MAVLink v2 模式：遥测下行 + 上行命令（QGC/MP 可连，参数读写/命令/STATUSTEXT
  // 双向——2026-08-10 双向扩展）。AnoCom 上行帧解析/参数链路随之停用。
  // 切换不重烧。
  if (s_mav_active
#ifdef BFS_GS_ONLY_MISSION_ARM
      && !s_uart8_mav
#endif
      ) {
    // 上行：逐字节喂 mavlink_parse_char（MAVLINK_COMM_0 静态零初始化即用）
    // 同时识别 DBG 转义序列：MAVLink 模式无 AnoCom DBG 扫描，若不识别，
    // 只能物理复位才能切回 AnoCom。转义字节不喂 MAVLink。
    // 只在 MAVLink 帧边界扫描文本。坐标/分片的二进制载荷也可能恰好包含 DBG 换行。
    static uint32_t lastMavByte=0;
    static uint8_t esc_idx = 0;
    static uint8_t esc_buf[4] = {0};
    static const char kEsc[4] = {'D', 'B', 'G', '\n'};
    auto feed = [](uint8_t c) {
      mavlink_message_t msg;
      mavlink_status_t status;
      if (mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status) == MAVLINK_FRAMING_OK)
      {
        mavlinkHandleRx(msg);
      }
    };
    while (Serial6.available()) {
      const uint8_t c = (uint8_t)Serial6.read();
      const uint32_t rxTime=millis();
      if (rxTime-lastMavByte>120u) {
        mavlink_reset_channel_status(MAVLINK_COMM_0);
        esc_idx=0;
      }
      lastMavByte=rxTime;
      const auto parseState=mavlink_get_channel_status(MAVLINK_COMM_0)->parse_state;
      if (parseState!=MAVLINK_PARSE_STATE_IDLE && parseState!=MAVLINK_PARSE_STATE_UNINIT) {
        feed(c); continue;
      }
      if (esc_idx > 0 || c == (uint8_t)kEsc[0]) {
        if (c == (uint8_t)kEsc[esc_idx]) {
          esc_buf[esc_idx++] = c;
          if (esc_idx == 4) {
            esc_idx = 0;
            // 2026-12-05：解锁状态下拒绝从 MAVLink 切回 DBG。
            if (g_is_unlocked) {
              Serial6.println(F("[DBG] 已解锁，拒绝进入调试模式（保持遥测与时序）"));
              continue;
            }
            s_mav_active = false;
            s_dbg_mode = true;
            s_dbg_port = &Serial6;
            s_dbg_last_activity_ms = 0;
            Serial6.println(F("[DBG] Debug mode ON (from MAVLink). Type 'help'."));
            return;
          }
          continue;
        }
        // 不匹配：把已缓存前缀原样喂 MAVLink，再处理当前字节
        for (uint8_t i = 0; i < esc_idx; ++i) { feed(esc_buf[i]); }
        esc_idx = 0;
        if (c == (uint8_t)kEsc[0]) { esc_buf[esc_idx++] = c; continue; }
      }
      feed(c);
    }
    mavlinkSendTelemetry();
    return;
  }

  // ---- 上行接收: 消费 Serial6 缓冲区中的上行帧 ----
  // receiveData() 内部 while(available) 读空, 帧校验通过后调用 onAnoRxFrame 回调。
  // 首次调用时注册回调 (静态初始化保证只注册一次)。
  static bool rx_callback_registered = false;
  if (!rx_callback_registered)
  {
    AnoCom.setRxCallback(onAnoRxFrame);
    rx_callback_registered = true;
  }
  AnoCom.receiveData();
#ifdef BFS_ANOCOM_ON_USB
  // ★ USB 调试口的 AnoCom 上行（参数读写/变量请求）：匿名上位机或 LinkHub 插 USB 即可调参。
  //   下行遥测在下方与 Serial6 同源组包发到 AnoComUsb（Serial8），DBG 模式下整体跳过。
  // ★ HIL 模式下必须跳过：Serial8 此刻是 HIL 二进制注入口，receiveData() 会
  //   while(available) 读空缓冲区去找 0xAB 帧头，把 HIL 帧的字节整批吃掉。
  //   它和上面的 DBG 扫描器、handleImuTask 的 hil_link::poll 是同一个口上的
  //   三个消费者，谁也拿不到完整数据；任务按注册顺序执行，所以丢帧取决于
  //   哪一拍先到期——表现为随机的注入丢失，而不是稳定失败。
  if (!g_hil_mode && !run_mode::bench()
#ifdef BFS_GS_ONLY_MISSION_ARM
      && !s_uart8_mav
#endif
      )
  {
    static bool usb_rx_callback_registered = false;
    if (!usb_rx_callback_registered)
    {
      AnoComUsb.setRxCallback(onAnoRxFrame);
      usb_rx_callback_registered = true;
    }
    s_ano_port = &AnoComUsb;
    AnoComUsb.receiveData();
    s_ano_port = &AnoCom;
  }
#ifdef BFS_GS_ONLY_MISSION_ARM
  // UART8 MAVLink 模式：Serial8 单一读取者改为 MAVLink 解析，并停发一切 AnoCom 下行
  if (s_uart8_mav && !g_hil_mode) {
    static uint32_t lastUsbMavByte = 0;
    static uint8_t uesc_idx = 0;
    static uint8_t uesc_buf[4] = {0};
    static const char uEsc[4] = {'D', 'B', 'G', '\n'};
    unsigned budget = 0;
    while (Serial8.available() && budget++ < 512) {
      const uint8_t c = (uint8_t)Serial8.read();
      const uint32_t rxTime = millis();
      if (rxTime - lastUsbMavByte > 120u) {
        mavlink_reset_channel_status(MAVLINK_COMM_0);
        uesc_idx = 0;
      }
      lastUsbMavByte = rxTime;
      auto feedMav = [](uint8_t b) {
        mavlink_message_t m;
        mavlink_status_t st;
        if (mavlink_parse_char(MAVLINK_COMM_0, b, &m, &st) == MAVLINK_FRAMING_OK) {
          mavlinkHandleRx(m);
        }
      };
      const auto ps = mavlink_get_channel_status(MAVLINK_COMM_0)->parse_state;
      if (ps != MAVLINK_PARSE_STATE_IDLE && ps != MAVLINK_PARSE_STATE_UNINIT) {
        feedMav(c);
        continue;
      }
      if (uesc_idx > 0 || c == (uint8_t)uEsc[0]) {
        if (c == (uint8_t)uEsc[uesc_idx]) {
          uesc_buf[uesc_idx++] = c;
          if (uesc_idx == 4) {
            uesc_idx = 0;
            if (!g_is_unlocked) {
              s_uart8_mav = false;
              mavlinkBridgeSetUart(nullptr);
              s_mav_active = false;
              s_dbg_mode = true;
              s_dbg_port = &Serial8;
              s_dbg_last_activity_ms = 0;
              Serial8.println(F("[DBG] Debug mode ON (from UART8 MAVLink). Type 'help'."));
              return;
            }
          }
          continue;
        }
        for (uint8_t i = 0; i < uesc_idx; ++i) feedMav(uesc_buf[i]);
        uesc_idx = 0;
        if (c == (uint8_t)uEsc[0]) { uesc_buf[uesc_idx++] = c; continue; }
      }
      feedMav(c);
    }
    mavlinkSendTelemetry();
    return;
  }
#endif
#endif
  // （AnoCom 半帧自愈已前移到 handleAnoCom 的 DBG 扫描之前，由 DbgEntryScanPlan.h 统一仲裁）

  // ---- 下行发送（★ 2026-08-10 COMM-001 B1/B2 双环重构）----
  // 200Hz tick 分档：快环（IMU/欧拉/目标姿态/控制量/执行器）100Hz 奇数 tick；
  // 慢环（位置 50Hz / RC 25Hz / 显示帧 25Hz / GPS·氧压 10Hz）偶数 tick 按余数错开，
  // 快/慢环永不碰撞。同 tick 多帧用组模式（beginGroup/endGroup）合并单次 write（COMM-001 A3）。
  // 快变字段每 tick 采集（陈旧度 ≤5ms），慢变字段在各自档位 tick 采集。
  static uint32_t s_tele_tick = 0;

  // 遥测控制量安全转换：isfinite 防 NaN/Inf（constrain 对 NaN 无效），
  // 限幅到协议 ±5000 量程，异常值归零仅损坏显示不影响飞行。
  auto anoCtrlSafe = [](float v) -> float {
    return (isfinite(v)) ? constrain(v, -5000.0f, 5000.0f) : 0.0f;
  };

  // ---- 快环字段采集（每 tick，陈旧度 ≤5ms）----
  // IMU (来自DETA100的IMU_Packet)
  const float acc_x_ano = IMU_Packet.accelerometer_x;          // m/s^2
  const float acc_y_ano = IMU_Packet.accelerometer_y;          // m/s^2
  const float acc_z_ano = IMU_Packet.accelerometer_z;          // m/s^2
  const float gyr_x_ano = IMU_Packet.gyroscope_x * RAD_TO_DEG; // deg/s
  const float gyr_y_ano = IMU_Packet.gyroscope_y * RAD_TO_DEG; // deg/s
  const float gyr_z_ano = IMU_Packet.gyroscope_z * RAD_TO_DEG; // deg/s

  // AHRS 姿态（DETA100）
  const float roll_ano = AHRS_Packet.Roll * RAD_TO_DEG;
  const float pitch_ano = AHRS_Packet.Pitch * RAD_TO_DEG;
  // 航向 0-2π → -π~π 以便显示
  const float yaw_ano = (AHRS_Packet.Heading > M_PI)
                            ? (AHRS_Packet.Heading - 2 * M_PI) * RAD_TO_DEG
                            : AHRS_Packet.Heading * RAD_TO_DEG; // deg
  uint8_t fusionSta = nav_system_initialized; // EKF初始化融合状态
  // 编码数据源信息到 fusionSta 高位: bit7=DETA100在线, bit6=数据源类型(0=内置,1=DETA100)
  if (deta100_online)
    fusionSta |= 0x80;
  if (nav_data_source == NavDataSource::DETA100)
    fusionSta |= 0x40;

  // 控制量 (GNC 输出 gnc_tel)，经 anoCtrlSafe 限幅 ±5000 + NaN 防护
  // 0x21 保持既有物理域协议：alpha_ref_radps2 ×10，避免破坏官方上位机兼容和量程。
  const float roll_ctrl_ano = anoCtrlSafe(gnc_tel.alpha_ref_radps2[0] * 10.0f);
  const float pitch_ctrl_ano = anoCtrlSafe(gnc_tel.alpha_ref_radps2[1] * 10.0f);
  const float yaw_ctrl_ano = anoCtrlSafe(gnc_tel.alpha_ref_radps2[2] * 10.0f);
  const float throttle_ctrl_ano = anoCtrlSafe(throttlePercent * 10.0f);   // 油门百分比 ×10

  // 目标值（来自控制逻辑）
  const float target_speed_x_ano = targetVelNorth * 100;           // 水平目标速度X
  const float target_speed_y_ano = targetVelEast * 100;            // 水平目标速度Y
  const float target_speed_z_ano = target_vertical_velocity * 100; // 目标垂直速度
  const float target_roll_ano = rollTarget * 100;                  // 目标滚转角 (deg)
  const float target_pitch_ano = pitchTarget * 100;                // 目标俯仰角 (deg)
  const float target_yaw_ano = gnc_tel.omega_ref_dps[2] * 100;     // 目标偏航角速率 (deg/s)

  // 执行器输出（0xF1 帧）
  const float tvc_front_ano = g_tvc_upper_deg;   // 上摆座角指令 deg
  const float tvc_rear_ano = g_tvc_lower_deg;    // 下摆座角指令 deg
  const float mot_front_ano = ch3_output;        // 前电机输出 %
  const float mot_rear_ano = ch4_output;         // 尾电机输出 %
  const float dw_ano = gnc_tel.dw;               // 差速 Δω（归一化）
  const uint8_t act_sat_ano = (gnc_tel.alloc_sat[0] ? 0x01 : 0) |
                              (gnc_tel.alloc_sat[1] ? 0x02 : 0) |
                              (gnc_tel.alloc_sat[2] ? 0x04 : 0);

  // ---- tick 分档判定 ----
  const uint32_t t = s_tele_tick++;
  // ★ 2026-11-06 遥测降载（微空 LR24，20K 档 = 20 KB/s = 160 kbps，不是 20 kbps）：
  //   原分频按 921600 全速链路设计，总发送量 6.9 KB/s 只占 20K 档 34%。
  //   当时观测到「所有功能码统一掉到 21.24 Hz」，一度误判为无线容量不足；
  //   实际根因是测量脚本丢块边界帧（见 tools/measure_link.py 头部注释），
  //   原始字节交叉验证确认链路 100% 校验通过。降载是带宽分配选择，不是容量所迫。
  // ★ 2026-11-06 榨干 20K 档余量（核心状态优先占空口，辅助量按需拉）：
  //   原则——核心状态（IMU 原始/姿态/位置/速度/控制）应尽量贴近控制环频率，
  //   辅助量（PWM/角速度副本/状态字）降频腾带宽。
  //   负载大头：IMU 200Hz（振动分析）+ 欧拉 100Hz + 位置/控制 50Hz；
  //   2026-11-12 模式 100→5Hz、欧拉 200→100Hz、位置 100→50Hz、GPS 由 2Hz 改跟随定位率。
  //   辅助量保持低频是带宽分配选择：核心状态优先占用空口，辅助量按需拉（AnoVars）。
  const bool fast_tick = true;               // 每拍 200Hz 组帧节拍（0x01 自身降到 100Hz，见 imu_tick）
  // ★ 2026-11-19 降载（20K 档 12.27→约 9.1 KB/s，占用 61%→46%）：
  //   0x01 由 200Hz 降到 100Hz——振动分析改走 AnoVars 按需拉（`vars add` + `vars rate`），
  //   不再全时广播 4.2 KB/s；遥测显示 100Hz 对地面站无差别。
  const bool imu_tick  = (t % 2 == 0);       // 100Hz 0x01 IMU 原始
  const bool att_tick  = (t % 2 == 1);       // 100Hz 0x03 姿态欧拉（2026-11-19 按用户要求保留 100Hz 供数据分析；奇数拍，与 imu_tick 完全错开）
  const bool fast_aux_tick = (t % 4 == 1);   //  50Hz 0x0A 目标姿态 / 0x21 控制量 / 0xF1 执行器
  const bool state_tick = (t % 4 == 3);      //  50Hz 0x07 飞行速度 / 0x05 高度数据
  const bool mode_tick  = (t % 40 == 0);     //   5Hz 0x06 模式解锁（离散状态字）
  // 5Hz 0x02 磁力计/温度（2026-11-19 新增）：磁链路是当前标定与门控攻坚点，但
  // CSV DataLog 13 通道不含磁、0xF2 又是单变量轮发，现场拿不到三轴连续量。
  // 相位取 27（t%20=7，奇数拍），与 mode(0)/bat(4)/rc(6)/disp(8)/gps(2) 全部错开；
  // 只与 state_tick(0x07/0x05，约 25B) 同拍，合计仍远低于 190B 发送守卫。
  const bool mag_tick   = (t % 40 == 27);

  const bool pos_tick  = (t % 4 == 0);       //  50Hz 0x08 位置偏移（2026-11-12 由 100Hz 降，轨迹分析足够）
  const bool bat_tick  = (t % 20 == 4);      //  10Hz 0x0D 电池/氧压
  const bool rc_tick   = (t % 20 == 6);      //  10Hz 0x40 遥控（观察摇杆）
  // 0x20 PWM 与 0xF1 执行器帧信息重叠（0xF1 已含摆角/电机%/差速），只留低频观察；
  // 0x0B 目标速度是调参观察量，与 0x21/0x0A 同属控制目标，5Hz 足够。
  const bool pwm_tick    = (t % 100 == 8);   //   2Hz 0x20 PWM
  const bool tspeed_tick = (t % 40 == 8);    //   5Hz 0x0B 目标速度
  const bool gps_tick  = (t % 10 == 2);      //  20Hz 轮询；块内按新 PVT 去重→实际跟随 GNSS 定位率（F9P 8Hz/F10N 10Hz）

#ifdef BFS_ANOCOM_ON_USB
  // 串口 8（USB）与串口 6（数传）共享同一拍采集值与多速率分频，各自独立组包和背压计数。
  // USB 遥测在 DBG（本函数前段已返回）、Flash 导出、HIL、台架 bench/pilot 或 MAVLink 模式下暂停。
  const uint8_t tele_targets = (s_usbTeleEnabled && !g_hil_mode && !run_mode::bench() &&
                                !run_mode::pilot() && !s_mav_active
#ifdef BFS_GS_ONLY_MISSION_ARM
                                && !s_uart8_mav
#endif
                                && !flashExportPending()) ? 2U : 1U;
#else
  const uint8_t tele_targets = 1U;
#endif
  for (uint8_t target = 0; target < tele_targets; ++target)
  {
#ifdef BFS_ANOCOM_ON_USB
    AnoComProtocol &ano = (target == 0) ? AnoCom : AnoComUsb;
    auto &tele_uart = (target == 0) ? Serial6 : Serial8;
#else
    AnoComProtocol &ano = AnoCom;
    auto &tele_uart = Serial6;
#endif
    const uint8_t ti = target;
    if (fast_tick || mode_tick || state_tick || pos_tick || bat_tick || rc_tick || pwm_tick || tspeed_tick || gps_tick || mag_tick)
    {
    // 非阻塞保护：按本 tick 最大组需求检查 TX 缓冲，不足跳过本目标发送。
    // ★ 2026-08-10 全面审查修复：最坏组（t≡30 同拍）≈ 175B——保守守卫取 190B。
    if (tele_uart.availableForWrite() < 190)
    {
      if (target == 0) ano_tx_skipped++;
      else s_usb_tele_skipped++;
    }
    else
    {
      ano.beginGroup();   // 组模式：同 tick 多帧合并单次 write（COMM-001 A3）

      // ---- 快环：IMU 200Hz（每拍）；欧拉 100Hz；目标姿态 + 控制量 + 执行器（50Hz）----
      if (fast_tick)
      {
        // 0x01 惯性传感器数据（13B）：ACC int16×3 [cm/s²] + GYR int16×3
        // （32768↔2000 deg/s，组包处 ×16.384）+ SHOCK u8。@ref PROTOCOL-001 §二.1.1
        // ★ 2026-11-19 降载：100Hz（imu_tick）。振动分析按需拉：
        //   单变量可 `vars add imu_raw_gz` + `vars rate 200` 稳定 200Hz；
        //   六轴同时高速受 0xF2 轮转发限制（每变量 ≈ 帧率/变量数），需要全六轴
        //   200Hz 原始波形时回退本分频或烧调试版，不要指望 0xF2 轮转凑频谱。
        if (imu_tick)
        {
          ano.sendIMUData(acc_x_ano, acc_y_ano, acc_z_ano, gyr_x_ano, gyr_y_ano, gyr_z_ano, 0);
        }
        // 0x03 飞控姿态欧拉角（7B）：ROL/PIT/YAW int16 ×100 [deg] + FUSION_STA u8。
        // FUSION_STA 为固件自定义位域：bit7=DETA100 在线、bit6=数据源=DETA100、
        // 低 6 位=nav_system_initialized（EKF 融合状态）。@ref PROTOCOL-001 §二.1.3
        // ★ 2026-11-12 由 200Hz 降到 100Hz：姿态主显示 100Hz 已足够平滑（曲线无台阶），
        //   省下带宽给 GNSS 等有效载荷。IMU 原始量仍 200Hz（振动分析需要）。
        if (att_tick)
        {
          ano.sendAttitudeEuler(roll_ano, pitch_ano, yaw_ano, fusionSta); // `system_id` = 1
        }
        // 0x0A 目标姿态（6B）：3×int16 ×100。★ 第 3 字段在官方手册是目标航向角，
        // 本工程承载的是目标航向**角速率** [deg/s]（航向为纯速率指令，无角度回中），
        // GCS 侧 decode_target_attitude 同口径；字节/缩放不变。@ref PROTOCOL-001 §二.1.9
        if (fast_aux_tick)
        {
          ano.sendTargetAttitude(target_roll_ano, target_pitch_ano, target_yaw_ano);
        }
        // 参数顺序必须与 AnoComProtocol::sendAttitudeControl(ctrlRol, ctrlPit, ctrlThr, ctrlYaw) 一致：
        // 第3个参数是油门、第4个是偏航（曾错位传成 yaw, throttle，导致地面站油门/偏航字段互换）
        // 0x21 姿态控制量（8B）：4×int16，统一 ±5000 量程。本工程语义为
        // alpha_ref_radps2×10 [rad/s²]（角加速度指令）+ thr%×10，非官方“控制量”。
        // @ref PROTOCOL-001 §二.2.2 + 本工程差异对照表（0x21 行）
        if (fast_aux_tick)
        {
          ano.sendAttitudeControl(roll_ctrl_ano, pitch_ctrl_ano, throttle_ctrl_ano, yaw_ctrl_ano);
        }
#ifdef BFS_ANOCOM_DIAG
        // 0xF4 运行时健康帧（灵活格式帧）——**仅调试环境编译**。
        // 匿名助手 2.0.11 不解析 0xF4/0xF5 这类灵活格式帧，实飞固件发了也看不到，
        // 白占约 250 B/s。Flight 环境不定义 BFS_ANOCOM_DIAG，这两帧整个不编译。
        // 2026-12-05：改为运行时开关（默认开启，DBG `diag off` 关闭）。
        if (s_anoComDiagEnabled)
        {
          uint8_t imu_health[36];
          float imu_ring_drop = 0.0f;
          float imu_isr_empty = 0.0f;
#ifdef BFS_IMU_ISR_RING
          imu_ring_drop = static_cast<float>(imuRingDropCount());
          imu_isr_empty = static_cast<float>(imuIsrEmptyCount());
#endif
          // ★ 2026-11-06 充实：Flight 版未开 BFS_IMU_PROF，原 6 个 prof 槽恒 0，
          //   白白浪费 24B/帧。改为装运行时健康指标——不连 DBG 就能在地面站上看
          //   CPU 负载、单趟最大耗时、主循环实际频率、遥测跳过和 ring 丢帧。
          //   字段含义（按顺序，全部 float）：
          //   [0] IMU 采样率 Hz   [1] CPU 千分比   [2] 单趟最大耗时 us
          //   [3] 主循环频率 Hz   [4] 统计窗口 ms  [5] 遥测发送跳过次数
          //   [6] ring 丢帧       [7] ring 空读   [8] 本帧序号（检测自身丢帧）
          static uint32_t s_loop_cnt[2] = {0, 0};
          static uint32_t s_loop_win_ms[2] = {0, 0};
          static float s_loop_hz[2] = {0.0f, 0.0f};
          static uint32_t s_health_seq[2] = {0, 0};
          s_loop_cnt[ti]++;
          const uint32_t now_ms = static_cast<uint32_t>(millis());
          if (s_loop_win_ms[ti] == 0) { s_loop_win_ms[ti] = now_ms; }
          if (now_ms - s_loop_win_ms[ti] >= 1000U)
          {
            s_loop_hz[ti] = s_loop_cnt[ti] * 1000.0f /
                            static_cast<float>(now_ms - s_loop_win_ms[ti]);
            s_loop_cnt[ti] = 0;
            s_loop_win_ms[ti] = now_ms;
          }
          const float imu_health_f[9] = {
              g_imu_health_sample_rate_hz,
              static_cast<float>(schedulerCpuPermille()),
              static_cast<float>(schedulerLoopMaxPassUs()),
              s_loop_hz[ti],
              static_cast<float>(schedulerWindowMs()),
              static_cast<float>(anoTelemetryTxSkipCount()),
              imu_ring_drop,
              imu_isr_empty,
              static_cast<float>(s_health_seq[ti]++)
          };
          std::memcpy(imu_health, imu_health_f, sizeof(imu_health));
          // 0xF4诊断帧降载：100Hz→约10Hz（空口反压会阻塞主循环，实测导致P1 ring积压）。
          static uint32_t s_imu_health_div[2] = {0, 0};
          // ★ 2026-11-06：0xF4 挂在 fast_tick 里，而 fast_tick 已从 100Hz 提到 200Hz。
          //   分频从 %10 改成 %40 才能维持 5Hz（改前实测跑到了 19Hz，白占 600B/s）。
          if ((++s_imu_health_div[ti] % 40U) == 0U)
          {
            ano.sendData(ANO_GND_STATION_ADDR,
                            static_cast<uint8_t>(ANO_FUNC_FLEX_DATA_START + 3),
                            imu_health, sizeof(imu_health));
          }
        }
        // 0xF5 链路诊断（1Hz）：序列/运行时间/发送跳过/丢组/导航与ring状态。
        // 与 0xF4 同属 BFS_ANOCOM_DIAG（匿名助手不解析灵活格式帧）。
        // 空口/PC丢帧时序列仍连续；板子停或协议丢帧时序列/计数会暴露。
        // 2026-12-05：同样受运行时开关控制（`diag off` 时 0xF4/0xF5 均停发）。
        if (s_anoComDiagEnabled && (t % 200U) == 1U)
        {
          uint8_t diag[32];
          static uint32_t s_diag_seq[2] = {0, 0};
          auto put32 = [](uint8_t *p, uint32_t v) {
            p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF;
            p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
          };
          put32(diag + 0, s_diag_seq[ti]++);
          put32(diag + 4, millis());
          put32(diag + 8, anoTelemetryTxSkipCount());
          put32(diag + 12, ano.txDropped());
          put32(diag + 16, mavTelemetryTxSkipCount());
          put32(diag + 20, g_nav_gap_max_us / 1000U);
          uint32_t ring_drop = 0, isr_empty = 0;
#ifdef BFS_IMU_ISR_RING
          ring_drop = imuRingDropCount();
          isr_empty = imuIsrEmptyCount();
#endif
          put32(diag + 24, ring_drop);
          put32(diag + 28, isr_empty);
          ano.sendData(ANO_GND_STATION_ADDR,
                          static_cast<uint8_t>(ANO_FUNC_FLEX_DATA_START + 4),
                          diag, sizeof(diag));
        }
#endif  // BFS_ANOCOM_DIAG —— 0xF4/0xF5 到此为止，0xF1 执行器帧用户已配，必须保留

        // 执行器输出帧（手册用户自定义帧 0xF1）：前/下摆角 deg×100 int16、
        // 前/尾电机 %×10 u16、差速 Δω×1000 int16、饱和标记 u8、预留 u8
        if (fast_aux_tick)
        {
          uint8_t act[12];
          auto put16 = [](uint8_t *p, int32_t v) { p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; };
          // ★ 2026-09-01 修复：与 0x21 同策略补 NaN 防护（anoCtrlSafe 限幅 ±5000 + isfinite）
          put16(act + 0, (int16_t)anoCtrlSafe(tvc_front_ano * 100.0f));
          put16(act + 2, (int16_t)anoCtrlSafe(tvc_rear_ano * 100.0f));
          put16(act + 4, (uint16_t)constrain(mot_front_ano * 10.0f, 0.0f, 1000.0f));
          put16(act + 6, (uint16_t)constrain(mot_rear_ano * 10.0f, 0.0f, 1000.0f));
          put16(act + 8, (int16_t)constrain(dw_ano * 1000.0f, -32768.0f, 32767.0f));
          act[10] = act_sat_ano;
          act[11] = 0;
          ano.sendData(ANO_GND_STATION_ADDR, ANO_FUNC_FLEX_DATA_START, act, 12);

    // HIL 下行状态帧（自定义协议，仅 HIL 模式发）：把执行器输出与当前姿态回给电脑，
    // 供 plant 闭环使用。字段顺序与 tools/hil/hil_proto.py 严格一致。
    if (g_hil_mode && !hil_link::monitoring())
    {
      float hv[10];
      hv[0] = tvc_front_ano;
      hv[1] = tvc_rear_ano;
      hv[2] = mot_front_ano;
      hv[3] = mot_rear_ano;
      hv[4] = dw_ano;
      hv[5] = AHRS_Packet.Roll;
      hv[6] = AHRS_Packet.Pitch;
      hv[7] = AHRS_Packet.Heading;
      hv[8] = estimated_height;
      hv[9] = gnc_tel.dw;
      uint8_t hb[64];
      const uint16_t hlen = hil_link::buildStatus(hb, hv);
      Serial8.write(hb, hlen);

      // 垂直环诊断帧：把 EKF 垂速、气压观测的采纳情况与最终油门一起发回，
      // 用于定位「电机在 0 与 80% 之间 bang-bang」到底是垂速噪声还是
      // 气压观测被拒导致的重观测冲突。只在 HIL 模式下发，实飞不增加带宽。
      {
        float dv[10];
        dv[0] = INS_GNSS_Packet.velocity_down;   // EKF 垂速（NED，向下正）
        dv[1] = estimated_velocity;              // 控制实际用的（向上正）
        dv[2] = INS_GNSS_Packet.location_down;   // EKF 位置 D
        dv[3] = estimated_height;                // 飞控高度
        dv[4] = baro_altitude;                   // 注入的气压高度
        dv[5] = baro_ekf_innovation_m;           // 气压创新项
        dv[6] = baro_ekf_test_ratio;             // NIS / 门限（>1 被拒）
        dv[7] = baro_ekf_fused ? 1.0f : 0.0f;    // 本帧是否融合
        dv[8] = ch3_output;                      // 最终油门 %
        dv[9] = static_cast<float>(g_nav_static_flag);  // 静止标志位
        uint8_t db[64];
        const uint16_t dlen = hil_link::buildDiag(db, dv);
        Serial8.write(db, dlen);

        // 0x83 遥控诊断：确认 HIL 注入的通道是否真的进了 raw_rc_values
        {
          float rv[10];
          rv[0] = static_cast<float>(raw_rc_values[4]);   // CH5 解锁通道
          rv[1] = static_cast<float>(raw_rc_values[2]);   // CH3 油门
          rv[2] = static_cast<float>(raw_rc_values[6]);   // CH7 模式
          rv[3] = isLinkUp ? 1.0f : 0.0f;
          rv[4] = g_is_unlocked ? 1.0f : 0.0f;
          rv[5] = static_cast<float>(g_hil_last_rc_ms ? 1 : 0);
          rv[6] = static_cast<float>(ControlMode::AUTO_ALTITUDE);
          rv[7] = static_cast<float>(getControlMode(static_cast<float>(raw_rc_values[6])));
          rv[8] = g_hil_mode ? 1.0f : 0.0f;
          rv[9] = static_cast<float>(g_nav_static_flag);
          uint8_t rb[64];
          const uint16_t rlen = hil_link::buildDiag2(rb, rv);
          Serial8.write(rb, rlen);
        }
      }

      // 目标要求「读 0xF1 执行器帧」：把同一份 12B 载荷按 AnoCom 格式再发一份到
      // Serial8，上位机按官方帧格式解析，不依赖自定义下行帧的字段重排。
      {
        uint8_t anoBuf[ANO_MAX_DATA_LEN + 8];
        const uint16_t alen = ano.buildFrame(
            anoBuf, 0, ANO_GND_STATION_ADDR, ANO_FUNC_FLEX_DATA_START, act, 12);
        Serial8.write(anoBuf, alen);
      }
    }
        }

        // 0x02 磁力计/温度帧（9B，官方定义 §二.1.2）：MAG_X/Y/Z int16 + TMP int16 + MAG_STA u8。
        // 5Hz 低频快照，用途是现场判断「磁矢量本身对不对」——椭球标定后三轴是否
        // 仍在参考场附近、倾角是否合理；融合是否生效继续看 AnoVars 的 mag_fused/mag_rej。
        // 单位：0.1 µT（int16 = µT×10，量程 ±3276.7 µT，覆盖 IST8310 满量程），
        //   对应 50 µT 场下约 0.11°/LSB，足够看标定偏差，不追求罗盘显示精度。
        // 数据源：与 EKF 完全同一份 sampleFRD()（椭球标定后、FRD 系，纯缓存读取零 I2C 开销）。
        // 温度：IST8310 无温度通道，填 IMU 芯片温度（1 Hz 更新），仅作环境记录。
        // MAG_STA 位：bit0 样本有效｜bit1 标定有效｜bit2 站点磁参考有效｜
        //   bit3 数据新鲜(<500 ms)｜bit4 自上帧以来有融合成功｜bit5 航向已初始对准。
        // ★ 不在这里放 last_gate_reason：该字段会被后续通过分支清空（2026-11-18 已定位），
        //   直接发会把「拒绝」显示成 none，重复踩坑；门控诊断仍走 AnoVars mag_gate。
        if (mag_tick)
        {
          const MagSample mag_smp = magSensor.sampleFRD();
          const uint32_t mag_age_ms = (mag_smp.seq != 0U)
                                          ? (uint32_t)((micros() - mag_smp.timestamp_us) / 1000U)
                                          : 0xFFFFFFFFU;
          uint8_t mag_sta = 0;
          if (mag_smp.seq != 0U) { mag_sta |= 0x01; }
          if (magSensor.calValid()) { mag_sta |= 0x02; }
          if (mag_status.ref_valid) { mag_sta |= 0x04; }
          if (mag_smp.seq != 0U && mag_age_ms < 500U) { mag_sta |= 0x08; }
          static uint32_t s_mag_fused_prev[2] = {0, 0};
          if (mag_status.fused != s_mag_fused_prev[ti]) { mag_sta |= 0x10; }
          s_mag_fused_prev[ti] = mag_status.fused;
          if (mag_status.init_source != 0U) { mag_sta |= 0x20; }
          auto mag_i16 = [](float ut) -> int16_t {
            const float scaled = ut * 10.0f;
            return isfinite(scaled)
                       ? static_cast<int16_t>(constrain(scaled, -32767.0f, 32767.0f))
                       : static_cast<int16_t>(0);
          };
          ano.sendMagPressTempData(mag_i16(mag_smp.x), mag_i16(mag_smp.y),
                                      mag_i16(mag_smp.z), imu_die_temp_c, mag_sta);
        }
      }

      // ---- 位置 50Hz（飞行轨迹分析，2026-11-12 由 100Hz 降）----
      if (pos_tick)
      {
        ano.sendPosOffset(relative_north * 100.0f, relative_east * 100.0f,
                             -relative_down * 100.0f); // 取反为高度 (cm)
      }

      // ---- RC 25Hz（遥控器数据帧，无遥控时 raw_rc 全 0）----
      if (rc_tick)
      {
        ano.sendRCData(raw_rc_values);
      }

      // ---- 核心飞行状态：速度/高度 50Hz（state_tick）；模式解锁独立 5Hz（mode_tick）----
      // ★ 2026-11-06 从原 disp_tick 拆出：速度/高度是判断“有没有在动、掉没掉高度”的
      //   直接依据，低频看不出起飞瞬间变化。
      // ★ 2026-11-12 0x06 模式/解锁由 100Hz 降到 5Hz：它是离散状态字，5Hz（200ms）
      //   足够反映模式/解锁变化，省下带宽给 GNSS 等有效载荷。
      if (mode_tick)
      {
        ano.sendFlightMode(static_cast<uint8_t>(g_current_flight_mode),
                              g_is_unlocked ? 1 : 0, 0, 0, 0);
      }

      if (state_tick)
      {
        // NED 速度（EKF 输出，向上为正；无 GNSS 时 ZUPT/Gravity 闭环约束）
        ano.sendFlightSpeed(INS_GNSS_Packet.velocity_north * 100,
                               INS_GNSS_Packet.velocity_east * 100,
                               -INS_GNSS_Packet.velocity_down * 100);
        // 高度：气压 / 2状态垂直KF / EKF融合（与 EKF 对比用，激光通道空闲）
        // ALT_STA 位图（@ref PROTOCOL-001 §5 工程定义）：bit0 气压新鲜有效、bit1 融合相对高度有效、bit2 气压健康疑似。
        bool baro_sta_fresh = true;
#ifdef ARDUINO_ARCH_STM32
        const bfs::BaroSampleStatus baro_sta_bs = baroSampleStatus();
        baro_sta_fresh = (g_hil_mode) || InsBaroObservationFresh(
            millis(), baro_sta_bs.last_sample_ms, baro_sta_bs.samples,
            baroMeasurementReady(), kInsBaroMaxFusionAgeMs);
#endif
        const bool fus_sta_valid =
            (nav_system_initialized && is_origin_lla_set) &&
            (!nav_initialized_with_fake_origin || indoorBaroRelativeHeightValid());
        const uint8_t alt_sta_byte =
            InsAltitudeStatusByte(baro_sta_fresh, fus_sta_valid, g_baro_health_suspect);
        ano.sendAltitudeData(baro_altitude, vfk_height, estimated_height, alt_sta_byte);
      }

      // ---- 辅助显示帧：PWM 2Hz + 目标速度 5Hz（调参观察量，无需高频）----
      if (pwm_tick)
      {
        // 0x20 手册语义 = PWM 控制量（0.01% 油门）：mix 输出级电机指令 % → ×100
        ano.sendPWMOutput((uint16_t)constrain(ch3_output * 100.0f, 0.0f, 10000.0f),
                             (uint16_t)constrain(ch4_output * 100.0f, 0.0f, 10000.0f),
                             0, 0, 0, 0, 0, 0);
      }
      if (tspeed_tick)
      {
        ano.sendTargetSpeed(target_speed_x_ano, target_speed_y_ano, target_speed_z_ano);
      }

      // ---- GPS：20Hz 轮询 + 新历元去重，实际帧率跟随 GNSS 定位率（F9P 8Hz / F10N 10Hz）----
      //   2026-11-12 由固定 2Hz 改为跟随接收机：2Hz 远低于定位率，GCS 会漏掉多数 GNSS
      //   更新；按新 PVT 去重后既不漏也不重复旧值。DETA100 模式 ubx PVT 计数不增，
      //   按其输出率约 10Hz（t%20）发送。
      const bool gps_deta100 = (nav_data_source == NavDataSource::DETA100) && deta100_online;
      static uint32_t s_gps_last_pvt[2] = {0, 0};
      const uint32_t gps_cur_pvt = ubx.nav_pvt_count();
      const bool gps_send = gps_deta100 ? (t % 20 == 2) : (gps_cur_pvt != s_gps_last_pvt[ti]);
      if (gps_tick && gps_send)
      {
        s_gps_last_pvt[ti] = gps_cur_pvt;
        // ★ 2026-08-10 全面审查修复：GPS 遥测数据源按 nav_data_source 分流——
        //   INTERNAL 取 ubx 缓存，DETA100 取 Status/Geodetic 包（两模式不可混用）。
        const bool deta100_gnss = gps_deta100;
        // 原始 GPS 遥测使用实机缓存。注入的新鲜度不能给真实缓存背书。
        const bool gnss_data_fresh = deta100_gnss
                                         ? deta100_online
                                         : !g_hil_mode && isGnssDataFreshForNav();
        // GNSS 信息（按数据源取字段）
        int8_t fix_type = 0;
        uint8_t num_sat = 0;
        float lon = 0, lat = 0, h_msl = 0, vn = 0, ve = 0, vd = 0, pdop = 0, vacc = 0, sacc = 0;
        if (deta100_gnss)
        {
          fix_type = Status_Packet.filter_status.gnss_fix_status;
          lon = (float)(Geodetic_Pos_Packet.longitude * RAD_TO_DEG);
          lat = (float)(Geodetic_Pos_Packet.latitude * RAD_TO_DEG);
          h_msl = (float)Geodetic_Pos_Packet.height;
          vacc = Geodetic_Pos_Packet.vAcc;
          // DETA100 无星数/PDOP/精度 API → 用 ubx 最后有效缓存（尽力而为）
          num_sat = ubx.num_sv();
          pdop = ubx.pdop();
          sacc = ubx.spd_acc_mps();
        }
        else if (gnss_data_fresh)
        {
          fix_type = (int8_t)ubx.fix();
          num_sat = ubx.num_sv();
          lon = ubx.lon_deg();
          lat = ubx.lat_deg();
          h_msl = ubx.alt_msl_m();
          pdop = ubx.pdop();
          sacc = ubx.spd_acc_mps();
          // ubx 无垂直精度 API；vacc 保持 0（Geodetic_Pos_Packet 为 DETA100 专用，INTERNAL 下不写）
        }
        const bool gnss_valid = deta100_gnss
                                    ? (fix_type >= 3)  // DETA100 GPSFixType 3D
                                    : ((ubx.fix() >= bfs::Ubx::FIX_3D) && gnss_data_fresh);
        if (gnss_valid)
        {
          if (deta100_gnss)
          {
            // DETA100 无独立速度包：用 EKF 融合输出（实时，语义为"导航速度"）
            vn = (float)INS_GNSS_Packet.velocity_north;
            ve = (float)INS_GNSS_Packet.velocity_east;
            vd = (float)(-INS_GNSS_Packet.velocity_down);  // 取反为向上为正
          }
          else
          {
            vn = ubx.north_vel_mps();  // m/s
            ve = ubx.east_vel_mps();   // m/s
            vd = -ubx.down_vel_mps();  // 取反为向上为正
          }
        }
        // ★ 2026-08-10 全面审查修复：实参交换为 (pdop, sacc, vacc)——此前传 (vacc, sacc)，
        //   使 data[21]=垂直精度、data[22]=速度精度，与手册 p[21]=SACC/p[22]=VACC 相反；
        //   GCS 解码标签因此也反（变量名与内容互换，前端未消费故未暴露）
        ano.sendGPSInfo1(fix_type, num_sat, lon, lat, h_msl, vn, ve, vd, pdop, sacc, vacc);
        // 氧压（发动机控制器回传，经 0x0D 电压/电流通道承载）+ 电池监测
        // 0x0D 电压电流（10B）：5×u16 = bat_V×100、bat_A×100、fc_V×100、fc_A×100、flags。
        // ★ 本工程 fc 两字段被占用为发动机氧压 P1/P2（`receivedP1/P2`，官方上位机忽略），
        // 电池侧优先 INA226，离线用 ADC。@ref PROTOCOL-001 §二.1.13 + 差异对照表（0x0D 行）
        // ★ 2026-11-06：0x0D 已拆到下方 bat_tick(10Hz) 单独发，此处不再重复发送。
      }

      // ---- 电池/氧压 10Hz（★ 2026-11-06 从 gps_tick 拆出，bat_tick=t%20）----
      //   低压告警与氧压监控不该等 1 秒——起飞前电池掉压要立刻看见。
      if (bat_tick)
      {
        const auto battery = flyingrc::batteryFrame();
        ano.sendVoltCurr(battery.mv / 1000.0f, battery.discharge_a,
                            receivedP1, receivedP2, 0);
      }

      ano.endGroup();   // 组缓冲一次 write
    }
    }
  }

  // ---- 0xF2 变量值帧（AnoVars 通用变量上报）----
  // 独立于双环发送：live-read watch 集合变量（最新值），自带节流（1-200Hz）
  // 与 availableForWrite 保护——不连带影响组2 发送（组2 已有 5 帧 ≈100B）。
  // watch 为空时零开销返回。50Hz 默认下 16 变量轮转 = 每变量 ~3Hz。
  if (Serial6.availableForWrite() >= 16) // 0xF2 帧 = 8 开销 + 6 DATA + 余量
  {
    anoVarsSendTick(AnoCom);
  }
}

/**
 * @brief CRSF 原始遥控接收任务（250Hz，可选注册）
 *
 * 从 Serial1 读一批字节 → `crsf_parse()`；成功则清空接收缓冲并退出，
 * 失败最多重试 `MAX_PARSE_ATTEMPTS`(3) 次后清缓冲等下一帧。
 * @note 现役链路走 `crsf.loop()`（库内状态机，见 main.cpp loop），本函数仅用于
 *       排查原始字节流；两者同时注册会争抢 Serial1 字节。
 */
void handleElrs()
{
  static uint8_t parse_buffer[CRSF_BUFFER_SIZE]; // 静态缓冲区，用于存储串口读取的数据
  const int MAX_PARSE_ATTEMPTS = 3;              // 最大解析尝试次数，防止卡死
  int parse_attempts_count = 0;                  // 当前解析尝试计数

  // 检查接收机串口是否有数据可读
  if (receiverSerial.available())
  {
    // 循环读取串口中所有可用的字节，直到成功解析或达到最大尝试次数
    while (receiverSerial.available() > 0 && parse_attempts_count < MAX_PARSE_ATTEMPTS)
    {
      // 从串口读取数据到解析缓冲区，最多读取CRSF_BUFFER_SIZE字节
      size_t numBytesRead = receiverSerial.readBytes(parse_buffer, CRSF_BUFFER_SIZE);

      if (numBytesRead > 0) // 确保实际读取到了数据
      {
        // 调用CRSF解析函数
        bool crsf_parse_result = crsf_parse(&parse_buffer[0], numBytesRead, // 使用实际读取的字节数
                                            raw_rc_values, &raw_rc_count,
                                            RC_INPUT_MAX_CHANNELS);
        if (crsf_parse_result) // 如果解析成功
        {
          // 清空串口缓冲区中剩余的字节，防止旧数据干扰下次解析
          while (receiverSerial.available())
          {
            receiverSerial.read();
          }
          break; // 解析成功，跳出内部while循环
        }
        else // 如果解析失败
        {
          parse_attempts_count++; // 增加尝试次数
                                  // (可选) 丢弃当前缓冲区内容或部分内容，尝试重新同步
                                  // 此处简化为清空串口，等待下一帧
          while (receiverSerial.available())
          {
            receiverSerial.read();
          }
        }
      }
      // else { delayMicroseconds(50); } // 如果没读到数据，可以稍作等待，避免空轮询太快
    }
  }

  // 如果尝试次数达到最大值仍未成功解析
  if (parse_attempts_count >= MAX_PARSE_ATTEMPTS)
  {
    Serial8.println("Max parse attempts reached without successful CRSF data parsing.");
    // (可选) 此处可以添加错误处理逻辑，例如重置某些状态或发出警告
  }
}

/**
 * @brief CRSF 通道转发任务（250Hz，可选注册）：接收发动机数据并回发 16 通道帧
 *
 * 通道改写规则（其余通道原样转发）：
 * - CH3 油门：`throttlePercent`(0-100) 线性映射回 988-2012
 * - CH5 解锁：`fuelOK` 为假时强制 1000（燃料联锁，即使遥控器已解锁）
 * - CH7 实验模式：固定 1000
 * @note 本任务与 `handleElrs()` 都消费 Serial1，现役配置两者均未注册
 *       （main.cpp 注册段注释），只保留用于台架联调。
 */
void handleCrsf()
{
  // (如果启用) 接收来自发动机控制器的数据
  receiveEngineData();

  // 如果成功接收到新的发动机数据，可以在此处理 (当前代码中未显式使用 receivedP1/P2)
  if (newEngineDataReceived)
  {
    // 在这里可以使用 receivedP1 和 receivedP2 的值进行进一步的处理
    // 例如：将接收到的P1和P2数据添加到CRSF数据包中发送出去
    // ... 处理 receivedP1 和 receivedP2 的代码 ...

    // 清除数据接收标志位，准备接收下一组数据
    newEngineDataReceived = false;
  }

  // 准备要发送的16个CRSF通道值
  uint16_t send_values[RC_INPUT_MAX_CHANNELS];

  // 通道1, 2: 通常是Roll, Pitch遥控输入，直接转发
  send_values[0] = raw_rc_values[0];
  send_values[1] = raw_rc_values[1];

  // 通道3: 油门，将计算得到的油门百分比 `throttlePercent` (0-100) 映射回CRSF的PWM范围 (988-2012)
  send_values[2] = static_cast<uint16_t>(mapFloat(throttlePercent, 0.0f, 100.0f, 988.0f, 2012.0f));

  // 通道4: Yaw遥控输入，直接转发
  send_values[3] = raw_rc_values[3];

  // 通道5: 解锁开关。根据燃料是否充足 (`fuelOK`) 进行安全联锁。
  // 如果燃料不足 (`fuelOK`为false)，则强制发送解锁通道为低值 (1000)，即使遥控器处于解锁位置。
  send_values[4] = fuelOK ? raw_rc_values[4] : 1000; // 如果fuelOK为true, 使用通道5原始值; 否则设为1000 (锁定)

  // 通道6: 点火开关，直接转发
  send_values[5] = raw_rc_values[5];

  // 通道7: 实验模式通道，当前固定为1000 (低位)
  send_values[6] = 1000;

  // 通道8: TVC手动/发动机PID/ADRC模式切换，直接转发
  send_values[7] = raw_rc_values[7];

  // 通道9-16: 直接转发遥控器原始值
  for (int i = 8; i < RC_INPUT_MAX_CHANNELS; ++i)
  {
    send_values[i] = raw_rc_values[i];
  }

  // 将构建好的16通道数据通过CRSF协议发送出去
  // MAVLink 模式下让位：RX 只认 MAVLink 帧，CRSF 通道回显会被丢弃且干扰帧同步
  if (crsfTelemetryAllowed()) {
    send_crsf_frame(send_values);
  }
}

namespace {
// 共轴默认使用 Control 档：N4 平均、两通道各 588 µs（4.704 ms / 212.6 Hz 上限），
// 配合独立 100 Hz 采样任务。其余机型未定义 BFS_FLYINGRC_INA226 时无任务开销。
flyingrc::Ina226 s_meter(flyingrc::Ina226::Profile::Control);

#if BFS_FLYINGRC_INA226
// STM32duino twi.c 的 HAL_I2C_ErrorCallback 在主机 NACK 后可能重新打开从机监听。
// 电流计所在总线只作为主机。只退出空闲的 LISTEN，不干预传输中、锁定或其他 I2C 外设。
static uint32_t s_listen_recoveries = 0;
static uint32_t s_meter_hal_error = 0;
static bool meterMasterReady(I2C_HandleTypeDef *h) {
  if (!h || h!=currentMeterWire().getHandle()) return false;
  const bool listening=HAL_I2C_GetState(h)==HAL_I2C_STATE_LISTEN;
  if (!ensureI2cMaster(currentMeterWire())) return false;
  if (listening) ++s_listen_recoveries;
  return true;
}

struct BatteryBus {
  I2C_HandleTypeDef *handle;
  bool read(uint8_t address, uint8_t reg, uint8_t *data) const {
    if (!meterMasterReady(handle)) return false;
    const auto status = HAL_I2C_Mem_Read(handle, address << 1, reg, I2C_MEMADD_SIZE_8BIT, data, 2, 1);
    s_meter_hal_error = HAL_I2C_GetError(handle);
    return status == HAL_OK;
  }
  bool write(uint8_t address, uint8_t reg, const uint8_t *data) const {
    if (!meterMasterReady(handle)) return false;
    uint8_t bytes[] = {data[0], data[1]};
    const auto status = HAL_I2C_Mem_Write(handle, address << 1, reg, I2C_MEMADD_SIZE_8BIT, bytes, 2, 1);
    s_meter_hal_error = HAL_I2C_GetError(handle);
    return status == HAL_OK;
  }
};
#endif

static const char *meterProfileName(flyingrc::Ina226::Profile p) {
  switch (p) {
  case flyingrc::Ina226::Profile::Control: return "control";
  case flyingrc::Ina226::Profile::Fast: return "fast";
  case flyingrc::Ina226::Profile::Smooth: return "smooth";
  default: return "normal";
  }
}

void debugBatteryMeter(Stream &serial) {
  const uint32_t now = millis();
  const char *states[] = {"idle", "io_error", "wrong_id", "config_error", "converting",
                          "not_ready", "overflow", "range", "online", "no_vbus"};
  serial.print(F("[DBG] ina226 enabled=")); serial.print(BFS_FLYINGRC_INA226);
  serial.print(BFS_INA226_ON_IIC2 ? F(" I2C2@0x40 profile=") : F(" I2C1@0x40 profile=")); serial.print(meterProfileName(s_meter.profile()));
  serial.print(F(" state=")); serial.print(states[static_cast<unsigned>(s_meter.state())]);
  serial.print(F(" valid=")); serial.print(s_meter.fresh(now) ? 1 : 0);
  serial.print(F(" mfg=0x")); serial.print(s_meter.manufacturer(), HEX);
  serial.print(F(" die=0x")); serial.print(s_meter.die(), HEX);
  serial.print(F(" cfg=0x")); serial.print(s_meter.config(), HEX);
  serial.print(F(" period_us=")); serial.print(s_meter.periodUs());
  serial.print(F(" pending=")); serial.print(s_meter.pending());
  serial.print(F(" conversions=")); serial.print(s_meter.conversions());
  serial.print(F(" raw_bus=")); serial.print(s_meter.rawBus());
  serial.print(F(" raw_shunt=")); serial.print(s_meter.rawShunt());
  serial.print(F(" samples=")); serial.print(s_meter.samples());
  serial.print(F(" errors=")); serial.print(s_meter.errors());
#if BFS_FLYINGRC_INA226
  serial.print(F(" hal=0x")); serial.print(HAL_I2C_GetState(currentMeterWire().getHandle()), HEX);
  serial.print(F(" err=0x")); serial.print(s_meter_hal_error, HEX);
  serial.print(F(" listen_fix=")); serial.print(s_listen_recoveries);
#endif
  serial.print(F(" adc_mV=")); serial.print(bat_voltage_mv, 0);
  if (s_meter.samples()) {
    serial.print(F(" age_ms=")); serial.print(s_meter.age(now));
  }
  if (s_meter.fresh(now)) {
    serial.print(F(" V=")); serial.print(s_meter.millivolts() / 1000.0f, 3);
    serial.print(F(" A=")); serial.print(s_meter.amps(), 3);
    serial.print(F(" W=")); serial.print(s_meter.watts(), 2);
  }
  serial.print(F(" mAh=")); serial.print(s_meter.mah(), 2);
  serial.print(F(" Wh=")); serial.println(s_meter.wh(), 3);
}
}  // namespace

flyingrc::BatteryFrame flyingrc::batteryFrame() {
  return s_meter.frame(millis(), bat_voltage_mv);
}

flyingrc::CurrentSample flyingrc::latestCurrentSample() {
  const uint32_t now = millis();
  CurrentSample out{};
  out.valid = s_meter.fresh(now);
  out.amps = s_meter.amps();
  out.watts = s_meter.watts();
  out.volts = s_meter.millivolts();
  out.sequence = s_meter.samples();
  out.age_ms = s_meter.age(now);
  return out;
}

/**
 * @brief 电池采样任务 (10Hz)，保留独立 ADC 电压供灯效和遥测回退。
 *
 * 从 ADC_BATT (PC5) 读取电池分压电压，换算为电池真实电压 (mV)。
 * - ADC 16位 (0-65535)，参考 3.3V
 * - 分压比由 `BATTERY_DIVIDER_RATIO` 给出，默认 11.0；按板上分压实测核对。
 *
 * 输出全局量 bat_voltage_mv，供 ELRS / AnoCom 遥测共用。
 *
 * 2026-11-24 修改：加一阶低通（α=0.25，10Hz 采样，时间常数约 0.3 s）。首个非零采样
 * 直接装载，之前保持直通，启动阶段与原行为一致。bat_voltage_mv 的消费者都是显示类：
 * ELRS/AnoCom/MAVLink 遥测与低电压灯效，不参与解锁或控制。
 */
void updateBatteryMonitor()
{
  // ADC 16位采样 → 分压点电压 (V) → 分压比换算 → 电池电压 (mV)
  int adcValue = analogRead(ADC_BATT_PIN);
  float dividerVoltage = static_cast<float>(adcValue) * (3.3f / 65535.0f);
  const float sample_mv = dividerVoltage * BATTERY_DIVIDER_RATIO * 1000.0f;
  s_led_battery_sample_valid = sample_mv > 0.0f;

  // 一阶低通：y += α·(x − y)。读到 0 视为无效采样，不拿它初始化滤波器。
  static bool s_filter_ready = false;
  static float s_voltage_mv = 0.0f;
  if (!s_filter_ready)
  {
    s_voltage_mv = sample_mv;
    if (sample_mv > 0.0f)
    {
      s_filter_ready = true;
    }
  }
  else
  {
    s_voltage_mv += kBatteryVoltageLpfAlpha * (sample_mv - s_voltage_mv);
  }
  bat_voltage_mv = s_voltage_mv;
}

/**
 * @brief 高频电流计采样任务（100Hz，仅共轴默认启用）
 *
 * 与 10Hz updateBatteryMonitor 解耦：本任务只轮询 INA226；ADC 电压、低压灯与 10Hz
 * 电压滤波仍由 BattMon 负责。每次 poll 只在新转换就绪时更新样本，未就绪不产生伪积分。
 * 当前未接入控制；供后续控制环经 latestCurrentSample() 读取稳定时间戳的快照。
 */
void updateCurrentMonitor()
{
#if BFS_FLYINGRC_INA226
  BatteryBus bus{currentMeterWire().getHandle()};
  s_meter.poll(bus, millis(), g_is_unlocked);
#endif
}

/**
 * @brief Serial8 调试遥测任务（200Hz，可选注册）：打印单行 CSV
 *
 * 列：roll_deg, pitch_deg, heading_deg, qw, qx, qy, qz, gx, gy, gz(dps),
 *     ax, ay, az(m/s²), error_roll_deg, error_pitch_deg, t_ms
 * @note 属于“人读”通道，行宽固定但无帧头；量产飞行时不要注册（会与
 *       DBG 控制台争 Serial8，且 200Hz 文本流占满 USB 缓冲）。
 */
void handleTelemetry()
{
  float filteredSensor1Angle, filteredSensor2Angle;
  getFilteredTVCAngles(filteredSensor1Angle, filteredSensor2Angle);

  // 打印姿态欧拉角 (Roll, Pitch, Heading in degrees)
  Serial8.print(AHRS_Packet.Roll * RAD_TO_DEG, 2);
  Serial8.print(", ");
  Serial8.print(AHRS_Packet.Pitch * RAD_TO_DEG, 2);
  Serial8.print(", ");
  Serial8.print(AHRS_Packet.Heading * RAD_TO_DEG, 2);
  Serial8.print(", ");
  // 打印姿态四元数 (Qw, Qx, Qy, Qz)
  Serial8.print(AHRS_Packet.Qw, 4);
  Serial8.print(", ");
  Serial8.print(AHRS_Packet.Qx, 4);
  Serial8.print(", ");
  Serial8.print(AHRS_Packet.Qy, 4);
  Serial8.print(", ");
  Serial8.print(AHRS_Packet.Qz, 4);
  Serial8.print(", ");
  // 打印角速度
  Serial8.print(IMU_Packet.gyroscope_x * RAD_TO_DEG, 2);
  Serial8.print(", ");
  Serial8.print(IMU_Packet.gyroscope_y * RAD_TO_DEG, 2);
  Serial8.print(", ");
  Serial8.print(IMU_Packet.gyroscope_z * RAD_TO_DEG, 2);
  Serial8.print(", ");
  // 打印加速度
  Serial8.print(IMU_Packet.accelerometer_x, 2);
  Serial8.print(", ");
  Serial8.print(IMU_Packet.accelerometer_y, 2);
  Serial8.print(", ");
  Serial8.print(IMU_Packet.accelerometer_z, 2);
  Serial8.print(", ");
  // 打印姿态欧拉角误差（来源 gnc_tel，2026-08-08 C路径重构）
  Serial8.print(gnc_tel.error_deg[0], 2);
  Serial8.print(", ");
  Serial8.print(gnc_tel.error_deg[1], 2);
  Serial8.print(", ");
  // 打印当前时间戳 (毫秒，保留3位小数)
  Serial8.print(micros() / 1000.0f, 3);
  Serial8.println(); // 换行
}

/**
 * @brief 解锁自动记录，锁定收尾。独立台架倒计时不改动飞控解锁状态。
 * @details 200 Hz 采样只做 RAM 入队。Serial3 随段首发列名，缓冲不足时跳过整行。
 * @frame 固件机体系 {A} 姿态、NED 惯性系 {I} 导航，导出垂速向上为正，见 MOD-002 §0。
 * @units ms、deg、deg/s、PWM 与 RC3 为 µs、m、m/s、V
 */
void handleDataLogging()
{
  if (run_mode::bench()) return;
  const uint32_t currentTime = millis();
  if (isDatalogging || int32_t(currentTime - s_dbgLogUntil) >= 0) s_dbgLogUntil = 0;
  const bool dbgLogging = s_dbgLogUntil != 0;
  const bool loggingActive = isDatalogging || dbgLogging;
  const bool sendCsv = isDatalogging || (dbgLogging && s_dbgLogCsv);
  static bool wasLogging = false, wasCsv = false, wasDebug = false;
  static uint32_t segmentId = 0;
  // 台架倒计时期间发生真实解锁，先收尾，避免把试验数据混入新架次。
  if (wasDebug && isDatalogging) {
    flashLog.endFlight();
    wasLogging = wasCsv = false;
  }
  if (loggingActive && !wasLogging) flashLog.startFlight();
  wasDebug = dbgLogging;

  // —— 检测开始：false → true（飞行段开始）——
  if (sendCsv && !wasCsv && Serial3.availableForWrite() >= 256)
  {
    segmentId++;

    // Serial3 段头 + 列名（从通道表生成）
    Serial3.print(F("#LOG_START,segment="));
    Serial3.print(segmentId);
    Serial3.print(F(",t_ms="));
    Serial3.println(currentTime);
    Serial3.println(kSerialFields);
    wasCsv = true;
  }

  // —— 正常数据输出 ——
  if (loggingActive)
  {
    const auto &pwm = pwmLogOutputs();
#define BB_VALUE(name, value) static_cast<float>(value),
    const float d[] = {BB_COMMON(BB_VALUE) BB_EXTRA(BB_VALUE)};
#undef BB_VALUE
#define BB_ONE(name, value) + 1
    constexpr uint8_t csvCount = 0 BB_COMMON(BB_ONE);
#undef BB_ONE
#undef BB_COMMON
#undef BB_EXTRA
    static_assert(sizeof(d) / sizeof(d[0]) == W25N01GV_LOG_CHANNELS, "NAND channel mismatch");
    if (flashLog.ready() && flashLog.enabled() && flashLog.logPush(d)) ++s_flashPushCount;
    if (sendCsv && wasCsv && Serial3.availableForWrite() >= 256)
    {
      Serial3.print(currentTime);
      for (uint8_t i = 0; i < csvCount; i++) {
        Serial3.print(F(","));
        Serial3.print(d[i], 3);
      }
      Serial3.println();
    }
  }
  if (!loggingActive && wasLogging) flashLog.endFlight();
  if (!sendCsv && wasCsv && Serial3.availableForWrite() >= 96)
  {
    Serial3.print(F("#LOG_END,segment="));
    Serial3.print(segmentId);
    Serial3.print(F(",t_ms="));
    Serial3.println(currentTime);
    for (int i = 0; i < 10; i++) Serial3.println();
    wasCsv = false;
  }
  wasLogging = loggingActive; // 更新边沿检测状态
}


// ========================================================================
//  机载链路 MAVLink 扩展（2026-12-03）
// ------------------------------------------------------------------------
//  设计原则：只用标准消息与标准 MAV_CMD，不发明私有消息——这条链的价值
//  就在于 pymavlink / MAVSDK / QGC 能直接接；发明私有消息等于放弃这个价值，
//  那还不如直接用第一条私有协议。
//
//  下行（飞控 → 箭载机）：
//    HEARTBEAT                 1 Hz  标准库判断"对端存在"的唯一依据
//    LOCAL_POSITION_NED       100 Hz 位置 + 速度（NED，z 向下）
//    ATTITUDE                 100 Hz 欧拉角 + 机体角速度
//    POSITION_TARGET_LOCAL_NED 10 Hz 本机实际在追的加速度目标（供上位机核对）
//    COMMAND_ACK              按需   上行命令的应答
//    STATUSTEXT               按需   拒收/降级理由
//  上行（箭载机 → 飞控）：
//    SET_POSITION_TARGET_LOCAL_NED  纯加速度指令（唯一能进控制环的路径）
//    COMMAND_LONG / PING / TIMESYNC / HEARTBEAT
// ========================================================================

/**
 * @brief 机载口 MAVLink 下行唯一出口（非阻塞，缓冲不足整帧丢弃）
 * @param[in] msg 已打包的消息
 * @return true 已写入串口；false 缓冲不足跳过
 * @note 与地面站口的 mavSend 分开：地面站口受 SET_MESSAGE_INTERVAL 门控，
 *       机载口的频率由本机固定分频决定，不接受远端正改。
 */
static bool onboardMavSend(const mavlink_message_t &msg)
{
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  if (ONBOARD_LINK_UART.availableForWrite() < static_cast<int>(len) + 4)
  {
    g_onboard_mav_tx_skip++;
    return false;
  }
  ONBOARD_LINK_UART.write(buf, len);
  g_onboard_mav_tx_frames++;
  return true;
}

/**
 * @brief 机载口 HEARTBEAT（1 Hz）：告诉上位机"飞控在线、当前什么模式"
 * @note custom_mode 沿用 ArduPilot Copter 编号（0 稳定/2 定高/5 定点/4 制导），
 *       上位机用标准库即可把数字翻译成模式名，不必自己维护映射表。
 */
static void onboardMavSendHeartbeat()
{
  const ControlMode mode = g_current_flight_mode;
  uint8_t base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV_MODE_FLAG_STABILIZE_ENABLED;
  if (g_is_unlocked)
  {
    base_mode |= MAV_MODE_FLAG_SAFETY_ARMED;
  }
  switch (mode)
  {
  case MANUAL:        base_mode |= MAV_MODE_FLAG_MANUAL_INPUT_ENABLED; break;
  case AUTO_ALTITUDE:
  case AUTO_POSITION: base_mode |= MAV_MODE_FLAG_AUTO_ENABLED; break;
  case GUIDED:        base_mode |= MAV_MODE_FLAG_GUIDED_ENABLED; break;
  }
  uint32_t custom_mode = bfs::onboard_mav::customModeOf(static_cast<uint8_t>(mode));

  mavlink_message_t m;
  mavlink_msg_heartbeat_pack(1, MAV_COMP_ID_AUTOPILOT1, &m,
                             MAV_TYPE_ROCKET, MAV_AUTOPILOT_ARDUPILOTMEGA,
                             base_mode, custom_mode,
                             g_is_unlocked ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY);
  onboardMavSend(m);
}

/** @brief 机载口回 AUTOPILOT_VERSION，供上位机首次连接判断固件类型与版本 */
static void onboardMavSendAutopilotVersion()
{
  static const uint8_t custom[8] = {'T', 'V', 'E', 'C', 0, 0, 0, 0};
  static const uint8_t uid2[18] = {0};
  mavlink_message_t m;
  mavlink_msg_autopilot_version_pack(
      1, MAV_COMP_ID_AUTOPILOT1, &m,
      0,             // capabilities：不承诺 mission / command-int 等未实现能力
      0x00010000U,   // flight_sw_version 1.0
      0, 0, 0,
      custom, custom, custom,
      0, 0, 0, uid2);
  onboardMavSend(m);
}

/**
 * @brief 机载口回传本机实际在追的加速度目标（10 Hz）
 * @note ① type_mask=0x33：位置/速度/偏航/偏航率全部忽略，语义与上行掩码一致，
 *         上位机可以用同一套字段表读自己发出去的东西被怎么理解。
 *       ② MAVLink 的 z 向下为正，本机 guidance_accel_U_cmd 向上为正，取负。
 *       ③ 这份值是"本拍真正进控制环的指令"，不是原始帧——被限幅后的值，
 *         上位机据此可以看出自己的指令有没有被钳。
 */
static void onboardMavSendPositionTarget()
{
  // 非制导模式一律给 0：切出制导后 guidance_accel_* 保留最后一条指令
  // （全工程只在进入制导首拍清零），原样回传会让上位机误以为还在追作废目标。
  // 打包（含 z 取负）走纯函数层，与宿主测试共用同一份实现。
  const bool guided_active = (g_current_flight_mode == GUIDED);
  float afx = 0.0f, afy = 0.0f, afz = 0.0f;
  bfs::onboard_mav::packAccelTarget(guided_active,
                                    guidance_accel_N_cmd,
                                    guidance_accel_E_cmd,
                                    guidance_accel_U_cmd,
                                    &afx, &afy, &afz);

  mavlink_message_t m;
  mavlink_msg_position_target_local_ned_pack(
      1, MAV_COMP_ID_AUTOPILOT1, &m,
      (uint32_t)millis(),
      MAV_FRAME_LOCAL_NED,
      bfs::onboard_mav::kTargetTypeMask, // 只给加速度
      0.0f, 0.0f, 0.0f,                  // 位置不使用
      0.0f, 0.0f, 0.0f,                  // 速度不使用
      afx, afy, afz,
      0.0f, 0.0f);
  onboardMavSend(m);
}

/**
 * @brief 机载口 COMMAND_LONG 分发（每条必回 COMMAND_ACK）
 * @param[in] src 原始 COMMAND_LONG 消息
 * @note 解锁与飞行模式仍由遥控硬判定（CH5/CH7），这里明确回 DENIED 并说明理由，
 *       比回 UNSUPPORTED 准确——上位机能区分"不认识这条命令"和"认识但不许做"，
 *       不必靠超时猜。
 */
static void onboardMavHandleCommandLong(const mavlink_message_t &src)
{
  mavlink_command_long_t cmd;
  mavlink_msg_command_long_decode(&src, &cmd);
  g_onboard_mav_rx_cmd++;

  uint8_t result = MAV_RESULT_UNSUPPORTED;
  const char *reason = nullptr;

  switch (cmd.command)
  {
  case MAV_CMD_COMPONENT_ARM_DISARM:  // 400
    result = MAV_RESULT_DENIED;
    reason = "arm via RC only";
    break;

  case MAV_CMD_DO_SET_MODE:  // 176
    // 模式由遥控通道每拍判定，且失控保护/航向不可观也会改模式；
    // 外部再插一手会与这些保护打架，本版不开放。
    result = MAV_RESULT_DENIED;
    reason = "mode via RC only";
    break;

  case MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN:  // 246
    result = MAV_RESULT_DENIED;
    reason = "reboot via GCS only";
    break;

  case MAV_CMD_REQUEST_MESSAGE:  // 512
  {
    const uint32_t mid = (uint32_t)cmd.param1;
    if (mid == MAVLINK_MSG_ID_AUTOPILOT_VERSION || mid == 0U)
    {
      onboardMavSendAutopilotVersion();
      result = MAV_RESULT_ACCEPTED;
    }
    break;
  }

  default:
    break;
  }

  mavlink_message_t ack;
  mavlink_msg_command_ack_pack(1, MAV_COMP_ID_AUTOPILOT1, &ack,
                               cmd.command, result, 0, 0, 0, 0);
  onboardMavSend(ack);
  if (reason != nullptr)
  {
    // 理由同时进地面站口的 STATUSTEXT 队列：现场有人看得到，不必翻上位机日志
    mavlinkSendStatustext(MAV_SEVERITY_WARNING, reason);
  }
}

// 上位机心跳最近时刻（仅用于链路观察，不参与控制权判定）
static uint32_t s_onboard_peer_last_ms = 0;

/**
 * @brief 拒收上报节流：被拒帧不能逐帧刷 STATUSTEXT（500 Hz 会打爆队列）
 * @param[in] why 拒收理由（≤50 B）
 * @note 每累计 100 次拒收，或距上次上报超过 5 s，才发一条。
 *       地面站口的 STATUSTEXT 队列只有 4 条，必须省着用。
 */
static void onboardMavReportReject(const char *why)
{
  static uint32_t s_rej_count = 0;
  static uint32_t s_last_report_ms = 0;
  s_rej_count++;
  const uint32_t now = millis();
  if (s_rej_count >= 100U || (uint32_t)(now - s_last_report_ms) > 5000U)
  {
    s_rej_count = 0;
    s_last_report_ms = now;
    // 双路：地面站口入队（现场有人看得到），机载口直发（上位机能立刻知道
    // 自己的指令为什么没生效，不必靠"看起来没动"去猜）。
    mavlinkSendStatustext(MAV_SEVERITY_WARNING, why);
    mavlink_message_t msg;
    mavlink_msg_statustext_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                                MAV_SEVERITY_WARNING, why, 0, 0);
    onboardMavSend(msg);
  }
}

/**
 * @brief 检测退出 GUIDED 的边沿并上报原因（小脑告诉大脑"我降级了"）
 * @note 上位机看不到遥控器，也无法从状态量分辨"被操作员切走"和"制导超时"。
 *       这里在模式变化的当拍发一条 STATUSTEXT，把原因直接说清楚。
 *       100 Hz 每拍只做一次枚举比较，开销可忽略。
 */
static void onboardMavDetectModeDrop()
{
  static ControlMode s_prev = MANUAL;
  const ControlMode now = g_current_flight_mode;
  if (s_prev == GUIDED && now != GUIDED)
  {
    const bool timeout =
        (uint32_t)(millis() - last_guidance_command_millis) > GUIDANCE_CMD_TIMEOUT_MS;
    const char *txt = timeout ? "GUIDED timeout -> MANUAL"
                              : "GUIDED exited by RC";
    mavlink_message_t msg;
    mavlink_msg_statustext_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                                MAV_SEVERITY_WARNING, txt, 0, 0);
    onboardMavSend(msg);
  }
  s_prev = now;
}

/**
 * @brief 机载电脑下行（MAVLink 版，100Hz）：LOCAL_POSITION_NED + ATTITUDE
 *
 * @details 位置与姿态通过两条标准消息发送：
 *          - LOCAL_POSITION_NED(32)：位置 N/E/D + 速度 N/E/D
 *          - ATTITUDE(30)：欧拉角 + 机体角速度
 *          帧校验由标准 MAVLink 编码器处理。
 *
 * @note    MAVLink 的 z 轴是 NED 的下（Down），本机 estimated_height / 
 *          estimated_velocity 是 Up 正，所以取负。
 *          通道号 kOnboardMavChan（=MAVLINK_COMM_3）：COMM_0 是 Serial6 地面站，
 *          COMM_1 是 Serial1 的 MAVLink 遥控输入，COMM_2 是 GNSS 解析，
 *          只剩 COMM_3。机载链曾用 COMM_1，与遥控共用解析器状态会互相打断帧。
 */
static void sendPositionVelocityDataMavlink()
{
  // 低频帧先发：缓冲吃紧时先牺牲高频位置/姿态帧，保住心跳与目标回传——
  // 心跳一丢，上位机的标准库会直接把整条链判成掉线。
  static uint32_t s_tick = 0;
  s_tick++;

  // 模式降级优先上报：上位机需要在第一时间知道控制权已经不在自己这边
  onboardMavDetectModeDrop();

  if ((s_tick % 100U) == 0U)
  {
    onboardMavSendHeartbeat();      // 1 Hz @100 Hz 调用
  }
  if ((s_tick % 10U) == 0U)
  {
    onboardMavSendPositionTarget(); // 10 Hz
  }

  // 两条帧各 40 B，留够 100 B 余量再发，避免半帧写出
  if (ONBOARD_LINK_UART.availableForWrite() < 100)
  {
    g_posvel_tx_skipped++;
    return;
  }

  mavlink_message_t m;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  uint16_t len;

  mavlink_msg_local_position_ned_pack(
      1, MAV_COMP_ID_AUTOPILOT1, &m, (uint32_t)millis(),
      relative_north, relative_east, -estimated_height,
      INS_GNSS_Packet.velocity_north, INS_GNSS_Packet.velocity_east,
      -estimated_velocity);
  len = mavlink_msg_to_send_buffer(buf, &m);
  ONBOARD_LINK_UART.write(buf, len);

  mavlink_msg_attitude_pack(
      1, MAV_COMP_ID_AUTOPILOT1, &m, (uint32_t)millis(),
      AHRS_Packet.Roll, AHRS_Packet.Pitch, AHRS_Packet.Heading,
      IMU_Packet.gyroscope_x, IMU_Packet.gyroscope_y,
      IMU_Packet.gyroscope_z);
  len = mavlink_msg_to_send_buffer(buf, &m);
  ONBOARD_LINK_UART.write(buf, len);
}

/**
 * @brief 机载电脑上行（MAVLink 版，250Hz）：解析 SET_POSITION_TARGET_LOCAL_NED
 *
 * @details 只接受「纯加速度」模式：type_mask 必须把位置/速度/偏航/偏航率
 *          全部置为 IGNORE（bit0|bit1|bit4|bit5 = 0x33）。
 *          带位置或速度目标的帧一律拒收并计入 g_guidance_rx_bad——
 *          本机不支持位置闭环，静默接受会让上层以为位置控制生效。
 *
 * @note    MAVLink 的 afx/afy/afz 是 NED：afz 向下为正，转成 Up 需取负。
 *          安全口径与私有协议完全一致：NaN/Inf + MAX_SAFE_ACCEL_XY/Z 限幅。
 */
static void handleGuidanceCommandsMavlink()
{
  mavlink_message_t msg;
  mavlink_status_t status;
  uint8_t processed = 0;

  while (ONBOARD_LINK_UART.available() && processed < MAX_BYTES_PER_LOOP)
  {
    const uint8_t byte_in = (uint8_t)ONBOARD_LINK_UART.read();
    processed++;

    if (mavlink_parse_char(kOnboardMavChan, byte_in, &msg, &status) !=
        MAVLINK_FRAMING_OK)
    {
      continue;
    }

    // 命令与时间同步先分派：这些不进控制环，但必须应答
    switch (msg.msgid)
    {
    case MAVLINK_MSG_ID_COMMAND_LONG:
      onboardMavHandleCommandLong(msg);
      continue;

    case MAVLINK_MSG_ID_PING:  // 4：原样回送 time_usec/seq，上位机测往返延迟
    {
      mavlink_ping_t ping;
      mavlink_msg_ping_decode(&msg, &ping);
      mavlink_message_t rep;
      mavlink_msg_ping_pack(1, MAV_COMP_ID_AUTOPILOT1, &rep,
                            ping.time_usec, ping.seq, msg.sysid, msg.compid);
      onboardMavSend(rep);
      continue;
    }

    case MAVLINK_MSG_ID_TIMESYNC:  // 111：tc1 原样回送，上位机算两机时钟偏差
    {
      mavlink_timesync_t ts;
      mavlink_msg_timesync_decode(&msg, &ts);
      mavlink_message_t rep;
      mavlink_msg_timesync_pack(1, MAV_COMP_ID_AUTOPILOT1, &rep,
                                ts.tc1, 0, msg.sysid, msg.compid);
      onboardMavSend(rep);
      continue;
    }

    case MAVLINK_MSG_ID_HEARTBEAT:  // 1：只记时刻，不据此改变控制权
      s_onboard_peer_last_ms = millis();
      continue;

    default:
      break;
    }

    if (msg.msgid != MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED)
    {
      continue;
    }

    mavlink_set_position_target_local_ned_t sp;
    mavlink_msg_set_position_target_local_ned_decode(&msg, &sp);

    // 判定走纯函数层：坐标系 → 掩码 → 数值，顺序固定，
    // 与宿主机测试 test_onboard_mavlink.cpp 共用同一份实现。
    bfs::onboard_mav::AccelCommand cmd;
    const bfs::onboard_mav::UplinkVerdict verdict =
        bfs::onboard_mav::decodeAccelCommand(
            sp.coordinate_frame, sp.type_mask, sp.afx, sp.afy, sp.afz,
            MAX_SAFE_ACCEL_XY, MAX_SAFE_ACCEL_Z, &cmd);

    if (verdict != bfs::onboard_mav::UplinkVerdict::kAccept)
    {
      g_guidance_rx_bad++;
      g_onboard_mav_rx_reject++;
      switch (verdict)
      {
      case bfs::onboard_mav::UplinkVerdict::kRejectFrame:
        // body 系（8/9）被当成本地系用会方向全错且不报错，是最隐蔽的一类误操作
        onboardMavReportReject("guidance frame rejected: need LOCAL_NED");
        break;
      case bfs::onboard_mav::UplinkVerdict::kRejectMask:
        onboardMavReportReject("guidance frame rejected: accel-only mask required");
        break;
      default:
        onboardMavReportReject("guidance frame rejected: NaN or out of range");
        break;
      }
      continue;
    }

    const float acc_N = cmd.n;
    const float acc_E = cmd.e;
    const float acc_U = cmd.u;

    guidance_accel_U_cmd = acc_U;
    guidance_accel_E_cmd = acc_E;
    guidance_accel_N_cmd = acc_N;
    new_guidance_command_received = true;
    last_guidance_command_millis = millis();
    g_guidance_rx_frames++;
    g_guidance_rx_last_ms = last_guidance_command_millis;
  }
}

/// 100 Hz。先发本拍状态，再发属于该状态的 GNSS 扩展。只读快照，不在此查询设备或等待 TX。
static void sendS05State() {
  auto &s=s05::session();
  if (g_hil_mode || nav_data_source!=NavDataSource::INTERNAL || !nav_system_initialized || !is_origin_lla_set) return;
  const bool active=s.tracking() && g_current_flight_mode==GUIDED;
  const bool armed=g_is_unlocked && isLinkUp && !failsafe_in_flight && raw_rc_values[4]>1500;
  s05::State sample{};
  sample.ms=millis();
  const auto arm=nav_ekf.gnss_lever_arm_body_m();
  sample.armX=arm.x(); sample.armY=arm.y(); sample.armZ=arm.z();
  sample.automatic=armed && s.canAuto && (active || g_current_flight_mode==AUTO_POSITION);
  sample.fire=isLinkUp && raw_rc_values[5]>1500;
  sample.north=relative_north; sample.east=relative_east; sample.up=-relative_down;
  sample.vn=INS_GNSS_Packet.velocity_north; sample.ve=INS_GNSS_Packet.velocity_east;
  sample.vu=-INS_GNSS_Packet.velocity_down;
  sample.roll=AHRS_Packet.Roll; sample.pitch=AHRS_Packet.Pitch;
  sample.yaw=AHRS_Packet.Heading;
  // 原程序要求有符号航向。UniGNC 的航向可落入 [0,2π)，只在本帧副本转换。
  if (sample.yaw>3.141592653589793f) sample.yaw-=6.283185307179586f;
  sample.wx=IMU_Packet.gyroscope_x; sample.wy=IMU_Packet.gyroscope_y; sample.wz=IMU_Packet.gyroscope_z;
  if (active) sample.acc={guidance_accel_U_cmd,guidance_accel_E_cmd,guidance_accel_N_cmd};
  else if (g_nav_cmd_accel_valid) sample.acc={g_nav_cmd_accel_up_mps2,g_nav_cmd_accel_e_mps2,g_nav_cmd_accel_n_mps2};
  sample.originLon=origin_lon_deg; sample.originLat=origin_lat_deg; sample.originAlt=origin_alt_m;
  s05::StateFrame frame;
  const bool due=s.navDue(sample.ms);
  const int bytes=int(frame.size()+(due?s05::kNavBytes:0));
  if (ONBOARD_LINK_UART.availableForWrite()<bytes || !s05::encodeState(sample,frame) ||
      ONBOARD_LINK_UART.write(frame.data(),frame.size())!=frame.size()) {
    ++s.txSkipped; ++g_posvel_tx_skipped;
    return;
  }
  ++s.txStates;
  if (!due) return;
  const bool fresh=s.fresh(sample.ms,micros()) && s05::realOrigin();
  s05::NavFrame nav;
  s05::encodeNav(sample,s.epoch,s.echo,s.flags(fresh,armed,active,s05::leverApplied()),nav);
  if (ONBOARD_LINK_UART.write(nav.data(),nav.size())==nav.size()) s.published(sample.ms,fresh);
  else {++s.txSkipped; ++g_posvel_tx_skipped;}
}

/// UART5 只保留 S05 和标准 MAVLink。台架和未知配置均不向真实伴随机送数据。
void sendPositionVelocityData()
{
  if (run_mode::bench() || g_hil_mode) return;
  if (s05::selected()) sendS05State();
  else if (g_onboard_link_proto==1) sendPositionVelocityDataMavlink();
}

/**
 * @brief 制导指令接收任务（500Hz）：Serial5 14 字节帧 → 三轴加速度指令
 *
 * 帧结构：`0xAA | 3×float32(小端) | 0x55`，float 依次为 `acc_U`(天向)、
 * `acc_E`(东向)、`acc_N`(北向)，单位 m/s²。字段位置沿用历史 `throttle/tilt_E/tilt_N`
 * 布局，**改语义不改字节**（上位机侧仍按位置 0-3/4-7/8-11 解析）。
 * @param 无（就地更新 `guidance_accel_*_cmd`、`new_guidance_command_received`、
 *        `last_guidance_command_millis`）
 * @note ① 单次最多消费 `MAX_BYTES_PER_LOOP`(64) 字节，防串口积压拖住主循环；
 *       ② 安全门：三个分量都要 `isfinite` 且 XY < 10 m/s²、Z < 10 m/s²，
 *          不合法整帧丢弃（不写全局、不刷新时间戳）；
 *       ③ 帧尾错误时若当前字节是帧头则重新同步。S05 的 0xAB 独立于 0xAA 看门狗。
 */
void handleGuidanceCommands()
{
  if (run_mode::bench()) return;
  if (s_dropOnboardBacklog) {
    // 切换协议或串口积压时分拍清理。旧字节不能按刚收到的新请求计时。
    for (unsigned i=0;i<MAX_BYTES_PER_LOOP && ONBOARD_LINK_UART.available();++i) ONBOARD_LINK_UART.read();
    s_dropOnboardBacklog=ONBOARD_LINK_UART.available()!=0;
    return;
  }
  if (g_onboard_link_proto==1) {handleGuidanceCommandsMavlink();return;}
  if (!s05::selected()) return;
  auto &s=s05::session();
  if (g_hil_mode || ONBOARD_LINK_UART.available()>MAX_BYTES_PER_LOOP) {
    s.cancel(); s.rx.reset(); ++s.denied; s_dropOnboardBacklog=true;
    return;
  }
  for (unsigned i=0;i<MAX_BYTES_PER_LOOP && ONBOARD_LINK_UART.available();++i) {
    const uint32_t now=millis();
    s05::Accel sample;
    const auto kind=s.rx.push(uint8_t(ONBOARD_LINK_UART.read()),now,sample);
    if (kind==s05::Result::Pending) continue;
    if (kind==s05::Result::Bad) {++g_guidance_rx_bad;continue;}
    if (kind==s05::Result::Observation) {
      s.echo=sample; ++s.observations;
      continue; // 0xAB 只能回显。禁止写指令、误差补偿或看门狗。
    }
    if (!s.command(now,g_is_unlocked && s05::physicalReady() && raw_rc_values[5]>1500 &&
                   s05::navigationReady() && s05::leverApplied(),GUIDANCE_CMD_TIMEOUT_MS)) continue;
    guidance_accel_U_cmd=sample.up;
    guidance_accel_E_cmd=sample.east;
    guidance_accel_N_cmd=sample.north;
    new_guidance_command_received=true;
    last_guidance_command_millis=now;
    ++g_guidance_rx_frames;
    g_guidance_rx_last_ms=now;
  }
}

// 调试口状态与健康报告共享名称。协议切换不沿用半包、对端时钟或旧指令。
static const char *onboardName() {
  return g_onboard_link_proto==s05::kProtocol ? "s05" : g_onboard_link_proto==1 ? "mavlink" : "invalid";
}

static void onboardStatus(Uart &serial) {
  serial.print(F("[DBG] onboard: 当前="));serial.println(onboardName());
  if (nav_system_initialized) {
    const auto arm=nav_ekf.gnss_lever_arm_body_m();
    serial.print(F("[DBG] GNSS lever FRD m="));serial.print(arm.x(),3);serial.print(',');
    serial.print(arm.y(),3);serial.print(',');serial.println(arm.z(),3);
  }
  if (s05::selected()) {
    const auto &s=s05::session();
    serial.print(F("[DBG] S05 state="));serial.print(s.txStates);
    serial.print(F(" nav="));serial.print(s.txNav);
    serial.print(F(" txskip="));serial.print(s.txSkipped);
    serial.print(F(" fix="));serial.print(s.epoch.fix);
    serial.print(F(" rtk="));serial.print(s.fixed(millis()));
    serial.print(F(" origin="));serial.print(s05::realOrigin());
    serial.print(F(" lever="));serial.print(s05::leverApplied());
    serial.print(F(" phase="));serial.print(uint8_t(s.phase));
    serial.print(F(" obs="));serial.print(s.observations);
    serial.print(F(" denied="));serial.print(s.denied);
    serial.print(F(" timeout="));serial.print(s.timeouts);
    serial.print(F(" epoch_bad="));serial.println(s.badEpochs);
  }
}

static void selectOnboard(Uart &serial,const char *arg) {
  while (*arg==' ') ++arg;
  if (!*arg) {onboardStatus(serial);return;}
  uint8_t target;
  if (!strcmp(arg,"mavlink")) target=1;
  else if (!strcmp(arg,"s05")) target=s05::kProtocol;
  else {serial.println(F("[DBG] onboard: unknown protocol, use s05 or mavlink"));return;}
  if (g_is_unlocked || failsafe_in_flight || g_hil_mode || run_mode::bench() || run_mode::flightHold() ||
      (isLinkUp && (raw_rc_values[4]>1500 || raw_rc_values[5]>1500))
#ifdef BFS_UNIFIED_RUN_MODE
      || &serial!=&Serial8 || !isLinkUp || !run_mode::physical().ready(millis())
#endif
     ) {
    serial.println(F("[DBG] onboard: denied, check USB, lock, switches and flight mode"));return;
  }
  if (target!=g_onboard_link_proto) {
    s_dropOnboardBacklog=ONBOARD_LINK_UART.available()!=0;
    mavlink_reset_channel_status(kOnboardMavChan);
    s_onboard_peer_last_ms=0;
    guidance_accel_U_cmd=guidance_accel_E_cmd=guidance_accel_N_cmd=0.f;
    new_guidance_command_received=false;
    last_guidance_command_millis=uint32_t(millis()-GUIDANCE_CMD_TIMEOUT_MS-1u);
    g_onboard_link_proto=target;
    s05::session()=s05::Session{};
  }
  onboardStatus(serial);
}

// 调试灯效由 100 Hz 状态灯任务推进，退出、超时和紧急状态统一接管并恢复驱动。
enum class LedDebugEffect { Auto, Driver, Color, Sequence, StaticLevel, Fault };
static struct {
  LedDebugEffect effect = LedDebugEffect::Auto;
  WS2812Driver::Mode saved_mode = WS2812Driver::MODE_BITBANG;
  uint32_t start_ms = 0;
  uint32_t duration_ms = 0;
  uint32_t step_ms = 0;
  uint32_t rgb = 0;
} s_led_debug;

/** @brief 结束调试覆盖，恢复进入覆盖前的驱动。 */
static void stopLedDebug()
{
  if (s_led_debug.effect == LedDebugEffect::Auto) return;
  if (ws2812Led.getMode() != s_led_debug.saved_mode) {
    ws2812Led.setMode(s_led_debug.saved_mode);
  }
  s_led_debug.effect = LedDebugEffect::Auto;
  ws2812AppStatus.invalidateFrame();
}

/** @brief 启动台架显示；已解锁、失控或电池危险时拒绝。duration_ms=0 表示不按时间结束。 */
static bool startLedDebug(Uart &serial, LedDebugEffect effect, uint32_t duration_ms)
{
  if (g_is_unlocked || failsafe_in_flight ||
      s_led_policy.batteryState() == FcsLedState::BAT_CRITICAL) {
    serial.println(F("[DBG] WS2812 test refused: armed or emergency"));
    return false;
  }
  if (s_led_debug.effect == LedDebugEffect::Auto) {
    s_led_debug.saved_mode = ws2812Led.getMode();
  }
  s_led_debug.effect = effect;
  s_led_debug.start_ms = millis();
  s_led_debug.duration_ms = duration_ms;
  return true;
}

/**
 * @brief 在当前节拍输出调试颜色，返回 false 时交给自动灯效。
 * @note 驱动切换不受时间限制（0 = 不超时），只在退出 DBG、解锁或紧急状态下恢复，
 *       否则 `wsmode` 会在几秒后自己切回去，与“手动选驱动”的语义矛盾。
 */
static bool renderLedDebug(uint32_t now_ms)
{
  const uint32_t elapsed = now_ms - s_led_debug.start_ms;
  if (s_led_debug.effect == LedDebugEffect::Auto) {
    return false;
  }
  const bool timed_out = s_led_debug.duration_ms != 0 && elapsed >= s_led_debug.duration_ms;
  if (!s_dbg_mode || g_is_unlocked || timed_out ||
      Ws2812AppStatus::isEmergency(s_led_indication.primary)) {
    stopLedDebug();
    return false;
  }
  switch (s_led_debug.effect) {
    case LedDebugEffect::Color:
      ws2812AppStatus.present(s_led_debug.rgb);
      return true;
    case LedDebugEffect::Sequence: {
      static constexpr uint32_t colors[] = {0xFF0000, 0x00FF00, 0x0000FF, 0xFFFFFF, 0};
      ws2812AppStatus.present(colors[elapsed / s_led_debug.step_ms]);
      return true;
    }
    case LedDebugEffect::StaticLevel:
      return true;
    case LedDebugEffect::Fault:
      ws2812AppStatus.present((elapsed / 50U) % 2U == 0 ? 0x7F0000 : 0);
      return true;
    default:
      return false;
  }
}

/** @brief 直接把 GNC 发布的实际生效模式映射为指示灯主色。 */
static FcsLedState activeModeLedState(ControlMode mode)
{
  switch (mode) {
    case AUTO_ALTITUDE: return FcsLedState::ARMED_ALT;
    case AUTO_POSITION: return FcsLedState::ARMED_POS;
    case GUIDED: return FcsLedState::ARMED_GUIDED;
    default: return FcsLedState::ARMED_MANUAL;
  }
}

/** @brief 100 Hz 采集业务快照，驱动 PE5 和 PD15 状态灯。 */
void handleStatusLedTask()
{
  const uint32_t now_ms = millis();
  FcsLedInputs inputs;
  inputs.armed = g_is_unlocked;
  inputs.calibrating = imuCalibrator.isCalibrating() || magSensor.guideActive();
  inputs.link_up = isLinkUp;
  const RcLinkDiagnostics rc = rcLinkDiagnostics();
  inputs.ever_linked = rc.ever_linked;
  inputs.failsafe = failsafe_in_flight;
  inputs.crsf_link_stats_seen = rc.crsf_stats_seen;
  inputs.link_quality = static_cast<uint8_t>(rc.link_quality);
  inputs.link_stats_ms = rc.last_stats_ms;
  inputs.battery_mv = s_led_battery_sample_valid ? static_cast<float>(bat_voltage_mv) : 0.0f;
  inputs.nav_ready_on_ground = nav_system_initialized && g_ekf_converged;
  inputs.gnss_fix = Status_Packet.filter_status.gnss_fix_status >= DETA100_GPS_FIX_TYPE_3D_FIX;
  inputs.actual_mode = activeModeLedState(g_current_flight_mode);
  s_led_indication = s_led_policy.select(inputs, now_ms);
  statusLed.update(inputs.calibrating, inputs.armed);
  if (!renderLedDebug(now_ms)) {
    ws2812AppStatus.update(s_led_indication, now_ms);
  }
}

/** @brief 每次至多处理一个 SPI 状态，整页传输由 DMA 完成。 */
void handleFlashService()
{
  // 不在空转主循环反复查询同一次 DMA / NAND。软限速只影响记录进度。
  static uint32_t previous = 0;
  const uint32_t before = micros();
  if (before - previous < 40U) return;
  previous = before;
  if (flashExportPending()) {
    if (!s_dbg_mode || g_is_unlocked || flashLog.busy()) {
      cancelFlashExport(); // 新架次写入优先，禁止在解锁后继续读 NAND。
    } else {
      auto &port = *s_dbg_port;
      if (s_pageExport.pending()) {
        s_pageExport.step(flash, port);
      } else if (port.availableForWrite() >= 96) {
        // 索引在 RAM，每次最多发一行，满盘也不一次打印 32 行。
        if (s_indexNext == s_indexEnd) {
          port.println(F("[DBG] index end"));
          s_indexEnd = 0;
        } else {
          const uint16_t b = s_indexNext++;
          const auto &block = flashLog.block(b);
          if (block.generation && block.flight != W25N01GVLog::Reserved) {
            port.print(F("[DBG] block=")); port.print(b);
            port.print(F(" gen=")); port.print(block.generation);
            port.print(F(" flight=")); port.print(block.flight);
            port.print(F(" tms=")); port.println(block.startMs);
          }
        }
      }
      const uint32_t elapsed = micros() - before;
      if (elapsed > s_exportMaxUs) s_exportMaxUs = elapsed;
      return;
    }
  }
  flashLog.logService();
  ++s_flashServiceCount;
  const uint32_t elapsed = micros() - before;
  s_flashTotalUs += elapsed;
  if (elapsed > s_flashMaxUs) s_flashMaxUs = elapsed;
}

/**
 * @brief MAVLink 遥测发送（200Hz 时基，内部按 call_count 分频）
 *
 * @details 分频表（以 200Hz 调用为基准）：
 *          | 消息 | 分频 | 频率 |
 *          |------|------|------|
 *          | HEARTBEAT / SYS_STATUS / BATTERY_STATUS | %200 | 1Hz |
 *          | ATTITUDE / ATTITUDE_QUATERNION / RAW_IMU | %5 | 40Hz |
 *          | GLOBAL_POSITION_INT / VFR_HUD / RC_CHANNELS_RAW | %10 | 20Hz |
 *          | NAMED_VALUE_FLOAT（AnoVars watch 轮转） | %5 | 40Hz |
 *          | DEBUG_VECT（M_ff / alpha_ref / error 三向量轮转） | %5 | 40Hz |
 *          单位：姿态 rad、IMU 原始值按 mG/mrad/s×1000 定点、位置 1e-7deg/mm。
 *
 * 2026-08-10 重构：主体抽为可复用函数——DBG `proto mavlink` 切换后由
 * handleAnoCom 调用（运行时协议切换，不重烧）；handleMavlink 任务注册
 * 时（main.cpp 注释行）仅在 s_mav_active 下发送（双保险防双发）。
 * 新增 NAMED_VALUE_FLOAT（watch 变量，QGC 曲线）+ DEBUG_VECT（3 元素向量）。
 * @note 整函数入口先查一次 `availableForWrite() < 200`（最坏并发组 ≈164B）——
 *       不足则整拍不发，避免多帧中途阻塞 200Hz 任务。
 * @ref  docs/mavlink-ref/（各消息字段与枚举）；AGENTS.md 踩坑记录（MAVLink 切换）
 */
// MAVLink逐帧非阻塞写：缓冲不足丢弃本帧，绝不阻塞200Hz主循环。
static Uart &mavOutRef()
{
#ifdef BFS_GS_ONLY_MISSION_ARM
  return s_uart8_mav ? Serial8 : Serial6;
#else
  return Serial6;
#endif
}

static void mavWriteNonBlocking(const uint8_t *buf, uint16_t len)
{
  if (mavOutRef().availableForWrite() >= static_cast<int>(len) + 4)
  {
    mavOutRef().write(buf, len);
  }
  else
  {
    s_mav_tx_skipped++;
  }
}

// MAVLink 遥测发送调用次数（DBG proto 显示）：用来确认这条 Serial6 路径
// 到底有没有在跑。若它有在跑而地面上看不到 HEARTBEAT，问题就在别处。
static uint32_t call_count = 0; // uint32 防止 200Hz 下快速溢出

uint32_t mavlinkTelemetryCallCount() { return call_count; }

static void mavlinkSendTelemetry()
{
  call_count++;

  // ★ 2026-08-10 全面审查修复：TX 余量门控（与 AnoCom/mavSend 策略一致）——
  //   原实现 11 处直写无保护，QGC 侧拥塞时 Serial6.write 阻塞主循环
  // ★ 2026-09-01 修复：门限按最坏并发组（≈164B）定 200B，避免多帧同拍中途阻塞 200Hz 任务
  if (mavOutRef().availableForWrite() < 200) return;

  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];

  // ====================================================================
  // HEARTBEAT (1Hz)
  // ====================================================================
  if (call_count % 200 == 0)
  {
    ControlMode mode = getControlMode((float)raw_rc_values[6]);
    bool armed = (raw_rc_values[4] > 1500);
#ifdef BFS_GS_ONLY_MISSION_ARM
    if (s_uart8_mav) {
      // UART8 MAVLink：如实上报飞控实际解锁与模式（GCS 软件解锁时 CH5 物理值仍为 0）
      mode = static_cast<ControlMode>(g_current_flight_mode);
      armed = g_is_unlocked;
    }
#endif

    uint8_t base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV_MODE_FLAG_STABILIZE_ENABLED;
    if (armed)
      base_mode |= MAV_MODE_FLAG_SAFETY_ARMED;
    switch (mode)
    {
    case MANUAL:
      base_mode |= MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;
      break;
    case AUTO_POSITION:
    case AUTO_ALTITUDE:
      base_mode |= MAV_MODE_FLAG_AUTO_ENABLED;
      break;
    case GUIDED:
      base_mode |= MAV_MODE_FLAG_GUIDED_ENABLED;
      break;
    }

    // ★ 2026-11-06 custom_mode 改用 ArduPilot Copter 标准编号：
    //   QGC 的模式名映射表只对 ARDUPILOTMEGA/PX4 生效，GENERIC 下只会显示数字。
    //   映射：MANUAL→0(STABILIZE) / AUTO_ALTITUDE→2(ALT_HOLD) /
    //         AUTO_POSITION→5(LOITER) / GUIDED→4(GUIDED)。
    //   代价：QGC 会显示 "ArduCopter"。参数、消息、命令全走标准 MAVLink，
    //   功能不受影响——这是为了让人在 QGC 里直接看懂当前模式，而不是猜 "Mode 0"。
    uint32_t custom_mode;
    switch (mode)
    {
    case MANUAL:        custom_mode = 0U; break;   // STABILIZE
    case AUTO_ALTITUDE: custom_mode = 2U; break;   // ALT_HOLD
    case AUTO_POSITION: custom_mode = 5U; break;   // LOITER
    case GUIDED:        custom_mode = 4U; break;   // GUIDED
    default:            custom_mode = 0U; break;
    }
    uint8_t system_status = armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY;

    mavlink_msg_heartbeat_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                               // 本机是 VTVL 火箭，用 MAV_TYPE_ROCKET(9) 而不是
                               // QUADROTOR(2)：语义准确，地面站机型图标/识别才对得上。
                               MAV_TYPE_ROCKET, MAV_AUTOPILOT_ARDUPILOTMEGA,
                               base_mode, custom_mode, system_status);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    mavWriteNonBlocking(buf, len);
  }

  // ====================================================================
  // SYS_STATUS (1Hz)
  // ====================================================================
  if (call_count % 200 == 1)
  {
    uint32_t sensors = MAV_SYS_STATUS_SENSOR_3D_GYRO |
                       MAV_SYS_STATUS_SENSOR_3D_ACCEL |
                       MAV_SYS_STATUS_SENSOR_3D_MAG |
                       MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE |
                       MAV_SYS_STATUS_SENSOR_GPS |
                       MAV_SYS_STATUS_SENSOR_OPTICAL_FLOW;

    const auto battery = flyingrc::batteryFrame();
    const uint16_t vbat_mv = battery.mv;
    const int16_t ibat_ca = battery.centi_a;

    mavlink_msg_sys_status_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                                sensors, sensors, sensors,
                                0, vbat_mv, ibat_ca, -1, // load, voltage, current, remaining
                                0, 0, 0, 0, 0, 0,        // drop, errors
                                0, 0, 0);                // extended
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    mavWriteNonBlocking(buf, len);
  }

  // ====================================================================
  // ATTITUDE (40Hz) — 姿态欧拉角
  // ====================================================================
  if (mavIntervalOk(30) && call_count % 4 == 0)
  {
    mavlink_msg_attitude_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                              millis(),
                              AHRS_Packet.Roll,
                              AHRS_Packet.Pitch,
                              AHRS_Packet.Heading,
                              IMU_Packet.gyroscope_x,
                              IMU_Packet.gyroscope_y,
                              IMU_Packet.gyroscope_z);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    mavWriteNonBlocking(buf, len);
  }

  // ====================================================================
  // ATTITUDE_QUATERNION (40Hz) — 四元数姿态
  // ====================================================================
  if (mavIntervalOk(31) && call_count % 20 == 1)
  {
    static const float repr_offset_q[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    mavlink_msg_attitude_quaternion_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                                         millis(),
                                         AHRS_Packet.Qw, AHRS_Packet.Qx,
                                         AHRS_Packet.Qy, AHRS_Packet.Qz,
                                         IMU_Packet.gyroscope_x,
                                         IMU_Packet.gyroscope_y,
                                         IMU_Packet.gyroscope_z,
                                         repr_offset_q);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    mavWriteNonBlocking(buf, len);
  }

  // ====================================================================
  // GLOBAL_POSITION_INT (20Hz) — GPS + 速度 + 航向
  // ====================================================================
  if (mavIntervalOk(33) && call_count % 4 == 2)
  {
    // ★ 2026-08-10 全面审查修复：GLOBAL_POSITION_INT 数据源按 nav_data_source 分流
    //   （原实现恒取 DETA100 包——INTERNAL 模式下经纬高恒 0/0）
    int32_t lat, lon, alt_ellipsoid;
    if ((nav_data_source == NavDataSource::DETA100) && deta100_online)
    {
      lat = (int32_t)(Geodetic_Pos_Packet.latitude * 180.0 / M_PI * 1e7);
      lon = (int32_t)(Geodetic_Pos_Packet.longitude * 180.0 / M_PI * 1e7);
      alt_ellipsoid = (int32_t)(Geodetic_Pos_Packet.height * 1000.0f);
    }
    else
    {
      lat = (int32_t)(ubx.lat_deg() * 1e7);
      lon = (int32_t)(ubx.lon_deg() * 1e7);
      alt_ellipsoid = (int32_t)(ubx.alt_msl_m() * 1000.0f);
    }
    int32_t relative_alt = (int32_t)(estimated_height * 1000.0f);

    int16_t vx = (int16_t)constrain(INS_GNSS_Packet.velocity_north * 100.0f, -32767.0f, 32767.0f);
    int16_t vy = (int16_t)constrain(INS_GNSS_Packet.velocity_east * 100.0f, -32767.0f, 32767.0f);
    int16_t vz = (int16_t)constrain(INS_GNSS_Packet.velocity_down * 100.0f, -32767.0f, 32767.0f);
    uint16_t hdg = (uint16_t)(AHRS_Packet.Heading * 180.0 / M_PI * 100.0);

    mavlink_msg_global_position_int_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                                         millis(),
                                         lat, lon, alt_ellipsoid, relative_alt,
                                         vx, vy, vz, hdg);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    mavWriteNonBlocking(buf, len);
  }

  // ====================================================================
  // HOME_POSITION (1Hz) — QGC/MP Home 点
  // ====================================================================
  if ((call_count % 200U) == 7U && is_origin_lla_set)
  {
    const float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    mavlink_msg_home_position_pack(
        1, MAV_COMP_ID_AUTOPILOT1, &msg,
        (int32_t)(origin_lat_deg * 1e7), (int32_t)(origin_lon_deg * 1e7),
        (int32_t)(origin_alt_m * 1000.0f),
        0.0f, 0.0f, 0.0f, q, 0.0f, 0.0f, 0.0f, 0);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    mavWriteNonBlocking(buf, len);
  }

  // ====================================================================
  // GPS_RAW_INT (5Hz) — QGC/MP 卫星数/fix/精度
  // ====================================================================
  if (mavIntervalOk(24) && call_count % 40 == 6)
  {
    const int8_t raw_fix = static_cast<int8_t>(ubx.fix());
    uint8_t fix_type = 0;
    if (raw_fix >= 3) fix_type = 3;
    else if (raw_fix == 2) fix_type = 2;
    const int32_t lat_i = (int32_t)(ubx.lat_deg() * 1e7);
    const int32_t lon_i = (int32_t)(ubx.lon_deg() * 1e7);
    const int32_t alt_mm = (int32_t)(ubx.alt_msl_m() * 1000.0f);
    const float vn = ubx.north_vel_mps();
    const float ve = ubx.east_vel_mps();
    const uint16_t vel_cms = (uint16_t)constrain(sqrtf(vn * vn + ve * ve) * 100.0f, 0.0f, 65535.0f);
    const uint16_t cog_cdeg = (uint16_t)constrain(AHRS_Packet.Heading * RAD_TO_DEG * 100.0f, 0.0f, 35999.0f);
    const uint16_t eph = (uint16_t)constrain(ubx.pvt_pdop() * 100.0f, 0.0f, 65535.0f);
    mavlink_msg_gps_raw_int_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                                 0, fix_type, lat_i, lon_i, alt_mm,
                                 eph, 65535, vel_cms, cog_cdeg,
                                 (uint8_t)constrain((float)ubx.num_sv(), 0.0f, 255.0f),
                                 alt_mm, 0, 0, 0, 0, 0);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    mavWriteNonBlocking(buf, len);
  }

  // ====================================================================
  // VFR_HUD (20Hz) — Mission Planner HUD 主界面
  // ====================================================================
  if (mavIntervalOk(74) && call_count % 10 == 3)
  {
    float groundspeed = sqrtf(INS_GNSS_Packet.velocity_north * INS_GNSS_Packet.velocity_north +
                              INS_GNSS_Packet.velocity_east * INS_GNSS_Packet.velocity_east);
    float heading_deg = AHRS_Packet.Heading * RAD_TO_DEG;
    float climb_rate = -INS_GNSS_Packet.velocity_down;

    mavlink_msg_vfr_hud_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                             0.0f, groundspeed,
                             (int16_t)heading_deg,
                             (uint16_t)throttlePercent,
                             estimated_height, climb_rate);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    mavWriteNonBlocking(buf, len);
  }

  // ====================================================================
  // RC_CHANNELS_RAW (20Hz)
  // ====================================================================
  if (mavIntervalOk(35) && call_count % 20 == 4)
  {
    mavlink_msg_rc_channels_raw_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                                     millis(), 0,
                                     (uint16_t)raw_rc_values[0],
                                     (uint16_t)raw_rc_values[1],
                                     (uint16_t)raw_rc_values[2],
                                     (uint16_t)raw_rc_values[3],
                                     (uint16_t)raw_rc_values[4],
                                     (uint16_t)raw_rc_values[5],
                                     (uint16_t)raw_rc_values[6],
                                     (uint16_t)raw_rc_values[7],
                                     255);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    mavWriteNonBlocking(buf, len);
  }

  // ====================================================================
  // RAW_IMU (40Hz) — 加速度计 + 陀螺仪原始值
  // ====================================================================
  if (mavIntervalOk(27) && call_count % 2 == 1)
  {
    int16_t ax = (int16_t)constrain(IMU_Packet.accelerometer_x * 1000.0f / G_ACCEL_CONST, -32767.0f, 32767.0f);
    int16_t ay = (int16_t)constrain(IMU_Packet.accelerometer_y * 1000.0f / G_ACCEL_CONST, -32767.0f, 32767.0f);
    int16_t az = (int16_t)constrain(IMU_Packet.accelerometer_z * 1000.0f / G_ACCEL_CONST, -32767.0f, 32767.0f);
    int16_t gx = (int16_t)constrain(IMU_Packet.gyroscope_x * 1000.0f, -32767.0f, 32767.0f);
    int16_t gy = (int16_t)constrain(IMU_Packet.gyroscope_y * 1000.0f, -32767.0f, 32767.0f);
    int16_t gz = (int16_t)constrain(IMU_Packet.gyroscope_z * 1000.0f, -32767.0f, 32767.0f);

    mavlink_msg_raw_imu_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                             (uint64_t)millis() * 1000ULL,
                             ax, ay, az, gx, gy, gz,
                             0, 0, 0, 0, 0);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    mavWriteNonBlocking(buf, len);
  }

  // ====================================================================
  // BATTERY_STATUS (1Hz)
  // ====================================================================
  if (call_count % 200 == 5)
  {
    uint16_t voltages[10];
    std::fill_n(voltages, 10, UINT16_MAX);  // ★ 2026-09-01 修复：空槽协议要求 UINT16_MAX（0 会被误读 0V 电芯）
    const auto battery = flyingrc::batteryFrame();
    voltages[0] = battery.mv;
    uint16_t voltages_ext[4] = {0};

    mavlink_msg_battery_status_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                                    0, MAV_BATTERY_FUNCTION_ALL,
                                    MAV_BATTERY_TYPE_LIPO, INT16_MAX,
                                    voltages, battery.centi_a, battery.mah, battery.hectojoules, -1, 0,
                                    MAV_BATTERY_CHARGE_STATE_UNDEFINED,
                                    voltages_ext, 0, 0);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    mavWriteNonBlocking(buf, len);
  }

  // ====================================================================
  // NAMED_VALUE_FLOAT (40Hz) — AnoVars watch 变量轮转（QGC 曲线）
  // ====================================================================
  // 与 AnoCom 0xF2 共用同一 watch 集合（DBG `vars add` 配置），MAVLink 侧
  // 独立轮转索引。名称截断 9 字符（协议 char[10]）。空 watch 时零开销。
  if (mavIntervalOk(251) && call_count % 10 == 5 && !anoVarWatchEmpty())
  {
    static uint8_t mav_var_idx = 0;
    uint16_t id = g_ano_var_watch.ids[mav_var_idx % g_ano_var_watch.count];
    const AnoVarEntry *e = anoVarAt(id);
    if (e)
    {
      char nm[ANO_VARS_MAV_NAME_LEN];
      memset(nm, 0, sizeof(nm));  // ★ 2026-09-01 修复：防未初始化栈字节上线（pack 拷全 10B）
      anoVarCopyName(nm, sizeof(nm), e->name);
      float v = anoVarGetValue(*e);
      mavlink_msg_named_value_float_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                                         millis(), nm, v);
      uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
      mavWriteNonBlocking(buf, len);
      mav_var_idx++;
    }
  }

  // ====================================================================
  // DEBUG_VECT (10Hz) — 3 元素向量轮转（M_ff / alpha_ref / error_deg）
// ★2026-11-06 40→10Hz：调试向量不该占 1.7KB/s，省给核心帧。
  // ====================================================================
  // 按注册表名称查 ID（抗表序重排）。向量不在 watch 集合中也能发。
  if (mavIntervalOk(250) && call_count % 20 == 6)
  {
    static const char *kVecNames[][4] = {
        {"M_ff", "m_ff_x", "m_ff_y", "m_ff_z"},
        {"alpha_ref", "alpha_ref_x", "alpha_ref_y", "alpha_ref_z"},
        {"error", "error_roll_deg", "error_pitch_deg", "error_yaw_deg"},
    };
    static const int kVEC_COUNT = 3;
    static uint8_t vec_idx = 0;
    const char *const *v = kVecNames[vec_idx % kVEC_COUNT];
    int16_t ids[3] = {anoVarIdByName(v[1]), anoVarIdByName(v[2]), anoVarIdByName(v[3])};
    if (ids[0] >= 0 && ids[1] >= 0 && ids[2] >= 0)
    {
      float vec[3] = {anoVarGetValue(kAnoVars[ids[0]]),
                      anoVarGetValue(kAnoVars[ids[1]]),
                      anoVarGetValue(kAnoVars[ids[2]])};
      // ★ 2026-09-01 修复：name 字段 char[10] 全拷，短字面量直接传会越界读 rodata
      char name10[10] = {0};
      strncpy(name10, v[0], 10);
      mavlink_msg_debug_vect_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                                  name10, millis(), vec[0], vec[1], vec[2]);
      uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
      mavWriteNonBlocking(buf, len);
      vec_idx++;
    }
  }

  // ====================================================================
  // MAVLink 双向桥（2026-08-10）：PARAM_VALUE 广播（每拍 1 条）、
  // STATUSTEXT 队列（内部 1Hz 节流）、重启挂起执行
  // ====================================================================
  mavlinkBridgeTick();
}

/**
 * @brief MAVLink 任务包装（main.cpp 可选注册；与 AnoCom 二选一）
 *
 * 2026-08-10：仅在 DBG `proto mavlink` 切换后发送（s_mav_active），
 * 避免任务注册时与 AnoCom 混发双协议。
 */
void handleMavlink()
{
  if (!s_mav_active)
    return;
  mavlinkSendTelemetry();
}

// ========================================================================
// 调试模式控制台（Serial6 共用，收到 "DBG\n" 进入）
// ========================================================================

/**
 * @brief 调试命令解释器（调试模式下替代正常数传逻辑）
 *
 * 进入/退出：Serial6 收到 `DBG\n` 进入（handleAnoCom 首部检测），`exit` 退出。
 * 命令集（以 `help` 输出为准）：
 *   help                 列出全部命令
 *   ver                  版本/启动信息
 *   ws / wsoff / wsseq / wsstat / wsmode / wsfault  WS2812 颜色与灯效诊断
 *   gpio / tim4          PD15 与 TIM4+DMA 寄存器级诊断
 *   tasks                任务调度统计（打印后清零，形成观测窗口）
 *   proto <anocom|mavlink> 遥测协议运行时切换（AnoCom ↔ MAVLink，互斥）
 *   vars <list|add|remove|clear|rate|status>   AnoVars 上报集合
 *   ubxcfg ...           GNSS 接收机配置（波特率/消息/协议掩码/NMEA）
 *   gpsproto [ubx|nmea|auto] [baud]  解析协议查看/切换
 *   flow / flowdump      光流自动识别诊断
 *   flash <id|erase|stat|dump|test>   黑匣子 Flash 诊断
 *   magcal <...>         磁力计椭球标定（start/fit/save/guided 等）
 *   exit                 退出调试模式，恢复地面站数传
 * @param serial  使用的串口（Serial6）
 * @param line    行缓冲
 * @param lineLen 行缓冲长度指针
 * @param maxLen  缓冲最大长度
 * @param dbgMode 调试模式标志（引用，exit 时置 false）
 * @note 阻塞型命令（wsseq/flash 导出）会长时间占住主循环：`wsseq` 单色上限被压到
 *       150ms 以免累积超过 IWDG 3.0s 窗口；flash export 在空闲窗口分片推进。
 */
// ---- DBG `param` 命令（2026-11-05）----
// 与 AnoCom 0xE0/0xE1 共用同一注册表（anoParams），写入后 applyFlightCtrlParams()
// 与地面站写参数完全同语义；用于没有数传接线时通过 USB 调试口做参数检查/标定。
static int16_t dbgParamIdOf(const char *tok)
{
  if (tok == nullptr || tok[0] == '\0')
  {
    return -1;
  }
  bool numeric = true;
  for (const char *p = tok; *p != '\0'; ++p)
  {
    if (*p < '0' || *p > '9')
    {
      numeric = false;
      break;
    }
  }
  if (numeric)
  {
    const long v = strtol(tok, nullptr, 10);
    return (v >= 0 && v < (long)anoParamCount()) ? (int16_t)v : -1;
  }
  for (uint16_t i = 0; i < anoParamCount(); ++i)
  {
    const char *n = anoParamNameAt(i);
    if (n != nullptr && strcmp(n, tok) == 0)
    {
      return (int16_t)i;
    }
  }
  return -1;
}

/**
 * @brief DBG `param` 命令入口：`param get/set/list <名字或ID> <值>`
 * @param[in] args 子命令与参数串（本函数原地切分，会写入 '\0'）
 * @note ① 走的是与 AnoCom 0xE1、MAVLink PARAM_SET 相同的 anoParamWriteFloat
 *         入口，所以 DBG 改的参数和地面站改的完全等价（含 NaN 拒绝）。
 *       ② 写入后触发 applyFlightCtrlParams()，当拍生效；掉电不保留，重启回
 *         编译期默认值（要持久化必须改 FlightCtrlParams.h 重烧）。
 */
static void debugParamCmd(Uart &serial, char *args)
{
  while (*args == ' ')
  {
    ++args;
  }
  char *sub = args;
  while (*args != '\0' && *args != ' ')
  {
    ++args;
  }
  if (*args != '\0')
  {
    *args++ = '\0';
  }
  while (*args == ' ')
  {
    ++args;
  }
  char *name = args;
  while (*args != '\0' && *args != ' ')
  {
    ++args;
  }
  if (*args != '\0')
  {
    *args++ = '\0';
  }
  while (*args == ' ')
  {
    ++args;
  }

  if (sub[0] == '\0')
  {
    serial.print(F("[DBG] param count="));
    serial.println(anoParamCount());
    serial.println(F("[DBG] usage: param get <name|id> | param set <name|id> <value>"));
    serial.println(F("[DBG]        param save | param load | param erase（Flash 持久化）"));
    return;
  }
  // 2026-12-05：参数持久化（Flash bank2 扇区 0，与磁标定扇区 7 分离）。
  // save/load/erase 不需要参数名，必须在 name 校验之前处理。
  if (strcmp(sub, "save") == 0)
  {
    static float values[paramstore::kMaxParams];
    const uint16_t n = anoParamCount();
    if (n == 0U || n > paramstore::kMaxParams)
    {
      serial.println(F("[DBG] param save: 参数条数超出存储上限"));
      return;
    }
    for (uint16_t i = 0; i < n; ++i)
    {
      if (!anoParamReadFloat(i, &values[i]))
      {
        values[i] = 0.0f;
      }
    }
    serial.print(F("[DBG] saving "));
    serial.print(n);
    serial.println(F(" params to Flash (bank2 sector 0)..."));
    serial.flush();
    const bool ok = paramstore::storeSave(values, n);
    serial.println(ok ? F("[DBG] param save: OK (写入并读回校验通过)")
                      : F("[DBG] param save: FAILED"));
    return;
  }
  if (strcmp(sub, "load") == 0)
  {
    static float values[paramstore::kMaxParams];
    uint16_t n = 0;
    if (!paramstore::storeLoad(values, &n))
    {
      serial.println(F("[DBG] param load: 无有效记录（未保存过或校验失败）"));
      return;
    }
    const uint16_t cnt = anoParamCount();
    if (n != cnt)
    {
      serial.print(F("[DBG] param load: 条数不符 记录="));
      serial.print(n);
      serial.print(F(" 当前="));
      serial.print(cnt);
      serial.println(F("，拒绝加载（参数表已变，值会错位）"));
      return;
    }
#ifdef BFS_COAXIAL_VTVL
    if (anoMigrateCoaxEscRange(values, n))
      serial.println(F("[DBG] coax ESC 800-2200 us (RAM only)"));
#endif
    uint16_t applied = 0;
    for (uint16_t i = 0; i < n; ++i)
    {
      if (anoParamWriteFloat(i, values[i]))
      {
        ++applied;
      }
    }
    applyFlightCtrlParams();
    serial.print(F("[DBG] param load: "));
    serial.print(applied);
    serial.print('/');
    serial.print(n);
    serial.println(F(" 条已应用"));
    return;
  }
  if (strcmp(sub, "erase") == 0)
  {
    const bool ok = paramstore::storeErase();
    serial.println(ok ? F("[DBG] param erase: OK（下次上电用编译默认值）")
                      : F("[DBG] param erase: FAILED"));
    return;
  }
  if (name[0] == '\0')
  {
    serial.println(F("[DBG] usage: param get <name|id> | param set <name|id> <value>"));
    return;
  }
  const int16_t id = dbgParamIdOf(name);
  if (id < 0)
  {
    serial.print(F("[DBG] unknown param: "));
    serial.println(name);
    return;
  }
  if (strcmp(sub, "get") == 0)
  {
    float v = 0.0f;
    if (anoParamReadFloat((uint16_t)id, &v))
    {
      serial.print(F("[DBG] "));
      serial.print(id);
      serial.print(' ');
      serial.print(anoParamNameAt(id));
      serial.print('=');
      serial.println(v, 4);
    }
    else
    {
      serial.println(F("[DBG] param read failed"));
    }
    return;
  }
  if (strcmp(sub, "set") == 0)
  {
    if (args[0] == '\0')
    {
      serial.println(F("[DBG] usage: param set <name|id> <value>"));
      return;
    }
    const float val = (float)strtod(args, nullptr);
    const bool ok = anoParamWriteFloat((uint16_t)id, val);
    float back = 0.0f;
    anoParamReadFloat((uint16_t)id, &back);
    serial.print(F("[DBG] "));
    serial.print(id);
    serial.print(' ');
    serial.print(anoParamNameAt(id));
    serial.print(ok ? F(" set -> ") : F(" set FAILED -> "));
    serial.println(back, 4);
    return;
  }
  serial.println(F("[DBG] unknown subcommand (get|set)"));
}

// ---- DBG `vanes` 命令（2026-11-05）----
// 打印三轴摇杆原始值与四舵当前输出，用于远程确认"摇杆 → 舵面"映射
// （实机排查通道方向时，不需要看舵面也能判断固件内部映射是否正确）。
static void debugVanesCmd(Uart &serial)
{
  serial.print(F("[DBG] ch1-4 roll/pitch/thr/yaw="));
  serial.print(raw_rc_values[0]);
  serial.print('/');
  serial.print(raw_rc_values[1]);
  serial.print('/');
  serial.print(raw_rc_values[2]);
  serial.print('/');
  serial.println(raw_rc_values[3]);

  serial.print(F("[DBG] ch5-8 arm/ign/mode/manual="));
  serial.print(raw_rc_values[4]);
  serial.print('/');
  serial.print(raw_rc_values[5]);
  serial.print('/');
  serial.print(raw_rc_values[6]);
  serial.print('/');
  serial.println(raw_rc_values[7]);

  serial.print(F("[DBG] unlock="));
  serial.print(g_is_unlocked ? 1 : 0);
  serial.print(F(" link="));
  serial.print(isLinkUp ? 1 : 0);
  serial.print(F(" manual_tvc="));
  // ★ 固件判据是“高位=手动”（CH8 > 1750），不是低位；此处与 process_control_inputs 对齐
  serial.println(isLinkUp && (raw_rc_values[7] > 1750) ? 1 : 0);

  // 首次解锁门的四个前置条件（nav_ready），用于定位“拨了解锁但不解锁”
  serial.print(F("[DBG] nav_ready conv="));
  serial.print(g_ekf_converged ? 1 : 0);
  serial.print(F(" init="));
  serial.print(nav_system_initialized ? 1 : 0);
  serial.print(F(" speed="));
  serial.print(nav_ekf.ned_vel_mps().norm(), 3);
  serial.print(F(" tilt_sig="));
  serial.println(g_nav_tilt_sigma_deg, 2);

  serial.print(F("[DBG] vane pct="));
  serial.print(ch1_output, 2);
  serial.print('/');
  serial.print(ch2_output, 2);
  serial.print('/');
  serial.print(ch3_output, 2);
  serial.print('/');
  serial.println(ch4_output, 2);

  serial.print(F("[DBG] vane deg="));
  serial.print(g_tvc_upper_deg, 3);
  serial.print('/');
  serial.println(g_tvc_lower_deg, 3);
}

#ifdef BFS_UNIFIED_RUN_MODE
static run_mode::Conditions bootConditions(Uart &serial)
{
  const uint32_t now=millis();
  const bool transferring=flashExportPending() || flashLog.busy() || isDatalogging || s_dbgLogUntil ||
      (s_exportBlockedUntil && int32_t(s_exportBlockedUntil-now)>0);
  return {&serial==&Serial8,g_is_unlocked,failsafe_in_flight,g_hil_mode,transferring,
          isLinkUp,run_mode::physical().ready(now)};
}

static void reportRunMode(Uart &serial)
{
  const auto checks=bootConditions(serial);
  serial.print(F("[DBG] RUNMODE v=1 mode="));serial.print(run_mode::name(run_mode::current()));
  serial.print(F(" output="));serial.print(run_mode::outputs()?1:0);
  serial.print(F(" armed="));serial.print(g_is_unlocked?1:0);
  serial.print(F(" failsafe="));serial.print(failsafe_in_flight?1:0);
  serial.print(F(" stream="));serial.print(g_hil_mode?1:0);
  serial.print(F(" rc="));serial.print(isLinkUp?1:0);
  serial.print(F(" low="));serial.print(checks.low?1:0);
  serial.print(F(" busy="));serial.print(checks.transfer?1:0);
  serial.print(F(" consumed="));serial.print(run_mode::boot().cleared()?1:0);
  serial.print(F(" fifo="));serial.print(pilot_hil::usbReady()?1:0);
  serial.print(F(" hold="));serial.print(run_mode::flightHold()?1:0);
  serial.print(F(" pwm_calls="));serial.print(run_mode::actuatorWrites());
  serial.print(F(" ignition_high="));serial.println(run_mode::ignitionHigh());
}

// 只接受本机 USB 专用流程。准备阶段不写备份域，第二条指令必须携带本次短时票据。
// 票据用于排除误操作和过期重放，不替代对物理 USB 和 LinkHub 的访问控制。
static void bootCommand(Uart &serial,const char *line)
{
  using namespace run_mode;
  if (!strcmp(line,"runmode")) {reportRunMode(serial);return;}
  const auto deny=[&](const char *why){ticket().value=0;serial.print(F("[DBG] BOOT DENIED "));serial.println(why);};
  const bool prepareIsolated=!strcmp(line,"runmode prepare isolated-auto");
  const bool noReceiver=prepareIsolated || (ticket().value && ticket().noReceiver && !strncmp(line,"runmode next ",13));
  const bool eligible=noReceiver && !physical().seen && !isLinkUp && !pilot();
  const char *reason=bootConditions(serial).reject(eligible);
  if (reason) {deny(reason);return;}
  if (!boot().cleared()) {deny("backup_unavailable");return;}
  if (noReceiver && !eligible) {deny("receiver_changed");return;}
  if (prepareIsolated || !strcmp(line,"runmode prepare")) {
    const auto token=ticket().issue(millis(),micros() ^ (millis()<<12) ^ 0x31A50000u,prepareIsolated);
    serial.print(F("[DBG] BOOT READY "));serial.println(token);
    return;
  }
  RunMode target;
  const char *number=nullptr;
  if (!strncmp(line,"runmode next flight ",20)) {target=RunMode::Flight;number=line+20;}
  else if (!strncmp(line,"runmode next auto ",18)) {target=RunMode::Automatic;number=line+18;}
  else if (!strncmp(line,"runmode next pilot ",19)) {target=RunMode::Pilot;number=line+19;}
  else {deny("syntax");return;}
  if (noReceiver && !((target==RunMode::Automatic && current()==RunMode::Flight) ||
                      (target==RunMode::Flight && automatic()))) {deny("isolated_auto_only");return;}
  const auto size=strlen(number);
  if (!size || size>10 || strspn(number,"0123456789")!=size) {deny("syntax");return;}
  const auto value=strtoull(number,nullptr,10);
  if (value>UINT32_MAX || !ticket().consume(millis(),uint32_t(value))) {deny("expired");return;}
  if (target==current()) {deny("same_mode");return;}
  if (!requestReset(target)) {deny("backup_write");return;}
  serial.print(F("[DBG] BOOT RESET "));serial.println(name(target));
  serial.flush();
  NVIC_SystemReset();
}
#endif

void handleDebugConsole(Uart &serial, char *line, uint8_t *lineLen,
                        uint8_t maxLen, bool &dbgMode)
{
  // ---- 收集一行（\n 结尾）----
  // 2026-12-05：每拍最多读 96 字节。PC 连发多条命令时命令按拍分散执行，
  // 避免一次占满 5ms 调度周期；正常交互（一行 ≤64 字节）不受影响。
  // 输入预算：每拍最多读 256 字节（原 96）。单条命令通常 <50 字节，一拍即读完；
  // 批量粘贴多条命令时，96 字节/拍 = 19 KB/s 输入上限会成为瓶颈，提到 256 后
  // 单拍即可吃下多条。用 uint16_t 避免 256 在 uint8_t 下溢出成 0。
  uint16_t rx_budget = 256;
  while (serial.available() && (rx_budget-- > 0)) {
    char c = (char)serial.read();
    if (c == '\n') {
      line[*lineLen] = '\0';
      *lineLen = 0;
      s_flashQuiet = strncmp(line, "flash ", 6) == 0;

      // ---- 解析命令 ----
#ifdef BFS_UNIFIED_RUN_MODE
      if (!strncmp(line,"runmode",7) && (line[7]=='\0' || line[7]==' ')) {
        bootCommand(serial,line);
        return;
      }
      // 任何其他命令（包括 exit）都不能把准备票据留给后续 DBG 会话。
      run_mode::ticket().value=0;
      if (run_mode::bench() && (!strncmp(line,"datalog",7) ||
          (!strncmp(line,"flash ",6) && strcmp(line,"flash stat")))) {
        serial.println(F("[DBG] denied in bench mode"));
        return;
      }
#endif
      // ★ 2026-11-05：param 子命令（读写参数注册表，与 AnoCom 0xE0/0xE1 同语义）
      if (strncmp(line, "param", 5) == 0 && (line[5] == '\0' || line[5] == ' ')) {
        // 2026-12-05 / 2026-12-29：解锁状态下拒绝全部改参及 Flash 擦写。
        // save/erase 擦写内部 Flash 最长可达 1–8 秒，并在轮询中主动喂 IWDG，
        // 若在飞行中执行会直接停掉 200 Hz 控制环而不触发看门狗复位；
        // load/set/restore 会立即改变控制律，同样只允许上锁态执行。
        {
          const char *p = line + 5;
          while (*p == ' ') ++p;
          const auto isSub = [p](const char *word) {
            const size_t n = strlen(word);
            return strncmp(p, word, n) == 0 && (p[n] == '\0' || p[n] == ' ' || p[n] == '\t');
          };
          const bool writesParam = isSub("set") || isSub("save") || isSub("load") || isSub("erase");
          if ((g_is_unlocked || failsafe_in_flight || run_mode::bench()) && writesParam) {
            serial.println(F("[DBG] 已解锁、失控保护或台架模式，拒绝执行参数修改/Flash 操作"));
            return;
          }
        }
        debugParamCmd(serial, line + 5);
      }
      else if (strcmp(line, "hil") == 0 || strncmp(line, "hil ", 4) == 0)
  {
    // HIL 硬件在环开关：Serial8 接收注入帧，按 50 Hz 回发状态帧。
    // UART4 保留接收诊断，真实 GNSS 历元不进入 HIL 导航。
    const char *arg = line + 3;
    while (*arg == ' ')
    {
      ++arg;
    }
#ifdef BFS_UNIFIED_RUN_MODE
    const bool monitor=strcmp(arg,"pilot monitor")==0 || strcmp(arg,"auto monitor")==0;
    const bool pilot=run_mode::pilot() && (!strcmp(arg,"pilot") || !strcmp(arg,"pilot monitor"));
    const bool automatic=run_mode::automatic() && (!strcmp(arg,"on") || !strcmp(arg,"auto monitor"));
    const bool enter=(pilot || automatic) && &serial==&Serial8 && !g_hil_mode &&
      run_mode::boot().cleared() && pilot_hil::usbReady() && nav_data_source==NavDataSource::INTERNAL &&
      !failsafe_in_flight && !flashLog.busy() && !flashExportPending() &&
      (!isLinkUp || run_mode::physical().ready(millis()));
#elif defined(FW_SIL_REAL_IMU)
    const bool enter=strcmp(arg,"on")==0; // 保留历史双 UART 宿主夹具；实机飞行绝不走这条路径。
#else
    const bool enter=false;
#endif
    if (enter)
    {
      // ★ 解锁状态下拒绝进入 HIL（2026-12-05）。
      //   HIL 会把姿态来源从真实 IMU 换成 Serial8 注入，飞行中误触发等于
      //   瞬间切断 IMU——与 DBG 入口、param set 同一口径，这里不能例外。
      if (g_is_unlocked)
      {
        s_dbg_port->println(F("[DBG] 已解锁，拒绝进入 HIL（会切断真实 IMU）"));
      }
      else
      {
        // 清掉上一次会话的残留：GNSS 注入值、四路时间戳、解析器半帧。
        // 不清的话 hil off 再 hil on 时，第一拍会把旧位置当新历元灌进 EKF，
        // 而半帧残留会让首帧 CRC 对不上（最多丢一帧，但不该靠运气）。
        resetHilGnssInput();
        g_hil_last_rc_ms = 0U;
        resetHilImuInput();
        g_hil_last_baro_ms = 0U;
        hil_link::resetParser();
        isLinkUp = false;  // 等注入帧重新建立链路，不继承上一次的解锁态
#ifdef BFS_UNIFIED_RUN_MODE
        hil_link::monitoring()=monitor;
#endif
        g_hil_mode = true;
        pilot_hil::receiver().enter(millis());
        s_dbg_port->print(F("[DBG] HIL ON: "));
        if (hil_link::monitoring()) {
          s_dbg_port->print(F("MONITOR_V1 "));s_dbg_port->println(run_mode::name(run_mode::current()));
        } else if (run_mode::pilot()) s_dbg_port->println(pilot_hil::kMarker);
        else s_dbg_port->println(F("COAX_RTL_BENCH_V4 PWM_DISABLED IGNITION_LOW"));
        // ★ 必须退出 DBG：handleAnoCom 在 s_dbg_mode 为真时直接 return，
        //   遥测（含 0xF1 与 HIL 下行帧）全部停发。实测留在 DBG 里时
        //   Serial5 转发正常（另一任务）但 0x81/0xF1 恒为 0。
        //   HIL 的下行是直接 Serial8.write，不依赖 s_dbg_port，所以退出 DBG 后照样发。
        s_dbg_mode = false;
        s_dbg_port = &Serial6;
        s_dbg_last_activity_ms = 0;
        anoVarsListCancel();
        return; // 第一帧传感器可能已经排队，必须交还唯一的 HIL 消费者。
      }
    }
    else if (strcmp(arg,"off")==0)
    {
      s_dbg_port->println(F("[DBG] HIL OFF: stream idle, boot mode unchanged"));
    }
    else
    {
      s_dbg_port->println(F("[DBG] HIL refused: boot mode, USB, navigation or CH3/5/6/8 low"));
    }
  }
  else if (strcmp(line, "vanes") == 0) {
        debugVanesCmd(serial);
      }
      else if (strncmp(line, "help", 4) == 0) {
        serial.println(F("[DBG] Commands:"));
        serial.println(F("[DBG]   param [get|set] <name|id> [value] - 参数读写（与 AnoCom 0xE0/0xE1 同一张注册表）"));
        serial.println(F("[DBG]   param save|load|erase - Flash 持久化（bank2 扇区 0，上电自动加载）"));
        serial.println(F("[DBG]   ws <r> <g> <b>   - send color frame (0-255)"));
        serial.println(F("[DBG]   wsoff             - turn WS2812 off"));
        serial.println(F("[DBG]   wsseq [ms]        - auto test sequence (default 500)"));
        serial.println(F("[DBG]   wsstat            - show WS2812 status"));
        serial.println(F("[DBG]   wsmode <0|1>      - switch driver (0=bitbang 1=tim4_dma)"));
        serial.println(F("[DBG]   wsfault <0|1>     - auto / test red blink for 3s"));
        serial.println(F("[DBG]   wsstatic <0|1>    - hold PD15 for 2s, then restore driver"));
        serial.println(F("[DBG]   gpio              - dump GPIO registers"));
        serial.println(F("[DBG]   tim4              - dump TIM4 DMA status"));
        serial.println(F("[DBG]   tasks             - task schedule stats (Hz/抖动/迟到/负荷, 打印后清零)"));
        serial.println(F("[DBG]   id                - online ID: b=I名义/I实际, 激励, 建议Kp (飞完标定动作后读)"));
        serial.println(F("[DBG]   ver               - version info"));
        serial.println(F("[DBG]   rstcause          - last reset source (power-on / watchdog / software)"));
        serial.println(F("[DBG]   crash [clear|test] - HardFault 崩溃现场（PC/CFSR/BFAR，复位后保留）"));
        serial.println(F("[DBG]   ekf               - EKF 15 状态 sigma + GNSS 残差/门控 + 收敛判据"));
        serial.println(F("[DBG]   flow              - optical flow sensor auto-detect status"));
        serial.println(F("[DBG]   flowdump <ms>     - dump UART7 flow bytes (115200, max 2000ms)"));
        serial.println(F("[DBG]   gpsproto [ubx|nmea|auto] [baud] - GNSS 解析协议查看/切换"));
        serial.println(F("[DBG]   nmea              - NMEA 备用链路状态（fix/sv/pdop/句统计）"));
        serial.println(F("[DBG]   ubxcfg            - UBX 接收机自动配置（重跑）"));
        serial.println(F("[DBG]   imuraw [n]        - IMU 原始值 vs 处理值对比（未校准/未滤波, RUB g/dps）"));
        serial.println(F("[DBG]   magraw            - 磁力计轴向验证（chip/FRD/参考场/倾角补偿航向; 机头朝北水平应≈0°）"));
        serial.println(F("[DBG]   magdec [deg]      - 站点磁偏查看/设置（东偏为正, 默认 -4.114° 长沙）"));
        serial.println(F("[DBG]   health            - 一屏汇总：IMU/气压/GNSS/EKF/Serial5 上行"));
        serial.println(F("[DBG]   ubxstat           - UBX 解析器统计（rx/校验/超长/pvt/eoe/队列）"));
        serial.println(F("[DBG]   ubxcfg status     - 上次配置结果"));
        serial.println(F("[DBG]   ubxcfg monver     - 读 MON-VER（SW/HW/PROTVER/ANTSUPERV）"));
        serial.println(F("[DBG]   ubxcfg rst        - GNSS 软复位"));
        serial.println(F("[DBG]   ubxcfg nmea       - 重跑（输出 UBX+NMEA 混合）"));
        serial.println(F("[DBG]   ubxcfg msg <句> <rate|off> - 消息速率（NMEA 句/UBX 诊断消息）"));
        serial.println(F("[DBG]   ubxcfg core <on|off> - GGA+RMC+GSA 一键开关"));
        serial.println(F("[DBG]   ubxcfg nav5 <dyn 2|4|fix 0|1|2|elev 0-90|pdop 0-100> - 导航引擎"));
        serial.println(F("[DBG]   ubxcfg itfm <on|off> - CW 干扰检测"));
        serial.println(F("[DBG]   ubxcfg ant         - 天线状态查询（短路/开路）"));
        serial.println(F("[DBG]   ubxcfg nmver <23|40|41|410|411> - NMEA 版本"));
        serial.println(F("[DBG]   ubxcfg nmtalker <gp|gl|gn|ga|gb|none> - 主 talker"));
        serial.println(F("[DBG]   ubxcfg nmfilter <on|off> - NMEA 输出滤波"));
        serial.println(F("[DBG]   ubxcfg proto <ubx|nmea|both> - 串口输出协议掩码"));
        serial.println(F("[DBG]   datalog <secs> [csv] - bench record, optional Serial3"));
        serial.println(F("[DBG]   flash <export|...> - blackbox flash ops"));
        serial.println(F("[DBG]   magcal            - 磁力计椭球标定状态（型号/采样/参数/引导进度）"));
        serial.println(F("[DBG]   magcal guided     - 大疆式两圈引导校准（水平一圈→机头朝下一圈，自动拟合）"));
        serial.println(F("[DBG]   magcal start|stop - 自由采集：开始/停止采样（绕三轴缓慢旋转 ≥30 样本）"));
        serial.println(F("[DBG]   magcal fit        - 椭球拟合（硬铁+软铁），质量门通过自动应用"));
        serial.println(F("[DBG]   magcal save|load|clear|erase - 标定持久化（内部Flash）/加载/清空"));
        serial.println(F("[DBG]   i2cscan           - I2C 双总线诊断（地址应答 + 空闲电平 + WHO_AM_I）"));
        serial.println(F("[DBG]   ina226            - 电流计状态，附加 control/fast/normal/smooth 上锁临时切档"));
  serial.println(F("[DBG]   ekfbias           - 陀螺零偏估计与静止零角速度量测统计（漂移根因）"));
        serial.println(F("[DBG]   vars              - 变量上报状态（通用变量注册表，2026-08-10）"));
        serial.println(F("[DBG]   vars list         - 全部注册变量（名称/类型/ID）"));
        serial.println(F("[DBG]   vars add <name>   - 加入上报集合（≤16；0xF2 帧 + MAVLink 曲线）"));
        serial.println(F("[DBG]   vars remove <name>/clear - 移出/清空"));
        serial.println(F("[DBG]   vars rate <hz>    - 上报频率 1-200Hz（默认 50）"));
        serial.println(F("[DBG]   proto <anocom|mavlink> - 遥测协议运行时切换（GCS↔QGC/MP）"));
        serial.println(F("[DBG]   usbtele [on|off]      - USB 串口8 AnoCom 全遥测开关（默认 on）"));
        serial.println(F("[DBG]   exit              - back to normal telemetry"));
      }
      else if (strncmp(line, "ws ", 3) == 0) {
        int r, g, b;
        if (sscanf(line + 3, "%d %d %d", &r, &g, &b) != 3) {
          serial.println(F("[DBG] usage: ws <r> <g> <b>"));
        } else if (startLedDebug(serial, LedDebugEffect::Color, 3000U)) {
          s_led_debug.rgb = (static_cast<uint32_t>(constrain(r, 0, 255)) << 16) |
                            (static_cast<uint32_t>(constrain(g, 0, 255)) << 8) |
                             static_cast<uint32_t>(constrain(b, 0, 255));
          serial.println(F("[DBG] WS2812 color for 3000 ms"));
        }
      }
      else if (strcmp(line, "wsoff") == 0) {
        if (startLedDebug(serial, LedDebugEffect::Color, 3000U)) {
          s_led_debug.rgb = 0;
          serial.println(F("[DBG] WS2812 off for 3000 ms"));
        }
      }
      else if (strncmp(line, "wsseq", 5) == 0 && (line[5] == '\0' || line[5] == ' ')) {
        int ms = 500;
        int parsed;
        char extra;
        if (line[5] != '\0' && sscanf(line + 5, "%d %c", &parsed, &extra) != 1) {
          serial.println(F("[DBG] usage: wsseq [50..1000 ms]"));
        } else {
          if (line[5] != '\0') ms = constrain(parsed, 50, 1000);
          if (startLedDebug(serial, LedDebugEffect::Sequence, 5U * ms)) {
            s_led_debug.step_ms = static_cast<uint32_t>(ms);
            serial.print(F("[DBG] WS2812 sequence ms/color="));
            serial.println(ms);
          }
        }
      }
      else if (strcmp(line, "wsstat") == 0) {
        serial.print(F("[DBG] pin=")); serial.println(WS2812_PIN);
        serial.print(F("[DBG] pixels=")); serial.println(ws2812Led.numPixels());
        serial.print(F("[DBG] brightness=")); serial.println(ws2812Led.getBrightness());
        serial.print(F("[DBG] driver=")); serial.println(static_cast<int>(ws2812Led.getMode()));
        serial.print(F("[DBG] dmaActive=")); serial.println(ws2812Led.isDmaActive());
        serial.print(F("[DBG] ws_tx=")); serial.print(ws2812Led.framesSent());
        serial.print(F(" ws_fail=")); serial.println(ws2812Led.sendFailures());
        serial.print(F("[DBG] ws_primary=")); serial.print(fcsLedStateName(s_led_indication.primary));
        serial.print(F(" ws_hint=")); serial.println(fcsLedStateName(s_led_indication.advisory));
        serial.print(F("[DBG] ws_test=")); serial.print(static_cast<int>(s_led_debug.effect));
        serial.print(F(" ws_frame=")); serial.print(ws2812AppStatus.frameValid());
        // 定宽 6 位，避免 0x00FF00 打成 0xFF00 后与 0x0FF00 混淆。
        serial.print(F(" ws_rgb=0x"));
        const uint32_t rgb_now = ws2812AppStatus.lastRgb();
        for (int shift = 20; shift >= 0; shift -= 4) {
          serial.print(static_cast<uint8_t>((rgb_now >> shift) & 0xFU), HEX);
        }
        serial.println();
        serial.print(F("[DBG] ws_cells=")); serial.print(BFS_LED_BATTERY_CELLS);
        serial.print(F(" ws_batt=")); serial.println(fcsLedStateName(s_led_policy.batteryState()));
      }
      else if (strncmp(line, "wsmode", 6) == 0) {
        int mode;
        if (sscanf(line + 6, "%d", &mode) != 1) {
          serial.print(F("[DBG] current driver="));
          serial.println(static_cast<int>(ws2812Led.getMode()));
        } else if (mode != 0 && mode != 1) {
          serial.println(F("[DBG] usage: wsmode <0|1>"));
        } else if (startLedDebug(serial, LedDebugEffect::Driver, 0U)) {
          ws2812Led.setMode(static_cast<WS2812Driver::Mode>(mode));
          ws2812AppStatus.invalidateFrame();
          serial.print(F("[DBG] selected driver="));
          serial.println(static_cast<int>(ws2812Led.getMode()));
        }
      }
      else if (strncmp(line, "wsfault", 7) == 0) {
        int fault;
        if (sscanf(line + 7, "%d", &fault) != 1 || (fault != 0 && fault != 1)) {
          serial.println(F("[DBG] usage: wsfault <0|1>"));
        } else if (fault == 0) {
          stopLedDebug();
          serial.println(F("[DBG] WS2812 auto"));
        } else if (startLedDebug(serial, LedDebugEffect::Fault, 3000U)) {
          serial.println(F("[DBG] WS2812 fault test for 3000 ms"));
        }
      }
      else if (strncmp(line, "flowdump", 8) == 0) {
        int ms = 1000;
        sscanf(line + 8, "%d", &ms);
        // flowdump 在调度器内阻塞最长 2s 并独占 UART7，解锁状态下拒绝执行。
        if (g_is_unlocked) {
          serial.println(F("[DBG] flowdump refused while UNLOCKED (blocks scheduler, ground use only)"));
        } else {
          flowSensorDebugDump(serial, (uint32_t)constrain(ms, 50, 2000));
        }
      }
      else if (strcmp(line, "flow") == 0) {
        // ★2026-08-XX 光流传感器自动识别状态（LQS48 / MTF02P Micolink / MTF02P MAVLink-APM）
        serial.println(F("[DBG] OpticalFlow:"));
        const char *flow_name = "None";
        switch (active_flow_sensor) {
          case FLOW_SENSOR_LQS48: flow_name = "LQS48"; break;
          case FLOW_SENSOR_MTF02P_MICOLINK: flow_name = "MTF02P-Micolink"; break;
          case FLOW_SENSOR_MTF02P_MAVLINK_APM: flow_name = "MTF02P-MAVLink-APM"; break;
          case FLOW_SENSOR_MTF02P_MSP: flow_name = "MTF02P-MSP"; break;
          case FLOW_SENSOR_NONE: default: flow_name = "None"; break;
        }
        serial.print(F("  sensor=")); serial.println(flow_name);
        serial.print(F("  baud=")); serial.println(flow_sensor_baud);
        serial.print(F("  detect_phase=")); serial.println(flowSensorGetDetectPhase());
        serial.print(F("  detect_loop=")); serial.println(flowSensorGetDetectLoopCount());
        serial.print(F("  mav_flow_frames=")); serial.println(flowSensorGetMavFlowFrames());
        serial.print(F("  mav_dist_frames=")); serial.println(flowSensorGetMavDistFrames());
        serial.print(F("  msp_flow_frames=")); serial.println(flowSensorGetMspFlowFrames());
        serial.print(F("  msp_range_frames=")); serial.println(flowSensorGetMspRangeFrames());
        serial.print(F("  uart_rx_avail_sum=")); serial.println(flowSensorGetUartRxAvailSum());
        serial.print(F("  uart_rx_read_sum=")); serial.println(flowSensorGetUartRxReadSum());
        serial.print(F("  vx=")); serial.print(flow_data.velocity_x_mps, 3);
        serial.print(F(" vy=")); serial.print(flow_data.velocity_y_mps, 3);
        serial.print(F(" h=")); serial.println(flow_data.distance_m, 3);
        serial.print(F("  flow_valid=")); serial.print(flow_data.is_flow_valid);
        serial.print(F(" range_valid=")); serial.println(flow_data.is_range_valid);
        serial.print(F("  flow_q=")); serial.println((int)flow_data.flow_quality);
        serial.print(F("  age_ms=")); serial.println(millis() - flow_data.last_update_ms);
        serial.print(F("  range_age_ms=")); serial.println(millis() - flow_data.last_range_update_ms);
        serial.print(F("  ekf_flow_attempts=")); serial.println(g_flow_fusion_attempts);
        serial.print(F("  ekf_flow_fused=")); serial.println(g_flow_fusion_fused);
        serial.print(F("  ekf_flow_rejected=")); serial.println(g_flow_fusion_rejected);
        serial.print(F("  ekf_flow_reanchors=")); serial.println(g_flow_fusion_reanchors);
      }
      else if (strncmp(line, "gpio", 4) == 0) {
        debugGpioDump(serial);
      }
      else if (strcmp(line, "tim4") == 0) {
        debugTim4Dump(serial);
      }
      else if (strncmp(line, "flash ", 6) == 0) {
        if (g_is_unlocked) {
          serial.println(F("[DBG] 已解锁，拒绝执行 flash（保持飞控时序）"));
          return;
        }
        debugFlashCommand(serial, line + 6);
        if (flashExportPending()) return;
      }
      else if (strncmp(line, "magcal", 6) == 0) {
        if (g_is_unlocked) {
          serial.println(F("[DBG] 已解锁，拒绝执行 magcal（保持飞控时序）"));
          return;
        }
        // ★ 2026-11-19 修复：`magcal <子命令>` 的参数带前导空格（" params"），
        //   而 debugMagCalCommand 内部是按精确 strcmp 匹配子命令的，导致除不带
        //   参数的 `magcal` 以外，start/stop/save/guided/params 全部落到
        //   "subcommands" 提示分支、从未真正执行。这里先跳过空格再传下去。
        char *magArgs = line + 6;
        while (*magArgs == ' ' || *magArgs == '\t') {
          ++magArgs;
        }
        debugMagCalCommand(serial, magArgs);
      }
      else if (strcmp(line, "ina226") == 0) {
        debugBatteryMeter(serial);
      }
#if BFS_FLYINGRC_INA226
      else if (strncmp(line,"ina226 ",7)==0) {
        using Profile = flyingrc::Ina226::Profile;
        Profile profile;
        if (!strcmp(line+7,"control")) profile=Profile::Control;
        else if (!strcmp(line+7,"fast")) profile=Profile::Fast;
        else if (!strcmp(line+7,"smooth")) profile=Profile::Smooth;
        else if (!strcmp(line+7,"normal")) profile=Profile::Normal;
        else { serial.println(F("[DBG] usage: ina226 control|fast|normal|smooth")); return; }
        serial.println(s_meter.select(profile,g_is_unlocked) ? F("[DBG] ina226 queued (RAM)") : F("[DBG] ina226 denied: armed"));
      }
#endif
      else if (strcmp(line, "i2cscan") == 0) {
        if (g_is_unlocked) {
          serial.println(F("[DBG] 已解锁，拒绝执行 i2cscan（保持飞控时序）"));
          return;
        }
        // I2C 总线在线诊断：逐地址探测 + 空闲电平 + 芯片身份
        debugI2cScan(serial);
      }
      else if (strcmp(line, "magprobe") == 0) {
        if (g_is_unlocked) { serial.println(F("[DBG] magprobe denied: armed")); return; }
        // 运行期重新探测磁力计：用于区分「上电时序问题」与「驱动/器件问题」
        const bool ok = magSensor.begin(&magnetometerWire());
#if defined(ARDUINO_ARCH_STM32)
        ensureI2cMaster(magnetometerWire());
#endif
        serial.print(F("[DBG] magprobe ret="));
        serial.print(ok ? 1 : 0);
        serial.print(F(" chip="));
        serial.println(magSensor.chipName());
      }
      else if (strcmp(line, "ekfbias") == 0) {
        // 陀螺零偏与静止辅助诊断：判「静止零角速度量测有没有真正在工作」。
        // 判据：fused/attempt 应随静置持续增长（上锁时地垂线高信任）；gbias 模长应逐步收敛；
        //       gyro_consistent=0 说明门控没过（速度/重力模长/角速率/静止帧数任一条不满足）。
        serial.print(F("[DBG] gbias(dps) = ["));
        serial.print(g_nav_gyro_bias_dps[0], 4);
        serial.print(F(", "));
        serial.print(g_nav_gyro_bias_dps[1], 4);
        serial.print(F(", "));
        serial.print(g_nav_gyro_bias_dps[2], 4);
        serial.println(F("]  (EKF 在线估计)"));
        serial.print(F("[DBG] static: confirmed="));
        serial.print((g_nav_static_flag & 1U) ? 1 : 0);
        serial.print(F(" aids_allowed="));
        serial.print((g_nav_static_flag & 2U) ? 1 : 0);
        serial.print(F(" gyro_consistent="));
        serial.print((g_nav_static_flag & 4U) ? 1 : 0);
        serial.print(F(" frames="));
        serial.println(g_nav_static_frames);
        serial.print(F("[DBG] static_gyro fused/attempt = "));
        serial.print(g_nav_sg_fused);
        serial.print('/');
        serial.println(g_nav_sg_attempt);
        serial.print(F("[DBG] static_mag_realign: state="));
        serial.print(g_nav_mag_realign_state);
        serial.print(F(" (0未执行/1融合/2拒绝) dyaw="));
        serial.print(g_nav_mag_realign_deg, 2);
        serial.println(F(" deg"));
      }
      else if (strncmp(line, "datalog", 7) == 0) {
        // 强制黑匣子记录 N 秒（异步：置位调试标志后返回，超时自动复位）。
        // 不直接改 isDatalogging（flight_control 每帧覆盖）；handleDataLogging
        // 可附加 csv 以对照相同串口负荷。
        int secs;
        if (sscanf(line + 7, "%d", &secs) == 1) {
          secs = constrain(secs, 1, 60);
          if (g_is_unlocked || flashLog.busy()) {
            serial.println(F("[DBG] datalog refused: armed or busy"));
            return;
          }
          s_dbgLogCsv = strstr(line, " csv") != nullptr;
          s_dbgLogUntil = millis() + (unsigned long)secs * 1000;
          serial.print(F("[DBG] datalog forced ON for "));
          serial.print(secs);
          serial.println(F("s (auto-reset)"));
        } else {
          serial.println(F("[DBG] usage: datalog <secs>"));
        }
      }
      else if (strncmp(line, "wsstatic", 8) == 0) {
        // 持续静态电平供量测，超时/退出恢复原驱动和自动灯效。
        int level;
        if (sscanf(line + 8, "%d", &level) != 1 || (level != 0 && level != 1)) {
          serial.println(F("[DBG] usage: wsstatic <0|1>"));
        } else if (startLedDebug(serial, LedDebugEffect::StaticLevel, 2000U)) {
          ws2812Led.setStaticLevel(level != 0);
          serial.print(F("[DBG] PD15 static level="));
          serial.println(level);
          serial.print(F("[DBG] GPIOD ODR=0x")); serial.println(GPIOD->ODR, HEX);
          serial.print(F("[DBG] GPIOD IDR=0x")); serial.println(GPIOD->IDR, HEX);
          serial.print(F("[DBG] GPIOD MODER=0x")); serial.println(GPIOD->MODER, HEX);
        }
      }
      else if (strcmp(line, "imufifo") == 0 || strcmp(line, "imufifohist") == 0) {
        // TIM8 是运行中硬件 FIFO 的唯一读者。诊断不能重配 SPI、另行排空 FIFO、
        // 等待新样本或关闭采样。读取既有缓存和累计计数，采样中断不增加任何工作。
        if (g_is_unlocked || failsafe_in_flight || g_hil_mode || run_mode::bench()) {
          serial.println(F("[DBG] IMU snapshot unavailable: locked flight mode required"));
          return;
        }
        const auto &cache = imuRawChannel();
        serial.print(F("[DBG] ")); serial.print(line);
        serial.print(F(" source=cache total=")); serial.print(cache.total());
        serial.print(F(" held=")); serial.print(cache.count());
#ifdef BFS_IMU_ISR_RING
        serial.print(F(" isr_f=")); serial.print(imuIsrFrameCount());
        serial.print(F(" fifo_q_avg=")); serial.print(imuFifoPendingAvg());
        serial.print(F(" fifo_q_max=")); serial.print(imuFifoPendingMax());
        serial.print(F(" ring_drop=")); serial.print(imuRingDropCount());
        serial.print(F(" imu_age_us=")); serial.print(imuLastSampleAgeUs());
        serial.print(F(" dt_us=")); serial.print(imuLastTsDeltaUs());
#endif
        serial.println();
        ImuRawSample current{};
        if (!cache.latest(current)) return;
        if (!strcmp(line,"imufifohist")) {
          // 分桶的是主循环入档时间差，并非芯片时间戳。批处理时会出现连续短间隔。
          uint16_t bins[5]{};
          for (size_t age=1; age<cache.count(); ++age) {
            ImuRawSample older{};
            if (!cache.byAge(age,older)) break;
            const uint32_t us=current.stamp_us-older.stamp_us;
            ++bins[us<250u?0:us<500u?1:us<1000u?2:us<2000u?3:4];
            current=older;
          }
          serial.print(F("[DBG] consumer_dt_us bins_lt=250/500/1000/2000/inf counts="));
          for (unsigned i=0;i<5;++i) {
            if (i) serial.print('/');
            serial.print(bins[i]);
          }
          serial.println();
        } else {
          // 最新已消费样本，原始轴序 RUB。需要多拍时用 imuraw N。
          serial.print(F("[DBG] raw RUB acc_g="));
          for (float v : current.acc_g) {serial.print(v,4);serial.print(' ');}
          serial.print(F("gyr_dps="));
          for (float v : current.gyr_dps) {serial.print(v,4);serial.print(' ');}
          serial.println();
        }
      }
      else if (strncmp(line, "tasks", 5) == 0) {
        // 任务调度统计（2026-12-05 改为按需采集）：统计默认关闭以省 CPU。
        // 首次执行自动开启并提示，2s 后再执行即可读到完整窗口。
        if (!g_taskProfEnabled) {
          schedulerStatsReset(); // 排除开机到首次开启之间未采集的时间和启动阶段的合并计数
          g_taskProfEnabled = true;
          serial.println(F("[DBG] 任务统计已开启，2s 后再次执行 tasks 看完整窗口"));
          return;
        }
        // 2026-12-05：tasks hist 输出执行耗时直方图（看长尾），否则输出统计表
        {
          const char *tsub = line + 5;
          while (*tsub == ' ')
          {
            ++tsub;
          }
          if (strncmp(tsub, "hist", 4) == 0)
          {
            schedulerHistPrint(serial);
          }
          else
          {
            // 实际/名义Hz、耗时、间隔抖动、迟到、CPU负荷（打印后清零）
            schedulerStatsPrint(serial);
          }
        }
      }
      else if (strncmp(line, "prof", 4) == 0) {
        // 统计开关（2026-12-05）：默认全关，飞行零开销；地面按需开启。
        //   prof on / prof off        任务耗时统计
        //   prof nav on / prof nav off 导航分段统计 + [NAVP] 周期打印
        //   prof                      查看两者状态
        const char *arg = line + 4;
        while (*arg == ' ') ++arg;
        if (strncmp(arg, "nav", 3) == 0) {
          const char *v = arg + 3;
          while (*v == ' ') ++v;
          if (strncmp(v, "on", 2) == 0) {
            g_navProfEnabled = true;
            serial.println(F("[DBG] 导航分段统计已开启（2s 后输出 [NAVP]）"));
          } else if (strncmp(v, "off", 3) == 0) {
            g_navProfEnabled = false;
            serial.println(F("[DBG] 导航分段统计已关闭"));
          } else {
            serial.print(F("[DBG] prof nav "));
            serial.println(g_navProfEnabled ? F("on") : F("off"));
          }
        } else if (strncmp(arg, "on", 2) == 0) {
          if (!g_taskProfEnabled) schedulerStatsReset();
          g_taskProfEnabled = true;
          serial.println(F("[DBG] 任务统计已开启"));
        } else if (strncmp(arg, "off", 3) == 0) {
          g_taskProfEnabled = false;
          serial.println(F("[DBG] 任务统计已关闭（统计开销归零）"));
        } else {
          serial.print(F("[DBG] prof task="));
          serial.print(g_taskProfEnabled ? F("on") : F("off"));
          serial.print(F(" nav="));
          serial.println(g_navProfEnabled ? F("on") : F("off"));
        }
      }
      else if (strncmp(line, "diag", 4) == 0) {
        // 诊断帧开关（0xF4/0xF5，约 250 B/s）：默认开，关闭可省带宽。
        const char *arg = line + 4;
        while (*arg == ' ') ++arg;
        if (strncmp(arg, "on", 2) == 0) {
          s_anoComDiagEnabled = true;
          serial.println(F("[DBG] 诊断帧 0xF4/0xF5 已开启"));
        } else if (strncmp(arg, "off", 3) == 0) {
          s_anoComDiagEnabled = false;
          serial.println(F("[DBG] 诊断帧 0xF4/0xF5 已关闭"));
        } else {
          serial.print(F("[DBG] diag "));
          serial.println(s_anoComDiagEnabled ? F("on") : F("off"));
        }
      }
      else if (strncmp(line, "usbtele", 7) == 0) {
#ifdef BFS_ANOCOM_ON_USB
        const char *arg = line + 7;
        while (*arg == ' ') ++arg;
        if (strcmp(arg, "on") == 0) { s_usbTeleEnabled = true; }
        else if (strcmp(arg, "off") == 0) { s_usbTeleEnabled = false; }
        serial.print(F("[DBG] usbtele "));
        serial.print(s_usbTeleEnabled ? F("on") : F("off"));
        serial.print(F(" skipped="));
        serial.print(s_usb_tele_skipped);
        serial.print(F(" dropped="));
        serial.println(AnoComUsb.txDropped());
#else
        serial.println(F("[DBG] usbtele unavailable (BFS_ANOCOM_ON_USB off)"));
#endif
      }
      else if (strcmp(line, "feature") == 0) {
        // 运行时能力总览（2026-12-05）：所有可通过 DBG 切换、无需重烧的开关。
        serial.println(F("[DBG] == 运行时开关（无需重烧）=="));
        serial.print(F("[DBG] prof task="));
        serial.print(g_taskProfEnabled ? F("on") : F("off"));
        serial.print(F(" nav="));
        serial.println(g_navProfEnabled ? F("on") : F("off"));
        serial.print(F("[DBG] diag(F4/F5)="));
        serial.println(s_anoComDiagEnabled ? F("on") : F("off"));
        serial.print(F("[DBG] proto="));
        serial.println(s_mav_active ? F("mavlink") : F("anocom"));
        serial.print(F("[DBG] unlock="));
        serial.println(g_is_unlocked
                         ? F("1（危险命令已禁，DBG 入口已关）")
                         : F("0（调试全功能可用）"));
      }
      else if (strcmp(line, "ubxstat") == 0) {
        // UBX 解析器健康统计：拒绝路径不再静默（审计 P1-7）
        serial.println(F("[DBG] == UBX parser stats =="));
        serial.print(F("[DBG] rx_bytes="));
        serial.print(ubx.rx_byte_count());
        serial.print(F(" valid_msgs="));
        serial.println(ubx.valid_msg_count());
        serial.print(F("[DBG] cksum_fail="));
        serial.print(ubx.checksum_fail_count());
        serial.print(F(" oversize="));
        serial.print(ubx.oversize_msg_count());
        serial.print(F(" frame_timeout="));
        serial.println(ubx.frame_timeout_count());
        serial.print(F("[DBG] bad_pvt="));
        serial.print(ubx.pvt_checksum_fail_count());
        serial.print(F(" bad_other="));
        serial.println(ubx.other_checksum_fail_count());
        serial.print(F("[DBG] pvt="));
        serial.print(ubx.nav_pvt_count());
        serial.print(F(" eoe="));
        serial.print(ubx.nav_eoe_count());
        serial.print(F(" eoe_no_pvt="));
        serial.println(ubx.eoe_without_pvt_count());
        serial.print(F("[DBG] pvt_dup="));
        serial.print(ubx.pvt_duplicate_in_epoch_count());
        serial.print(F(" tow_mismatch="));
        serial.println(ubx.tow_mismatch_count());
        serial.print(F("[DBG] last cls=0x"));
        serial.print(ubx.last_msg_cls(), HEX);
        serial.print(F(" id=0x"));
        serial.print(ubx.last_msg_id(), HEX);
        serial.print(F(" len="));
        serial.println(ubx.last_msg_len());
        serial.print(F("[DBG] queued="));
        serial.print(ubx.queued_epoch_count());
        serial.print(F(" queue_overflow="));
        serial.println(ubx.queue_overflow_count());
        // 串口实际配置读回：不能只依据启动代码声称 FIFO/高优先级仍有效。
        UART_HandleTypeDef *gnss_uart = gpsSerialPort.getHandle();
        serial.print(F("[DBG] uart4 fifo_hw="));
        serial.print((UART4->CR1 & USART_CR1_FIFOEN) ? 1 : 0);
        serial.print(F(" fifo_hal="));
        serial.print((gnss_uart != nullptr && gnss_uart->FifoMode == UART_FIFOMODE_ENABLE) ? 1 : 0);
        serial.print(F(" irq="));
        serial.print(NVIC_GetPriority(UART4_IRQn));
        serial.print(F(" cfg_fail="));
        serial.println(ubxGnssSerialConfigFailCount());
      }
      else if (strncmp(line, "imuraw", 6) == 0)
      {
        // IMU 原始值对比（2026-11-07）：留档的**未校准/未滤波**六轴 vs 当前处理值。
        // 判据：raw 与 processed 的差异只出现在高频段 → 是滤波/校准所为；
        //       raw 本身就抖 → 传感器/供电/机械问题，调滤波器无效。
        // 用法：imuraw [n]，n 默认 8，上限 32（留档深度 64 拍）。
        int n = 8;
        if (line[6] == ' ') { n = atoi(line + 7); }
        if (n < 1) { n = 1; }
        if (n > 32) { n = 32; }
        const ImuRawChannel &raw_ch = imuRawChannel();
        serial.println(F("[DBG] == IMU raw (未校准/未滤波, 原始轴序 RUB, acc=g gyr=dps) =="));
        serial.print(F("[DBG] total="));
        serial.print(raw_ch.total());
        serial.print(F(" held="));
        serial.println(raw_ch.count());
        serial.println(F("[DBG] # age_ms rax ray raz rgx rgy rgz"));
        const uint32_t raw_now_us = micros();
        for (int i = 0; i < n; ++i)
        {
          ImuRawSample s{};
          if (!raw_ch.byAge(static_cast<size_t>(i), s)) { break; }
          serial.print(F("[DBG] "));
          serial.print(i);
          serial.print(' ');
          serial.print((raw_now_us - s.stamp_us) / 1000U);
          for (int k = 0; k < 3; ++k) { serial.print(' '); serial.print(s.acc_g[k], 3); }
          for (int k = 0; k < 3; ++k) { serial.print(' '); serial.print(s.gyr_dps[k], 3); }
          serial.println();
        }
        serial.print(F("[DBG] processed acc="));
        serial.print(IMU_Packet.accelerometer_x, 4);
        serial.print('/');
        serial.print(IMU_Packet.accelerometer_y, 4);
        serial.print('/');
        serial.print(IMU_Packet.accelerometer_z, 4);
        serial.print(F(" m/s2 gyr="));
        serial.print(IMU_Packet.gyroscope_x * 57.2957795f, 3);
        serial.print('/');
        serial.print(IMU_Packet.gyroscope_y * 57.2957795f, 3);
        serial.print('/');
        serial.print(IMU_Packet.gyroscope_z * 57.2957795f, 3);
        serial.println(F(" dps (FRD)"));
      }
      else if (strcmp(line, "magraw") == 0)
      {
        // 磁力计轴向验证（移植自同源共轴 VTVL 2026-11-15 户外标定的
        // MAG_DEBUG_RAW 实践）：机头朝北、水平放置时读本行——
        //   判据① FRD ≈ 站点参考场（x 北主导、z 下主导，y≈H·sin(磁偏)）；
        //   判据② 倾角补偿航向 ≈ 0°（真北，含磁偏角补偿后）。
        // 若存在固定角度偏差 → MagMath.h 轴对齐表需修正；注意椭球拟合的软铁
        // 白化矩阵含不可观旋转（V^T），**更换标定参数后必须重新核对本判据**
        // （共轴实测曾因此多转 +90°）。只读命令，不改任何状态。
        float chip[3];
        const bool has_chip = magSensor.lastChipSample(chip);
        const MagSample mag_smp = magSensor.sampleFRD();
        serial.print(F("[DBG] == MAG raw == chip="));
        serial.print(magSensor.chipName());
        serial.print(F(" cal="));
        serial.print(magSensor.calValid() ? F("VALID") : F("NONE"));
        serial.print(F(" scale="));
        serial.print(magSensor.calParams().scale, 2);
        serial.println(F(" uT"));
        if (has_chip)
        {
          serial.print(F("[DBG] chip(uT) = "));
          serial.print(chip[0], 2);
          serial.print(F(", "));
          serial.print(chip[1], 2);
          serial.print(F(", "));
          serial.println(chip[2], 2);
        }
        else
        {
          serial.println(F("[DBG] chip: no sample yet"));
        }
        const float mag_norm = sqrtf(mag_smp.x * mag_smp.x + mag_smp.y * mag_smp.y +
                                     mag_smp.z * mag_smp.z);
        serial.print(F("[DBG] FRD(uT)  = "));
        serial.print(mag_smp.x, 2);
        serial.print(F(", "));
        serial.print(mag_smp.y, 2);
        serial.print(F(", "));
        serial.print(mag_smp.z, 2);
        serial.print(F("  |B|="));
        serial.print(mag_norm, 2);
        serial.print(F(" uT  seq="));
        serial.println(static_cast<unsigned long>(mag_smp.seq));
        serial.print(F("[DBG] ref(uT)  = "));
        serial.print(bfs::g_mag_reference.field_ut[0], 2);
        serial.print(F(", "));
        serial.print(bfs::g_mag_reference.field_ut[1], 2);
        serial.print(F(", "));
        serial.print(bfs::g_mag_reference.field_ut[2], 2);
        serial.print(F("  dec="));
        serial.print(bfs::g_mag_reference.declination_rad * 57.29577951308232f, 2);
        serial.println(F(" deg"));
        if (magSensor.calValid() && mag_smp.seq != 0U)
        {
          // 倾角补偿航向：只用 EKF roll/pitch，不依赖 EKF yaw（见 gate 头注）
          const Eigen::Vector3f mag_body(mag_smp.x, mag_smp.y, mag_smp.z);
          const Eigen::Vector3f mag_ref(bfs::g_mag_reference.field_ut[0],
                                        bfs::g_mag_reference.field_ut[1],
                                        bfs::g_mag_reference.field_ut[2]);
          const float yaw_est = bfs::magTiltCompensatedHeadingRad(
              mag_body, nav_ekf.roll_rad(), nav_ekf.pitch_rad(), mag_ref);
          serial.print(F("[DBG] yaw_est="));
          serial.print(yaw_est * 57.29577951308232f, 1);
          serial.print(F(" deg (真北; 机头朝北水平应≈0)  gate="));
          serial.println(bfs::magGateReasonName(
              static_cast<bfs::MagGateReason>(mag_status.last_gate_reason)));
        }
        else
        {
          serial.println(F("[DBG] yaw_est: n/a (未标定或无样本; 标定后复核轴向)"));
        }
      }
      else if (strcmp(line, "magdec") == 0 || strncmp(line, "magdec ", 7) == 0)
      {
        // 磁偏覆盖会改变三轴观测的参考方位，只允许上锁时设置。
        bool magdec_ok = true;
        if (line[6] == ' ')
        {
          if (g_is_unlocked)
          {
            magdec_ok = false;
            serial.println(F("[DBG] magdec: 请上锁后设置"));
          }
          else if (!bfs::magref::setDeclinationFromText(bfs::g_mag_reference, line + 7))
          {
            magdec_ok = false;
            serial.println(F("[DBG] magdec: 请输入 -90..90 deg 之间的有效角度（东偏为正）"));
          }
        }
        if (magdec_ok)
        {
          serial.print(F("[DBG] magdec_deg="));
          serial.print(bfs::g_mag_reference.declination_rad * 57.29577951308232f, 4);
          serial.print(F(" default_deg="));
          serial.print(bfs::kDefaultMagReference.declination_rad * 57.29577951308232f, 4);
          serial.print(F(" site_deg="));
          serial.print(bfs::g_mag_reference.site_lat_deg, 2);
          serial.print('/');
          serial.println(bfs::g_mag_reference.site_lon_deg, 2);
        }
      }
      else if (strcmp(line, "health") == 0)
      {
        // 一屏汇总：模式/IMU/气压/GNSS/EKF/Serial5 上行
        serial.println(F("[DBG] == HEALTH =="));
#ifdef BFS_UNIFIED_RUN_MODE
        reportRunMode(serial);
        if (run_mode::pilot()) {
          serial.print(F("[DBG] "));
          serial.println(pilot_hil::kMarker);
          serial.print(F("[DBG] pilot_uart8_fifo="));
          serial.println(pilot_hil::usbReady() ? 1 : 0);
        } else if (run_mode::automatic()) {
          serial.println(F("[DBG] COAX_RTL_BENCH_V4 PWM_DISABLED IGNITION_LOW"));
        }
#endif
        serial.print(F("[DBG] veh="));
// 机型标签必须与构建 env 一致，便于上板后一眼确认烧的是哪一型。
// 四种机型宏互斥（platformio.ini 里各自独立 env），单涵道优先判定。
#if defined(BFS_SINGLE_EDF_4VANE)
        serial.print(F("SingleEdf4Vane"));
#elif defined(BFS_COAXIAL_VTVL)
        serial.print(F("CoaxialVTVL"));
#elif defined(BFS_LIQUID_ROCKET)
        serial.print(F("LiquidRocket"));
#else
        serial.print(F("TandemVec"));
#endif
        serial.print(F(" mode="));
        serial.print(static_cast<int>(g_current_flight_mode));
        serial.print(F(" unlock="));
        serial.print(g_is_unlocked ? 1 : 0);
        serial.print(F(" uptime_s="));
        serial.println(millis() / 1000UL);
        // 2026-12-05：任务统计默认关闭，关闭时只报无条件维护的单拍最大耗时，
        // 不打印恒 0 的 CPU/窗口读数。
        if (!g_taskProfEnabled)
        {
          serial.print(F("[DBG] loop 统计关闭（DBG `prof on` 开启） max_pass_us="));
          serial.println(schedulerLoopMaxPassUs());
        }
        else
        {
          serial.print(F("[DBG] loop cpu_permille="));
          serial.print(schedulerCpuPermille());
          serial.print(F(" max_pass_us="));
          serial.print(schedulerLoopMaxPassUs());
          serial.print(F(" win_s="));
          serial.println(schedulerWindowMs() / 1000UL);
        }

        serial.print(F("[DBG] imu state="));
        serial.print(g_imu_health_state);
        serial.print(F(" flags=0x"));
        serial.print(g_imu_health_flags, HEX);
        serial.print(F(" rate="));
        serial.print(g_imu_health_sample_rate_hz, 1);
        serial.print(F("Hz cal="));
        serial.print(imuCalibrator.isCalibrated() ? 1 : 0);
        serial.print(F(" caln="));
        serial.print(imuCalibrator.diagSampleCount());
        serial.print(F(" calst="));
        serial.print(imuCalibrator.diagState());
        serial.print(F(" calv="));
        serial.print(imuCalibrator.diagAccVariance() * 1e6f, 3);
        // calg：角速度模长（dps）。静止判据第三条件，阈值 0.1。
        serial.print(F(" calg="));
        serial.print(imuCalibrator.diagGyroNorm() * 57.29578f, 4);

        serial.print(F(" gz_bias_dps="));
        serial.print(imuCalibrator.gyroBiasDps(2), 3);
        serial.print(F(" frz="));
        serial.print(g_imu_health_frozen_s, 2);
        serial.print(F(" drop="));
        serial.print(g_imu_health_no_sample_s, 2);
        serial.println(F("s"));

        serial.print(F("[DBG] link ano_skip="));
        serial.print(anoTelemetryTxSkipCount());
        serial.print(F(" proto_drop="));
        serial.print(AnoCom.txDropped());
        serial.print(F(" mav_skip="));
        serial.print(mavTelemetryTxSkipCount());
        serial.print(F(" elrs_skip="));
        serial.print(elrsTelemetryTxSkipCount());
        // 上行（遥控接收）字节层质量：帧数应随遥控包率线性增长；
        // rc_crc/rc_len/rc_ovf/rc_addr_err 非零说明无线丢包、420k 串口溢出或
        // 首字节地址不在 CRSF 设备表内；这些是 `elrs_skip`（下行）之外唯一能看见
        // 「接收方向坏了没」的指标。
        // rc_addr = 最后一条合法帧的首地址，用来核对地址白名单是否覆盖真实接收机；
        // ls_frames/ls_age_ms = 0x14 链路统计帧计数与年龄，LQ 冻结时 age 会一直涨。
        serial.print(F(" rc_frames="));
        serial.print(crsf.packetsIn());
        serial.print(F(" rc_ch="));
        serial.print(crsf.channelPackets());
        serial.print(F(" rc_crc="));
        serial.print(crsf.crcErrors());
        serial.print(F(" rc_len="));
        serial.print(crsf.lenErrors());
        serial.print(F(" rc_ovf="));
        serial.print(crsf.bufferResyncs());
        serial.print(F(" rc_addr=0x"));
        serial.print(crsf.lastFrameAddr(), HEX);
        serial.print(F(" rc_addr_err="));
        serial.print(crsf.addrErrors());
        const RcLinkDiagnostics rc = rcLinkDiagnostics();
        serial.print(F(" lq="));
        serial.print(rc.link_quality, 0);
        serial.print(F(" ls_frames="));
        serial.print(rc.stats_frames);
        serial.print(F(" ls_age_ms="));
        if (rc.last_stats_ms == 0)
        {
          serial.print(-1);
        }
        else
        {
          serial.print(millis() - rc.last_stats_ms);
        }
        serial.print(F(" nav_gap_max_ms="));
        serial.println(g_nav_gap_max_us / 1000.0f, 1);
        const auto &tx=elrsTxStats();
        serial.print(F("[DBG] elrs_tx batt="));serial.print(tx.battery);
        serial.print(F(" att="));serial.print(tx.attitude);
        serial.print(F(" baro="));serial.print(tx.baro);
        serial.print(F(" mode="));serial.print(tx.mode);
        serial.print(F(" gps="));serial.print(tx.gps);
        serial.print(F(" temp="));serial.print(tx.temp);
        serial.print(F(" bytes="));serial.print(tx.bytes);
        serial.print(F(" rc_mav_tx="));serial.print(rcMavTelemFrames());
        const auto *stats=crsf.getLinkStatistics();
        serial.print(F(" rf_mode="));serial.print(rc.stats_frames ? int(stats->rf_Mode) : -1);
        serial.print(F(" dlq_raw="));serial.println(rc.stats_frames ? int(stats->downlink_Link_quality) : -1);
        serial.print(F("[DBG] navstage pre/post/static/tail max_ms="));
        serial.print(g_nav_stage_max_us[0] / 1000.0f, 1); serial.print(F("/"));
        serial.print(g_nav_stage_max_us[1] / 1000.0f, 1); serial.print(F("/"));
        serial.print(g_nav_stage_max_us[2] / 1000.0f, 1); serial.print(F("/"));
        serial.println(g_nav_stage_max_us[3] / 1000.0f, 1);
        // 2026-12-05：navprof 改为按需采集（DBG `prof nav on`）。关闭时明确提示，
        // 不打印恒 0 的误导读数。
        if (!g_navProfEnabled)
        {
          serial.println(F("[DBG] navprof 关闭（DBG `prof nav on` 开启分段统计）"));
        }
        else
        {
          serial.print(F("[DBG] navprof tu_max_ms="));
          serial.print(g_nav_prof_tu_max_us / 1000.0f, 2);
          serial.print(F(" pos_max_ms="));
          serial.print(g_nav_prof_pos_max_us / 1000.0f, 2);
          serial.print(F(" gnss_max_ms="));
          serial.print(g_nav_prof_gnss_max_us / 1000.0f, 2);
          serial.print(F(" delay_max_ms="));
          serial.println(g_nav_prof_delay_max_us / 1000.0f, 2);
        }
#ifdef BFS_IMU_ISR_RING
        serial.print(F("[DBG] p1 ring_size="));
        serial.print(imuRingSize());
        // ★ 2026-11-11：IMU 采样→被消费的真实年龄（µs）。这是"控制用的陀螺
        //   数据有多旧"的直接度量——ring_size 只是瞬时长度，排空后会归零，
        //   看不出控制是否一直在吃落后一拍的旧样本。
        serial.print(F(" imu_age_us="));
        serial.print(imuLastSampleAgeUs());
        // FIFO 水位：均衡时应恒为 1；持续 >1 = 取数欠量、FIFO 积压（读到旧包）
        serial.print(F(" fifo_q="));
        serial.print(imuFifoPendingAvg());
        serial.print(F("/"));
        serial.print(imuFifoPendingMax());
        serial.print(F(" n="));
        serial.print(imuFifoPendingSamples());
        // 芯片时间戳帧间差分：核对 TMST_RESOL 与真实采样间隔（应≈1e6/实际ODR）
        serial.print(F(" dt_us="));
        serial.print(imuLastTsDeltaUs());
        serial.print(F(" ring_drop="));
        serial.print(imuRingDropCount());
        serial.print(F(" isr_empty="));
        serial.print(imuIsrEmptyCount());
        // ★ 2026-11-09 探针：isr_c(调用数)/isr_f(取帧数)/isr_bmax(单拍最多帧)
        //   drain_c(排空次数)/drain_f(处理帧数)/allow_avg(平均每拍允许帧)
        //   fus_avg/fus_max(单帧处理平均/最大耗时 µs)
        serial.print(F(" isr_c="));
        serial.print(imuIsrCallCount());
        serial.print(F(" isr_f="));
        serial.print(imuIsrFrameCount());
        serial.print(F(" isr_bmax="));
        serial.print(imuIsrBatchMax());
        serial.print(F(" drain_c="));
        serial.print(imuDrainCallCount());
        serial.print(F(" drain_f="));
        serial.print(imuDrainFrameCount());
        serial.print(F(" allow_avg="));
        serial.print(imuDrainAllowedAvg());
        serial.print(F(" fus_avg="));
        serial.print(imuFrameUsAvg());
        serial.print(F(" fus_max="));
        serial.print(imuFrameUsMax());
        serial.print(F(" trim=")); serial.print(imuTrimFrames());
        serial.print(F(" peak=")); serial.println(imuPeakDepth());
        // ★ 2026-11-09：用探针累计值做窗口差分，算**真实帧率**。
        //   既有 imu rate= 走 sample_count/dt，实测只反映排空调用频率（200Hz），
        //   不反映实际处理帧率——3.2kHz 下会误导判据。
        // real_hz 由 tools/verify_board.py 用 isr_f/isr_c 换算，固件侧不加算术。
#endif

        serial.print(F("[DBG] baro alt="));
        serial.print(baro_altitude, 2);
        serial.print(F("m est="));
        serial.print(estimated_height, 2);
        serial.print(F("m suspect="));
        serial.print(g_baro_health_suspect ? 1 : 0);
        serial.print(F(" p_hpa="));
        serial.print(pressure / 100.0f, 2);
        serial.print(F(" t_c="));
        serial.print(temperature, 2);
        serial.print(F(" flags=0x"));
        serial.print(g_baro_health_flags, HEX);
        // RTK 固定解期间气压高度观测被停用（BFS_BARO_OFF_ON_RTK_FIXED）。
        // 室外看到 fix=6 后此值为 1 即生效；室内/无差分时应为 0（气压在工作）。
        serial.print(F(" off_rtk="));
        serial.println(baro_off_rtk_active ? 1 : 0);

        const bfs::BaroSampleStatus baro_sample = baroSampleStatus();
        const bfs::AidSourceStatus &baro_aid = aid_tracker.status(bfs::AidSource::Baro);
        serial.print(F("[DBG] baro_obs samples="));
        serial.print(baro_sample.samples);
        serial.print(F(" sample_age_ms="));
        if (baro_sample.has_sample)
          serial.print(baro_sample.sampleAgeMs(millis()));
        else
          serial.print(F("n/a"));
        serial.print(F(" read="));
        if (baro_sample.attempted)
          serial.print(baro_sample.read_status);
        else
          serial.print(F("n/a"));
        serial.print(F(" attempts="));
        serial.print(baro_aid.attempt_count);
        serial.print(F(" fused="));
        serial.print(baro_aid.fuse_count);
        serial.print(F(" rejected="));
        serial.print(baro_aid.reject_count);
        serial.print(F(" innov_m=")); serial.print(baro_ekf_innovation_m, 3);
        serial.print(F(" nis_ratio=")); serial.print(baro_ekf_test_ratio, 3);
        serial.print(F(" init_ok=")); serial.print(baroDriverInitOk() ? 1 : 0);
        serial.print(F(" retry=")); serial.print(baroRetryAttemptCount());
        serial.print(F("/")); serial.println(baroRetryRecoveredCount());

        serial.print(F("[DBG] gnss fix="));
        serial.print(gnss_status.last_obs_fix_type, 0);
        serial.print(F(" sv="));
        serial.print(gnss_status.last_obs_num_sv, 0);
        serial.print(F(" hacc_m="));
        serial.print(gnss_status.last_obs_h_acc_m, 2);
        serial.print(F(" age_ms="));
        serial.print(gnss_status.last_measurement_age_s * 1000.0f, 0);
        serial.print(F(" pvt="));
        serial.print(ubx.nav_pvt_count());
        serial.print(F(" eoe="));
        serial.print(ubx.nav_eoe_count());
        serial.print(F(" q="));
        serial.print(gnss_status.pending_epoch_count);
        serial.print(F(" qovf="));
        serial.println(gnss_status.parser_queue_overflow_count);

        serial.print(F("[DBG] ekf rpy_deg="));
        serial.print(AHRS_Packet.Roll * 57.29578f, 2);
        serial.print(F("/"));
        serial.print(AHRS_Packet.Pitch * 57.29578f, 2);
        serial.print(F("/"));
        serial.print(AHRS_Packet.Heading * 57.29578f, 2);
        serial.print(F(" vel="));
        serial.print(INS_GNSS_Packet.velocity_north, 2);
        serial.print(F("/"));
        serial.print(INS_GNSS_Packet.velocity_east, 2);
        serial.print(F("/"));
        serial.print(INS_GNSS_Packet.velocity_down, 2);
        serial.print(F(" rel_ned="));
        serial.print(relative_north, 2);
        serial.print(F("/"));
        serial.print(relative_east, 2);
        serial.print(F("/"));
        serial.print(relative_down, 2);
        serial.print(F(" fake_origin="));
        serial.print(nav_initialized_with_fake_origin ? 1 : 0);
        serial.print(F(" conv="));
        serial.print(g_ekf_converged ? 1 : 0);
        serial.print(F(" conv_s="));
        serial.print(g_ekf_converged_s, 1);
        serial.print(F(" pos_sig="));
        serial.print(g_ekf_pos_sigma_m, 2);
        serial.print(F(" vel_sig="));
        serial.print(g_ekf_vel_sigma_mps, 2);
        serial.print(F(" tilt_sig="));
        serial.print(g_nav_tilt_sigma_deg, 2);
        serial.print(F(" down_rot_sig="));
        serial.print(nav_ekf.vertical_rotation_sigma_rad() * 57.29578f, 2);
        serial.print(F(" yaw_sig="));
        serial.print(nav_ekf.yaw_sigma_rad() * 57.29578f, 2);
        serial.print(F(" body_xy_sig="));
        serial.print(nav_ekf.body_xy_sigma_rad() * 57.29578f, 2);
        serial.print(F(" level_conv="));
        serial.println(g_ekf_level_hold_s >= 3.0f ? 1 : 0);

        serial.print(F("[DBG] uplink rx="));
        serial.print(g_guidance_rx_frames);
        serial.print(F(" bad="));
        serial.print(g_guidance_rx_bad);
        serial.print(F(" age_ms="));
        if (g_guidance_rx_last_ms == 0)
        {
          serial.print(-1);
        }
        else
        {
          serial.print(static_cast<uint32_t>(millis() - g_guidance_rx_last_ms));
        }
        serial.print(F(" txskip="));
        serial.println(g_posvel_tx_skipped);

        // 机载链路 MAVLink 模式（DBG `onboard mavlink` 打开后才有意义）
        serial.print(F("[DBG] onboard_mav proto="));
        serial.print(onboardName());
        serial.print(F(" tx="));
        serial.print(g_onboard_mav_tx_frames);
        serial.print(F(" txskip="));
        serial.print(g_onboard_mav_tx_skip);
        serial.print(F(" cmd="));
        serial.print(g_onboard_mav_rx_cmd);
        serial.print(F(" reject="));
        serial.print(g_onboard_mav_rx_reject);
        serial.print(F(" peer_age_ms="));
        if (s_onboard_peer_last_ms == 0)
        {
          serial.println(-1);
        }
        else
        {
          serial.println(static_cast<uint32_t>(millis() - s_onboard_peer_last_ms));
        }
      }
      else if (strncmp(line, "ubxcfg", 6) == 0) {
        if (g_is_unlocked) {
          serial.println(F("[DBG] 已解锁，拒绝执行 ubxcfg（保持飞控时序）"));
          return;
        }
        // UBX 接收机自动配置（重跑 / 状态查询 / 固化）
        //   ubxcfg          — 重跑配置（921600, 10Hz, 不固化）
        //   ubxcfg save     — 重跑并固化到接收机闪存
        //   ubxcfg status   — 打印上次配置结果
        // 飞行中禁止重跑接收机配置：ubxAutoConfig 含多轮波特率探测与 delay，
        // 最坏累计超过 IWDG 窗口（2.99 s），误发一条 DBG 命令即硬复位。
        // 只读的 status 放行；与同文件 flowdump / flash 分支的解锁门一致。
        if (g_is_unlocked && strcmp(line, "ubxcfg status") != 0)
        {
          serial.println(F("[DBG] ubxcfg refused while UNLOCKED (config blocks scheduler > IWDG window)"));
        }
        else if (strcmp(line, "ubxcfg status") == 0)
        {
          const UbxCfgResult &r = ubxLastCfgResult();
          serial.println(F("[DBG] == UBX 配置结果 =="));
          serial.print(F("[DBG] detect="));
          serial.print(r.detected ? F("YES") : F("NO"));
          serial.print(F(" baud="));
          serial.println(r.detected ? r.found_baud : 0);
          serial.print(F("[DBG] fast="));
          serial.print(r.fast_path ? F("YES") : F("NO"));
          serial.println(r.fast_path
                             ? F("（已是目标配置，本次未重发配置帧）")
                             : F("（走了全量配置）"));
          serial.print(F("[DBG] prt="));
          serial.print(r.prt_ok ? F("OK") : F("FAIL"));
          serial.print(F(" rate="));
          serial.print(r.rate_ok ? F("OK") : F("FAIL"));
          serial.print(F(" msg="));
          serial.print(r.msg_pvt_ok ? F("OK") : F("FAIL"));
          serial.print(F("/"));
          serial.print(r.msg_eoe_ok ? F("OK") : F("FAIL"));
          serial.print(F("/rtcm="));
          serial.print(r.msg_rtcm_ok ? F("OK") : F("NA"));
          serial.print(F(" val="));
          serial.print(r.valset_ok ? F("OK") : F("NA"));
          serial.print(F(" nav5="));
          serial.print(r.nav5_ok ? F("OK") : F("FAIL"));
          serial.print(F(" dyn="));
          if (r.nav5_dyn_readback == 0xFFU)
          {
            serial.print(F("NA"));
          }
          else
          {
            serial.print(r.nav5_dyn_readback);
          }
          serial.print(F(" gnss="));
          serial.print(r.gnss_ok ? F("OK") : F("FAIL"));
          serial.print(F(" sbas="));
          serial.print(r.sbas_ok ? F("OK") : F("FAIL"));
          serial.print(F(" save="));
          serial.print(r.save_ok ? F("OK") : F("FAIL"));
          serial.print(F(" verify="));
          serial.print(r.verify_ok ? F("OK") : F("FAIL"));
          serial.print(F(" 帧="));
          serial.print(r.cfg_frames_sent);
          serial.print(F(" ack="));
          serial.println(r.cfg_acks_received);
        }
        else if (strcmp(line, "ubxcfg monver") == 0)
        {
          char sw[31] = {0};
          char hw[11] = {0};
          char pv[16] = {0};
          char ant[32] = {0};
          if (ubxQueryMonVer(gpsSerialPort, sw, sizeof(sw), hw, sizeof(hw),
                             pv, sizeof(pv), ant, sizeof(ant)))
          {
            serial.print(F("[DBG] MON-VER sw="));
            serial.println(sw);
            serial.print(F("[DBG] MON-VER hw="));
            serial.println(hw);
            serial.print(F("[DBG] MON-VER protver="));
            serial.println(pv);
            serial.print(F("[DBG] MON-VER antsuperv="));
            serial.println(ant);
          }
          else
          {
            serial.println(F("[DBG] MON-VER 无响应（GNSS 未上电/波特率/协议？）"));
          }
        }
        else if (strcmp(line, "ubxcfg rst") == 0)
        {
          serial.println(F("[DBG] UBX GNSS 软复位..."));
          ubxResetReceiver(gpsSerialPort);
        }
        else if (strncmp(line, "ubxcfg msg ", 11) == 0) {
          // 消息输出速率（CFG-MSG）：NMEA 句（class 0xF0）或 UBX 诊断消息（class 0x01）
          //   ubxcfg msg <nmea句名|ubx消息名> <rate|off>
          //   NMEA 句名：gga|rmc|gsa|gsv|vtg|gll|zda|gns|gst|grs|gbs|dtm|txt|vlw
          //   UBX 消息名：pvt|eoe|dop|sat|status|svin|timegps
          char name[8] = {0};
          int rate = 0;
          const int n = sscanf(line + 11, "%7s %d", name, &rate);
          uint8_t final_rate = 0;
          bool rate_ok = true;
          if (n == 1 && strcmp(name, "off") == 0)
          {
            final_rate = 0;  // off = rate 0
          }
          else if (n == 2 && rate >= 0 && rate <= 127)
          {
            final_rate = (uint8_t)rate;
          }
          else
          {
            rate_ok = false;
          }
          if (rate_ok)
          {
            static const struct { const char *n; uint8_t cls; uint8_t id; } kMsgs[] = {
              // NMEA 句（class 0xF0）
              {"gga", 0xF0, UBX_NMEA_GGA}, {"gll", 0xF0, UBX_NMEA_GLL},
              {"gsa", 0xF0, UBX_NMEA_GSA}, {"gsv", 0xF0, UBX_NMEA_GSV},
              {"rmc", 0xF0, UBX_NMEA_RMC}, {"vtg", 0xF0, UBX_NMEA_VTG},
              {"grs", 0xF0, UBX_NMEA_GRS}, {"gst", 0xF0, UBX_NMEA_GST},
              {"zda", 0xF0, UBX_NMEA_ZDA}, {"gbs", 0xF0, UBX_NMEA_GBS},
              {"dtm", 0xF0, UBX_NMEA_DTM}, {"gns", 0xF0, UBX_NMEA_GNS},
              {"vlw", 0xF0, UBX_NMEA_VLW}, {"txt", 0xF0, UBX_NMEA_TXT},
              // UBX 诊断消息（class 0x01；诊断定位质量用）
              {"pvt", 0x01, 0x07}, {"eoe", 0x01, 0x61}, {"dop", 0x01, 0x04},
              {"sat", 0x01, 0x35}, {"status", 0x01, 0x03}, {"svin", 0x01, 0x3B},
              {"timegps", 0x01, 0x20},
            };
            int cls = -1, id = -1;
            for (const auto &m : kMsgs)
            {
              if (strcmp(m.n, name) == 0) { cls = m.cls; id = m.id; break; }
            }
            if (cls < 0)
            {
              serial.println(F("[DBG] usage: ubxcfg msg <gga|rmc|gsa|gsv|vtg|gll|zda|gns|gst|grs|gbs|dtm|txt|vlw|pvt|eoe|dop|sat|status|svin|timegps> <rate|off>"));
            }
            else
            {
              serial.print(F("[DBG] msg "));
              serial.print(name);
              serial.print(F(" rate="));
              serial.println(final_rate);
              ubxMsgRateConfig(gpsSerialPort, (uint8_t)cls, (uint8_t)id, final_rate);
            }
          }
          else
          {
            serial.println(F("[DBG] usage: ubxcfg msg <gga|rmc|gsa|gsv|vtg|gll|zda|gns|gst|grs|gbs|dtm|txt|vlw|pvt|eoe|dop|sat|status|svin|timegps> <rate|off>"));
          }
        }
        else if (strncmp(line, "ubxcfg core", 11) == 0) {
          // 一键最小 NMEA 集：GGA+RMC+GSA 开/关（1Hz）
          if (strcmp(line, "ubxcfg core on") == 0)
          {
            ubxMsgRateConfig(gpsSerialPort, 0xF0, UBX_NMEA_GGA, 1);
            ubxMsgRateConfig(gpsSerialPort, 0xF0, UBX_NMEA_RMC, 1);
            ubxMsgRateConfig(gpsSerialPort, 0xF0, UBX_NMEA_GSA, 1);
            serial.println(F("[DBG] NMEA core (GGA/RMC/GSA) @1Hz ON"));
          }
          else if (strcmp(line, "ubxcfg core off") == 0)
          {
            ubxMsgRateConfig(gpsSerialPort, 0xF0, UBX_NMEA_GGA, 0);
            ubxMsgRateConfig(gpsSerialPort, 0xF0, UBX_NMEA_RMC, 0);
            ubxMsgRateConfig(gpsSerialPort, 0xF0, UBX_NMEA_GSA, 0);
            serial.println(F("[DBG] NMEA core (GGA/RMC/GSA) OFF"));
          }
          else
          {
            serial.println(F("[DBG] usage: ubxcfg core <on|off>"));
          }
        }
        else if (strncmp(line, "ubxcfg nmver ", 13) == 0) {
          // NMEA 版本（CFG-NMEA）：23=2.3 / 40=4.0 / 41=4.1 / 410=4.10 / 411=4.11
          int v = 0;
          if (sscanf(line + 13, "%d", &v) == 1)
          {
            uint8_t enc = 0;
            if (v == 23) enc = 0x23;
            else if (v == 40) enc = 0x40;
            else if (v == 41) enc = 0x41;
            else if (v == 410) enc = 0x4A;
            else if (v == 411) enc = 0x4B;
            if (enc == 0)
            {
              serial.println(F("[DBG] usage: ubxcfg nmver <23|40|41|410|411>"));
            }
            else
            {
              serial.print(F("[DBG] NMEA version="));
              serial.println(v);
              ubxNmeaVersionConfig(gpsSerialPort, enc);
            }
          }
          else
          {
            serial.println(F("[DBG] usage: ubxcfg nmver <23|40|41|410|411>"));
          }
        }
        else if (strncmp(line, "ubxcfg nmtalker ", 16) == 0) {
          // 主 talker ID（CFG-NMEA）：none=不覆盖默认
          const char *t = line + 16;
          uint8_t tid = 0;
          if (strcmp(t, "gp") == 0) tid = NMEA_TALKER_GP;
          else if (strcmp(t, "gl") == 0) tid = NMEA_TALKER_GL;
          else if (strcmp(t, "gn") == 0) tid = NMEA_TALKER_GN;
          else if (strcmp(t, "ga") == 0) tid = NMEA_TALKER_GA;
          else if (strcmp(t, "gb") == 0) tid = NMEA_TALKER_GB;
          else if (strcmp(t, "none") == 0) tid = NMEA_TALKER_DEFAULT;
          if (tid == NMEA_TALKER_DEFAULT && strcmp(t, "none") != 0)
          {
            serial.println(F("[DBG] usage: ubxcfg nmtalker <gp|gl|gn|ga|gb|none>"));
          }
          else
          {
            serial.print(F("[DBG] NMEA main talker="));
            serial.println(t);
            ubxNmeaTalkerConfig(gpsSerialPort, tid);
          }
        }
        else if (strncmp(line, "ubxcfg nmfilter ", 16) == 0) {
          // NMEA 输出滤波（CFG-NMEA）：off=全量输出，on=位置/时间/日期变化才输出
          const char *f = line + 16;
          if (strcmp(f, "on") == 0)
          {
            ubxNmeaFilterConfig(gpsSerialPort, NMEA_FILTER_POS | NMEA_FILTER_MSK |
                                           NMEA_FILTER_TIME | NMEA_FILTER_DATE);
            serial.println(F("[DBG] NMEA filter ON (pos/msk/time/date)"));
          }
          else if (strcmp(f, "off") == 0)
          {
            ubxNmeaFilterConfig(gpsSerialPort, 0);
            serial.println(F("[DBG] NMEA filter OFF (full output)"));
          }
          else
          {
            serial.println(F("[DBG] usage: ubxcfg nmfilter <on|off>"));
          }
        }
        else if (strncmp(line, "ubxcfg nav5", 11) == 0) {
          // 导航引擎参数（CFG-NAV5 读改写，mask 按需置位；2026-08-09 修复原 mask 错位）
          //   ubxcfg nav5 dyn <2|4>     — 动态模型（2=Airborne<2g, 4=Airborne<4g）
          //   ubxcfg nav5 fix <0|1|2>   — 定位模式（0=2D, 1=3D, 2=auto）
          //   ubxcfg nav5 elev <0-90>   — 最低仰角（城市峡谷抬高滤多径）
          //   ubxcfg nav5 pdop <0-100>  — pDOP 定位门限（单位 0.1，如 50=5.0）
          int v = -1;
          int arg = -1;
          // ★2026-11-19 修复：line+11 指向 " dyn 2"（带前导空格），而 sscanf 的
          //   格式串以字面量 'dyn' 开头——字面量不跳前导空白，所以四个子命令
          //   以前全部落到 usage 分支、从未生效过。先跳过空格再解析。
          const char *nav5_args = line + 11;
          while (*nav5_args == ' ')
          {
            ++nav5_args;
          }
          if (strcmp(nav5_args, "show") == 0)
          {
            // 读回 NAV5 关键字段：证明写入真的落到目标字节，而不是只看 ACK
            UbxNav5Status st = {};
            if (!ubxQueryNav5Config(gpsSerialPort, &st))
            {
              serial.println(F("[DBG] CFG-NAV5 readback FAIL"));
            }
            else
            {
              serial.print(F("[DBG] NAV5 dyn="));
              serial.print(st.dyn_model);
              serial.print(F(" fix="));
              serial.print(st.fix_mode);
              serial.print(F(" minElev="));
              serial.print(st.min_elev);
              serial.print(F(" pdop="));
              serial.print(st.pdop / 10.0f, 1);
              serial.print(F(" trk="));
              serial.println(st.dyn_model == 6   ? F("Airborne<1g")
                              : st.dyn_model == 7 ? F("Airborne<2g")
                              : st.dyn_model == 8 ? F("Airborne<4g")
                              : st.dyn_model == 4 ? F("Automotive")
                              : st.dyn_model == 3 ? F("Pedestrian")
                                                  : F("Other"));
            }
          }
          else if (sscanf(nav5_args, "dyn %d", &v) == 1 && (v == 2 || v == 4))
          {
            serial.print(F("[DBG] NAV5 dynModel=Airborne<"));
            serial.print(v);
            serial.println(F("g"));
            ubxNav5Config(gpsSerialPort, v, -1, -1, -1);
          }
          else if (sscanf(nav5_args, "fix %d", &v) == 1 && v >= 0 && v <= 2)
          {
            serial.print(F("[DBG] NAV5 fixMode="));
            serial.println(v);
            ubxNav5Config(gpsSerialPort, 0, v, -1, -1);
          }
          else if (sscanf(nav5_args, "elev %d", &v) == 1 && v >= 0 && v <= 90)
          {
            serial.print(F("[DBG] NAV5 minElev="));
            serial.println(v);
            ubxNav5Config(gpsSerialPort, 0, -1, v, -1);
          }
          else if (sscanf(nav5_args, "pdop %d", &arg) == 1 && arg >= 0 && arg <= 100)
          {
            serial.print(F("[DBG] NAV5 pDOP thresh="));
            serial.print(arg);
            serial.println(F(" (x0.1)"));
            ubxNav5Config(gpsSerialPort, 0, -1, -1, arg);
          }
          else
          {
            serial.println(F("[DBG] usage: ubxcfg nav5 <dyn 2|4|fix 0|1|2|elev 0-90|pdop 0-100>"));
          }
        }
        else if (strncmp(line, "ubxcfg itfm", 11) == 0) {
          // CW 干扰检测（CFG-ITFM）：城市/图传频段干扰导致定位漂移时诊断用
          if (strcmp(line, "ubxcfg itfm on") == 0)
          {
            ubxItfmConfig(gpsSerialPort, true);
            serial.println(F("[DBG] ITFM interference detection ON"));
          }
          else if (strcmp(line, "ubxcfg itfm off") == 0)
          {
            ubxItfmConfig(gpsSerialPort, false);
            serial.println(F("[DBG] ITFM interference detection OFF"));
          }
          else
          {
            serial.println(F("[DBG] usage: ubxcfg itfm <on|off>"));
          }
        }
        else if (strcmp(line, "ubxcfg ant") == 0) {
          // 天线状态查询（CFG-ANT 纯读）：status 低2位 0=INIT 1=UNKNOWN 2=OK 3=SHORT/OPEN
          uint8_t ant[4];
          if (ubxAntStatusQuery(gpsSerialPort, ant))
          {
            const uint8_t st = ant[2] & 0x03;
            serial.print(F("[DBG] antenna: "));
            serial.println(st == 0 ? F("INIT") : st == 1 ? F("UNKNOWN")
                            : st == 2 ? F("OK") : F("SHORT/OPEN"));
            serial.print(F("[DBG]   config=0x"));
            serial.print(ant[0], HEX);
            serial.print(ant[1], HEX);
            serial.print(F(" status=0x"));
            serial.print(ant[2], HEX);
            serial.println(ant[3], HEX);
          }
          else
          {
            serial.println(F("[DBG] antenna: no CFG-ANT response (unsupported?)"));
          }
        }
        else if (strcmp(line, "ubxcfg gnss") == 0) {
          // 读回六星座使能（CFG-VALGET/CFG-SIGNAL-*_ENA，非废弃的 CFG-GNSS）
          static const char *const kNames[6] = {"GPS", "SBAS", "GAL", "BDS", "QZSS", "GLO"};
          uint8_t en[6] = {0};
          if (!ubxQuerySignalEnable(gpsSerialPort, en))
          {
            serial.println(F("[DBG] CFG-SIGNAL readback FAIL"));
          }
          else
          {
            serial.println(F("[DBG] CFG-SIGNAL (CFG-VALGET, RAM):"));
            for (uint8_t i = 0; i < 6; ++i)
            {
              serial.print(F("[DBG]   "));
              serial.print(kNames[i]);
              serial.print(F(" en="));
              serial.println(en[i]);
            }
            // 附带 CFG-GNSS 的通道分配（legacy 只读诊断）
            uint8_t buf[64];
            uint16_t n = 0;
            if (ubxQueryGnssConfig(gpsSerialPort, buf, sizeof(buf), &n) && n >= 8)
            {
              serial.print(F("[DBG] legacy CFG-GNSS trkUse="));
              serial.println(buf[2]);
              const uint8_t blocks = buf[3];
              for (uint8_t i = 0; i < blocks && ubxCfgGnss::blockFits(i, n); ++i)
              {
                const uint8_t *b = buf + ubxCfgGnss::blockOffset(i);
                const uint8_t gid = b[ubxCfgGnss::kOffGnssId];
                const char *nm = "?";
                switch (gid)
                {
                  case 0: nm = "GPS"; break;
                  case 1: nm = "SBAS"; break;
                  case 2: nm = "GAL"; break;
                  case 3: nm = "BDS"; break;
                  case 5: nm = "QZSS"; break;
                  case 6: nm = "GLO"; break;
                  default: break;
                }
                serial.print(F("[DBG]   "));
                serial.print(nm);
                serial.print(F(" res="));
                serial.print(b[ubxCfgGnss::kOffResTrkCh]);
                serial.print(F(" max="));
                serial.println(b[ubxCfgGnss::kOffMaxTrkCh]);
              }
            }
          }
        }
        else if (strncmp(line, "ubxcfg gnssen", 13) == 0) {
          // ubxcfg gnssen <id> <on|off>：开关某个星座的跟踪使能（CFG-GNSS）
          int id = -1;
          char st[8] = {0};
          if (sscanf(line + 13, "%d %7s", &id, st) == 2 && id >= 0 && id <= 7)
          {
            bool want = false;
            bool valid = true;
            if (strcmp(st, "on") == 0) want = true;
            else if (strcmp(st, "off") == 0) want = false;
            else valid = false;
            if (!valid)
            {
              serial.println(F("[DBG] usage: ubxcfg gnssen <id> <on|off>"));
            }
            else
            {
              const bool ok = ubxSetGnssEnable(gpsSerialPort, (uint8_t)id, want);
              serial.print(F("[DBG] gnssen id="));
              serial.print(id);
              serial.print(F(" want="));
              serial.print(want ? 1 : 0);
              serial.print(F(" ack="));
              serial.print(ok ? F("OK") : F("NG"));
              uint8_t en[6] = {0};
              uint8_t rb_en = 0xFF;
              int slot = -1;
              switch (id)
              {
                case 0: slot = 0; break;
                case 1: slot = 1; break;
                case 2: slot = 2; break;
                case 3: slot = 3; break;
                case 5: slot = 4; break;
                case 6: slot = 5; break;
                default: break;
              }
              if (slot >= 0 && ubxQuerySignalEnable(gpsSerialPort, en))
              {
                rb_en = en[slot];
              }
              serial.print(F(" readback="));
              if (rb_en == 0xFF) serial.println(F("NA"));
              else serial.println(rb_en);
            }
          }
          else
          {
            serial.println(F("[DBG] usage: ubxcfg gnssen <id 0-7> <on|off>"));
          }
        }
        else if (strncmp(line, "ubxcfg valget", 13) == 0) {
          // ubxcfg valget <hexkey> [u2]：用 CFG-VALGET 读任意配置项，
          // 用于交叉验证 legacy CFG-* 写入是否与新接口读回一致
          unsigned int key = 0;
          char kind[4] = {0};
          const int cnt = sscanf(line + 13, "%x %3s", &key, kind);
          if (cnt >= 1 && key != 0)
          {
            if (cnt == 2 && strcmp(kind, "u2") == 0)
            {
              uint16_t u2 = 0;
              if (ubxValGetU2(gpsSerialPort, (uint32_t)key, &u2))
              {
                serial.print(F("[DBG] valget key=0x"));
                serial.print((uint32_t)key, HEX);
                serial.print(F(" u2="));
                serial.println(u2);
              }
              else
              {
                serial.println(F("[DBG] valget FAIL"));
              }
            }
            else
            {
              uint8_t b = 0;
              if (ubxValGetByte(gpsSerialPort, (uint32_t)key, &b))
              {
                serial.print(F("[DBG] valget key=0x"));
                serial.print((uint32_t)key, HEX);
                serial.print(F(" u1="));
                serial.println(b);
              }
              else
              {
                serial.println(F("[DBG] valget FAIL"));
              }
            }
          }
          else
          {
            serial.println(F("[DBG] usage: ubxcfg valget <hexkey> [u2]"));
          }
        }
        else if (strncmp(line, "ubxcfg valset", 13) == 0) {
          // ubxcfg valset <hexkey> <value>：用 CFG-VALSET 写任意 L 型配置项，
          // 写后立即 VALGET 回读确认（ACK 不等于采纳）
          unsigned int key = 0;
          int val = -1;
          if (sscanf(line + 13, "%x %d", &key, &val) == 2 && key != 0 && val >= 0 && val <= 255)
          {
            const bool ok = ubxValSetByte(gpsSerialPort, (uint32_t)key, (uint8_t)val);
            serial.print(F("[DBG] valset key=0x"));
            serial.print((uint32_t)key, HEX);
            serial.print(F(" want="));
            serial.print(val);
            serial.print(F(" ack="));
            serial.print(ok ? F("OK") : F("NG"));
            uint8_t rb = 0xFF;
            if (ubxValGetByte(gpsSerialPort, (uint32_t)key, &rb))
            {
              serial.print(F(" readback="));
              serial.println(rb);
            }
            else
            {
              serial.println(F(" readback=FAIL"));
            }
          }
          else
          {
            serial.println(F("[DBG] usage: ubxcfg valset <hexkey> <0-255>"));
          }
        }
        else if (strncmp(line, "ubxcfg proto ", 13) == 0) {
          // 串口输出协议掩码（CFG-PRT）：ubx=UBX-only, nmea=NMEA-only, both=UBX+NMEA
          const char *p = line + 13;
          uint8_t mask = 0;
          if (strcmp(p, "ubx") == 0) mask = 1;
          else if (strcmp(p, "nmea") == 0) mask = 2;
          else if (strcmp(p, "both") == 0) mask = 3;
          if (mask == 0)
          {
            serial.println(F("[DBG] usage: ubxcfg proto <ubx|nmea|both>"));
          }
          else
          {
            serial.print(F("[DBG] outProtoMask="));
            serial.println(mask);
            ubxProtoOutputConfig(gpsSerialPort, mask);
          }
        }
        else
        {
          // ubxcfg         — 默认配置重跑（UBX-only, 921600, 10Hz, 不固化）
          // ubxcfg save    — 重跑并固化到接收机闪存
          // ubxcfg nmea    — 重跑（输出 UBX+NMEA 混合，调试观测用）
          const bool persist = (strcmp(line, "ubxcfg save") == 0);
          const bool nmea = (strcmp(line, "ubxcfg nmea") == 0);
          serial.println(F("[DBG] UBX 自动配置运行中..."));
          UbxConfigOptions o = kUbxDefaultCfg;
          o.persist = persist;
          o.nmea_out = nmea;
          ubxAutoConfig(gpsSerialPort, &o);
          serial.println(F("[DBG] 配置完成，用 'ubxcfg status' 查看"));
        }
      }
      else if (strcmp(line, "gpsproto") == 0 || strncmp(line, "gpsproto ", 9) == 0) {
        // GNSS 协议模式查看/切换（库内双协议，2026-08-09）
        //   gpsproto                    — 查看当前协议 + NMEA 备用链路状态
        //   gpsproto <ubx|nmea|auto>    — 切换解析协议（不碰串口波特率）
        //   gpsproto <ubx|nmea|auto> <baud> — 切换并同步重设串口波特率
        char proto[8] = {0};
        int32_t baud = 0;
        const int n = sscanf(line, "gpsproto %7s %ld", proto, &baud);
        if (n == 1 || n == 2)
        {
          bfs::Ubx::GpsProtocol p = bfs::Ubx::GpsProtocol::kAuto;
          bool valid_proto = true;
          if (strcmp(proto, "ubx") == 0)
            p = bfs::Ubx::GpsProtocol::kUbx;
          else if (strcmp(proto, "nmea") == 0)
            p = bfs::Ubx::GpsProtocol::kNmea;
          else if (strcmp(proto, "auto") == 0)
            p = bfs::Ubx::GpsProtocol::kAuto;
          else
            valid_proto = false;
          if (!valid_proto)
          {
            serial.println(F("[DBG] usage: gpsproto <ubx|nmea|auto> [baud]"));
          }
          else if (n == 2 && baud > 0)
          {
            // 协议库 SwitchProtocol 只负责 begin+flush；GNSS 必须经统一入口，
            // 否则这次 begin 会再次清掉 FIFO 并恢复默认中断优先级。
            ubx.SetProtocol(p);
            (void)ubxGnssSerialBegin(gpsSerialPort, static_cast<uint32_t>(baud));
            gpsSerialPort.flush();
            serial.print(F("[DBG] protocol="));
            serial.print(proto);
            serial.print(F(" baud="));
            serial.println(baud);
          }
          else
          {
            ubx.SetProtocol(p);
            serial.print(F("[DBG] protocol="));
            serial.println(proto);
          }
        }
        else
        {
          // n==0：无参数，显示当前协议与 NMEA 状态
          const char *pname =
              (ubx.protocol() == bfs::Ubx::GpsProtocol::kUbx)   ? "UBX"
              : (ubx.protocol() == bfs::Ubx::GpsProtocol::kNmea) ? "NMEA"
                                                                 : "AUTO";
          const uint32_t age_ms = (ubx.nmea_last_fix_ms() != 0)
                                      ? (millis() - ubx.nmea_last_fix_ms())
                                      : 0;
          serial.print(F("[DBG] protocol="));
          serial.println(pname);
          serial.print(F("[DBG] nmea_valid="));
          serial.print(ubx.nmea_valid() ? F("YES") : F("NO"));
          serial.print(F(" fix="));
          serial.print(ubx.nmea_fix());
          serial.print(F(" sv="));
          serial.print(ubx.nmea_num_sv());
          serial.print(F(" hdop="));
          serial.print(ubx.nmea_hdop());
          serial.print(F(" pdop="));
          serial.print(ubx.nmea_pdop());
          serial.print(F(" vdop="));
          serial.print(ubx.nmea_vdop());
          serial.print(F(" age_ms="));
          serial.print(age_ms);
          serial.print(F(" sent="));
          serial.print(ubx.nmea_sentence_count());
          serial.print(F(" (gga="));
          serial.print(ubx.nmea_gga_count());
          serial.print(F(" rmc="));
          serial.print(ubx.nmea_rmc_count());
          serial.print(F(" gsa="));
          serial.print(ubx.nmea_gsa_count());
          serial.print(F(" gns="));
          serial.print(ubx.nmea_gns_count());
          serial.print(F(" gsv="));
          serial.print(ubx.nmea_gsv_count());
          serial.print(F("/"));
          serial.print(ubx.nmea_gsv_total_sats());
          serial.print(F("/"));
          serial.print(ubx.nmea_gsv_max_snr(), 0);
          serial.print(F(" unk="));
          serial.print(ubx.nmea_unknown_count());
          serial.print(F(") bad_ck="));
          serial.print(ubx.nmea_bad_checksum_count());
          serial.print(F(" ovf="));
          serial.print(ubx.nmea_overflow_count());
          serial.print(F(" fused="));
          serial.print(ubx.nmea_epoch_count());
          serial.print(F(" backoff_ms="));
          serial.print(ubx.nmea_ubx_backoff_ms());
          serial.print(F(" fix_to="));
          serial.println(ubx.nmea_fix_timeout_ms());
        }
      }
      else if (strcmp(line, "nmea") == 0) {
        // NMEA 备用链路状态快捷查看（同 gpsproto 无参的 NMEA 部分）
        const uint32_t age_ms =
            (ubx.nmea_last_fix_ms() != 0) ? (millis() - ubx.nmea_last_fix_ms()) : 0;
        serial.print(F("[DBG] == NMEA 备用 GNSS =="));
        serial.println(ubx.nmea_valid() ? F(" (valid)") : F(" (no fix)"));
        serial.print(F("[DBG] fix="));
        serial.print(ubx.nmea_fix());
        serial.print(F(" sv="));
        serial.print(ubx.nmea_num_sv());
        serial.print(F(" hdop="));
        serial.print(ubx.nmea_hdop());
        serial.print(F(" age_ms="));
        serial.print(age_ms);
        serial.print(F(" sentences="));
        serial.print(ubx.nmea_sentence_count());
        serial.print(F(" bad_ck="));
        serial.print(ubx.nmea_bad_checksum_count());
        serial.print(F(" fused="));
        serial.println(ubx.nmea_epoch_count());
        serial.print(F("[DBG] lat="));
        serial.print(ubx.nmea_lat_rad() * RAD_TO_DEG, 7);
        serial.print(F(" lon="));
        serial.print(ubx.nmea_lon_rad() * RAD_TO_DEG, 7);
        serial.print(F(" alt="));
        serial.print(ubx.nmea_alt_wgs84_m());
        serial.print(F(" vn="));
        serial.print(ubx.nmea_vel_n_mps());
        serial.print(F(" ve="));
        serial.println(ubx.nmea_vel_e_mps());
      }
      else if (strcmp(line, "id") == 0) {
        // 在线辨识（纯观测）：b=I名义/I实际、扰动d、激励标志、建议Kp、CG偏移
        // 飞完标定动作后读取：b<1 → 实际惯量>名义（或集总增益偏小）→ 按建议Kp调整
        serial.println(F("[DBG] == 在线辨识 =="));
        serial.println(F("[DBG] 轴  b=I名义/I实际   d(rad/s²)  激励  建议Kp"));
        const char *axes[3] = {"R", "P", "Y"};
        for (int i = 0; i < 3; i++)
        {
          serial.print(F("[DBG] "));
          serial.print(axes[i]);
          serial.print(F("   "));
          serial.print(id_b_est[i], 4);
          serial.print(F("        "));
          serial.print(id_d_est[i], 3);
          serial.print(F("     "));
          serial.print(id_excited[i] ? F("是") : F("否"));
          serial.print(F("    "));
          serial.println(id_kp_suggest[i], 4);
        }
        serial.print(F("[DBG] CG偏移="));
        serial.print(id_cg_mm, 1);
        serial.println(F("mm"));
      }
      else if (strncmp(line, "ver", 3) == 0) {
        serial.println(F("[DBG] TandemVec FCS debug console"));
        serial.print(F("[DBG] F_CPU="));
        serial.println(F_CPU);
        // 2026-12-05：加编译时间戳——烧了两版分不清哪个是常事，这一行直接给答案
        serial.print(F("[DBG] build="));
        serial.print(F(__DATE__));
        serial.print(' ');
        serial.println(F(__TIME__));
      }
      else if (strncmp(line, "rstcause", 8) == 0) {
        // 2026-12-05：复位原因。之前只能看到"板子重启了"，分不清上电/看门狗/软件复位。
        // 读 RCC->CSR 的复位标志位，读完清标志（RMVF），保证下次复位读到的是新的。
        const uint32_t rsr = RCC->RSR;
        serial.print(F("[DBG] RCC_RSR=0x"));
        serial.println(rsr, HEX);
        serial.print(F("[DBG] 复位源: "));
        if (rsr & RCC_RSR_PORRSTF) serial.print(F("上电 "));
        if (rsr & RCC_RSR_BORRSTF) serial.print(F("欠压 "));
        if (rsr & RCC_RSR_PINRSTF) serial.print(F("复位引脚 "));
        if (rsr & RCC_RSR_SFTRSTF) serial.print(F("软件复位 "));
        if (rsr & RCC_RSR_IWDG1RSTF) serial.print(F("独立看门狗 "));
        if (rsr & RCC_RSR_WWDG1RSTF) serial.print(F("窗口看门狗 "));
        if (rsr & RCC_RSR_LPWRRSTF) serial.print(F("低功耗复位 "));
        serial.println();
        RCC->RSR |= RCC_RSR_RMVF;
      }
      else if (strncmp(line, "crash", 5) == 0)
      {
        // 2026-12-05：HardFault 崩溃现场（RTC 备份寄存器，复位后保留）。
        // test 会故意触发总线错误并复位，仅在地面、未解锁时允许。
        const char *csub = line + 5;
        while (*csub == ' ')
        {
          ++csub;
        }
        if (strncmp(csub, "clear", 5) == 0)
        {
          crashlog::clear();
          serial.println(F("[DBG] crash record cleared"));
          return;
        }
        if (strncmp(csub, "test", 4) == 0)
        {
          if (g_is_unlocked)
          {
            serial.println(F("[DBG] 已解锁，拒绝触发测试崩溃"));
            return;
          }
          serial.println(F("[DBG] 故意触发 HardFault，板子将复位，随后读 crash 查看记录"));
          serial.flush();
          delay(50);
          // 0xFFFFFFFF 无映射，必然总线错误 → HardFault
          *(volatile uint32_t *)0xFFFFFFFFUL = 0xDEADBEEFUL;
          return;
        }
        crashlog::CrashRecord cr;
        if (!crashlog::load(cr))
        {
          serial.println(F("[DBG] 无崩溃记录（上次启动以来正常）"));
          return;
        }
        serial.print(F("[DBG] 上次崩溃: PC=0x"));
        serial.print(cr.pc, HEX);
        serial.print(F(" LR=0x"));
        serial.print(cr.lr, HEX);
        serial.print(F(" xPSR=0x"));
        serial.println(cr.psr, HEX);
        serial.print(F("[DBG] CFSR=0x"));
        serial.print(cr.cfsr, HEX);
        serial.print(F(" HFSR=0x"));
        serial.print(cr.hfsr, HEX);
        serial.print(F(" BFAR=0x"));
        serial.print(cr.bfar, HEX);
        serial.print(F(" MMFAR=0x"));
        serial.println(cr.mfar, HEX);
        serial.print(F("[DBG] 解读: "));
        if (cr.cfsr & (1u << 9)) serial.print(F("精确总线错误 "));
        if (cr.cfsr & (1u << 10)) serial.print(F("非精确总线错误 "));
        if (cr.cfsr & (1u << 0)) serial.print(F("取指访问违规 "));
        if (cr.cfsr & (1u << 1)) serial.print(F("数据访问违规 "));
        if (cr.cfsr & (1u << 16)) serial.print(F("未定义指令 "));
        if (cr.cfsr & (1u << 24)) serial.print(F("未对齐访问 "));
        if (cr.cfsr & (1u << 25)) serial.print(F("除零 "));
        if (cr.hfsr & (1u << 30)) serial.print(F("(FORCED:由其它故障升级)"));
        serial.println();
        serial.print(F("[DBG] 定位: arm-none-eabi-addr2line -e firmware.elf -f -p 0x"));
        serial.println(cr.pc, HEX);
      }
      else if (strcmp(line, "ekf") == 0)
      {
        // 2026-12-05：EKF 内部可观测。协方差、关键 sigma、GNSS 残差与门控状态
        // 以前只能通过 SIL 推测，实机读不到；这里一次读全，供估计器问题定量归因。
        // 状态序：0-2 pos(NED)，3-5 vel(NED)，6-8 att(r,p,y)，9-11 ba，12-14 bg。
        static const char *const kStateNames[15] = {
            "pos_n", "pos_e", "pos_d",
            "vel_n", "vel_e", "vel_d",
            "att_r", "att_p", "att_y",
            "ba_x",  "ba_y",  "ba_z",
            "bg_x",  "bg_y",  "bg_z"};
        serial.print(F("[DBG] ekf sigma:"));
        for (int i = 0; i < 15; ++i)
        {
          const float s = std::sqrt(std::fmax(nav_ekf.covariance_diag(i), 0.0f));
          serial.print(' ');
          serial.print(kStateNames[i]);
          serial.print('=');
          // 位置用 2 位小数（米），其余 4 位（m/s、rad、m/s²、rad/s 量级更小）
          serial.print(s, i < 3 ? 2 : 4);
        }
        serial.println();
        serial.print(F("[DBG] yaw_sig="));
        serial.print(nav_ekf.yaw_sigma_rad() * 57.29578f, 2);
        serial.print(F("deg tilt_sig="));
        serial.print(nav_ekf.tilt_sigma_rad() * 57.29578f, 2);
        serial.print(F("deg bg_sig="));
        serial.print(nav_ekf.gyro_bias_sigma_radps(), 5);
        serial.print(F(" healthy="));
        serial.println(nav_ekf.covariance_is_healthy() ? 1 : 0);
        serial.print(F("[DBG] gnss resid_pos="));
        serial.print(nav_ekf.gnss_resid_pos_ne_m(), 2);
        serial.print(F("m resid_vel="));
        serial.print(nav_ekf.gnss_resid_vel_ne_mps(), 2);
        serial.print(F("m/s gate_pos_out="));
        serial.print(nav_ekf.gnss_gate_pos_outlier() ? 1 : 0);
        serial.print(F(" gate_vel_out="));
        serial.println(nav_ekf.gnss_gate_vel_outlier() ? 1 : 0);
        serial.print(F("[DBG] converge pos_sig="));
        serial.print(g_ekf_pos_sigma_m, 2);
        serial.print(F("m vel_sig="));
        serial.print(g_ekf_vel_sigma_mps, 2);
        serial.print(F("m/s tilt="));
        serial.print(g_ekf_tilt_sigma_deg, 2);
        serial.print(F("deg conv="));
        serial.println(g_ekf_converged ? 1 : 0);
        // 磁矢量观测的融合/拒绝累计：拒绝率持续偏高说明标定、外磁干扰或门限问题。
        {
          const uint32_t mf = nav_ekf.mag_vector_fused_count();
          const uint32_t mr = nav_ekf.mag_vector_reject_count();
          const uint32_t mt = mf + mr;
          serial.print(F("[DBG] mag fused="));
          serial.print(mf);
          serial.print(F(" reject="));
          serial.print(mr);
          serial.print(F(" total="));
          serial.print(mt);
          serial.print(F(" reject_pct="));
          serial.print(mt > 0 ? (100.0f * static_cast<float>(mr) / static_cast<float>(mt)) : 0.0f, 1);
          serial.println();
        }
      }
      else if (strncmp(line, "exit", 4) == 0) {
        serial.println(F("[DBG] Debug mode OFF. Back to telemetry."));
        stopLedDebug();
        // 恢复数传口指针与空闲计时，否则下次从 Serial6 进入 DBG 仍会读写 USB 口导致假死
        s_dbg_port = &Serial6;
        s_dbg_last_activity_ms = 0;
        anoVarsListCancel();
        dbgMode = false;
      }
      else if (strncmp(line, "reset", 5) == 0) {
        if (run_mode::bench() || g_is_unlocked || failsafe_in_flight || flashExportPending() || flashLog.busy()) {
          serial.println(F("[DBG] reset denied: armed, busy or HIL"));
          return;
        }
        // ★2026-08-10 软件复位（用户要求）：DBG 模式软重启单片机
        serial.println(F("[DBG] Software reset in 300ms..."));
        serial.flush();
        delay(300);
        NVIC_SystemReset();
      }
      else if (strncmp(line, "vars", 4) == 0) {
        // ★2026-08-10 通用变量上报：list/add <name>/remove <name>/clear/rate <hz>
        // 配置 watch 集合后 exit 恢复遥测，0xF2 值帧自动轮发（AnoVars）
        anoVarsDebugCommand(serial, line + 4);
      }
      else if (!strncmp(line,"onboard",7) && (line[7]=='\0' || line[7]==' ')) {
        selectOnboard(serial,line+7);
      }
  else if (strncmp(line, "proto", 5) == 0) {
        // ★2026-08-10 遥测协议运行时切换（不重烧）：anocom=AnoCom（GCS 默认）/
        // mavlink=MAVLink v2（QGC/MP 可连）。上行解析随协议切换禁用。
        const char *arg = line + 5;
        while (*arg == ' ') arg++;
        if (strncmp(arg, "mavlink", 7) == 0) {
          s_mav_active = true;
#ifdef BFS_GS_ONLY_MISSION_ARM
          if (&serial == &Serial8) { s_mav_active = false; gsScheduleUart8ProtoSwitch(1); }
#endif
          serial.println(F("[DBG] proto: MAVLink v2 (QGC/MP 可连；AnoCom 遥测暂停)"));
        } else if (strncmp(arg, "anocom", 6) == 0) {
          s_mav_active = false;
#ifdef BFS_GS_ONLY_MISSION_ARM
          if (&serial == &Serial8) { gsScheduleUart8ProtoSwitch(0); }
#endif
          serial.println(F("[DBG] proto: AnoCom（GCS 遥测恢复）"));
        } else {
          serial.print(F("[DBG] proto: 当前="));
          serial.print(s_mav_active ? F("mavlink") : F("anocom"));
          // MAVLink 下行累计（不接数传也能证明帧真的发出去了：TX 计数与
          // 对端是否在线无关）。切到 mavlink 后等几秒再看，应持续增长。
          serial.print(F(" call="));
          serial.print(mavlinkTelemetryCallCount());
          serial.print(F(" tx_frames="));
          serial.print(mavlinkTxFrameCount());
          serial.print(F(" tx_bytes="));
          serial.println(mavlinkTxByteCount());
          serial.println(F("[DBG] proto: 用法 proto mavlink|anocom"));
        }
      }
      else if (handleRcDebugCommand(serial, line)) {
        // 接收机命令已处理。
      }
      else if (*line == '\0') {
        // 空行忽略
      }
      else {
        serial.print(F("[DBG] unknown: '"));
        serial.print(line);
        serial.println(F("' (type 'help')"));
      }
    }
    else if (*lineLen < maxLen - 1) {
      line[(*lineLen)++] = c;
    }
  }
}

// ========================================================================
// GPIO 诊断命令（调试模式: gpio）— 读 PD15 实时寄存器状态
// ========================================================================
// 注：此函数通过调试控制台追加注册，见 handleDebugConsole 的 "gpio" 分支
void debugGpioDump(Uart &serial)
{
  // GPIOD 寄存器（H743: AHB4 域）
  GPIO_TypeDef *gpiob = GPIOB; // 使用 GPIO 宏（框架已映射）
  GPIO_TypeDef *gpiod = GPIOD;
  serial.println(F("[DBG] === GPIO PD15 state ==="));
  serial.print(F("[DBG] GPIOD MODER=0x"));
  serial.println(gpiod->MODER, HEX);
  serial.print(F("[DBG] GPIOD ODR=0x"));
  serial.println(gpiod->ODR, HEX);
  serial.print(F("[DBG] GPIOD IDR=0x"));
  serial.println(gpiod->IDR, HEX);
  serial.print(F("[DBG] GPIOD AFR2=0x"));
  serial.println(gpiod->AFR[1], HEX);
  // PD15 位
  serial.print(F("[DBG] PD15 MODER bits="));
  serial.println((gpiod->MODER >> 30) & 0x3, DEC);
  serial.print(F("[DBG] PD15 ODR bit="));
  serial.println((gpiod->ODR >> 15) & 0x1, DEC);
  serial.print(F("[DBG] PD15 IDR bit="));
  serial.println((gpiod->IDR >> 15) & 0x1, DEC);
  serial.print(F("[DBG] PD15 AFR="));
  serial.println((gpiod->AFR[1] >> 28) & 0xF, DEC);   // 0-15, TIM4 需要 2
}

// ========================================================================
// TIM4 + DMA 寄存器诊断（调试模式: tim4）— 验证 DMA 链路是否真的工作
// ========================================================================
void debugTim4Dump(Uart &serial)
{
  serial.println(F("[DBG] === TIM4 + DMA state ==="));
  serial.print(F("[DBG] PCLK1="));
  serial.println(HAL_RCC_GetPCLK1Freq());
  serial.print(F("[DBG] D2CFGR=0x"));
  serial.println(RCC->D2CFGR, HEX);          // D2PPRE1 字段在 bit4-6
  serial.print(F("[DBG] D2PPRE1 field=0x"));
  serial.println((RCC->D2CFGR & RCC_D2CFGR_D2PPRE1) >> 4, HEX);
  serial.print(F("[DBG] SystemCoreClock="));
  serial.println(SystemCoreClock);
  serial.print(F("[DBG] TIM4 CR1=0x"));
  serial.println(TIM4->CR1, HEX);
  serial.print(F("[DBG] TIM4 DIER=0x"));
  serial.println(TIM4->DIER, HEX);           // bit8 UDE 应=1
  serial.print(F("[DBG] TIM4 ARR=0x"));
  serial.println(TIM4->ARR, HEX);
  serial.print(F("[DBG] TIM4 CNT=0x"));
  serial.println(TIM4->CNT, HEX);            // 应在计数
  serial.print(F("[DBG] TIM4 CCR4=0x"));
  serial.println(TIM4->CCR4, HEX);           // DMA 写入目标
  serial.print(F("[DBG] TIM4 CCMR2=0x"));
  serial.println(TIM4->CCMR2, HEX);
  serial.print(F("[DBG] TIM4 CCER=0x"));
  serial.println(TIM4->CCER, HEX);           // bit12 CC4E 应=1
  serial.print(F("[DBG] DMA1_S6 NDTR=0x"));
  serial.println((DMA1_Stream6->NDTR), HEX); // 剩余传输数 (传完=0)
  serial.print(F("[DBG] DMA1_S6 CR=0x"));
  serial.println((DMA1_Stream6->CR), HEX);
  serial.print(F("[DBG] DMAMUX1_Ch6 CCR=0x"));
  serial.println((DMAMUX1_Channel6->CCR), HEX);  // 应为 32 (TIM4_UP)
  // 动态观察：读两次 CNT 和 CCR4
  uint32_t cnt1 = TIM4->CNT;
  uint32_t ccr1 = TIM4->CCR4;
  serial.print(F("[DBG] snapshot1 CNT=0x"));
  serial.println(cnt1, HEX);
  serial.print(F("[DBG] snapshot1 CCR4=0x"));
  serial.println(ccr1, HEX);
  delay(10);
  serial.print(F("[DBG] snapshot2 CNT=0x"));
  serial.println(TIM4->CNT, HEX);
  serial.print(F("[DBG] snapshot2 CCR4=0x"));
  serial.println(TIM4->CCR4, HEX);

  // ---- DMA buffer 内容（库内部诊断）----
  serial.print(F("[DBG] dmaBufAddr=0x"));
  serial.println(ws2812Led.dmaBufAddr(), HEX);
  serial.print(F("[DBG] dmaBufLen="));
  serial.println(ws2812Led.dmaBufLen());
  serial.print(F("[DBG] dmaDstAddr=0x"));
  serial.println(ws2812Led.dmaDstAddr(), HEX);
  // 前 8 个字 + 复位后第一个数据字
  for (uint32_t i = 0; i < 8; i++) {
    serial.print(F("[DBG] buf["));
    serial.print(i);
    serial.print(F("]=0x"));
    serial.println(ws2812Led.dmaBufAt(i), HEX);
  }
  serial.print(F("[DBG] buf[40]=0x"));
  serial.println(ws2812Led.dmaBufAt(40), HEX);
  serial.print(F("[DBG] buf[41]=0x"));
  serial.println(ws2812Led.dmaBufAt(41), HEX);
}

// ========================================================================
// Flash 调试命令（调试模式: flash <sub>）
//   flash id          读 JEDEC ID 验证芯片
//   flash erase       整片擦除（~2s 阻塞）
//   flash stat        游标/缓冲占用/坏块/掉帧统计
//   flash dump <page> 读回一页 hexdump（前 32 字节）
//   flash test        写读回一致性测试（写 5 帧到当前游标，读回验证）
// ========================================================================
void debugFlashCommand(Uart &serial, char *args)
{
  if (flashLog.busy() && strcmp(args, "stat") != 0) {
    serial.println(F("[DBG] flash busy"));
    return;
  }
  if (!strcmp(args, "on") || !strcmp(args, "off")) {
    flashLog.enable(!strcmp(args, "on"));
    s_flashTotalUs = s_flashMaxUs = 0;
    serial.println(flashLog.enabled() ? F("[DBG] log on") : F("[DBG] log off (RAM)"));
    return;
  }
  if (strncmp(args, "id", 2) == 0) {
    serial.print(F("[DBG] Flash JEDEC ID: 0x"));
    serial.print(flash.manufacturerId(), HEX);
    serial.print(F(" 0x"));
    serial.print(flash.deviceId(), HEX);
    serial.print(F(" 0x"));
    serial.println(flash.deviceId2(), HEX);
    serial.print(F("[DBG] present="));
    serial.println(flash.isPresent() ? F("YES") : F("NO"));
  }
  else if (strncmp(args, "erase", 5) == 0) {
    // ★ 2026-09-01 修复（MAJOR）：整片擦除阻塞数秒（坏块多时可达分钟级），
    //   解锁态执行 = 调度器停摆 → IWDG 复位。地面未解锁才允许。
    if (g_is_unlocked) {
      serial.println(F("[DBG] erase refused while UNLOCKED (blocks scheduler, ground use only)"));
    } else {
      serial.println(F("[DBG] Erasing whole device... (~2s, worst minutes with many bad blocks)"));
      bool ok = flashLog.format();
      serial.print(F("[DBG] erase done ok="));
      serial.println(ok ? F("YES") : F("NO"));
    }
  }
  else if (strncmp(args, "stat", 4) == 0) {
    serial.print(F("[DBG] present="));
    serial.println(flash.isPresent() ? F("YES") : F("NO"));
    serial.print(F("[DBG] ready=")); serial.print(flashLog.ready());
    serial.print(F(" enabled=")); serial.print(flashLog.enabled());
    serial.print(F(" errors=")); serial.print(flashLog.errors());
    serial.print(F(" generation=")); serial.print(flashLog.generation());
    serial.print(F(" maxStepUs=")); serial.print(s_flashMaxUs);
    serial.print(F(" stepSumUs=")); serial.println(s_flashTotalUs);
    serial.print(F("[DBG] maxReadUs=")); serial.println(s_exportMaxUs);
    serial.print(F("[DBG] navPrint=")); serial.println(g_navProfEnabled && &serial == &Serial8);
    serial.print(F("[DBG] cursorPage="));
    serial.println(flashLog.cursorPage());
    serial.print(F("[DBG] segment="));
    serial.println(flashLog.segment());
    serial.print(F("[DBG] buffered="));
    serial.println(flashLog.buffered());
    serial.print(F("[DBG] written="));
    serial.println(flashLog.written());
    serial.print(F("[DBG] pagesWritten="));
    serial.println(flashLog.pagesWritten());
    serial.print(F("[DBG] dropped="));
    serial.println(flashLog.dropped());
    serial.print(F("[DBG] badBlocks="));
    serial.println(flashLog.badBlocks());
    serial.print(F("[DBG] busy="));
    serial.println(flashLog.busy() ? F("YES") : F("NO"));
    serial.print(F("[DBG] serviceCount="));
    serial.println(s_flashServiceCount);
    serial.print(F("[DBG] pushCount="));
    serial.println(s_flashPushCount);
    serial.print(F("[DBG] totalPages="));
    serial.println(W25N01GV_TOTAL_PAGES);
  }
  else if (strncmp(args, "dump", 4) == 0) {
    uint32_t page;
    if (sscanf(args + 4, "%lu", &page) == 1 && page < W25N01GV_TOTAL_PAGES) {
      uint8_t buf[64];
      bool ok = flashLog.debugReadPage(page, buf, sizeof(buf));
      serial.print(F("[DBG] page "));
      serial.print(page);
      serial.print(F(" read ok="));
      serial.println(ok ? F("YES") : F("NO"));
      serial.print(F("[DBG] ecc="));
      serial.println(flash.lastEccStatus());
      // hexdump first 32 bytes
      for (uint8_t i = 0; i < 32; i++) {
        if (buf[i] < 16) serial.print(F("0"));
        serial.print(buf[i], HEX);
        serial.print(F(" "));
        if (i % 16 == 15) serial.println();
      }
    } else {
      serial.println(F("[DBG] usage: flash dump <page>"));
    }
  }
  else if (strcmp(args, "test") == 0) {
    if (!flashLog.startFlight()) { serial.println(F("[DBG] flash unavailable")); return; }
    float payload[W25N01GV_LOG_CHANNELS] = {};
    for (int i = 0; i < 5; ++i) {
      payload[0] = float(i);
      flashLog.logPush(payload);
    }
    flashLog.endFlight();
    serial.println(F("[DBG] queued 5 test frames; verify with flash stat/export"));
  }
  else if (!strncmp(args, "index ", 6)) {
    unsigned start = 0;
    if (sscanf(args + 6, "%u", &start) != 1 || start >= W25N01GV_BLOCK_COUNT) return;
    s_indexNext = start;
    s_indexEnd = (start + 32 < W25N01GV_BLOCK_COUNT) ? start + 32 : W25N01GV_BLOCK_COUNT;
  }
  else if (strncmp(args, "findseg", 7) == 0) {
    if (flashLog.lastBlock() != W25N01GVLog::NoBlock) {
      const auto &last = flashLog.block(flashLog.lastBlock());
      uint16_t first = flashLog.lastBlock();
      for (uint16_t b = 0; b < W25N01GV_BLOCK_COUNT; ++b) {
        const auto &block = flashLog.block(b);
        if (block.flight == last.flight && block.generation < flashLog.block(first).generation) first = b;
      }
      serial.print(F("[DBG] seg=")); serial.print(last.flight);
      serial.print(F(" page=")); serial.print(first * W25N01GV_PAGES_PER_BLOCK);
      serial.print(F(" tms=")); serial.println(last.startMs);
      return;
    }
    constexpr uint32_t legacySegmentBlocks = 32;
    // 扫描所有段头，返回最新有效段的起始页（导出工具自动定位用）
    // 输出格式: [DBG] seg=<n> page=<startPage> tms=<startTms>
    uint8_t hdr[16];
    int16_t lastSeg = -1;
    uint32_t lastPage = 0, lastTms = 0;
    uint16_t segCount = W25N01GV_BLOCK_COUNT / legacySegmentBlocks;
    for (uint16_t s = 0; s < segCount; s++) {
      uint32_t page = (uint32_t)s * legacySegmentBlocks * W25N01GV_PAGES_PER_BLOCK;
      if (flashLog.debugReadPage(page, hdr, sizeof(hdr)) &&
          hdr[0] == 0xaa && hdr[1] == 0x55) {
        // 段头校验（简单：只查 magic + seg 匹配）
        uint16_t sSeg = (uint16_t)hdr[2] | ((uint16_t)hdr[3] << 8);
        if ((sSeg % segCount) == s) {
          lastSeg = (int16_t)s;
          lastPage = page;
          lastTms = (uint32_t)hdr[4] | ((uint32_t)hdr[5] << 8) |
                    ((uint32_t)hdr[6] << 16) | ((uint32_t)hdr[7] << 24);
        }
      }
    }
    if (lastSeg >= 0) {
      serial.print(F("[DBG] seg="));
      serial.print(lastSeg);
      serial.print(F(" page="));
      serial.print(lastPage);
      serial.print(F(" tms="));
      serial.println(lastTms);
    } else {
      serial.println(F("[DBG] no segments"));
    }
  }
  else if (strncmp(args, "export", 6) == 0) {
    // 保留旧命令和二进制页边界。入口只排队，不等串口排空，也不在这里读页。
    if (g_is_unlocked) {
      serial.println(F("[DBG] export refused while UNLOCKED (ground use only)"));
      return;
    }
    if (g_navProfEnabled && &serial == &Serial8) {
      serial.println(F("[DBG] export refused: prof nav off required"));
      return;
    }
    uint32_t startPage, count;
    if (sscanf(args + 6, "%lu %lu", &startPage, &count) == 2 && count > 0) {
      if (count > 1000) count = 1000;
      if (flash.isPresent() && s_pageExport.begin(startPage, count)) {
        serial.print(F("[DBG] export start=")); serial.print(startPage);
        serial.print(F(" count=")); serial.println(count);
        return;
      }
    }
    serial.println(F("[DBG] usage: flash export <startPage> <count>"));
  }
  else {
    serial.println(F("[DBG] flash subcommands: id | erase | stat | dump <page> | test | export <page> <count>"));
  }
}

// ========================================================================
// 磁力计椭球标定调试命令（调试模式: magcal <sub>）
//   magcal               状态：型号/采样数/当前参数/上次拟合质量/引导进度
//   magcal guided        大疆式两圈引导校准（水平一圈 → 机头朝下一圈，
//                        自动拟合应用；黄灯快闪 = 校准进行中）
//   magcal start|stop    自由采集：开始/停止采样（绕三轴缓慢旋转 ≥30 样本）
//   magcal fit           椭球拟合（硬铁+软铁），质量门全过自动应用
//   magcal save          当前标定写入内部 Flash（bank2 末扇区，阻塞 ~1-2s）
//   magcal load          从内部 Flash 重新加载
//   magcal clear         清空 RAM 标定（恢复未标定直通）
//   magcal erase         擦除 Flash 存储扇区（清空持久化标定）
//
// 标定流程（地面上、电机未解锁时执行）：
//   引导式（推荐）：magcal guided → ①水平绕竖直轴转一圈（≥315°）
//                 → ②机头朝下再转一圈 → 自动拟合应用 → magcal save
//   自由式：magcal start → 绕三轴缓慢全姿态旋转（每个姿态停留片刻）
//         → magcal 查样本数（≥30，建议 100+）→ magcal fit → magcal save
// ========================================================================
static magcal::Panel s_magPanel;

static const char *magCalStageName(magcal::GuideStage st)
{
    switch (st)
    {
    case magcal::GuideStage::HORIZONTAL: return "水平旋转(第1圈)";
    case magcal::GuideStage::NOSE_DOWN:  return "机头朝下(第2圈)";
    case magcal::GuideStage::RIGHT_DOWN: return "右侧朝下(第3圈)";
    case magcal::GuideStage::DONE:       return "引导完成";
    case magcal::GuideStage::FAILED:     return "拟合未过质量门";
    case magcal::GuideStage::IDLE:
    default:                             return "未启动";
    }
}

static void magCalPrintParams(Uart &serial, const magcal::MagCalParams &p)
{
    serial.print(F("[DBG]   bias(uT) = ("));
    serial.print(p.hardIron[0], 2);
    serial.print(F(", "));
    serial.print(p.hardIron[1], 2);
    serial.print(F(", "));
    serial.print(p.hardIron[2], 2);
    serial.println(F(")"));
    serial.print(F("[DBG]   softIron M = ["));
    for (int i = 0; i < 3; i++)
    {
        if (i > 0)
            serial.print(F("                    "));
        serial.print(p.softIron[i][0], 4);
        serial.print(F(", "));
        serial.print(p.softIron[i][1], 4);
        serial.print(F(", "));
        serial.print(p.softIron[i][2], 4);
        serial.println(i < 2 ? F(";") : F("]"));
    }
    serial.print(F("[DBG]   scale = "));
    serial.println(p.scale, 2);
}

/**
 * @brief 打印磁标定椭球拟合的质量指标（供判断标定是否可用）
 * @param[in] st 拟合统计（样本数、残差、椭球圆度、3D 覆盖度、原始场强）
 * @note 判读口径：residualRms 应 <0.03；coverageRatio 太低说明只做了平面旋转、
 *       Z 轴不可观，拟合出的软铁矩阵会病态——此时 scale 与实测 |B| 对不上，
 *       倾角也会偏（2026-11-19 实机就卡在这里：矩阵对角仅 [2][2] 正常）。
 */
static void magCalPrintStats(Uart &serial, const magcal::MagCalStats &st)
{
    serial.print(F("[DBG]   samples = "));
    serial.println(st.count);
    serial.print(F("[DBG]   residualRms = "));
    serial.println(st.residualRms, 4);
    serial.print(F("[DBG]   eigRatio (Q) = "));
    serial.println(st.eigRatio, 3);
    serial.print(F("[DBG]   coverageRatio = "));
    serial.println(st.coverageRatio, 5);
    serial.print(F("[DBG]   fieldMag (raw) = "));
    serial.print(st.fieldMagUt, 1);
    serial.println(F(" uT"));
}

/**
 * @brief I2C 总线在线诊断（DBG `i2cscan`）
 * @details 两条总线分别探测 0x08..0x77 的应答，并直接读 GPIOB->IDR 报告空闲电平
 *          （不改引脚模式，避免打断已初始化的 I2C 外设）：
 *            - I2C1（SDA=PB7 / SCL=PB6，默认磁力计）
 *            - I2C2（SDA=PB11 / SCL=PB10，气压计与共轴电流计）
 *          并对磁力计总线上的 0x0E 读 WHO_AM_I(0x00) 确认芯片身份。
 * @note 磁力计总线由 magnetometerWire() 选择，IST8310 应有 0x0E 且 WHO_AM_I=0x10。
 *          SDA/SCL 空闲恒低说明总线被拉住（供电缺失/线序错/器件损坏）。
 * @note 只读诊断：仅发起地址探测与 GPIO 电平读取，不写任何寄存器、不改配置。
 */
static void debugI2cScan(Uart &serial)
{
    // 两个总线对象均已初始化，扫描不改变通道分配。

    struct BusProbe
    {
        const char *tag;
        TwoWire *bus;
        uint8_t sda_bit;  //< GPIOB 内的位号（两条总线都在 GPIOB）
        uint8_t scl_bit;
    };
    const BusProbe buses[2] = {
        {"I2C1 (SDA=PB7 SCL=PB6)  [probe]", &MagWire, 7, 6},
        {"I2C2 (SDA=PB11 SCL=PB10)", &IIC2, 11, 10},
    };

    bool ist_present[2]={false,false};
    for (const BusProbe &b : buses)
    {
#if defined(ARDUINO_ARCH_STM32)
        if (!ensureI2cMaster(*b.bus)) {
            serial.print(b.tag); serial.println(F(" busy, skipped"));
            continue;
        }
#endif
        // 空闲电平：I2C 传输间隙总线释放，外部上拉正常时应为高。
        const uint32_t idr = GPIOB->IDR;
        const uint8_t sda_high = (uint8_t)((idr >> b.sda_bit) & 0x1U);
        const uint8_t scl_high = (uint8_t)((idr >> b.scl_bit) & 0x1U);

        serial.print(F("[DBG] scan "));
        serial.print(b.tag);
        serial.print(F(" idle_sda="));
        serial.print(sda_high);
        serial.print(F(" idle_scl="));
        serial.print(scl_high);
        serial.print(F(" ack:"));

        uint8_t found = 0;
        for (uint8_t addr = 0x08; addr <= 0x77; ++addr)
        {
            b.bus->beginTransmission(addr);
            if (b.bus->endTransmission() == 0U)
            {
                if (addr==0x0e) ist_present[b.bus==&IIC2]=true;
                serial.print(F(" 0x"));
                if (addr < 0x10U)
                {
                    serial.print('0');
                }
                serial.print(addr, HEX);
                ++found;
            }
        }
        serial.print(F(" (n="));
        serial.print(found);
        serial.println(')');
#if defined(ARDUINO_ARCH_STM32)
        ensureI2cMaster(*b.bus);
#endif
    }

    // 仅在实际应答的总线上读 WHO_AM_I，避免接线与配置相反时漏报。
    // 负值表示 I2C 事务失败（-1 写地址 NAK / -2 读长度不符）。
    auto read_reg = [](TwoWire &bus, uint8_t addr, uint8_t reg) -> int
    {
        bus.beginTransmission(addr);
        bus.write(reg);
        if (bus.endTransmission(false) != 0U)
        {
            return -1;
        }
        if (bus.requestFrom(addr, (uint8_t)1) != 1U)
        {
            return -2;
        }
        return (int)bus.read();
    };
    // 无应答时不再向缺席器件发送寄存器指针，以免错误回调影响下一次气压采集。
    for (unsigned index=0; index<2; ++index)
    {
        auto &bus=*buses[index].bus;
        const bool selected=&bus==&magnetometerWire();
        if (!selected && !ist_present[index]) continue;
        const int ist_id=ist_present[index] ? read_reg(bus, 0x0E, 0x00) : -1;
#if defined(ARDUINO_ARCH_STM32)
        ensureI2cMaster(bus);
#endif
        serial.print(index ? F("[DBG] whoami IST8310[I2C2 0x0E:0x00]=") : F("[DBG] whoami IST8310[I2C1 0x0E:0x00]="));
        if (ist_id < 0) serial.print(ist_id);
        else { serial.print(F("0x")); serial.print((uint8_t)ist_id, HEX); }
        serial.println(selected ? F(" (expect 0x10) selected") : F(" (expect 0x10) check routing"));
    }
    serial.println(F("[DBG] i2cscan done. 0x0E=IST8310 0x0D=QMC5883L 0x77=DPS310 0x40=INA226? (DBG ina226)"));
}

/**
 * @brief DBG `magcal` 命令入口：status/params/guided/start/stop/fit/save/load/clear/erase
 * @param[in] args 子命令（调用方已跳过命令名与前导空格）
 * @note ① 采样与写 Flash 在地面未解锁时才允许，armed 状态下直接拒绝。
 *       ② `params` 回读 Flash 里当前生效的标定矩阵——判断"标定数据与当前
 *         传感器是否匹配"的唯一入口（矩阵病态时 cal=VALID 也会骗人）。
 *       ③ `magprobe` 会调用 magSensor.begin() 丢掉 RAM 里的标定副本，之后必须
 *         复位 MCU 才会重新从 Flash 载入；否则 magcal 会报 cal=NONE。
 */
void debugMagCalCommand(Uart &serial, char *args)
{
    // 解锁态保护：采样/写入只允许在地面未解锁时进行
    const bool armed = g_is_unlocked || failsafe_in_flight || raw_rc_values[4] > 1500 ||
                       g_hil_mode || run_mode::bench();
    if (strncmp(args, "v2 ", 3) == 0)
    {
        s_magPanel.command(magSensor, serial, args+3, armed, micros());
        return;
    }
    if (armed && *args && strcmp(args,"status") && strcmp(args,"params"))
    {
        serial.println(F("[DBG] MagCal: locked out (armed/failsafe/HIL)"));
        return;
    }
    const auto &lastStats = magSensor.guideFitStats();

    if (strlen(args) == 0 || strcmp(args, "status") == 0)
    {
        serial.print(F("[DBG] MagCal: chip="));
        serial.print(magSensor.chipName());
        serial.print(F(" collecting="));
        serial.print(magSensor.calCollecting() ? F("YES") : F("NO"));
        serial.print(F(" samples="));
        serial.print(magSensor.calSampleCount());
        serial.print(F(" cal="));
        serial.println(magSensor.calValid() ? F("VALID") : F("NONE"));
        serial.print(F("[DBG]   nav: present="));
        serial.print(mag_status.present ? 1 : 0);
        serial.print(F(" ref="));
        serial.print(mag_status.ref_valid ? 1 : 0);
        serial.print(F(" age="));
        serial.print(static_cast<unsigned long>(mag_status.age_ms));
        serial.print(F("ms norm="));
        serial.print(mag_status.norm_ut, 1);
        serial.print(F("uT ndev="));
        serial.print(mag_status.norm_dev_ut, 1);
        serial.print(F(" hdg="));
        serial.print(mag_status.heading_error_deg, 1);
        serial.print(F("deg dip="));
        serial.print(mag_status.dip_deg, 1);
        serial.print(F("deg fused="));
        serial.print(static_cast<unsigned long>(mag_status.fused));
        serial.print(F(" rej="));
        serial.print(static_cast<unsigned long>(mag_status.gate_rejected));
        serial.print(F(" erej="));
        serial.print(static_cast<unsigned long>(mag_status.ekf_rejected));
        serial.print(F(" reason="));
        serial.println(bfs::magGateReasonName(
            static_cast<bfs::MagGateReason>(mag_status.last_gate_reason)));

        // 逐条门拒绝计数：只打印非零桶，直接回答「哪一条在拒」。
        // unknown 桶非零 = 门控返回 pass=false 但没有设置 reason（漏设路径）。
        {
            bool any = false;
            for (uint8_t i = 0; i < MagRuntimeStatus::kRejectHistSize; ++i)
            {
                const uint32_t c = mag_status.reject_hist[i];
                if (c == 0U)
                {
                    continue;
                }
                if (!any)
                {
                    serial.print(F("[DBG]   rej_by_gate:"));
                    any = true;
                }
                serial.print(F(" "));
                if (i == MagRuntimeStatus::kRejectHistUnknown)
                {
                    serial.print(F("unknown="));
                }
                else
                {
                    serial.print(bfs::magGateReasonName(
                        static_cast<bfs::MagGateReason>(i)));
                    serial.print(F("="));
                }
                serial.print(static_cast<unsigned long>(c));
            }
            if (any)
            {
                serial.println();
            }
            else
            {
                serial.println(F("[DBG]   rej_by_gate: (none)"));
            }
        }

        // 引导校准进度
        if (magSensor.guideActive() || magSensor.guideStage() != magcal::GuideStage::IDLE)
        {
            serial.print(F("[DBG]   guided: "));
            serial.print(magCalStageName(magSensor.guideStage()));
            if (magSensor.guideStage() == magcal::GuideStage::HORIZONTAL ||
                magSensor.guideStage() == magcal::GuideStage::NOSE_DOWN)
            {
                serial.print(F(" 扇区="));
                serial.print(magSensor.guideSectorsDone());
                serial.print(F("/8  样本="));
                serial.println(magSensor.calSampleCount());
            }
            else
            {
                serial.println();
            }
            if (magSensor.guideResultReady())
            {
                if (magSensor.guideFitOk())
                {
                    serial.println(F("[DBG]   guided fit: PASS, applied"));
                    magCalPrintStats(serial, magSensor.guideFitStats());
                    serial.println(F("[DBG]   -> `magcal save` 持久化"));
                }
                else
                {
                    serial.println(F("[DBG]   guided fit: REJECTED（质量门未过）"));
                    magCalPrintStats(serial, magSensor.guideFitStats());
                    serial.println(F("[DBG]   -> 远离磁干扰源，`magcal guided` 重试"));
                }
            }
        }

        if (magSensor.calSampleCount() > 0)
        {
            float mn[3], mx[3];
            magSensor.calSampleMinMax(mn, mx);
            serial.print(F("[DBG]   sample range x["));
            serial.print(mn[0], 1);
            serial.print(F(", "));
            serial.print(mx[0], 1);
            serial.print(F("] y["));
            serial.print(mn[1], 1);
            serial.print(F(", "));
            serial.print(mx[1], 1);
            serial.print(F("] z["));
            serial.print(mn[2], 1);
            serial.print(F(", "));
            serial.print(mx[2], 1);
            serial.println(F("] uT"));
        }
        if (magSensor.calValid())
        {
            magCalPrintParams(serial, magSensor.calParams());
        }
        if (magSensor.guideResultReady() && magSensor.guideStage() == magcal::GuideStage::IDLE)
        {
            serial.println(F("[DBG]   last fit:"));
            magCalPrintStats(serial, lastStats);
        }
        serial.print(F("[DBG]   qmc overflow/dor/reinit = "));
        serial.print(magSensor.overflowCount());
        serial.print(F("/"));
        serial.print(magSensor.dorCount());
        serial.print(F("/"));
        serial.println(magSensor.reinitCount());
    }
    else if (strcmp(args, "params") == 0)
    {
        // 打印 Flash 里当前生效的标定参数：判别「标定数据与当前传感器是否匹配」。
        // 判据：软铁矩阵接近单位阵 = 基本没做软铁；对角明显不等/有非对角项 =
        // 做过完整椭球拟合；含约 12° 量级的旋转 = 安装倾斜被拟合吸收。
        const magcal::MagCalParams &cp = magSensor.calParams();
        serial.print(F("[DBG] MagCal params(active): valid="));
        serial.println(cp.valid ? F("YES") : F("NO"));
        magCalPrintParams(serial, cp);
    }
    else if (strcmp(args, "guided") == 0)
    {
        if (armed)
        {
            serial.println(F("[DBG] MagCal guided: refuse while armed (disarm first)"));
            return;
        }
        if (!magSensor.guideStart())
        {
            serial.println(F("[DBG] MagCal guided: no magnetometer present"));
            return;
        }
        serial.println(F("[DBG] MagCal guided: START（黄灯快闪 = 校准进行中）"));
        serial.println(F("[DBG]   ① 水平拿机，绕竖直轴匀速转一圈（≥315° 自动进入下一步）"));
        serial.println(F("[DBG]   ② 机头朝下，再绕竖直轴转一圈"));
        serial.println(F("[DBG]   两圈完成自动椭球拟合并应用；`magcal` 查看结果/进度"));
        serial.println(F("[DBG]   `magcal stop` 中止；`magcal save` 持久化"));
    }
    else if (strcmp(args, "start") == 0)
    {
        if (armed)
        {
            serial.println(F("[DBG] MagCal: refuse start while armed (disarm first)"));
            return;
        }
        magSensor.guideStop(); // 与引导模式互斥
        if (magSensor.calStart())
        {
            serial.println(F("[DBG] MagCal: collecting... rotate slowly around all 3 axes"));
            serial.println(F("[DBG]   (keep rotating, check `magcal` for sample count >= 30)"));
        }
        else
        {
            serial.println(F("[DBG] MagCal: no magnetometer present"));
        }
    }
    else if (strcmp(args, "stop") == 0)
    {
        magSensor.calStop();
        magSensor.guideStop();
        serial.print(F("[DBG] MagCal: stopped, samples="));
        serial.println(magSensor.calSampleCount());
    }
    else if (strcmp(args, "fit") == 0)
    {
        if (!magSensor.freeReady()) {
            serial.println(F("[DBG] MagCal fit: start free collection first"));
            return;
        }
        if (magSensor.calSampleCount() < magcal::MagCalCollector::kMinSamples)
        {
            serial.print(F("[DBG] MagCal fit: too few samples ("));
            serial.print(magSensor.calSampleCount());
            serial.print(F(" < "));
            serial.print(magcal::MagCalCollector::kMinSamples);
            serial.println(F("), keep rotating"));
            return;
        }
        if (magSensor.fitAndApply())
        {
            serial.println(F("[DBG] MagCal fit: PASS, applied. Params:"));
            magCalPrintParams(serial, magSensor.calParams());
        }
        else serial.println(F("[DBG] MagCal fit: REJECTED (quality gate failed). Diagnostics:"));
        magCalPrintStats(serial, lastStats);
    }
    else if (strcmp(args, "save") == 0)
    {
        if (!magSensor.calValid())
        {
            serial.println(F("[DBG] MagCal save: no valid calibration, run `magcal fit` first"));
            return;
        }
        if (armed)
        {
            serial.println(F("[DBG] MagCal save: refuse while armed (disarm first)"));
            return;
        }
        if (!magSensor.saveReady())
        {
            serial.println(F("[DBG] MagCal save: run `magcal fit` in this session first"));
            return;
        }
        serial.println(F("[DBG] MagCal save: erasing + programming internal flash sector (~1-2s)..."));
        serial.flush();
        const bool ok = magcal::storeSave(magSensor.calParams(),
                                          lastStats.count,
                                          lastStats.residualRms);
        serial.println(ok ? F("[DBG] MagCal save: OK (verified readback)") : F("[DBG] MagCal save: FAILED"));
    }
    else if (strcmp(args, "load") == 0)
    {
        magcal::MagCalParams p;
        p.identity();
        if (!magSensor.guideActive() && !magSensor.calCollecting() && magcal::storeLoad(p) && magSensor.setCal(p))
        {
            magSensor.guideStop();
            serial.println(F("[DBG] MagCal load: OK. Params:"));
            magCalPrintParams(serial, p);
        }
        else
        {
            serial.println(F("[DBG] MagCal load: no valid record in flash"));
        }
    }
    else if (strcmp(args, "clear") == 0)
    {
        magSensor.calStop();
        magSensor.guideStop();
        magSensor.calClear();
        serial.println(F("[DBG] MagCal: RAM calibration cleared (uncalibrated pass-through)"));
    }
    else if (strcmp(args, "erase") == 0)
    {
        if (armed)
        {
            serial.println(F("[DBG] MagCal erase: refuse while armed (disarm first)"));
            return;
        }
        serial.println(F("[DBG] MagCal erase: erasing config sector..."));
        serial.flush();
        serial.println(magcal::storeErase() ? F("[DBG] MagCal erase: OK") : F("[DBG] MagCal erase: FAILED"));
    }
    else
    {
        serial.println(F("[DBG] magcal subcommands: [status] | guided | start | stop | fit | save | load | clear | erase"));
    }
}
