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
#include "hil_link.h"     // HIL 注入链路
#include "math_utils.h"
#include "FailsafeLinkLossPlan.h"  // 断链通道合成（纯函数，宿主测试共用同一份判据）
#include "ElrsFlightModeText.h"    // ELRS 飞行模式回传文本（纯函数，宿主测试共用同一份实现）
#include "navigation_task.h"
#include "sensor_peripheral.h"
#include "sensor_imu.h"
#include "mag_reference.h" // 站点磁偏运行时副本（DBG magdec，2026-11-07）
#include "MAVLink.h"
#include "OnboardMavProtocol.h" // 机载链帧语义纯函数层（宿主测试共用同一份判定）
#include "mavlink_rc.h"   // MAVLink RC 输入解析（与 CRSF 二选一，DBG `rcproto` 切换）
#include "rc_mav_telem.h"
#include "crash_log.h"      // HardFault 崩溃现场（RTC 备份寄存器）
#include "param_store.h"  // 参数 Flash 持久化（bank2 扇区 0，2026-12-05） // RC=MAVLink 时的遥测下行（ELRS 翻译白名单消息）
#include "ano_params.h"   // AnoCom 参数在线读写（0xE0/0xE1 完整实现）
#include "ano_vars.h"     // 通用变量上报（0xF2 值帧 / 0xF3 清单 / DBG vars）
#include "mavlink_bridge.h" // MAVLink 双向（QGC 参数读写/命令/STATUSTEXT）
#include "task_scheduler.h" // 调度统计 DBG `tasks` 命令
#include "ubx_config.h"      // UBX 接收机自动配置（DBG `ubxcfg`）
#include "MagCalStore.h"     // 磁力计标定持久化（DBG `magcal` 命令）
#include "mag_measurement_gate.h" // DBG magcal 状态：上层磁门控拒绝原因

// IWDG 喂狗（main.cpp 暴露）：flash export 大页数导出阻塞任务 >3s 时
// 循环内喂狗，防看门狗复位打断导出（2026-08-08）
#ifdef BFS_DISABLE_IWDG
static inline void kickIwdg(void) {}
#else
void kickIwdg(void);
#endif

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

// ---- Serial5 上行帧（轨迹规划/观测回传）协议开关 ----
// ★ 必须用 `#if` 不能用 `#ifdef`：`#define UPLINK_18FLOAT 0` 时 `#ifdef` 仍为真
//   （AGENTS.md 踩坑记录「调试开关宏陷阱」）。
//   1 = 74 B / 18 float：RL 定点着陆制导机（含姿态/角速度/加速度回显）；
//   0 = 34 B / 8 float：旧 G1 轨迹接口，逐字节保持原行为。仅作回退用——
//       新制导机固定按 73 B 载荷解析，34 B 分支不能驱动它。
#ifndef UPLINK_18FLOAT
#define UPLINK_18FLOAT 1
#endif
#if UPLINK_18FLOAT
static constexpr int kPosVelFloatCount = 18;
#else
static constexpr int kPosVelFloatCount = 8;
#endif
// 帧长 = 1(帧头 0xAA) + N×4(float32 小端) + 1(帧尾 0x55)
static constexpr int kPosVelFrameLen = 1 + kPosVelFloatCount * 4 + 1;

// 调试用黑匣子强制记录超时（datalog 命令置位，handleFlashService 超时复位）
static uint32_t s_dbgLogUntil = 0;
// 诊断计数：logService 调用次数（flash stat 显示，验证后台任务是否在跑）
static uint32_t s_flashServiceCount = 0;
// 诊断计数：logPush 调用次数（验证黑匣子产帧是否进入 ring）
static uint32_t s_flashPushCount = 0;
// 调试模式标志（文件级，handleDebugTask 置位，handleAnoCom 读取跳过遥测）
static bool s_dbg_mode = false;

// DBG 空闲计时（2026-12-05）：最后一次收到命令字节的时刻。
// 上位机崩溃、拔线或用户忘记退出时，固件在 BFS_DBG_IDLE_TIMEOUT_MS 无输入后
// 自动退出并恢复遥测——这是对"解锁退出"的补充：解锁管飞行安全，本项管上位机异常。
static uint32_t s_dbg_last_activity_ms = 0;
static constexpr uint32_t BFS_DBG_IDLE_TIMEOUT_MS = 600000UL; // 10 分钟

// 诊断帧运行时开关（2026-12-05）：控制 0xF4/0xF5 是否发送，默认开启（保持原有行为）。
// 关闭可省约 250 B/s 带宽；DBG `diag off` 关闭、`diag on` 恢复。
static bool s_anoComDiagEnabled = true;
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

// MAVLink 遥测发送（定义在 handleMavlink 处，handleAnoCom 的 proto 切换先调用）
static void mavlinkSendTelemetry();
// MAVLink 遥测发送调用次数（本文件定义，供 DBG proto 显示）
uint32_t mavlinkTelemetryCallCount();
// MAVLink 下行帧/字节累计（定义在 mavlink_bridge.cpp，供 DBG `proto` 显示）
uint32_t mavlinkTxFrameCount();
uint32_t mavlinkTxByteCount();

/**
 * @brief 查询当前是否处于 DBG 调试模式（供任务调度器画像输出门控）
 */
bool isDebugModeActive()
{
  return s_dbg_mode;
}
// Flash 写页互斥标志（logService 写页时置位，CAN 任务跳过避免 SPI 冲突）
// ★ 2026-08-08：Flash 2048B 写页关中断 655µs 会让 CAN 任务延迟 → MCP2515
//   超时触发 reset → SPI2 transfer 卡死（OVR）→ 主循环冻结。互斥后消除。
volatile bool s_flashWriting = false;
volatile uint32_t s_flashWritingUntil = 0;

// ========================================================================
// 黑匣子通道表（★ 唯一事实源：增删/换通道只改这里）
//   - handleDataLogging 遍历此表组装 payload（Flash）+ CSV 列
//   - S 帧通道名表由此生成（导出工具自描述列名）
// ========================================================================
struct BlackboxChannel {
  const char *name;       // CSV 列名 / S 帧通道名
  float (*get)(void);     // 数据源（返回原始值）
  float scale;            // 缩放（如 RAD_TO_DEG；最终值 = 原始值 × scale）
};

static float bbCurrentTime() { return (float)millis(); }
static float bbRoll()  { return AHRS_Packet.Roll; }
static float bbPitch() { return AHRS_Packet.Pitch; }
static float bbHeading(){ return AHRS_Packet.Heading; }
static float bbGx() { return IMU_Packet.gyroscope_x; }
static float bbGy() { return IMU_Packet.gyroscope_y; }
static float bbGz() { return IMU_Packet.gyroscope_z; }
// ★ 2026-08-09 通道裁剪：摆角改录【指令值】（传感器反馈 SERVO6 死通道弃用）、
// 新增差速指令/目标姿态（超调与 yaw 执行器分析直接可用）
static float bbTvc1() { return g_tvc_upper_deg; }    // 上摆指令 deg（滚转）
static float bbTvc2() { return g_tvc_lower_deg; }    // 下摆指令 deg（俯仰）
static float bbDw()   { return gnc_tel.dw; }         // 差速指令 Δω（yaw 执行器）
static float bbTarR() { return rollTarget; }         // 目标滚转角 deg
static float bbTarP() { return pitchTarget; }        // 目标俯仰角 deg
static float bbSats() { return (float)raw_rc_values[2]; }   // RC 油门杆位

// ★ 2026-08-09 通道裁剪：13 核心通道（姿态/角速率/执行器指令/油门/目标姿态）。
// 移除 accel×3、vel×3、rel×3、valve、p1、p2（氧压/阀门/位置/速度非调参核心）。
// 加一行 = 加一个通道；改通道数需同步 GCS/server/blackbox.py（S 帧动态推导，无需改尺寸）。
static const BlackboxChannel kBbChannels[] = {
  {"t_ms",            bbCurrentTime, 1.0f},
  {"roll_deg",        bbRoll,   RAD_TO_DEG},
  {"pitch_deg",       bbPitch,  RAD_TO_DEG},
  {"heading_deg",     bbHeading,RAD_TO_DEG},
  {"gyro_x_dps",      bbGx,     RAD_TO_DEG},
  {"gyro_y_dps",      bbGy,     RAD_TO_DEG},
  {"gyro_z_dps",      bbGz,     RAD_TO_DEG},
  {"tvc1_deg",        bbTvc1,   1.0f},   // 上摆指令 deg（滚转）
  {"tvc2_deg",        bbTvc2,   1.0f},   // 下摆指令 deg（俯仰）
  {"dw",              bbDw,     1.0f},   // 差速指令 Δω（yaw 执行器）
  {"rc_throttle",     bbSats,   1.0f},   // RC 油门杆位
  {"target_roll_deg", bbTarR,   1.0f},   // 目标滚转（超调分析）
  {"target_pitch_deg",bbTarP,   1.0f},   // 目标俯仰（超调分析）
};
#define BB_CHANNEL_COUNT (sizeof(kBbChannels) / sizeof(kBbChannels[0]))

// ★ 2026-08-09：段通道名提供者——S 帧随段头写入段起始页
// （flashLog.setSegmentNameProvider 注册；旧 logFlightSegmentStart 随解锁
//   游标写入、远离段头，导出读不到通道名的缺陷由此修复）
const char *bbSegmentNames()
{
  static char s_names[W25N01GV_LOG_CHNAME_MAX + 1];
  static bool s_built = false;
  if (!s_built) {
    uint16_t pos = 0;
    for (uint8_t i = 0; i < BB_CHANNEL_COUNT && pos < W25N01GV_LOG_CHNAME_MAX; i++) {
      const char *n = kBbChannels[i].name;
      while (*n && pos < W25N01GV_LOG_CHNAME_MAX) s_names[pos++] = *n++;
      if (i < BB_CHANNEL_COUNT - 1 && pos < W25N01GV_LOG_CHNAME_MAX) s_names[pos++] = ',';
    }
    s_names[pos] = '\0';
    s_built = true;
  }
  return s_names;
}

// 串口5发送缓冲区，用于发送给上位机进行轨迹规划的数据
// 缓冲区大小由帧字段数派生：1(帧头) + kPosVelFloatCount×4 + 1(帧尾)
//   UPLINK_18FLOAT=1 → 74 B；=0 → 34 B
static uint8_t serial5Buffer[kPosVelFrameLen];

// 高性能制导指令解析器状态枚举
enum class PacketState : uint8_t
{
  WAIT_HEADER, // 等待帧头 (0xAA)
  RX_PAYLOAD,  // 接收有效载荷 (12 Bytes)
  WAIT_TAIL    // 等待帧尾 (0x55)
};

// 单次最大处理字节数，防止串口缓冲区积压时阻塞主循环过久
static const uint8_t MAX_BYTES_PER_LOOP = 64;

// 加速度安全阈值 (单位: m/s^2)，防止解析出错误的大数导致炸机
static const float MAX_SAFE_ACCEL_XY = 10.0f;
static const float MAX_SAFE_ACCEL_Z = 10.0f;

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
static uint32_t elrs_tx_skipped = 0;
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
/**
 * @brief ELRS 回传因串口无空间而跳过的帧数
 * @note 应恒为 0：全部 ELRS 回传合计不足 1 KB/s，Serial1 (420k) 占用约 2%。
 *       上涨说明 Serial1 下行持续被堵（对端不读或线接错），DBG `health` 的 `elrs_skip` 可见。
 */
uint32_t elrsTelemetryTxSkipCount()
{
  return elrs_tx_skipped;
}
// ELRS 接收端每种帧只留最新一帧、按到达顺序轮转出队，每帧拆成若干空中遥测包发送。
// 低价值帧常发会拖慢高度/姿态在遥控器上的刷新，所以这两类帧降频或只在变化时发。
/** FLIGHT_MODE 文本不变时的保活周期 */
static const uint32_t kElrsModeKeepaliveMs = 1000;
/** 无 3D 定位时 GPS 全零帧的发送周期 */
static const uint32_t kElrsGpsInvalidIntervalMs = 1000;
/** 电池电压一阶低通系数（10Hz 采样，时间常数约 0.3 s） */
static const float kBatteryVoltageLpfAlpha = 0.25f;
// g_posvel_tx_skipped 定义在 state_data.cpp，供 DBG health 观测

// ===== ELRS 链路状态（2026-08-08 灯效扩展）=====
// ELRS 链路质量 LQ (0-100)：onPacketLinkStatistics 回调更新，
// 供 100Hz 灯效任务做弱信号渐进预警（早于库内 300ms 断链判定）。
static volatile float s_elrs_lq = 100.0f;
// ★ 2026-11-26：链路统计帧（0x14）计数与到达时刻。LQ 只由这类帧更新，
//   ELRS 在低 Telem Ratio / Race 档下可能根本不发统计帧，此时 s_elrs_lq
//   会永久停在最后值（甚至初值 100），LOW_LQ 橙灯分支静默失效。
//   把计数与年龄打进 health，冻结与否一眼可判，不再靠猜。
static volatile uint32_t s_elrs_ls_frames = 0;
static volatile uint32_t s_elrs_ls_last_ms = 0;
// 断链或切协议后，灯效必须等本轮的新统计帧，健康计数仍累计。
static bool s_led_crsf_stats_seen = false;
// 是否曾经建立过遥控链路：区分"上电无信号"(NO_RECEIVER) 与
// "地面断链"(LINK_DOWN) 两种灯效。链路恢复后保持 true。
static bool s_ever_linked = false;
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
 * @brief CRSF 通道回调：把 16 通道 PWM(988-2012) 拷入 `raw_rc_values`
 *
 * @note 上电无信号时 `raw_rc_values` 全 0，任何 `raw_rc[x] < 阈值` 的开关判定都会
 *       误触发低档分支；同类判定必须用 `isLinkUp` 门控（见 AGENTS.md 踩坑记录）。
 */
void packetChannels()
{
  // 获取遥控通道值并存储到 raw_rc_values 数组
  for (int i = 0; i < RC_INPUT_MAX_CHANNELS; ++i)
  {
    raw_rc_values[i] = crsf.getChannel(i + 1); // 获取通道的值
  }
}

// ============================================================================
// RC 输入协议分发（CRSF / MAVLink 二选一）
// ============================================================================
// 目的：ELRS 接收机切到 MAVLink 模式后，串口上不再输出 CRSF 帧，改为
// MAVLink RC_CHANNELS_OVERRIDE。两条解析路径写同一组全局量
// （raw_rc_values / isLinkUp），flight_control.cpp 无需感知协议差异。
//
// 切换方式：编译期 BFS_RC_PROTO_MAVLINK=1，或运行时 DBG `rcproto mavlink|crsf`。
// 两者互斥——同一串口同时挂两个解析器会让链路状态机互相打断。
// ============================================================================

#ifndef BFS_RC_PROTO_MAVLINK
#define BFS_RC_PROTO_MAVLINK 0
#endif

// RC 串口波特率。依据 ELRS 官方源码 rx_main.cpp setupSerial()：
//   PROTOCOL_CRSF    → serialBaud = firmwareOptions.uart_baud（Lua 可配，默认 420000）
//   PROTOCOL_MAVLINK → serialBaud = 460800（硬编码，与 uart_baud 配置无关）
// 所以切协议必须同步改波特率，否则收到的全是乱码（实测：波特率错时 CRSF 侧
// rc_crc/rc_len 疯涨、MAVLink 侧 frames 恒 0）。
#ifndef BFS_RC_UART_BAUD
#define BFS_RC_UART_BAUD 420000
#endif

/// CRSF 默认波特率（ELRS uart_baud 出厂值）
static constexpr uint32_t kRcBaudCrsf = 420000;
/// MAVLink 模式波特率（ELRS 源码硬编码，不能靠 uart_baud 覆盖）
static constexpr uint32_t kRcBaudMavlink = 460800;

/// 当前 RC 串口波特率（DBG `rcbaud` 可改；切协议时自动跟随）。
/// 初值按编译期协议选：MAVLink env 上电即 460800，否则上电后第一次切换才会纠正，
/// 而 ELRS 侧只认固定值——漏了这一步会表现为"上电就有字节但解不出帧"。
static uint32_t s_rc_baud =
    (BFS_RC_PROTO_MAVLINK != 0) ? kRcBaudMavlink : BFS_RC_UART_BAUD;

// 前置声明：回调定义在下方（linkUpCallback/linkDownCallback）
void linkUpCallback();
void linkDownCallback();

static RcProto s_rc_proto =
    (BFS_RC_PROTO_MAVLINK != 0) ? RcProto::Mavlink : RcProto::Crsf;

/**
 * @brief MAVLink 通道帧回调：与 packetChannels() 同构，写同一组全局量
 */
static void mavlinkRcChannels(const uint16_t us[16])
{
  for (int i = 0; i < RC_INPUT_MAX_CHANNELS; ++i)
  {
    raw_rc_values[i] = us[i];
  }
}

/**
 * @brief MAVLink 链路状态回调：复用 CRSF 的建链/失控流程，语义完全一致
 */
static void mavlinkRcLink(bool up)
{
  if (up)
  {
    linkUpCallback();
  }
  else
  {
    linkDownCallback();
  }
}

/**
 * @brief RC 输入层初始化：绑定 MAVLink 解析器（Serial1 已由 crsf.begin() 配好）
 */
void rcInputBegin()
{
  // 串口与波特率统一在这里打开：CrsfSerial 的无参 begin() 会用库默认 420000 重开，
  // 会把 MAVLink 模式要求的 460800 覆盖掉（实测症状：波特率读数对，但 frames 恒 0）。
  crsf.begin(s_rc_baud);
  mavlinkRc.setHandlers(mavlinkRcChannels, mavlinkRcLink);
  mavlinkRc.begin(Serial1);
  rcMavTelemBegin(Serial1);
}

/**
 * @brief RC 输入轮询：按当前协议把 Serial1 字节流交给对应解析器
 */
void rcInputPoll()
{
  const uint32_t now = millis();
  if (s_rc_proto == RcProto::Mavlink)
  {
    mavlinkRc.loop(now);
    // ★ 回传必须同协议：ELRS RX 在 MAVLink 模式下只转发 MAVLink 帧，
    //   飞控若继续发 CRSF 遥测帧会被 RX 直接丢弃（遥控器上无数据）。
    rcMavTelemLoop(now);
  }
  else
  {
    crsf.loop();
  }
}

/// @brief 当前 RC 输入协议（0=CRSF，1=MAVLink），供 DBG 与日志显示
uint8_t rcInputProto()
{
  return static_cast<uint8_t>(s_rc_proto);
}

/**
 * @brief CRSF 遥测是否允许发送
 *
 * @note MAVLink 模式下必须让位：ELRS RX 的 MAVLink 解析器会把 0xC8/0xEE 开头的
 *       CRSF 遥测帧当噪声丢弃，混发只会浪费串口带宽、还可能干扰帧同步。
 */
bool crsfTelemetryAllowed()
{
  return s_rc_proto == RcProto::Crsf;
}

/**
 * @brief 运行时切换 RC 输入协议（DBG `rcproto`）
 *
 * @note 切换即视为断链：新协议收到第一帧之前不允许沿用旧协议的通道值。
 *       走一遍 linkDownCallback() 触发 failsafe 通道表（地面全 988 → 电机锁定），
 *       避免切换瞬间用旧数据继续输出。
 */
void rcInputSetProto(uint8_t proto)
{
  const RcProto target = (proto == 1) ? RcProto::Mavlink : RcProto::Crsf;
  if (target == s_rc_proto)
  {
    return;
  }
  s_rc_proto = target;
  // 波特率必须跟着协议走（ELRS 源码：CRSF 用 uart_baud=420000，MAVLink 硬编码 460800）。
  // 漏改这一步的典型症状：串口有字节但两种解析器都解不出帧。
  s_rc_baud = (target == RcProto::Mavlink) ? kRcBaudMavlink : kRcBaudCrsf;
  crsf.begin(s_rc_baud);
  mavlinkRc.reset();
  rcMavTelemReset();
  linkDownCallback();
}

/**
 * @brief ELRS 链路质量统计回调（LQ/RSSI，ELRS 接收机 0x14 帧）
 *
 * 库解析后回调，固件只取 uplink LQ 供灯效弱信号预警。
 * 其余字段（RSSI/SNR/TX power）暂未使用，结构体指针可直接扩展。
 */
void elrsLinkStatsCallback(crsfLinkStatistics_t *ls)
{
  if (ls)
  {
    s_elrs_lq = ls->uplink_Link_quality;
    ++s_elrs_ls_frames;
    s_elrs_ls_last_ms = millis();
    s_led_crsf_stats_seen = true;
  }
}

/**
 * @brief CRSF 链路恢复回调：置链路正常、清失控保护、记录"曾建立链路"
 * @note `isLinkUp` 是所有"raw_rc[x] < 阈值"类开关判定的必要门控——上电无信号
 *       时 raw_rc_values 全 0，任何阈值判定都会误触发低档分支。
 *       `failsafe_in_flight` 在这里清零，否则链路恢复后灯效仍停在 FAILSAFE。
 */
void linkUpCallback()
{
  Serial8.println("Link is up!");
  isLinkUp = true; // 设置链接状态为正常
  failsafe_in_flight = false;  // 链路恢复，清除失控保护标志
  s_ever_linked = true;  // 记录"曾建立链路"（区分上电无信号/断链灯效）
}

/**
 * @brief CRSF 断链回调（失控保护）：按“地面/飞行”两种语境改写通道值
 *
 * 判据收敛在 `include/FailsafeLinkLossPlan.h`（纯平台无关，宿主测试穷举真值表）：
 *   在空中 = 已解锁 AND (油门有动力 OR 已离地)。
 * 空中：保持解锁(1500)、CH1/CH2/CH4 归中、CH3 归中（AUTO_ALTITUDE 下 50% 落在
 * 中心死区内 → 目标垂速 0 → 定高）、CH7 落 AUTO_ALTITUDE 中档(1500)，
 * 其余通道压最低 988；地面：全部 988，电机锁定。
 *
 * ★2026-10-31 审计修复（P1-2/P1-3）：
 *   ① 旧判据用“油门 > 1100”代理“在空中”。AUTO_ALTITUDE 下油门杆是升降速率
 *      指令（中心 50%、死区 ±10%，<40% 即下降，0% = -1 m/s），空中主动下降时
 *      杆位与地面待机同形 → 被误判成地面 → CH5 写 988 → 空中上锁、电机停转。
 *      现改为以臂状态为必要条件、油门动力或离地高度为佐证。
 *   ② 旧实现把 CH3 压到 988（0%），空中被高度环解释成“以 1 m/s 稳定下降”，
 *      与 VER-004 记载的“保持解锁并转 AUTO_ALTITUDE 定高”不一致；现改为归中。
 *   ③ 旧实现只把 CH1/CH2/CH4 归中，THROTTLE 落在 else 分支，属实现与注释不符。
 *
 * @note `failsafe_in_flight` 同时供灯效（FAILSAFE 红 SOS）判定；链路恢复时由
 *       `linkUpCallback()` 清除。调用时 `raw_rc_values` 仍是断链前最后一帧有效值。
 */
void linkDownCallback()
{
  static_assert(bfs::failsafe::kMaxChannels == RC_INPUT_MAX_CHANNELS,
                "断链通道计划长度必须与 RC_INPUT_MAX_CHANNELS 一致");

  Serial8.println("Link is down! Failsafe activated.");
  isLinkUp = false;
  s_led_crsf_stats_seen = false;

  bfs::failsafe::Inputs in;
  in.arm_us = raw_rc_values[bfs::failsafe::kChArm];
  in.throttle_us = raw_rc_values[bfs::failsafe::kChThrottle];
  in.estimated_height_m = estimated_height;  // EKF 相对起飞点高度（向上为正）

  bfs::failsafe::Plan plan{};
  bfs::failsafe::computeLinkLossPlan(in, plan);
  failsafe_in_flight = plan.in_flight;  // 记录失控保护模式

  for (int i = 0; i < RC_INPUT_MAX_CHANNELS; ++i)
  {
    raw_rc_values[i] = plan.channels[i];
  }
}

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

void setup_crsf_uart()
{
  receiverSerial.begin(s_rc_baud, SERIAL_8N1);
  while (!receiverSerial)
  {
    ; // 等待串口初始化完成
  }
  Serial8.print("Receiver Serial1 (ELRS) Initialized at ");
  Serial8.print(s_rc_baud);
  Serial8.println(" baud.");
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
static void onAnoRxFrame(uint8_t funcCode, uint8_t *data, uint16_t len,
                         uint8_t rxSumCheck, uint8_t rxAddCheck)
{
  ano_rx_total++;

  // 需要回传校验帧的功能码 (安全协议要求: 参数写入/命令控制类帧必须返回 0x00 校验帧)
  if (funcCode == ANO_FUNC_PARAM_CMD || funcCode == ANO_FUNC_PARAM_WRITE_READ)
  {
    // 回传源帧真实校验值（SC_GET/AC_GET），地面站据此确认通信完成
    // TX 非阻塞保护: 缓冲不足时跳过回传, 避免阻塞控制环
    if (Serial6.availableForWrite() >= 12) // 0x00 校验帧 = 8 帧开销 + 3 DATA + 1 余量
    {
      s_ano_port->sendDataCheck(funcCode, rxSumCheck, rxAddCheck);
      ano_rx_check_sent++;
    }

    // 0xE0 参数命令: 检查是否为"读取设备信息"命令
    // 协议定义 DATA[0] 为 CMD 码: 0x00=读取设备信息, 0x01=读取参数个数, 0x02=读取参数值, 0x03=读取参数信息
    if (funcCode == ANO_FUNC_PARAM_CMD && len >= 1 && data[0] == 0x00)
    {
      // 0xE3 设备信息帧 = 8 帧开销 + DATA(9 + nameLen)，本机 27B
      if (Serial6.availableForWrite() >= 40)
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
    s_dbg_port->println(F("[DBG] 已解锁，自动退出调试模式，遥测恢复"));
    s_dbg_mode = false;
    s_dbg_port = &Serial6;
    s_dbg_last_activity_ms = 0;
    anoVarsListCancel();
    return;
  }

  if (!s_dbg_mode) {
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
  // ★ 2026-09-01 修复（MAJOR）：叠加 rxStalled 门控——AnoCom 帧跨 tick 分片时
  //   续帧字节不是 0xAB，会被扫描器当 DBG 文本吞掉（帧毁 + _rxIndex 卡死）。
  if (!s_dbg_mode && !s_mav_active && !AnoCom.rxStalled()) {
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
  // Serial8 只用于 printf 输出、不承载 AnoCom 帧，因此可直接 read（无需 Serial6 的
  // peek/帧头保护）；进入后 s_dbg_port 指向 Serial8，命令回显与打印都走 USB。
  if (!s_dbg_mode && !g_hil_mode) {
    while (Serial8.available() && !s_dbg_mode) {
      const int c = Serial8.peek();
      // AnoCom 帧头：停止消费，整帧留给 AnoComUsb.receiveData() 解析
      // （BFS_ANOCOM_ON_USB 时该口同时承载参数链路，不能用 DBG 扫描器吞字节）
      if (c == ANO_FRAME_HEAD) {
        dbg_line_len = 0;
        break;
      }
      Serial8.read();
      if (c == '\n') {
        if (dbg_line_len == 3 && dbg_line[0] == 'D' && dbg_line[1] == 'B' && dbg_line[2] == 'G') {
          // 2026-12-05：解锁状态下拒绝进入 DBG（同 Serial6 口径）。
          if (g_is_unlocked) {
            dbg_line_len = 0;
            Serial8.println(F("[DBG] 已解锁，拒绝进入调试模式（保持遥测与时序）"));
            break;
          }
          s_dbg_mode = true;
          s_dbg_port = &Serial8;
          dbg_line_len = 0;
          Serial8.println(F("[DBG] Debug mode ON (USB Serial8). Type 'help' / 'exit'."));
          return;
        }
        dbg_line_len = 0;
      } else if (dbg_line_len < (int)(sizeof(dbg_line) - 1)) {
        dbg_line[dbg_line_len++] = (char)c;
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
  if (s_mav_active) {
    // 上行：逐字节喂 mavlink_parse_char（MAVLINK_COMM_0 静态零初始化即用）
    // 同时识别 DBG 转义序列：MAVLink 模式无 AnoCom DBG 扫描，若不识别，
    // 只能物理复位才能切回 AnoCom。转义字节不喂 MAVLink。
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
  // ★ USB 调试口的 AnoCom 上行（参数读写/变量请求）：匿名上位机插 USB 也能调参。
  //   下行遥测仍只走 Serial6（避免 USB 口被 200Hz 遥测占满、影响 DBG 文本可读性）。
  // ★ HIL 模式下必须跳过：Serial8 此刻是 HIL 二进制注入口，receiveData() 会
  //   while(available) 读空缓冲区去找 0xAB 帧头，把 HIL 帧的字节整批吃掉。
  //   它和上面的 DBG 扫描器、handleImuTask 的 hil_link::poll 是同一个口上的
  //   三个消费者，谁也拿不到完整数据；任务按注册顺序执行，所以丢帧取决于
  //   哪一拍先到期——表现为随机的注入丢失，而不是稳定失败。
  if (!g_hil_mode)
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
#endif
  // ★ 2026-08-10 上行自愈：_rxIndex 半帧冻结（available()=0 时退出循环，
  //   _rxIndex 卡 1-7 → 后续帧头错位永凑不齐 → 上行哑火，下行照发）。
  //   冻结 >100ms 强制复位——正常半帧间隙（CLI 连续发帧）远小于此。
  {
    static uint32_t rx_stall_since = 0;
    if (AnoCom.rxStalled())
    {
      if (rx_stall_since == 0)
        rx_stall_since = millis();
      else if (millis() - rx_stall_since > 100)
      {
        AnoCom.rxReset();
        rx_stall_since = 0;
      }
    }
    else
    {
      rx_stall_since = 0;
    }
  }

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
  // ★ 2026-11-06 遥测降载（微空 LR24 空速 20K = 2.5 KB/s）：
  //   原分频按 921600 全速链路设计，总发送量 6.9 KB/s（约 55 kbps），超出空速 2.7 倍，
  //   模块内部丢弃约 79% 的帧 —— 实测所有功能码统一掉到 21.24 Hz 就是这个原因
  //   （固件侧 ano_skip=0、调度 200Hz 均正常，问题在无线侧容量）。
  //   降载后 1847 B/s（14.8 kbps），留 26% 余量；姿态/控制保 20Hz，低频帧降到 1–5Hz。
  // ★ 2026-11-06 榨干 20K 档余量（实测 558 帧/s 只占 58%，还有 42% 没用）：
  //   原则——核心状态（IMU 原始/姿态/位置/速度/控制）应尽量贴近控制环频率，
  //   辅助量（PWM/角速度副本/状态字）降频腾带宽。
  //   负载大头：IMU 200Hz（振动分析）+ 欧拉 100Hz + 位置/控制 50Hz；
  //   2026-11-12 模式 100→5Hz、欧拉 200→100Hz、位置 100→50Hz、GPS 由 2Hz 改跟随定位率。
  //   无线侧容量有限，过载会均匀丢帧（见上 21.24Hz 现象），故辅助量保持低频。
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

  if (fast_tick || mode_tick || state_tick || pos_tick || bat_tick || rc_tick || pwm_tick || tspeed_tick || gps_tick || mag_tick)
  {
    // 非阻塞保护：按本 tick 最大组需求检查 TX 缓冲，不足跳过本 tick 发送。
    // ★ 2026-08-10 全面审查修复：最坏组（t≡30 同拍）= RC(20) + disp(86) +
    //   pos(20) + gps(31) + volt(18) ≈ 175B——原守卫 120B 在余量 120-174 时
    //   阻塞写 ~1.9ms（占 5ms 主循环 38%）。保守上限提到 190。
    if (Serial6.availableForWrite() < 190)
    {
      ano_tx_skipped++;
    }
    else
    {
      AnoCom.beginGroup();   // 组模式：同 tick 多帧合并单次 write（COMM-001 A3）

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
          AnoCom.sendIMUData(acc_x_ano, acc_y_ano, acc_z_ano, gyr_x_ano, gyr_y_ano, gyr_z_ano, 0);
        }
        // 0x03 飞控姿态欧拉角（7B）：ROL/PIT/YAW int16 ×100 [deg] + FUSION_STA u8。
        // FUSION_STA 为固件自定义位域：bit7=DETA100 在线、bit6=数据源=DETA100、
        // 低 6 位=nav_system_initialized（EKF 融合状态）。@ref PROTOCOL-001 §二.1.3
        // ★ 2026-11-12 由 200Hz 降到 100Hz：姿态主显示 100Hz 已足够平滑（曲线无台阶），
        //   省下带宽给 GNSS 等有效载荷。IMU 原始量仍 200Hz（振动分析需要）。
        if (att_tick)
        {
          AnoCom.sendAttitudeEuler(roll_ano, pitch_ano, yaw_ano, fusionSta); // `system_id` = 1
        }
        // 0x0A 目标姿态（6B）：3×int16 ×100。★ 第 3 字段在官方手册是目标航向角，
        // 本工程承载的是目标航向**角速率** [deg/s]（航向为纯速率指令，无角度回中），
        // GCS 侧 decode_target_attitude 同口径；字节/缩放不变。@ref PROTOCOL-001 §二.1.9
        if (fast_aux_tick)
        {
          AnoCom.sendTargetAttitude(target_roll_ano, target_pitch_ano, target_yaw_ano);
        }
        // 参数顺序必须与 AnoComProtocol::sendAttitudeControl(ctrlRol, ctrlPit, ctrlThr, ctrlYaw) 一致：
        // 第3个参数是油门、第4个是偏航（曾错位传成 yaw, throttle，导致地面站油门/偏航字段互换）
        // 0x21 姿态控制量（8B）：4×int16，统一 ±5000 量程。本工程语义为
        // alpha_ref_radps2×10 [rad/s²]（角加速度指令）+ thr%×10，非官方“控制量”。
        // @ref PROTOCOL-001 §二.2.2 + 本工程差异对照表（0x21 行）
        if (fast_aux_tick)
        {
          AnoCom.sendAttitudeControl(roll_ctrl_ano, pitch_ctrl_ano, throttle_ctrl_ano, yaw_ctrl_ano);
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
          static uint32_t s_loop_cnt = 0;
          static uint32_t s_loop_win_ms = 0;
          static float s_loop_hz = 0.0f;
          static uint32_t s_health_seq = 0;
          s_loop_cnt++;
          const uint32_t now_ms = static_cast<uint32_t>(millis());
          if (s_loop_win_ms == 0) { s_loop_win_ms = now_ms; }
          if (now_ms - s_loop_win_ms >= 1000U)
          {
            s_loop_hz = s_loop_cnt * 1000.0f /
                        static_cast<float>(now_ms - s_loop_win_ms);
            s_loop_cnt = 0;
            s_loop_win_ms = now_ms;
          }
          const float imu_health_f[9] = {
              g_imu_health_sample_rate_hz,
              static_cast<float>(schedulerCpuPermille()),
              static_cast<float>(schedulerLoopMaxPassUs()),
              s_loop_hz,
              static_cast<float>(schedulerWindowMs()),
              static_cast<float>(anoTelemetryTxSkipCount()),
              imu_ring_drop,
              imu_isr_empty,
              static_cast<float>(s_health_seq++)
          };
          std::memcpy(imu_health, imu_health_f, sizeof(imu_health));
          // 0xF4诊断帧降载：100Hz→约10Hz（空口反压会阻塞主循环，实测导致P1 ring积压）。
          static uint32_t s_imu_health_div = 0;
          // ★ 2026-11-06：0xF4 挂在 fast_tick 里，而 fast_tick 已从 100Hz 提到 200Hz。
          //   分频从 %10 改成 %40 才能维持 5Hz（改前实测跑到了 19Hz，白占 600B/s）。
          if ((++s_imu_health_div % 40U) == 0U)
          {
            AnoCom.sendData(ANO_GND_STATION_ADDR,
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
          static uint32_t s_diag_seq = 0;
          auto put32 = [](uint8_t *p, uint32_t v) {
            p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF;
            p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
          };
          put32(diag + 0, s_diag_seq++);
          put32(diag + 4, millis());
          put32(diag + 8, anoTelemetryTxSkipCount());
          put32(diag + 12, AnoCom.txDropped());
          put32(diag + 16, mavTelemetryTxSkipCount());
          put32(diag + 20, g_nav_gap_max_us / 1000U);
          uint32_t ring_drop = 0, isr_empty = 0;
#ifdef BFS_IMU_ISR_RING
          ring_drop = imuRingDropCount();
          isr_empty = imuIsrEmptyCount();
#endif
          put32(diag + 24, ring_drop);
          put32(diag + 28, isr_empty);
          AnoCom.sendData(ANO_GND_STATION_ADDR,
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
          AnoCom.sendData(ANO_GND_STATION_ADDR, ANO_FUNC_FLEX_DATA_START, act, 12);

    // HIL 下行状态帧（自定义协议，仅 HIL 模式发）：把执行器输出与当前姿态回给电脑，
    // 供 plant 闭环使用。字段顺序与 tools/hil/hil_proto.py 严格一致。
    if (g_hil_mode)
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
        const uint16_t alen = AnoCom.buildFrame(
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
          static uint32_t s_mag_fused_prev = 0;
          if (mag_status.fused != s_mag_fused_prev) { mag_sta |= 0x10; }
          s_mag_fused_prev = mag_status.fused;
          if (mag_status.init_source != 0U) { mag_sta |= 0x20; }
          auto mag_i16 = [](float ut) -> int16_t {
            const float scaled = ut * 10.0f;
            return isfinite(scaled)
                       ? static_cast<int16_t>(constrain(scaled, -32767.0f, 32767.0f))
                       : static_cast<int16_t>(0);
          };
          AnoCom.sendMagPressTempData(mag_i16(mag_smp.x), mag_i16(mag_smp.y),
                                      mag_i16(mag_smp.z), imu_die_temp_c, mag_sta);
        }
      }

      // ---- 位置 50Hz（飞行轨迹分析，2026-11-12 由 100Hz 降）----
      if (pos_tick)
      {
        AnoCom.sendPosOffset(relative_north * 100.0f, relative_east * 100.0f,
                             -relative_down * 100.0f); // 取反为高度 (cm)
      }

      // ---- RC 25Hz（遥控器数据帧，无遥控时 raw_rc 全 0）----
      if (rc_tick)
      {
        AnoCom.sendRCData(raw_rc_values);
      }

      // ---- 核心飞行状态：速度/高度 50Hz（state_tick）；模式解锁独立 5Hz（mode_tick）----
      // ★ 2026-11-06 从原 disp_tick 拆出：速度/高度是判断“有没有在动、掉没掉高度”的
      //   直接依据，低频看不出起飞瞬间变化。
      // ★ 2026-11-12 0x06 模式/解锁由 100Hz 降到 5Hz：它是离散状态字，5Hz（200ms）
      //   足够反映模式/解锁变化，省下带宽给 GNSS 等有效载荷。
      if (mode_tick)
      {
        AnoCom.sendFlightMode(static_cast<uint8_t>(g_current_flight_mode),
                              g_is_unlocked ? 1 : 0, 0, 0, 0);
      }

      if (state_tick)
      {
        // NED 速度（EKF 输出，向上为正；无 GNSS 时 ZUPT/Gravity 闭环约束）
        AnoCom.sendFlightSpeed(INS_GNSS_Packet.velocity_north * 100,
                               INS_GNSS_Packet.velocity_east * 100,
                               -INS_GNSS_Packet.velocity_down * 100);
        // 高度：气压 / 2状态垂直KF / EKF融合（与 EKF 对比用，激光通道空闲）
        AnoCom.sendAltitudeData(baro_altitude, vfk_height, estimated_height, 1);
      }

      // ---- 辅助显示帧：PWM 2Hz + 目标速度 5Hz（调参观察量，无需高频）----
      if (pwm_tick)
      {
        // 0x20 手册语义 = PWM 控制量（0.01% 油门）：mix 输出级电机指令 % → ×100
        AnoCom.sendPWMOutput((uint16_t)constrain(ch3_output * 100.0f, 0.0f, 10000.0f),
                             (uint16_t)constrain(ch4_output * 100.0f, 0.0f, 10000.0f),
                             0, 0, 0, 0, 0, 0);
      }
      if (tspeed_tick)
      {
        AnoCom.sendTargetSpeed(target_speed_x_ano, target_speed_y_ano, target_speed_z_ano);
      }

      // ---- GPS：20Hz 轮询 + 新历元去重，实际帧率跟随 GNSS 定位率（F9P 8Hz / F10N 10Hz）----
      //   2026-11-12 由固定 2Hz 改为跟随接收机：2Hz 远低于定位率，GCS 会漏掉多数 GNSS
      //   更新；按新 PVT 去重后既不漏也不重复旧值。DETA100 模式 ubx PVT 计数不增，
      //   按其输出率约 10Hz（t%20）发送。
      const bool gps_deta100 = (nav_data_source == NavDataSource::DETA100) && deta100_online;
      static uint32_t s_gps_last_pvt = 0;
      const uint32_t gps_cur_pvt = ubx.nav_pvt_count();
      const bool gps_send = gps_deta100 ? (t % 20 == 2) : (gps_cur_pvt != s_gps_last_pvt);
      if (gps_tick && gps_send)
      {
        s_gps_last_pvt = gps_cur_pvt;
        // ★ 2026-08-10 全面审查修复：GPS 遥测数据源按 nav_data_source 分流——
        //   INTERNAL 取 ubx 缓存，DETA100 取 Status/Geodetic 包（两模式不可混用）。
        const bool deta100_gnss = gps_deta100;
        const bool gnss_data_fresh = deta100_gnss ? deta100_online : isGnssDataFreshForNav();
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
        AnoCom.sendGPSInfo1(fix_type, num_sat, lon, lat, h_msl, vn, ve, vd, pdop, sacc, vacc);
        // 氧压（发动机控制器回传，经 0x0D 电压/电流通道承载）+ 电池电压（真实 ADC 采样）
        // 0x0D 电压电流（10B）：5×u16 = bat_V×100、bat_A×100、fc_V×100、fc_A×100、flags。
        // ★ 本工程 fc 两字段被占用为发动机氧压 P1/P2（`receivedP1/P2`，官方上位机忽略），
        // 电池侧为真实 ADC 采样值。@ref PROTOCOL-001 §二.1.13 + 差异对照表（0x0D 行）
        // ★ 2026-11-06：0x0D 已拆到下方 bat_tick(10Hz) 单独发，此处不再重复发送。
      }

      // ---- 电池/氧压 10Hz（★ 2026-11-06 从 gps_tick 拆出，bat_tick=t%20）----
      //   低压告警与氧压监控不该等 1 秒——起飞前电池掉压要立刻看见。
      if (bat_tick)
      {
        AnoCom.sendVoltCurr(bat_voltage_mv / 1000.0f, bat_current_ca / 10.0f,
                            receivedP1, receivedP2, 0);
      }

      AnoCom.endGroup();   // 组缓冲一次 write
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

/**
 * @brief ELRS 电池数据回传任务 (25Hz)
 *
 * 将电池电压/电流映射到 CRSF BATTERY_SENSOR 协议字段，遥控器电量显示。
 * - voltage   = bat_voltage_mv / 100 (协议实际单位 0.1V，EdgeTX precision=1)
 * - current   = bat_current_ca (0.1A) — 未接入时保持 0
 * - remaining = 电池剩余百分比 — 需容量监测，未接入时保持 0
 *
 * 数据源：ADC_BATT (PC5) 电压采样，见 updateBatteryMonitor()。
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

  // 初始化电池数据结构体
  crsf_sensor_battery_t elrsBatteryData;

  // 电压：mV → 0.1V 单位（大端）
  elrsBatteryData.voltage = htobe16((uint16_t)(bat_voltage_mv / 100.0f));

  // 电流：0.1A 单位（大端）
  elrsBatteryData.current = htobe16((uint16_t)bat_current_ca);

  // 剩余容量/百分比：无容量监测时置 0（避免错误显示）
  elrsBatteryData.capacity = 0;
  elrsBatteryData.remaining = 0;

  // 打包并发送电池数据包
  crsf.queuePacket(CRSF_FRAMETYPE_BATTERY_SENSOR, &elrsBatteryData, sizeof(elrsBatteryData));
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

  crsf_sensor_attitude_t attitudeData;
  attitudeData.pitch = htobe16((int16_t)(wrapAnglePi(AHRS_Packet.Pitch) * 10000.0f));
  attitudeData.roll  = htobe16((int16_t)(wrapAnglePi(AHRS_Packet.Roll) * 10000.0f));
  attitudeData.yaw   = htobe16((int16_t)(wrapAnglePi(AHRS_Packet.Heading) * 10000.0f));

  crsf.queuePacket(CRSF_FRAMETYPE_ATTITUDE, &attitudeData, sizeof(attitudeData));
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

  crsf_sensor_baro_vario_t baroData;
  // 高度：米 → 分米（+10000 偏移，满足协议格式）
  int16_t alt_dm = (int16_t)(baro_altitude * 10) + 10000;
  baroData.altitude = htobe16((uint16_t)alt_dm);
  // 垂直速度：m/s → cm/s
  baroData.verticalspd = htobe16((int16_t)(estimated_velocity * 100));

  crsf.queuePacket(CRSF_FRAMETYPE_BARO_ALTITUDE, &baroData, sizeof(baroData));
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

  char modeText[bfs::elrs::kFlightModeFieldChars + 1U];
  bfs::elrs::buildFlightModeText(modeInput, modeText, sizeof(modeText));

  // 文本没变且距上次发送不足保活周期时不发
  static char s_sentText[sizeof(modeText)] = {0};
  static uint32_t s_last_tx_ms = 0;
  static bool s_has_sent = false;
  const uint32_t now = millis();
  if (s_has_sent && (memcmp(modeText, s_sentText, sizeof(modeText)) == 0) &&
      ((now - s_last_tx_ms) < kElrsModeKeepaliveMs))
  {
    return;
  }

  // 非阻塞保护：FLIGHT_MODE 帧净荷 16 字节 + 帧头/CRC 共 20 字节。
  // 放在变化判定之后：因无缓冲而跳过的那一拍不记为已发，下一拍重试，变化不会丢。
  if (Serial1.availableForWrite() < 24)
  {
    elrs_tx_skipped++;
    return;
  }

  crsf_flight_mode_t modeData;
  memset(&modeData, 0, sizeof(modeData));
  strncpy(modeData.flight_mode, modeText, sizeof(modeData.flight_mode) - 1);

  crsf.queuePacket(CRSF_FRAMETYPE_FLIGHT_MODE, &modeData, sizeof(modeData));

  memcpy(s_sentText, modeText, sizeof(s_sentText));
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
 * - altitude             = WGS84 高度 + 1000m 偏移
 * - satellites           = 参与解算卫星数
 *
 * 数据新鲜度：仅当 GNSS 数据新鲜且 3D 定位时发送真实数据，否则发零值。
 *
 * 2026-11-24 修改：无有效定位时全零帧从 10Hz 降到 1Hz（任务周期仍是 100ms）。
 * 全零帧的作用只是让遥控器知道定位丢失（Sats=0），10Hz 重复发没有信息量；
 * ELRS 接收端每种帧只留最新一帧并按到达顺序轮转出队，GPS 帧要拆 4 个空中遥测包。
 */
void sendElrsGpsData()
{
  if (!crsfTelemetryAllowed()) { return; }  // MAVLink 模式下 CRSF 遥测让位（见 rcMavTelemLoop）
  // 复用遥测层同一判定逻辑
  const bool gnss_data_fresh = isGnssDataFreshForNav();
  const bool gnss_valid = gnss_data_fresh && (ubx.fix() >= bfs::Ubx::FIX_3D);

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

  crsf_sensor_gps_t gpsData = {0};
  if (gnss_valid)
  {
    // 经纬度 (度 → 1e-7 度)
    gpsData.latitude = htobe32((int32_t)(ubx.lat_deg() * 1e7));
    gpsData.longitude = htobe32((int32_t)(ubx.lon_deg() * 1e7));

    // 地速：北/东速度合成 (m/s → km/h × 10)
    const float vn = ubx.north_vel_mps(), ve = ubx.east_vel_mps();
    const float ground_speed_mps = sqrtf(vn * vn + ve * ve);
    gpsData.groundspeed = htobe16((uint16_t)(ground_speed_mps * 3.6f * 10.0f));

    // 航向：运动方向 (rad → 度 × 100)，NED 系 atan2(east, north)
    float heading_deg = atan2f(ve, vn) * RAD_TO_DEG;
    if (heading_deg < 0) heading_deg += 360.0f;
    gpsData.heading = htobe16((uint16_t)(heading_deg * 100.0f));

    // 高度：WGS84 椭球高 + 1000m 偏移（协议要求）
    gpsData.altitude = htobe16((uint16_t)(Geodetic_Pos_Packet.height + 1000.0f));

    // 卫星数
    gpsData.satellites = (uint8_t)ubx.num_sv();
  }
  // 数据不新鲜或无 3D 定位时保持全零，遥控器显示无效
  if (!gnss_valid)
  {
    s_last_invalid_tx_ms = millis();
    s_has_sent_invalid = true;
  }

  crsf.queuePacket(CRSF_FRAMETYPE_GPS, &gpsData, sizeof(gpsData));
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

  // 只带实际用到的 1 个温度槽；source_id 在前，温度为大端 int16
  uint8_t tempPayload[3];
  const int16_t temp_deci = static_cast<int16_t>(temperature * 10.0f);
  tempPayload[0] = 0U;  // source_id：0 = FC（含所有 ESC）
  tempPayload[1] = static_cast<uint8_t>((temp_deci >> 8) & 0xFF);
  tempPayload[2] = static_cast<uint8_t>(temp_deci & 0xFF);

  crsf.queuePacket(CRSF_FRAMETYPE_TEMP, tempPayload, sizeof(tempPayload));
}

/**
 * @brief 电池电压采样任务 (10Hz)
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

  // 电流采样未接入（ADC_CURR 无传感器），保持 0
  bat_current_ca = 0.0f;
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
 * @brief 黑匣子记录任务（200Hz）：通道表 → Serial3 CSV + Flash 环形缓冲双写
 *
 * 数据源 = `kBbChannels[]`（唯一事实源，13 通道：姿态/角速率/执行器指令/油门/目标姿态）。
 * 边沿语义：`loggingActive` 上升沿开段（`#LOG_START` + `#FIELDS` 列名），下降沿写
 * `#LOG_END` 与 Flash E 帧。`loggingActive = isDatalogging || dbgLogging`，其中
 * `dbgLogging` 由 DBG `datalog <s>` 强制置位并带超时——不能直接改 `isDatalogging`，
 * 它每帧被 flight_control 按真实解锁状态覆盖。
 * @note Flash 侧只 `logPush()` 入环形缓冲（非阻塞），真正写 NAND 在
 *       `handleFlashService()`；`kbBc*` 通道数改动需同步 GCS `blackbox.py` 的 S 帧推导。
 */
void handleDataLogging()
{
  // 记录使能 = 真实解锁 OR 调试强制（datalog 命令，不受 flight_control 每帧覆盖）
  // 注意：不能直接改 isDatalogging（flight_control.cpp:89 每帧用 inputs.is_unlocked 覆盖），
  // 用独立调试标志 + 超时
  bool dbgLogging = (s_dbgLogUntil != 0 && (int32_t)(millis() - s_dbgLogUntil) < 0);
  bool loggingActive = isDatalogging || dbgLogging;

  static bool wasLogging = false; // 记录上一次调用时的状态
  static uint32_t segmentId = 0;  // 飞行段编号（从 1 开始）
  static uint32_t segmentStartTms = 0;

  const unsigned long currentTime = millis();

  // —— 检测开始：false → true（飞行段开始）——
  if (loggingActive && !wasLogging)
  {
    segmentId++;
    segmentStartTms = currentTime;

    // Serial3 段头 + 列名（从通道表生成）
    Serial3.print(F("#LOG_START,segment="));
    Serial3.print(segmentId);
    Serial3.print(F(",t_ms="));
    Serial3.println(currentTime);
    Serial3.print(F("#FIELDS,"));
    for (uint8_t i = 0; i < BB_CHANNEL_COUNT; i++) {
      if (i) Serial3.print(F(","));
      Serial3.print(kBbChannels[i].name);
    }
    Serial3.println();

    // ★ 2026-08-09：Flash S 帧改由段头写入自动携带（setSegmentNameProvider，
    //   随段头拼进段起始页）——此处不再单独写（旧实现写游标位、远离段头）
  }

  // —— 正常数据输出 ——
  if (loggingActive)
  {
    // 通道表遍历：组装 payload（Flash 双写）+ Serial3 CSV（非调试强制模式）
    static float d[BB_CHANNEL_COUNT];   // static: 避免大栈
    for (uint8_t i = 0; i < BB_CHANNEL_COUNT; i++) {
      d[i] = kBbChannels[i].get() * kBbChannels[i].scale;
    }

    if (!dbgLogging)   // 调试强制模式跳过 Serial3（避免洪水）
    {
      for (uint8_t i = 0; i < BB_CHANNEL_COUNT; i++) {
        if (i) Serial3.print(F(","));
        Serial3.print(d[i], 3);
      }
      Serial3.println();
    }

    // ★ 2026-11-10 黑匣子禁用：不再往 Flash 缓冲入队。
    //   地面站 Serial3 CSV 仍照常输出，黑匣子由地面站兜底。
    //   原逻辑：if (flash.isPresent()) { s_flashPushCount++; flashLog.logPush(d); }
    (void)s_flashPushCount;
  }

  // —— 检测结束：true → false（飞行段结束）——
  if (!loggingActive && wasLogging)
  {
    Serial3.print(F("#LOG_END,segment="));
    Serial3.print(segmentId);
    Serial3.print(F(",t_ms="));
    Serial3.println(currentTime);
    for (int i = 0; i < 10; i++) Serial3.println();

    // Flash E 帧（飞行段尾）
    if (flash.isPresent()) {
      flashLog.logFlightSegmentEnd((uint16_t)segmentId,
                                   (uint32_t)(currentTime - segmentStartTms),
                                   0);   // 帧数由导出工具统计
    }
  }

  wasLogging = loggingActive; // 更新边沿检测状态
}

// [已迁移至 main.cpp] handleDeta100 (依赖 DETA100_module.h 函数)

/**
 * @brief 上位机轨迹规划/观测数据发送（100Hz）：Serial5 74 字节帧（18×float32）
 *
 * 帧结构：`0xAA | 18×float32(本机小端) | 0x55`（总长 74 B），字段顺序固定：
 *  `[0] auto_flag`（已解锁且处于自动/制导意图 0/1）、`[1] fire_flag`（轨迹规划开始 0/1）、
 *  `[2] fc_time`（s）、`[3..5] p_n/p_e/p_u`（m，N/E/U，第 3 分量向上为正，相对起飞点）、
 *  `[6..8] v_n/v_e/v_u`（m/s，N/E/U，第 3 分量向上为正）、`[9..11] roll/pitch/yaw`（rad）、
 *  `[12..14] wx/wy/wz`（rad/s，机体系 FRD）、
 *  `[15..17] acc_u/acc_e/acc_n`（m/s²，U/E/N 顺序，净加速度不含 1g，指令无效时填 0）。
 * @note ① 位置/速度第 3 分量向上为正（`+estimated_height`/`+estimated_velocity`）；
 *           旧 34 B 分支是 NED 向下为正（带负号），两分支不可混用同一份字段表。
 *        ② 末三轴刻意按 U/E/N 排列，与 `handleGuidanceCommands` 下行 14 B 帧同序。
 *        ③ `auto_flag` 取"意图位"而非解析后的飞行模式：点火开关一开
 *           `trajectoryPlanningStarted` 即为真，避免 `determine_control_mode()` 的
 *           500 ms 超时把模式打回 MANUAL 后，本机不发 auto=1 → 制导机不发指令 →
 *           时间戳永不刷新 → 永久停在 MANUAL 的死锁。
 *        ④ `UPLINK_18FLOAT=0` 编译回 34 B/8 float 旧 G1 接口，字段与字节序逐字节不变。
 * @ref  PROTOCOL-001（Serial6 AnoCom，本帧为 Serial5 私有协议，不在其内）
 */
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
 * @details 与私有 74 B 帧承载同样的量，但用两条标准消息：
 *          - LOCAL_POSITION_NED(32)：位置 N/E/D + 速度 N/E/D
 *          - ATTITUDE(30)：欧拉角 + 机体角速度
 *          900 Kbaud 下两条 40 B 帧 @100Hz = 8 KB/s，与私有帧 7.4 KB/s 相当，
 *          但每帧自带 CRC-16，串口误码可检出（私有帧没有校验）。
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

/**
 * @brief 机载链路下行位置/速度帧（AnoCom float 帧，或按配置改发 MAVLink）
 * @note ① 协议选择由全局 `g_onboard_link_proto` 决定（DBG `onboard mavlink`
 *         切换）：0=AnoCom 定长 float 帧，1=MAVLink 标准消息。
 *       ② `auto_intent` 取"意图位"而非模式通道判决——模式通道无中值滤波，
 *         档位切换抖动会让制导机反复 _reset_guidance()。
 *       ③ 帧长受 UPLINK_18FLOAT 控制（18 字段/34B 旧帧），两种布局的 [0]
 *         语义不同：18 字段是意图位，34B 必须保持 trajectoryPlanningStarted。
 */
void sendPositionVelocityData()
{
  // 机载电脑链路走 MAVLink 时改发标准消息（DBG `onboard mavlink` 切换）
  if (g_onboard_link_proto == 1)
  {
    sendPositionVelocityDataMavlink();
    return;
  }

  // auto_flag 取"意图位"（报告 §3.3）：模式通道无中值滤波，档位切换会抖，
  // 用 raw_rc 判档会让制导机 _reset_guidance()；用同拍全局量最稳。
  // 仅 18 字段分支使用；34 B 旧帧的 [0] 必须保持 trajectoryPlanningStarted 原义。
#if UPLINK_18FLOAT
  const bool auto_intent =
      g_is_unlocked &&
      (g_current_flight_mode == AUTO_POSITION ||
       g_current_flight_mode == GUIDED ||
       trajectoryPlanningStarted); // 请求 GUIDED 但被 500 ms 超时打回 MANUAL 的窗口
#endif

  // 1. 组帧：数组维度与下面的循环上界共用 kPosVelFloatCount，避免漏改一处
  float data_to_send[kPosVelFloatCount] = {
#if UPLINK_18FLOAT
      auto_intent ? 1.0f : 0.0f,               // [0] 自动/制导意图标志
      trajectoryPlanningStarted ? 1.0f : 0.0f, // [1] 点火/轨迹规划开始标志
      millis() / 1000.0f,                      // [2] 本机时间 (秒)
      relative_north,                          // [3] 相对北向位置 p_n (m)
      relative_east,                           // [4] 相对东向位置 p_e (m)
      estimated_height,                        // [5] 相对天向位置 p_u (m, Up+)
      INS_GNSS_Packet.velocity_north,          // [6] 北向速度 v_n (m/s)
      INS_GNSS_Packet.velocity_east,           // [7] 东向速度 v_e (m/s)
      estimated_velocity,                      // [8] 天向速度 v_u (m/s, Up+)
      AHRS_Packet.Roll,                        // [9] 滚转角 (rad)
      AHRS_Packet.Pitch,                       // [10] 俯仰角 (rad)
      AHRS_Packet.Heading,                     // [11] 航向角 (rad, [0,2π))
      IMU_Packet.gyroscope_x,                  // [12] 机体 x 角速度 (rad/s)
      IMU_Packet.gyroscope_y,                  // [13] 机体 y 角速度 (rad/s)
      IMU_Packet.gyroscope_z,                  // [14] 机体 z 角速度 (rad/s)
      g_nav_cmd_accel_valid ? g_nav_cmd_accel_up_mps2 : 0.0f, // [15] acc_u (m/s²)
      g_nav_cmd_accel_valid ? g_nav_cmd_accel_e_mps2 : 0.0f,  // [16] acc_e (m/s²)
      g_nav_cmd_accel_valid ? g_nav_cmd_accel_n_mps2 : 0.0f,  // [17] acc_n (m/s²)
#else
      static_cast<float>(trajectoryPlanningStarted), // [0] 点火/轨迹规划开始标志 (0或1)
      millis() / 1000.0f,                            // [1] 时间 t (秒)
      // 位置数据使用相对位置
      relative_north,    // [2] 相对北向位置 rx
      relative_east,     // [3] 相对东向位置 ry
      -estimated_height, // [4] 相对地向位置 rz
      // 速度 (NED系, 米/秒) - 来自DETA100 INS_GNSS_Packet
      INS_GNSS_Packet.velocity_north, // [5] 北向速度 vx
      INS_GNSS_Packet.velocity_east,  // [6] 东向速度 vy
      -estimated_velocity             // [7] 地向速度 vz，使用气压计融合速度
#endif
  };

  // 2. 构建帧头和帧尾（帧尾索引由字段数派生，不会写错位置）
  serial5Buffer[0] = 0xAA;
  serial5Buffer[1 + kPosVelFloatCount * 4] = 0x55;

  // 3. 将每个float数据直接填充到缓冲区
  //    字节序 = STM32 原生小端（memcpy 直拷内存字节）；早期 floatToBigEndianBytes
  //    大端版本已废止，上位机（GCS/server 轨迹接口、Serial5 解析脚本）须按小端解码。
  for (int i = 0; i < kPosVelFloatCount; i++)
  {
    // 数据从缓冲区的第1个字节开始存放 (索引1)，每个float占4字节
    memcpy(&serial5Buffer[1 + i * 4], &data_to_send[i], sizeof(float));
  }

  // 4. 通过Serial5发送完整数据帧（18 字段 74 字节 / 8 字段 34 字节）
  // 非阻塞保护：TX 缓冲不足时跳过本帧，避免阻塞控制环。
  if (ONBOARD_LINK_UART.availableForWrite() < kPosVelFrameLen)
  {
    g_posvel_tx_skipped++;
    return;
  }
  ONBOARD_LINK_UART.write(serial5Buffer, kPosVelFrameLen);

  // 目标要求「读 Serial5 下行」：HIL 模式下同一帧再发一份到 Serial8。
  // 上位机按 0xAA | N×float32 | 0x55 解析，与真实 Serial5 完全同格式。
  if (g_hil_mode)
  {
    Serial8.write(serial5Buffer, kPosVelFrameLen);
  }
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
 *       ③ 帧尾校验失败时若当前字节又是 0xAA 则原地重同步，否则回找帧头。
 */
void handleGuidanceCommands()
{
  // --- 静态状态保持 (Static State Persistence) ---
  // 机载电脑链路走 MAVLink 时改走 MAVLink 解包
  if (g_onboard_link_proto == 1)
  {
    handleGuidanceCommandsMavlink();
    return;
  }

  static PacketState current_state = PacketState::WAIT_HEADER;
  static uint8_t payload_buffer[GUIDANCE_CMD_PAYLOAD_LEN];
  static uint8_t payload_index = 0;

  // --- 临时变量 ---
  uint8_t byte_in;
  uint8_t processed_count = 0;

  // 循环读取串口，直到缓冲区空或达到单次处理上限
  while (ONBOARD_LINK_UART.available() && processed_count < MAX_BYTES_PER_LOOP)
  {
    byte_in = ONBOARD_LINK_UART.read(); // 读取一个字节
    processed_count++;        // 计数器累加

    switch (current_state)
    {
    // -----------------------------------------------------------
    // 状态 1: 寻找帧头
    // -----------------------------------------------------------
    case PacketState::WAIT_HEADER:
      if (byte_in == GUIDANCE_CMD_HEADER) // 0xAA
      {
        current_state = PacketState::RX_PAYLOAD;
        payload_index = 0; // 重置载荷索引
      }
      break;

    // -----------------------------------------------------------
    // 状态 2: 接收数据载荷 (12 Bytes)
    // -----------------------------------------------------------
    case PacketState::RX_PAYLOAD:
      payload_buffer[payload_index++] = byte_in;

      // 如果收满了12个字节，切换状态去检查帧尾
      if (payload_index >= GUIDANCE_CMD_PAYLOAD_LEN)
      {
        current_state = PacketState::WAIT_TAIL;
      }
      break;

    // -----------------------------------------------------------
    // 状态 3: 校验帧尾并解码
    // -----------------------------------------------------------
    case PacketState::WAIT_TAIL:
      if (byte_in == GUIDANCE_CMD_TAIL) // 0x55 -> 校验成功
      {
        // --- 1. 零拷贝解析 (Zero-Copy Parsing) ---
        // 变量名已修改：从 raw_throttle/tilt 更改为 raw_acc_*
        // 对应关系：
        // Packet Byte 0-3  -> Accel Up (原 throttle 位置)
        // Packet Byte 4-7  -> Accel East (原 tilt_E 位置)
        // Packet Byte 8-11 -> Accel North (原 tilt_N 位置)
        float raw_acc_U, raw_acc_E, raw_acc_N;

        // 使用 memcpy 防止内存对齐问题
        memcpy(&raw_acc_U, &payload_buffer[0], sizeof(float));
        memcpy(&raw_acc_E, &payload_buffer[4], sizeof(float));
        memcpy(&raw_acc_N, &payload_buffer[8], sizeof(float));

        // --- 2. 安全性检查 (Sanity Check) ---
        // 更新了校验逻辑：
        // 1. 检查 NaN/Inf
        // 2. 检查数值范围是否符合 m/s^2 的物理直觉
        //    旧逻辑的 -5.0~5.0 可能对垂直加速度不够用 (急升可能需要更大)
        //    使用 fabsf 取绝对值进行判断更简洁
        bool is_valid = isfinite(raw_acc_U) && isfinite(raw_acc_E) && isfinite(raw_acc_N) &&
                        (fabsf(raw_acc_E) < MAX_SAFE_ACCEL_XY) &&
                        (fabsf(raw_acc_N) < MAX_SAFE_ACCEL_XY) &&
                        (fabsf(raw_acc_U) < MAX_SAFE_ACCEL_Z);

        if (is_valid)
        {
          // --- 3. 更新全局原子变量 ---
          guidance_accel_U_cmd = raw_acc_U;
          guidance_accel_E_cmd = raw_acc_E;
          guidance_accel_N_cmd = raw_acc_N;

          new_guidance_command_received = true;
          last_guidance_command_millis = millis();
          g_guidance_rx_frames++;
          g_guidance_rx_last_ms = last_guidance_command_millis;

          // 诊断：需要观测指令逐帧值时用 DBG 命令读 guidance_accel_*_cmd，
          // 不要在 500Hz 任务内打印（Serial8 阻塞会挤占控制环时间片）。
        }
        else
        {
          // 可以在这里添加错误计数或警告，说明接收到了非法的加速度值
          g_guidance_rx_bad++;
        }

        // 成功接收一帧后，回到寻找下一帧头的状态
        current_state = PacketState::WAIT_HEADER;
      }
      else
      {
        // --- 关键优化：快速重同步 (Fast Resync) ---
        if (byte_in == GUIDANCE_CMD_HEADER)
        {
          current_state = PacketState::RX_PAYLOAD;
          payload_index = 0;
        }
        else
        {
          current_state = PacketState::WAIT_HEADER;
        }
      }
      break;

    default:
      current_state = PacketState::WAIT_HEADER;
      break;
    }
  }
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
  inputs.ever_linked = s_ever_linked;
  inputs.failsafe = failsafe_in_flight;
  inputs.crsf_link_stats_seen = s_rc_proto == RcProto::Crsf && s_led_crsf_stats_seen;
  inputs.link_quality = static_cast<uint8_t>(s_elrs_lq);
  inputs.link_stats_ms = s_elrs_ls_last_ms;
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

/**
 * @brief Flash 黑匣子后台写任务（低优先级）
 *
 * 每 tick 调用 flashLog.logService()（内部预算 W25N01GV_LOG_MAX_WRITES 帧），
 * 从 RAM 环形缓冲批量写页到 NAND。页编程 ~0.7ms/页，2 页 = 1.4ms 阻塞，
 * 对 100Hz 任务（10ms 周期）占 14% —— 可接受（CAN_RX_MAX_PER_TICK 同款预算模式）。
 */
/**
 * @brief Flash 黑匣子后台写任务（100Hz）：把环形缓冲落盘到 W25N01GV
 *
 * 与 CAN 的互斥：写页期间置 `s_flashWriting`，并在**实际写了页**之后把
 * `s_flashWritingUntil` 推到 `now+50ms`，`handleCANBus()` 在这段时间内直接返回。
 * @note 每 tick 刷新窗口 = 窗口永不过期 → CAN 遥测被永久关闭（2026-09-01 BLOCKER），
 *       因此只能用 pagesWritten() 变化来判定“真的写过”。
 */
void handleFlashService()
{
  // 调试黑匣子强制记录超时自动复位（datalog 命令；不动 isDatalogging，
  // 它由 flight_control 每帧按真实解锁状态维护）
  if (s_dbgLogUntil != 0 && (int32_t)(millis() - s_dbgLogUntil) >= 0)
  {
    s_dbgLogUntil = 0;
  }

  // ★ 2026-11-10 用户指令：禁用黑匣子页写。任务保留在调度表里（删任务会扰动调度序列），
  //   这里直接返回，不调用 flashLog.logService()，从而不产生任何 SPI NAND 擦除/编程。
  (void)s_flashServiceCount;
  return;
  // ★ Flash 写页互斥：写页 + 之后 50ms 跳过 CAN（MCP2515 需足够时间恢复，
  //   否则超时 reset → SPI2 OVR 卡死）。每 200ms 写 1 页，跳 50ms CAN 可接受。
  //   ★ 2026-09-01 修复（BLOCKER）：原实现每 tick（100Hz）无条件刷新互斥窗口
  //   → 50ms 窗口永不过期 → handleCANBus 的跳过条件恒真 → CAN 遥测永久关闭。
  //   仅在实际写了页（pagesWritten 变化）时才刷新窗口。
  const uint32_t pagesBefore = flashLog.pagesWritten();
  s_flashWriting = true;
  flashLog.logService();
  if (flashLog.pagesWritten() != pagesBefore)
  {
    s_flashWritingUntil = millis() + 50;
  }
  s_flashWriting = false;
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
static void mavWriteNonBlocking(const uint8_t *buf, uint16_t len)
{
  if (Serial6.availableForWrite() >= static_cast<int>(len) + 4)
  {
    Serial6.write(buf, len);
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
  if (Serial6.availableForWrite() < 200) return;

  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];

  // ====================================================================
  // HEARTBEAT (1Hz)
  // ====================================================================
  if (call_count % 200 == 0)
  {
    ControlMode mode = getControlMode((float)raw_rc_values[6]);
    bool armed = (raw_rc_values[4] > 1500);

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

    uint16_t vbat_mv = (uint16_t)constrain((float)bat_voltage_mv, 0.0f, 65535.0f);
    int16_t ibat_ca = -1;     // 电流未知 (cA)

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
    voltages[0] = (uint16_t)constrain((float)bat_voltage_mv, 0.0f, 65535.0f); // 真实 ADC（原硬编码 12600）
    uint16_t voltages_ext[4] = {0};

    mavlink_msg_battery_status_pack(1, MAV_COMP_ID_AUTOPILOT1, &msg,
                                    0, MAV_BATTERY_FUNCTION_ALL,
                                    MAV_BATTERY_TYPE_LIPO, INT16_MAX,
                                    voltages, -1, -1, -1, -1, 0,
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
 *       150ms 以免累积超过 IWDG 3.0s 窗口；flash export 在循环内主动 `kickIwdg()`。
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

      // ---- 解析命令 ----
      // ★ 2026-11-05：param 子命令（读写参数注册表，与 AnoCom 0xE0/0xE1 同语义）
      if (strncmp(line, "param", 5) == 0 && (line[5] == '\0' || line[5] == ' ')) {
        // 2026-12-05：解锁状态下拒绝写参数（只读查询仍放行），避免飞行中误改。
        {
          const char *p = line + 5;
          while (*p == ' ') ++p;
          if (g_is_unlocked && strncmp(p, "set", 3) == 0) {
            serial.println(F("[DBG] 已解锁，拒绝执行 param set（保持飞控时序）"));
            return;
          }
        }
        debugParamCmd(serial, line + 5);
      }
      else if (strcmp(line, "hil") == 0 || strncmp(line, "hil ", 4) == 0)
  {
    // HIL 硬件在环开关：开启后 Serial8 不再当文本控制台，改收 DETA100 二进制帧，
    // 并按 50Hz 回发 HIL 状态帧（0xAA 0x55 头）。Serial4 完全不受影响。
    const char *arg = line + 3;
    while (*arg == ' ')
    {
      ++arg;
    }
    if (strcmp(arg, "on") == 0)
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
        g_hil_gnss = HilGnssInjection{};
        g_hil_last_rc_ms = 0U;
        g_hil_last_imu_ms = 0U;
        g_hil_last_gnss_ms = 0U;
        g_hil_last_baro_ms = 0U;
        hil_link::resetParser();
        isLinkUp = false;  // 等注入帧重新建立链路，不继承上一次的解锁态
        g_hil_mode = true;
        s_dbg_port->println(F("[DBG] HIL ON: injection active, telemetry resumed"));
        // ★ 必须退出 DBG：handleAnoCom 在 s_dbg_mode 为真时直接 return，
        //   遥测（含 0xF1 与 HIL 下行帧）全部停发。实测留在 DBG 里时
        //   Serial5 转发正常（另一任务）但 0x81/0xF1 恒为 0。
        //   HIL 的下行是直接 Serial8.write，不依赖 s_dbg_port，所以退出 DBG 后照样发。
        s_dbg_mode = false;
        s_dbg_port = &Serial6;
        s_dbg_last_activity_ms = 0;
        anoVarsListCancel();
      }
    }
    else if (strcmp(arg, "off") == 0)
    {
      g_hil_mode = false;
      // 退出即清干净：残留的 GNSS 注入值与时间戳会让下一次 hil on 带上旧状态，
      // 半帧残留会让首帧解析错位。isLinkUp 一并复位，等真实接收机重新建立。
      g_hil_gnss = HilGnssInjection{};
      g_hil_last_rc_ms = 0U;
      g_hil_last_imu_ms = 0U;
      g_hil_last_gnss_ms = 0U;
      g_hil_last_baro_ms = 0U;
      hil_link::resetParser();
      isLinkUp = false;
      s_dbg_port->println(F("[DBG] HIL OFF: Serial8 back to debug console"));
    }
    else
    {
      s_dbg_port->println(F("[DBG] usage: hil on|off"));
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
        serial.println(F("[DBG]   datalog <secs>    - force blackbox logging N seconds"));
        serial.println(F("[DBG]   flash <export|...> - blackbox flash ops"));
        serial.println(F("[DBG]   magcal            - 磁力计椭球标定状态（型号/采样/参数/引导进度）"));
        serial.println(F("[DBG]   magcal guided     - 大疆式两圈引导校准（水平一圈→机头朝下一圈，自动拟合）"));
        serial.println(F("[DBG]   magcal start|stop - 自由采集：开始/停止采样（绕三轴缓慢旋转 ≥30 样本）"));
        serial.println(F("[DBG]   magcal fit        - 椭球拟合（硬铁+软铁），质量门通过自动应用"));
        serial.println(F("[DBG]   magcal save|load|clear|erase - 标定持久化（内部Flash）/加载/清空"));
        serial.println(F("[DBG]   i2cscan           - I2C 双总线诊断（地址应答 + 空闲电平 + WHO_AM_I）"));
  serial.println(F("[DBG]   ekfbias           - 陀螺零偏估计与静止零角速度量测统计（漂移根因）"));
        serial.println(F("[DBG]   vars              - 变量上报状态（通用变量注册表，2026-08-10）"));
        serial.println(F("[DBG]   vars list         - 全部注册变量（名称/类型/ID）"));
        serial.println(F("[DBG]   vars add <name>   - 加入上报集合（≤16；0xF2 帧 + MAVLink 曲线）"));
        serial.println(F("[DBG]   vars remove <name>/clear - 移出/清空"));
        serial.println(F("[DBG]   vars rate <hz>    - 上报频率 1-200Hz（默认 50）"));
        serial.println(F("[DBG]   proto <anocom|mavlink> - 遥测协议运行时切换（GCS↔QGC/MP）"));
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
      else if (strcmp(line, "i2cscan") == 0) {
        if (g_is_unlocked) {
          serial.println(F("[DBG] 已解锁，拒绝执行 i2cscan（保持飞控时序）"));
          return;
        }
        // I2C 总线在线诊断：逐地址探测 + 空闲电平 + 芯片身份
        debugI2cScan(serial);
      }
      else if (strcmp(line, "magprobe") == 0) {
        // 运行期重新探测磁力计：用于区分「上电时序问题」与「驱动/器件问题」
        const bool ok = magSensor.begin(&MagWire);
        serial.print(F("[DBG] magprobe ret="));
        serial.print(ok ? 1 : 0);
        serial.print(F(" chip="));
        serial.println(magSensor.chipName());
      }
      else if (strcmp(line, "ekfbias") == 0) {
        // 陀螺零偏与静止辅助诊断：判「静止零角速度量测有没有真正在工作」。
        // 判据：fused/attempt 应随静置持续增长（Z 轴高信任）；gbias 模长应逐步收敛；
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
        // 用独立调试标志判断。验证 Flash 双写链路用。
        int secs;
        if (sscanf(line + 7, "%d", &secs) == 1) {
          secs = constrain(secs, 1, 60);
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
      else if (strcmp(line, "imufifo") == 0) {
        // 一次性 FIFO 自检：开 FIFO、等 20 ms、读最多 8 个 Packet 3、再关。
        // 只用于地面诊断，不改变控制路径；数据用于确认 header/量纲/SPI 批量读。
        if (IMU == nullptr) {
          serial.println(F("[DBG] imufifo: IMU null"));
        } else {
          const int en = IMU->enableFifo();
          if (en < 0) {
            serial.println(F("[DBG] imufifo: enable failed"));
          } else {
            delay(20);
            ImuFifoSample smp[8];
            const int n = IMU->readFifo(smp, 8);
            serial.print(F("[DBG] imufifo n="));
            serial.println(n);
            if (n > 0) {
              for (int i = 0; i < n; ++i) {
                serial.print(F("  ax=")); serial.print(smp[i].acc[0], 3);
                serial.print(F(" ay=")); serial.print(smp[i].acc[1], 3);
                serial.print(F(" az=")); serial.print(smp[i].acc[2], 3);
                serial.print(F(" gx=")); serial.print(smp[i].gyr[0], 3);
                serial.print(F(" gy=")); serial.print(smp[i].gyr[1], 3);
                serial.print(F(" gz=")); serial.println(smp[i].gyr[2], 3);
              }
            }
            IMU->disableFifo();
          }
        }
      }
      else if (strcmp(line, "imufifohist") == 0) {
        // FIFO 包数直方图：未解锁时临时开 FIFO，每 1ms 读 8 包上限，统计
        // 每次实际拿到的包数，再关闭。只做地面诊断，不接控制路径。
        if (IMU == nullptr) {
          serial.println(F("[DBG] imufifohist: IMU null"));
        } else if (g_is_unlocked) {
          serial.println(F("[DBG] imufifohist refused: locked required"));
        } else if (IMU->enableFifo() < 0) {
          serial.println(F("[DBG] imufifohist: enable failed"));
        } else {
          uint16_t hist[9] = {0};
          uint32_t total = 0;
          uint16_t ts_first = 0, ts_last = 0;
          bool ts_seen = false;
          const uint32_t t0 = micros();
          for (int i = 0; i < 200; ++i) {
            delay(1);
            ImuFifoSample smp[8];
            const int n = IMU->readFifo(smp, 8);
            if (n >= 0 && n <= 8) {
              ++hist[n];
              total += static_cast<uint32_t>(n);
              if (n > 0) {
                if (!ts_seen) { ts_first = smp[0].timestamp; ts_seen = true; }
                ts_last = smp[n - 1].timestamp;
              }
            }
          }
          const uint32_t dt_us = micros() - t0;
          IMU->disableFifo();
          serial.print(F("[DBG] imufifohist calls=200 n="));
          for (int i = 0; i <= 8; ++i) {
            serial.print(hist[i]);
            if (i < 8) serial.print('/');
          }
          serial.print(F(" total="));
          serial.print(total);
          serial.print(F(" avg="));
          serial.print(total / 200.0f, 3);
          serial.print(F(" elapsed_ms="));
          serial.print(dt_us / 1000.0f, 1);
          serial.print(F(" ts0="));
          serial.print(ts_first);
          serial.print(F(" ts1="));
          serial.println(ts_last);
        }
      }
      else if (strncmp(line, "tasks", 5) == 0) {
        // 任务调度统计（2026-12-05 改为按需采集）：统计默认关闭以省 CPU。
        // 首次执行自动开启并提示，2s 后再执行即可读到完整窗口。
        if (!g_taskProfEnabled) {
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
        serial.print(F(" lq="));
        serial.print(s_elrs_lq, 0);
        serial.print(F(" ls_frames="));
        serial.print(s_elrs_ls_frames);
        serial.print(F(" ls_age_ms="));
        if (s_elrs_ls_last_ms == 0)
        {
          serial.print(-1);
        }
        else
        {
          serial.print(millis() - s_elrs_ls_last_ms);
        }
        serial.print(F(" nav_gap_max_ms="));
        serial.println(g_nav_gap_max_us / 1000.0f, 1);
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
        serial.println(baro_aid.reject_count);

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
        serial.println(g_nav_tilt_sigma_deg, 2);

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
        serial.print(g_onboard_link_proto == 1 ? F("mavlink") : F("private"));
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
        dbgMode = false;
      }
      else if (strncmp(line, "reset", 5) == 0) {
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
      else if (strncmp(line, "onboard", 7) == 0) {
    // ★ 2026-11-07 机载电脑（Serial5）链路协议切换：不重烧固件
    //   private = 私有协议（74B/14B）；mavlink = MAVLink offboard
    const char *oarg = line + 7;
    while (*oarg == ' ') oarg++;
    if (strncmp(oarg, "mavlink", 7) == 0) {
      g_onboard_link_proto = 1;
      serial.println(F("[DBG] onboard: MAVLink（LOCAL_POSITION_NED+ATTITUDE 下行 / SET_POSITION_TARGET_LOCAL_NED 上行）"));
    } else if (strncmp(oarg, "private", 7) == 0) {
      g_onboard_link_proto = 0;
      serial.println(F("[DBG] onboard: 私有协议（74B 下行 / 14B 上行）"));
    } else {
      serial.print(F("[DBG] onboard: 当前="));
      serial.println(g_onboard_link_proto == 1 ? F("mavlink") : F("private"));
      serial.println(F("[DBG]   onboard private  - 私有协议（默认）"));
      serial.println(F("[DBG]   onboard mavlink  - MAVLink offboard 通道"));
    }
  }
  else if (strncmp(line, "proto", 5) == 0) {
        // ★2026-08-10 遥测协议运行时切换（不重烧）：anocom=AnoCom（GCS 默认）/
        // mavlink=MAVLink v2（QGC/MP 可连）。上行解析随协议切换禁用。
        const char *arg = line + 5;
        while (*arg == ' ') arg++;
        if (strncmp(arg, "mavlink", 7) == 0) {
          s_mav_active = true;
          serial.println(F("[DBG] proto: MAVLink v2 (QGC/MP 可连；AnoCom 遥测暂停)"));
        } else if (strncmp(arg, "anocom", 6) == 0) {
          s_mav_active = false;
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
      else if (strncmp(line, "rcbaud", 6) == 0) {
        // 运行时改 RC 串口波特率：扫档定位接收机实际配置（ELRS CRSF 默认 420000，
        // MAVLink 模式源码硬编码 460800）。切换会重开 Serial1 并清两个解析器状态。
        const char *arg = line + 6;
        while (*arg == ' ') arg++;
        if (*arg != '\0') {
          const unsigned long b = strtoul(arg, nullptr, 10);
          if (b >= 9600UL && b <= 3000000UL) {
            s_rc_baud = static_cast<uint32_t>(b);
            crsf.begin(s_rc_baud);
            mavlinkRc.reset();
            serial.print(F("[DBG] rcbaud: "));
            serial.print(s_rc_baud);
            serial.println(F(" (Serial1 已重开)"));
          } else {
            serial.println(F("[DBG] rcbaud: 非法值，范围 9600..3000000"));
          }
        } else {
          serial.print(F("[DBG] rcbaud: 当前="));
          serial.println(s_rc_baud);
          serial.println(F("[DBG] rcbaud: 用法 rcbaud <baud>"));
        }
      }
      else if (line[0] == 'r' && line[1] == 'c' && (line[2] == '\0' || line[2] == ' ')) {
        // 打印 16 通道与链路状态：验证 CRSF/MAVLink 两条路径最终落到的通道值是否合理
        serial.print(F("[DBG] rc: link="));
        serial.print(isLinkUp ? F("up") : F("down"));
        serial.print(F(" proto="));
        serial.print(rcInputProto() == 1 ? F("mavlink") : F("crsf"));
        serial.print(F(" baud="));
        serial.println(s_rc_baud);
        for (int i = 0; i < RC_INPUT_MAX_CHANNELS; ++i) {
          serial.print(F("  CH"));
          serial.print(i + 1);
          serial.print('=');
          serial.print(raw_rc_values[i]);
          if ((i + 1) % 4 == 0) {
            serial.println();
          } else {
            serial.print(' ');
          }
        }
      }
      else if (strncmp(line, "rcproto", 7) == 0) {
        // RC 输入协议切换（CRSF ↔ MAVLink）。只切串口解析路径，
        // 不改波特率/引脚；切换后立即按断链处理，等新协议首帧重建链路。
        const char *arg = line + 7;
        while (*arg == ' ') arg++;
        if (strncmp(arg, "mavlink", 7) == 0) {
          rcInputSetProto(1);
          serial.println(F("[DBG] rcproto: MAVLink RC_CHANNELS_OVERRIDE（更新率上限 100Hz）"));
        } else if (strncmp(arg, "crsf", 4) == 0) {
          rcInputSetProto(0);
          serial.println(F("[DBG] rcproto: CRSF（逐包输出）"));
        } else {
          serial.print(F("[DBG] rcproto: 当前="));
          serial.println(rcInputProto() == 1 ? F("mavlink") : F("crsf"));
          serial.print(F("[DBG]   frames="));
          serial.print(mavlinkRc.channelFrames());
          serial.print(F(" dropped="));
          serial.print(mavlinkRc.droppedFrames());
          serial.print(F(" lq="));
          serial.print(mavlinkRc.lqPercent());
          serial.print(F(" link="));
          serial.println(mavlinkRc.linkUp() ? F("up") : F("down"));
          // 回传方向：MAVLink 模式下本条应持续增长（证明飞控在往 RX 发遥测）
          serial.print(F("[DBG]   telem_tx="));
          serial.print(rcMavTelemFrames());
          serial.println();
          // 诊断：串口到底有没有数据、首字节是哪种协议（0xFD=MAVLink v2 / 0xC8=CRSF）
          serial.print(F("[DBG]   baud="));
          serial.print(s_rc_baud);
          serial.print(F(" bytes="));
          serial.print(mavlinkRc.bytesIn());
          serial.print(F(" hex="));
          for (uint8_t i = 0; i < mavlinkRc.sniffLen(); ++i) {
            if (mavlinkRc.sniff()[i] < 0x10) {
              serial.print('0');
            }
            serial.print(mavlinkRc.sniff()[i], HEX);
            serial.print(' ');
          }
          serial.println();
          serial.println(F("[DBG] rcproto: 用法 rcproto mavlink|crsf"));
        }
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
  else if (strncmp(args, "test", 4) == 0) {
      // ★ 2026-09-01 修复：写读回测含页编程，解锁态拒绝（同 erase）
      if (g_is_unlocked) {
        serial.println(F("[DBG] test refused while UNLOCKED (page program stalls scheduler)"));
      } else {
    serial.println(F("[DBG] write-readback test..."));
    serial.flush();
    // 写 5 帧（用递增 payload）到当前游标
    uint8_t payload[W25N01GV_LOG_PAYLOAD];
    for (int i = 0; i < 5; i++) {
      for (uint16_t j = 0; j < sizeof(payload); j++) payload[j] = (uint8_t)(i * 31 + j);
      serial.print(F("[DBG] push#"));
      serial.println(i);
      serial.flush();
      flashLog.logPush(payload);
      serial.print(F("[DBG] pushed ok, buffered="));
      serial.println(flashLog.buffered());
      serial.flush();
    }
    serial.print(F("[DBG] pushed 5 frames, buffered="));
    serial.println(flashLog.buffered());
    serial.flush();
    // 手动 service 一次写光（测试用，正常由 handleFlashService 后台写）
    for (int s = 0; s < 5; s++) {
      serial.print(F("[DBG] service#"));
      serial.print(s);
      serial.flush();
      flashLog.logService();
      serial.print(F(" pages="));
      serial.print(flashLog.pagesWritten());
      serial.print(F(" buffered="));
      serial.print(flashLog.buffered());
      serial.print(F(" progErr="));
      serial.println(flash.lastProgError());
      serial.flush();
    }
    serial.print(F("[DBG] after service: written="));
    serial.println(flashLog.written());
    serial.print(F("[DBG] buffered="));
    serial.println(flashLog.buffered());
    // 读回最后写入页验证 magic（v2: 页内多帧，检查页首帧）
    if (flashLog.written() > 0) {
      uint32_t page = flashLog.cursorPage() - 1;
      static uint8_t buf[W25N01GV_PAGE_SIZE];   // static: 避免栈溢出
      bool ok = flashLog.debugReadPage(page, buf, sizeof(buf));
      serial.print(F("[DBG] readback page="));
      serial.print(page);
      serial.print(F(" ok="));
      serial.println(ok ? F("YES") : F("NO"));
      if (ok) {
        serial.print(F("[DBG] magic=0x"));
        serial.print(buf[0], HEX);
        serial.print(buf[1], HEX);
        serial.print(F(" type="));
        serial.println(buf[2], HEX);   // 0x49=I 0x50=P
      }
    }
      }  // else (!unlocked)
  }
  else if (strncmp(args, "findseg", 7) == 0) {
    // 扫描所有段头，返回最新有效段的起始页（导出工具自动定位用）
    // 输出格式: [DBG] seg=<n> page=<startPage> tms=<startTms>
    uint8_t hdr[W25N01GV_LOG_SEG_HDR_SIZE];
    int16_t lastSeg = -1;
    uint32_t lastPage = 0, lastTms = 0;
    uint16_t segCount = W25N01GV_BLOCK_COUNT / W25N01GV_LOG_SEG_BLOCKS;
    for (uint16_t s = 0; s < segCount; s++) {
      uint32_t page = (uint32_t)s * W25N01GV_LOG_SEG_BLOCKS * W25N01GV_PAGES_PER_BLOCK;
      if (flashLog.debugReadPage(page, hdr, sizeof(hdr)) &&
          hdr[0] == W25N01GV_LOG_MAGIC0 && hdr[1] == W25N01GV_LOG_MAGIC1) {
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
    // 批量导出页数据：flash export <startPage> <count>
    // 每页输出完整 2048B 原始数据（v2 页内打包多帧 I/P 混合），
    // python 工具按 magic 同步切帧解析。输出为原始字节。
    // ★ 2026-12-05 补解锁护栏（与 erase / test 一致）：
    //   单次最多 1000 页 × 2048 B = 2 MB，按 USB 实测 ~125 KB/s 需十余秒；
    //   内层 while 只用 delay(1)+kickIwdg() 排空，不返回调度器，控制环与导航
    //   在这段时间完全不跑。看门狗被喂所以不会复位，等于静默停摆。
    //   原实现缺这道检查，空中误发一条 DBG 命令即可触发。
    if (g_is_unlocked) {
      serial.println(F("[DBG] export refused while UNLOCKED (blocks scheduler, ground use only)"));
    } else {
    uint32_t startPage, count;
    if (sscanf(args + 6, "%lu %lu", &startPage, &count) == 2 &&
        startPage < W25N01GV_TOTAL_PAGES && count > 0) {
      if (count > 1000) count = 1000;
      serial.print(F("[DBG] export start="));
      serial.print(startPage);
      serial.print(F(" count="));
      serial.println(count);
      serial.flush();   // 让提示先发出，再输出二进制

      static uint8_t buf[W25N01GV_PAGE_SIZE];   // static: 避免栈溢出
      for (uint32_t i = 0; i < count; i++) {
        // ★★ 2026-08-08 流控修复（v2）：PC（USB 串口）实际吞吐 ~125KB/s <
        //    固件 2M 发送速率，整页 serial.write(2048) 会阻塞在满 TX 缓冲
        //    （缓冲仅 1024B），阻塞期间无法喂狗 → IWDG 3s 复位打断导出。
        //    v1 用 availableForWrite()>=2048 等待条件恒假（缓冲 1024），
        //    固件死循环——现改为分块写：每块 ≤ 当前可用空间（不阻塞），
        //    等待/块间均喂狗。
        uint32_t page = startPage + i;
        if (!flashLog.debugReadPage(page, buf, W25N01GV_PAGE_SIZE)) {
          continue;
        }
        uint8_t *p = buf;
        uint16_t remain = W25N01GV_PAGE_SIZE;
        while (remain > 0) {
          int freeSpace = serial.availableForWrite();
          if (freeSpace <= 0) {
            kickIwdg();
            delay(1);
            continue;
          }
          uint16_t n = (remain < (uint16_t)freeSpace) ? remain : (uint16_t)freeSpace;
          serial.write(p, n);   // n ≤ 可用空间 → 非阻塞
          p += n;
          remain -= n;
          kickIwdg();
        }
      }
      serial.println();
    } else {
      serial.println(F("[DBG] usage: flash export <startPage> <count>"));
    }
    }   // end !g_is_unlocked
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
static magcal::MagCalStats s_lastMagCalFitStats;
static bool s_hasMagCalFit = false;

static const char *magCalStageName(magcal::GuideStage st)
{
    switch (st)
    {
    case magcal::GuideStage::HORIZONTAL: return "水平旋转(第1圈)";
    case magcal::GuideStage::NOSE_DOWN:  return "机头朝下(第2圈)";
    case magcal::GuideStage::DONE:       return "两圈完成";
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
 *            - 磁力计总线 Wire1（SDA=PB7 / SCL=PB6，I2C1）
 *            - 气压计总线 IIC2（SDA=PB11 / SCL=PB10，I2C2）
 *          并对磁力计总线上的 0x0E 读 WHO_AM_I(0x00) 确认芯片身份。
 * @note 判据：磁力计接在 I2C1 时，I2C1 应出现 0x0E 且 WHO_AM_I=0x10，
 *          同时 I2C2 只应出现 0x77（DPS310）；两处都有则说明模块仍在 I2C2 上。
 *          SDA/SCL 空闲恒低说明总线被拉住（供电缺失/线序错/器件损坏）。
 * @note 只读诊断：仅发起地址探测与 GPIO 电平读取，不写任何寄存器、不改配置。
 */
static void debugI2cScan(Uart &serial)
{
    // I2C1（PB7/PB6）为待测总线：用临时 TwoWire 对象探测，扫描完 end() 释放，
    // 不改动磁力计/气压计正在使用的 IIC2，也不会把 I2C1 长期占为固件总线。
    // 磁力计总线由 MagWire 常驻持有（I2C1），直接扫描，无需临时对象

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

    for (const BusProbe &b : buses)
    {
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
    }

    // 磁力计身份判据：I2C1 上的 0x0E 读 WHO_AM_I(0x00) 期望 0x10。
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
    const int ist_id = read_reg(MagWire, 0x0E, 0x00);
    serial.print(F("[DBG] whoami IST8310[I2C1 0x0E:0x00]="));
    if (ist_id < 0)
    {
        serial.print(ist_id);
    }
    else
    {
        serial.print(F("0x"));
        serial.print((uint8_t)ist_id, HEX);
    }
    serial.println(F(" (expect 0x10)"));
    serial.println(F("[DBG] i2cscan done. 0x0E=IST8310 0x0D=QMC5883L 0x77=DPS310"));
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
    const bool armed = (raw_rc_values[4] > 1500);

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
                // 引导拟合结果就绪：同步给 save 链路（保证 `magcal save` 可用）
                s_lastMagCalFitStats = magSensor.guideFitStats();
                s_hasMagCalFit = true;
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
        if (s_hasMagCalFit)
        {
            serial.println(F("[DBG]   last fit:"));
            magCalPrintStats(serial, s_lastMagCalFitStats);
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
        magSensor.guideStop(); // 与引导模式互斥
        if (magSensor.calSampleCount() < magcal::MagCalCollector::kMinSamples)
        {
            serial.print(F("[DBG] MagCal fit: too few samples ("));
            serial.print(magSensor.calSampleCount());
            serial.print(F(" < "));
            serial.print(magcal::MagCalCollector::kMinSamples);
            serial.println(F("), keep rotating"));
            return;
        }
        magcal::MagCalParams p;
        magcal::MagCalStats st;
        p.identity();
        if (magSensor.calFit(p, st))
        {
            magSensor.setCal(p);
            s_lastMagCalFitStats = st;
            s_hasMagCalFit = true;
            serial.println(F("[DBG] MagCal fit: PASS, applied. Params:"));
            magCalPrintParams(serial, p);
            serial.println(F("[DBG]   quality:"));
            magCalPrintStats(serial, st);
            serial.println(F("[DBG]   -> `magcal save` to persist, `magcal stop` to end collection"));
        }
        else
        {
            s_lastMagCalFitStats = st;
            s_hasMagCalFit = true;
            serial.println(F("[DBG] MagCal fit: REJECTED (quality gate failed). Diagnostics:"));
            magCalPrintStats(serial, st);
            serial.println(F("[DBG]   hints: rotate full 3D sphere / more samples / away from"));
            serial.println(F("[DBG]          magnetic interference (motors, tools, metal desk)"));
        }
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
        if (!s_hasMagCalFit)
        {
            serial.println(F("[DBG] MagCal save: run `magcal fit` in this session first"));
            return;
        }
        serial.println(F("[DBG] MagCal save: erasing + programming internal flash sector (~1-2s)..."));
        serial.flush();
        const bool ok = magcal::storeSave(magSensor.calParams(),
                                          s_lastMagCalFitStats.count,
                                          s_lastMagCalFitStats.residualRms);
        serial.println(ok ? F("[DBG] MagCal save: OK (verified readback)") : F("[DBG] MagCal save: FAILED"));
    }
    else if (strcmp(args, "load") == 0)
    {
        magcal::MagCalParams p;
        p.identity();
        if (magcal::storeLoad(p) && magSensor.setCal(p))
        {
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
