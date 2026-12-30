/**
 * @file    rc_receiver.cpp
 * @module  固件/遥控接收机
 * @brief   处理 Serial1 上的 CRSF 与 MAVLink RC、链路回调和接收机诊断
 * @details 保持两种输入协议互斥，经现用通道表和断链计划向控制层发布状态。
 * @theory  N/A（串口输入与协议装配）
 * @frame   N/A（RC 通道编号；断链判据的相对高度向上为正）
 * @units   PWM 等效值 µs，波特率 bit/s，链路计数无量纲，时间 ms
 * @see     FailsafeLinkLossPlan.h、mavlink_rc.h
 */
#include "rc_receiver.h"
#include "state_data.h"
#include "FailsafeLinkLossPlan.h"
#include "mavlink_rc.h"
#include "rc_mav_telem.h"
#ifdef BFS_UNIFIED_RUN_MODE
#include "PilotHil.h"
// 虚拟飞行中只有真实 Serial1 的两个合法通道回调能够续期，链路统计帧不算。
static void publishPilotChannels(bool complete=true)
{
  if (run_mode::automatic() && g_hil_mode) {
    pilot_hil::receiver().received(raw_rc_values,millis());
    return; // 此时回调来自透传注入，绝非物理开关
  }
  const uint32_t now=millis();
  if (complete) run_mode::observeRc(raw_rc_values,now);
  // 自动 HIL 待机只凭物理帧判断能否重启，不能以真实杆量驱动控制器。
  if (run_mode::automatic()) {
    for (int i=0;i<RC_INPUT_MAX_CHANNELS;++i) raw_rc_values[i]=0;
  }
  if (run_mode::pilot()) pilot_hil::receiver().received(raw_rc_values,now);
  if (run_mode::bench() && !isLinkUp) linkUpCallback();
}
#endif

#include <cstdlib>
#include <cstring>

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

/**
 * @brief CRSF 通道回调：把 16 通道 PWM(988-2012) 拷入 `raw_rc_values`
 *
 * @note 上电无信号时 `raw_rc_values` 全 0，任何 `raw_rc[x] < 阈值` 的开关判定都会
 *       误触发低档分支；同类判定必须用 `isLinkUp` 门控（见 AGENTS.md 踩坑记录）。
 */
static void packetChannels()
{
  // 获取遥控通道值并存储到 raw_rc_values 数组
  for (int i = 0; i < RC_INPUT_MAX_CHANNELS; ++i)
  {
    raw_rc_values[i] = crsf.getChannel(i + 1); // 获取通道的值
  }
#ifdef BFS_UNIFIED_RUN_MODE
  publishPilotChannels();
#endif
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

// 链路回调和统计回调在本文件实现。
static void elrsLinkStatsCallback(crsfLinkStatistics_t *ls);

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
#ifdef BFS_UNIFIED_RUN_MODE
  publishPilotChannels(mavlinkRc.freshBootChannels());
#endif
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
  crsf.onPacketChannels = &packetChannels;
  crsf.onLinkUp = &linkUpCallback;
  crsf.onLinkDown = &linkDownCallback;
  crsf.onPacketLinkStatistics = &elrsLinkStatsCallback;
}

/**
 * @brief RC 输入轮询：按当前协议把 Serial1 字节流交给对应解析器
 */
void rcInputPoll()
{
  if (s_rc_proto == RcProto::Mavlink)
  {
    const uint32_t now = millis();
    mavlinkRc.loop(now);
    // ★ 回传必须同协议：ELRS RX 在 MAVLink 模式下只转发 MAVLink 帧，
    //   飞控若继续发 CRSF 遥测帧会被 RX 直接丢弃（遥控器上无数据）。
    if (!run_mode::automatic()) rcMavTelemLoop(now);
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
  return !run_mode::automatic() && s_rc_proto == RcProto::Crsf;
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
static void elrsLinkStatsCallback(crsfLinkStatistics_t *ls)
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
  if (!g_hil_mode)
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
 * 空中：保持解锁(2000)、CH1/CH2/CH4 归中、CH3 归中（AUTO_ALTITUDE 下 50% 落在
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

  if (!g_hil_mode)
    Serial8.println("Link is down! Failsafe activated.");
  isLinkUp = false;
#ifdef BFS_UNIFIED_RUN_MODE
  run_mode::physical()=run_mode::PhysicalRc{};
#endif
  s_led_crsf_stats_seen = false;

  bfs::failsafe::Inputs in;
  in.arm_us = raw_rc_values[bfs::failsafe::kChArm];
  in.throttle_us = raw_rc_values[bfs::failsafe::kChThrottle];
  in.estimated_height_m = estimated_height;  // EKF 相对起飞点高度（向上为正）

  bfs::failsafe::Plan plan{};
  bfs::failsafe::computeLinkLossPlan(in, plan);
  // 台架待机不使用物理开关判空中。飞行模式保持原失控判据。
  failsafe_in_flight = plan.in_flight && !run_mode::flightHold() &&
      (!run_mode::bench() || (g_hil_mode && g_is_unlocked));

  for (int i = 0; i < RC_INPUT_MAX_CHANNELS; ++i)
  {
    raw_rc_values[i] = plan.channels[i];
  }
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

/// @brief 读取供状态灯和调试控制台使用的接收机链路快照。
RcLinkDiagnostics rcLinkDiagnostics()
{
  return {s_ever_linked, s_rc_proto == RcProto::Crsf && s_led_crsf_stats_seen,
          s_elrs_lq, s_elrs_ls_frames, s_elrs_ls_last_ms};
}

/// @brief 处理 rc、rcbaud 或 rcproto，保留控制台原有命令语义。
bool handleRcDebugCommand(Uart &serial, const char *line)
{
  if (strncmp(line, "rcbaud", 6) == 0) {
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
    // 切换 RC 输入协议和对应波特率，先按断链处理，再等待新协议首帧。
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
  else {
    return false;
  }
  return true;
}
