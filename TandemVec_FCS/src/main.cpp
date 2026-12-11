/**
 * @file    main.cpp
 * @module  固件/基础设施（初始化、任务注册与主循环）
 * @brief   组装全部子系统：串口/传感器/滤波器/调度器初始化，然后跑主循环
 *
 * @details 输入：上电复位；Serial4 上的 DETA100 探测结果决定 `nav_data_source`；
 *          处理：setup() 按“串口 → DETA100/UBX 数据源锁定 → CRSF → 外设 → PID/滤波器 →
 *                任务注册 → IWDG”顺序初始化；loop() 每轮喂狗 → `crsf.loop()` →
 *                `ubx.Pump()`（仅 INTERNAL 数据源）→ `taskExecutor()`；
 *          输出：调度器任务表 + 200Hz 起的各周期任务（频率表见任务注册段）。
 *          不变量：任务按注册顺序 FIFO 执行，GNC 必须排在耗时的串口发送任务之前；
 *          DETA100 与 UBX 共用 Serial4，二者只能有一个在解析。
 * @theory  N/A（系统集成层）；PID 增益的级联推导见 state_data.cpp 与本文件 §4 注释
 * @ref     COMM-001 §3（200Hz 任务节奏与频率表）；GCS-001 §1（kFlightCtrlParams 可变实例）；
 *          AGENTS.md 硬性代码边界（NavDataSource 上电锁定后不可更改、条件注册顺序）；
 *          AGENTS.md 硬件与串口（SERIAL6_BAUDRATE、IWDG）
 * @frame   N/A（本文件不做坐标变换）；初始化参数坐标语义见各模块头文件
 * @units   时间 ms（任务间隔、看门狗）、µs（micros 时基）；其余见各任务注释
 * @note    ★ DETA100 与 UBX 帧头不同（0xFC vs 0xB5），探测窗口内按帧轮换喂各自解析器，
 *          否则同一次读空循环会互相窃取字节、把另一方的数据当非法帧头丢弃。
 * @note    沿革：原工程名 Coaxial_TVC_Drone_FCS（Rev 5.0 Modular Architecture，作者 LShang），
 *          2026 年演进为纵列双发矢量推力构型，文件名沿用。模块分工：
 *          state_data（全局状态）/ math_utils（纯数学）/ task_scheduler（调度）/
 *          sensor_imu（IMU）/ sensor_peripheral（气压计/光流/角度）/ navigation_task（EKF/KF）/
 *          flight_control（控制律与混控）/ communication（通信遥测）/ ubx_config（GNSS 配置）。
 * @see     src/task_scheduler.cpp、src/communication.cpp、src/navigation_task.cpp、
 *          README.md（模块化架构总览）
 */

// ===== 当前硬件未安装的模块（2026-11-03 用户确认）=====
// 默认关闭，避免空任务/空 SPI 占用调度与启动时间；装回硬件时改为 1 即可。
#ifndef BFS_ENABLE_CAN
#define BFS_ENABLE_CAN 0
#endif
#ifndef BFS_ENABLE_OPTICAL_FLOW
#define BFS_ENABLE_OPTICAL_FLOW 0
#endif

// ===== 模块化头文件 =====
#include "state_data.h"        // 全局变量声明、枚举/结构体定义
#include "math_utils.h"        // 纯数学工具函数 (inline header-only)
#include "task_scheduler.h"    // 任务调度器
#include "sensor_imu.h"        // IMU 传感器
#include "imu_factory.h"       // IMU 型号装配层（任务名/日志用编译期型号名）
#include "sensor_peripheral.h" // 外设传感器
#include "sensor_baro.h"       // DPS310 初始化与采集任务
#include "navigation_task.h"   // 导航与状态估计
#include "ubx_config.h"        // UBX 接收机自动配置（2026-08-09）
#include "flight_control.h"    // 飞行控制
#include "communication.h"     // AnoCom、RC 输入、机载链路与调试
#include "elrs_telemetry.h"  // ELRS 传感器回传
#include "mavlink_bridge.h"    // MAVLink 双向（STATUSTEXT 事件桥接，2026-08-10）
#include "can_bus.h"
#include "ano_params.h"    // 参数注册表读写（上电加载持久化参数用）
#include "param_store.h"       // 参数 Flash 持久化（上电自动加载，2026-12-05）           // CAN 总线通信

// ===== 仅 main.cpp 使用的实现型头文件 =====
// DETA100_module.h 含解析实现和内部静态状态，必须只在 main.cpp 中引入。
#include "DETA100_module.h"            // DETA100 IMU/GNSS 模块驱动
#include "QuaternionMath.h"            // 四元数数学运算
#include "TVC_Control_3rdOrder_Poly.h" // TVC 三阶多项式控制
#include "TVC_Control_Geometric.h"     // TVC 几何控制
#include "GeoDisplacement.h"           // 经纬度位移计算
#include "MAVLink.h"                   // MAVLink 地面站协议

// ===== 硬件看门狗 (IWDG) =====
// 主循环卡死（SPI 挂起/死循环/长时间阻塞）时由 IWDG 硬件复位恢复，避免飞行器失控持续。
// 超时 3.0s（LSI 32kHz ÷ 预分频 256 = 125Hz；reload 374 = 2.99s）。
// 调试时可定义 BFS_DISABLE_IWDG 关闭（IWDG 一旦启用只能断电复位才能关闭）。
#ifndef BFS_DISABLE_IWDG
#include "stm32h7xx_hal_iwdg.h"
static IWDG_HandleTypeDef s_hiwdg;
static void initIwdg(void)
{
  s_hiwdg.Instance = IWDG1;             // STM32H743 单实例编号 IWDG1
  s_hiwdg.Init.Prescaler = IWDG_PRESCALER_256; // 32kHz / 256 = 125Hz
  s_hiwdg.Init.Reload = 374;                   // 125Hz × 2.99s
  s_hiwdg.Init.Window = IWDG_WINDOW_DISABLE;
  if (HAL_IWDG_Init(&s_hiwdg) != HAL_OK)
  {
    Serial8.println("[IWDG] 初始化失败（无看门狗保护运行）");
    mavlinkSendStatustext(MAV_SEVERITY_CRITICAL, "IWDG init failed (no watchdog!)");
  }
  else
  {
    Serial8.println("[IWDG] 硬件看门狗已启用 (3.0s)");
    mavlinkSendStatustext(MAV_SEVERITY_INFO, "IWDG watchdog enabled (3.0s)");
  }
}
// 喂狗需暴露给通信模块：flash export 大页数导出会阻塞任务 >3s，
// 主循环无法喂狗 → IWDG 复位打断导出（2026-08-08 实测 256 页超时复位）。
// 非 static：communication.cpp extern 声明后于 export 循环内喂狗。
void kickIwdg(void) { HAL_IWDG_Refresh(&s_hiwdg); }
#endif // BFS_DISABLE_IWDG

#ifndef BFS_DPS310_TASK_INTERVAL_MS
#define BFS_DPS310_TASK_INTERVAL_MS 7.735f
#endif

#ifdef BFS_TASK_PROFILE
#define BFS_ADD_TASK(function, interval, name) addTaskNamed(function, interval, name)
#else
#define BFS_ADD_TASK(function, interval, name) addTask(function, interval)
#endif

// Vector3 类型的全局变量定义（Vector3 定义在 QuaternionMath.h 中，不能被多个 .cpp 包含）
Vector3 current_omega_dps_body_filtered = Vector3(0.0f, 0.0f, 0.0f);

// ========================================================================
// DETA100 数据接收任务（依赖 DETA100_module.h 中的函数，仅 main.cpp 包含）
// 仅当 nav_data_source == NavDataSource::DETA100 时才被调度执行。
// ========================================================================
/**
 * @brief DETA100 惯性导航模块数据接收与解析任务
 *
 * 从 Serial4 (921600 baud) 读取 DETA100 模块的串口数据帧。
 * 仅当 nav_data_source == NavDataSource::DETA100 时才应被调度执行。
 *
 * 处理流程：
 * 1. Read_DETA100Data: 从串口读取字节，解析协议帧，设置数据就绪标志
 * 2. 检查是否有新数据包到达 (IMU/AHRS/INS_GNSS/Geodetic_Pos/Status)
 * 3. DataUnpacking: 将原始字节缓冲区解析为结构化数据包
 * 4. 更新 DETA100 心跳时间戳，维护在线状态
 * 5. 黄灯闪烁指示 AHRS 数据更新
 */
void handleDeta100()
{
  Read_DETA100Data(Serial4); // 从 Serial4 读取并解析 DETA100 数据帧

  // 检查是否有任何类型的新数据包到达
  if (Data_of_IMU || Data_of_AHRS || Data_of_INS_GNSS || Data_of_Geodetic_Pos || Data_of_Status)
  {
    // 更新 DETA100 心跳时间戳
    deta100_last_frame_ms = millis();
    deta100_online = true;

    // AHRS 数据到达时翻转黄灯，作为数据接收的心跳指示
    if (Data_of_AHRS)
    {
      digitalToggle(LED_yellow);
    }
    DataUnpacking(); // 将原始字节解析为结构化数据包
  }

  // 运行中超时检测
  if (deta100_online && (millis() - deta100_last_frame_ms > DETA100_ONLINE_TIMEOUT_MS))
  {
    deta100_online = false;
    Serial8.println("[DETA100] Offline! Timeout detected.");
    mavlinkSendStatustext(MAV_SEVERITY_WARNING, "DETA100 offline (timeout)");
  }
}

/*
 * ==========================================================================================
 * 系统初始化函数 (setup)
 * ==========================================================================================
 *
 * Arduino 框架入口函数，在 main() 中调用一次。
 * 按照严格的顺序初始化所有硬件外设、传感器驱动、控制算法参数和任务调度器。
 * 初始化失败时通过死循环 + LED 闪烁指示故障类型。
 */
void setup()
{
  // ====================================================================
  // 1. 串口初始化 (按波特率从高到低排列)
  // ====================================================================
  Serial3.begin(1500000);          // USART3: 黑匣子数据记录 (15Mbaud, 最高速)
  // 调试串口波特率：默认 921600（CH343 USB 转串口的常规稳定档）。
  // 测链路上限时用 -DBFS_DBG_UART_BAUD=<值> 覆盖，默认构建行为不变；
  // 详见 tools/hilmon-使用说明.md §7 与 docs/registers/固件调试工具链-2026-11-01.md。
#ifndef BFS_DBG_UART_BAUD
#define BFS_DBG_UART_BAUD 4000000
#endif
  Serial8.begin(BFS_DBG_UART_BAUD); // UART8: USB Type-C 调试输出
  // UART4 每次 begin 都会清 FIFOEN 并恢复框架默认 IRQ 优先级，统一在
  // ubxGnssSerialBegin 内配置并重启接收；后续 UBX 探测/切速也走同一入口。
  (void)ubxGnssSerialBegin(gpsSerialPort, 921600UL); // UART4: DETA100 IMU/GNSS 模块数据输入
  Serial6.begin(SERIAL6_BAUDRATE);  // USART6: AnoCom/MAVLink 地面站通信 (波特率见 state_data.h SERIAL6_BAUDRATE)
  Serial5.begin(921600);           // UART5:  上位机轨迹规划接口 (921600 baud)
  // 与 UART4 同理：921600 下把上行串口 RX 中断提到最高优先级，避免高负载丢字节。
  NVIC_SetPriority(UART5_IRQn, 1);  // 低于 UART4，保证 GNSS 可抢占
  setup_transmitter_uart();        // USART2: 发动机控制器/数据转发 (921600 baud)
  opticalFlowSerial.begin(921600); // UART7:  光流传感器 (921600 baud)

  ubx.Config(&gpsSerialPort); // 将 Serial4 绑定到 UBX 协议解析器 (默认路径，DETA100 检测通过后切换)
  // GNSS 双协议（2026-08-09 库内实现）：kAuto = UBX 优先 + NMEA 兜底。
  // 接收机仅 NMEA 输出（UBX 配置失败/非 u-blox 模块）时自动用 NMEA 合成 epoch。
  // 运行时用 DBG `gpsproto` 查看/切换（含波特率）。
  ubx.SetProtocol(bfs::Ubx::GpsProtocol::kAuto);

  // ====================================================================
  // 1.5 DETA100 上电自动检测
  // ====================================================================
  // 在 Serial4 上检测 DETA100 协议帧。如果检测窗口内收到有效帧，
  // 则切换为 DETA100 数据源，否则保持默认的内置 UBX GNSS 路径。
  //
  // 注意: DETA100 与 UBX 共用 Serial4，两者协议帧头不同 (DETA100=0xFC, UBX=0xB5)。
  // Read_DETA100Data 内部是 while(available()) 读空循环，会把 UBX 字节当成非法
  // DETA100 帧头丢弃; ubx.Pump 同样会读空缓冲并把 DETA100 字节当非 0xB5 丢弃。
  // 若两者在同一次循环里都无差别调用，会互相窃取字节。因此这里按帧轮换:
  // 奇数轮只喂 DETA100 解析器、偶数轮只喂 UBX 解析器，保证两类协议的字节都能进入
  // 各自的状态机，避免一方饿死另一方 (检测窗口内 1ms delay 下轮换频率约 500Hz)。
  {
    Serial8.println("[DETA100] Detecting on Serial4...");
    uint32_t detect_start = millis();
    uint8_t detect_toggle = 0; // 帧轮换计数器: 奇数轮 DETA100, 偶数轮 UBX
    while (millis() - detect_start < DETA100_DETECT_TIMEOUT_MS)
    {
      detect_toggle++;
      if (detect_toggle & 0x01U)
      {
        // 奇数轮: 尝试解析 DETA100 协议帧
        Read_DETA100Data(Serial4);
        if (Data_of_IMU || Data_of_AHRS || Data_of_INS_GNSS || Data_of_Geodetic_Pos || Data_of_Status)
        {
          // 收到 DETA100 有效帧，确认为 DETA100 数据源
          nav_data_source = NavDataSource::DETA100;
          deta100_online = true;
          deta100_detect_done = true;
          deta100_last_frame_ms = millis();
          Serial8.println("[DETA100] Detected! Switching to DETA100 data source.");
          break;
        }
      }
      else
      {
        // 偶数轮: 泵入 UBX 协议，避免纯 UBX GNSS 接收机的数据被丢弃
        if (ubx.Pump(GNSS_PUMP_MAX_BYTES, micros()))
        {
          last_gnss_data_ms = millis();
        }
      }
      delay(1); // 让出 CPU，避免忙等
    }
    if (!deta100_detect_done)
    {
      // 检测窗口内未收到 DETA100 帧，确认为内置数据源
      nav_data_source = NavDataSource::INTERNAL;
      deta100_detect_done = true;
      Serial8.println("[DETA100] Not detected. Using internal IMU+EKF+UBX data source.");
    }
  }

  // ====================================================================
  // 1.6 UBX 接收机自动配置（★2026-08-09，仅 INTERNAL 路径）
  // ====================================================================
  // Serial4 与 DETA100 共用——仅在确认 INTERNAL（无 DETA100）时配置接收机：
  // 波特率探测（含出厂默认 9600 NMEA）→ CFG-PRT 切 921600 → CFG-RATE 10Hz →
  // CFG-MSG NAV-PVT/NAV-EOE → 回读校验。失败不阻塞（回退"已预配置"模式）。
  // 目标值见下方常量；详见 src/ubx_config.cpp 与 docs/reference/sparkfun-ublox-gnss。
  if (nav_data_source == NavDataSource::INTERNAL)
  {
    // 921600 高速率；bad_pvt 的诊断要避免频繁 DBG 打印（会阻塞主循环导致
    // Serial4 RX 缓冲溢出），静默窗口内测试才反映真实链路质量。
    const uint32_t GPS_TARGET_BAUD = 921600UL;
    const uint16_t GPS_NAV_RATE_MS = 100;    // 10Hz
    const uint8_t  GPS_AIRBORNE_G = 4;       // Airborne<4g> 高机动，减接收机内部平滑延迟。
    Serial8.println("[UBXCFG] Auto-configuring GNSS receiver...");
    UbxConfigOptions cfg_opt = kUbxDefaultCfg;
    cfg_opt.target_baud = GPS_TARGET_BAUD;
    cfg_opt.nav_rate_ms = GPS_NAV_RATE_MS;
    cfg_opt.airborne_g = GPS_AIRBORNE_G;
    // ★2026-11-19：全量配置后固化到接收机 NVRAM。以前 persist=false，配置从不落盘，
    //   接收机靠"上次被 u-center 配过"的状态凑合；换接收机/擦除后每次上电都要全量
    //   重配（约 1.5 s），且开机快路径的"已验证"前提不牢。固化后：首次上电全量配置
    //   并写 NVRAM，之后每次上电走快路径（仅 400 ms 验证），稳态零 NVRAM 写入。
    cfg_opt.persist = true;
    const UbxCfgResult cfg = ubxAutoConfig(gpsSerialPort, &cfg_opt);
    Serial8.print("[UBXCFG] detect=");
    Serial8.print(cfg.detected ? "YES" : "NO");
    Serial8.print(" baud=");
    Serial8.print(cfg.detected ? cfg.found_baud : 0);
    Serial8.print(" fast=");
    Serial8.print(cfg.fast_path ? "YES" : "NO");
    Serial8.print(" prt=");
    Serial8.print(cfg.prt_ok ? "OK" : "FAIL");
    Serial8.print(" rate=");
    Serial8.print(cfg.rate_ok ? "OK" : "FAIL");
    Serial8.print(" msg=");
    Serial8.print(cfg.msg_pvt_ok ? "OK" : "FAIL");
    Serial8.print("/");
    Serial8.print(cfg.msg_eoe_ok ? "OK" : "FAIL");
    Serial8.print(" verify=");
    Serial8.println(cfg.verify_ok ? "OK" : "FAIL");
    // ★2026-11-03：检测窗口与配置轮询期间 Serial4 已积压大量 UBX 字节，且
    // ubx.Pump() 把 epoch 入队但导航任务尚未启动；只清队列不够——导航启动后
    // 第一次 Pump 会把积压字节重新解析成历元，再次填满容量 4 的队列（实测
    // 上电 qovf=16）。先排空 UART RX，再 Reset 解析器状态/统计/队列。
    while (gpsSerialPort.available() > 0)
    {
      (void)gpsSerialPort.read();
    }
    ubx.Reset();
  }

  // ====================================================================
  // 2. CRSF 遥控协议初始化
  // ====================================================================
  // ★ 2026-11-25：不再直接 crsf.begin()——该库无参调用会用默认 420000 重开 Serial1，
  //   把 MAVLink 模式要求的 460800 覆盖掉。串口与波特率统一由 rcInputBegin() 负责。
  rcInputBegin();                          // 初始化 RC 输入（按 rc_proto 选波特率，并绑定 MAVLink 解析器）
  crsf.onPacketChannels = &packetChannels; // 注册通道数据回调 (接收到通道值时调用)
  crsf.onLinkUp = &linkUpCallback;         // 注册链路建立回调
  crsf.onLinkDown = &linkDownCallback;     // 注册链路断开回调 (触发失控保护)
  crsf.onPacketLinkStatistics = &elrsLinkStatsCallback; // 注册链路质量回调 (LQ, 弱信号灯效)

  // ====================================================================
  // 3. 硬件外设初始化
  // ====================================================================
  setup_led();                                  // 配置 LED 和点火引脚 (黄灯/绿灯/点火MOS管)
  setupTimer();                                 // 初始化 TIM8 硬件定时器 (2kHz 任务调度中断)
  statusLed.begin();                            // 初始化状态 LED 驱器 (PWM 呼吸灯/闪烁)
  ws2812Led.beginDma(TIM4, TIM_CHANNEL_4);      // WS2812: 启用 TIM4 DMA 方案 (H7, 失败回落 bitbang)
  ws2812Led.begin();                            // 初始化 WS2812 RGB状态灯 (PD15)
  flash.begin();                                // 初始化 W25N01GV NAND Flash (SPI3, 读ID+清写保护)
  flashLog.begin();                             // 初始化 Flash 日志层 (恢复游标)
  flashLog.setSegmentNameProvider(bbSegmentNames); // ★ 2026-08-09：S 帧随段头写入（通道名自描述）
  pinMode(FUEL_PIN, INPUT_PULLUP);              // 燃料液位传感器引脚 (上拉输入)
  analogWriteFrequency(CUSTOM_PWM_FREQUENCY);   // 设置全局 PWM 频率 (333Hz)
  analogWriteResolution(CUSTOM_PWM_RESOLUTION); // 设置全局 PWM 分辨率 (16位)
  analogReadResolution(16);                     // 设置 ADC 分辨率 (16位, 0-65535)

  // ====================================================================
  // ====================================================================
  // 4. PID 参数配置 — 全部从物理量推导（见 state_data.cpp §3.1 注释）
  //
  // 级联闭环: θ/θ_ref = ωn²/(s²+2ζωn·s+ωn²)
  //   速率环 kp 的数值单位为 s^-1，可直接作为理想内环带宽；
  //   外环ωn²=Kp_r×Kp_a,  ζ=Kp_r/(2ωn)
  //
  // Pitch/Roll: Kp_r=16.042818s^-1, Kp_a=2.8（现役参数见 FlightCtrlParams.h）
  // Yaw(差速):  Kp_r=11.459156s^-1, Kp_a=5.0；电机 τm=0.28s 由观测器补偿
  //
  // 速率 PID 输出/积分限幅采用 deg/s^2；进入 ControlOutputs_t 前唯一转换为 rad/s^2。
  // ====================================================================

  // --- Roll/Pitch 外环: 角度误差(deg)→目标角速率(deg/s) ---
  // ★ 2026-08-08 C路径重构：限幅/积分/滤波统一读自 kFlightCtrlParams（§4.0，
  //   构造已带同值，此处保留调用以显式表达"setup 后生效值"）
  rollAnglePID.setOutputLimits(kFlightCtrlParams.att_roll.out_min, kFlightCtrlParams.att_roll.out_max);
  pitchAnglePID.setOutputLimits(kFlightCtrlParams.att_pitch.out_min, kFlightCtrlParams.att_pitch.out_max);
  rollAnglePID.setIntegralLimit(kFlightCtrlParams.att_roll.int_limit);
  pitchAnglePID.setIntegralLimit(kFlightCtrlParams.att_pitch.int_limit);
  rollAnglePID.setIntegralThreshold(kFlightCtrlParams.att_roll.threshold);
  pitchAnglePID.setIntegralThreshold(kFlightCtrlParams.att_pitch.threshold);

  // --- Roll内环: α限幅设极大→PID输出永不截断→调参所见即所得 ---
  // 真正的物理限制(电机力矩/转速)在底层自动生效, 不需要软件复刻
  rollRatePID.setOutputLimits(kFlightCtrlParams.rate_roll.out_min, kFlightCtrlParams.rate_roll.out_max);
  rollRatePID.setIntegralLimit(kFlightCtrlParams.rate_roll.int_limit);
  rollRatePID.setIntegralThreshold(kFlightCtrlParams.rate_roll.threshold);
  rollRatePID.setFilterCoefficient(kFlightCtrlParams.rate_roll.filter_alpha);

  // --- Pitch内环: 同Roll ---
  pitchRatePID.setOutputLimits(kFlightCtrlParams.rate_pitch.out_min, kFlightCtrlParams.rate_pitch.out_max);
  pitchRatePID.setIntegralLimit(kFlightCtrlParams.rate_pitch.int_limit);
  pitchRatePID.setIntegralThreshold(kFlightCtrlParams.rate_pitch.threshold);
  pitchRatePID.setFilterCoefficient(kFlightCtrlParams.rate_pitch.filter_alpha);

  // --- Yaw外环（未启用 enabled=false，参数随结构体）---
  yawAnglePID.setOutputLimits(kFlightCtrlParams.att_yaw.out_min, kFlightCtrlParams.att_yaw.out_max);
  yawAnglePID.setIntegralLimit(kFlightCtrlParams.att_yaw.int_limit);
  yawAnglePID.setIntegralThreshold(kFlightCtrlParams.att_yaw.threshold);

  // --- Yaw内环: 同Roll,α不截断 ---
  yawRatePID.setOutputLimits(kFlightCtrlParams.rate_yaw.out_min, kFlightCtrlParams.rate_yaw.out_max);
  yawRatePID.setIntegralLimit(kFlightCtrlParams.rate_yaw.int_limit);
  yawRatePID.setIntegralThreshold(kFlightCtrlParams.rate_yaw.threshold);
  yawRatePID.setFilterCoefficient(kFlightCtrlParams.rate_yaw.filter_alpha);

  // --- 高度串级 PID ---
  // 外环 (高度 -> 目标垂直速度): 纯比例控制, 输出限幅 ±1.0 m/s
  altitudePositionPController.setOutputLimits(kFlightCtrlParams.alt_pos.out_min, kFlightCtrlParams.alt_pos.out_max);
  // 内环 (垂直速度 -> 目标垂直加速度): PID控制
  // 输出限幅: -18.75 ~ +12.5 m/s^2 (不对称: 向下减速能力 > 向上加速能力)
  altitudeVelocityPIDController.setOutputLimits(kFlightCtrlParams.alt_vel.out_min, kFlightCtrlParams.alt_vel.out_max);
  altitudeVelocityPIDController.setIntegralLimit(kFlightCtrlParams.alt_vel.int_limit);
  altitudeVelocityPIDController.setFilterCoefficient(kFlightCtrlParams.alt_vel.filter_alpha);

  // --- 传感器初始化 ---
  if (!initMagnetometer())
  {
    Serial8.println("WARNING: Magnetometer Init Failed. AUTO modes degraded.");
    // 磁力计失效时AUTO_POS/GUIDED模式航向不可观测，仅手动飞行可用
    // LED_yellow已在下面处理，此处仅记录错误
  }

  const int imu_init_status = initImu();
  if (imu_init_status != 0)
  {
    Serial8.print("Onboard ");
    Serial8.print(compiledImuModelName());
    Serial8.println(" initialization FAILED!");
    Serial6.print("[FATAL] IMU init status=");
    Serial6.println(imu_init_status);
    while (1)
    {
      digitalToggle(LED_yellow);
      delay(200);
    }
  }
  Serial8.print("Onboard IMU initialized successfully: ");
  Serial8.print(IMU->modelName());
  Serial8.print(" @");
  Serial8.print(IMU->actualAccelOdrHz());
  Serial8.println("Hz");

  // ★2026-11-01 IMU 型号无关：Madgwick 更新率跟随后端回报的真实 ODR
  //   （默认 42688=2000Hz、45686=1600Hz，见 imu_odr_config.h），不再写死 2000。
  const uint16_t imu_odr_hz = IMU->actualAccelOdrHz();
  madgwick.begin(imu_odr_hz);

  if (initDPS310() != 0)
  {
    Serial8.println("Onboard DPS310 initialization FAILED! (continuing without baro)");
    // 降级运行: DPS310 失败不阻塞系统, 气压/高度数据缺失需飞控自行处理
  }
  else
  {
    Serial8.println("Onboard DPS310 initialized successfully.");
  }

#if BFS_ENABLE_OPTICAL_FLOW
  lqs48Sensor.begin(opticalFlowSerial);
  mtf02pSensor.begin(opticalFlowSerial);
  Serial8.println("Optical Flow Sensor UART7 Initialized (auto-detect: LQS48 / MTF02P).");
#endif

  // ====================================================================
  // 5.5 CAN 总线初始化 (MCP2515 on SPI2)
  // ====================================================================
  // 独立 SPI2 实例, 与 SPI1 (IMU) 完全隔离。
  // 初始化失败不阻塞系统, CAN 通信功能不可用但飞控正常运行。
#if BFS_ENABLE_CAN
  initCAN();
#endif

  // --- 滤波器初始化 ---
  flowDistanceFilter.initialize(0.0f);
  flowVelXFilter.initialize(0.0f);
  flowVelYFilter.initialize(0.0f);
  estimatedVerticalVelocityFilter.initialize(0.0f);

  // --- 卡尔曼滤波器初始化 ---
  float initial_altitude = 0.0f;
  vertical_estimator.begin(initial_altitude, KF_V_Q_ACCEL, KF_V_Q_BIAS);
  vertical_estimator_2state.begin(initial_altitude, KF_V_Q_POS, KF_V_Q_VEL);
  Serial8.println("Vertical Kalman Filter Initialized.");

  kf_north.begin(kf_h_q_accel, kf_h_q_pos);
  kf_east.begin(kf_h_q_accel, kf_h_q_pos);
  Serial8.println("Horizontal Kalman Filters Initialized.");

  // ====================================================================
  // 任务注册 (addTask 函数名, 执行间隔ms)
  // ====================================================================
  // 调度器无抢占机制，按注册顺序 FIFO 轮询。串口发送类任务（ElrsBattery/
  // PosVelTx）在 TX 缓冲满时会阻塞等待，若排在 GNC 之前会延迟控制环执行。
  // 因此控制执行层提前到这些串口发送任务之前，确保 GNC 优先执行。
  // 例外: handleAnoCom 紧邻 EKF 注册（排在 GNC 之前），目的是同一帧内消费
  // 最新 EKF 输出以减少遥测延迟；其下行发送已加 availableForWrite 非阻塞保护，
  // 上行接收的 TX 回传同样有保护，不会阻塞后续 GNC。
  // 间隔参数单位为毫秒，会被转换为 scheduler::kSchedulerTickHz（6400Hz）滴答数。
  // 注释掉的任务为可选功能，按需启用。
  //
  // 频率总表（名义周期 → 与调度器/COMM-001 对照）：
  //   IMU ODR（运行时决定）handleImuTask：默认 42688→2000Hz(0.5ms,3.2 tick)、
  //                   45686→1600Hz(0.625ms,4 tick)；周期由 actualAccelOdrHz() 反推
  //   ~129 Hz = 7.735ms handleDPS310（分数 tick，见 task_scheduler_interval.h）
  //   500 Hz = 2ms    handleOpticalFlowSensor、handleGuidanceCommands
  //   200 Hz = 5ms    handleDeta100 / handleNavigationSystem / handleAnoCom /
  //                   handleDebugTask / handleVerticalEstimation / runGNCExecutive /
  //                   handleCANBus / handleDataLogging
  //   100 Hz = 10ms   handleStatusLedTask、handleFlashService、sendPositionVelocityData
  //   25 Hz  = 40ms   sendElrsBattery/Attitude/BaroAltitude
  //   10 Hz  = 100ms  sendElrsFlightMode(变化即发+1Hz保活)/Gps(无定位1Hz)/Temp(1Hz净荷3B)、updateBatteryMonitor
  // 注：AnoCom 内部再按 tick 取模分成 100/50/25/10Hz 多档（COMM-001 双环）。

  // --- 传感器采集层 (高频) ---
  // IMU 采样周期 = 1/实际 ODR（不写死 0.5ms）：2kHz→0.5ms(3.2 tick)，
  // 1.6kHz→0.625ms(4 tick)。若强制低速率轮询高速率器件会漏采样。
  const float imu_task_ms = 1000.0f / static_cast<float>(imu_odr_hz);
  BFS_ADD_TASK(handleImuTask, imu_task_ms, compiledImuModelName());      // IMU 数据采集 + 姿态解算（周期随实际 ODR；任务名即编译期型号）
  BFS_ADD_TASK(handleDPS310, BFS_DPS310_TASK_INTERVAL_MS, "DPS310");      // 气压计读取 - 默认约129Hz，贴近128Hz压力输出且保留FIFO余量
#if BFS_ENABLE_OPTICAL_FLOW
  BFS_ADD_TASK(handleOpticalFlowSensor, 2.0f, "OpticalFlow");            // UART7 光流自动识别+采集 (500Hz, 2ms) - LQS48/MTF02P
#endif

  // ★ 上电应用一次控制参数：让单涵道机型 ctrl_vane_deg（控制舵角上限）折算出的
  //   速率环 α 限幅生效；否则 PID 一直是结构体默认的 ±5729 deg/s²，与"舵角上限"
  //   的物理语义脱节。其它机型该函数只是把参数原样同步给 PID，行为不变。
  applyFlightCtrlParams();

  // 2026-12-05：上电自动加载 Flash 持久化参数（bank2 扇区 0），覆盖编译默认值。
  // 无记录 / 校验失败 / 参数表条数变化时静默回退默认值，不影响启动与飞行。
  {
    static float savedParams[paramstore::kMaxParams];
    uint16_t savedCount = 0;
    if (paramstore::storeLoad(savedParams, &savedCount) && savedCount == anoParamCount())
    {
      for (uint16_t i = 0; i < savedCount; ++i)
      {
        (void)anoParamWriteFloat(i, savedParams[i]);
      }
      applyFlightCtrlParams();
      Serial.print(F("[PARAM] 已从 Flash 加载 "));
      Serial.print(savedCount);
      Serial.println(F(" 条持久化参数"));
    }
  }

  // --- DETA100 数据源 (仅当检测到 DETA100 时注册) ---
  // 必须在状态估计层之前注册，确保同周期内 handleNavigationSystem 读到本周期最新的 DETA100 数据。
  if (nav_data_source == NavDataSource::DETA100)
  {
    BFS_ADD_TASK(handleDeta100, 5.0f, "Deta100"); // DETA100 数据接收 (200Hz, 5ms)
  }

  // --- 状态估计层 (中频) ---
  // EKF 组合导航排在垂向/水平 KF 之前, 同帧内 IMU delta 积累完毕后即刻预测,
  // 减少 EKF→遥测输出的延迟。AnoCom 紧邻 EKF 注册, 同一帧内 EKF 输出立即可用。
  BFS_ADD_TASK(handleNavigationSystem, 5.0f, "Navigation"); // EKF 组合导航 (200Hz) - 姿态/位置/速度主滤波器
  // ★ 2026-11-10 调度优化：GNC 紧跟 Navigation 执行。
  //   实测 GNC 迟到约 20 次/s、间隔最坏 8.2ms（名义 5ms），根因是它排在
  //   AnoCom/Debug(最坏 472us)/VerticalKF 之后，被这些非控制任务挤后。
  //   GuidanceRx 耗时≈0us 且 GNC 消费其指令，保留在 GNC 之前。
  BFS_ADD_TASK(handleGuidanceCommands, 2.0f, "GuidanceRx"); // 制导指令接收 (500Hz)
  BFS_ADD_TASK(runGNCExecutive, 5.0f, "GNC");               // GNC 飞行控制 (200Hz) - 控制环最优先
  BFS_ADD_TASK(handleAnoCom, 5.0f, "AnoCom");               // AnoCom 地面站 (200Hz) - 同帧消费 EKF 输出
  // VerticalKF / Debug 不参与控制：排在控制环之后，避免阻塞 GNC。
  BFS_ADD_TASK(handleVerticalEstimation, 5.0f, "VerticalKF"); // 垂直卡尔曼滤波器 (200Hz) - 仅遥测对比
  BFS_ADD_TASK(handleDebugTask, 5.0f, "Debug");              // 调试模式任务 (200Hz) - Serial6 "DBG\\n"

  // --- 通信遥测层 (低频) ---
  // 串口发送任务排在 GNC 之后，即使偶发阻塞也不影响控制环实时性。
#if BFS_ENABLE_CAN
  BFS_ADD_TASK(handleCANBus, 5.0f, "CANBus");                       // CAN 总线发送 (200Hz, 5ms) - 飞控状态广播
#endif
  // ELRS 回传（2026-11-24 降载：ELRS 接收端每种帧只留最新一帧、轮转出队，
  // 每帧拆 5/10B 空中遥测包发送——低价值帧常发会拖慢高度/姿态在遥控器上的刷新）：
  //   25Hz：Battery / Attitude / Baro（高度+垂直速度；垂直速度不再单独发 VARIO）
  //   10Hz 轮询：FlightMode（文本变化即发 + 1Hz 保活）、GPS（有定位 10Hz / 无定位 1Hz）
  //   1Hz 轮询：Temp（净荷缩到 3 字节）
  BFS_ADD_TASK(sendElrsBatteryData, 40.0f, "ElrsBattery");      // ELRS 电量回传 (25Hz, 40ms) - 遥控器电量显示
  BFS_ADD_TASK(sendElrsAttitudeData, 40.0f, "ElrsAttitude");    // ELRS 姿态回传 (25Hz) - 遥控器姿态球
  BFS_ADD_TASK(sendElrsBaroAltitudeData, 40.0f, "ElrsBaro");    // ELRS 高度+垂直速度回传 (25Hz) - 遥控器高度/变率计
  BFS_ADD_TASK(sendElrsFlightModeData, 100.0f, "ElrsMode");     // ELRS 模式回传 (10Hz 轮询, 变化即发+1Hz 保活)
  BFS_ADD_TASK(sendElrsGpsData, 100.0f, "ElrsGps");              // ELRS GNSS 回传 (10Hz, 无定位 1Hz) - 遥控器地图
  BFS_ADD_TASK(sendElrsTempData, 1000.0f, "ElrsTemp");           // ELRS 温度回传 (1Hz, 3 字节净荷)
  BFS_ADD_TASK(updateBatteryMonitor, 100.0f, "BattMon");          // 电池电压采样 (10Hz) - ADC_BATT PC5
  BFS_ADD_TASK(sendPositionVelocityData, 10.0f, "PosVelTx");    // 上位机数据发送 (100Hz, 10ms) - 18 字段 74B 制导机链路
  // addTask(handleMavlink, 5.0f);          // MAVLink 遥测 (200Hz, 5ms) - Mission Planner/QGC (与 AnoCom 二选一)
  BFS_ADD_TASK(handleStatusLedTask, 10.0f, "StatusLed");        // LED 状态指示 (100Hz, 10ms) - 呼吸灯/闪烁
  // ★ 2026-11-10 用户指令：彻底禁用 Flash 黑匣子。
  //   实测黑匣子扇区擦除会把主循环整体卡住 14~28 ms（所有任务间隔 max 同步飙到 18~28 ms，
  //   GNC 迟到从 0.8/s 暴涨到 8/s 以上），属于控制环不可接受的阻塞。
  //   黑匣子由地面站 Serial3 CSV（DataLog）兜底，Flash 页写全部停止。
  // ★ 2026-11-10 用户指令：禁用黑匣子任务——从调度表移除，不再占用任何 tick。
  //   函数内也已在开头 return（双保险），不产生 SPI NAND 读写。
  // BFS_ADD_TASK(handleFlashService, 10.0f, "FlashLog");   // 已禁用
  // 注：每页 1 帧（95B 传输 ~40µs + 编程 0.7ms），100Hz × 2 帧 = 200 帧/s 与产帧持平。
  //    CAN 互斥（s_flashWriting 50ms 窗口）防 SPI 冲突；IWDG 无压力（v2 实测）。
  // --- 可选任务 (按需启用) ---
  // addTask(handleElrs, 4.0f);              // ELRS 原始遥控接收 (250Hz) - 测试原始遥控链路时启用
  // addTask(handleCrsf, 4.0f);              // CRSF 通道转发 (250Hz) - 测试通道转发时启用
  // addTask(handleTelemetry, 5.0f);         // Serial8 调试遥测 (200Hz) - 需要额外调试输出时启用
  // addTask(handleMTF02PFlow, 1.0f);       // MTF02P 光流处理 (1000Hz) - 与 LQS48 对比测试时启用
  // addTask(handleAnoCom, 5.0f);          // AnoCom - 已移至 EKF 之后紧邻注册 (见状态估计层)
  // addTask(handleAngleSensors, 4.0f);      // TVC 角度传感器 (250Hz) - 需要角度闭环/标定时启用
  BFS_ADD_TASK(handleDataLogging, 5.0f, "DataLog");   // 黑匣子数据记录 (200Hz) - Serial3 CSV + Flash 双写（解锁触发）

  // 负载均衡：这些任务不是控制/导航硬实时，单轮超预算时推迟到下一轮；
  // IMU/Navigation/AnoCom/GNC/GuidanceRx 不标记，保持原执行顺序。
  setTaskDeferrable("ElrsBattery");
  setTaskDeferrable("ElrsAttitude");
  setTaskDeferrable("ElrsBaro");
  setTaskDeferrable("ElrsMode");
  setTaskDeferrable("ElrsGps");
  setTaskDeferrable("ElrsTemp");
  setTaskDeferrable("BattMon");
  setTaskDeferrable("PosVelTx");
  setTaskDeferrable("StatusLed");
  setTaskDeferrable("FlashLog");
  setTaskDeferrable("DataLog");
  // ★ 2026-11-10 实测回退：把 DPS310/VerticalKF/Debug 标记为可推迟后反而更差——
  //   被推迟的任务会积压（DPS310 FIFO 积压后单次读 227us、间隔爆到 24ms），
  //   造成比原先更大的阻塞脉冲，GNC 降到 183Hz。故不推迟这些任务，保持固定节拍。
  // addTask(handleMTF02PFlowTelemetry, 20.0f); // MTF02P 光流调试打印 (50Hz) - 调光流补偿时启用

  Serial8.println("VTVL_ElectricDualRotor_FC Initialized.");
  Serial8.println("System Setup Complete. Starting main loop...");

  // ★2026-11-03：1.6 的排空之后还要初始化 Flash/CAN/传感器等数秒，期间
  // Serial4 继续以 10 Hz 收数；若不在进 loop 前再排空，第一次 Pump 会把
  // 十几帧积压一次解析，容量 4 的 epoch 队列仍会 qovf=16（实测）。
  if (nav_data_source == NavDataSource::INTERNAL)
  {
    while (gpsSerialPort.available() > 0)
    {
      (void)gpsSerialPort.read();
    }
    ubx.ClearEpochQueue();
  }

#ifndef BFS_DISABLE_IWDG
  // 所有初始化完成后再启用看门狗（避免长初始化被 IWDG 误复位）
  initIwdg();
#endif
}

/*
 * ==========================================================================================
 * 主循环函数 (loop)
 * ==========================================================================================
 *
 * Arduino 框架主循环，在 setup() 完成后被 main() 无限调用。
 * 循环频率取决于最慢的任务执行时间，通常在 1kHz 以上。
 *
 * 主循环执行三个关键操作：
 * 1. CRSF 协议轮询: 处理遥控器串口数据
 * 2. UBX 协议轮询: 处理 GNSS 接收机数据
 * 3. 任务调度执行: 遍历任务列表执行到期任务
 *
 * 注意: 所有高频操作 (IMU 2kHz, 控制 200Hz) 都在 taskExecutor() 中
 * 通过定时器中断设置的标志位触发，不在主循环中直接轮询。
 */
void loop()
{
  // ====================================================================
  // 1. 看门狗喂狗（主循环每轮刷新；任一任务阻塞 >3s 触发硬件复位）
  // ====================================================================
#ifndef BFS_DISABLE_IWDG
  kickIwdg();
#endif

  // ====================================================================
  // 2. CRSF 遥控协议轮询
  // ====================================================================
  // 驱动 CrsfSerial 库的内部状态机，从 Serial1 读取字节并解析 CRSF 帧。
  // 解析成功后会调用 packetChannels() 回调更新 raw_rc_values。
  // 链路状态变化时会调用 linkUpCallback/linkDownCallback。
  // 2026-11-25：改为 rcInputPoll()，按 rc_proto 分发到 CRSF 或 MAVLink 解析器
  // （两条路径写同一组全局量；默认仍是 CRSF，行为不变）。
  //
  // ★ HIL 模式下必须跳过：HIL 的遥控由上位机注入到 Serial8，而 rcInputPoll()
  //   读的是 Serial1（真实接收机口）。串口没数据 → CrsfSerial::checkLinkDown()
  //   触发 linkDownCallback() → isLinkUp=false 并把 raw_rc_values 改写成
  //   failsafe 值（CH3 压 988）。实测后果：它与 HIL 每 20 ms 的注入交替覆盖，
  //   表现为 CH3 长期为 988 → 油门恒 0%、飞控不进控制分支、高度纹丝不动。
  //   HIL 的链路状态由 g_hil_last_rc_ms 超时兜底管理（见 sensor_imu.cpp），
  //   0x04 CRSF 透传路径也会在 injectBytes() 内跑 checkPacketTimeout/checkLinkDown，
  //   所以跳过 rcInputPoll() 不会漏掉断链检测。
  if (!g_hil_mode)
  {
    rcInputPoll();
  }

  // ====================================================================
  // 2. UBX GNSS 协议轮询
  // ====================================================================
  // 高频泵入 UBX 协议栈，从 Serial4 搬运字节并把完整 NAV-PVT/NAV-EOE epoch 入队。
  // 导航任务再按 200Hz 节奏 PopEpoch() 消费，避免新观测覆盖尚未融合的旧观测。
  // DETA100 模式下 Serial4 由 handleDeta100 独占解析 DETA100 协议帧 (帧头 0xFC)。
  // 若此处仍调用 ubx.Pump，会把 DETA100 字节当作非 UBX 字节 (非 0xB5) 丢弃，
  // 导致 DETA100 任务收不到数据、deta100_online 超时变 false、系统静默回退到内置 EKF。
  // 因此仅 INTERNAL 模式才泵入 UBX。
  if (nav_data_source != NavDataSource::DETA100)
  {
    if (ubx.Pump(GNSS_PUMP_MAX_BYTES, micros()))
    {
      last_gnss_data_ms = millis();  // 记录最后 GNSS epoch 接收时间 (用于新鲜度判断)
    }
  }

  // ====================================================================
  // 3. 任务调度执行
  // ====================================================================
  // 遍历所有已注册任务，检查定时器中断设置的标志位。
  // 到期的任务会被依次执行，执行顺序与注册顺序一致。
  // 所有任务函数在主循环上下文中执行 (非中断)，可安全使用串口/I2C/SPI。
  taskExecutor();
}
