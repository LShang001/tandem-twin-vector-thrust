/**
 * @file    state_data.cpp
 * @module  固件/基础设施（全局状态中枢：变量定义与 PID/滤波器实例）
 * @brief   定义全部跨模块共享变量、控制参数实例、滤波器与遥测结构
 *
 * 本文件定义 state_data.h 中声明的所有全局变量。
 * 每个变量只在此文件中定义一次，避免多重定义错误。
 * 所有变量按功能分区组织，与 state_data.h 的声明顺序一一对应。
 *
 * @details 输入：`include/FlightCtrlParams.h`（`kFlightCtrlParamsDefaults` 出厂默认）；
 *          处理：按分区定义串口/引脚/总线对象 → 物理常数与限幅 → `kFlightCtrlParams`
 *                可变实例 → 12 个 PID 与滤波器的构造 → 传感器对象 → 标志位 → 遥测缓存；
 *          输出：各 .cpp 直接消费的全局符号；`applyFlightCtrlParams()` 负责把在线写入的
 *                参数无扰同步到全部 PID/滤波器（保留积分与滤波状态）。
 *          不变量：参数值只能来自 FlightCtrlParams.h（本文件不写裸数值）；
 *          IMU/EKF 输出单位为 FRD/NED，遥测域换算在各消费方完成。
 * @theory  N/A（数据定义层）；增益/限幅的物理来源见 `include/FlightCtrlParams.h` 的推导注释
 * @ref     docs/C路径-参数集中与遥测结构化方案.md §4（参数集中与实例化）；
 *          models/aircraft-model.json（g/kT 等模型参数唯一源，经 TandemVec_Config.h 引入）；
 *          AGENTS.md 踩坑记录（速率环量纲 2026-08-11）
 * @frame   IMU/角速率/角加速度 = FRD 机体系；位置/速度 = NED；
 *          姿态欧拉角 rad（theta = -asin(R13)，见 MOD-002 §3）；执行器为摆座 deg / 差速 Δω
 * @units   SI（m、m/s、m/s²、rad、rad/s）；遥测域另有 deg/s、deg/s²、µs（PWM）
 * @note    Vector3 类型由 QuaternionMath.h 提供，但该头文件包含非 inline 函数定义，
 *          不能在多个 .cpp 中包含。current_omega_dps_body_filtered 的定义移至 main.cpp。
 * @see     src/state_data.h、include/FlightCtrlParams.h、src/flight_control.cpp（遥测写入点）
 */
#include "state_data.h"
#include "S05Protocol.h"
#include "hil_gnss_input.h"
#include "TandemVec_Config.h"   // 引入唯一参数源，使 initial_mass 与 P.m 保持同步
#include "ins_gravity_aid_noise.h" // BFS_ATT_AID_MODE_DEFAULT（运动段姿态辅助模式）

/*
 * ==========================================================================================
 * [2] 硬件资源配置
 * ==========================================================================================
 */

// --- 2.1 串口资源分配 ---
Uart Serial1(PA10, PA9); // USART1: ELRS接收机 (CRSF输入) [420000 baud]
Uart Serial2(PD6, PD5);  // USART2: 发动机控制器 / 数据转发 [921600 baud]
Uart Serial3(PD9, PD8);  // USART3: 黑匣子数据记录 (高速) [1500000 baud]
Uart Serial4(PD0, PD1);  // UART4:  DETA100 IMU/GNSS模块 (输入) [921600 baud]
Uart Serial5(PD2, PC12); // UART5:  上位机轨迹规划接口 [921600 baud]

// UART5 默认 S05。地面可切标准 MAVLink，重启恢复 S05。
uint8_t g_onboard_link_proto = s05::kProtocol;
Uart Serial6(PC7, PC6);  // USART6: AnoCom地面站通信 (数传) [波特率见 state_data.h SERIAL6_BAUDRATE]
Uart Serial7(PE7, PE8);  // UART7:  光流传感器接口 [921600 baud]
Uart Serial8(PE0, PE1);  // UART8:  USB Type-C 调试输出 [波特率见 main.cpp BFS_DBG_UART_BAUD]

// 串口引用别名
Uart &receiverSerial = Serial1;    // 遥控接收
Uart &transmitterSerial = Serial2; // 外部设备/发动机
Uart &opticalFlowSerial = Serial7; // 光流

// --- 2.4 系统指示与控制引脚 ---
const int LED_yellow = PE4; // 黄色LED: 传感器异常/警告
const int LED_green = PE5;  // 绿色LED: 系统运行/任务心跳
const int ignition = PE6;   // 点火控制: MOS管高电平触发

// --- 2.5 总线引脚与对象 ---
// 两条物理总线各一个实例，磁力计和电流计按 SensorI2cRouting.h 选用。
TwoWire MagWire(PB7, PB6);  // I2C1，默认磁力计
TwoWire IIC2(BARO_SDA_PIN, BARO_SCL_PIN);  // 自定义 I2C 总线（气压计）

// SPI引脚定义 (板载IMU)
const int SPI_MOSI = PA7;
const int SPI_MISO = PA6;
const int SPI_SCLK = PA5;
const int SPI_CS = PA4;

// 硬件定时器
HardwareTimer *TaskTimer = new HardwareTimer(TIM8);

/*
 * ==========================================================================================
 * [3] 物理模型与安全限制
 * ==========================================================================================
 */

// --- 3.1 物理常数（全部从可测量物理量推导，来源见注释）---
// 重力加速度唯一事实源：TandemVec_Config.h kDefaultTandemVecParams.g（源自 models/aircraft-model.json）。
// G_TO_MS2（IMU 1g→m/s² 换算）与 G_ACCEL_CONST（推力合成/垂直估计/位置刹车）均引用之，避免多源漂移。
const float G_TO_MS2 = kDefaultTandemVecParams.g;
const float G_ACCEL_CONST = kDefaultTandemVecParams.g;

// EKF 按当前经纬高计算的 WGS-84 当地重力（Somigliana），控制律消费；
// 初始/未初始化时回退到 G_ACCEL_CONST（模型默认 9.81），由 navigation_task 每次 EKF 输出刷新。
float ekf_gravity_mps2 = G_ACCEL_CONST;
float initial_mass = kDefaultTandemVecParams.m;  // 唯一来源：TandemVec_Config.h §质量
                                                  // 修改质量请改 kDefaultTandemVecParams.m

// -------- 悬停基准点物理量（40%油门, w0=460rad/s）--------
// 公式 T_hover = kT × w0² = 1.04e-5 × 460² = 2.20 N
// 公式 My_max_hover = b × T_hover × sin(25°) = 0.315×2.20×0.4226 = 0.293 N·m
//
// ★ I为组件级别估算(I≈0.022), 未实测, 不确定度较大
//   公式 α_max = My_max/I — 既依赖I又依赖kT, 两者都不精确
//   → 不从此推导PID限幅的具体数值
//   → 从保守起点开始, 实飞逐次增大α限幅, 直到响应满意或振荡
//   → 最终的α限幅值就是系统的标定结果, 隐含了真实惯性和推力的校准

// --- 3.2 控制器输出限幅（全部从上述物理量推导）---

const float MAX_THRUST = 27.5f;
//  来源: 2×kT×wMax² = 2×1.04e-5×1150² = 27.5N (2212+9047+3S)

// ★ 2026-08-07 对齐原始 VTVL 实飞存档版（存档 MAX_TARGET_RATE=80）：
//  原 50 按"α_max_hover×τ_rise_1s≈49deg/s²×1s"保守估算，实飞验证值为 80。
// ★ 2026-08-08 C路径重构：值取自 include/FlightCtrlParams.h 别名（唯一事实源）。
const float MAX_TARGET_RATE = kMaxTargetRate;

const float MAX_CORRECTION = 15.0f;  // 2026-08-07 实机：TVC 摆角限幅收紧到 15°
//  来源: TandemVec_Config.h dMax = 0.2618rad = 15°。舵机物理行程。
//  （仿真 aircraft-model.json 的 dMax 仍为 25°，未随固件回写——见 docs 行为保持红线清单）

const float MAX_ANGLE_COMMAND = 30.0f;
//  来源: 手动最大倾角(deg)。需小于90°-dMax=65°保持执行器余量。
const float POS_CTRL_MAX_TILT_ANGLE_RAD = 15.0f * DEG_TO_RAD;
//  来源: 位置环最大倾角 15°。sin(15)=0.26, 水平加速 a_max=0.26×g≈2.5m/s²。
const float POS_CTRL_MAX_THRUST_COMP = sinf(POS_CTRL_MAX_TILT_ANGLE_RAD);

// ★ 2026-08-11 FPV 摇杆曲线接入后重定：RATE_MODE 手动打杆限幅 80 → 600°/s。
//   原 80 复用姿态外环 kMaxTargetRate（存档实飞验证值），但 RATE_MODE 是纯手动
//   角速度通道，不应受姿态环限幅约束——80°/s 会让 FPV 曲线在 ~半杆就被削平
//   （默认曲线半杆 97°/s 已超限），满杆暴力手感出不来。
//   600 = 默认参数满杆理论值之上留充足余量：rc_rate=0.5 → 基准 100°/s，×super 0.7 后
//   roll/pitch 理论 333°/s、yaw 222°/s（2026-08-11 用户指定默认），距 600 有 ≥80% 余量；
//   rc_rate 调高时指令会增长（super 双曲 + rc_rate 调高时指令会爆炸，不可完全禁用）。
//   ⚠️ 行为变化：满杆角速度 = 存档实飞 80°/s 的 7.5 倍，实机先从低杆量逐步体验。
const float MAX_MANUAL_rollRATE  = 600.0f;
const float MAX_MANUAL_pitchRATE = 600.0f;
const float MAX_MANUAL_yawRATE   = 600.0f;

// --- 3.3 位置与速度控制限制 ---
// ★ 2026-08-08 C路径重构：值取自 include/FlightCtrlParams.h 别名（唯一事实源）。
const float POS_CTRL_MAX_SPEED_CMD = kPosCtrlMaxSpeedCmd;
const float MAX_ACCEL_CMD = kMaxAccelCmd;
const float MAX_POSITION_ERROR = 5.0f;
const float MAX_LOITER_SPEED_CMD = 1.5f;

// --- 3.4 摇杆死区设置 ---
const float POSITION_DEADZONE = 0.1f;
const float VELOCITY_DEADZONE = 0.02f;
const float RC_LOITER_DEADZONE = 25.0f;

/*
 * ==========================================================================================
 * [4] 控制算法参数与PID实例
 * ==========================================================================================
 */

// --- 4.0 控制参数唯一事实源（★ 实机调参入口）---
// 2026-08-08 C路径重构：出厂默认值迁至 include/FlightCtrlParams.h
// （kFlightCtrlParamsDefaults，static constexpr，固件与宿主机测试共用同一数值）。
// 本处定义固件运行时可变实例（以默认值初始化），上位机经 AnoCom 0xE1
// 在线写入后调用 applyFlightCtrlParams()（定义于本文件末尾，须在全部
// PID/滤波器对象定义之后）同步到各实例。
// 数值改动请改 include/FlightCtrlParams.h（默认值）。
// 方案：docs/C路径-参数集中与遥测结构化方案.md
FlightCtrlParams kFlightCtrlParams = kFlightCtrlParamsDefaults;

// 控制链遥测（每层中间量，写入点：flight_control.cpp 3 处函数尾部）
GncTelemetry gnc_tel = {};

// --- 4.1 姿态控制 (Roll/Pitch/Yaw) — 解析最优增益 ---
//
//  级联P-P闭环=二阶系统: θ/θ_ref=ωn²/(s²+2ζωn·s+ωn²)
//  公式 ωn² = Kp_r × Kp_a,    2ζωn = Kp_r
//  其中 Kp_r 已是统一角度域增益（s⁻¹），不再额外乘 180/pi。
//
//  当前 Roll/Pitch: Kp_a=2.8, Kp_r=16.043 s⁻¹；Yaw: Kp_a=5.0,
//  现值 Kp_r=11.459 s⁻¹。这些数值与迁移前 0.28/0.20 的实际控制行为严格等价。
//
//  历史积分值 Ki=0.0003 曾隐含 200Hz；2026-08-09 改为显式 dt 后先换为
//  连续域 0.06，2026-08-11 再随角度域迁移乘 180/pi。当前值只看 FlightCtrlParams.h。
// ★ 2026-08-07 恢复存档轴映射后的通道↔执行器对应（参数随之换位）：
//   roll 通道(绕 x_b) → 上摆舵机（舵机快 333Hz，可高带宽）
//   pitch通道(绕 y_b) → 下摆舵机（同上）
//   yaw  通道(绕 z_b=推力轴) → 电机差速（含 τm=0.28s 滞后，必须限带）
//   —— 之前（x_b 竖直错误映射时期）roll=差速、yaw=上摆，恢复后正好互换。
// 二阶反解（2ζωn=Kp_r，ωn=√(Kp_r·Kp_a)）直接使用统一后的 Kp_r。
//  积分: roll/pitch Ki=5.729578 s⁻²、Ti≈2.8s；yaw Ki=4.297184 s⁻²、
//  Ti≈2.67s（2026-08-12 下调25%）；
//  用于消除 CG 偏移/推力不对称/风偏引起的速率环静差。
// ★ 2026-08-08 C路径重构：增益/限幅/滤波全部读自 kFlightCtrlParams（§4.0）
PositionPID rollAnglePID(kFlightCtrlParams.att_roll.kp, kFlightCtrlParams.att_roll.ki, kFlightCtrlParams.att_roll.kd,
                         kFlightCtrlParams.att_roll.out_min, kFlightCtrlParams.att_roll.out_max, true,
                         kFlightCtrlParams.att_roll.int_limit, kFlightCtrlParams.att_roll.threshold,
                         kFlightCtrlParams.att_roll.filter_alpha);   // 上摆外环（舵机快，高带宽）
PositionPID rollRatePID(kFlightCtrlParams.rate_roll.kp, kFlightCtrlParams.rate_roll.ki, kFlightCtrlParams.rate_roll.kd,
                        kFlightCtrlParams.rate_roll.out_min, kFlightCtrlParams.rate_roll.out_max, true,
                        kFlightCtrlParams.rate_roll.int_limit, kFlightCtrlParams.rate_roll.threshold,
                        kFlightCtrlParams.rate_roll.filter_alpha);   // 上摆内环 ζ≈1.20
PositionPID pitchAnglePID(kFlightCtrlParams.att_pitch.kp, kFlightCtrlParams.att_pitch.ki, kFlightCtrlParams.att_pitch.kd,
                          kFlightCtrlParams.att_pitch.out_min, kFlightCtrlParams.att_pitch.out_max, true,
                          kFlightCtrlParams.att_pitch.int_limit, kFlightCtrlParams.att_pitch.threshold,
                          kFlightCtrlParams.att_pitch.filter_alpha); // 下摆外环（同上摆）
PositionPID pitchRatePID(kFlightCtrlParams.rate_pitch.kp, kFlightCtrlParams.rate_pitch.ki, kFlightCtrlParams.rate_pitch.kd,
                         kFlightCtrlParams.rate_pitch.out_min, kFlightCtrlParams.rate_pitch.out_max, true,
                         kFlightCtrlParams.rate_pitch.int_limit, kFlightCtrlParams.rate_pitch.threshold,
                         kFlightCtrlParams.rate_pitch.filter_alpha); // 下摆内环 ζ≈1.20
PositionPID yawAnglePID(kFlightCtrlParams.att_yaw.kp, kFlightCtrlParams.att_yaw.ki, kFlightCtrlParams.att_yaw.kd,
                        kFlightCtrlParams.att_yaw.out_min, kFlightCtrlParams.att_yaw.out_max, true,
                        kFlightCtrlParams.att_yaw.int_limit, kFlightCtrlParams.att_yaw.threshold,
                        kFlightCtrlParams.att_yaw.filter_alpha);     // 差速外环：未启用（enabled=false，航向=纯速率指令）
// 以下为 2026-08-07 迁移前混合域调参史；其中 Kp/Ki 数值不得直接写入当前固件，
// 当前角度域等价值需乘 180/pi。量化脚本已同步为新单位。
// ★ 2026-08-07 实机：yaw 打杆无反应。量化（tools/verify_yaw_authority.py）：
//   瓶颈不是 dwMax 限幅（19% 油门满打杆仅用到 0.7 的 35%），
//   而是 Ix=0.0021 极小（Iy/Ix=10.5×）× Kp_r 偏小 → 力矩指令仅
//   为 TVC 通道的 1/26。故 Kp_r 0.10→0.25（对齐 TVC），
//   Ki 0.0003→0.002（×6.7，消除差速静差/反扭不对称；PositionPID 已备
//   积分状态钳位 + 反算抗饱和；此处 0.5 rad/s² 是迁移前物理等价值，
//   当前控制器内部统一使用 deg/s²）。
//   注：低油门下差速物理效能仅 ∝w0²（19% 油门只有 3.6%），
//   地面低油门 yaw 天然弱是构型固有特性，非参数问题。
// ★ 2026-08-07 存档量级对比（tools/verify_yaw_vs_archive.py）：
//   存档满打杆 → 单侧油门偏移 ±30.4%（绝对 us 差，与油门无关）；
//   当前（归一化 Δω 架构，低油门被压缩）Kp=0.25 仅 ±2.2%@50% 油门
//   → 偏小 13.6×。配合摇杆速率 35→80°/s，Kp_r 0.25→0.6：
//   50% 油门 Δω=0.49、单侧 ±12.7%；19% 油门触 dwMax 饱和（安全）。
// ★★ 2026-08-07 实机第二轮：Kp=0.6 + 摇杆 80°/s → 剧烈震荡失控！
//   原因：差速被控对象含电机一阶滞后 τm=0.28s（带宽上限 1/τm=3.6 rad/s），
//   而存档的 Kp=3.8 是"输出直接是 us"量纲，与本项目"输出是 rad/s²→B矩阵"
//   不可直接比：后者低油门时 ∂Δω/∂Mx = 1/(2kQw0²) 极大（19% 油门达 34），
//   等效回路增益被放大几十倍 → 超出带宽即震荡。
//   回退到 0.15（二阶反解 ωn≈2.6,ζ≈1.2，带宽安全余量 1.4×），
//   Ki 同步降到 0.0008（震荡时积分会加剧相位滞后）。
// ★ 2026-08-07 第三轮：0.15 偏弱 → 小步上调到 0.22（+47%）。
//   上限依据：震荡发生在 0.6，取 0.22 留 ≈2.7× 增益余量；
//   二阶反解 ωn≈3.1 rad/s，已接近带宽上限 1/τm=3.6（余量仅 1.2×），
//   故这是本架构下的实用上界，勿再上调。
//   Ki 0.0008→0.0012 同步小幅上调（比例于 Kp 保持 Ti 不变）。
// ★★ 2026-08-07 第四轮（根治）：mix 层已加**差速回路增益调度**
//   （flight_control.cpp 层2：Mx ×= (w0/w_hover)²）——Δω 不再随油门平方
//   反比放大，回路增益全油门恒定（原先 19% 油门是 100% 的 28×，
//   Kp=0.6 时 Δω=3.4 长期饱和 → 自激震荡）。
//   调度后 Kp 一次整定全域有效，取 0.35：Δω=0.29（限幅 0.7 留 2.4×
//   余量）、单侧油门偏移 ±6.7%。Ki 0.002（按比例保持 Ti）。
//   验证：tools/verify_yaw_gain_schedule.py
// ★★ 2026-08-07 第五轮：增益调度后 0.35 仍震荡 → 降到 0.20。
//   判断：调度已消除“低油门增益爆炸”（全油门 Δω 恒定），残余震荡
//   是纯带宽问题：差速回路串联 τm=0.28s 电机滞后 + 200Hz 采样、
//   角速率滤波(α=0.3) 多重相位滞后，实际可用带宽远低于理论 1/τm=3.6。
//   二阶反解：Kp_r=0.20 → 2ζωn≈降至安全区（对比震荡点 0.35 留 1.75×）。
//   Ki 同步降 0.001（积分在震荡时额外引入 90° 相位滞后，是震荡推手）。
//   配合 yawDiffOutputFilter 加强滤波（见下方）抑制高频分量。
PositionPID yawRatePID(kFlightCtrlParams.rate_yaw.kp, kFlightCtrlParams.rate_yaw.ki, kFlightCtrlParams.rate_yaw.kd,
                       kFlightCtrlParams.rate_yaw.out_min, kFlightCtrlParams.rate_yaw.out_max, true,
                       kFlightCtrlParams.rate_yaw.int_limit, kFlightCtrlParams.rate_yaw.threshold,
                       kFlightCtrlParams.rate_yaw.filter_alpha);     // 差速内环：抑震荡

// --- 4.2 垂直控制 (高度/速度串级PID) ---
// 外环: 高度误差 -> 目标垂直速度 (纯比例, Kp=1.0)
PositionPID altitudePositionPController(kFlightCtrlParams.alt_pos.kp, kFlightCtrlParams.alt_pos.ki, kFlightCtrlParams.alt_pos.kd,
                                        kFlightCtrlParams.alt_pos.out_min, kFlightCtrlParams.alt_pos.out_max, true,
                                        kFlightCtrlParams.alt_pos.int_limit, kFlightCtrlParams.alt_pos.threshold,
                                        kFlightCtrlParams.alt_pos.filter_alpha);
// 内环: 垂直速度误差 -> 目标垂直加速度 (Kp=5.0, Ki=0.00625=1.25*0.005, Kd=0)
PositionPID altitudeVelocityPIDController(kFlightCtrlParams.alt_vel.kp, kFlightCtrlParams.alt_vel.ki, kFlightCtrlParams.alt_vel.kd,
                                          kFlightCtrlParams.alt_vel.out_min, kFlightCtrlParams.alt_vel.out_max, true,
                                          kFlightCtrlParams.alt_vel.int_limit, kFlightCtrlParams.alt_vel.threshold,
                                          kFlightCtrlParams.alt_vel.filter_alpha);

// --- 4.3 水平位置控制 (位置/速度串级PID) ---
// 北向位置环 (纯比例, Kp=0.25)
PositionPID northPosPID(kFlightCtrlParams.pos_n.kp, kFlightCtrlParams.pos_n.ki, kFlightCtrlParams.pos_n.kd,
                        kFlightCtrlParams.pos_n.out_min, kFlightCtrlParams.pos_n.out_max, true,
                        kFlightCtrlParams.pos_n.int_limit, kFlightCtrlParams.pos_n.threshold,
                        kFlightCtrlParams.pos_n.filter_alpha);
// 东向位置环 (纯比例, Kp=0.25)
PositionPID eastPosPID(kFlightCtrlParams.pos_e.kp, kFlightCtrlParams.pos_e.ki, kFlightCtrlParams.pos_e.kd,
                       kFlightCtrlParams.pos_e.out_min, kFlightCtrlParams.pos_e.out_max, true,
                       kFlightCtrlParams.pos_e.int_limit, kFlightCtrlParams.pos_e.threshold,
                       kFlightCtrlParams.pos_e.filter_alpha);
// 北向速度环 (Kp=1.75, Ki=0.00125=0.25*0.005, Kd=10=0.05/0.005 连续域→离散)
PositionPID northVelPID(kFlightCtrlParams.vel_n.kp, kFlightCtrlParams.vel_n.ki, kFlightCtrlParams.vel_n.kd,
                        kFlightCtrlParams.vel_n.out_min, kFlightCtrlParams.vel_n.out_max, true,
                        kFlightCtrlParams.vel_n.int_limit, kFlightCtrlParams.vel_n.threshold,
                        kFlightCtrlParams.vel_n.filter_alpha);
// 东向速度环 (Kp=1.75, Ki=0.00125=0.25*0.005, Kd=10=0.05/0.005 连续域→离散)
PositionPID eastVelPID(kFlightCtrlParams.vel_e.kp, kFlightCtrlParams.vel_e.ki, kFlightCtrlParams.vel_e.kd,
                       kFlightCtrlParams.vel_e.out_min, kFlightCtrlParams.vel_e.out_max, true,
                       kFlightCtrlParams.vel_e.int_limit, kFlightCtrlParams.vel_e.threshold,
                       kFlightCtrlParams.vel_e.filter_alpha);

/*
 * ==========================================================================================
 * [5] 状态估计与信号滤波
 * ==========================================================================================
 */

// --- 5.1 卡尔曼滤波器 ---
VerticalKF vertical_estimator;
VerticalKF_2State vertical_estimator_2state;

const float KF_V_Q_ACCEL = 0.4f;
const float KF_V_Q_BIAS = 0.02f;
const float KF_V_Q_POS = 0.0025f;
const float KF_V_Q_VEL = 0.005f;
const float LASER_NOISE_STD = 0.05f;
const float BARO_NOISE_STD = 0.35f;

HorizontalKF_1Axis_VelMeas kf_north;
HorizontalKF_1Axis_VelMeas kf_east;

float kf_h_q_accel = 0.35f;
float kf_h_q_pos = 0.01f;
float kf_h_r_vel_base = 0.15f;
float kf_h_outlier_gate = 4.0f;

// --- 5.2 组合导航系统 ---
Uart &gpsSerialPort = Serial4;
bfs::Ubx ubx(&gpsSerialPort);
// 可选：EKF 全状态放 DTCM（0 等待、不经 D-Cache），仅 *_DTCM 构建启用；
// 默认留在 RAM_D1（.bss），避免未验证的内存布局改变生产固件。
#ifdef BFS_NAV_EKF_DTCM
__attribute__((section(".dtcmram"))) bfs::Ekf15State nav_ekf;
// ★ DTCM 段为 NOLOAD，startup 不拷贝也不清零，必须手动清零；且清零必须发生在
//   「nav_ekf 构造函数之前」，才能复刻 .bss 语义（先清零、再由构造函数赋默认成员初值）。
//   constructor(100) 早于 premain(101) 与 nav_ekf 的默认优先级(65535)构造函数。
// ★ 教训（2026-11-17 实机发散根因）：曾在 setup() 里 memset，那发生在构造函数「之后」，
//   会把构造函数刚赋好的非零默认值清掉——尤其 accel_tau_s_（默认 100，setup 从不重设）
//   被清成 0，Initialize 里 rw_(6,6)=2σ²/accel_tau_s_ 与 accel_markov_bias_=-1/accel_tau_s_·I
//   除以 0 → Inf 注入协方差 → EKF 确定性发散（静止 ~20s 后 conv=0、速度/位置 runaway）。
//   改为构造函数之前清零后，默认初值保留，与 AXI .bss 行为逐位一致。
__attribute__((constructor(100))) static void bfsZeroDtcmSectionBeforeCtors()
{
  extern uint8_t __dtcmram_start__[];
  extern uint8_t __dtcmram_end__[];
  for (uint8_t *p = __dtcmram_start__; p < __dtcmram_end__; ++p)
  {
    *p = 0U;
  }
}
#else
bfs::Ekf15State nav_ekf;
#endif

// --- 5.3 信号滤波器 ---
// 传感器原始数据滤波 (alpha值越小滤波越强，响应越慢)
ComplementaryFilter accelXFilter(0.02f), accelYFilter(0.02f), accelZFilter(0.05f); // 加速度计低通滤波 (alpha=0.02/0.05)
// 陀螺一阶低通：alpha=0.15 是各机型实飞基线，保持统一（2026-11-11 按要求回归）。
// 注意时间常数随采样率变化：τ=(1-α)/(α·fs)。
//   ICM-45686 @1600Hz(实测1683) → τ≈3.4ms；ICM-42688 @2000Hz → τ≈2.8ms。
// 该滤波在 readIMUData 里按 ODR 每帧执行，是速率环里除输出/反馈滤波外的主要延迟项。
// 若要按采样率自适应调整，属于独立任务，需实飞验证后再改，不在采样率切换范围内。
ComplementaryFilter gyroXFilter(0.15f), gyroYFilter(0.15f), gyroZFilter(0.15f);    // 陀螺仪低通滤波 (alpha=0.15)

// 控制相关滤波（★ alpha 唯一来源：kFlightCtrlParams §4.0）
ComplementaryFilter altitude_rate_target_filter(0.3f);                                   // 垂直速度目标值滤波
ComplementaryFilter rollSpeedFilter(kFlightCtrlParams.speed_filter_alpha[0]),
                   pitchSpeedFilter(kFlightCtrlParams.speed_filter_alpha[1]),
                   yawSpeedFilter(kFlightCtrlParams.speed_filter_alpha[2]);              // 角速率滤波
// ★ 2026-08-09 二级滤波（级联二阶）：一阶 α=0.3 对 30-60Hz 桨振动残差 4.7°/s，
//   级联第二级 α=0.4 后残差 0.6°/s（-8×），1Hz 滞后仅 +2.7°（振动分析见黑匣子）
ComplementaryFilter rollSpeedFilter2(kFlightCtrlParams.speed_filter_alpha2[0]),
                   pitchSpeedFilter2(kFlightCtrlParams.speed_filter_alpha2[1]),
                   yawSpeedFilter2(kFlightCtrlParams.speed_filter_alpha2[2]);
ComplementaryFilter rollAngleOutputFilter(kFlightCtrlParams.angle_out_filter_alpha[0]),
                   pitchAngleOutputFilter(kFlightCtrlParams.angle_out_filter_alpha[1]),
                   yawAngleOutputFilter(kFlightCtrlParams.angle_out_filter_alpha[2]);    // 姿态外环输出滤波
ComplementaryFilter rollOutputFilter(kFlightCtrlParams.output_filter_alpha[0]),
                   pitchOutputFilter(kFlightCtrlParams.output_filter_alpha[1]);          // TVC摆角输出滤波
// ★ 2026-08-07：yawOutputFilter 作用于 alpha_yaw（=差速通道）。
//   差速回路串联 τm=0.28s 电机滞后，对高频指令既无响应能力又引入相位滞后
//   （震荡源），故该通道需要较强的输出滤波。
//   ★ 2026-11-06 审计订正：α 取值以 kFlightCtrlParams.output_filter_alpha[2]
//   为准（当前 0.9；早期文字里写过的 0.25→0.12 已过时，勿再引用具体数字）。
ComplementaryFilter yawOutputFilter(kFlightCtrlParams.output_filter_alpha[2]);          // 差速输出滤波（2026-08-07 加强）
ComplementaryFilter thrustCompN_filter(0.6f), thrustCompE_filter(0.6f);                  // 水平推力补偿滤波

// 反馈传感器滤波
ComplementaryFilter angleSensor1Filter(0.8f); // TVC角度传感器1滤波 (alpha=0.8, 弱滤波保持响应)
ComplementaryFilter angleSensor2Filter(0.8f); // TVC角度传感器2滤波

// 开关量去抖动 (中值滤波窗口大小为奇数)
MedianFilter unlockMedian(7);                 // 解锁开关去抖动 (7点中值)
MedianFilter ignitionMedian(5);               // 点火开关去抖动 (5点中值)
MedianFilter fuelMedianFilter(9);             // 燃料液位去抖动 (9点中值)
ComplementaryFilter fuelLowpassFilter(0.02f); // 燃料液位低通滤波 (alpha=0.02, 强平滑)

// 光流数据滤波
MedianFilter flowDistanceMedianFilter(5);                  // 光流测距中值滤波 (5点, 去除脉冲噪声)
ComplementaryFilter flowDistanceFilter(0.8f);              // 光流测距低通滤波 (alpha=0.8)
ComplementaryFilter flowVelXFilter(0.3f);                  // 光流X轴速度低通滤波
ComplementaryFilter flowVelYFilter(0.3f);                  // 光流Y轴速度低通滤波
ComplementaryFilter estimatedVerticalVelocityFilter(0.4f); // 垂直速度估算低通滤波

IMU_AutoCalibrator imuCalibrator;

/*
 * ==========================================================================================
 * [6] 传感器与驱动对象
 * ==========================================================================================
 */
// --- 硬件传感器驱动对象 ---
MagSensor magSensor;                  // 磁力计统一管理 (IST8310/QMC5883L 自动探测, I2C Wire1)
Dps310 Dps310Sensor;                 // DPS310 气压计驱动 (I2C, IIC2, 0x77)
// ★2026-11-01 IMU 型号解耦：具体后端由 imu_factory 在 setup() 中创建。
//   指针初值 nullptr，initImu() 负责装配；readIMUData() 有判空。
ImuDevice *IMU = nullptr;
MTF02P mtf02pSensor;            // MTF02P 光流传感器驱动 (Serial7)
LQS48_Flow lqs48Sensor;   // LQS48 光流传感器驱动 (Serial7)

// --- 算法对象 ---
Madgwick madgwick; // Madgwick AHRS 姿态解算算法

// --- 辅助设备驱动对象 ---
StatusLED statusLed(LED_green);                 // 状态LED驱动 (绿灯, PE5)

// WS2812 RGB状态灯 (PD15, 单颗板载) — 通用库 WS2812Driver
WS2812Driver ws2812Led(WS2812_PIN, 1);
// 应用状态机（呼吸/闪烁），绑定驱动
Ws2812AppStatus ws2812AppStatus(ws2812Led);

// W25N01GV NAND Flash (SPI3) — 黑匣子存储
// 独立 SPIClass 实例（仿 CAN_SPI 模式），与 SPI1(IMU)/SPI2(CAN) 完全隔离。
// ★ SSEL 传 NC：硬件 NSS 会与手动 CS 控制冲突（NSS=HARD_OUTPUT 时外设自动拉 CS），
//   且 PA15 默认是 JTAG JTDI。CS 由命令层 digitalWrite 手动控制（软件 NSS）。
SPIClass FLASH_SPI(FLASH_SPI_MOSI, FLASH_SPI_MISO, FLASH_SPI_SCK);
W25N01GV flash(FLASH_SPI, FLASH_CS_PIN);
W25N01GVLog flashLog(flash);

AnoComProtocol AnoCom(&Serial6);
#ifdef BFS_ANOCOM_ON_USB
// USB 调试口上的 AnoCom 实例：上行参数/命令与下行全量遥测共用（下行受 s_usbTeleEnabled 与模式门控）。
AnoComProtocol AnoComUsb(&Serial8);
#endif                // 匿名地面站协议驱动 (Serial6)
CrsfSerial crsf(receiverSerial, CRSF_BAUDRATE); // CRSF遥控协议驱动 (Serial1, 420kbaud)

/*
 * ==========================================================================================
 * [7] 系统状态与通信缓存
 * ==========================================================================================
 */

// --- 7.1 全局标志位 ---
volatile bool dps310_read_success = false;
volatile bool imu_read_success = false;
volatile bool isDatalogging = false;
volatile bool fuelOK = false;
bool trajectoryPlanningStarted = false;
bool isLinkUp = false;
bool failsafe_in_flight = false;  // 失控保护：飞行中失控保持解锁
bool newEngineDataReceived = false;
bool positionHoldEnabled = false;

LoiterState loiter_state = LOITER_HOVERING;
VerticalLoiterState vertical_loiter_state = ALTITUDE_HOVERING;

// --- 7.2 传感器数据缓存 ---
float icm_Qw, icm_Qx, icm_Qy, icm_Qz;
float icm_Roll, icm_Pitch, icm_Yaw;
float backup_ahrs_Qw = 1.0f, backup_ahrs_Qx = 0.0f, backup_ahrs_Qy = 0.0f, backup_ahrs_Qz = 0.0f;
float backup_ahrs_roll = 0.0f, backup_ahrs_pitch = 0.0f, backup_ahrs_yaw = 0.0f;
float ahrs_yaw_correction_rad = 0.0f;
bool use_ekf_attitude_output = false;
float icm_gyro_x, icm_gyro_y, icm_gyro_z;
float icm_accel_x, icm_accel_y, icm_accel_z;

volatile float acc_sum_x = 0, acc_sum_y = 0, acc_sum_z = 0;
volatile float gyro_sum_x = 0, gyro_sum_y = 0, gyro_sum_z = 0;
volatile int imu_sample_count = 0;

const int NAV_IMU_DELTA_BUFFER_SIZE = 64;
volatile float imu_delta_theta_x[NAV_IMU_DELTA_BUFFER_SIZE] = {0};
volatile float imu_delta_theta_y[NAV_IMU_DELTA_BUFFER_SIZE] = {0};
volatile float imu_delta_theta_z[NAV_IMU_DELTA_BUFFER_SIZE] = {0};
volatile float imu_delta_v_x[NAV_IMU_DELTA_BUFFER_SIZE] = {0};
volatile float imu_delta_v_y[NAV_IMU_DELTA_BUFFER_SIZE] = {0};
volatile float imu_delta_v_z[NAV_IMU_DELTA_BUFFER_SIZE] = {0};
volatile float imu_delta_dt_s[NAV_IMU_DELTA_BUFFER_SIZE] = {0};
volatile float imu_delta_time_sum_s = 0.0f;
volatile int imu_delta_sample_count = 0;
volatile bool imu_delta_overflow = false;

float imu_die_temp_c = 0.0f;

// IMU 原始值通道（诊断）：readIMUData() 每拍写入，不参与解算。
volatile float g_imu_raw_acc_g[3] = {0.0f, 0.0f, 0.0f};
volatile float g_imu_raw_gyr_dps[3] = {0.0f, 0.0f, 0.0f};

// 分配层饱和次数：三个机型分支各自在最终输出处累加。
// [0..2] 纵列三轴；[3] 任一通道饱和（三机型都写，跨机型可比）。
uint32_t g_alloc_sat_count[4] = {0U, 0U, 0U, 0U};
float temperature_raw = 0.0f, pressure_raw = 0.0f;
float temperature = 0.0f, pressure = 0.0f;
float baro_altitude_raw = 0.0f, baro_altitude = 0.0f;

// 气压高度 EKF 融合遥测
float baro_ekf_innovation_m = 0.0f;
float ekf_accel_bias_z_mps2 = 0.0f;  // EKF Z轴加速度零偏遥测 (m/s^2)
float baro_ekf_test_ratio = 0.0f;
bool baro_ekf_fused = false;
bool baro_off_rtk_active = false;

// 气压健康门控（opt-in）：默认关闭；定义宏后默认开启，SIL 用 --baro-health-gate 覆盖。
#ifdef BFS_BARO_HEALTH_GATE
bool g_baro_health_gate_enable = true;
#else
bool g_baro_health_gate_enable = false;
#endif
bool g_gnss_vel_subset_recovery_enable = false;
float g_gnss_vel_subset_max_pos_resid_m = 25.0f;
int g_gnss_vel_subset_max_fires_per_epoch = 1;
bool g_baro_health_suspect = false;
uint16_t g_baro_health_flags = 0;
uint16_t g_baro_health_flags_cum = 0;
uint32_t g_baro_health_sus_count = 0;
float g_baro_health_drift_mps = 0.0f;
uint32_t g_baro_health_skips = 0;

volatile OpticalFlowData flow_data = {0};

// UART7 光流传感器自动识别状态（默认未识别，由 sensor_peripheral.cpp 的检测状态机锁定）
volatile FlowSensorType active_flow_sensor = FLOW_SENSOR_NONE;
volatile uint32_t flow_sensor_baud = 0;

volatile uint32_t g_flow_fusion_attempts = 0;
volatile uint32_t g_flow_fusion_fused = 0;
volatile uint32_t g_flow_fusion_rejected = 0;
volatile uint32_t g_flow_fusion_reanchors = 0;
volatile uint32_t g_baro_vel_aid_attempts = 0;
volatile uint32_t g_baro_vel_aid_fused = 0;
volatile uint32_t g_baro_vel_aid_rejected = 0;
#ifdef BFS_BARO_VERTICAL_VELOCITY_AID
bool g_baro_vel_aid_enable = true;   // 宏启用时默认开；SIL 可用 --baro-vel-aid 覆盖
#else
bool g_baro_vel_aid_enable = false;
#endif
#ifdef BFS_LONG_GNSS_OUTAGE_DESCENT_FLARE
bool g_flare_enable = true;          // 宏启用时默认开；SIL 可用 --flare 覆盖
#else
bool g_flare_enable = false;
#endif

// 通信协议数据
// 发动机控制器通信
uint8_t engineDataReceiveBuffer[ENGINE_FRAME_LEN]; // 发动机数据接收缓冲区 (15字节帧)
uint8_t engineDataReceiveIndex = 0;                // 当前接收字节索引
float receivedP1 = 0.0f;                           // 接收的氧压P1数据 (MPa)
float receivedP2 = 0.0f;                           // 接收的氧压P2数据 (MPa)
float receivedValveControl = 0.0f;                 // 接收的阀门控制量

// 电池电压（ADC_BATT PC5 采样），独立于外置电流计。
volatile float bat_voltage_mv = 0.0f;              // 电池电压 (mV)

// τm 一阶观测器转速估计（flight_control.cpp mix 层更新，2026-08-10 暴露为全局
// 供 AnoVars 通用变量上报——观测值 = 实际转速实时估计，调差速增益调试神器）
float g_wf_est = 0.0f;                             // 前电机观测转速 (rad/s)
float g_wt_est = 0.0f;                             // 尾电机观测转速 (rad/s)

uint16_t raw_rc_values[RC_INPUT_MAX_CHANNELS] = {0};
uint16_t raw_rc_count = 0;

volatile bool new_guidance_command_received = false;
volatile unsigned long last_guidance_command_millis = 0;
float guidance_accel_E_cmd = 0.0f;
float guidance_accel_N_cmd = 0.0f;
float guidance_accel_U_cmd = 0.0f;
uint32_t g_guidance_rx_frames = 0;
uint32_t g_guidance_rx_bad = 0;
uint32_t g_guidance_rx_last_ms = 0;
uint32_t g_posvel_tx_skipped = 0;

// 机载链路 MAVLink 模式统计
uint32_t g_onboard_mav_tx_frames = 0;
uint32_t g_onboard_mav_tx_skip = 0;
uint32_t g_onboard_mav_rx_cmd = 0;
uint32_t g_onboard_mav_rx_reject = 0;

// --- 7.3 导航与状态估计结果 ---
float estimated_height = 0.0f;

// HIL 硬件在环模式（见 state_data.h 声明）。int 而非 bool 便于 Debug 观察。
bool g_hil_mode = false;
uint32_t g_hil_last_rc_ms = 0;
uint32_t g_hil_last_imu_ms = 0;
uint32_t g_hil_last_baro_ms = 0;
HilGnssInput g_hil_gnss;
float estimated_velocity = 0.0f;
float fused_north_pos = 0.0f, fused_north_vel = 0.0f;
float fused_east_pos = 0.0f, fused_east_vel = 0.0f;

// 2状态垂直KF独立输出（与EKF并行运行，仅供遥测对比，不参与控制）
float vfk_height = 0.0f;
float vfk_velocity = 0.0f;

bool is_origin_position_set = false;
bool is_origin_lla_set = false;
float origin_north = 0.0f, origin_east = 0.0f, origin_down = 0.0f;
double origin_lat_deg = 0.0, origin_lon_deg = 0.0, origin_lat_rad = 0.0, origin_lon_rad = 0.0, origin_alt_m = 0.0;
// GNSS 垂直一致性重锚门控（opt-in）：默认关闭；定义宏后默认开启，
// SIL 用 --gnss-v-gate 0|1 在同一二进制内做 A/B。
#ifdef BFS_GNSS_VERTICAL_REANCHOR_GATE
bool g_gnss_v_gate_enable = true;
#else
bool g_gnss_v_gate_enable = false;
#endif
bool g_gnss_vert_suspect = false;
uint32_t g_gnss_vert_gate_frames = 0;
float relative_north = 0.0f, relative_east = 0.0f, relative_down = 0.0f;
float ubx_relative_north = 0.0f;
float ubx_relative_east = 0.0f;
float ubx_relative_down = 0.0f;

bool nav_system_initialized = false;
unsigned long last_ekf_update_us = 0;
bool nav_initialized_with_fake_origin = false;
bool nav_has_real_gnss_anchor = false;

// --- 导航数据源选择 ---
NavDataSource nav_data_source = NavDataSource::INTERNAL; // 默认内置数据源
bool deta100_online = false;             // DETA100 模块在线标志
bool deta100_detect_done = false;        // 上电检测是否已完成
uint32_t deta100_last_frame_ms = 0;      // DETA100 最后收到有效帧的时间戳
const uint32_t DETA100_DETECT_TIMEOUT_MS = 2000;  // 上电检测窗口 2s
const uint32_t DETA100_ONLINE_TIMEOUT_MS = 500;   // 运行中判定离线超时 500ms
uint32_t last_gnss_data_ms = 0;
const uint32_t GNSS_NAV_DATA_TIMEOUT_MS = 300;
uint32_t last_gnss_nav_valid_ms = 0;
const uint32_t GNSS_NAV_DROPOUT_HOLD_MS = 1000;

const float GNSS_MAX_HORZ_ACC_M = 6.0f;
const float GNSS_MAX_VERT_ACC_M = 12.0f;
const float GNSS_MAX_SPD_ACC_MPS = 1.0f;
const float GNSS_MAX_PDOP = 3.0f;
// GNSS_MIN_SV 已改为 state_data.h 的 constexpr（需编译期断言防门限倒挂）
const float GNSS_DOWNGRADE_MAX_SPD_ACC_MPS = 0.5f;
const uint32_t GNSS_PUMP_MAX_BYTES = 512U;
GnssRuntimeStatus gnss_status;

void resetHilGnssInput()
{
  g_hil_gnss = HilGnssInput{};
  last_gnss_data_ms = 0U;
  last_gnss_nav_valid_ms = 0U;
  gnss_status.has_measurement = false;
  gnss_status.has_last_tow = false;
  gnss_status.has_last_epoch_tow = false;
  gnss_status.has_obs = false;
  // health、调试变量也读取数值快照，进出 HIL 不能保留另一来源的 fix 和精度。
  gnss_status.last_obs_fix_type=gnss_status.last_obs_num_sv=0.f;
  gnss_status.last_obs_h_acc_m=gnss_status.last_obs_v_acc_m=gnss_status.last_obs_s_acc_mps=-1.f;
  gnss_status.last_obs_p_dop=-1.f;
  gnss_status.last_obs_vel_n_mps=gnss_status.last_obs_vel_e_mps=gnss_status.last_obs_vel_d_mps=0.f;
  gnss_status.last_obs_lla_rad_m.setZero();
  gnss_status.last_measurement_age_s=0.f;
}
MagRuntimeStatus mag_status;
bool g_heading_aiding_valid = false;
float g_heading_aiding_age_s = -1.0f;
bool g_pos_hold_degraded = true;
bool g_heading_hold_allowed = false;
// 无磁/磁仅初始对准的默认值来自参数块（编译期默认值在 FlightCtrlParams.h）。
uint8_t g_heading_aid_mode =
    static_cast<uint8_t>(kFlightCtrlParams.heading_aid_mode);
// 运动段姿态辅助模式（无 GNSS 数据新鲜且非静止）：
// 默认 BFS_ATT_AID_MODE_DEFAULT=5（严格 + 倾斜 σ 超 3° 后 AHRS 有界兜底）；
// 1=纯严格、0=AHRS 旧行为、2=严格+AHRS 回退、3=控制加速度指令补偿（研究臂）、
// 4=强振动回退。SIL --att-aid-mode 可覆盖。
uint8_t g_att_aid_mode = static_cast<uint8_t>(BFS_ATT_AID_MODE_DEFAULT);
float g_nav_tilt_sigma_deg = 0.0f;
bool g_ekf_converged = false;
float g_ekf_converged_s = 0.0f;
float g_ekf_level_hold_s = 0.0f;
float g_ekf_pos_sigma_m = 0.0f;
float g_ekf_vel_sigma_mps = 0.0f;
float g_ekf_tilt_sigma_deg = 0.0f;      // 倾斜 1σ（EKF，deg）
float g_nav_gyro_bias_norm_dps = 0.0f;
float g_nav_gyro_bias_dps[3] = {0.0f, 0.0f, 0.0f};
uint32_t g_nav_sg_attempt = 0;
uint32_t g_nav_sg_fused = 0;
uint32_t g_nav_static_frames = 0;
uint8_t g_nav_static_flag = 0;
float g_nav_mag_realign_deg = 0.0f;
uint8_t g_nav_mag_realign_state = 0;  // 0=未执行 1=融合成功 2=被门控或 NIS 拒绝
bool g_nav_mag_realign_done = false;  // 本轮 EKF 生命周期是否已尝试（重初始化清零）
bool g_nav_tilt_fb_active = false;      // mode 5 有界兜底激活标志
float g_nav_tilt_drift_deg = 0.0f;      // 无参考倾斜漂移预算（deg）
bool g_nav_tilt_degraded = false;       // 漂移预算超限（3°，告警）
bool g_nav_tilt_hard = false;           // 漂移预算超限（10°，硬降级建议）
float g_heading_align_deg = kFlightCtrlParams.heading_align_deg;
float g_nomag_bias_z_max_radps = 0.01f;
float g_gnss_outage_age_s = 0.0f;
float g_nomag_hold_left_s = -1.0f;
bool g_imu_static_calibrated = false;
float g_static_calib_s = 0.0f;
// 默认关闭硬门控：2026-10-25 SIL 显示当前 EKF 长静置后起飞反而更差
// （协方差过自信/GNSS 航向耦合），待修复后再启用 30 s 级要求。
float g_static_calib_required_s = 0.0f;
float g_ekf_q_accel_scale = 1.0f;
bool g_pos_hold_reanchor = false;
bool g_mode_degraded_heading = false;
bool g_mode_degraded_gnss = false;
float g_sil_pos_leg_n_m = 0.0f;
float g_sil_pos_leg_e_m = 0.0f;
uint8_t g_imu_health_state = 0;
uint16_t g_imu_health_flags = 0;
float g_imu_health_frozen_s = 0.0f;
float g_imu_health_no_sample_s = 0.0f;
float g_imu_health_sample_rate_hz = 0.0f;
volatile uint32_t g_nav_gap_max_us = 0;
volatile uint32_t g_nav_prof_tu_max_us = 0;
volatile uint32_t g_nav_prof_pos_max_us = 0;
volatile uint32_t g_nav_prof_gnss_max_us = 0;
volatile uint32_t g_nav_prof_delay_max_us = 0;
volatile uint32_t g_nav_stage_max_us[4] = {0,0,0,0};
uint32_t g_nav_increment_raw_ticks = 0U;
uint32_t g_nav_increment_fallback_ticks = 0U;
bool g_gnss_consistency_reject_enabled = false;
bfs::AidSourceStatusTracker aid_tracker;
uint32_t static_start_time = 0;
bool is_static_confirmed = false;

// --- 7.4 控制目标与输出 ---
// ★ 2026-08-08 C路径重构：rollRateTarget/pitchRateTarget/yawRateTarget、
//   error_*_deg、roll/pitch/yaw_output 已收拢进 gnc_tel（§4.0b）
// 姿态目标 (度)
float rollTarget = 0.0f, pitchTarget = 0.0f;         // Roll/Pitch 目标角度 (deg)

// 位置目标 (NED系, 米)
float targetNorth = 0.0f, targetEast = 0.0f;       // 水平位置目标 (m, NED系)
float targetVelNorth = 0.0f, targetVelEast = 0.0f; // 水平速度目标 (m/s, NED系)
float target_altitude = 0.0f;                      // 目标高度 (m, 向上为正)
float target_vertical_velocity = 0.0f;             // 目标垂直速度 (m/s, 向上为正)
float altitudeRateTarget = 0.0f;                   // 遥控器映射的目标垂直速度 (m/s)
bool autoAltitudeMode = false;                     // 自动高度模式激活标志
float target_accel_z_up_global = 0.0f;             // 天向运动目标加速度 (m/s^2, 向上为正)
// 位置控制层的加速度指令（NED，m/s²）：供导航层扣比力污染（2026-11-01）。
bool g_nav_cmd_accel_valid = false;
float g_nav_cmd_accel_n_mps2 = 0.0f;
float g_nav_cmd_accel_e_mps2 = 0.0f;
float g_nav_cmd_accel_up_mps2 = 0.0f;

// TVC 目标角度 (度)
float tvcTargetAngle1 = 0.0f, tvcTargetAngle2 = 0.0f; // TVC 通道1/2 目标摆角 (deg)

// 推力补偿分量 (单位推力矢量的水平分量)
float thrust_comp_N = 0.0f, thrust_comp_E = 0.0f; // 北向/东向推力补偿 (sin(tilt))

// 控制输出（alpha_ref_dps2/radps2 等控制链中间量见 gnc_tel §4.0b）
float throttlePercent = 0.0f; // 油门百分比 (0-100%)

// ---- 在线参数辨识结果（★ 纯观测，不参与控制回路）----
// 初值 b=1.0 表示"与名义惯量一致"，激励不足时保持该值。
float id_b_est[3]      = {1.0f, 1.0f, 1.0f};
float id_d_est[3]      = {0.0f, 0.0f, 0.0f};
float id_cg_mm         = 0.0f;
bool  id_excited[3]    = {false, false, false};
float id_kp_suggest[3] = {0.0f, 0.0f, 0.0f};

// 执行机构输出百分比 (用于遥测显示)
float ch1_output = 0.0f, ch2_output = 0.0f; // PA0:上摆舵机(滚转/δ_f), PA1:下摆舵机(俯仰/δ_t)  ★2026-08-07轴置换
float ch3_output = 0.0f, ch4_output = 0.0f; // 主电机1/2 输出百分比
// 执行器指令（物理量纲，全模式有效）——AnoCom 0x40 执行器帧
float g_tvc_upper_deg = 0.0f;   // 上摆座角指令 deg（滚转主控，★2026-08-07 轴置换）
float g_tvc_lower_deg  = 0.0f;   // 下摆座角指令 deg（俯仰主控）

// 当前飞行模式 (由 runGNCExecutive 写入, 供 handleAnoCom 遥测发送)
ControlMode g_current_flight_mode = MANUAL;
// 当前解锁状态 (由 runGNCExecutive 写入, 供 handleAnoCom 遥测发送)
bool g_is_unlocked = false;

// 执行器故障监测只读标志（2026-10）
bool g_actuator_servo_jam = false;
bool g_actuator_thrust_loss = false;
bool g_actuator_controlled_descent_request = false;

/*
 * ==========================================================================================
 * [8] 任务调度系统
 * ==========================================================================================
 */
Task tasks[MAX_TASKS];
uint8_t taskCount = 0;

/*
 * ==========================================================================================
 * DETA100 模块全局变量
 * ==========================================================================================
 */
// DETA100 输出数据的中值滤波器 (用于去除 AHRS 欧拉角的脉冲噪声)
MedianFilter HeadingFilter(5); // 航向角中值滤波 (5点窗口)
MedianFilter PitchFilter(3);   // 俯仰角中值滤波 (3点窗口)
MedianFilter RollFilter(3);    // 滚转角中值滤波 (3点窗口)

// DETA100 解析后的结构化数据包实例
IMUPacket IMU_Packet;                  // IMU 原始数据包 (陀螺仪/加速度计/磁力计)
AHRSPacket AHRS_Packet;                // AHRS 姿态数据包 (欧拉角/四元数)
INS_GNSSPacket INS_GNSS_Packet;        // INS/GNSS 组合导航数据包 (位置/速度/加速度)
GeodeticPosPacket Geodetic_Pos_Packet; // 大地坐标数据包 (经纬高/精度)
StatusPacket Status_Packet;            // 系统状态数据包 (故障/滤波器状态)

// DETA100 数据就绪标志 (由 Read_DETA100Data 设置, 由 DataUnpacking 清除)
bool Data_of_IMU = false;          // IMU 数据已接收标志
bool Data_of_AHRS = false;         // AHRS 数据已接收标志
bool Data_of_INS_GNSS = false;     // INS/GNSS 数据已接收标志
bool Data_of_Geodetic_Pos = false; // 大地坐标数据已接收标志
bool Data_of_Status = false;       // 系统状态数据已接收标志

// DETA100 原始字节缓冲区 (由 Read_DETA100Data 填充, 由 DataUnpacking 解析)
uint8_t IMU_Data[IMU_TYPE_LEN];                   // IMU 原始帧缓冲区 (64字节)
uint8_t AHRS_Data[AHRS_TYPE_LEN];                 // AHRS 原始帧缓冲区 (56字节)
uint8_t INS_GNSS_Data[INS_GNSS_TYPE_LEN];         // INS/GNSS 原始帧缓冲区 (80字节)
uint8_t Geodetic_Pos_Data[GEODETIC_POS_TYPE_LEN]; // 大地坐标原始帧缓冲区 (40字节)
uint8_t Status_Data[STATUS_TYPE_LEN];             // 系统状态原始帧缓冲区 (12字节)
uint8_t Fd_data[256];                             // 通用帧接收缓冲区

/*
 * ==========================================================================================
 * 控制参数应用（须在所有 PID/滤波器对象定义之后，故置于文件末尾）
 * ==========================================================================================
 */

/**
 * @brief 把 `kFlightCtrlParams` 同步到 12 个 PositionPID 与 12 个控制滤波器（无扰）
 *
 * @details 调用点：AnoCom 0xE1 写入成功后（ano_params.cpp）、0xE0 CMD 0x10/0xAA 恢复默认后、
 *          MAVLink PARAM_SET 后。同步内容 = kp/ki/kd、输出限幅、积分限幅、积分分离阈值、
 *          微分滤波 alpha、积分使能（enabled=false 时清积分，与构造语义一致）。
 * @note ① 只改参数、不重置 PID 内部状态，因此在线调参不会造成控制输出跳变；
 *       ② 必须定义在全部 PID/滤波器对象之后（文件末尾），否则构造顺序竞争；
 *       ③ 本函数不做范围校验——合法性由调用方（ano_param 反序列化/MAVLink 写入）保证。
 * @ref GCS-001 §2（在线读写与无扰同步）；docs/C路径-参数集中与遥测结构化方案.md §4.3
 */
void applyFlightCtrlParams()
{
    // ★ 单涵道机型：速率环工作在“舵角域”，控制舵角上限直接就是 PID 输出限幅
    //   ——设 ctrl_vane_deg=20 表示舵面最多偏 20°，与源机型口径一致。
#ifdef BFS_SINGLE_EDF_4VANE
    {
        const SingleEdf4VaneHwParams &P = kFlightCtrlParams.single_edf;
        // ★ 限幅口径换算（内部自动完成，用户只设机械摆角）：
        //   用户参数 = sedf.ctrl_vane_deg [deg]（舵面最多偏多少度）
        //   PID 限幅 = 满舵角对应角加速度 = δ·(4k/I)·(180/π) [deg/s²]
        //   推导：三轴舵角需求 δ → 力矩 τ=I·α；δ = Hᵀ·τ/(4k) ⇒ α = δ·4k/I。
        //   默认 20° → roll/pitch 4583.66、yaw 3055.78（yaw 惯量 0.03）。
        //   两个物理量（k、I）标定更新后，这组限幅自动跟随，不需要重调增益。
        // ★ 2026-11-06 审计修复：换算取 min(ctrl_vane_deg, vane_max_deg)。
        //   分配器联合限幅（flight_control.cpp）本就取两者较小值，派生限幅若只看
        //   ctrl_vane_deg，用户把软件限幅设到 45° 时会派生出 ~10313 deg/s²，超过
        //   GCS 为 rate_*.out_max 设的 10000 上限 → param load 回放快照中途被拦。
        const float vane_eff_deg =
            (P.ctrl_vane_deg < P.vane_max_deg) ? P.ctrl_vane_deg : P.vane_max_deg;
        const float rad2deg = 57.2957795f;
        const float alpha_full_roll =
            vane_eff_deg * (4.0f * P.vane_moment_nm_per_deg / P.inertia_roll_kgm2) * rad2deg;
        const float alpha_full_pitch =
            vane_eff_deg * (4.0f * P.vane_moment_nm_per_deg / P.inertia_pitch_kgm2) * rad2deg;
        const float alpha_full_yaw =
            vane_eff_deg * (4.0f * P.vane_moment_nm_per_deg / P.inertia_yaw_kgm2) * rad2deg;
        kFlightCtrlParams.rate_roll.out_max = alpha_full_roll;
        kFlightCtrlParams.rate_roll.out_min = -alpha_full_roll;
        kFlightCtrlParams.rate_pitch.out_max = alpha_full_pitch;
        kFlightCtrlParams.rate_pitch.out_min = -alpha_full_pitch;
        kFlightCtrlParams.rate_yaw.out_max = alpha_full_yaw;
        kFlightCtrlParams.rate_yaw.out_min = -alpha_full_yaw;
    }
#endif
#ifdef BFS_COAXIAL_VTVL
    {
        // ★ 共轴机型（2026-11-10 统一到通用控制链）：速率环 PID 工作在通用
        //   deg/s² 域，输出限幅必须等于"舵面全行程对应的角加速度"。
        //   TVC 摆角 δ → 角加速度 α（悬停点线性化，T 取 mg）：
        //     α[rad/s²] = (lever_m·T/I)·δ[rad]
        //     α[deg/s²] = (lever_m·T/I)·δ[deg]      ← (π/180)·(180/π)=1，两次换算抵消
        //   所以 roll/pitch 直接 (lever·T/I)·max_corr_deg，默认 0.15·8.22/0.05·10
        //   ≈ 246.7 deg/s²（10° 舵角）。
        //   偏航走差速：α_yaw = (k_yaw/I_yaw)·diff_us，需乘 180/π 转 deg/s²，
        //   默认 (1e-6/0.08)·180·57.2958 ≈ 0.1289 deg/s²（180 µs 差速）。
        //   物理量标定后限幅自动跟随；用户只调 coax.max_corr_deg / coax.max_yaw_us。
        const CoaxialCtrlParams &P = kFlightCtrlParams.coax;
        const float t_hover = P.mass_kg * ekf_gravity_mps2;
        const float rad2deg = 57.2957795f;
        const float roll_full_deg_s2 =
            (P.lever_m * t_hover / P.inertia_roll_kgm2) * P.ctrl.max_correction_deg;
        const float pitch_full_deg_s2 =
            (P.lever_m * t_hover / P.inertia_pitch_kgm2) * P.ctrl.max_correction_deg;
        const float yaw_full_deg_s2 =
            (P.yaw_moment_nm_per_us / P.inertia_yaw_kgm2) * P.ctrl.max_yaw_diff_us * rad2deg;
        kFlightCtrlParams.rate_roll.out_max = roll_full_deg_s2;
        kFlightCtrlParams.rate_roll.out_min = -roll_full_deg_s2;
        kFlightCtrlParams.rate_pitch.out_max = pitch_full_deg_s2;
        kFlightCtrlParams.rate_pitch.out_min = -pitch_full_deg_s2;
        kFlightCtrlParams.rate_yaw.out_max = yaw_full_deg_s2;
        kFlightCtrlParams.rate_yaw.out_min = -yaw_full_deg_s2;
    }
#endif
#ifdef BFS_LIQUID_ROCKET
    {
        // ★ 液体火箭 VTVL（2026-11-29）：速率环 PID 输出是角加速度 [deg/s²]，
        //   限幅必须等于"摆座/偏航舵全行程对应的角加速度"，否则积分会在
        //   分配器钳位之外继续累积（分配器虽会钳位，但会造成回中滞后）。
        //   摆座：α[deg/s²] = (L·T_hover/I)·δ[deg]（(π/180)·(180/π)=1 抵消）；
        //   偏航：α_yaw = (M_yaw/Izz)·180/π。
        //   默认值：L=0.5、T=16.5×g≈161.8 N、I=0.6 → 10° 摆角约 1348 deg/s²；
        //           偏航 2.0/0.25×57.3 ≈ 458 deg/s²。
        //   参数标定后限幅自动跟随，不需要重调增益。
        const bfs::LiquidRocketHwParams &P = kFlightCtrlParams.liquid_rocket;
        const float tilt_limit_deg = (P.ctrl_gimbal_deg < P.max_gimbal_deg)
                                         ? P.ctrl_gimbal_deg
                                         : P.max_gimbal_deg;
        const float t_hover = P.mass_kg * ekf_gravity_mps2;
        const float rad2deg = 57.2957795f;
        const float roll_full_deg_s2 =
            (P.lever_m * t_hover / P.inertia_kgm2[0]) * tilt_limit_deg;
        const float pitch_full_deg_s2 =
            (P.lever_m * t_hover / P.inertia_kgm2[1]) * tilt_limit_deg;
        const float yaw_full_deg_s2 =
            (P.rcs_moment_nm / P.inertia_kgm2[2]) * rad2deg;
        kFlightCtrlParams.rate_roll.out_max = roll_full_deg_s2;
        kFlightCtrlParams.rate_roll.out_min = -roll_full_deg_s2;
        kFlightCtrlParams.rate_pitch.out_max = pitch_full_deg_s2;
        kFlightCtrlParams.rate_pitch.out_min = -pitch_full_deg_s2;
        kFlightCtrlParams.rate_yaw.out_max = yaw_full_deg_s2;
        kFlightCtrlParams.rate_yaw.out_min = -yaw_full_deg_s2;
    }
#endif
    // ★ 2026-12-05 防御：上面三处机型派生限幅都是
    //   「物理量相除 → 直接写 out_max/out_min」，没有任何零值或有限性检查。
    //   参数链路 0xE1 写入只拒 NaN/Inf、不拒 0（范围校验在 GCS 侧），所以一条
    //   coax.inertia_roll_kgm2=0 就能让 t_hover/0 变成 Inf，setOutputLimits 收到
    //   Inf 后 PID 输出限幅形同不存在——角加速度指令不再被物理权限约束。
    //   这里统一兜一层：任一轴的限幅非有限或符号反了，就退回与 GCS
    //   rate_*.out_max 上限一致的安全值。参数合法时这条分支不执行，行为零变化。
    {
        constexpr float kSafeRateLimitDegS2 = 10000.0f;
        auto sanitize_rate_limit = [](float &lo, float &hi)
        {
            const bool ok = std::isfinite(hi) && std::isfinite(lo) &&
                            hi > 0.0f && lo < 0.0f;
            if (!ok)
            {
                hi = kSafeRateLimitDegS2;
                lo = -kSafeRateLimitDegS2;
            }
        };
        sanitize_rate_limit(kFlightCtrlParams.rate_roll.out_min,
                            kFlightCtrlParams.rate_roll.out_max);
        sanitize_rate_limit(kFlightCtrlParams.rate_pitch.out_min,
                            kFlightCtrlParams.rate_pitch.out_max);
        sanitize_rate_limit(kFlightCtrlParams.rate_yaw.out_min,
                            kFlightCtrlParams.rate_yaw.out_max);
    }
    auto applyPid = [](PositionPID &pid, const PidTuneParams &p)
    {
        pid.setParams(p.kp, p.ki, p.kd);
        pid.setOutputLimits(p.out_min, p.out_max);
        pid.setIntegralLimit(p.int_limit);
        pid.setIntegralThreshold(p.threshold);
        pid.setFilterCoefficient(p.filter_alpha);
        pid.setIntegralEnable(p.enabled);
    };
    // 姿态串级（外环 + 内环）
    applyPid(rollAnglePID,  kFlightCtrlParams.att_roll);
    applyPid(rollRatePID,   kFlightCtrlParams.rate_roll);
    applyPid(pitchAnglePID, kFlightCtrlParams.att_pitch);
    applyPid(pitchRatePID,  kFlightCtrlParams.rate_pitch);
    applyPid(yawAnglePID,   kFlightCtrlParams.att_yaw);
    applyPid(yawRatePID,    kFlightCtrlParams.rate_yaw);
    // 垂直串级
    applyPid(altitudePositionPController,   kFlightCtrlParams.alt_pos);
    applyPid(altitudeVelocityPIDController, kFlightCtrlParams.alt_vel);
    // 水平位置/速度串级
    applyPid(northPosPID, kFlightCtrlParams.pos_n);
    applyPid(eastPosPID,  kFlightCtrlParams.pos_e);
    applyPid(northVelPID, kFlightCtrlParams.vel_n);
    applyPid(eastVelPID,  kFlightCtrlParams.vel_e);
    // 控制滤波器 alpha（保留滤波状态）
    rollSpeedFilter.setAlpha(kFlightCtrlParams.speed_filter_alpha[0]);
    pitchSpeedFilter.setAlpha(kFlightCtrlParams.speed_filter_alpha[1]);
    yawSpeedFilter.setAlpha(kFlightCtrlParams.speed_filter_alpha[2]);
    rollSpeedFilter2.setAlpha(kFlightCtrlParams.speed_filter_alpha2[0]);
    pitchSpeedFilter2.setAlpha(kFlightCtrlParams.speed_filter_alpha2[1]);
    yawSpeedFilter2.setAlpha(kFlightCtrlParams.speed_filter_alpha2[2]);
    rollAngleOutputFilter.setAlpha(kFlightCtrlParams.angle_out_filter_alpha[0]);
    pitchAngleOutputFilter.setAlpha(kFlightCtrlParams.angle_out_filter_alpha[1]);
    yawAngleOutputFilter.setAlpha(kFlightCtrlParams.angle_out_filter_alpha[2]);
    rollOutputFilter.setAlpha(kFlightCtrlParams.output_filter_alpha[0]);
    pitchOutputFilter.setAlpha(kFlightCtrlParams.output_filter_alpha[1]);
    yawOutputFilter.setAlpha(kFlightCtrlParams.output_filter_alpha[2]);
    // 航向源参数同步（0xE1 写入后立即生效；对准角仅影响下一次导航初始化）
    int mode = static_cast<int>(kFlightCtrlParams.heading_aid_mode + 0.5f);
    if (mode < 0) mode = 0;
    if (mode > 2) mode = 2;
    g_heading_aid_mode = run_mode::bench() ? 0U : static_cast<uint8_t>(mode);
    g_heading_align_deg = kFlightCtrlParams.heading_align_deg;
    // ★ 2026-11-10：共轴已统一到通用控制链，不再向 CoaxialVtvController 推送参数。
    //   共轴的物理/输出常量由 flight_control.cpp 每拍从 kFlightCtrlParams.coax 读取，
    //   增益走上面已同步的通用 att_*/rate_* 实例。
}
