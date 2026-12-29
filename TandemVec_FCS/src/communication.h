/**
 * @file    communication.h
 * @module  固件/通信（AnoCom、机载链路、黑匣子与调试控制台）
 * @brief   声明地面站、通道转发及机载链路入口
 * @details 本头文件按链路分组声明：
 *          遥控：CRSF 通道转发，接收机输入由 rc_receiver 处理；
 *          遥测：AnoCom（200Hz 双环）与 MAVLink（DBG `proto` 二选一）、Serial5 上位机、
 *          Serial3/SD 黑匣子、Serial2 发动机；
 *          ELRS 传感器回传入口单独见 elrs_telemetry.h；调试：DBG 控制台及其子命令
 *          （WS2812/GPIO/TIM4/Flash/MagCal/任务统计）。
 *          不变量：所有下行发送前查 availableForWrite，缓冲不足整帧跳过，绝不阻塞控制环。
 * @theory  N/A（链路与协议声明，无理论模型）
 * @ref     PROTOCOL-001 §一~§六（AnoCom 帧格式与功能码）；COMM-001 §3（频率表）、
 *          §4（双环/组模式）；GCS-001 §2（0xE0/0xE1 参数读写）；AGENTS.md 踩坑记录
 * @frame   协议帧与坐标系无关 N/A；帧内位置/速度为 NED，姿态字段按协议转角度
 * @units   帧内缩放见各帧发送点；函数参数注释里只写物理量单位（µs/deg/rad/s²）
 * @note    MAVLink 和 AnoCom 共用 Serial6，按互斥使用（`s_mav_active` 标志保证）；
 *          Serial6 波特率唯一来源为 state_data.h 的 `SERIAL6_BAUDRATE`（921600）。
 * @see     src/communication.cpp、src/elrs_telemetry.h、src/ano_params.h、
 *          src/ano_vars.h、src/mavlink_bridge.h
 */
#pragma once
#include "state_data.h"

#ifndef BFS_FLYINGRC_INA226
#if defined(ARDUINO_ARCH_STM32) && defined(BFS_COAXIAL_VTVL)
#define BFS_FLYINGRC_INA226 1
#else
#define BFS_FLYINGRC_INA226 0
#endif
#endif

/**
 * @brief 查询当前是否允许周期打印任务统计
 *
 * 仅在 DBG 且未读取 Flash 时打印，避免污染遥测和二进制日志。
 */
bool debugProfileOutputAllowed();

/**
 * @brief 黑匣子段通道名提供者（main.cpp 注册给 flashLog）
 *
 * 返回逗号分隔的通道名字符串——writeSegmentHeader 写段起始页时
 * 用它把 S 帧拼进段头同页（2026-08-09 修复：S 帧此前随解锁游标写入，
 * 远离段头导致导出读不到通道名）。
 */
const char *bbSegmentNames();

/**
 * @brief 解析发动机控制器数据帧
 *
 * 校验帧头 (0xA5)、长度、校验和，通过 memcpy 小端序解析三个 float：
 * receivedP1 (氧压1), receivedP2 (氧压2), receivedValveControl (阀门控制)
 */
void processReceivedEngineData();

/**
 * @brief 接收发动机控制器串口数据
 *
 * 从 Serial2 逐字节读取数据，实现帧同步状态机。
 * 帧头 (0xA5) 匹配后开始缓存，收满 15 字节后调用解析函数。
 */
void receiveEngineData();

/**
 * @brief 构建并发送 CRSF 通道数据帧
 *
 * 将 16 个 PWM 通道值打包为 CRSF RC Channels Packed 帧：
 * - PWM (988-2012) -> CRSF原始值 (172-1811), 11位编码
 * - 使用 64 位累加器进行位打包
 * - CRC8-DVB-S2 校验
 *
 * @param channels 16个通道的PWM值数组
 * @return true 发送成功, false 发送失败
 */
bool send_crsf_frame(uint16_t channels[RC_INPUT_MAX_CHANNELS]);

/**
 * @brief 初始化发动机/数据转发串口
 *
 * 配置 Serial2 (发动机控制器): 921600 波特率
 */
void setup_transmitter_uart();

/**
 * @brief 初始化系统 LED 和点火引脚
 *
 * 配置黄灯、绿灯、点火控制引脚为输出模式，设置初始电平。
 */
void setup_led();

/**
 * @brief 匿名地面站通信任务 (200Hz, 双向；★2026-08-10 COMM-001 双环结构)
 *
 * 上行接收 (第一层):
 * - 每次调用开头执行 receiveData() 消费 Serial6 上行字节 (单轮上限 256 字节)
 * - 校验通过的帧触发 onAnoRxFrame 回调
 * - 对参数类帧 (0xE0/0xE1) 回传 0x00 校验帧 (真实 SC/AC)
 * - 对 0xE0 读取设备信息命令返回 0xE3 设备信息帧；0xF3 回变量清单
 * - 回传 TX 发送带 availableForWrite 非阻塞保护, 不执行任何控制逻辑
 *
 * 下行发送: 200Hz tick 取模分档（详见 communication.cpp handleAnoCom 的 L1 文档）:
 * - 快环 100Hz (奇数 tick): 0x01 IMU + 0x03 欧拉 + 0x0A 目标姿态 + 0x21 控制量 + 0xF1 执行器
 * - 位置 50Hz (t%4==2): 0x08 位置偏移
 * - 遥控 25Hz (t%8==4): 0x40 遥控器数据
 * - 显示 25Hz (t%8==6): 0x05 高度 + 0x06 模式 + 0x07 速度 + 0x20 PWM + 0x0B 目标速度
 * - GNSS/氧压 10Hz (t%20==10): 0x30 GPS + 0x0D 电压电流(含氧压占用)
 * - 同 tick 多帧用组模式 (beginGroup/endGroup) 合并为单次 write
 *
 * @note 旧描述"4 组分时轮发 50Hz"已废止（COMM-001 决策 D3/D4）——帧格式与缩放零改动，
 *       只改发送频率与组包方式；快变字段每 tick 采集（陈旧度 ≤5ms）。
 * @ref   COMM-001 §3（频率表）、§4 A3/B1/B2；AGENTS.md 踩坑记录（遥测双环结构）
 */
void handleAnoCom();

/**
 * @brief ELRS 原始遥控数据接收任务 (250Hz)
 *
 * 从 Serial1 读取 CRSF 数据并调用 crsf_parse 解析。
 * 最多尝试 3 次解析，失败后清空串口缓冲区。
 */
void handleElrs();

/**
 * @brief CRSF 通道转发任务 (250Hz)
 *
 * 接收发动机数据，构建16通道CRSF帧并发送：
 * - 通道1-2: Roll/Pitch 直接转发
 * - 通道3: 油门百分比映射回PWM
 * - 通道5: 燃料安全联锁 (fuelOK为false时强制锁定)
 * - 通道6-9: 点火/模式/TVC/姿态模式
 * - 通道10-16: 直接转发
 */
void handleCrsf();

/**
 * @brief 电池电压采样任务 (10Hz)
 *
 * 从 ADC_BATT (PC5) 读取电池分压电压并换算为真实电压。
 * 更新独立 ADC 电压和 FlyingRC INA226，遥测发送时按样本年龄选择数据源。
 */
void updateBatteryMonitor();

/// 高频电流计采样任务（共轴默认 200 Hz）：只轮询 INA226，不改 10 Hz 的 ADC 电压滤波。
void updateCurrentMonitor();

/**
 * @brief Serial8 调试遥测任务 (200Hz)
 *
 * 通过 USB Type-C 串口打印完整的飞行数据 CSV 行：
 * 姿态欧拉角, 四元数, 角速度, 加速度, 姿态误差, 时间戳
 */
void handleTelemetry();

/**
 * @brief 黑匣子数据记录任务 (200Hz)
 *
 * 通过 Serial3 (1.5Mbaud) 记录飞行数据到黑匣子：
 * - 段开始/结束标记 (#LOG_START / #LOG_END)
 * - CSV 格式: 原有 13 列姿态/角速度/指令，板载 I 帧另有导航和健康字段
 * - 检测解锁上升沿/下降沿自动启停记录
 */
void handleDataLogging();

/**
 * @brief 上位机数据发送任务 (100Hz)
 *
 * 通过 Serial5 向制导机发送 74 字节帧（`UPLINK_18FLOAT=0` 编译回 34 字节旧帧）：
 * - 帧头 0xAA + 18个float (auto/fire/时间, 位置 N/E/U, 速度 N/E/U, 姿态(rad),
 *   角速度(rad/s), 加速度 U/E/N) + 帧尾 0x55
 */
void sendPositionVelocityData();

/**
 * @brief 制导指令接收任务 (250Hz)
 *
 * 从 Serial5 接收上位机下发的 14 字节制导指令帧：
 * - 帧头 0xAA + 3个float (加速度U/E/N, m/s^2) + 帧尾 0x55
 * - 高性能状态机解析，支持快速重同步
 * - 安全检查: NaN/Inf检测 + 加速度范围限制 (XY: 10m/s^2, Z: 10m/s^2)
 */
void handleGuidanceCommands();

/**
 * @brief 状态灯任务 (100Hz)
 *
 * 采集同一拍的业务快照，交给灯效策略决定主色与提示：
 * - 空中失控 > 电池危险 > 校准 > 无接收机 / 地面断链
 * - 已解锁：主色 = GNC 实际生效模式（手动绿 / 定高青 / 定点白 / 制导紫），
 *   普通提示（弱链 / 待收敛 / 无定位）以短闪穿插，不覆盖模式色
 * - 地面：待机蓝，或直接显示待收敛 / 无定位提示
 * 调试台架灯效由同一任务推进并自动恢复，见 handleDebugConsole 的 ws 系列命令。
 */
void handleStatusLedTask();

/**
 * @brief 调试模式独立任务（200Hz）
 *
 * Serial6 收到 "DBG\n" 进入调试模式（handleDebugConsole），"exit" 退出。
 * 2026-08-08 从 handleAnoCom 移出：调试通道与 AnoCom 遥测解耦，
 * 避免遥测洪水淹没 DBG 检测。
 */
void handleDebugTask();

/**
 * @brief 主循环空隙推进一次 NAND 状态机，全程不等待芯片完成。
 */
void handleFlashService();
bool flashExportPending();

/**
 * @brief 调试模式控制台（Serial6 共用）
 *
 * 进入方式：Serial6 收到 "DBG\n"（地面站数传协议下该序列不会自然出现）
 * 退出方式：调试模式下发 "exit"
 * 命令集：help / ws <r> <g> <b> / wsoff / wsseq [ms] / wsstat / ver / exit
 */
void handleDebugConsole(Uart &serial, char *line, uint8_t *lineLen,
                        uint8_t maxLen, bool &dbgMode);

/**
 * @brief GPIO 诊断：打印 PD15 (WS2812) 实时寄存器状态
 * 调试命令 "gpio" 调用
 */
void debugGpioDump(Uart &serial);

/**
 * @brief TIM4+DMA 诊断：验证 DMA 链路是否真的工作
 * 调试命令 "tim4" 调用
 */
void debugTim4Dump(Uart &serial);

/**
 * @brief Flash 调试命令（id/erase/stat/dump/test）
 * 调试命令 "flash <sub>" 调用
 */
void debugFlashCommand(Uart &serial, char *args);

/**
 * @brief 磁力计椭球标定调试命令（status/start/stop/fit/save/load/clear/erase）
 * 调试命令 "magcal <sub>" 调用
 */
void debugMagCalCommand(Uart &serial, char *args);

/**
 * @brief MAVLink 遥测发送任务 (200Hz)
 *
 * 通过 Serial6 发送 MAVLink 协议数据包，兼容 Mission Planner / QGC：
 * - 1Hz: HEARTBEAT, SYS_STATUS, BATTERY_STATUS
 * - 20Hz: GLOBAL_POSITION_INT, VFR_HUD, RC_CHANNELS_RAW
 * - 40Hz: ATTITUDE, ATTITUDE_QUATERNION, RAW_IMU
 */
void handleMavlink();
