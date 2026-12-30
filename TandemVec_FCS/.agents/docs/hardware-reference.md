# 硬件参考 — 串口分配与已验证电路事实

> 从 AGENTS.md 外移（2026-08 精简）。**何时读**：修改任何串口、引脚、传感器驱动相关代码之前，或排查通信/外设问题时。

## 串口分配总览（安全规则：改动前必须对照）

| 串口 | 硬件标识 | 角色 |
|---|---|---|
| Serial1 | USART1 | ELRS 接收机（CRSF 输入，420 kbaud） |
| Serial2 | USART2 | 发动机控制器 / 数据转发（921600 baud） |
| Serial3 | USART3 | 黑匣子数据记录（1.5 Mbaud，高速） |
| Serial4 | UART4 | DETA100 模块 **或** UBX GNSS，二选一，由上电检测锁定 |
| Serial5 | UART5 | 上位机轨迹规划接口 + 制导指令接收（921600 baud） |
| Serial6 | USART6 | AnoCom / MAVLink 地面站通信，互斥使用（**波特率见 `state_data.h` 的 `SERIAL6_BAUDRATE`**，2026-08-07 对齐 2.4G 数传为 2M，随数传模块可调；调试模式入口 "DBG\n"，见 AGENTS.md §调试工具链） |
| Serial7 | UART7 | 光流传感器接口（自动识别：LQS48@921600 / MTF02P@115200） |
| Serial8 | UART8 | USB Type-C 调试输出（4000000 baud，BFS_DBG_UART_BAUD 可覆盖）；**CH343 是板载贴片芯片**，UART8(PE0/PE1) 到板边 C 口走 **PCB 走线**，不是外部杜邦线或 USB-TTL 模块 → 该口通信异常时**不要先怀疑接线接触不良**，先查软件/配置（2026-11-07 用户确认） |

接 ZED-F9P 时，飞控 UART4 对接接收机 UART1（921600 baud），数传 TX 接接收机 UART2 RX（115200 baud，RTCM3 输入）。接收机 UART2 与飞控 Serial2 是两个独立接口。

## 已验证关键事实（不得随意修改）

| 事实 | 说明 |
|------|------|
| 磁力计使用 **I2C1** (PB7/PB6, 400 kHz) | 共轴 IST8310 地址 0x0E，验证 ID 0x10。 |
| DPS310 使用 **I2C2** (PB11/PB10，共轴与 INA226 共享 400 kHz，独占时 1 MHz) | 非 SPI4。`电路拓扑参考.md` v1 错标为 SPI4，已于 2026-06-30 修正。SPI4 (PE11-14) 在 PCB 上已引出但未连接任何器件。 |
| DPS310 PE15 用作 **I2C 地址选择** (HIGH→0x77) | 原理图网络名 `BARO_INT` 有误导性，实际是 I2C 地址选择引脚 |
| ICM42688 在原理图中位号为 **R12** | 非电阻，是 LGA-14 IMU 芯片。`GYRO_INT` 连接 PC4，但固件用轮询未使用中断 |
| **全部 8 路 UART / 4 路 SPI / 2 路 I2C / 8 路 PWM 引脚** 已于 2026-06-30 EDA 实测交叉验证一致 | — |
| **UART8 双向链路 2026-11-07 实测通过** | 下行 100 Hz×74 B = 7.4 KB/s 零丢帧；上行 10 Hz 发 20 帧收 20 帧、demo 发 62 帧收 62 帧（100%）。★ 踩坑：`BFS_ANOCOM_ON_USB` 会让 `AnoComProtocol AnoComUsb(&Serial8)` 也挂到 Serial8，与 `BFS_ONBOARD_LINK_ON_UART8` 抢同一串口，上行帧被当非 0xAB 垃圾吃掉（实测只剩 30%，且 `bad=0` 因为帧根本没到解析器）。同口跑两种协议时只能有一个消费者。 |

## 未使用硬件资源（扩展开发时优先查阅）

| 资源 | MCU 引脚 | 接口 | 详见文档 § |
|------|---------|------|----------|
| CAN 总线 (MCP2515+TJA1050) | PB12/PB13/PB14/PB15/PD10 | SPI2 | 12.1 |
| W25N01GV Flash (128MB) | PA15/PC10/PC11/PB2 | SPI3 | 12.2 |
| 备用 PWM (S5/S6/S8) | PB0/PB1/PC9 | TIM | 12.4 |
| 空闲 SPI4 | PE11/PE12/PE13/PE14 | SPI | 12.5 |
| 未连接 GPIO (10个) | PE2/PE3/PA8/PD11-14/PD4/PB8-9 | — | 12.6 |
| 扩展连接器 (U12 I2C, U39 GPS等) | — | — | 12.8 |

> **已启用（2026-08-08）**：WS2812 RGB (PD15) 已由 `lib/WS2812Driver/` 驱动（见 12.3），不再属于未使用资源。
> 💡 开发新功能时先对照 `docs/电路拓扑参考.md` §12 和上表，避免引脚冲突。CAN、Flash 是最高优先级的扩展方向。

## 遥控通道语义

> 配置遥控或变更机型时先查对应机型实现；共轴 CH8 与旧参考固件方向相反。上板检查前断开动力，未解锁也可能有手动舵输出。

| 通道 | 用途 | 共轴口径 |
|---|---|---|
| CH5 | 解锁 | 有效中值超过 1500 才解锁 |
| CH6 | 推进允许 | 有效中值超过 1500；其他机型以各自实现为准 |
| CH7 | 飞行模式 | 按 `src/math_utils.h` 的 `getControlMode`，不要把共轴档位套到别的机型 |
| CH8 | 手动 TVC | 超过 1750 才进手动，低位自稳；断动力时核对 `vanes` 的状态与实际开关 |
| CH9 | 姿态或速率 | 小于 1500 为 ATTITUDE，否则 RATE |
| CH10 | 局部任务授权 | 仅实验宏 `BFS_LINKHUB_MISSION`。健康定点悬停中，低位保持至少 300 ms 后切高才授权，撤下或动杆即交还。先核实接收机通道映射，不能用缺省值代替授权 |

读到 999 先查通道是否配置/链路是否有效，不当作有效低位；`src/flight_control.cpp` 的 `rc_switch_invalid` 与机型联锁是正本。单涵道机型流程见 [CTL-008](../../../docs/05-控制与分配/CTL-008-单涵道四燃气舵机型移植-2026-11-05.md)。

## 立创 EDA Pro Bridge

本机已部署 EDA API Bridge（端口 49620），可实时查询原理图连接关系：

```bash
curl -X POST http://localhost:49620/execute -H "Content-Type: application/json" -d '{"code":"..."}'
```

详细技巧见项目记忆 `eda-bridge-analysis-skills`。
