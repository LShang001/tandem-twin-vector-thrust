---
name: "serial-gnss-readonly-triage"
description: "在 Windows 上只读探测 USB 转串口连接的 GNSS 接收机（如 u-blox F9P）：正确枚举常被 Win32_SerialPort 漏掉的 USB 串口，多波特率被动监听取证，解读被裁剪的 NMEA 流，说明 UBX 只读轮询无应答时的归因边界与授权门槛，以及给用户的未知项汇报格式。"
---

## When to Use

- 需要通过主机串口只读确认 GNSS 接收机（u-blox F9P/M9N 等）当前配置，但不确定波特率、协议或线路是否支持 UBX 双向通信。
- 现场只有 USB 转串口适配器可用，尚未获授权写配置或不想改变设备状态。
- 接收机只输出 NMEA，需要判断是输出集合被裁剪、端口未启用 UBX 输入，还是模块 RX 未接通。

## Prerequisites

- Windows 主机，Python 3 与 pyserial（转写中用 `py -3.12` 运行临时只读脚本，旧现场脚本可用 `py -3.12 tools/workspace.py --find ubx_probe.py` 或 `--find ubx_ro.py` 查找归档）。
- 只做被动监听与标准只读查询（如 `UBX-MON-VER`、`UBX-MON-HW`）；任何 `CFG-*` 写入或打开 UBX 输入协议的命令，必须先取得用户明确授权。
- 记录实际串口号、适配器型号与 PnP InstanceId。

## Procedure

1. 完整枚举真实串口，不要只信 `Win32_SerialPort`。
   - 同时看 `[System.IO.Ports.SerialPort]::GetPortNames()` 与 PnP/WMI 设备列表（含 VID/PID 与 InstanceId）。
   - 转写实证：`Get-CimInstance Win32_SerialPort` 只列出蓝牙虚拟串口 COM3/4/5/7，漏掉了实际可用的 `USB-Enhanced-SERIAL CH343 (COM8)`（`VID_1A86&PID_55D3`）；PnP 列表才显示 COM8。u-blox 原生 USB 的 VID 是 `1546`，可据此判断是否存在原生 USB 口。
   - 明确排除蓝牙虚拟串口，不向其发任何帧。
2. 多波特率被动监听定链路。
   - 依次短时打开各候选波特率（如 38400、57600、115200）只读，分别统计 UBX 帧数、NMEA 语句种类与条数。
   - 转写实证：38400/57600 帧数为 0；115200 在 4 秒窗口内只收到 NMEA，`$GNRMC`/`$GNGGA`/`$GNGST` 各 40 条（10 Hz），无任何 UBX 帧。
3. 解读 NMEA 流，区分状态与配置。
   - 只出现少数几种语句说明输出消息集合被裁剪过，不能当成出厂默认流。
   - GGA 质量 0、卫星数 00、HDOP 99.99、RMC 为 V、无经纬度，只表示当前没有有效定位（室内无信号或天线未就绪），不是配置错误。
   - NMEA 时间字段可用于核对接收机时钟与本地时区。
4. 发标准只读 UBX 轮询并限时等应答。
   - 发送 `UBX-MON-VER`、`UBX-MON-HW` 等只读查询，记录是否收到轮询应答或 ACK/NAK。
   - 解析计数为 0 时，先在原始字节里找 `B5 62` 和对应的 class/id，排除解析器丢帧。帧总长为 `8 + payload长度`，CK_A/B 只覆盖 `frame[2:6+长度]`。用 `B5 62 0A 04 00 00 0E 34`、相邻两帧、坏校验验证解码。`05 00` 是 NAK，`05 01` 是 ACK。早期 COM8 “无响应”记录已确认是解码错误。
   - 若收到有效回复，在当前链路发送只读 `CFG-VALGET`。支持全组通配的 F9P 以版本 0、键 `0x0FFFFFFF` 按 RAM/BBR/Flash/Default（0/1/2/7）分别读取，每页最多 64 键，按返回键数累计 position，少于 64 键结束。核对响应版本、层号、位置及重复键，独立读回 UART1/2 速率。区分周期输出与轮询响应。
5. 按证据给结论与下一步。
   - 无应答的常见可能：该 UART 端口输入协议未启用 UBX；适配器到模块只接通了模块 TX→适配器 RX 这一方向；UBX 输入留给原生 USB 等其他端口。
   - 首选下一步：接模块原生 USB 口（u-blox USB-C/USB），该口默认能收 UBX，再做全量只读回读。
   - 若要经当前串口发配置命令尝试打开 UBX 输入，必须先取得明确授权，并说明在无应答前提下可能因 RX 未接通而失败。
   - 在收到应答前，将未证实的固件版本、端口协议、配置速率、星座、动态模型、RTK/基站配置标为「尚未读到」。
6. 收尾汇报用表格列清：串口与波特率、只读观察到的协议/语句/频率、UBX 轮询结果、定位状态、未读到的配置项及原因、下一步选项。

## Pitfalls

- `Get-CimInstance Win32_SerialPort` 会漏掉 USB CDC/厂商驱动串口；转写里它只显示蓝牙 COM，必须用 PnP 列表与 InstanceId 复核。
- 只测一个波特率会误判「没有数据」；转写中只有 115200 能收到输出。
- 把 GGA 质量 0、无经纬度当成模块或配置故障是误判，那只是当前无定位。
- NMEA 只有三条语句不代表默认配置，反而说明输出集合被裁剪。
- UBX 轮询无应答不是「模块坏了」，也不能在未授权时写 `CFG-*` 或声称已经打开输入协议。
- 验收与观测看窗口增量与分类计数，不要只报累计值掩盖变化。
- 若目标其实是飞控透传/转发出来的 GNSS 口而非模块原生口，先读 `embedded-uart-stream-integrity`，PC 侧探测不能替代或绕过固件统一入口（如 `ubxGnssSerialBegin()`）。

## Verification

- 报告中每个数字都能对应本次实测窗口：串口型号与端口、各波特率帧计数、NMEA 语句分类计数与频率、UBX 轮询应答计数、PnP 设备 VID/PID。
- 最终答复显式区分「已确认」与「未读到/待授权」；未读到配置项逐项列为未知。
- 当前串口收到匹配且校验通过的查询回复即可作为回读证据。COM8 曾在 115200 下只周期输出 NMEA，轮询却能正常读出 MON-VER 和 CFG-VALGET。无需为此切换到 USB 或写入配置。
