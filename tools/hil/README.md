# HIL 硬件在环台架

在真实飞控板上跑真实固件，传感器数据由电脑模拟注入，执行器输出回读电脑形成闭环。

## 共轴单镜像与 LinkHub 监控

当前目标为 STM32H743、ICM-45686 共轴机。用 `pio run -e CoaxialVTVL_ICM45686_Unified` 编译。普通 `CoaxialVTVL_ICM45686` 保留为纯飞行回归构型。专用的旧 HIL 编译宏已退役。其他机型不能从运行中的飞行模式接收 HIL 注入。

| 启动模式 | 惯导、磁、气压、GNSS | 遥控来源 | 物理 PWM 与点火 |
|---|---|---|---|
| 正常飞行 | 机载 | Serial1 | 受原有联锁控制 |
| 自动 HIL | Serial8 | Serial8 脚本 | 软件禁用 |
| 真遥控 HIL | Serial8 | Serial1 实际接收机 | 软件禁用 |

**先拆除动力并断开舵机、点火负载。** 这是同一镜像中的软件隔离，外部失控、复位或程序错误仍有风险。断开负载后再执行下列步骤。

1. 在连接 USB 的电脑运行 LinkHub。源码环境先执行 `py -3.12 TandemVec_FCS/GCS/linkhub/build_pilot_plant.py`。进入「飞行数字孪生 → HIL 台架」，选择 CH343 和设备序列号，读取当前模式。可选的远端训练机在启动服务前用 `LINKHUB_PILOT_SSH` 指定已登记的 SSH 别名、`LINKHUB_PILOT_DIR` 指定英文绝对目录。远端需 Python 3.13、pyserial、同版 `pilot_bench.py`、`mission_bench.py` 和 `coaxial_plant.dll`。以本机为默认，闭环始终运行在 USB 所在电脑。
2. 飞控上锁、无失控保护、无录制和日志传输，有实体接收机时要求真实低油门和低档 CH5/6/8，保持至少 300 ms。失联保护填出的低值不作确认。选择下一次启动模式并由本机操作者确认复位。启动请求只用于一次受控软件复位，写入 RTC BKP8/9，启动立即清除并验回。BKP10 单独记录退出台架后需要真实低档确认。不要用一般 DBG、助手或另一条链路代替切换流程。
   - 无接收机且启动后未见实体帧时，已确认隔离的操作者可用 USB 专用 `runmode prepare isolated-auto` 申请短时票据，仅限正常飞行与自动 HIL 往返。执行前再次检查上锁、无保护、无传输及无实体帧。真遥控训练仍需要真实低档。退出自动台架后物理输出保持禁用，直至观察到新的有效实体低档。
   - 自动台架监控注入流的 0x07 可封装 16–64 字节的 v3 任务请求（命令 0–5），0x87 回送 55 字节 F7。仅自动台架已确认输出禁用时处理，真遥控台架不接受。`curve` 场景在定点、真实板端估计与低速稳定后才发虚拟 CH10 边沿，闭环测试三维过点并记录回执。该通道不会在正常飞行中生效。
3. 新启动身份回读通过后再开始仿真。自动模式默认静置，可选择起飞悬停降落、侧移或三维连续航线。真遥控模式先等待导航收敛、低档就绪，CH5 才可虚拟解锁。两种模式都保留真实板端电压电流。自动 HIL 拒用实体接收机控制，真遥控 HIL 拒收电脑给出的通道和 CRSF 透传。
4. 保持台架页打开，使用「遥测监控」「波形」「记录」打开同一服务的主工作台。姿态与位置取自飞控，`hil_truth_*` 取自六自由度模型，`hil_out1_pct` 至 `hil_out4_pct` 是虚拟输出，不能当作实测脉宽。`hil_rotor*` 和 `hil_roll_deg`、`hil_pitch_deg` 为模型实际响应。接收机无数据时不保持旧通道。原频 CSV 自动保存，手动 ULog 按飞控拍逐条存，手动 CSV 最快 50 Hz。监控中不占第二个串口，不向真实 UDP 设备发仿真数据。
5. 「结束并上锁」停止注入，复核模式、物理输出调用计数和上锁状态。停止后仍是台架模式，可重新注入。结束没有确认时保持物理隔离。回到正常飞行需重新选模式并复位，意外重启同样默认正常飞行。检查真实传感器、真实 RC 和输出联锁后再按飞行前流程操作。

### 监控协议

Serial8 的 `AA 55 86` 使用小端载荷，末尾 CRC16 覆盖类型、长度和载荷，按高字节在前发送。HIL 监控帧载荷为 248 字节，含帧头和 CRC 共 254 字节。200 Hz 时下行约 50.8 kB/s，占 4 Mbaud 8N1 单向容量约 12.7%。发送端先查剩余空间，不轮询等串口。该频率是控制拍的板端快照频率，不能据此推断每个传感器都在 200 Hz 采样。

| 载荷字节偏移 | 类型 | 内容 |
|---|---|---|
| 0–63 | `<II13fI` | 与 0x84 相同的板时、状态位、四通道输出、融合位置与姿态、GNSS 年龄、IMU 频率与缺样、上行丢弃 |
| 64–103 | `<16HBBHI` | 16 路原始通道、就绪门、协议与保护位、帧龄、帧计数。帧龄 65535 为未知 |
| 104–203 | `<25f` | 三轴比力、角速度 rad/s、磁场、气压高度、融合北东上速度、姿态与速度目标、三轴角加速度指令、油门百分比、实板电压电流 |
| 204–207 | `<f` | 整数有效位，位 0 至 5 分别代表实板电源、导航初始化、注入磁场、气压、自动遥控、IMU |
| 208–231 | `<6f` | 注入 GNSS 北东地速度、高度、定位类型、卫星数 |
| 232–247 | `<2d` | 纬度、经度，单位度 |

LinkHub 使用 `hil auto monitor` 或 `hil pilot monitor` 请求 0x86。协议兼容入口 `hil on` 仅用于自动台架旧 0x84 脚本，`hil pilot` 仅用于真遥控旧 0x85 脚本。两者都受已锁存的启动模式约束。下面的 0x81 链路说明和脚本用于历史记录与离线协议测试，不能用来切换当前真板模式。

### 可重复的离线验收

用 Git Bash 自仓库根构建真实双串口宿主程序。以下例子在 Windows 的新输出目录执行，测试不打开任何物理串口。浏览器测试依赖 Playwright 和本机 Edge。

```bash
BIN_DIR=../tmp/hil-check bash TandemVec_FCS/test_host/fw_sil/fullstack/build_and_run_main.sh --pilot-hil
py -3.12 TandemVec_FCS/GCS/linkhub/build_pilot_plant.py
py -3.12 tools/hil/check_unified_monitor.py tmp/hil-check/fs_pilot.exe tmp/linkhub-sil/coaxial_plant.dll --out tmp/hil-check/frames
py -3.12 TandemVec_FCS/GCS/linkhub/tests/check_hil_monitor.py tmp/hil-check/frames
```

## 与 SIL 的区别

| | SIL（已有） | HIL（本台架） |
|---|---|---|
| 固件算法跑在哪 | PC（`fw_sil_env_main.cpp`） | **真实板子** |
| 传感器 | 虚拟（同进程） | 虚拟（串口注入） |
| 执行器 | 虚拟（同进程） | 虚拟（串口回读） |
| 验证的是 | 算法逻辑 | 算法 + **真实调度抖动 + 串口栈 + 中断抢占** |

HIL 比 SIL 多验证一层真实硬件的时序行为。

## 链路

```
电脑（本目录）                              飞控板（真实固件）
  plant / 固定值                             handleImuTask
      │                                          │
      │  AA55/01 IMU（200Hz，30B）               │
      └────────── Serial8 4Mbaud ──────────────→ icm_accel_*/icm_gyro_*
                                                 │
                                              handleNavigationSystem
                                                 │ EKF
                                              flight_control
                                                 │
      ┌────────── Serial8 4Mbaud ───────────────┘
      │  AA55/81 状态（50Hz，46B）
  下行解析 → 执行器/姿态/高度
```

**IMU 按用途分开交付**。最新有效帧更新 `icm_accel_*` 和 `icm_gyro_*` 供 GNC 使用，同批全部有效样本写入 `acc_sum_*`、`gyro_sum_*` 与 `imu_sample_count` 供导航按实际周期取均值。Serial8 上行 0x01 没有子样时标，不伪造双子样增量。HIL 中 Navigation 与 GNC 的额外排空入口只丢弃硬件样本。停发测试见 `test_host/fw_sil/fullstack/fs_main_main.cpp`，物理 SPI 仍持续有数据时单停注入 180 ms 必须看到缺样，恢复后才清除。

## 为什么不用 DETA100 协议

原计划复用 Serial4 上的 DETA100，评估后否决：

1. **CRC16 表被截断**：`DETA100_module.h` 声明 `CRC16Table[256]`，源文件只填 128 项，C 语言其余自动补 0——不是标准 CCITT。
2. **三处字段与校验区重叠**：IMU 的 timestamp 读到 CRC16 字节；Geodetic 的 vAcc 与 CRC16 重叠；Status 的 filterStatus 与 CRC16 完全重叠。
3. **它是外部设备协议**：复用它等于把别人的缺陷继承进台架，且后续维护要兼顾对方兼容性。

自定义协议自带标准 CRC16-CCITT 全表，帧头 `0xAA 0x55` 与 DBG 的 ASCII 文本天然可区分，上下行对称。

## 协议

帧结构（上下行同构）：

```
AA 55 | 类型 | 长度 | 载荷 | CRC16(大端)
```

CRC16 覆盖「类型 + 长度 + 载荷」，不含两个帧头字节。

| 方向 | 类型 | 长度 | 载荷 |
|---|---|---|---|
| 上行（电脑→飞控） | `0x01` | 24 | gyro_x,y,z(rad/s) + accel_x,y,z(m/s²)，6×float32 LE |
| 上行（电脑→飞控） | `0x02` | 32 | 16 通道 PWM 微秒，16×uint16 LE |
| 上行（电脑→飞控） | `0x03` | 46 | GNSS：lat/lon(double) + alt + NED 速度×3 + 精度×3 + fix + 卫星数 |
| 下行（飞控→电脑） | `0x81` | 40 | 上摆角/下摆角/前电机%/尾电机%/差速/roll/pitch/yaw/高度/差速原始，10×float32 LE |

**同一串口上还转发两种官方帧**（HIL 模式，首字节可区分）：

| 首字节 | 帧 | 说明 |
|---|---|---|
| `0xAA 0x55` | HIL 自定义下行 | 上表 0x81 |
| `0xAA` 其他 | **S05 状态离线解析** | 98 B，18 个 float 后附原点经纬高三个 double。统一台架使用专属监控帧，实物 Serial5 隔离。 |
| `0xAB` | **AnoCom 帧（0xF1）** | 官方帧格式，0xF1 载荷 12B = 摆角/电机/差速/饱和 |

这样「读 0xF1 执行器帧」和「读 Serial5 下行」不需要第二条 USB 转串口——固件把两份原始帧转发到 Serial8，上位机按各自格式解析。带宽算过：IMU 6 + 遥控 1.9 + GNSS 0.5 + 0xF1 1 + Serial5 7.4 ≈ 16.8 KB/s，占 4M 的 4%。

**遥控帧为什么必需**：解锁判据是 `raw_rc_values[4]`（CH5）> 1500，不注入遥控飞控不会解锁，摆角与电机不会有控制响应，闭环形同虚设。通道索引语义见 `FailsafeLinkLossPlan.h`：`kChThrottle=2`、`kChArm=4`、`kChMode=6`。

**GNSS 为什么必需**：飞控的 EKF 靠 GNSS 观测收敛（`nav_ekf.MeasurementUpdateDetailed`）。不注入 GNSS 时只能走无 GNSS 退化路径（ZUPT + 重力 + 气压），位置估计精度与实飞差距大。注入方式是在导航任务里替换 `ubx.PopEpoch` 这一处取数点，下游的质量门限、降级融合、锚点重置全部原样保留——换的是数据来源，不是旁路判据。

经纬用 double 不用 float：`UbxEpoch` 里明确写了「降成 float32 会让 113° 附近经度约 0.75 m 一跳」。

**超时兜底（安全）**：HIL 注入会直接置 `isLinkUp = true`，但上位机崩溃/拔线/进程被杀时不会再有 RC 帧。固件因此加了 500 ms 超时（`hil_link::kRcTimeoutMs`）：超过就自动把 `isLinkUp` 拉回 `false`，后续由 `flight_control` 的既有 `isLinkUp` 门控走安全分支。没有这一条，台架上会出现「人走了、飞机还停在解锁状态」。

加速度含重力：静止时 `accel ≈ (0, 0, -9.80665)`。

## 文件

| 文件 | 作用 |
|---|---|
| `hil_proto.py` | 协议编解码（与固件 `hil_link.h` 严格对应），含自测 |
| `hil_runner.py` | 主循环：注入 + 回读 + plant 闭环 |
| `check_proto_parity.py` | **协议一致性验证**：编译固件真实头文件与 Python 对拍，不需要板子 |
| `proto_parity_check.cpp` | 上面那个验证用的固件侧取样程序 |
| `plant_dll.cpp` | 把固件 SIL 的 `SilBody6Dof` + `computeWrench` 编成 C ABI 动态库 |
| `build_plant_dll.py` | 编译上者的脚本，含悬停冒烟验证 |
| `sim_closedloop.py` | **离线闭环验证**：plant + 简化 PD 模拟飞控，上板前先排除接线错误 |
| `hil_link_test.cpp` | `hil_link.h` 纯逻辑宿主单测（超时/回绕/CRC/帧解析） |
| `check_hil_link.py` | 编译并跑上者 |
| `deta100.py` | DETA100 编解码，**未采用**，保留作对比参考 |

## 离线闭环验证（不需要板子、不需要固件）

```powershell
py -3.12 tools/hil/sim_closedloop.py --target 1.0 --seconds 20
```

用 fw_sil 同款 plant 配上简化 PD 当"飞控"，验证整条接线在数学上能闭环。

**这不是实机验证**：PD 不是固件控制律，只回答"plant + 协议 + 控制回路这套接线对不对"。实测 0.5 / 1 / 2 / 3 m 四档都是稳态误差 0.0%、摆角未超限。上板前跑一遍，能排除符号错误、单位错误、限幅错误这类接线问题。

**这里踩过一个典型坑**：`pos_d` 向下为正，转成"高度"要取负；循环里再取一次负就变成正反馈（油门大→高度更负→误差更大→油门更大），20 秒能冲到几千公里。判据里加了"稳态误差 < 5%"就是为了让这种正反馈当场暴露。

## 固件纯逻辑单测（不需要板子）

```powershell
py -3.12 tools/hil/check_hil_link.py
```

18 项，覆盖固件里最容易悄悄写错的部分：

- `rcTimedOut` 的边界（499 / 500 / 501 ms，严格大于才是超时）
- **millis 回绕**（49.7 天）：用无符号差值，回绕后仍正确
- CRC16 标准值 `0x31C3`
- 下行帧长 46、帧头、类型、长度、CRC 自洽
- `poll` 对坏帧（CRC 错）拒收、对帧头前垃圾字节能重同步

## 协议一致性验证（不需要板子）

改完固件或上位机协议后先跑这个，再上板：

```powershell
py -3.12 tools/hil/check_proto_parity.py
```

它编译 `hil_link.h`，将 CRC 用例和 IMU、遥控、GNSS、CRSF、气压等帧与 Python 实现逐字节比对。判据为 11 项一致且各帧长度正确。CRSF 用 CH3=1000、CH5=988 的非对称样本校验低位优先编码。`TandemVec_FCS/test_host/test_crsf_parse.cpp` 再用固件接收解析器验证通道解码、300 ms 超时边界及复链。

**这个脚本会自己揭穿两类假绿**：

- **陈旧字节码**：`hil_proto.py` 改动后若命中 `__pycache__` 里的旧 `.pyc`，import 出来的是旧实现。脚本设 `sys.dont_write_bytecode = True` 规避。
- **输出截断**：两边 hex 都被截断后可能恰好相等。脚本加帧长度断言，长度不对直接判 FAIL。

固件侧：`TandemVec_FCS/src/hil_link.h`（协议与状态机）、`sensor_imu.cpp`（注入）、`communication.cpp`（下行帧 + `hil` 命令）、`state_data.h/cpp`（`g_hil_mode`）。

## 旧版 0x81 工具用法

仅用于兼容旧格式的历史台架。当前版本从本文开头的 LinkHub 台架页操作。

```powershell
# 1. 查串口
py -3.12 -c "import serial.tools.list_ports as p; [print(x.device, x.description) for x in p.comports()]"

# 2. 开环：注入静止姿态，验证链路通
py -3.12 tools/hil/hil_runner.py --port COM10 --mode openloop --seconds 10

# 3. 闭环：接 fw_sil 同款 plant（需先编译 DLL）
py -3.12 tools/hil/build_plant_dll.py
py -3.12 tools/hil/hil_runner.py --port COM10 --mode closedloop --seconds 20 --arm --gnss
```

**`--arm` 很重要**：不加则 CH5 保持上锁，飞控不会进控制分支。加上后注入 CH5=1800，飞控按真实解锁判据走。

其它参数：`--throttle`（CH3 油门）、`--mode-ch`（CH7 模式）、`--rc-hz`（遥控注入频率，默认 50）、`--rc-proto custom|crsf`（默认 `custom` 直接注入通道值，`crsf` 经过真实接收解析器）、`--plant dll|simple`（默认 dll）、`--gnss`（注入 GNSS）、`--gnss-hz`（默认 10）、`--origin 纬度,经度,高度`（起飞点，默认长沙附近）。

**`--gnss` 从 plant 真值反算 LLA**：把 NED 位移按球近似换成经纬高（`R=6371 km`）。只在几十米量级内可信，跨公里或长时程要换 WGS84 正解——别拿球近似当导航精度基准。

**判据**：

- 开环：`HIL 模式: 已进入`，10 秒收到 ≥400 帧状态，CRC 错 0，姿态接近 0
- 闭环（`--arm`）：摆角/电机对扰动有响应，高度随 plant 变化；不加 `--arm` 则摆角/电机恒为零
- 统计里 `0xF1` 与 `Serial5` 帧数应分别约等于 50/s 与 100/s；为 0 说明固件没转发或没进 HIL 模式

## 手动控制台

飞控进入 HIL 前是正常 DBG 控制台。想手动切换：

```
hil on      # 进 HIL：Serial8 改收 AA55 帧、发 AA55/81 状态帧
hil off     # 回 DBG 文本控制台
```

**注意**：HIL 模式期间不要用 `hilmon` 等工具抢 Serial8。

## 已知限制

- **导航 GNSS 来源**：内置 GNSS 模式下，HIL 只向导航交付 Serial8 注入的历元。UART4 继续解析以保留接收诊断，期间不向导航队列入队。每帧注入仅供导航消费一次，超过 500 ms 无新帧按 GNSS 失联处理；退出后等真实接收机的新历元恢复。DETA100 直出路径仍按上电选择工作。
- **plant 默认用 fw_sil 同款**：`plant_dll.cpp` 直接编译固件的 `SilBody6Dof` 与 `computeWrench`，与 SIL 逐位同源；`--plant simple` 才用内置简化模型。5° 开环摆角在 1 秒内会把 0.7 kg / Ix=0.0021 的机体滚到 150° 以上，属真实物理响应，不是 plant 发散。
- **台架覆盖**：共轴 STM32H743 已在锁定状态下验证 Serial8 注入、真实 CRSF 解析、停发断链、复链和退出再进入。共轴六自由度硬件闭环已单独验证返航。早期专用台架已记录真实 Serial1 输入。统一镜像的台架复位、发射机显示及实飞仍待验证。见 [VER-014 台架记录](../../docs/07-验证与确认/VER-014-HIL硬件在环台架实机验证-2026-12-05.md)。

## 共轴任务 HIL 的独立 UART6 脚本

选择统一镜像的自动 HIL 并确认输出禁用。以下为独立脚本，不能与 LinkHub 自带的训练进程同时占用同一个 USB。任务试验只在隔离台架进行，实验结束后复核启动模式和上锁状态。

- 在仓库根用 `g++ -std=c++17 -O2 -static -shared -I TandemVec_FCS/include -I TandemVec_FCS/test_host/fw_sil tools/hil/coaxial_plant.cpp -o tmp/coaxial_plant.dll` 构建 Windows 动力学库。主机端需 Python 3.12 或更高和 pyserial。`py -3.12 -m unittest tools.tests.test_mission_bench` 检查模型、分片和结果判据。
- `tools/hil/mission_bench.py` 必须显式传入 `--plant`、`--port`、`--serial` 与新的 `--output` 文件，先静止注入。只有确认物理隔离且自动 HIL 已锁存才运行 `--closed`。调试口 Serial8 上行 IMU 1600 Hz（每批 2 帧）、GNSS 20 Hz、气压和遥控 50 Hz、磁场 100 Hz。新增 0x06 为机体 FRD 三轴磁场 3×f32 µT。0x84 下行 200 Hz，64 B 小端 `<II13fI` 依次为板时 µs、标志、限幅后虚拟 1–4 通道百分比、北东上位置、姿态、GNSS 年龄、IMU 频率与缺样时间、累计上行丢弃。按 [任务协议](../../TandemVec_FCS/docs/PROTOCOL-001-AnoCom官方通信协议.md) 从独立 UART6 端发航线，Serial8 不发飞行任务。
- 可用 `--yaw-deg 90` 令虚拟机头朝东，机体姿态仅经传感器体现。从零速起始，按实板反馈推算旋翼和舵机动态、六自由度和传感器。脚本打印 `READY_FOR_UART6` 后 16 s 内从 LinkHub 任务页进入并发送带结束返航的实验航线。`--noisy` 加入可复现的假设噪声、偏置和振动。`--fault` 与 `--fault-at` 以本次任务实际启动为基准，故障要在已进入返程后出现，心跳断流需由 UART6 端主动停止。`--seconds` 是整个试验时限。台架入口非飞行操作授权，不允许加载未知来源的 DLL。
- 用 `phase`、`rtl`、`reason` 和 `true_n_m/true_e_m` 核实返程与终态。末端真实位置误差按地面真值检查，不能用授权点代替。故障早于返程、无真实执行段、连续丢帧、注入丢弃或末态不符均保留记录并报错。退出必须确认重新锁定、HIL OFF、无注入卫星残留和物理传感器恢复。试验结束后恢复正常任务镜像并核对两个 Flash 分区。任何单项通过均不表示适航。

### 离线复核机身方向

让模型从非零航向开始，持续单方向平移，松杆后立即返航。原始台架 CSV 包含独立的模型真值。以下命令只读文件，可以在无飞控的主机上运行。

```powershell
py -3.12 tools/hil/mission_bench.py --replay-csv tmp/forward.csv --expect-body forward
```

`--expect-body` 取 `forward`、`right`、`backward` 或 `left`，按实际推杆方向指定，也可在闭环采集时使用。每对连续样本按模型真实航向的短弧中点投影，单独检验沿杆位移至少 0.5 m、净偏角不超过 15°，然后核对返航。该判据用于辨认方向，不代表跟踪精度。曲线、多方向组合、仅航点返航等场景省略此选项。离线复核仍需对照同次运行日志确认 CRC、上锁和 HIL 退出。
