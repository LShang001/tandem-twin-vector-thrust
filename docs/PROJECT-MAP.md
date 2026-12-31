# 项目总览：架构与文件树

> 本文由实际目录扫描生成（初版 2026-11-01，历史规模快照见 §11）。
> 用途：快速定位"东西在哪、哪些能改、哪些是生成物"。
> 维护：结构变动（新增顶层目录、改变构建产物流向）时同步更新本文。

## 0. 文件放在哪里

| 要找的内容 | 位置 | 保留方式 |
|---|---|---|
| 飞控、地面站、仿真 | [固件](../TandemVec_FCS/)、[LinkHub](../TandemVec_FCS/GCS/linkhub/)、[仿真](../simulations/) | Git 源码和对应测试 |
| 通用工具、研究、工程记录 | [工具导航](../tools/README.md)、[研究脚本](../scripts/)、[项目记忆](memory/) | 可复用脚本、判据和结论进 Git |
| 版本交付 | `output/项目-版本/`，桌面便携版沿用 `TandemVec_FCS/GCS/linkhub/desktop/release/` | 本地成品，保留版本名和校验和 |
| 固件原始备份、真实采集 | `output/backups/`、`output/records/` | 本地私有，保留原始字节、设备来源与校验和 |
| 每次运行的清单、输入和报告 | `output/runs/verify/`、`output/runs/experiment/`、`output/runs/rsi/` | 整个运行目录一起保留，按清单核验。旧的 `tmp/runs/` 仍可读 |
| 历史材料 | `output/archive/日期/` | 按主题压缩包、原路径清单和校验和。旧脚本仅供查阅，可能含失效路径 |
| 一次性工作 | `tmp/work/日期-主题/` | 任务完成时将唯一成果归入上面各区 |
| 可重建中间产物 | `tmp/build/`、`tmp/checks/`、`tmp/screens/`、`tmp/logs/`、`tmp/cache/` | 检查使用状态后按任务回收 |
| LinkHub 本机运行库 | `tmp/linkhub-sil/`、`tmp/linkhub-guidance/` | 源码运行、仿真和打包使用，保留现有接口 |

`output/` 与 `tmp/` 均不随 Git 同步。新工作区可运行 `py -3.12 tools/workspace.py --index` 生成本机产物入口。旧记录里出现的原路径可用 `--find` 按文件名查找。不要批量清空整个 `tmp/`。

### 旧名称对照

| 旧入口 | 现在的位置 |
|---|---|
| CAD设计 | [结构设计](../hardware/cad/README.md) |
| 零件打印 | `hardware/printing/`，本机 STL |
| 视频 | `assets/videos/`，本机试验原片 |
| blender-test | [场景渲染](../assets/blender-render/anim.py) |
| rc-curve.png | [遥控曲线](../assets/figures/rc-curve.png) |
| matlab/analysis | [频域裕度](../scripts/matlab/rate_loop_margins.m) |
| tmp 下的 lr_mc、lr_perf、lr_wide | `output/records/simulation/liquid-rocket/` 中的同名 CSV |

固件和 LinkHub 沿用原工程名，构建、部署和运行路径保持稳定。论文和滤波报告各有独立的编译入口，保留顶层目录。工程名称与分类名分开，新增的分类目录采用小写英文，多词用短横线连接。

## 1. 定位与成熟度

**UniGNC —— 机型无关的通用飞控平台**（2026-11-07 由「纵列双发矢量推力飞行器」更名；仓库目录名沿用旧名，两者指同一个项目）。
一套 GNC 内核 + 可插拔机型分配层，已实飞验证四类飞行器：纵列双发矢量推力（基型，2026-08 首飞）、
共轴双桨 VTVL、单涵道四燃气舵（2026-11-05）、VTVL 液体火箭。包含**飞控固件、地面站、仿真/分析工具、论文与验证文档**四块。

- 基型执行器语义（悬停构型）：前电机（拉力式）绕机体 z 轴摆动 → 滚转主控；尾电机（推进式）绕 y 轴摆动 → 俯仰主控；差速反扭 → 偏航主控。详见 [MOD-002](04-数学建模/MOD-002-坐标系与符号约定.md)。
- 固件域已过多机型实飞验证，进入调参优化阶段；`models/aircraft-model.json` 参数仍为 `MODEL-DEFAULT`/`ESTIMATED`。
- 规模见本文 §11（数字随开发漂移，以重采命令的输出为准）。
- 文档导航入口：[`docs/README.md`](README.md)；项目历史与当前状态：[GOV-005](00-项目治理/GOV-005-项目全景与历史.md)。

## 2. 架构总览

```mermaid
flowchart TB
  subgraph HW["硬件层"]
    MCU["STM32H743 飞控板<br/>ICM42688 或 ICM45686 / DPS310 / 磁力计<br/>TVC 舵机 / 电调 / MCP2515 / NAND / WS2812"]
    RC["CRSF/ELRS 遥控"]
    GCS["地面站（本地浏览器）"]
  end

  subgraph FW["固件 TandemVec_FCS"]
    MAIN["main.cpp<br/>setup/loop 任务注册"]
    SCHED["task_scheduler<br/>TIM8 6.4 kHz 分数 tick"]
    COMM["communication / mavlink_bridge<br/>AnoCom·CRSF·MAVLink·黑匣子·DBG"]
    SENS["sensor_imu / sensor_peripheral<br/>IMU·气压·光流·TVC 角度"]
    NAV["navigation_task<br/>15 状态 EKF + GNSS/光流/磁 + 延迟补偿"]
    CTRL["flight_control<br/>模式判定→姿态环→速率环→分配→mix"]
    STATE["state_data<br/>全局状态·PID 实例·遥测结构"]
  end

  subgraph SIM["仿真与分析"]
    SIL["test_host/fw_sil<br/>真实固件源码 + 6DOF plant + 真实 EKF"]
    UNIT["test_host/test_*.cpp<br/>宿主单元与闭环测试"]
    VSIM["simulations/<br/>py-web-lab·vector-thrust-lab·three_vehicle_mc·high-fidelity-analysis"]
  end

  subgraph DOC["文档与证据"]
    MAN["docs/00–09<br/>治理·方案·理论·建模·控制·验证·决策"]
    PAPER["TandemVec-Paper/（17 章 LaTeX）"]
    EKFR["TandemVec-EKF-Report/（导航报告线）"]
  end

  RC --> COMM
  GCS <--> COMM
  MCU <--> SENS
  SCHED --> COMM & SENS & NAV & CTRL
  SENS --> STATE
  COMM --> STATE
  NAV --> STATE
  STATE --> CTRL
  CTRL --> MCU
  SIL -.编译真实源码.-> CTRL
  UNIT -.纯头文件.-> CTRL
  VSIM -.参数来自.-> DOC
```

## 3. 顶层目录

| 目录 | 职责 | 性质 |
|---|---|---|
| `TandemVec_FCS/` | 飞控固件、地面站、宿主测试、固件侧文档 | 源码 |
| `docs/` | 项目文档、登记册与参考资料 | 文档 |
| `simulations/` | 网页实验站、py-web-lab、多机型跑批、高保真分析 | 源码与生成物 |
| `TandemVec-EKF-Report/` | 导航专题与证据 | 文档与证据 |
| `TandemVec-Paper/` | LaTeX 论文与插图 | 文档 |
| `models/` | 仿真参数正本与结构约束 | 配置 |
| `tools/` | 构建、参数同步、校验、ASCII 输出路径包装 | 工具 |
| `scripts/` | 自适应、辨识、配平、作图等脚本 | 研究脚本 |
| `scripts/matlab/` | MATLAB 分析 | 研究脚本 |
| `assets/figures/`、`assets/blender-render/` | 图像素材与渲染试验 | 素材与生成物 |
| [结构设计](../hardware/cad/README.md) | `hardware/cad/` 下的模型、外观核查与散列清单 | 模型与归档 |
| `assets/videos/`、`hardware/printing/` | 本机试验视频与 3D 打印模型 | 素材 |
| `blobs/`、`output/` | 附件、分析输出与截图 | 资产与生成物 |
| `tmp/` | 按任务隔离的临时文件与本机运行依赖 | 本地临时，不提交 |
| `.agents/`、`.claude/` | 项目技能与工具入口 | 配置 |
| `.git/`、`.dsh-ops/`、`.reasonix/`、`.zcode/`、`.playwright-cli/`、`.pytest_cache/` | 版本元数据与工具运行状态 | 不作为项目源码编辑 |

## 4. 固件 `TandemVec_FCS/`

```text
TandemVec_FCS/
├── platformio.ini              # 机型、IMU、协议、用途组合和板载自检
├── src/                        # 固件主源码
│   ├── main.cpp                # setup/loop、任务注册、上电 DETA100/UBX 探测、IWDG
│   ├── gnss_receiver.cpp/.h    # 内置 GNSS 的 UART4 装配、接收机配置与历元接入
│   ├── rc_receiver.cpp/.h      # Serial1 接收机、协议切换、通道、断复链与调试命令
│   ├── task_scheduler.cpp/.h   # TIM8 6.4 kHz 调度、分数 tick、[TASK]/[LOOP] 统计
│   ├── task_scheduler_interval.h
│   ├── communication.cpp/.h    # AnoCom、RC 输入、机载链路、黑匣子与 DBG 控制台
│   ├── elrs_telemetry.cpp/.h   # ELRS/CRSF 传感器回传任务与跳帧诊断
│   ├── mavlink_bridge.cpp/.h   # MAVLink 参数/命令/STATUSTEXT
│   ├── ano_params.cpp/.h       # 参数注册表与在线读写
│   ├── ano_vars.cpp/.h         # AnoVars 通用变量上报（0xF2/0xF3/NAMED_VALUE_FLOAT）
│   ├── can_bus.cpp/.h          # MCP2515 CAN（发动机/遥测）
│   ├── flight_control.cpp/.h   # 模式判定、姿态/速率环、控制分配、执行器 mix、故障监测、在线辨识
│   ├── navigation_task.cpp/.h  # 15 状态 EKF、GNSS/光流/磁、延迟补偿、健康门控、重锚
│   ├── sensor_imu.cpp/.h       # ICM42688、磁力计、IMU 健康、轴映射
│   ├── sensor_baro.cpp/.h      # DPS310 初始化、采集、相对高度参考与诊断
│   ├── sensor_imu_init.cpp/.h  # IMU/Mag 上电配置、标定加载及滤波状态初始化
│   ├── sensor_peripheral.cpp/.h# 光流、测距、TVC 角度采集
│   ├── state_data.cpp/.h       # 全局状态、PID 实例、gnc_tel 遥测结构；IMU 为 ImuDevice*
│   ├── imu_factory.cpp/.h      # 按 FCS_IMU_MODEL_* 宏装配 ICM42688P / ICM45686 后端
│   ├── ubx_config.cpp/.h       # UBX 接收机自动配置
│   ├── math_utils.h            # 数学工具、getControlMode、CRSF_to_US
│   ├── deta100_types.h         # DETA100 协议类型
│   └── icm45686_ins_fast_covariance_blocks.h  # EKF 协方差块展开加速（Icm45686 是移植前缀，非传感器驱动）
├── include/                    # 平台无关头文件（13 927 行，73 个）
│   ├── 控制与分配/             # TandemVecAllocator、TandemVec_ControlAllocation、TandemVec_Propulsion、
│   │                           # TandemVec_Config、TandemVec_ServoModel、ThrustAllocation、PowerAllocation、
│   │                           # CoaxialAllocator、CoaxialVtvControl、GenericControlAllocation、
│   │                           # AirframeModel、VehicleProfile、ActuatorOutputMap、ControlContracts
│   ├── 控制律/PID/辅助/        # PositionPID、IncrementalPID、ControlUnits、RcCurve、TandemVec_ADRC、
│   │                           # TandemVec_OnlineID、RateLeadPredictor、RateAccelFeedback、RatePhaseLead、
│   │                           # AdaptiveGainDamper、YawOscillationDetector、HeadingAidingGate
│   ├── 导航/EKF/               # ins_*.h（22 个：气圧/IMU 健康/振动/预置/延迟/PPS/一致性/增量选择/参数辨识/预对准…）、
│   │                           # ins_static_detector / ins_static_aid_profile / ins_gnss_dynamic_weight
│   │                           #   （导出 Icm45686* 前缀函数：静止检测、ZUPT 档位、GNSS 动态权重）、
│   │                           # mag_measurement_gate、mag_reference、HorizontalKF、VerticalKF、
│   │                           # VerticalKF_2State、ComplementaryFilter、NavAidLossDetector、
│   │                           # NavImuIncrementSelect、imu_range
│   ├── 安全/失效/              # FailsafeLinkLossPlan、ActuatorFaultMonitor、StatusLED、Ws2812AppStatus
│   ├── 数学/工具/              # Quat4f、QuaternionMath、MedianFilter、GeoDisplacement
│   ├── 传感器/协议/            # DETA100_module、AnoVars
│   └── 历史/                  # TVC_Control_Geometric、TVC_Control_3rdOrder_Poly（已弃用）
├── lib/                        # 第三方/本地库（1100+ 文件）
│   ├── UniGNC_Core            # 可独立安装的传感器处理、算法与协议组件
│   ├── MAVLink、eigen、navigation-main、ublox-main、units   # 协议/数学/导航
│   ├── ICM42688、DPS310-Pressure-Sensor、IST8310、QMC5883L、MagSensor、MagCal、
│   │   LQS48_Flow、MTF02P                                   # 传感器
│   ├── ImuAbstraction          # 型号无关接口 ImuDevice.h（ImuModel/ImuConfig/纯虚读取）
│   ├── ICM45686                # ★自有驱动库 v2.0.0（底层 + FlightAdapter + ImuDevice）
│   │                           #   2026-11-01 接入固件：-DFCS_IMU_MODEL_ICM45686 切换
│   ├── AnoComProtocol、CrsfSerial、crsf、crc8、arduino-CAN  # 通信
│   └── W25N01GV、WS2812Driver                               # 存储/灯效
├── test_host/                 # 宿主测试（37 063 行）
│   ├── run_all.sh              # 平台无关回归总入口（BIN_DIR 可覆盖）
│   ├── test_imu_nav_perf.cpp   # IMU×GNSS×场景 导航性能矩阵（真实 EKF，手册参数）
│   ├── plot_imu_nav_perf.py    # 上述矩阵热图/柱状/CDF/箱线/时序/轨迹
│   ├── test_*.cpp              # 83 个单元/闭环测试
│   ├── fw_algo/                # C ABI 测试（fw_algo / fw_ctrl / fw_gnc / fw_nav）
│   ├── fw_sil/                 # 真实固件源码 SIL
│   │   ├── fw_sil_main.cpp     # 定高/手动闭环（flight_control + state_data）
│   │   ├── fw_sil_env_main.cpp # 6DOF + IMU/GNSS/气压/风/地面 + 真实 EKF（--real-nav）
│   │   ├── fw_sil_failsafe_main.cpp / fw_sil_mode_main.cpp  # 断链/模式重入 SIL
│   │   ├── fw_sil_stubs.cpp    # 硬件替身（断链回调与固件共用 FailsafeLinkLossPlan.h）
│   │   ├── build_and_run*.sh、run_*.sh、run_failsafe_matrix.sh
│   │   └── sim-data/           # SIL 证据（coax-*、long-duration 等）
│   ├── stub/、reference/       # Arduino 桩、CCAEGT 参考库
│   └── bin/                    # 默认 BIN_DIR（产物，gitignore）
├── GCS/                        # 地面站（93 文件）
│   ├── server/                 # Python 后端：main.py、params.py、anocom.py、serial_link.py、blackbox.py…
│   ├── web/                    # 前端：index.html + src/*.mjs（dashboard/console/scope/params/blackbox/view3d）+ vendor/three
│   └── tests/
├── docs/                       # 固件侧文档（557 文件）
│   ├── COMM-001、GCS-001、C路径-参数集中与遥测结构化方案、barometric_altitude_optimization…
│   ├── ano_ref/、mavlink-ref/、memory/
│   └── 04-数学建模/代码理论核查/  # FW-CTRL / FW-INFRA / FW-NAV / FW-EKF 等台账 + 导航研究文档（总结/对准/延迟/协议/上板清单，索引见该目录 README §0）
├── tools/                      # 固件工具（38 文件）
│   ├── verify_*.py             # 轴映射/符号/分配/地板一致性等出厂校验
│   ├── plot_blackbox.py、audit_math.py、gen_mag_reference.py
│   ├── dps_profile_parser.js / dps_profile_runner.js
│   └── test_mavlink_bridge.py
├── test/                       # PlatformIO 单元测试入口
├── output/                     # 构建/分析输出（58 文件，产物）
├── sim-data/                   # 固件级仿真证据（coax-mc / liquid-mc / long-duration）
└── .pio/                       # PlatformIO 构建目录（1181 文件，产物，勿手改）
```

公共组件的实现位于 `lib/UniGNC_Core/src/UniGNC/`，固件 `include/` 中的同名兼容头转发到该实现。
跨项目接法、器件库依赖和后续迁移顺序见 [UniGNC Core](../TandemVec_FCS/lib/UniGNC_Core/README.md)。
例如 CRSF 净荷编码可直接包含 `<UniGNC/CrsfTelemetryPayload.h>`，由调用方选择传输层。

## 5. 文档 `docs/`

正文 61 篇（排除参考资料），编号即分层：

```text
docs/
├── 00-项目治理/ (4)      GOV-001 范围与术语 · GOV-002 信息与配置管理 · GOV-003 多Agent协作 · GOV-004 注释与理论对照
├── 01-方案设计/ (3)      CFG-000 概念构型基线 C0 · CFG-001 py-web-lab 统一架构 · CONOPS-001 运行概念
├── 02-需求与验证/ (1)    REQ-001 需求基线
├── 03-理论推导/ (3)      THY-001 姿态数学 · THY-002 推进物理 · THY-003 刚体动力学/控制分配
├── 04-数学建模/ (15)     MOD-001 六自由度模型 · MOD-002 坐标与符号 · MOD-003 配平与稳定性 ·
│                         MOD-004 代码理论对照 · MOD-005 共轴动力学 + 代码理论核查/
├── 05-控制与分配/ (6)    CTL-001 控制架构与 SAS · CTL-002 可控性与失效模式 · CTL-003 多机型与执行器抽象 ·
│                         CTL-004 固件仿真一体化 · CTL-005 无磁航向与运动 EKF · CTL-006 机型解耦契约
├── 06-推进与执行机构/ (1) PROP-001 推进与摆座模型
├── 07-验证与确认/ (6)    SAFE-001 安全计划 · VER-001 验证确认与可信度 · VER-002 三机型兼容性 ·
│                         VER-003 三机型 MC · VER-004/005 共轴原始固件对照（控制/导航）
├── 08-参考资料/ (8185)   README · 参考资料注册表 · **器件手册与驱动资产索引** · books/6333 · papers/1834 · notes/9 · index/4 · scripts/3
├── 09-决策记录/ (3)      DEC-001 仿真参数正本 · DEC-002 六项 P0 修复决策 · 模板
├── memory/ (3)           级联 LMI · 相位裕度 · PIO20/ArduinoCore3 迁移
├── reference/ (155)      外部参考摘录
└── registers/ (9)        templates/ · 假设与局限 · 危害与失效模式 · 参数数据手册 · 模型-代码追溯 ·
                          行为保持红线清单 · 踩坑记录-AGENTS · 需求注册表 · 验证覆盖矩阵
```

> 器件/驱动手册与已有核对报告的唯一入口：
> [`docs/08-参考资料/器件手册与驱动资产索引.md`](08-参考资料/器件手册与驱动资产索引.md)。
> 已入库 ICM-42688-P（DS-000347 v1.2）、ICM-45686（DS-000577）、DPS310（V1.1）、
> NEO-F10N（REF-175/176/177）；新 Agent 不得未查索引就重复上网下载。

## 6. 仿真

```text
simulations/
├── vector-thrust-lab/ (141)  交互式网页仿真站：index.html、src/、css/、docs/（生成物）、tests/、standalone.html
├── py-web-lab/ (109)         README、requirements.txt、server/、web/、tests/
├── three_vehicle_mc/ (256)   三机型蒙特卡洛、fast_mc、ML 代理/主动学习/失效聚类、对比脚本
└── high-fidelity-analysis/ (45)  高保真级联/MPC/估计器对比/配平分析
```

## 7. 报告线与论文

```text
TandemVec-Paper/          ch/01–17 章 tex（intro→propulsion→mapping→dynamics→allocation→stability→
                          control→discussion→INDI→simulation→quaternion→VTOL→LQR→cascade→ADRC→MPC）、
                          fig/、fig-mpc/、fig-sim/、output/、sim-data/
TandemVec-EKF-Report/     ch/、fig/、figs/153、sim/269、sim-data/1194、
                          EKF在线零偏估计可靠性-2026-10-23.md、无磁EKF收敛仿真-2026-10-25.md
```

## 8. 模型、工具与研究脚本

```text
models/          aircraft-model.json（仿真参数正本）· aircraft-model.schema.json · README
tools/           build-docs.py（docs→HTML 站）· build-standalone.py · check-code-comments.py ·
                 check-links.py · sync-params.py（模型→网页仿真参数）· with-ascii-bin.sh（ASCII 盘符包装器）·
                 shell-env.cmd · tvc-cli.cmd
scripts/         adaptive_full/mpc/nmpc · ident_phys/ident_probe · mpc_adv/mpc_proto ·
                 paper_fgm_fig/paper_mpc_figs · trim_solve · verify_att_target
scripts/matlab/ rate_loop_margins.m（速率环频域裕度）
```

## 9. 关键入口

```powershell
# 固件
pio run                                   # 从 TandemVec_FCS/ 编译默认环境（见 platformio.ini）
pio run -e CoaxialVTVL                   # 共轴机型
pio run -e test                           # 编译板载自检；不是宿主回归

# 以下宿主回归、SIL、文档生成从仓库根执行
bash TandemVec_FCS/test_host/run_all.sh

# 真实固件 SIL
bash TandemVec_FCS/test_host/fw_sil/build_and_run.sh          # 定高闭环
bash TandemVec_FCS/test_host/fw_sil/build_and_run_real.sh --real-nav --ekf
bash TandemVec_FCS/test_host/fw_sil/run_failsafe_matrix.sh    # 断链矩阵

# 地面站
cd TandemVec_FCS/GCS; py -3.12 app.py

# 文档站（从仓库根另起命令）
py -3.12 tools/build-docs.py
```

> 在中文路径下跑宿主 g++ 时，用 `bash tools/with-ascii-bin.sh -- <命令>` 包一层：
> MinGW 的 `ld` 不能写中文输出路径（`Invalid argument`）。

## 10. 生成物与"不要手改"

| 路径 | 说明 |
|---|---|
| `TandemVec_FCS/.pio/` | PlatformIO 构建产物 |
| `TandemVec_FCS/test_host/bin/` | 默认测试二进制 |
| `TandemVec_FCS/output/`、`simulations/*/output/` | 分析/渲染输出 |
| `simulations/vector-thrust-lab/docs/*.html`、`standalone.html` | 由 `tools/build-docs.py` / `build-standalone.py` 生成 |
| `docs/08-参考资料/{books,papers}/` | 外部资料（PDF），不是本项目源码 |
| `TandemVec-Paper/output/`、`tmp/` | 论文编译产物、临时目录 |
| `tmp/`（根） | 临时工作、检查输出与本机运行库，`.gitignore` 忽略 |

## 11. 规模统计与历史快照

> 数字会漂移。**维护方式：改结构后重跑下面这段命令，直接抄结果**，不要凭印象改。

```bash
git ls-files | wc -l                                   # Git 跟踪文件
git rev-list --count HEAD                              # 提交数
find TandemVec_FCS/src -name '*.cpp' -o -name '*.h' | xargs wc -l | tail -1
find TandemVec_FCS/include -name '*.h' | xargs wc -l | tail -1
find TandemVec_FCS/test_host -name '*.cpp' -o -name '*.h' | xargs wc -l | tail -1
ls TandemVec_FCS/test_host/test_*.cpp | wc -l          # 测试程序数
find docs -name '*.md' | wc -l                         # 文档篇数
```

| 指标 | 数值（2026-11-10） |
|---|---|
| Git 跟踪文件 | 4 803 |
| 提交数 | 1 302 |
| 固件源码（src） | 23 208 行 |
| 固件平台无关头（include） | 15 523 行 |
| 宿主测试（test_host） | 37 063 行 / 116 个测试程序 / `run_all.sh` 75 段回归 |
| SIL 跑批脚本 | 15（`test_host/fw_sil/*.sh`，判据见 VER-009） |
| 文档正文（docs 全域 md） | 192 篇 |
| 参考资料 | books 6 333 / papers 1 848 文件 |
| 仿真代码与数据 | 562 文件 / 698 MB |
| 报告线证据（TandemVec-EKF-Report） | 1 780 文件 / 503 MB |
| 仓库工作树总大小 | 约 3.3 GB（不含 `.git`） |

## 12 命名澄清：`icm45686` 前缀不是传感器驱动

实机有 **ICM-42688-P** 与 **ICM-45686** 两个版本，共用 `ImuDevice` 抽象，由构建宏 `FCS_IMU_MODEL_ICM45686` 选择。芯片出帧和 ISR 轮询分别看 [imu_odr_config.h](../TandemVec_FCS/src/imu_odr_config.h)；当前构建与测量口径见 [固件调试工具链](registers/固件调试工具链-2026-11-01.md#上板验收口径)。

`Icm45686*` 是 2026-07-29 移植提交 `62124e9` 保留下来的**参考实现前缀**（来自某份 ICM45686 参考工程/文献实现），落在导航/INS 辅助模块里，与上述两个传感器驱动库都不互相引用：

| 文件 | 内容 |
|---|---|
| `src/icm45686_ins_fast_covariance_blocks.h` | EKF 15 状态协方差块展开 `Icm45686FirstOrderCovarianceDeltaFromBlocks()` + 结构化过程噪声 `Icm45686StructuredContinuousQc()`；被 `lib/navigation-main/src/ekf_15_state.h:84` include |
| `include/ins_static_detector.h` | 静止检测迟滞状态机 `Icm45686StaticDetectorUpdate()` |
| `include/ins_static_aid_profile.h` | ZUPT 档位、残差自适应噪声、外参照门控 `Icm45686SelectStaticAidProfile()` 等 |
| `include/ins_gnss_dynamic_weight.h` | GNSS 量测噪声 floor/cap/pDOP 缩放 `Icm45686ComputeGnssStd()` |

结论：看到 `icm45686` 先按**导航/AHRS 模块**处理，不要当成 IMU 驱动去找寄存器配置。新增真实传感器驱动放 `lib/<型号>/`，并在 `src/sensor_imu.cpp` 接线，不要沿用该前缀。
