# AGENTS.md — UniGNC 通用飞控平台

## 核心价值观：第一性原理

第一性原理是我们的核心价值观，请以它为准来思考。你不能总是假设我很清楚自己想要什么、该怎么得到。请保持审慎，从原始需求和问题出发——如果动机或目标不清晰，停下来和我讨论，不要替我补全假设；如果目标清晰、但路径不是最短的那条，直接告诉我，并给出更好的办法。

## 入口与范围

- 先读 [项目 README](README.md) 了解定位，再从 [文档总索引](docs/README.md) 按任务查正本。交接或判断结果是否仍有效时读 [GOV-005](docs/00-项目治理/GOV-005-项目全景与历史.md)；找文件、辨认生成物时读 [项目地图](docs/PROJECT-MAP.md)。本规则全仓适用；涉及固件时再读 [固件规则](TandemVec_FCS/AGENTS.md)。
- 编辑任何模块前，按关键词查本页沉淀索引和 [踩坑记录](docs/registers/踩坑记录-AGENTS.md)，命中触发条件就先读。查理论或器件先查 [本地参考资料](docs/08-参考资料/) 与 [器件资产索引](docs/08-参考资料/器件手册与驱动资产索引.md)，网络只补缺。
- 任何轴名、轴变换或执行器符号先对照 [MOD-002 §0](docs/04-数学建模/MOD-002-坐标系与符号约定.md) 和 [FrameConventions.h](TandemVec_FCS/include/FrameConventions.h)。纵列双发悬停语义：上摆主控滚转，下摆主控俯仰，差速主控偏航；不要把模型系的轴名直接套进固件。

## 命令

以下在仓库根执行。日常按改动面选最小验证集合；完整清单和分档见 [VER-009](docs/07-验证与确认/VER-009-SIL验收脚本判据表-2026-11-07.md)。

```powershell
py -3.12 tools/verify-all.py
node --test "simulations/vector-thrust-lab/tests/*.test.mjs"
py -3.12 tools/sync-params.py --check
py -3.12 tools/build-docs.py --check
py -3.12 tools/check-links.py
py -3.12 tools/check-doc-stats.py     # 文档事实：统计数字 + 源码常量 + env 引用 + 过时表述
py -3.12 tools/check-code-comments.py --check
py -3.12 tools/check-cppcheck.py      # 仅改固件源码时跑，约 35 s，只查 TandemVec_FCS/src
```

- 改代码先跑快档；行为可能变化（包括共享默认值、控制分配、估计）再跑 `--include-host`。改 SIL 公共代码必须跑 `--include-sil`，覆盖全部三套跑批机型。仅文档改动至少跑 `git diff --check` 和受影响的文档守卫。
- 改仿真参数后运行 `py -3.12 tools/sync-params.py`；站点 Markdown 改动后运行 `py -3.12 tools/build-docs.py` 同步产物。仿真、论文、地面站与固件直调的专用入口见 [项目地图](docs/PROJECT-MAP.md)，硬件操作另见 [固件规则](TandemVec_FCS/AGENTS.md)。

项目级自动改进使用 [RSI 实验工具](tools/rsi_lab/README.md)。按目标冻结测量、回归和留出用例，在独立 Git 副本内迭代，分开报告实验是否完成与补丁是否胜出。

## 修改边界

- 仿真参数的正本是 [aircraft-model.json](models/aircraft-model.json)，文档引用其中的参数值时明确标注来源；固件控制参数以 [FlightCtrlParams.h](TandemVec_FCS/include/FlightCtrlParams.h) 为准。未经标定的仿真参数不外推实机。
- 不手改 `standalone.html`、`parameters.mjs` 或 `simulations/vector-thrust-lab/docs/*.html`；分别用 `build-standalone.py`、`sync-params.py` 和 `build-docs.py` 生成。源文件、生成物、参考快照的归属见 [项目地图](docs/PROJECT-MAP.md)。
- 接新机型只补机型层，不改共享控制和导航。改仿真先查对应 [计算层](simulations/vector-thrust-lab/src/core/)；需要固件控制或导航算法时走 [固件直调接口](TandemVec_FCS/test_host/fw_algo/)，`CORE_SOURCES` 是直调构建清单，不在 `sim/` 复刻算法。仿真积分统一 RK4。
- 新写或修改公式性代码前读 [GOV-004](docs/00-项目治理/GOV-004-代码注释与理论对照规范.md)，同步中文注释、`@formula`、`@ref` 和新文件 L0 头。改导航宏、模块、测试时同步 [宏状态表](docs/04-数学建模/代码理论核查/上板标定与验证清单-2026-11-01.md) 与 [核查索引](docs/04-数学建模/代码理论核查/README.md) 中受影响的条目。
- 估计、导航或控制算法先用理想传感器、WGS-84 正常重力和解析/高精度真值验证正确性，再加入真实噪声、振动、延迟和失锁评估工程效果。架构迁移按相同条件下与实飞旧基线的**响应一致性**验收，不以参数相同判通过。
- 临时文件只写仓库 `tmp/`。单次工作放 `tmp/work/日期-主题/`，可用 `py -3.12 tools/workspace.py --new 主题英文名` 创建。编译和截图分别放 `tmp/build/`、`tmp/screens/`。可复用脚本进 `tools/`，实板备份、原始采集和验证证据分别放 `output/backups/`、`output/records/`、`output/runs/`，不能只留在临时目录。目录约定见 [项目地图](docs/PROJECT-MAP.md)。Windows ASCII 盘符仅在编译工具确实需要时临时映射，使用后立即撤销。用户未要求时不碰硬件、第三方快照或无关修改。

## 行为红线

改行为前逐项读 [行为保持红线清单](docs/registers/行为保持红线清单.md)：时步、积分与保范、差速公式、角度符号、力臂、限幅和地面判定均受控。批准改动后重采 `simulations/vector-thrust-lab/tests/fixtures/regression-baseline.json`，同步文档并在提交里说明原因。仿真概念包线与固件实机包线不能互换。固件安全规则见 [固件指令](TandemVec_FCS/AGENTS.md)。

## ★ 动手前必查的沉淀

按触发条件点读，不把历史记录当当前配置。总索引门禁由 `tools/check-memory-index.py` 执行。

| 文件 | 何时读 |
|---|---|
| [`2026-12-31-假原点重捕与地面车时标对照.md`](docs/memory/2026-12-31-假原点重捕与地面车时标对照.md) | 假原点、弱定位恢复、气压拒绝或地面车时标对照 |
| [`2026-12-31-LinkHub双协议与融合高度异常.md`](docs/memory/2026-12-31-LinkHub双协议与融合高度异常.md) | UART8 双协议、地面站会话、上锁时高度漂移或回滚核查 |
| [`2026-12-31-机载双总线接线与验收.md`](docs/memory/2026-12-31-机载双总线接线与验收.md) | 共轴磁力计 IIC1、电流计和气压计 IIC2、时钟与扫描身份 |
| [`2026-12-31-磁标定方向与双存储校验.md`](docs/memory/2026-12-31-磁标定方向与双存储校验.md) | 改磁校准、软铁矩阵方向、三轴引导、MC2 或标定读写 |
| [`2026-12-30-气压掉线假绿与假原点高度门控.md`](docs/memory/2026-12-30-气压掉线假绿与假原点高度门控.md) | 查气压/融合高度为 0、LinkHub 高度显示、DPS310 初始化/非阻塞恢复、气压新鲜度门控或遥测 `alt_sta` 位定义 |
| [`2026-12-30-共轴电调行程与输出验收.md`](docs/memory/2026-12-30-共轴电调行程与输出验收.md) | 改共轴电调行程、OUT3/4、PWM 原始值、行程持久化或差速换算 |
| [`2026-12-30-串口8遥测与黑匣子导出验收.md`](docs/memory/2026-12-30-串口8遥测与黑匣子导出验收.md) | 改串口 8（Serial8/USB 调试口）遥测下行、`usbtele`、LinkHub 直连 USB 调参/下载日志或 `flash export` 导出校验重试 |
| [`2026-12-30-S05制导握手与GNSS杆臂校验.md`](docs/memory/2026-12-30-S05制导握手与GNSS杆臂校验.md) | 改香橙派 UART5 制导、S05 双帧、RTK 配对、杆臂延迟补偿、CH6/CH10 互斥或移动平台标定 |
| [`2026-12-30-共轴单镜像与台架遥测验收.md`](docs/memory/2026-12-30-共轴单镜像与台架遥测验收.md) | 修改共轴启动模式、真遥控台架、监控帧、ELRS 回传、摆座方向或 FIFO 诊断 |
| [`2026-12-30-验证临时文件与旧版归档.md`](docs/memory/2026-12-30-验证临时文件与旧版归档.md) | 清理 tmp、验收目录或旧版便携包，调整总验证的临时目录 |
| [`2026-12-29-机身摇杆与自动返航HIL验收.md`](docs/memory/2026-12-29-机身摇杆与自动返航HIL验收.md) | 修改手动平移方向、v3 控制、起飞点、自动返航、折返净空或共轴任务 HIL |
| [`2026-12-29-LinkHub局部任务与遥测录放验收.md`](docs/memory/2026-12-29-LinkHub局部任务与遥测录放验收.md) | 改任务飞行、CH10 授权、静态绕行、F6/F7、遥测录放或波形延迟测量 |
| [`2026-12-29-天枢智能助手与参数链路真板验收.md`](docs/memory/2026-12-29-天枢智能助手与参数链路真板验收.md) | 改天枢智能助手、参数读写、纯 USB 调试口、DBG 会话切换、UART6/USB 跨口 DBG 假死或 DBG 白名单 |
| [`2026-12-27-同一内核节奏运镜与实拍配准.md`](docs/memory/2026-12-27-同一内核节奏运镜与实拍配准.md) | 制作 UniGNC 宣传片，复用《同一内核》的节奏、运镜、实拍配准和机械拟音 |
| [`2026-12-16-技术短片混剪与音画验收.md`](docs/memory/2026-12-16-技术短片混剪与音画验收.md) | 制作或续剪技术短片，混用实拍、三维、数据、公式或检查节拍与卡帧 |
| [`2026-12-28-板载日志与实时性台架验收.md`](docs/memory/2026-12-28-板载日志与实时性台架验收.md) | 改板载飞行记录、SPI3 DMA、循环回收、断电恢复或对照测试控制时序 |
| [`2026-12-11-LinkHub侧栏闪烁与交互验收.md`](docs/memory/2026-12-11-LinkHub侧栏闪烁与交互验收.md) | LinkHub 侧栏悬停闪烁、点击丢失，或改模块状态同步、全屏、侧栏拖宽 |
| [`2026-12-11-LinkHub波形与布局验收.md`](docs/memory/2026-12-11-LinkHub波形与布局验收.md) | LinkHub 波形滚动变形、刻度碰撞、工作台网格、自动布局、锁定或姿态触控 |
| [`2026-12-11-LinkHub双协议测试与配置隔离.md`](docs/memory/2026-12-11-LinkHub双协议测试与配置隔离.md) | LinkHub 输入协议、原帧转发、配置保存或 HTTP 契约测试 |
| [`2026-12-11-HIL导航GNSS来源隔离.md`](docs/memory/2026-12-11-HIL导航GNSS来源隔离.md) | 改 HIL GNSS 停发、历元消费、时标或退出后的真实接收恢复 |
| [`2026-11-29-清理误删固件文档正本目录.md`](docs/memory/2026-11-29-清理误删固件文档正本目录.md) | 准备删除 `TandemVec_FCS/docs/` 或任何 `docs/` 子树；看到多出来的 `figures/` 想「清理」；误删后用 `git restore` 恢复仍残留大量 `M`；`tools/plot_*.py` 的路径根算错 |
| [`2026-11-29-SIL与直调库重复符号回归.md`](docs/memory/2026-11-29-SIL与直调库重复符号回归.md) | SIL/直调库链接报 `multiple definition`（`g_ins_hf_vibration`/`setNavigationOriginFromLlaRad`）；在 `fw_sil_stubs.cpp` 加/改全链路桩；`--trace-ctrl` 没产出 trace |
| [`2026-12-03-GUIDED垂直加速度补偿与推力增益估计.md`](docs/memory/2026-12-03-GUIDED垂直加速度补偿与推力增益估计.md) | GUIDED 掉高或垂直跟踪有稳态偏差；改 `BFS_GUIDED_THRUST_ADAPT`/`ACCEL_TRIM`/`THRUST_KF`；设计垂直加速度或推力增益估计器；用 SIL 评估自适应补偿 |
| [`2026-12-03-三轴运动加速度观测器与SIL振动建模.md`](docs/memory/2026-12-03-三轴运动加速度观测器与SIL振动建模.md) | 给上位机提供运动加速度观测；改 `accel_observer.h` 或 `navigation_task.cpp` 观测器更新点；加速度估计滞后或起飞段偏差大；在 SIL 里注入振动/噪声做评估；怀疑 k̂ 被振动带偏 |
| [`2026-12-05-固件全量通读与缺陷清单.md`](docs/memory/2026-12-05-固件全量通读与缺陷清单.md) | 动任何固件模块前想快速了解全貌；排查"看起来正常但行为不对"的现象；准备修解锁门/外部加速度门控/flash export/气压融合/备份姿态 dt 前先读对应条目；新增提交评审是否踩到既有坑 |
| [`2026-11-26-状态灯实际模式与台架验收.md`](docs/memory/2026-11-26-状态灯实际模式与台架验收.md) | 改 WS2812/RGB 状态灯配色或优先级；增减告警源；调 `ws*` 调试命令；给状态灯做上板验收 |
| [`2026-11-25-ELRS-MAVLink模式RC接入.md`](docs/memory/2026-11-25-ELRS-MAVLink模式RC接入.md) | 接 ELRS 的 MAVLink RC；串口有字节但 CRSF/MAVLink 都解不出帧；切 RC 输入协议 |
| [`2026-11-24-EKF惰性表达式悬垂与全链路SIL口径.md`](docs/memory/2026-11-24-EKF惰性表达式悬垂与全链路SIL口径.md) | 写返回 Eigen 表达式的 lambda；排查 SIL 时好时坏、定高读数 10.52 m 或退出码 134；用 SIL 推断实飞协方差行为；用 WSL 跑 SIL |
| [`2026-11-12-IMU-ISR轮询频率选档.md`](docs/memory/2026-11-12-IMU-ISR轮询频率选档.md) | 改 ODR／ISR、增构建环境或排查环境编译失败 |
| [`2026-11-11-GNSS串口逐字节中断丢帧.md`](docs/memory/2026-11-11-GNSS串口逐字节中断丢帧.md) | 丢历元、校验失败、定位跳变或串口重配 |
| [`2026-11-11-IMU延迟根因-FIFO速率失配.md`](docs/memory/2026-11-11-IMU延迟根因-FIFO速率失配.md) | 改 IMU 取数或排空、延迟不断增长 |
| [`2026-11-10-openocd烧录Tcl路径转义.md`](docs/memory/2026-11-10-openocd烧录Tcl路径转义.md) | 跨机烧录、Tcl 路径或 PowerShell 多层传参 |
| [`2026-11-10-GCS仪表盘重做.md`](docs/memory/2026-11-10-GCS仪表盘重做.md) | 改仪表读数、布局、Canvas 或协议字段显示 |
| [`2026-11-10-GCS平板可点性验收.md`](docs/memory/2026-11-10-GCS平板可点性验收.md) | 改触控布局、控件尺寸或做平板验收 |
| [`2026-11-08-共轴roll-pitch不对称排查.md`](docs/memory/2026-11-08-共轴roll-pitch不对称排查.md) | 查共轴姿态不对称或准备动增益 |
| [`2026-11-05-单涵道四燃气舵首飞.md`](docs/memory/2026-11-05-单涵道四燃气舵首飞.md) | 查实飞证据、改该机型或上位机链路 |
| [`2026-11-09-ICM45686换型适配.md`](docs/memory/2026-11-09-ICM45686换型适配.md) | IMU 换型、改驱动或查数据链路和滤波异常 |
| [`2026-11-06-数传接入与遥测帧率排查.md`](docs/memory/2026-11-06-数传接入与遥测帧率排查.md) | 接数传、遥测频率异常或下行丢帧 |
| [`2026-11-04-IMU-2kHz攻关.md`](docs/memory/2026-11-04-IMU-2kHz攻关.md) | 测采样率、丢帧和时序，核对已排除路线 |
| [`2026-11-03-导航调度通信基线.md`](docs/memory/2026-11-03-导航调度通信基线.md) | 改 GNSS、调度或判断 EKF 状态 |
| [`2026-11-01-固件模块与SIL进展.md`](docs/memory/2026-11-01-固件模块与SIL进展.md) | 改 SIL、导航或 EKF 链接与验证 |
| [`2026-10-24-PIO20升级-ArduinoCore3迁移.md`](docs/memory/2026-10-24-PIO20升级-ArduinoCore3迁移.md) | 动构建工具链或框架 |
| [`2026-08-11-D1-级联架构LMI鲁棒界证明.md`](docs/memory/2026-08-11-D1-级联架构LMI鲁棒界证明.md) | 审控制架构论证或写论文对应章节 |
| [`2026-08-11-相位裕度与量纲分析.md`](docs/memory/2026-08-11-相位裕度与量纲分析.md) | 改控制增益或审量纲 |

## 多会话并发与变更联动规范

- revo 是唯一开发、编译和提交机；其他节点只读或在明确授权下接收产物。改动前获取 `origin/main`、看 `git status --short` 并逐个检查领先提交；不覆盖其他会话工作，不用 `reset --hard` 或 `push --force`。跨机同步按 [GOV-003 §6](docs/00-项目治理/GOV-003-多Agent协作规范.md)，先核对对端真实 HEAD 和未提交内容，再按快进流程同步并验回 HEAD。
- 同步前 `git diff --check`，仅提交任务涉及的路径；在 `main` 分段中文提交，尾注 `Co-Authored-By: Claude Fable 5 <noreply@anthropic.com>`，完成后快进推送。GitHub 代理见 [GOV-003](docs/00-项目治理/GOV-003-多Agent协作规范.md) 与本机网络配置；已知 revo 本地代理为 `http://127.0.0.1:7897`。
- **联动清单**：改固件默认值，同步参数定义、静态断言和宿主默认值断言；改源码常量（波特率、分片粒度、参数数量）或删改 env，同时在 `tools/check-doc-stats.py` 的 FACTS/RETIRED 里登记，让文档漂移由守卫抓；改参数注册数量/顺序，同步 `ANO_PARAMS_COUNT`、GCS 表和 ID 断言、文档；改协议帧，同步固件/GCS/对端解析，并按实测抓帧验证。改默认值或参数数量必须跑完整宿主回归。

## 约定与知识沉淀协议

- 文档以 Markdown 为正本，编号 `域前缀-三位序号-标题.md`，章节引用写 `见 CTL-001 §3`。已核实的过时内容就地改对；不要留容易被当成当前规则的错误对照。
- PDF 正式阅读或入库先用 MinerU：电子版用 `standard`，扫描件与低质量 PDF 用 `advanced`。保存转换来源、档位和 manifest。仿真结果保留时序、轨迹、分布、CDF、散点/热图等适用视角，出结论前逐张目视核对；TikZ 源码放论文 `fig/`，公式与实现核对符号。
- **P1**：「记住/记下来/沉淀」或确证踩坑时，在 `docs/memory/` 写 3–5 个要点，首屏标「触发条件」，登记在本页索引并运行 `py -3.12 tools/check-memory-index.py`。
- **P2**：收到纠正后更新 [踩坑正本](docs/registers/踩坑记录-AGENTS.md) 或对应专题；**P3**：发现非显然约定先查重，稳定全仓规则才放本页。
- **P4**：同一流程被指导三次，提议封装技能；创建或改技能走 `skill-creator-plus`，项目技能统一放 `.agents/skills/`。**P5**：完工反思；没有值得沉淀的事实就不写。

## 记忆下沉归档（自动迁移）

- SIL 跑批与覆盖判据（2026-11-19 自记忆下沉）：`bash test_host/fw_sil/run_all_airframes.sh` 一键跑纵列/共轴/单涵道并逐项判据——纵列姿态 10.00m 阶跃 + roll 峰值 5.86°、共轴 24 cases 0 failed、单涵道 10.00m + 5.86°；纵列 run_acceptance.sh（真实固件+EKF、3 seeds 定高闭环、约 81s）已并入第 1/3 阶段。液体火箭无固件 env（fw_sil_env_main 零引用，用 LiquidRocketModel.h + 简化 6DOF plant），走宿主回归 run_all.sh 的 test_liquid_rocket_sil，故「三机型 SIL」准确说法须同时 --include-sil --include-host。**覆盖判据＝跑批最终汇总里有该项输出**，脚本存在且单独跑绿不等于已覆盖。**纵列手动模式油门直通不控高**：alt=-458m 是设计行为不是发散，判据只判姿态峰值+解锁，不加高度/发散断言。防重复造轮子：纵列已有 test_roundtrip（20% 容限）、共轴已有独立 dynamics 与控制测试。
- 推进层三端同构守卫（2026-11-19 自记忆下沉）：`tools/check-propulsion-parity.py`（仿真 control-allocation.mjs vs 固件 computeWrench，9 组工况×6 分量＝54 项对拍，退出码即结论）：容差用「绝对+相对」混合（纯相对会把 Mx≈-3.5e-4 类小分量的 4.9e-9 差值放大成 FAIL）。MinGW ld 写不了中文绝对路径→cwd 到仓库根用相对路径。覆盖仅稳态，Qf 的 Jp·dω/dt 瞬态项未对拍（已知空白非已证等价）。
- 参考固件 VTVL_ElectricDualRotor_FCS（2026-11-19 自记忆下沉）：位于 `D:\PIO_Projects\VTVL_ElectricDualRotor_FCS`（master，HEAD `c322f64`，2026-10-31），是「共轴双桨单机型完整固件」，被 TANDEMVEC 三机型平台在功能面完全覆盖；桌面已无对应 zip。其磁力计链路（MagSensor/MagCal 标定+Flash 持久化）已接硬件但未融合：`navigation_task.cpp:811-819` 真实磁路径整段注释，EKF 航向用伪磁矢量 (30,0,40) 初始化，飞行中靠 GNSS 航迹角−侧滑角，无可回收的连续融合策略。桌面 `TandemVec_FCS` 目录是当前工程 2026-11-06 旧快照（非 git 仓库），缺磁力计改接 I2C1、DTCM 可选 env、GNSS 统一入口修复、静止磁重对准、航向模式默认值等后续改动。
- 两份 AGENTS.md 分工（2026-11-20 自记忆下沉，判据）：根 `AGENTS.md` 只放跨域规则（命令入口、参数源、原则、红线、Git/LaTeX/Skill/PDF 约定、多会话并发、知识沉淀）；固件 `.agents/AGENTS.md` 放机型工程事实（三机型选择表、轴系、执行器分配、寄存器、串口、烧录验证）。判据：换成另一机型/模块仍成立 → 写根，否则写固件。速率环是例外：纵列/共轴走 α 域，单涵道走舵角域直通，两域量级差两个数量级，两边都要写并写明例外。
- 机型参数与调参结论（2026-11-21 自记忆下沉）：m＝0.7 kg、力臂 0.315 m、摆角 ±15°、单桨 13.75 N；2026-08 实机首飞通过进入调参。参数唯一源 `models/aircraft-model.json` → `sync-params.py`。结论＝INDI 不必要，增益调度 PID 即可（轴间耦合 <10%）。
- Ano 调参链路（固件参数在线读写的工程事实）：固件参数注册数以 `ANO_PARAMS_COUNT` 为准，命令 0xE0/0xE1/0xE2 逐字节对齐，写入下一拍生效。`param list` 兜底必须用「本地参数表长度兜底 + 截断固件上报值」，否则 count 未及时返回时尾部参数全被漏读（commit c2f9f07）。上板验收（断动力、CH6 关）：`server/cli.py --port COMx param get/set sedf.vane_max_deg` 写后读回、`param list | grep sedf` 列全；读写全超时先 exit 掉 DBG（DBG 模式暂停参数链路）。固有限制：0xE1 只在固件侧拒 NaN/Inf、不做范围校验 → GCS 按 meta min/max 拦截。参数持久化已实现（2026-12-05）：`param save` 写 Flash、上电自动加载、`param erase` 清除；参数表增删导致条数变化时旧记录拒载。源 Universal-EDF 缺陷勿照搬：大倾角联锁写 `|AHRS_Packet.Roll|>45.0f` 但字段单位是 rad（永不触发），移植改用 acos|R33|。
- 角加速度量级与舵机延迟定位（实测）：①PID 输出的 `alpha_ref_dps2` 范围约 −5.5~+4.4 平滑，fast MC 用的 `alpha_act`（未滤波差分）范围约 −24.9~+11.8 跳变——同名「角加速度」噪声量级差 3-5 倍，这是 fast MC 的 lead 参数搬到固件后失效的原因。②舵机是物理输出不经数传 ⇒ 延迟必在控制链内；抓 0x01 陀螺 vs 0x03 EKF 欧拉角互相关（COM14、90s），滞后几十上百 ms＝EKF 姿态环，几 ms＝输出/舵机驱动。

- SIL 覆盖边界（自记忆下沉 2026-11-26）：固件 `src/` 14 个源文件只有 3 个真正进 SIL（`flight_control.cpp`、`navigation_task.cpp`、`state_data.cpp`），其余 11 个结构性豁免必须在 `tools/check-sil-coverage.py` 逐个登记原因；新增模块「既没进 SIL 又没登记」即红灯。`sensor_peripheral.cpp` 含 R33 斜距反投影、SIL 覆盖不到 ⇒ 验倾斜时激光测距补偿须单独搭测试。定高仿真必须 `--seed N --ekf`；`--seconds 30` 会 final_alt=4.50（不在 8–11 m 定高窗口）＝根本没进定高模式，结果无效。未被测试覆盖的部分不报错，只会让人误以为覆盖完整。
- 飞控架构迁移验收基准（自记忆下沉 2026-11-26）：迁移到新架构（如 α-native：内环输出三轴目标角加速度、交给机型动力学分配层）时，验收判据是「新架构控制响应与实飞验证过的旧参数一致」，不是参数值不变；验证通过后旧架构删除、不并存。姿态模式＝串级控制（外环姿态→内环角速度），角速率模式跳过外环；仿真积分统一 RK4，不用欧拉。
- 验证层级边界（自记忆下沉 2026-11-26）：SIL/宿主单测通过 ≠ 实机固件已更新（Round 227 实例：F4 的 NaN 修复只验证到单测与 SIL——T13 21/21、f4=0→1——板上仍是修复前固件，13.79 h（49640 s）连续运行只证明旧固件稳定）。不顺手烧录的理由：烧录是破坏性操作、打断长时连续记录，且改动在纯 header（`ActuatorFaultMonitor.h` 被多处 include），上机前须再跑全量验证。报告「已修复」必须标注适用范围（SIL/单测 vs 实机）；uptime 按固件版本重算，各条基线不跨版本复用。
- 单涵道机型与固件运行时（自记忆下沉 2026-11-27）：env=SingleEdf4Vane 存档系 z_b=推力轴需轴置换；手动/自动共用 kSingleEdf4VaneManualMatrix；CRSF CH5 解锁/CH6 推进/CH7 模式/CH8 手动舵，读数 999＝无信号；rate_roll/pitch kp=57.3、ki=18.3；参数持久化 2026-12-05 已实现（`param save/load/erase`，bank2 扇区 0）；好盈 120A V5 上电前必行程校准；详见 docs/05-控制与分配/CTL-008-单涵道四燃气舵机型移植-2026-11-05.md。主循环 200.0 Hz、CPU 47.6%、带宽 78%（拐点，再提速到 92%）；未开 BFS_IMU_PROF 时 0xF4 那 6 个 float 恒为 0（详见 TandemVec_FCS/docs/COMM-001-数传通信链路优化方案.md）。编译与烧录：-UBFS_IMU_ISR_RING 致 s_fifo_frame_dt_s 不存在（共轴）；Verified OK 后必须 verify_board.py COMx <env> 读回；宏是否生效看 pio project config。
- 传感器与上位机链路（自记忆下沉 2026-11-27）：Android GCS（`GCS/android`）pyserial comports() 在 Android 必空→走 Java USB Host API，端点 usb:<vid>:<pid>（CH340=1A86/CP210x=10C4/FTDI=0403），产物 dist/unignc-gcs-android.apk，单测 168 项。IMU 速率失配：ODR（45686 实测 1683 帧/s）≠ ISR（现均 3200 次/s），readFifo 每次只交一帧→消费必须 ≥ 生产，否则队列指标全绿仍读几十 ms 前旧姿态；TIM8 6400 Hz 须整分频（详见 docs/memory/2026-11-11-IMU延迟根因-FIFO速率失配.md）。共轴磁标定已移植（commit 83ee6fe5，机型宏门控）：hardIron{−3.6144,15.5312,−4.6636}µT、scale 41.8343µT，参数与轴表必须成对移植（diag(1,−1,−1)），回归 mgcoax 76 段/121 cpp；技能 `.agents/skills/flight-mag-calibration-chain/`。硬件基线：I2C1=`MagWire`(IST8310 0x0E)/I2C2=`IIC2`(DPS310 0x77，共轴与 INA226 0x40 共享 400 kHz)，总线对象名禁用 `Wire1`（启动即 initImu 挂死）；H743 480 MHz、5ms 周期 CPU 43.5%；待办 nav_ekf 84KB 搬 DTCM（Navigation 提速 10–20%）；详见 docs/registers/踩坑记录-AGENTS.md。
