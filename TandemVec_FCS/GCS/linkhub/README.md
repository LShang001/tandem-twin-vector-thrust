# UniGNC LinkHub

一个进程独占飞控数传串口，把 AnoCom 遥测同时喂给本机地面站、本机匿名助手和局域网里的其他电脑，自己带一套可自由拼装的监控面板。

数传只有一个串口。想让三个软件同时看数据，办法只有一个：让一个程序独占串口，再把数据分发给其他程序。LinkHub 就是这个程序。

作者：LShang001

## 任务飞行

在「监控 → 任务飞行」先用示例熟悉操作。桌面便携包可以用 `linkhub-desktop.exe --offline` 启动，跳过串口探测。源码版先从仓库根用 Git Bash 运行 `bash TandemVec_FCS/GCS/linkhub/build_twin_sil.sh`。

1. **编排**。点击图面添加航点，拖动调整，滚轮缩放，在右栏编辑北、东、上偏移、速度和驻留。原点取飞手授权时的悬停点。图面朝北，单位为米。用「追加悬停原点」回到授权位置。要回地面解锁点上方，请使用「立即返航」或「任务结束后返航」。航线可以导入、导出为 `unignc.local.v1` JSON，不保存授权。
2. **约束**。添加禁入圆后自动计算绕行，关闭绕行可检查直线冲突。最多 128 个执行点，含绕行点，最多 4 个禁入圆。平面半径 30 m，高差 ±5 m，飞控再按相对起飞点高度 2–30 m 复核。禁入圆沿高度贯通，规划预留 2 m，实际净距还受定位误差与控制响应影响。系统不感知现场障碍、地面高程或空域限制。剖面按五次时间律绘制名义速度和高度，跟踪滞后时飞控主动放慢进度。
3. **仿真**。可先选择初始机头朝向，再点「启动共轴仿真」。待飞控进入 10 m 定点悬停并授权后点「执行航线」。控制与导航在本机共轴固件 SIL 中运行，传感器、遥控授权和六自由度机体来自仿真。蓝色是导航估计，橙色是模型真值。初始机头选项只设置仿真机体，不能修改实机航向。可暂停、继续、退出或按 Esc 交还。重新启动仿真可从原始场景开始。
4. **手动**。在未启动自动航线、没有禁入圆的授权会话中展开「虚拟摇杆」，选「大屏操控」。左杆升降，右杆相对机头控制前进、后退、向左和向右平移，支持双指独立操作。机头朝东时，前推向东，向右推向南。飞控每个控制周期都按当前航向转换，摇杆区显示航向和机身杆量，地图箭头指向机头，位置反馈仍按北东上显示。旧版固件或航向无效时禁用手动摇杆。精细档为 40%，标准档为 100%，中心死区 9%。松开单杆仅停止该杆的移动，全部松手后确认保持。按住期间旋转屏幕或改变窗口大小会使杆量回中，重新落指才能继续。底部读数按实际方向显示，例如后、左、下，单位为千分数。水平参考 0.5 m/s，垂直参考 0.3 m/s。手动中不能直接启动新航线，松开全部摇杆后可单独确认返航。离开页面、窗口失焦和失联均停止续发，不能自动恢复。
5. **复盘**。任务完成或退出后点「存入记录库」，在「记录与回放」中选择轨迹 CSV，可定位、逐步查看、对比实际与目标。也可直接导出轨迹。仿真 CSV 含模型真值，实机列留空。回放后打开「遥测波形 → 飞行趋势 → 更多 → ＋通道」，从「任务飞行」「任务位置」或「任务轨迹」中选择机头航向、导航位置、位置目标、返航阶段和距起飞点。任务航向默认展开跨北跳变，可通过通道量程按钮关闭。普通回放不向飞控发指令。

### 自动返航

1. **先用仿真练习**。点击「启动共轴仿真」，确认图面 H 与授权点的位置。H 取自本架次地面解锁时的导航原点。地图参考点、地理航点库 0 号、CH10 悬停授权点都不能改写 H。授权时可能已经离开起飞点。距离为水平距离，高度相对起飞点。
2. **发起**。勾选「任务结束后返航」再执行，最后一个航点驻留结束会自动返航。也可在就绪、航线执行、驻留、暂停或微调松杆后点「立即返航」，大屏摇杆上也有「返航」。实机需要单独确认。旧版固件、无有效起飞点或起飞点超出 30 m 授权半径时，返航不可用。航线文件保存结束返航选项，不保存 H 的经纬度或飞行权限。去程剖面和名义时间不含返程。
3. **实时看状态**。飞控先刹停，再保持停稳时高度，水平参考速度上限 0.75 m/s。直线遇到禁入圆时，尝试依次退回已飞航段上的水平折返点。地图只标当前确认的返程段。不能绕行时，若请求尚未被接受，原任务仍可能继续。已进入返航后复核不通过则交还控制。现场净空、地形和移动障碍须由飞手判断。
4. **接管**。返航途中可暂停、继续、按 Esc 或「退出任务」，飞手可动杆或撤销 CH10。切页、失焦、断链将停止续租。到达后交还定点模式，不自动降落。轨迹 CSV 和地面 ULog 记录返航阶段、段号和距离。返航中断与返航到达分开显示。

### 手机、平板与地图

- 电脑运行正常联网模式，手机或平板在同一可信局域网打开 LinkHub 地址（通常为 `http://电脑局域网IP:8093/#/mission`）。在电脑「设置 → 功能模块 → 访问控制」查看配对码，移动端填码后操作。即使关闭普通写保护，远端飞行会话也必须配对。不要在公共网络暴露这个 HTTP 服务。`--offline` 只监听本机。
- 展开「WGS84 地图与飞控航点库」，输入参考纬度、经度和相对起飞点悬停高度，或使用实时三维定位。选择街道或卫星底图会通过地面站请求相应区域的第三方瓦片。默认离线。选择「画轨迹」，拖动后松手会以 0.25 m 容差简化，再追加航点并复核航段。每个执行点都要停稳，曲线不是连续穿越指令。
- 参考点绑定的是地图上的悬停原点，修改绑定会平移整条航线。实机下发前检查近期定位、相对高度和本次悬停点，水平偏差大于 1 m 或高度偏差大于 0.5 m 即拒绝。执行期间跟踪局部参考，不会连续追踪地图坐标。绘图和仿真无需真实 GNSS。
- 仅本机在上锁地面通过「写航点并校验」或「读航点」与飞控交换 GPS 列表。ANO 保留 HOME 与逐点速度，MAVLink 2 保留驻留时间。两套易失列表独立，复位清空。传输不会启动任务。逐点速度、禁入区、实际执行状态与授权使用本项目扩展，完整计划应保存 JSON。

### 天枢授权执行

本机打开「天枢智能助手」并选择「航点仿真」，或在数据与工具中勾选「申请单次航点飞行」。可以输入「在共轴仿真中飞到北 2 米、东 1 米，保持高度，停留 1 秒后回悬停原点」。核对目标、端口、航点表、单位后单次确认。申请 90 秒过期，交接票据 12 秒失效。页面自动进入任务飞行并启动指定航线。取消、更换设备、过期或重复提交均拒绝。用户要求结束后返航时，天枢在审批卡单独列明，只有本次确认过的航线和选项可以执行。模型无法直接操纵油门、摇杆或在后台维持心跳。

天枢从文字创建独立的局部路线，不自动继承地图禁入区，需绕行时用地图规划页。指定实机时同时需要飞手现场授权，航点表确认后立即尝试执行。请以任务页的实际状态判断是否启动或完成。

**实机是独立的实验入口。** 默认固件不开启任务控制。需受控的 UART6 AnoCom 或 MAVLink 2 链路与显式开启 `BFS_LINKHUB_MISSION` 的实验固件，在前台确认「接入实机」。共轴板已在未接电机、上锁状态验证两种协议列表回读与未授权拒绝，未验证空中任务执行或飞行放行。当前接口没有加密认证，不应用在不受信任的电台链路上。LinkHub 不提供远程解锁、点火、直接输出、自动起降和失联返航。飞手先建立定点悬停，角度模式、四杆居中且定位和航向健康，CH10 有效低位保持至少 300 ms 再切高。授权有效 20 秒。自动及暂停的续租超时为 750 ms，手动为 350 ms。动杆、撤权、定位降级或超限即退出任务，原有飞行模式和失效保护继续接管。详见 [局部任务协议](../../docs/PROTOCOL-001-AnoCom官方通信协议.md)。

## 遥测记录与示波器

- 数传接入后从「记录与回放」选择格式。ULog 按已解码的数值主题逐帧保存，时间基准为地面单调接收时钟，保留接收起点 UTC。`linkhub_f7` 含任务进度、导航和位置目标，`0xF1` 保留原始载荷字节。`0x20` 的 `outputN_raw` 单位为 0.01%，与板载 `pwmN_us` 微秒脉宽分开。MAVLink 输入另可选 tlog 原帧。
- 停止录制后检查写入量、丢弃量和日志质量。选择文件回放，用时间轴定位，暂停、前后单步或调速。录制和回放互斥。长记录会为每个数值列在内存中建立索引。
- 示波器在底部时间轴滚轮缩放时基，在纵轴滚轮改变对应通道的量程。分轨时先指向目标轨道。支持拖动和双击复位。视图抽稀保留极值，冻结仅停止绘制。测量峰值和采样率应查看原始记录。

## 板载日志与 ULog 回放

1. 在地面断开动力并确认上锁。打开「记录与回放」和「固件诊断」模块，停止实时录制、回放和其他调试操作。直连本项目的 USB 调试口，手选对应 CH343 串口和 4000000 波特率。该口平时没有连续遥测，探测为零帧时仍可手动连接。
2. 点「记录与回放 → 板载日志 → 读取架次」，选架次和 ULog 或 CSV，再点「下载到记录列表」。也可从「固件诊断 → 黑匣子」进入。读取复用 LinkHub 的串口，暂时暂停遥测和转发。遇到 USB 导航周期打印提示时先在调试台执行 `prof nav off` 并退出 DBG。
3. 点「另存 ULG」保存标准二进制文件，或点「回放此架次」。上传本地 .ulg、板载原始 UGL3 .bin 也能回放。在「飞行趋势」选「板载 PWM」查看输出口 1、2、3、4、7 的脉宽命令，单位 µs。未收尾或有缺帧的架次会提示部分记录。旧日志缺少原始 PWM，不能从旧指令反推实测输出。
4. 选中 .ulg 后点「日志质量」，直接扫描文件，无需开始回放。按主题和实例统计采样间隔、重复时标和时间回退。有 timestamp_sample 时还显示发布与采样时标之差。PX4 的 O 中断标记、logger_status 快照计数峰值和 UniGNC 序号断点独立列出。检查范围为回放主题、logger_status、sensor_combined 和 vehicle_imu。

从板载原始页新导出的 ULog 保留结束帧信息。缺失帧数取结束帧的请求样本数减实际行数，包含丢失的尾帧和已被覆盖的前缀。缺少结束帧或旧文件没有记录明细时显示「—」。序号正常回绕不会产生断点，仅凭时标间隔不能断定丢帧。UniGNC 的两个 PWM 主题在读取时逐帧比对端口映射、时标、有效路数和脉宽。校验不覆盖两个主题同时出现的相同错误，也不验证机械响应。

板载日志采用 22 个浮点通道，另存整数时间和序号。新固件导出每步最多读取 32 字节。完整下载保留所有样本，LinkHub 在线分析缓冲每通道最近 20000 个点，200 Hz 下约 100 秒。分析更长记录请用完整 .ulg 或 CSV。旧固件下载会同步阻塞调度，只能在地面使用。

标准文件由地面端从 [UGL3 循环页](../../lib/W25N01GV/README.md) 转出。用 pyulog 可读取自描述的 `unignc_flight` 全量主题和按 [PX4 ActuatorOutputs](https://github.com/PX4/PX4-Autopilot/blob/main/msg/ActuatorOutputs.msg) 布局写出的 `actuator_outputs`。后者的 output[0..4] 对应 1、2、3、4、7 号口，映射保存在 `unignc_pwm_ports`。设备时间戳以微秒表示，源精度为毫秒。未生成完整 PX4 专用主题集。导入其他 PX4 日志时读取主实例的姿态、角速度、局部位置、速度、电池和执行器输出，原生输出按设备单位保留。

## 运行形态：壳与浏览器分工，不是二选一

界面只有一套，由 Python 服务提供；**系统浏览器和桌面壳是它的两个宿主**，能力互补：

- **系统浏览器**（功能最全的宿主）：标签页、拖出独立窗、开发者工具、扩展、查找/翻译/打印、多显示器自由摆窗。双击 `启动LinkHub-浏览器版.bat`：可见控制台是服务管理器（关控制台即停服务、释放串口），服务就绪后自动用默认浏览器打开界面。平板/手机直接访问同一地址。
- **桌面壳**（Tauri / pywebview）：一次双击即「服务 + 窗口」，关窗即停、单实例、无浏览器地址栏占地方，适合台架常驻盯屏。壳不是"再封装一个浏览器显示 UI"的冗余层——它负责生命周期与串口归属：浏览器关标签不等于停服务，串口会继续被占。
- **多窗口自由组合**：每个面板标题栏的 ⧉ 把该面板开成独立窗口（`widget.html?w=<id>`），浏览器里是可拖出的标签/窗，壳里是独立 WebView 窗；「面板」菜单里「全部面板 → 独立窗口」一次开全。各窗口独立 WebSocket 连同一服务，主题共用，缩放按当前屏形记忆。「用系统浏览器打开本页」/ 独立窗里的「浏览器」按钮把当前界面交给系统浏览器。

不做"纯浏览器、无控制台无壳"的形态：关标签后服务若继续跑就是隐藏后台服务，若靠空闲自退则 relay 模式的 UDP 消费者不可探测、会误杀中转。可见的生命周期负责人（壳窗或控制台）必须留一个。

## 快速开始

三维飞行和仿真可直接双击 [启动飞行数字孪生.bat](启动飞行数字孪生.bat)。该入口跳过串口探测，只在本机打开浏览器。已运行 LinkHub 时，点侧栏的「飞行数字孪生」即可共用现有连接。详见[孪生工作台与数据接口](飞行数字孪生.md)。

Windows 桌面主线为 **Tauri 版**。安装版运行 `desktop/release/*-setup.exe`，安装后从开始菜单打开 **UniGNC LinkHub**。便携版双击 `desktop/release/UniGNC-LinkHub-Portable-<版本>/linkhub-desktop.exe`，移动时请保留整个便携目录。两个发行包均内置 LinkHub 服务、Python 运行时和前端资源。Go 版作为历史备份保留。

构建机安装 Python 3.12、Rust、Node.js 和 pnpm 后，可从 `TandemVec_FCS/GCS/linkhub/desktop` 运行以下命令。

```powershell
py -3.12 -m pip install -r ../../requirements.txt pyinstaller
pnpm install --frozen-lockfile
.\build-windows.ps1
```

为 EXE 添加 `--offline` 可跳过启动时的串口探测，并仅在本机开放界面。主窗口关闭时停止内置服务。发行版配置、日志和录制文件位于 `%APPDATA%\UniGNC\linkhub`。

源码启动入口如下。

```powershell
cd TandemVec_FCS/GCS
py -3.12 -m linkhub.server                      # 自动选串口、自动分配端口、打开全功能
py -3.12 -m linkhub.server --profile relay-only # 只做数据中转，不解码
py -3.12 -m linkhub.app                         # 桌面窗口版（关窗即停服务，带控制台）
```

双击 `linkhub/启动LinkHub.vbs` 是无控制台启动：只有监控窗口，没有黑色 Python 控制台。窗口里「视图 → 刷新页面 / 切换全屏」，右键有复制菜单，F12 开发者工具。

Tauri 版在服务就绪后显示窗口。重复启动会将已有窗口带到前台。启动日志位于 `%APPDATA%\UniGNC\linkhub\desktop-service.log`。

文字复制：数据区可鼠标框选 + Ctrl+C；数值（指标格/键值/姿态角/状态格/图例）**单击即复制**并弹提示；正在框选时单击不会误触发复制。

桌面窗和浏览器是**同一套前端、同一个服务**：窗口只是用系统 WebView2 打开本机地址，布局随窗口宽度自动切换（宽窗 9 面板、窄窗 5 面板），所以两边看起来不同是宽度差异，不是两套界面。静态资源带 `no-cache` 校验头，改完前端两边刷新即同步，不会一边新一边旧。

浏览器打开终端里打印的地址。串口、IP、端口都不用写死：串口按实测帧率自动选，端口被占会自动顺延，上次的配置存在 `%APPDATA%\UniGNC\linkhub\config.json`。

## 三种运行模式

| 模式 | 启用模块 | 用在哪 |
|---|---|---|
| `relay-only` 纯中转 | relay | 本机已有地面站，只需要把数据喂给它。不切帧不解码，延迟最低 |
| `monitor` 地面站监控 | relay + monitor + params + alarm | 日常联调 |
| `full` 全功能 | 上面全部 + record + analysis + diag + calib | 完整地面站 |

运行中可随时切：界面「设置 → 功能模块」，或 `py -3.12 -m linkhub.cli modules --profile monitor`。

## 功能模块

每个模块独立开关，依赖关系自动校验（缺依赖的模块会被拒绝并说明原因，不会静默开启）。

| 模块 | 干什么 | 依赖 |
|---|---|---|
| relay 链路中转 | 串口 → 三路 UDP 分发 + UDP → 串口回程 | 必需 |
| monitor 遥测监控 | 切帧、解码、全通道时序缓冲、实时推送 | relay |
| params 参数读写 | 按名或 ID 读、批量扫描、带包线拦截的写、恢复默认 | relay |
| record 记录与回放 | ULog、CSV、MAVLink tlog 录制、ULog/CSV/tlog 回放、板载架次下载、日志上传 | monitor，读板另需 diag |
| analysis 频域与调参 | 频谱、多通道共模对比、时频图、选区统计、阶跃响应 | monitor |
| alarm 报警 | 电池/卫星/姿态/链路/定位精度阈值判定，事件历史在服务端 | monitor |
| diag 固件诊断 | DBG 文本台、黑匣子导出、原始字节监听、设备信息 | relay |
| calib 传感器校准 | 磁标定向导与判读 | diag |
| agent 天枢 | 本机工作台、工具权限和模型配置 | monitor |
| mavlink MAVLink 出口 | 供外部地面站接入，按需启用 | monitor |

关闭 monitor 后读线程不再切帧解码，串口字节直接聚合转发——这就是纯中转模式省 CPU 和延迟的来源。

## 界面

导航按已启用模块展示总览、遥测波形、任务飞行、参数、传感器校准、频域与调参、记录与回放、天枢智能助手、固件诊断和设置。

面板可以：

- **添加 / 移除**：「＋ 添加面板」选一个，或点 ✕（隐藏后可撤销）
- **页面缩放**。页面标题旁和独立窗口工具栏都有「− / 百分比 / ＋」。每次调整 5%，点击百分比恢复当前屏幕推荐值。常规电脑默认 100%，紧凑电脑与平板竖屏为 95%，平板横屏为 90%。
- **调整布局**。拖动面板边缘时会吸附到附近的面板边线和常用宽度。按住 Alt 可自由调节，聚焦右下角手柄后可用方向键约 2 px 微调，Shift 加大步长。「锁定布局」同时固定卡片位置、尺寸和侧栏宽度。
- **自动布局**。在侧栏点「面板」选卡片，再点「自动布局」。工作台量取当前数据内容在不同宽度下所需的高度，再联合选择卡片尺寸和摆放顺序。图表各自保留可读的绘图区，读数卡沿列补位。平板竖屏支持双列，手机保持单列。结果按页面和屏形保存，可用「撤销」还原。
- **收起工具栏**。侧栏底部可以搜索命令、查看链路诊断，或收起侧栏和顶栏。两栏都收起后，页面标题旁仍可展开。
- **弹出独立窗口**：点面板右上角 ⧉，面板变成单独一个窗口，可以拖到另一块屏幕
- **命令面板**：顶栏「搜索命令」或 Ctrl+K 打开，可按中文、英文关键词和分组搜索。Ctrl+1…8 切页，? 查看快捷键。
- **链路诊断**：点击顶栏链路状态，实时查看串口接收、AnoCom 解码、UDP 分路发送与回程计数。可查询本机绑定进程、复制匿名助手配置，或重新连接当前串口。UDP 计数以 LinkHub 的发送结果为准，接收端交付需要用接收端计数核实。
- **侧栏和全屏**：桌面可拖动侧栏右缘调整宽度，双击恢复默认。顶栏和各面板标题栏提供全屏按钮，在浏览器中全屏会隐藏标签栏和地址栏。
- **数据来源**：顶栏标出录制与回放，点击可进入记录页。主飞行显示器和飞行状态卡会区分缺测与有效零值。纯中转和 DBG 分别显示对应状态。

布局按页面和屏形存在浏览器里，改过就一直记住；「恢复默认」回到预设；默认布局按同排内容的高度对齐。深色、浅色、跟随系统三档主题；桌面、平板横竖屏（含 iQOO Pad Pro 8.8" 2304×1440）、手机都有专门默认布局。

核心遥测面板：主飞行显示器（地平仪 + 航向带 + 速度带 + 高度带）、姿态 3D（轨道相机 / 金属光照 / NED 地面网格 / 方向角标 / 油门羽流）、三维轨迹、GNSS 地图（多图源、高清瓦片、自动回退与离线经纬网）、飞行状态、执行器输出、遥控输入、IMU 六轴、目标与实际、速度矢量、电源监测。液体火箭需要 P1、P2 氧压时，从「面板 → 液体火箭」添加独立氧压卡。实时波形是示波器级工具：叠加 / 分轨、每通道垂直档位与 AC 耦合、时基档位、RUN/HOLD/SINGLE、边沿触发、数字余晖、十字光标与选区 Δt/Δv、测量行、数学通道、PNG/CSV 导出。首次按数据定标后量程固定，点击通道的「定标 → 适配量程」可以重新取景。叠加模式右轴对应第一条可见通道，分轨模式按通道标注。

## GNSS 地图

在地图卡片的「底图」中选择道路、影像、地形或离线经纬网。选项与清晰度保存在当前浏览器。打开「自动回退」后，当前图源拿不到瓦片时优先切到同类别的可用图源。状态行显示实际绘制的底图和清晰度。

- 无需 Key 的在线图源包括 OpenStreetMap 标准图、Esri 道路、Esri 卫星影像、Esri 地形和 OpenTopoMap 等高线。
- 天地图提供道路、影像和地形晕渲。道路和影像支持独立中文注记。使用天地图球面墨卡托瓦片，与 GNSS 轨迹共用地图投影。CARTO 提供 Voyager 和深色道路底图，MapTiler 提供卫星影像。
- 在 LinkHub 所在电脑打开地图卡片的「密钥」保存自己的开发者 Key，或为服务设置 `LINKHUB_TIANDITU_KEY`、`LINKHUB_CARTO_KEY`、`LINKHUB_MAPTILER_KEY`。环境变量优先。浏览器可读取配置状态，Key 由 LinkHub 服务代用。
- 「自动」在高像素密度屏启用高清。「高清」优先取原生 512 像素瓦片。其他图源在可用时用高一层的原生瓦片覆盖同一范围。超过图源的最高层级时，状态行标明原生层级。在线图源都取不到图时，仍可查看离线经纬网、GNSS 点位和轨迹。
- LinkHub 只请求当前视野里的瓦片，沿用 OSM 和 Esri 影像的本机缓存。地图数据的来源和使用条款见 [OpenStreetMap](https://operations.osmfoundation.org/policies/tiles/)、[天地图](https://lbs.tianditu.gov.cn/server/MapService.html)、[CARTO](https://carto.com/basemaps/apikey/) 和 [MapTiler](https://www.maptiler.com/copyright/)。

## CLI

```powershell
py -3.12 -m linkhub.cli status                     # 链路状态
py -3.12 -m linkhub.cli modules                    # 模块与模式
py -3.12 -m linkhub.cli modules --profile full     # 切模式
py -3.12 -m linkhub.cli watch --seconds 10         # 实时打印遥测
py -3.12 -m linkhub.cli param get att_roll.kp      # 按名读参数
py -3.12 -m linkhub.cli param set att_roll.kp 4.5  # 写参数（带包线拦截 + 读回）
py -3.12 -m linkhub.cli param scan --end 40        # 批量读
py -3.12 -m linkhub.cli spectrum roll_deg          # 频谱
py -3.12 -m linkhub.cli stats pitch_deg            # 统计
py -3.12 -m linkhub.cli step target_roll_deg roll_deg   # 阶跃响应
py -3.12 -m linkhub.cli record start               # 录制
py -3.12 -m linkhub.cli dbg cmd health             # 发 DBG 命令并读输出
py -3.12 -m linkhub.cli alarms                     # 报警与事件
py -3.12 -m linkhub.cli plugins                    # 插件清单
py -3.12 -m linkhub.cli plugins --disable hello    # 禁用插件
py -3.12 -m linkhub.cli ext hello echo             # 透传调插件接口
py -3.12 -m linkhub.cli doctor                     # 自检
```

加 `--json` 输出原始 JSON，加 `--url http://<ip>:8093` 连远端服务。

## HTTP API

`GET /api/caps` 返回机器可读的能力清单（全部端点、方法、说明），调用方不用读源码就知道能做什么。

| 端点 | 说明 |
|---|---|
| `/api/status` `/api/telemetry` `/api/functions` `/api/history` | 状态、遥测快照、帧计数、历史采样 |
| `/api/modules` | 模块与模式（GET 看，POST 切） |
| `/api/discover` `/api/ports` `/api/config` | 环境发现、串口列表、配置读写 |
| `/api/link/connect` `/api/link/disconnect` | 切换串口 |
| `/api/params` `/api/param/{id}` `/api/params/scan` `/api/params/restore` `/api/params/save` | 参数 |
| `/api/analysis/spectrum` `/spectrum_multi` `/spectrogram` `/stats` `/step` `/series` `/channels` | 分析 |
| `POST /api/mission/plan`、`POST /api/mission/control` | 局部规划、本机或配对设备前台控制 |
| `POST /api/mission/archive`、`POST /api/mission/dispatch` | 本机上锁航点库与天枢逐次授权交接 |
| `/api/record/list` `/start` `/stop` `/replay` `/replay_control` `/replay_stop` `/upload` `/download/{name}` | 记录回放 |
| `POST /api/record/inspect` | 传入 `{"file":"本地记录名.ulg"}`，返回日志质量报告，限记录目录内的文件 |
| `/api/dbg/enter` `/exit` `/cmd` `/log` `/clear` | DBG 控制台 |
| `/api/flash/stat` `/findseg` `/export` | 黑匣子状态、最新架次和按页预览 |
| `/api/flash/flights` `/download` `/progress` `/cancel` | 按架次下载完整记录，进度用 GET，其余用 POST |
| `/api/hex/on` `/off` `/take` | 原始字节监听 |
| `/api/calib/wizard` `/step` `/state` `/reset` | 磁标定 |
| `/api/alarms` `/api/alarms/clear` | 报警 |
| `/api/raw` `/api/send` `/api/device_info` | 原始帧与设备信息 |
| `/api/plugins` `/api/plugins/{id}/enable|disable` | 插件清单与启停 |
| `/api/widgets` | 面板清单（内置扫目录 + 插件声明） |
| `/api/ext/{id}/{sub}` | 插件接口分发 |
| `/api/maps` `/api/maps/credentials` | 查询地图目录和配置状态，在本机更新地图服务 Key |
| `/tiles/{src}/{z}/{x}/{y}` | 同源瓦片接口，部分图源支持 `?scale=2` 原生 512 像素图 |
| `/api/shutdown` | 仅本机：先关录制与串口再退出服务（桌面壳关窗时调用） |
| `/ws` | 10 Hz 快照，另按窗口 `wave_sub` 订阅增量波形。快照含状态、遥测、各功能码数据龄 `ages`（ms）、帧计数、报警（最近 50 条事件 + `events_total`）、DBG 输出 |

模块没开时对应端点返回 403 并提示去哪开。

页面只加载同源资源（响应带 CSP）。写请求带 `Origin` 时必须与服务同源；`Host` 只接受 IP、localhost 和本机主机名。局域网来源的写请求需要 `X-LinkHub-Code` 配对码，界面收到 403 后会提示输入；`GET /api/config` 不返回配对码。

## 外部接入

LinkHub 运行期间串口被它独占，其他软件走 UDP：

| 接入方 | 配置（括号内为当前实测端口，被占会顺延） |
|---|---|
| 本机自研 GCS | 绑定 `127.0.0.1:19002`（local）；回程命令发往 `127.0.0.1:19001`（cmd） |
| 本机匿名助手 | 绑定端口 `19004`（assistant）；远端 `127.0.0.1:19001`；勾「自动」 |
| 局域网匿名助手 | 绑定端口 `19003`（broadcast）；远端 `<本机IP>:19001` |
| 原始帧广播 | `255.255.255.255:19003`，同网段所有绑定该口的接收者都能收 |

方向别记反：**assistant/broadcast 是 LinkHub 发过去的目的端口（对方要绑定的口），cmd 是对方发命令回来的目的端口（对方的远端）**。端口从 19000 起连续四个，被占用时整体顺延；实际值以 `/api/status` 的 `udp` 字段或界面「链路状态」面板为准，面板里有一键复制助手配置。

## 目录

```
linkhub/
  core.py       串口独占、帧切分解码、三路 UDP 分发、回程、时序缓冲、DBG 会话、记录回放
  modules.py    功能模块注册表与依赖校验
  plugins.py    插件宿主：三层发现 / 启停 / 分发 / 钩子 / 清单
  plugins/      随仓库分发的插件（hello 示例）
  server.py     REST + WebSocket + 静态前端，按模块挂载端点
  app.py        桌面窗口版（pywebview），关窗即停服务
  cli.py        命令行
  discovery.py  串口探测、本机地址、端口避让
  tests/        契约测试（unittest）
  web/
    index.html      主界面（侧边导航 + 工作台）
    widget.html     独立窗口（只渲染一个面板）
    css/app.css     主题变量与响应式
    css/widgets.css 新增面板样式
    js/core.js      状态、WebSocket、主题、路由、命令面板、链路诊断
    js/registry.js  面板注册表 + 运行时发现
    js/layout.js    工作台布局（增删、拖拽、细粒度缩放、弹窗、布局锁定）
    js/scope.js     示波器引擎
    js/att3d.js     姿态 3D 渲染器
    js/widgets/     功能面板，每个一个文件（含三维轨迹 / 地图）
    js/views/       8 个页面的预设布局
```

新面板只要在 `js/widgets/` 加一个文件：服务端 `/api/widgets` 扫目录自动发现，界面「面板」菜单里就能添加、能拖、能弹出窗口，不用改注册表。插件带的面板走同一通道（见下节）。

## 架构与扩展：插件化

模块开关管「内置能力开不开」，插件层管「新能力怎么加进来」。加一个功能 = 丢一个目录，不改核心文件。

三层发现，按顺序加载：

1. **builtin**：内置模块的能力声明适配器（路由仍是原实现），统一出现在插件清单里；
2. **repo**：`linkhub/plugins/<id>/plugin.py`，随仓库分发；
3. **user**：`%APPDATA%\UniGNC\linkhub\plugins\<id>\plugin.py`，本机私有扩展。

插件目录结构：

```
plugins/<id>/
  plugin.py     暴露 MANIFEST dict，可选 register(host)
  web/*.js      面板 ES module，静态挂载到 /plugins/<id>/
```

MANIFEST 字段：`id / name / version / description / needs（依赖的模块 id）/ api（[(method, subpath, handler)]，handler(req, core) -> dict）/ widgets（面板声明）/ hooks（on_tick(msg)、on_frame(func, payload)）/ settings（string|number|boolean 表单 schema）`。

接口与入口：

- `GET /api/plugins` 清单（含 source 与磁盘路径）；`POST /api/plugins/<id>/enable|disable` 启停，持久化到 config.json；
- `GET /api/widgets` 内置扫目录 + 插件面板合并清单，前端据此动态 import；
- `ANY /api/ext/<id>/<subpath>` 分发到插件 handler（query + JSON body 合并成 req）；
- CLI：`py -3.12 -m linkhub.cli plugins [--enable ID|--disable ID]`、`... ext <id> <sub> [--data JSON]`；
- 界面「设置 → 功能模块」下半区是插件管理：开关、依赖、来源路径、设置表单。

约束与信任边界：插件在进程内执行，用户目录插件等同信任本机代码，所以清单必须公开 source 与路径；`needs` 缺依赖时启用被 403 拒绝并说明缺谁；模块关闭时依赖它的插件联动禁用、模块恢复时自动回启；坏插件加载失败只登记错误态，不炸宿主。示例见 `plugins/hello/`（echo/sum 接口 + 一个面板），契约测试在 `tests/test_plugins.py`。

## 串口输入与协议转换

在顶栏断开当前串口后，选择 **AnoCom** 或 **MAVLink**、对应波特率，再点「探测」或「连接」。LinkHub 会保存选择。串口对端须使用相同协议。匿名助手和 MAVLink 地面站可以分别接入自己的 UDP 端口。

| 串口输入 | 匿名助手 / AnoCom UDP | MAVLink 输出模块 |
|---|---|---|
| AnoCom | 转发匿名帧，保留匿名回程 | 将共有遥测编码成 MAVLink v2，供 QGroundControl / Mission Planner 读取 |
| MAVLink v1/v2 | 启用监控模块后，把共有遥测编码成匿名帧 | 按原字节转发，包括源系统 ID、组件 ID、序号和 MAVLink v2 签名 |

MAVLink 输入支持姿态、四元数、IMU、相对高度、局部位置、速度、GNSS、电池、解锁状态和遥控通道。匿名输出采用首先发现的自动驾驶仪系统，MAVLink 原帧出口保留其余来源。两边共有字段按目标协议精度量化，缺少等价语义的字段采用目标协议的缺省值或留在原帧中。MAVLink 参数、任务和专有消息走 MAVLink 原帧通道，匿名扩展帧走匿名原通道。

MAVLink 出口的原帧回程默认关闭。启用后，串口收到来自本机或明确设为固定目标的 IPv4 地址与端口的完整 MAVLink 数据报，由飞控验证并决定是否处理。匿名 UDP 回程在 MAVLink 输入模式下暂停。

从 GCS 目录可以用 `py -3.12 -m linkhub.cli discover --probe --protocol mavlink --baud 57600` 探测。`connect COM6 --protocol anocom --baud 921600` 切换至匿名输入。`mavlink --uplink` 与 `mavlink --no-uplink` 设置原帧回程。服务启动也支持 `--protocol anocom|mavlink`。

### AnoCom 输入时的 MAVLink 镜像

模块「MAVLink 输出」打开后，LinkHub 以**飞控身份**（sysid=1 / compid=1）把 AnoCom 遥测翻译成 MAVLink v2，UDP 单播给发过包的地面站，QGC / Mission Planner 直接连即可。

| 消息 | 频率 | 来源 | 关键换算 |
|---|---|---|---|
| HEARTBEAT | 1 Hz | 0x06 模式帧 | 机型双旋翼 VTOL、bit7 解锁、custom_mode=飞行模式 |
| SYS_STATUS | 1 Hz | 0x0D | 电压 mV、电流 cA；未接采样给 -1 |
| GPS_RAW_INT | 1 Hz | 0x30 | fix 0–6 与 MAVLink 同构直通。HDOP、VDOP 标为未知，速度精度进 vel_acc，垂直位置精度进 v_acc |
| VFR_HUD | 2 Hz | 0x07+0x05+0xF1 | 地速/高度/爬升；油门取前后电机均值 |
| GLOBAL_POSITION_INT | 5 Hz | 0x08+0x30+0x07+0x03 | 度→1e7、m→mm、m/s→cm/s、航向→cdeg |
| LOCAL_POSITION_NED | 5 Hz | 0x08+0x07 | 相对位置 m、速度 m/s，垂向按 NED |
| RC_CHANNELS | 5 Hz | 0x40 | 10 路实通道 + 8 路填 UINT16_MAX |
| ATTITUDE / RAW_IMU | 10 Hz | 0x03 / 0x01 | 度→rad、°/s→rad/s；加速度 mG、角速度 mrad/s |
| ATTITUDE_QUATERNION | 10 Hz | 0x04，有数据时 | 四元数按 w/x/y/z 顺序归一化 |
| HOME_POSITION | 1 Hz | 首个 3D 定位 | 起飞点经纬高 |

只读镜像：客户端发来的心跳/参数请求/命令只用于学习地址与响应 TIMESYNC、PING，**不转发任何控制指令到串口**——固件里 MAVLink 与 AnoCom 在 Serial6 互斥，控制通路仍只走 AnoCom/DBG。

接进 QGC 后能看到什么：姿态、位置、GPS、电量、遥控通道、HUD 全套；**看不到**参数页（193 条参数只走 AnoCom）、飞行动作指令、任务上传——这三类链路本就不转发。链路断开 2 秒后心跳会转 CRITICAL 且姿态/位置停发（避免显示过时假数据），恢复后自动继续。

- 端口默认 14550，被占时自动顺延到 14559 并把实际端口写回配置；
- `GET /api/mavlink` 看端口、客户端、各消息发送计数。`POST /api/mavlink/config {port,targets,native_uplink}` 设置监听、固定目标和原帧回程。`POST /api/mavlink/restart` 可手动重启出口。
- CLI：`py -3.12 -m linkhub.cli mavlink [--port N] [--targets ip:port,...] [--restart]`；
- 设置页「外部接入方式」显示当前 UDP 端口和可复制的本机、局域网目标。QGC 添加 UDP 通信链路后，在远端主机中填写对应的 `IP:端口`。面板「MAVLink 出口」显示客户端和逐消息计数，也可为仅监听的接收端设置固定目标；
- 端口占用排查：`/api/link/doc` 的 `owners` 会列出本机 UDP 端口占用进程。

## 已知边界

- 串口只能有一个读者：LinkHub 运行时，匿名助手和 GCS 都不能直接开 COM。
- 固件 Serial6 的两种协议互斥。切换 LinkHub 输入时，对端协议要对应切换。
- 固件未开 `BFS_IMU_PROF` 时 0xF4 帧的六个耗时字段恒为 0；0xF5 链路诊断帧当前固件未发送，界面显示「未上报」。
- 电池电压为 0 表示没接采样，不是欠压（界面显示「未接」）。
- 匿名 0x30 帧的 `gps_sacc` 是速度精度（m/s）。LinkHub 转换后的监控快照没有水平位置精度字段，地图省略精度圈。UBX 来源的 `gps_vacc` 为 0 时显示未提供。
- CSV 录制使用扁平遥测快照，最高每秒写 50 行。`t_ms` 为 Unix 毫秒，正常退出前关闭录制文件。
