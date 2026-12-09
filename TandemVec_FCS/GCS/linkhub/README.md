# UniGNC LinkHub

一个进程独占飞控数传串口，把 AnoCom 遥测同时喂给本机地面站、本机匿名助手和局域网里的其他电脑，自己带一套可自由拼装的监控面板。

数传只有一个串口。想让三个软件同时看数据，办法只有一个：让一个程序独占串口，再把数据分发给其他程序。LinkHub 就是这个程序。

作者：LShang001

## 运行形态：壳与浏览器分工，不是二选一

界面只有一套，由 Python 服务提供；**系统浏览器和桌面壳是它的两个宿主**，能力互补：

- **系统浏览器**（功能最全的宿主）：标签页、拖出独立窗、开发者工具、扩展、查找/翻译/打印、多显示器自由摆窗。双击 `启动LinkHub-浏览器版.bat`：可见控制台是服务管理器（关控制台即停服务、释放串口），服务就绪后自动用默认浏览器打开界面。平板/手机直接访问同一地址。
- **桌面壳**（Tauri / pywebview）：一次双击即「服务 + 窗口」，关窗即停、单实例、无浏览器地址栏占地方，适合台架常驻盯屏。壳不是"再封装一个浏览器显示 UI"的冗余层——它负责生命周期与串口归属：浏览器关标签不等于停服务，串口会继续被占。
- **多窗口自由组合**：每个面板标题栏的 ⧉ 把该面板开成独立窗口（`widget.html?w=<id>`），浏览器里是可拖出的标签/窗，壳里是独立 WebView 窗；「面板」菜单里「全部面板 → 独立窗口」一次开全。各窗口独立 WebSocket 连同一服务，主题与全局缩放共用同一份设置。「用系统浏览器打开本页」/ 独立窗里的「浏览器」按钮把当前界面交给系统浏览器。

不做"纯浏览器、无控制台无壳"的形态：关标签后服务若继续跑就是隐藏后台服务，若靠空闲自退则 relay 模式的 UDP 消费者不可探测、会误杀中转。可见的生命周期负责人（壳窗或控制台）必须留一个。

## 快速开始

```powershell
cd TandemVec_FCS/GCS
py -3.12 -m linkhub.server                      # 自动选串口、自动分配端口、打开全功能
py -3.12 -m linkhub.server --profile relay-only # 只做数据中转，不解码
py -3.12 -m linkhub.app                         # 桌面窗口版（关窗即停服务，带控制台）
```

双击 `linkhub/启动LinkHub.vbs` 是无控制台启动：只有监控窗口，没有黑色 Python 控制台。窗口里「视图 → 刷新页面 / 切换全屏」，右键有复制菜单，F12 开发者工具。

**Tauri 桌面壳**（`linkhub/desktop/`）：`pnpm install && pnpm build` 出 `src-tauri/target/release/linkhub-desktop.exe`，`pnpm bundle` 出 NSIS 安装包。壳把 Python 服务当子进程管理：启动时拉起、端口就绪后才显示窗口、关窗杀子进程释放串口；单实例（第二次启动只把已有窗口带前台）。前端一行不改，仍由 Python 服务提供。服务日志在 `%APPDATA%\UniGNC\linkhub\desktop-service.log`。pywebview 入口（`linkhub.app` / 启动LinkHub.vbs）保留作无 Rust 环境时的回退。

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
| record 记录与回放 | CSV 录制、tlog/CSV 回放、日志上传 | monitor |
| analysis 频域与调参 | 频谱、多通道共模对比、时频图、选区统计、阶跃响应 | monitor |
| alarm 报警 | 电池/卫星/姿态/链路/定位精度阈值判定，事件历史在服务端 | monitor |
| diag 固件诊断 | DBG 文本台、黑匣子导出、原始字节监听、设备信息 | relay |
| calib 传感器校准 | 磁标定向导与判读 | diag |
| mavlink MAVLink 输出 | 把 AnoCom 翻译成 MAVLink 只读镜像给 QGC | relay |

关闭 monitor 后读线程不再切帧解码，串口字节直接聚合转发——这就是纯中转模式省 CPU 和延迟的来源。

## 界面

八个页面：总览、遥测波形、参数、传感器校准、频域与调参、记录与回放、固件诊断、设置。页面只是预设布局，实际内容由面板决定。

面板可以：

- **添加 / 移除**：「＋ 添加面板」选一个，或在编辑模式下点 ✕
- **拖动排序**：编辑模式下拖标题栏
- **拖动缩放**：编辑模式下拖右下角，12 列网格 × 6 档行高
- **弹出独立窗口**：点面板右上角 ⧉，面板变成单独一个窗口，可以拖到另一块屏幕

布局按页面存在浏览器里，改过就一直记住；「恢复默认」回到预设。深色、浅色、跟随系统三档主题；桌面、平板、手机竖屏、手机横屏都做过适配。

核心遥测面板：主飞行显示器（地平仪 + 航向带 + 速度带 + 高度带）、姿态 3D、飞行状态、执行器输出（上下摆角表、前后电机、差速、饱和告警）、遥控输入、IMU 六轴、目标与实际、速度矢量、GNSS、电源与压力。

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
| `/api/record/list` `/start` `/stop` `/replay` `/replay_stop` `/upload` `/download/{name}` | 记录回放 |
| `/api/dbg/enter` `/exit` `/cmd` `/log` `/clear` | DBG 控制台 |
| `/api/flash/stat` `/findseg` `/export` | 黑匣子 |
| `/api/hex/on` `/off` `/take` | 原始字节监听 |
| `/api/calib/wizard` `/step` `/state` `/reset` | 磁标定 |
| `/api/alarms` `/api/alarms/clear` | 报警 |
| `/api/raw` `/api/send` `/api/device_info` | 原始帧与设备信息 |
| `/ws` | 10 Hz 推送：状态、遥测、帧计数、报警、DBG 输出 |

模块没开时对应端点返回 403 并提示去哪开。

## 外部接入

LinkHub 运行期间串口被它独占，其他软件走 UDP：

| 接入方 | 配置 |
|---|---|
| 本机自研 GCS | `udp:19001@127.0.0.1:19000` |
| 本机匿名助手 | 本地端口 19003 → 目标 `127.0.0.1:19000` |
| 局域网匿名助手 | 本地端口 19002 → 目标 `<本机IP>:19000` |
| 原始帧广播 | `255.255.255.255:19002` |

端口从 19000 起连续四个，被占用时整体顺延；实际值看界面「外部接入方式」或 `/api/status`。

## 目录

```
linkhub/
  core.py       串口独占、帧切分解码、三路 UDP 分发、回程、时序缓冲、DBG 会话、记录回放
  modules.py    功能模块注册表与依赖校验
  server.py     REST + WebSocket + 静态前端，按模块挂载端点
  app.py        桌面窗口版（pywebview），关窗即停服务
  cli.py        命令行
  discovery.py  串口探测、本机地址、端口避让
  web/
    index.html      主界面（侧边导航 + 工作台）
    widget.html     独立窗口（只渲染一个面板）
    css/app.css     主题变量与响应式
    js/core.js      状态、WebSocket、主题、路由
    js/registry.js  面板注册表
    js/layout.js    工作台布局（增删、拖拽排序、缩放、弹窗）
    js/widgets/     20 个功能面板，每个一个文件
    js/views/       8 个页面的预设布局
```

新面板只要在 `js/widgets/` 加一个文件、在 `js/registry.js` 登记一行，界面里就能添加、能拖、能弹出窗口。

## 已知边界

- 串口只能有一个读者：LinkHub 运行时，匿名助手和 GCS 都不能直接开 COM。
- MAVLink 输出模块还没实现（当前只有 AnoCom 解析）。固件里 MAVLink 与 AnoCom 互斥，所以即使做也只能是只读镜像，不能用来控制飞控。
- 固件未开 `BFS_IMU_PROF` 时 0xF4 帧的六个耗时字段恒为 0；0xF5 链路诊断帧当前固件未发送，界面显示「未上报」。
- 电池电压为 0 表示没接采样，不是欠压（界面显示「未接」）。
