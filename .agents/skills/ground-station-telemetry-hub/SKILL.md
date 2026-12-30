---
name: "ground-station-telemetry-hub"
description: "Use when 验证或改进 LinkHub 串口转发、波形、录放、机身摇杆、航点与返航、单镜像 HIL 与真遥控台架。"
---

## When to Use

- 在 Windows 本机搭或改「设备串口 ↔ 本机地面站」的链路中枢：串口独占、UDP 多路分发、实时监控/参数/记录/分析面板，并且要与已有地面站并存（不抢串口、不改宿主配置）。
- 典型触发：新增或重构中转脚本；把单页监控扩成面板系统；给中转加模式切换（纯中转 / 监控 / 全功能）；加 MAVLink 之类只读镜像输出；排查 Windows 下 UDP 转发被 10054 打断；改遥测统计指标口径。
- 不适用：固件侧串口丢帧/中断问题（属嵌入式侧）；纯前端视觉美化；与链路无关的算法工作。

## Prerequisites

- 先确认串口归属：谁持串口、其余消费者走哪几个 UDP 端口（本工作区实现＝LinkHub 持串口 + 三路 UDP 分发）。
- 当前入口在 `TandemVec_FCS/GCS/linkhub/`。桌面主线为 `desktop/src-tauri` 和 Python 服务，核对 `modules.py`、`core.py`、`server.py`、`web/js/core.js`。任务控制再读固件 AGENTS、`FlightMission.h`、PROTOCOL-001 的局部任务扩展及 `docs/memory/2026-12-29-机身摇杆与自动返航HIL验收.md`。
- 自测条件：能起本地测试服务、能开浏览器看控制台、能查端口与串口占用。
- 回归先隔离 APPDATA、配置和输出目录，端口由系统分配。模拟串口与真实串口分别验收，保存测试时所用源和版本。

## Procedure

1. 模块先行：把功能拆成模块注册表（relay 必需，monitor / params / record / analysis / alarm / diag / calib / mavlink 可选），启用时校验依赖，缺依赖直接拒绝并说明原因；服务端给出能力自描述端点（`/api/caps`），前端按能力挂载，不写死功能清单。
2. 在模块之上做模式预设：relay-only（只搬字节，不切帧、不解码、不存历史）、monitor（中转 + 监控 + 参数 + 报警）、full（全开）。预设只决定启用哪些模块，不改链路实现。
3. 链路层：串口只开一次并独占；收发 socket 拆成两个（见 Pitfalls 1）；分发与回程用固定端口对。
4. 时序数据按通道定长缓冲（如每通道 2 万点），统计与频谱在缓冲上算，不落全量历史；记录与回放单独走文件。
5. 前端按「页面＝预设布局、面板＝自由网格项」建模：细网格（桌面 36 列×30px 行）+ 基准单位存尺寸（宽 12=整行、高 132px=1），换屏按比例换算；拖标题栏移动、拖右/下边缘与右下角缩放常驻可用（不进编辑模式），✕ 隐藏 + 「面板」菜单按需启用，布局按页持久化。默认布局按屏形分四套（桌面/平板竖/平板横/手机）并按屏高等比缩放铺满一屏，压缩时守住每面板最小高度不裁内容。触屏抓手 ≥44px、缩放手柄放卡片内侧（缝隙里的手指摸不准）。
6. 数值口径（峰因素、RMS、峰峰值、主频、频带占比）只在服务端实现一份，CLI 与 REST/WS 共用，避免前后端各算一套。
7. 改完跑最小验收集（见 Verification），停掉自己拉起的测试服务并确认串口真释放，再提交。

## Pitfalls

1. Windows UDP 10054（WSAECONNRESET）：同一个 socket 既发又收时，对端未监听会回 ICMP 端口不可达，recv 抛 10054 把转发打断。修法是收发拆成两个独立 socket（发用一个、收用一个），不要靠 try/except 吞异常糊过去。已落到 `tools/anocom_udp_relay.py`（commit 06138e15 核验：收发拆两个 socket，规避 Windows ICMP 10054）。
2. 峰值类指标必须取 max(|vmin|, |vmax|)，不能只取 vmax：整体为负或被 0 截顶的信号会算出 0 或明显偏小（实测 pitch_deg 全负、vmax=0 时峰因素＝0）。修正后自测：正弦 1.411、方波 1.0、偏置全负信号 1.052。
3. 缺失数据不等于超限：电池电压 0 V 是没接采样，阈值逻辑会误报欠压并标红。必须区分「无数据」与「超限」，无数据不告警。
4. 窄屏下多列网格（如 12 列）会把面板标题压成竖排文字，需按视口降级为单列。
5. 「服务已停」不等于「串口已释放」：netstat 查不到监听端口不代表串口句柄已放掉。必须拿到肯定证据（释放复查为真、或再次打开成功）才能报已释放；本轮实测停掉测试服务后 netstat 已空但串口释放复查返回 False，原因未定位，再遇到先查占用者。
6. diag 模块进 DBG 后固件会停发遥测，其他面板会看似断流；启用前要说明这一副作用，别当成链路故障排查。
7. 提交核验不能只看 commit 成功：用 `git show HEAD --stat` 确认目标文件与关键改动真进去（本轮 56 文件 / 7092 行）。
8. 桌面壳（pywebview/WebView2）与浏览器是同一套前端同一个服务，"两边不一样"先查两件事：窗口宽度触发了不同屏形布局（正常），以及 WebView2 缓存了旧 JS/CSS。无构建 ES 模块文件名不带版本号，必须给静态响应加 `Cache-Control: no-cache`（带 ETag 回源校验，没变 304），否则桌面窗永远旧、浏览器永远新。
9. WScript 读 .vbs 默认按 ANSI：UTF-8 无 BOM 或 ASCII 写入会把中文路径读成 `???`，`sh.CurrentDirectory` 报 8007007B 并弹错误框静默中止，看起来像"启动器坏了"。含中文的 .vbs 必须存 UTF-16 LE 带 BOM（pwsh `Set-Content -Encoding Unicode`）；VBS 里双引号用 Chr(34) 拼，单引号不需要转义。
10. 本机实测 pythonw.exe / pyw.exe 在标准句柄为 NULL（真无控制台，如 wscript 拉起）时起不来，连 `-S -c` 最小脚本都静默退出；有控制台或重定向句柄才正常。无控制台启动器的可行做法：隐藏 cmd（窗口样式 0）提供句柄并把输出重定向到日志，`sh.Run "cmd /c pyw -3.12 -m linkhub.app >> log 2>&1", 0, False`；用户只看到 WebView 窗口。配套：pythonw 下 sys.stdout/stderr 为 None，所有 print 必须-guard，报错改弹 MessageBox。
11. 实时波形走 `wave_sub` 增量，低频 `tick` 仅作快照。订阅按可见通道合并，按源代号在切串口、定位、退出回放时清空游标。按时间桶保留极值和断档，平滑只作用于显示。禁止用总重绘次数代替样本推进率。帧率、最近样本年龄、主线程用时分别测，GPU 进程 CPU 用时不能当 GPU 使用率。
12. 桌面壳"文字不能框选"先查壳配置再怀疑前端：pywebview `text_select=False` 会全局禁选，且它只在 `debug=True` 时开右键菜单（`AreDefaultContextMenusEnabled = _state['debug']`）；配 `webview.settings['OPEN_DEVTOOLS_IN_DEBUG']=False` 可只要菜单/F12 不自动弹 devtools 窗。Tauri/wry 默认也关右键菜单，需 `with_webview` 拿 `platform.controller().CoreWebView2().Settings()` 显式 `SetAreDefaultContextMenusEnabled(true)`；注意 `AreBrowserAcceleratorKeysEnabled` 不在 `ICoreWebView2Settings` 上（编译报 E0599），别写。
13. Tauri 壳管 Python 子进程：`frontendDist` 相对 **src-tauri** 解析（web 在上一级的上一级就写 `../../web`）；子进程 stdout/stderr 必须接管道（NULL 句柄下 Python 起不来，见 Pitfall 10），`creation_flags(CREATE_NO_WINDOW)` 去黑窗；关窗先通过本机 `/api/shutdown` 关闭 CSV 录制和链路，等待子进程自行退出，超时再终止。发行包可用 `--offline` 和隔离的 AppData 验证窗口、服务版本、关窗后进程退出及端口释放。串口释放须在实际连接过设备的验证中确认可重新打开。根仓库 `.gitignore` 的 `*.lock` 会挡 Cargo.lock，二进制应用要在子目录 `.gitignore` 写 `!src-tauri/Cargo.lock` 并 `git add -f`。
14. 验证 WebView2 右键菜单不能用主窗 printwindow/截图：菜单是独立弹窗 HWND，主窗捕获不到，会误判"菜单没开"。用全屏 OCR（scope=desktop）查「复制」；验证框选复制用 Ctrl+A→Ctrl+C 后读系统剪贴板（ctypes 必须设 `GetClipboardData.restype=c_void_p`、`GlobalLock.restype/argtypes=c_void_p`，否则 64 位句柄被截断访问违规）。
15. 监控面板"一直在刷新/闪"先查更新路径：10Hz tick 里整块 `innerHTML=` 重建（链路/状态格/告警表）是主因，改为骨架建一次 + tick 只写变化节点；值节点用缓存写（内容字符串没变就零 DOM 写入）。验收用 MutationObserver 数骨架容器的 childList 重建次数＝0。另：整页滚动 + `body{overflow-x:hidden}` 会让 `position:sticky` 失效（body 变成不滚动的滚动容器），侧栏/顶栏跟着滚；正解是应用壳——body 固定高、只有内容区 `overflow-y:auto`。
16. 全局界面缩放用 CSS `zoom` 挂根节点（Chromium/WebView2 原生，容器查询与断点跟着重排），但指针坐标是视觉像素、网格/行高是 zoom 后 CSS 像素：拖拽 resize、边缘滚屏的像素差必须除 zoom；屏形宽高比要把 zoom 后宽度换算回物理视口同坐标系。flex 图例 `flex:1`（basis 0）宁可溢出不换行会压到相邻控件上，改 `flex:1 1 auto` 整块换行。
17. "未上报"占位要先查源帧在不在流里：用 `/api/functions` 的实测帧计数判定（本工程实飞构建不发 0xF4 IMU 健康 / 0xF5 链路诊断，只有诊断构建发）；源帧缺失的状态位直接隐藏，不拿"未上报"占位误导用户以为链路坏了。

## Verification

- 模式往返：full → relay-only → full 各跑一次，记录帧率与启用模块数（本轮：relay-only 499 fps 仍正常转发、full 541 fps / 8 模块）。
- 指标口径自测：构造已知波形验证统计实现（正弦峰因素≈1.414、方波≈1.0、整体为负的偏置信号应大于 0 且接近 1）。
- 前端：全部页面 + 独立窗口 + 手机视口，控制台零报错、零横向溢出。
- 布局：桌面 / 平板竖 / 平板横 / 手机各档实测「短内容面板 scrollHeight−clientHeight ≤2」（列表型面板本就该滚动，不算裁切）、首屏面板数、页高≈视口高；拖拽后顺序与尺寸持久化、✕ 隐藏→菜单恢复闭环各跑一遍。
- 曲线：单通道看刻度与平滑、多通道看归一化与包络；关平滑应回到原始跳变（证明平滑只影响显示）。
- 波形回归运行 `py -3.12 TandemVec_FCS/GCS/linkhub/tests/check_wave_controls.py`，覆盖横轴、分轨纵轴、拖动、冻结和退订。用已录数据检查横竖屏，取曲线有效绘图区的样本，排除刻度标签。
- 录放回归对照 `test_record_replay.py`、`test_wave_stream.py`。用独立 pyulog 对照接收帧计数和各主题时间。地面 ULog 保存已解码主题，CSV 为限频快照，MAVLink tlog 存原帧。板载 PWM 是微秒，0x20 是 0.01% 原始输出值。氧压单独放液体火箭选装面板。
- 任务飞行先用 Git Bash 从仓库根运行 `bash TandemVec_FCS/GCS/linkhub/build_twin_sil.sh`，再执行 `py -3.12 TandemVec_FCS/GCS/linkhub/tests/check_mission.py` 和 `py -3.12 -m unittest discover -s TandemVec_FCS/GCS/linkhub/tests -p test_mission.py`。检查实际执行数量与跳过数，覆盖切页失焦、超时、实体动杆和撤销授权。普通监测和回放保持只读。天枢可申请一次指定航线和结束返航，经人核对后由前台任务页接手。模型不产生连续杆量或后台心跳。
- 机身摇杆从非零航向开始验证。v3 的前、右、上由飞控旋转，地图、目标和反馈为北、东、上。机头朝东时前推应东移，右推应南移。核对双指分轴回中、航向不可用及旧固件拒绝。用 HIL 原始轨迹按 `tools/hil/README.md` 的 `--replay-csv` 与 `--expect-body` 复核模型真值，单看返航成功会漏掉错轴。
- 返航要区分真实起飞点、授权悬停点和地图参考点。检查刹停、绕行净空、持续驻留、交还定点以及失联退出。逐次报告 UART6 回执、遥测坏帧、注入丢弃、板端原因与模型误差。用户明确授权后才可烧录。分清宿主仿真、真板 HIL 和实飞。
- 单镜像见仓库根的 `tools/hil/README.md`。先核对共轴 ICM-45686、设备序列号和断开的电机、舵机、点火负载。查 `runmode`，启动模式和当前是否注入是两个量。只有本机操作者确认、上锁、真实低油门及 CH5/6/8 低档持续 300 ms、无录制与传输才可复位。失联填充值不算。无有效 RC 时做宿主回归和只读检查，禁止代发确认或改寄存器绕过门控。
- 台架 0x86 同拍监控由 USB 所在电脑负责。按说明跑 `check_unified_monitor.py` 及 `check_hil_monitor.py`，检查自动链的 Serial8 注入、真遥控链的 Serial1 接收、失效清空、原频 ULog 与 CSV、波形和三维回放。区分模拟观测、飞控估计、模型真值及真实电源。不要另开串口、转发到实机或把虚拟百分比当作 PWM。核对上锁、输出计数和停止回执。停止注入仍在台架模式，退出须复位并重新确认低档。
- 排查 ELRS 分别记录会话的接收帧、串口发送计数、空口质量和发射机传感器列表。串口计数增加不能证明遥控器已正确显示。
- 发行包使用 `desktop/build-windows.ps1`，验证其内置服务支持 `--offline`，核对打包后的页面、三机型 SIL、记录与启动/退出。源码服务通过不等于打包产物通过。
- 提交核验：`git show HEAD --stat` 能看到目标文件与关键改动，文件数与行数与自报一致。
- 收尾：记录并停掉自己拉起的测试服务 PID，复查端口与串口释放；未拿到肯定结果就如实写未释放，不写成已释放。
