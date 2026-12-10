# LinkHub CHANGELOG

## 桌面 0.3.9（2026-12-11）

- 自动布局按卡片实际内容测量多个尺寸，再搜索紧凑的二维排布。示波器控件可换行，窄地图的离线刻度按文本宽度避让。
- 增加基于本地实录 CSV 的新旧布局对照脚本，并验证桌面和平板横竖屏。

## 桌面 0.3.8（2026-12-11）

- 将面板、自动布局、锁定和缩放移到侧栏，工作区从首张卡片开始。
- 自动布局支持平板竖屏双列，数据卡按内容收高，卡片间沿可复用列边界填充。

## 桌面 0.3.7（2026-12-11）

- 工作台可按当前可用宽高一键排列已显示面板，支持撤销，结果按页面与屏形保存。
- 姿态 3D 的触屏横拖和松手惯性跟随手指方向。

## 0.6.0（2026-12-11）

- 串口可选择 AnoCom 或 MAVLink。MAVLink v1/v2 输入可同时生成匿名遥测，并在 MAVLink 出口转发原帧。切换沿用 UDP 端口，打开新串口失败时尝试恢复原链路。
- MAVLink 原帧回程默认关闭，启用后接收本机及明确配置的固定目标发来的完整数据报。两种协议各自的参数、任务和专有命令保留原协议语义。
- 并发保存不同布局或设置时保留各自修改。配置保存失败时保留旧文件，界面提示同步失败并保留本机布局。
- 服务端与插件测试使用独立配置和自动分配的回环端口。双协议集成回归使用模拟串口与真实回环 UDP。

## 0.5.2（2026-12-10）

### 布局按屏幕档位同步（实测缺陷）
- 云同步原来只按页名存一份：桌面 72 列的摆法被平板 24 列、手机 12 列直接套用，窄屏上 PFD 等面板被挤到 200px 宽、标题与数值被裁（平板竖屏 720×1152 实测 3 列挤爆）。
- 存档改按「页 + 网格档位」分键（`overview@72` / `overview@24` / `overview@12`），桌面与平板各存一份、互不覆盖；前端只采纳与当前档位一致的存档，本地存档也校验档位（旋屏残留自动作废）。
- 实测：桌面拖拽 → `overview@72`（9 面板），平板竖 → `overview@24`（5 面板，最窄 339px、无标题裁切），两份并存。

## 0.5.1（2026-12-10）

### MAVLink 出口可靠性（实测边界后修）
- **断链不再发假数据**：2 秒没有 AnoCom 帧就只发 HEARTBEAT 并置 system_status=CRITICAL，姿态/IMU/位置/电压全部停发——原来会继续发 0 值姿态，地面站会当成真实读数。面板同步显示「链路中断（只发心跳）」。
- **数值清洗**：NaN/Inf 一律按缺失处理（原来会原样编码，QGC 仪表会乱跳或报错）；经纬度限 ±90/±180、高度与速度钳在 int32、电压限 uint16、卫星数限 uint8、IMU 钳 int16。
- **角度归一化**：航向归一 [-π,π]，滚转/俯仰钳 ±π（999° 原来会编成 17.4 rad）。
- **端口占用真检测**：去掉 SO_REUSEADDR —— Windows 下它允许两个 socket 绑同端口但只把包交给其中一个，会造成"绑成功却收不到心跳、一个包不发"的静默故障。现在被占即顺延并写回配置。
- **HOME_POSITION 降频**：10Hz → 1Hz（规范建议），四元数固定单位值（原来用当前姿态，会随飞行变化）；起飞点校验经纬度合法性（0/0 与越界不当 home）。
- **时间基准**：time_boot_ms 改用启动后毫秒（原来用 epoch），RAW_IMU/GPS_RAW_INT 的 time_usec 改 uint64 不再截断。
- **STATUSTEXT**：解锁/模式/链路通断变化时上报，QGC 消息栏可见。
- 收包限流（单拍最多 32 包，客户端灌包不饿死发送节拍）；编码错误保留最近 5 条；出口启停加锁。
- **换串口不掉地面站**：重连只换数据源（`set_core`），保留客户端表/端口/计数；原来走 stop+start 会把已连上的 QGC 全丢掉，要等它下一次心跳才恢复。

### 测试
- `test_mavlink_out.py` 增至 14 项，新增边界回归：断链只发心跳且标 CRITICAL、NaN/Inf 清洗与 999° 归一、端口被占真顺延。全套 34/34 绿。

## 0.5.0（2026-12-10）

### MAVLink 出口（新）
- `mavlink_out.py`：以飞控身份（sysid=1/compid=1）把 AnoCom 解码遥测翻译成 MAVLink v2，UDP 单播给学到的地面站；QGC/Mission Planner 连 `udp:<本机IP>:14550` 即见飞控。
- 消息：HEARTBEAT 1Hz、SYS_STATUS 1Hz、GPS_RAW_INT 1Hz、VFR_HUD 2Hz、GLOBAL_POSITION_INT 5Hz、RC_CHANNELS 5Hz、ATTITUDE/RAW_IMU 10Hz、HOME_POSITION（首个 3D 定位后）。
- 单位按 MAVLink 原生口径：度→rad、m→mm、m/s→cm/s、航向→cdeg、加速度→mG、角速度→mrad/s、电压→mV、电流→cA；AnoCom fix 0–6 与 GPS_FIX_TYPE 同构直通。
- 端口占用自动顺延（14550→14559）并写回配置；客户端 30s 无包自动剔除；逐消息编码失败只记错不哑整拍。
- 端点 `GET /api/mavlink`、`POST /api/mavlink/config`、`POST /api/mavlink/restart`；CLI `mavlink`；面板「MAVLink 出口」带客户端列表、逐消息计数、一键复制连接串。
- 只读镜像：不转发任何控制指令到串口；只响应 TIMESYNC/PING。
- 模块依赖修正：`mavlink` 依赖 `monitor`（原来写 relay，会开了却没数据可译）。

### 测试
- `tests/test_mavlink_out.py` 11 项：用 pymavlink 反向解析实发字节，逐消息核对机型/解锁位、rad 换算、位置 mm/cdeg、电压 mV/cA、fix_type 直通、RC 通道、VFR_HUD 油门均值、HOME 锁定、发送频率与客户端学习。全套 31/31 绿。

## 0.4.0（2026-12-10）

### 架构
- 插件层 `plugins.py`：三层发现（builtin 适配器 / 仓库 `plugins/` / 用户目录 `%APPDATA%\UniGNC\linkhub\plugins\`）、统一 MANIFEST、启停持久化、`needs` 依赖校验（缺依赖 403）、模块开关联动禁启/回启、坏插件隔离。
- 新端点：`/api/plugins`、`/api/plugins/{id}/enable|disable`、`/api/widgets`（内置扫目录+插件面板）、`/api/ext/{id}/{sub}`（插件接口分发）、`/api/layout`（布局跨设备同步）、`/api/link/doc`（接入自检）、`/api/pairing`（配对码，仅回环）。
- 面板运行时发现：丢一个 `web/js/widgets/*.js` 或插件目录即出现在面板菜单，不改注册表。
- CLI 新增 `plugins`、`ext`、全局 `--code`（远端写保护配对码）。
- 示例插件 `plugins/hello/`（echo/sum + 面板）证明丢目录即扩展。

### 链路可靠性
- 串口断链自动重连：读线程驱动异常不再退出，0.5s 起退避翻倍封顶 8s 重开；`status.link_state`（ok/stalled/reconnecting/down）+ `reconnects` 计数 + 报警事件；顶栏灯黄「重连中」。
- 逐子网定向广播：除受限广播外按本机各 IPv4 子网发定向广播（30s 刷新），不受接口 metric 选路影响。
- 各 UDP 目标发送计数 `status.udp_tx`（local/assistant/broadcast/directed:<ip>，pkts/bytes/err）。
- 端口粘性：重启优先沿用上次端口块；只校验 cmd 收包口空闲（assistant 口被助手绑定属正常），修复重启整组顺延导致助手配置失配。
- 服务日志轮转：`%APPDATA%\UniGNC\linkhub\service.log` 5MB×3。

### 安全
- 非回环写保护：局域网来源的 POST/PUT/DELETE `/api/*` 需 `X-LinkHub-Code` 配对码（6 位，设置页本机可见/可复制/可开关）；回环与读操作豁免。

### 界面
- 命令面板 Ctrl+K、Ctrl+1…8 切页、? 快捷键表、Esc 统一关弹层；首跑引导；顶栏链路灯+链路诊断弹层（重连/探测/端口一览）。
- 示波器级实时波形 `scope.js`：叠加/分轨、每通道垂直档位与 AC 耦合、时基档位、RUN/HOLD/SINGLE、边沿触发、数字余晖、十字光标与 Shift 选区 Δt/Δv、测量行、数学通道、PNG/CSV 导出、状态持久化。
- 姿态 3D 高级化：轨道相机惯性/easing/四预设视角、金属渐变面片、俯仰梯、航向刻度带、导航灯、油门羽流与差速亮度、接触阴影随高度。
- 新面板：三维轨迹（Catmull-Rom 轨迹带/双层网格雾/home 标记/gizmo/色标）、GNSS 地图（OSM/Esri 影像+离线降级 graticule）。
- 细粒度布局：桌面 72 列×15px、平板 48/24、手机 12；全局缩放 5% 步进；平板横竖屏专门默认布局（iQOO Pad Pro 8.8"）；挂载后一屏自检只作用于未保存默认布局（修纵向拉伸被回改）。
- 双主题专项：对比度（--dim 4.65/5.1:1）、浅色示波器 12 色序列、开关/滚动条/斑马纹/焦点态、PFD 浅色沙色地面带；修 att3d 软阴影坐标缺陷、imu 六轴同色根因、map gratStep 方向反、视角按钮压航向带。
- 链路面板：链路状态/重连次数/各路发送计数行；助手配置一键复制（绑定口/远端/整段）。
- 设置页：插件管理区 + 写保护开关与配对码。

### 测试
- `tests/test_plugins.py` 7 项（发现/启停/依赖/ext/清单/caps）。
- `tests/test_core.py`：切帧黄金向量 6 项、断链重连、双消费者广播分发。
- `tests/test_server_contract.py`：caps 新端点、布局往返、配对码回环限制、写保护判定矩阵、模块 gating。

### 文档
- README：外部接入表按 live 语义重写（bind/remote 方向 + 实测端口）、架构与扩展章节、CLI/API/目录同步。

## 0.3.0

- 模块化 Web 监控面板、模块开关与运行模式预设、多窗口自由组合、Tauri/pywebview 双壳、CLI 18 子命令、`/api/caps` 能力自描述。
