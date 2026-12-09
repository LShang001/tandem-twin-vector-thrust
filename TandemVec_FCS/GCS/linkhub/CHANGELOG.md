# LinkHub CHANGELOG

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