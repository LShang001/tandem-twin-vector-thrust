# LinkHub 机载网关与地面站

同一套 LinkHub 支持两种部署。地面站保留原来的桌面版、UART6 数传、AnoCom 或 MAVLink。机载网关使用香橙派直连 UART8，固定 4 000 000 baud、AnoCom、CH343 序列号，在局域网提供同一套网页。固件选 CoaxialVTVL_ICM45686_Unified。板上是否已有该功能须以运行回读为准。

调试版首次启动的配对码为 `123456`，升级保留自定义值。正式使用前请在服务主机打开「设置 → 功能模块 → 访问控制 → 修改服务端配对码」，换成其他六位数字。手机端「更换本设备配对码」只更新本机输入。默认码公开可知，仅限可信隔离网络。

## 安装

ARM64 Linux 使用用户级 systemd，需 Python 3.12、Node 22.19 或以上、psmisc。包内有 Web、三机型 SIL、共轴六自由度动态库和打包后的天枢引擎，无需桌面或 npm。可复用 ~/venvs/linkhub/bin/python。缺依赖时执行 setup-python，需要联网下载 Python 依赖。其余步骤可离线执行。

```bash
tar -xzf LinkHub-ARM64.tar.gz
cd LinkHub-ARM64
# 仅首次无环境时运行 bash linkhub-ctl setup-python
bash linkhub-ctl install
~/.local/bin/linkhub-ctl doctor
~/.local/bin/linkhub-ctl start
~/.local/bin/linkhub-ctl status
~/.local/bin/linkhub-ctl pair
```

多个 CH343 时在 install 后追加序列号。安装校验 SHA-256 清单、Python 入口、模型和 USB 身份，不打开串口。直连启动前须地面上锁，断开电机、舵机和点火负载，确认原程序已经释放设备。服务监听 IPv4 8095，允许本机与内网访问，浏览器打开 status 所列地址。只部署在可信隔离网络，HTTP 没有传输加密，禁止公网映射。

访问权限模式（1.0.0）：默认 `access_mode=paired` 保持原安全契约（局域网写入、台架和天枢要求配对码，模型密钥与配对管理仅本机，UDP 回程只绑回环，远程天枢只读）。外场需要手机免填配对码直接全功能操控时，可切换开放全权限模式：

- 运行中切换：`curl -X POST http://127.0.0.1:8095/api/config -H 'Content-Type: application/json' -d '{"access_mode":"open"}'`（立即生效并持久化）；浏览器「设置 → 功能模块 → 访问控制」下拉框也可切换。
- 命令行切换：`~/.local/bin/linkhub-ctl set-access open`（写配置）后 `~/.local/bin/linkhub-ctl restart`；恢复用 `set-access paired`。
- `open` 模式下：局域网全部 HTTP 接口免配对码；远程天枢直接使用本机完整工具组（10 组）与自动工具确认；UDP 回程口 `19001` 监听 `0.0.0.0` 并透传外部上行帧到 UART8。仍保留同源 Origin 检查、参数值包线校验与 HIL/板载读取运行互斥。

UDP 遥测发给外部电脑：机载网关默认不广播（省射频与信道开销），推荐在 `config.json` 配 `"udp_unicast_targets": ["电脑IP:端口"]`（或 `POST /api/config` 热更新），LinkHub 会把每帧聚合遥测同时单播到目标电脑（实测约 95 包/秒、约 10 KB/s），电脑端绑定该端口即可收流。天枢密钥除 `model-key` 文件外，也可在网页天枢供应商设置里勾选记住密钥：Linux 存于权限 0600 的独立 `keys.json`（不写进 `providers.json`），Windows 用 DPAPI。模块预设新增 `ultimate`（含全部 10 个模块与 MAVLink 14550 输出）；安装后 `config.json` 已保存 `modules` 列表时，重启优先沿用该列表。请勿让其他程序同时控制飞行器。

- 旧 LinkHub 在用时，可先执行 `linkhub-ctl use-mirror 19003` 再 start，端口取旧服务实际的本机助手 UDP 出口。镜像模式可监测、记录、回放、执行虚拟任务和天枢只读分析，不能操作实机。原站进入 DBG 时镜像停流。退出原站后，可从页面点「接入 UART8」进行本次直连。下次也要直连可执行 `linkhub-ctl use-usb`。切换启动配置不会主动复位飞控。
- 运行 `linkhub-ctl model-key` 在服务主机输入 DeepSeek 密钥，文件仅当前账户可读，地面安全时重启网关生效。其他模型在主机本地网页配置。远端天枢可选择已配置的模型、独立会话和已选日志。浏览器同源共享会话空间。模型调用可能把用户输入和已授权数据摘要发给供应商。局域网助手不具备实机控制、改参、批准硬件操作或管理供应商的权限。
- `linkhub-ctl logs` 查看运行日志。`enable` 与 `disable` 控制用户服务登录自启。无人登录即启动需要系统预先允许该账户 linger。更新时在新目录重新 install，完成地面检查后再 restart。回滚先 stop，再 rollback、doctor、start。配置与记录放在 ~/.config/linkhub-gateway/state，版本目录在 ~/.local/share/linkhub-gateway/releases。使用前将 ~/.local/bin 加入 PATH 或使用完整路径。

## 仿真和飞行边界

- 数字孪生中的模型、离线物理仿真、固件 SIL 和规划计算均不驱动物理引脚，也不会切换已连接飞控的输出许可。实时遥测页仅观察。连接飞控进行有禁输出保障的训练须使用 HIL 台架。
- 真遥控训练从 Serial1 获取真实接收机，严格 HIL 由 UART8 注入传感器和遥控。点击侧栏入口后先读模式，再选择目标、确认已物理隔离、确认复位。仅板端收到真实低档并上锁、日志空闲时可切换。确认目标模式、输出禁能和启动标志已清除后才允许仿真。飞行中不能切换。
- 停止时核对上锁回执。退出注入后仍然是台架模式。HIL 的物理输出保护依靠软件，复位或断电重启后可能返回飞行模式，物理隔离必须保持。网页断链会触发停止流程。远端操作者无法覆盖飞手的 CH10 授权和失联保护。
- 航点库是地面草案。任务飞行需单独确认并由飞手建立有效定位和稳定悬停。UART8 与 UART6 共用一个任务执行器，不允许多个地面站同时下发控制。USB 直连使用 AnoCom。MAVLink 2 的原生串口任务仍走 UART6。飞行前须逐项完成断动力、系留、限高验证。
