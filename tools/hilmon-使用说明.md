# hilmon 使用说明

飞控 UART8（USB-C 调试口）的命令行工具，覆盖 NAVP 打点监视、DBG 控制台、AnoCom 参数与变量三类操作。

## 1. 定位与前置条件

| 项 | 值 |
|---|---|
| 板子串口 | 荣耀机 COM13（板载 CH343，UART8，4000000 8N1） |
| 固件要求 | `CoaxialVTVL_ICM45686_Dbg`：`BFS_DBG_USB_SERIAL8` + `BFS_ANOCOM_ON_USB` |
| 二进制 | 荣耀机 `C:\Users\12631\hilmon\hilmon.exe`；源码在仓库 `tmp/rust-hil/` |
| 调用方式 | 本机 `ssh magicbook <hilmon 命令>`，即用即走，无常驻进程 |

两条通路的分工：

- **DBG 控制台**：收 `DBG\n` 进命令模式，命令回显与打印同口。可读全部诊断命令（health/tasks/param/vars/i2cscan/magcal/ubxstat/ekfbias/flash/…）。
- **AnoCom 参数链路**：`0xE0` 参数读写、`0xF3` 变量清单。只走上行，下行遥测仍只在 Serial6，不会把 USB 刷满。

固件没编译上述宏时的表现：发 `DBG` 无 banner、AnoCom 命令收不到应答。两者互不替代。

## 2. monitor：NAVP 导航打点

固件每 2 秒往 Serial8 打一行 `[NAVP]`，含各分段耗时桶、ZUPT 计数与偏差。monitor 解析该流并统计。

```powershell
hilmon monitor --port COM13 --seconds 10
hilmon monitor --port COM13 --seconds 60 --threshold-us 2500
hilmon monitor --port COM13 --seconds 10 --json      # 机器可读，供脚本对拍
```

输出样例：

```
hilmon 0.1.0  COM13 @ 4000000
窗口 10.0s  字节=2226  行=6  NAVP=5
打点间隔 ms: 均值 1999.983 最小 1999.657 最大 2000.243（周期 2000，期望 6 次，实收 5）
total_avg_us: 均值 2244 最小 2234 最大 2248
total_max_us: 均值 2948 峰值 3021
total_cnt: 均值 400（每桶计数，正常应接近主循环频率×2s）
超过 2500 us 的打点: 0/5
最近一桶分段 avg: geo_avg=37 mech_avg=13 lin_avg=170 cov_avg=1053 ...
  zf=34 zr=0 zs=0 zres_max=0 zscale_avg=1
```

判读（基线为共轴台架静止、2026-12-05 实测）：

| 字段 | 正常 | 异常时的含义 |
|---|---|---|
| 打点间隔均值 | 2000 ± 1 ms | 系统性偏大＝导航任务被抢占；忽大忽小＝打印本身扰动 |
| 期望次数 vs 实收 | 相等 | 实收少＝串口丢字节或窗口截断 |
| total_avg_us | 2234–2253 | > 4000 说明导航负担重，查 EKF 观测数量与磁融合 |
| total_max_us | < 5000 | 超过主循环周期＝单拍超时，先看 cov（协方差传播）与 aid（观测更新）桶 |
| 超阈值计数 | 0 | 连续非零要查具体分段 |
| zf / zr / zs | 静止时 zf 增长、zr=0 | zr 增长＝ZUPT 残差门过紧或振动变大 |
| zres_max | 0.000–0.002 | 明显增大＝静止判定与实际运动不符 |
| total_cnt | 400（200Hz×2s） | 偏离＝主循环频率变化 |

注意：NAVP 打印本身耗时数百微秒，会污染正在测量的节拍。**做时序定量验收要关掉周期打印**（`navprof` 单次查询），不能拿 monitor 的 total_max 当控制周期上界结论。

## 3. dbg：DBG 控制台

```powershell
hilmon dbg --port COM13 health
hilmon dbg --port COM13 tasks ver
hilmon dbg --port COM13 "vars list"        # 含空格的命令必须整体作为一个参数
hilmon dbg --port COM13 "param get 0" "i2cscan" "magcal"
```

多词命令的引号在 Windows 下容易丢。本机经 SSH 调用时用 PowerShell 传参或 base64 包裹，别直接拼 `cmd /c "..."`。

2026-12-05 起两条时序保护（固件 `communication.cpp` / `ano_vars.cpp`）：

- `vars list` 改为分片输出：固件每拍最多发 64 行（约 1.6 KB），134 行 3 拍发完。期间若发新命令会立即中断列表、优先响应交互。这样单拍不再一次性格式化 3.4 KB。
- 解锁状态下 `flash`、`magcal`、`i2cscan`、`ubxcfg`、`param set` 直接拒绝，返回「已解锁，拒绝执行」。飞行中可用的只剩只读低开销命令。
- 解锁状态下三个 DBG 入口（Serial6 / Serial8 / MAVLink 转义）全部拒绝，已进 DBG 的在解锁瞬间自动退出并恢复遥测。

统计改为按需采集（2026-12-05）：默认全部关闭，飞行时零统计开销。开关命令：

```
prof                  # 查看状态：prof task=off nav=off
prof on / prof off    # 任务耗时统计（tasks 命令自动开启）
prof nav on / prof nav off   # 导航分段统计 + 每 2s 的 [NAVP] 周期打印
```

关闭态下 `health` 会明确提示「统计关闭」而不是打印恒 0 读数；`max_pass_us` 无条件维护，任何状态都可用。

### health 判读

```
[DBG] veh=CoaxialVTVL mode=0 unlock=0 uptime_s=12
[DBG] loop cpu_permille=446 max_pass_us=3265 win_s=10
[DBG] imu state=0 flags=0x0 rate=1600.0Hz cal=1 caln=4000 ... drop=0.00s
[DBG] gnss fix=0 sv=0 hacc_m=-1.00 age_ms=124 pvt=91 eoe=91 q=0 qovf=0
[DBG] ekf rpy_deg=-0.09/-0.83/151.60 ... fake_origin=1 conv=1 conv_s=7.9 pos_sig=0.03 vel_sig=0.05 tilt_sig=0.53
[DBG] baro_obs samples=1165 sample_age_ms=9 read=0 attempts=207 fused=0 rejected=207
```

| 字段 | 判据 |
|---|---|
| `veh` | 必须是当前烧录的机型，刷错机型第一行就能发现 |
| `unlock` | 台架恒为 0；非 0 先断动力 |
| `cpu_permille` | 446 ≈ 44.6%，余量一半；> 800 说明任务超载 |
| `max_pass_us` | 3265，应小于主循环周期 5000 |
| `imu rate` | 1600Hz 是 ICM-45686 的 ODR 正本；`drop=0` 表示无丢帧 |
| `gnss fix/sv` | 台架无天线时 fix=0、sv=0 属正常；`hacc=-1` 是无效值 |
| `ekf conv` | 1＝已收敛；`conv_s` 是收敛耗时；pos/vel_sig 看量级稳定性 |
| `baro_obs fused=0 rejected=207` | 气压观测全拒，台架地面高度与 EKF 预期不符时属正常；飞行前要复查 |

### tasks 判读

```
[DBG] 名称         名义Hz 实际Hz 平均us 最大us ... 迟到 丢执行 负荷%
[DBG] Navigation  200   182   2184   3059   ...   1    8    39.9
```

- **DBG 模式下实际 Hz 会低于名义值**（打印与命令回显扰动调度），这不是故障；退出 DBG 后恢复。
- 迟到/丢执行在 DBG 模式下必然增长，只有退出 DBG、静止窗口内采一次 tasks 才能当调度判据。
- 负荷% 是单任务 CPU 占比，Navigation 约 40% 符合实测基线。

### 3.0 端口与批量取值

```powershell
hilmon dbg "health"                  # 不给 --port：自动扫描找能进 DBG 的串口（约 7 秒）
hilmon dbg --port COM13 "health"     # 显式指定端口，快，适合已知端口的日常使用
hilmon dbg "vars dump"               # 一次拿全部变量的当前值（名称=值，134 条约 245 ms）
```

- 自动扫描会逐个打开系统串口、发 `DBG\n` 试响应，命中后补发 `exit` 不留调试态；扫不到会报错并提示显式给 `--port`。
- `vars dump` 与 `vars list` 共用分片机制，dump 每拍 32 行。逐条 `vars get` 要 134 × 62 ms ≈ 8 秒，dump 一次 245 ms，快 34 倍。

### 3.0 版本与复位排查

```powershell
hilmon dbg --port COM13 "ver"        # 含编译时间戳 build=Dec  5 2026 14:16:56
hilmon dbg --port COM13 "rstcause"   # 上次复位源：上电 / 欠压 / 引脚 / 软件 / 看门狗
```

- `ver` 的 build 时间戳用来区分烧的是哪一版，不必再靠猜。
- `rstcause` 读 `RCC->RSR`，读完置 RMVF 清标志，所以每次复位后读一次得到的就是这次的原因。
- 实测：烧录后读到 `0x0`（标志已被清空）；执行 `reset` 软复位后读到 `0x1460000`，标志正常。

### 3.1 session：常驻会话（连续多条命令）

```powershell
hilmon session --port COM13                     # 交互：逐行输入，quit/exit 退出
"health`ntasks`nvars list`nquit`n" | hilmon session --port COM13   # 管道批量
```

- 串口只打开一次、只进一次 DBG，省掉每次 `dbg` 调用的打开与握手开销。
- 实测：`dbg` 单条 159 ms（`vars list` 223 ms）；`session` 连续 15 条 62 ms/条。命令越密集收益越大，1–2 条时用 `dbg` 更直接。
- 输出格式与 `dbg` 一致，可直接管道给 `Select-String`。
- **不会忘记关**：默认 5 分钟无输入自动退出并恢复遥测，`--idle-timeout <秒>` 可调（0 表示不限）。三条退出路径（quit/exit、stdin EOF、空闲超时）都会向固件补发 `exit`。
- **固件侧还有一道兜底**：DBG 模式下 10 分钟无任何命令输入也会自动退出（`BFS_DBG_IDLE_TIMEOUT_MS`）。即使上位机崩溃、窗口被强杀或线被拔掉，板子也不会一直停在调试态——这一条不依赖上位机是否正常工作。

## 4. anocom：参数与变量

```powershell
hilmon anocom --port COM13 params              # 参数条数
hilmon anocom --port COM13 param-info 0        # ID → 名称/类型
hilmon anocom --port COM13 param-get 0         # 读当前值
hilmon anocom --port COM13 param-set 0 4.25    # 写并读回验证
hilmon anocom --port COM13 vars                # 变量条数
hilmon anocom --port COM13 var-info 12         # 变量信息
```

输出样例：

```
param_count=193
param id=0 type=8 name=att_roll.kp
param id=0 value=4.250000
param id=0 write_ok target=4.250000 readback=4.250000
var_count=134
var id=12 type=0 name=m_ff_x
```

判读：

| 输出 | 含义 |
|---|---|
| `type=8` | float（AnoDataType 的 ANO_FLOAT） |
| `type=0` | uint8 |
| `write_ok` + `readback` 一致 | 写入真正落进注册表 |
| `write_MISMATCH` | 固件拒绝（只读或类型不符），值未变 |
| 3 次重试仍无应答 | 固件没编译 `BFS_ANOCOM_ON_USB`，或端口选错 |

写入语义：**下一拍生效**；重启回编译默认，除非先 `param save` 写进 Flash（见 §3.0 参数持久化）。写飞行相关参数前先确认板子未解锁、无动力。

实测基线（2026-12-05）：参数 193 条、变量 134 条；`att_roll.kp`=4.25、`att_roll.int_limit`=40。

## 5. 常见错误

| 现象 | 原因 | 处理 |
|---|---|---|
| `打开串口 COM13 失败` | 端口被其他程序占用或不存在 | 关掉占用进程；确认 CH343 在设备管理器里在线 |
| 发 DBG 无 `Debug mode ON` | 固件没编译 `BFS_DBG_USB_SERIAL8` | 刷 `CoaxialVTVL_ICM45686_Dbg` |
| `未收到 func=0xE1 应答` | 固件没编译 `BFS_ANOCOM_ON_USB`；或串口重开丢首帧 | 先确认宏；工具已内置 3 次重试 |
| 中文输出乱码 | SSH/控制台编码不一致 | 用 `--json` 输出；或经 PowerShell base64 调用 |
| 连续调用偶发失败 | USB CDC 重开瞬间丢首帧 | 已内置清缓冲+重发，仍失败就加 300ms 间隔 |
| `已解锁，拒绝执行 xxx` | 固件新增的时序保护：解锁状态下禁长命令 | 先上锁再执行，或在地面断电状态下调试 |

## 6. 从本机远程调用模板

本机不直接接板子，全部经 SSH 到荣耀机：

```powershell
# 单条命令（无空格参数）
ssh magicbook "C:/Users/12631/hilmon/hilmon.exe anocom --port COM13 params"

# 含空格的 DBG 命令：用 PowerShell 传参，避免 cmd 吃引号
$script = @'
$exe = 'C:\Users\12631\hilmon\hilmon.exe'
& $exe dbg --port COM13 'vars list' 'i2cscan'
'@
$b64 = [Convert]::ToBase64String([Text.Encoding]::Unicode.GetBytes($script))
ssh magicbook "powershell -NoProfile -EncodedCommand $b64"
```

## 7. 维护

- **波特率实测（2026-12-05，CH343 + 荣耀本，help 命令 3.8 KB/次）**：

  | 波特率 | 成功/次数 | 每轮耗时 | 说明 |
  |---|---|---|---|
  | 921600 | 100/100 | 261 ms | 原默认（基线） |
  | 2000000 | 220/220 | 253 ms | 相对基线只快 3%，中间档意义不大 |
  | 3000000 | 200/200 | 238 ms | 快 10% |
  | 4000000 | 250/250 | 222 ms | **现默认**，快 18%，实测稳定上限 |
  | 5000000 / 6000000 | 0/20 | — | 零响应，CH343 上限 |

  4M 单轮省 39 ms。再往上已无空间：每轮固定开销（USB 驱动轮询 + 固件拍等待）约 230 ms，链路传输只占 9.5 ms；且 `vars list` 分片（64 行/拍）约 300 KB/s，4M 链路约 400 KB/s，余量约 1.3 倍——再提高分片粒度会撞链路上限。改档位要改 `main.cpp` 的 `BFS_DBG_UART_BAUD` 并同步本工具 `BAUD_DEFAULT`；长线缆或干扰环境若见偶发乱码，退回 921600。
- **响应时间（2026-12-05 两轮优化后）**：单条命令 159 ms（`vars list` 223 ms），连续命令走 `session` 为 62 ms/条。起点是每条固定 1.35 s（`sleep 350 ms` + 满额读 1 s），三条命令合计 6.8 s，现在同一场景约 0.4 s，提升约 17 倍。
- 优化分两层：**上位机**把固定等待改成读到静默即返回（`drain_idle`），并在无残留时跳过清缓冲；**固件**把 `vars list` 分片从 8 行/拍提到 64 行/拍（37 → 约 300 KB/s）、`rx_budget` 96 → 256 字节/拍。
- 链路本身早已是满速：实测 `help` 402 KB/s、`health` 428 KB/s，均达 4M 理论值，不是瓶颈。
- 剩下约 150 ms 的地板是串口打开（约 50 ms）与进程启动（约 20 ms）加两次静默判定的固有成本；再往下压要改成常驻守护进程，当前 `session` 已覆盖批量场景。
- 源码与构建：仓库 `tmp/rust-hil/`（被 gitignore）；本机编译需 GNU 目标工具链 + Strawberry GCC 作链接器 + 临时盘符绕开中文路径，`rust-toolchain.toml` 与 `.cargo/config.toml` 已随源码放好。
- 输出格式即接口：`param_count=`、`param id=… value=`、`var_count=` 等前缀被上层脚本解析，改格式要同步调用方。
- 板子断电重启后固件默认 env 已带调试宏（2026-12-05 统一，不再区分 _Dbg 变体），无需换构建。