# MAVLink 机载链接口

> **触发条件**: 给箭载计算机、香橙派、或其他机载电脑写控制端时读本页。
> **代码位置**: `src/communication.cpp`（全部机载链 MAVLink 逻辑集中在此，不复用地面站桥）。
> **参考实现**: `tools/companion/onboard_link.py`。

## 一、物理与接入

| 项 | 值 |
|---|---|
| 串口 | Serial5（UART5，PD2/PC12），宏 `BFS_ONBOARD_LINK_ON_UART8` 可临时改 UART8 |
| 波特率 | 921600 |
| 协议选择 | 默认 [S05](S05-机载制导协议.md)，地面上锁后用 DBG `onboard mavlink` / `onboard s05` 切换，重启恢复 S05 |
| MAVLink 通道号 | `MAVLINK_COMM_3` |

通道号是硬约定：COMM_0 是地面站口（Serial6），COMM_1 是 MAVLink 遥控输入（Serial1），COMM_2 是 GNSS 解析。解析器状态按通道独立保存，共用会让两条串口的帧头互相打断。

## 二、下行（飞控 → 机载机）

| 消息 | 频率 | 内容 |
|---|---|---|
| `HEARTBEAT` (#0) | 1 Hz | 解锁状态、飞行模式（custom_mode 用 ArduPilot Copter 编号：0 稳定 / 2 定高 / 5 定点 / 4 制导） |
| `LOCAL_POSITION_NED` (#32) | 100 Hz | 位置 + 速度，NED，z 向下 |
| `ATTITUDE` (#30) | 100 Hz | 欧拉角 + 机体角速度 |
| `POSITION_TARGET_LOCAL_NED` (#85) | 10 Hz | 本拍真正进控制环的加速度目标（限幅后的值）；非制导模式发 0 |
| `COMMAND_ACK` (#77) | 按需 | 上行命令的应答 |
| `STATUSTEXT` (#253) | 按需 | 拒收理由、模式降级事件 |
| `AUTOPILOT_VERSION` (#148) | 按需 | 响应 `MAV_CMD_REQUEST_MESSAGE` |

## 三、上行（机载机 → 飞控）

| 消息 | 含义 |
|---|---|
| `SET_POSITION_TARGET_LOCAL_NED` (#84) | 三轴加速度指令，唯一能进控制环的路径 |
| `COMMAND_LONG` (#76) | 任务级命令，每条必回 ACK |
| `PING` (#4) | 往返延迟测量，原样回送 |
| `TIMESYNC` (#111) | 时钟偏差测量，tc1 原样回送 |
| `HEARTBEAT` (#0) | 只记录时刻，不改变控制权 |

## 四、三条硬约定

**加速度不含 1g。** 下发的是运动学加速度（`acc_U` 向上为正），飞控运行时自己加当地重力转成比力。若按比力直觉发 9.8，飞行器不会下降。

**只认 `MAV_FRAME_LOCAL_NED`（1）。** 其他坐标系一律拒收并计数。BODY_NED 被当成本地系使用会方向全错，而且不会报错。

**发送端指定纯加速度掩码 `0x0C3F`。** 位 0–5、10、11 置 1，忽略三轴位置、三轴速度、偏航和偏航率。位 6–9 保持 0。固件接收门仍兼容包含 `0x33` 的历史写法，同时拒绝屏蔽任一加速度轴或选择力模式的帧。飞控只消费三轴加速度。

## 五、拒收与降级的上报

上行帧被拒时累计 `g_onboard_mav_rx_reject`，并按节流（每 100 次或每 5 s）同时发往两处：地面站口入队（现场可见）、机载口直发（机载机能立刻知道）。

退出制导模式的当拍会主动发一条 `STATUSTEXT`，区分"制导超时回手动"与"操作员切走"。机载机看不到遥控器，不给这条就分不清是自己指令掉了还是人切了。

## 六、明确没有实现的能力

| 能力 | 现状 | 原因 |
|---|---|---|
| `MAV_CMD_COMPONENT_ARM_DISARM`（400） | 回 `DENIED` | 解锁由遥控 CH5 硬判定，远程解锁是行为红线 |
| `MAV_CMD_DO_SET_MODE`（176） | 回 `DENIED` | 模式由遥控 CH7 每拍判定；失控保护、航向不可观也会改模式，外部再插一手会打架 |
| `MISSION_*` 航点序列 | 未实现 | 当前没有航点任务 |
| `PARAM_*` 参数读写 | 未实现 | 调参走地面站口（Serial6），机载口不承担 |

要开 SET_MODE，需要先加一个"外部模式请求"输入，并且只允许在遥控档位处于自动档时生效、遥控一打杆立即夺回。这一步会让控制层多一条输入路径，必须单独跑完宿主回归。

## 七、带宽

| 方向 | 字节率 | 占 921600 baud 容量 |
|---|---|---|
| 下行 | 约 8.7 kB/s | 约 9% |
| 上行 | 约 4 kB/s（50 Hz 指令） | 约 4% |

余量充足，加消息不必先算带宽。

## 八、验证

判定与打包逻辑抽在 `include/OnboardMavProtocol.h`（纯函数，不依赖串口与全局量），
固件与宿主测试共用同一份实现。

```
cd TandemVec_FCS
g++ -std=c++17 -Iinclude -Ilib/MAVLink test_host/test_onboard_mavlink.cpp -o ../tmp/omav.exe
../tmp/omav.exe                                          # 42 项断言
py -3.12 tools/verify_onboard_mavlink.py --exe ../tmp/omav.exe   # 13 项 pymavlink 交叉验证
```

两层验证的分工：C 侧断言只证明内部自洽；pymavlink 用标准库解析固件真实打包的帧，
证明对端接进来看到的是同一个意思。帧长、CRC、字段顺序任何一处不对，pymavlink
直接解不出或字段错位。

实测记录（2026-12-03）：

| 项 | 结果 |
|---|---|
| 载荷长度 | 51 字节，以库定义为准（手算字段是 53，v2 扩展字段会被截断，别按字段手算） |
| 连续 200 帧 | 全部解出，粘包不丢帧 |
| 帧间插噪声 | 50 帧全部解出 |
| 半包截断 | 最坏丢一帧后自动恢复；50 Hz 下 20 ms，500 ms 超时窗口内有 25 帧，不影响控制 |
| CRC 损坏 | 该帧丢弃，后续帧正常 |

制导 SIL 联仿（`build_and_run_guidance.sh`）在 Windows 下要注意 bash 的选择：
`bash` 若解析到 WindowsApps 下的 WSL 启动器，脚本会选中 Linux 的 g++——那边既没有
`winsock` 库，入口文件也缺 `<fcntl.h>`。两处都已处理：脚本按 `uname` 分支决定是否
加 `-lws2_32 -lwinmm`，POSIX 分支补了 `fcntl.h`。用 Git Bash 跑，或在 PowerShell 里
直接调 g++，两条路都通。

机载链 MAVLink 分支本身不在 SIL 编译集合内（SIL 只编 `flight_control.cpp`、
`navigation_task.cpp`、`state_data.cpp`），所以这段的验证靠上面两层宿主测试，
上板抓帧仍是最后一步。