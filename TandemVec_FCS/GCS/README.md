> 局域网（平板/手机）访问：`py -3.12 app.py --lan`，启动时会打印可访问地址。
> 调试接口：`GET /api/caps` 列出全部能力；`py -3.12 tools/gcs_ctl.py caps`。
> 扩展方法见 `TandemVec_FCS/GCS/docs/GCS-扩展指南.md`。

# TandemVec GCS — 纵列双发矢量推力飞行器地面站

实机飞控（TandemVec_FCS）配套上位机：Python 后端 + Web 前端，串口默认走 **AnoCom 匿名地面站协议**（与官方 Ano 上位机生态兼容，同一飞控两套上位机可换用）；MAVLink v2 为可选链路（连接时切换）。

## 快速开始

```bash
# 依赖（首次）
py -3.12 -m pip install -r requirements.txt

# 启动（start.bat 等价）：后端自动拉起 + 原生窗口自动打开，关窗即停服务
cd TandemVec_FCS/GCS
py -3.12 app.py
# 备选：--browser 强制浏览器模式；--port 8092 换端口
# 无窗口纯后端：py -3.12 -m uvicorn server.main:app --host 127.0.0.1 --port 8091
```

顶栏状态从左到右：**后端服务灯**（页面与后端的 WS 链路，断开自动重连）→ 串口连接区 → **链路健康**（字节率/帧率/CRC 失败率；遥测停滞时直接提示病因）。服务总览接口：`GET /api/status`。

## 功能一览

| 页面 | 功能 |
|------|------|
| 仪表盘 | 人工地平线（横滚/俯仰/航向）、HUD（速度/高度/油门/电压/氧压）、模式/解锁/GPS/融合状态灯、RC 通道条、控制输出条、GNSS 详情、告警条（低压/星数/解锁变化） |
| 3D 姿态 | Three.js 几何体姿态块（六面异色长方体：红=前/亮蓝=机背/深灰=机腹 + 前向箭头 + 机背立柱 + 地平网格 + 指北箭头），NED→Three 严格相似变换 |
| 实时曲线 | 8 组预设通道（姿态/角速率/加速度/速度/位置/控制量/TVC/压力），滚动窗口 20s、暂停/清空 |
| 黑匣子 | `flash stat/findseg/export` 飞行段列表 → 段导出 → 表格预览 + 分组绘图 + CSV 导出 |
| 参数 | AnoCom 0xE0/0xE1 在线读写 **193 参数**（12 PID 环 × 9 字段 + 滤波 alpha + 掩码/摇杆曲线/航向/GNSS 杆臂 + 三机型参数），名称/类型自 E2 信息帧，分组/范围本地元数据，校验帧确认写入，恢复默认。0xAB「保存」只回校验帧、不写 Flash；持久化走 DBG `param save` |
| 控制台 | DBG 交互终端（`help/flash*/datalog/vars*/param*/ver`）+ **链路监听 HEX**（原始字节 hex/ASCII 转储，"没数据"排障：无字节/乱码/DBG 文本/AB 帧 一眼可分）+ 实时遥测 CSV 记录 + 回放 |

## 连接与模式

- **串口**：Serial6 地面站口（固件 `SERIAL6_BAUDRATE`，默认 **921600**；唯一事实源为 `TandemVec_FCS/src/state_data.h::SERIAL6_BAUDRATE`）
- **三种模式互斥**（固件行为）：
  - **遥测模式**（默认）：AnoCom 200Hz 基拍双环分频——IMU 0x01 100Hz、姿态 0x03 100Hz（与 IMU 错拍）、目标姿态/控制量/执行器 50Hz、位置 50Hz、速度/高度 50Hz、模式 5Hz、电池 10Hz、遥控 10Hz、PWM 2Hz、目标速度 5Hz、磁 5Hz、GNSS 跟随定位率（8–10Hz）
  - **调试模式**（DBG）：发 `DBG\n` 进入，遥测暂停，控制台/黑匣子命令接管；`exit` 退出恢复遥测。解锁状态拒绝进入，空闲 10 分钟自动退出
  - **MAVLink 模式**：连接时选 `mavlink`，与 AnoCom 互斥；DBG `proto anocom|mavlink` 运行时切换，不重烧
- 黑匣子流程自动进入 DBG 模式（后端 `_dbg_ensure` 兜底），退出后自动恢复遥测

## 协议要点（与固件逐字节对齐，见 `server/anocom.py`）

- 帧：`AB 05 FF | func | len LE | data | SC | AC`（SC=逐字节和，AC=累加和）。源/目标地址与官方手册方向相反，两代匿名助手都按 `AB 05 FF` 识别，改向需固件与上位机同时改
- 缩放：姿态 int16×100；加速度 cm/s²；陀螺 ÷16.384；速度/位置 ×100；经纬度 ×1e7；0x21 角加速度 rad/s²×10；0x0D ×100；0x02 磁 0.1 µT、温度 0.1 °C；0xF1 摆角 0.01°、电机 0.1%、差速 0.001
- **本工程占用约定**：0x0D 帧 `fc_voltage/fc_current` = 氧压 P1/P2（bat 侧为电池 ADC 真实采样）；0x40 为手册遥控帧；0xF1 为执行器帧；0x21 为角加速度指令；0x07/0x08 向下取反（向上为正）
- 参数链路：0xE0 CMD 0x01 参数个数 / 0x02 读值 / 0x03 读信息（E2）/ 0x10 0xAA 恢复默认、0xAB 保存（仅校验）；0xE1 写入 → 0x00 校验帧（SC/AC 回传）确认。持久化：DBG `param save/load/erase`（bank2 扇区 0，上电自动加载）

## 测试

```bash
cd TandemVec_FCS/GCS && py -3.12 -m pytest tests/ -q
# 当前 169 passed, 1 skipped（无硬件，FakeSerialLink 注入）
```

覆盖：协议编解码（校验和/缩放/占用约定）、黑匣子 I/P/S/E 帧解析（差分还原/段切分/CRC）、参数序列化（193 条）、遥测聚合链路、校验帧匹配、CSV 记录回放、UDP 链路回环、MAVLink 服务。

## 目录结构

```
GCS/
├── app.py              # 桌面启动器（后端线程 + pywebview 原生窗口，关窗停服务；缺失回退浏览器）
├── server/
│   ├── main.py         # FastAPI 入口 + WS 分发 + 串口编排（遥测/DBG/MAVLink）+ /api/status
│   ├── caps.py         # 能力清单（模块/命令/参数/只读标记，唯一登记处）
│   ├── serial_link.py  # 串口抽象（pyserial / FakeSerialLink 测试注入）
│   ├── udp_link.py     # UDP/TCP 链路（open_link 统一入口）
│   ├── anocom.py       # AnoCom 编解码（与固件逐字节对齐）
│   ├── mavlink_service.py # MAVLink 双向解析/组包
│   ├── blackbox.py     # W25N01GV 黑匣子解析 + DBG 会话
│   ├── params.py       # 参数显示元数据（按名称匹配固件注册表）
│   ├── datalog.py      # CSV 记录 / 回放
│   ├── alarms.py       # 告警引擎
│   ├── spectrum.py / stepresponse.py / stats.py  # 频谱、阶跃响应、统计
│   └── calibration.py  # 磁标定向导
├── web/                # 前端（深色玻璃拟态主题，three-r170 vendored）
├── tools/              # prefetch_tiles.py（地图瓦片预取）
├── tests/              # pytest（无硬件可跑）
├── android/            # USB-UDP 桥 APK（build-apk.sh，不依赖 Gradle）
├── start.bat
└── requirements.txt

> 命令行工具在仓库根 `tools/`：`gcs_ctl.py`（能力查询/命令执行）、`check-gcs-caps.py`（清单↔实现守卫）、`tablet_check.py`（平板视口检查）、`gcs_smoke.py`。
```

## 与固件的配合

- 参数在线读写需固件 2026-08-08 后版本（`ano_params.cpp`；当前注册表 193 条）
- 0xE0 0x10 0xAB 只回校验帧、不落 Flash；持久化用 DBG `param save`（2026-12-05 起）
- 黑匣子 S/E 帧（飞行段）需固件 d39f5c5 后版本
- 实机联调：数传或 USB-TTL 接 Serial6 → **921600** → 连接 → 遥测即现；参数写入前确认解锁状态（地面检查规程）

## 实机联调记录（2026-08-08，COM10 = WeAct 板载 DAP-Link VCP，当时波特率 2M）

| 功能 | 状态 | 备注 |
|------|------|------|
| 遥测流（姿态/HUD/RC/GNSS） | ✅ | 当时 2M 下 200Hz 轮发完整 |
| 设备探测（0xE3 + 参数个数） | ✅ | 当时 117 参数在位（现 193） |
| 参数读取 117/117 | ✅ | 逐 ID 等待 + 补拉（2M 偶发丢命令 ~5%，重试吸收） |
| 参数写入 + 校验帧确认 + 恢复默认 | ✅ | att_roll.kp 2.5→2.6→读回→restore→2.5 全链路 |
| DBG 控制台（flash stat/findseg） | ✅ | 需先 `exit` 复位残留 DBG 状态 |
| 黑匣子分片导出 | ⚠️ | **DAP-Link VCP 2M 大流量（>8KB）丢字节**（4 页小片 80% 完整、32 页必丢）——固件/上位机逻辑均验证正确，是 VCP 虚拟串口带宽限制；**大导出请用数传模块 USB 口或独立 USB-TTL** |

**链路限制**：DAP-Link VCP 在 2M 下小流量（参数/文本）可靠、大流量（连续 2048B 页流）丢包率 ~5-20% 且不稳定。CLI/Web 端导出已实现 **4 页分片 + 长度校验 + 3 次重试**（`cli.py _flash_export` / `main.py _flash_export_chunked_async`），在可靠链路上自动完整，在 VCP 上尽力而为。固件此后已把 Serial6 降到 921600（COMM-001），VCP 丢帧显著下降。

**固件侧配套修复（2026-08-08 烧录生效）**：
- DBG 检测 peek 修复：AnoCom 上行帧不再被 DBG 检测吞掉（旧固件参数读写从未真正生效的根因）
- export 循环分块写 + 持续喂狗：2M 满速发送不再触发 IWDG 复位
- P 帧 21 增量修正（p2 通道曾被 CRC 污染）

## MAVLink 双向（2026-11-04）

- 连接时可选择 `AnoCom` 或 `MAVLink`；MAVLink 使用 pymavlink v2。
- 支持下行解析：HEARTBEAT/SYS_STATUS/ATTITUDE/GLOBAL_POSITION_INT/VFR_HUD/
  RAW_IMU/RC_CHANNELS_RAW/GPS_RAW_INT/HOME_POSITION/AUTOPILOT_VERSION/
  PARAM_VALUE/STATUSTEXT/COMMAND_ACK。
- 上行：参数列表/单参数读写、COMMAND_LONG、心跳、MISSION 请求（固件侧任务未落地，回 UNSUPPORTED）。
- 参数表与 AnoCom 共用同一份注册表（193 条，短名 ≤15B），写入同样走 `applyFlightCtrlParams()`。
- CLI：`cli.py --port COM9 --protocol mavlink mav status|params|param-set|cmd`。
- 固件安全策略仍拒绝 MAVLink 解锁/改模式（RC 硬判定）。

详见 `docs/04-数学建模/代码理论核查/GCS-MAVLink双向-2026-11-04.md`。