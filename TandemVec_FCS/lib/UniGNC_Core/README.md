# UniGNC Core

UniGNC 固件实际使用的 C++17 组件。每个头文件可单独包含，公共实现与板级任务共用一份源码。库可以独立复制，包含 MIT 许可证。

## 接入另一个项目

- **PlatformIO**：将整个 `UniGNC_Core` 目录复制到项目的 `lib/`，或在 `platformio.ini` 中通过 `lib_deps = file://路径/UniGNC-Core-0.1.0.tar.gz` 安装本地包。代码中包含 `<UniGNC/...>`。
- **Arduino**：将整个目录放入 sketchbook 的 `libraries/`，使用启用 C++17 的板级工具链。
- **CMake**：源码接入用 `add_subdirectory(UniGNC_Core)`。安装接入先从库目录执行 `cmake -S . -B build` 和 `cmake --install build --prefix <安装目录>`，消费端用 `find_package(UniGNCCore CONFIG REQUIRED)`，将安装目录传给 `CMAKE_PREFIX_PATH`。两种方式均以 `target_link_libraries(应用目标 PRIVATE UniGNC::Core)` 引用。

```cpp
#include <UniGNC/CrsfTelemetryPayload.h>

const auto payload = bfs::crsf::temperaturePayload(0, 24.5f);
// 将 payload.data() 和 payload.size() 交给项目自己的 CRSF 帧发送端。
```

## 组件与使用边界

| 领域 | 可直接引用的头文件 | 调用方提供的条件 |
|---|---|---|
| IMU | `ImuSampleRing.h`、`ImuRawChannel.h` | 样本、时间戳和采样上下文。环形队列用于单核上的中断生产与主循环消费，沿用 GCC/Clang 支持的 `__sync_synchronize()` 屏障。诊断通道在同一任务上下文读写。 |
| 气压 | `BaroSampleStatus.h`、`ins_baro_health.h` | 驱动状态和到达时间，或相应健康判据需要的气压高度及外部观测。 |
| GNSS | `ins_gnss_epoch_timing.h`、`ins_gnss_dynamic_weight.h` | 接收机历元、主机时间和精度字段。动态权重的默认值是 UniGNC 的整定值。 |
| 滤波与估计 | `ComplementaryFilter.h`、`MedianFilter.h`、`HorizontalKF.h`、`VerticalKF.h`、`VerticalKF_2State.h`、`accel_observer.h` | 调用方管理各实例，提供采样间隔、观测及对应坐标系。中值滤波实例持有动态分配的窗口，应避免复制。 |
| 控制与姿态数学 | `PositionPID.h`、`Quat4f.h` | 调用方选择增益、时间步长、限幅与四元数约定。 |
| 协议 | `CrsfTelemetryPayload.h`、`ElrsFlightModeText.h` | 编码器生成净荷。帧类型、帧头、CRC 和传输由调用方处理。模式文本沿用 UniGNC 模式语义。 |

固件原有 `TandemVec_FCS/include/` 中的头文件保留为兼容入口。`AccelObserver3` 的公共定义位于库中，遥测用的全局变量由固件兼容头提供。

整机模块化在 `TandemVec_FCS/src/` 的实飞主路径内完成，库目录仅承载现役固件实际调用的通用实现。拆分固件任务时以改前提交为基线，逐项对照采集、发布和异常恢复，并在固件构建及 SIL 中验证原调用链。

## 器件驱动和板级适配

库的上游是器件驱动或记录回放，下游由应用决定何时调用算法和发布结果。当前固件的任务、管脚、SPI/I²C/UART 所有权、IRQ/FIFO 调度、时间源和安装方向保留在板级实现。

| 链路 | 已有驱动或接口 | 当前应用侧职责 |
|---|---|---|
| IMU | `ImuAbstraction` 提供只依赖标准头文件的 `ImuDevice.h`。`ICM42688`、`ICM45686` 提供 Arduino 后端。 | `imu_factory` 选择后端，`sensor_imu_init` 管启动配置，`sensor_imu` 管 FIFO、时序和安装轴映射。 |
| 气压计 | `DPS310-Pressure-Sensor` 提供器件读数和高度计算。 | `sensor_baro` 管板载总线初始化、连续采样、滤波、相对高度参考和采集诊断。 |
| GNSS | `ublox-main` 提供 UBX/NMEA 解码和历元队列。 | 主程序探测 DETA100 并决定串口归属，`gnss_receiver` 调用现有 `ubx_config` 并接入历元，`navigation_task` 决定量测何时进入滤波器。 |
| 磁、光流、测距 | `MagSensor`、`MagCal`、`LQS48_Flow`、`MTF02P`。 | 应用选择探测路径、安装方向、标定存储及辅助导航策略。 |
| 控制与导航 | `navigation-main` 已有独立 EKF 实现，各分配器有宿主验证入口。 | `flight_control`、`navigation_task` 管模式、量测接入、机型参数及状态发布。 |
| 通信与记录 | `AnoComProtocol`、`CrsfSerial`、`MAVLink`、`W25N01GV` 分别提供协议或器件层实现。 | `rc_receiver` 管 Serial1 的收发模式、通道和链路状态；其余串口互斥、带宽与日志调度由应用管理。 |
| 板级基础设施 | TIM8 调度、看门狗、启动与故障记录、Flash 参数存储仍在固件。 | 复用算法时由目标板提供时钟、中断、总线和存储；输出、故障处理和保护由本机型应用负责。 |

## 后续迁移顺序

1. 以主固件中的 DPS310 拆分为起点，继续梳理 GNSS 和光流的采集边界。保留现役驱动，以设备成功/缺样/故障状态、采样时间和单位作为各服务的接口，并做固件与回放逐样本对拍。
2. 拆分 IMU 采样与处理，分别核对 FIFO 时间戳、原始样本、坐标和增量。保留应用的中断与任务编排，按两款器件分别验证。
3. 按依赖单独迁移算法。导航整理量测输入和状态输出，控制保留现有机型分配契约。EKF 库保留 Eigen 依赖声明，参数默认值和机型标定由应用管理。
4. 延续 CRSF 的做法拆 AnoCom、MAVLink 和黑匣子，分别验证编解码、输运和业务策略。参数注册、Flash 分区与解锁保护由当前应用定义。
