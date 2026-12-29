# UniINA226 1.0.0

TI INA226 的 C++11 头文件库。核心不依赖 Arduino、STM32、飞控调度或全局总线，不分配堆内存。一个 `Device` 对应一个 7 位地址，操作时传入总线引用。多设备可以共用同一总线，调用方负责互斥、超时及电气条件。

## 接入

- Arduino IDE 导入整个库的 ZIP，打开 [连续读取](examples/Continuous/Continuous.ino) 或 [单次触发](examples/SingleShot/SingleShot.ino)。
- PlatformIO 将整个 `UniINA226` 目录放在项目 `lib/`。标准 C++ 工程将 `src/` 加入头文件搜索路径。
- 自定义总线实现 `bool read(uint8_t addr7, uint8_t reg, uint8_t *out)` 和 `bool write(uint8_t addr7, uint8_t reg, const uint8_t *in)`。每次恰好两字节，高位在前，短读返回 false。仅 STM32 HAL 等要求左移的接口在适配层移位。Wire 适配器使用重复 START，不会调用 begin 或改速。Wire 超时需按平台设置。

先调用 `identify`，厂商应为 `0x5449`，芯片应为 `0x2260` 或 `0x2261`。地址范围 `0x40`～`0x4F`，由 A0/A1 硬件决定。只有确认身份后才写入。`configure` 写寄存器并读回，传入单次模式会立即启动首次测量。`trigger` 再次启动单次测量。`reset` 下发软件复位，上电或复位后重新验 ID、配置、校准和报警。库不自动重试，不会重启总线。

```cpp
uni226::Device meter(0x40);
uni226::Config cfg(uni226::Average::N64, uni226::Time::Us588, uni226::Time::Us588);
uni226::Scale scale(0.0003); // Ω，按实物修改
uint16_t maker, die, actual;
if (meter.identify(bus, maker, die) == uni226::Result::Ok &&
    meter.configure(bus, cfg, actual) == uni226::Result::Ok) {
  // 稍后在任务中调用 readNew，配置不放入每轮读取。
}
```

`readNew(bus,cfg,scale,sample,flags,actual)` 只在 `Ok` 时替换 `sample`。`Pending` 表示本轮还没有新结果，保留原时间戳。`Io`、`WrongId`、`Mismatch`、`Overflow`、`Range`、`Invalid`、`Inactive` 分别表示传输失败、型号不符、寄存器不符、算术溢出、超出范围、参数有误及休眠。`actual` 只有读配置成功才更新。单通道用 `hasVoltage`、`hasCurrent` 判断哪些字段有效，功率需要二者都有。未接母线与低压阈值由上层定义。

## 转换与速率

`Config(平均次数, 母线时间, 分流时间, 模式)`。`Average` 为 N1、N4、N16、N64、N128、N256、N512、N1024。`Time` 为 Us140、Us204、Us332、Us588、Us1100、Us2116、Us4156、Us8244。`Mode` 提供 Off、ShuntOnce、BusOnce、BothOnce、ShuntContinuous、BusContinuous、BothContinuous。休眠编码统一用 000，未开放等价的 100。

完整标称周期 `T = 平均次数 × 启用通道转换时间之和`，单位 µs。`periodUs()` 返回 T，`rateHz()` 返回 10⁶/T。实际以 `CVRF` 为准。双通道约 0.0592～3571.4 Hz，单通道约 0.1185～7142.9 Hz。最慢双通道要 16.883712 s，轮询超时应留出器件时钟偏差和调度余量。

| 双通道配置 | 寄存器 | 标称周期 | 标称更新率 | 10 Hz 轮询时可取新样本上限 |
|---|---|---:|---:|---:|
| 140 µs × 2，1 次 | 0x4007 | 0.28 ms | 3571.43 Hz | 10 Hz |
| 1100 µs × 2，4 次 | 0x4327 | 8.8 ms | 113.64 Hz | 10 Hz |
| 588 µs × 2，64 次 | 0x46DF | 75.264 ms | 13.29 Hz | 10 Hz |
| 588 µs × 2，128 次 | 0x48DF | 150.528 ms | 6.64 Hz | 约 6.64 Hz |

寄存器仅保留最新值。读取 06h 会清除 CVRF 和锁存告警，`status`、`readNew`、`chipPower` 都会读取它，避免分别轮询。读取四个 16 位寄存器约需 180 个 SCL 周期，400 kHz 下约 450 µs，尚未计入起停和软件开销。连续模式下两个寄存器可能跨更新，严格配对建议 BothOnce。快速变化的负载下，两路依次转换和硬件平均会引入时间差，平均电压乘平均电流也未必等于平均瞬时功率。

## 量程和校准

`Scale(R_Ω, zero_µV, gain)` 用于原始分流路径，计算 `(有符号码 × 2.5 − zero) × 10⁻⁶ × gain / R` A。电压 `rawBus / 800` V。电流与功率保留方向，先在无负载时测偏移，再用独立电表在已知负载下求正增益。不能将同一误差同时补进 R 和 gain。总线工作范围 0～36 V，两端分流极限码作为可能的饱和处理。`stepA()` 与 `fullScaleA()` 给出校正前的名义步长和满量程。

以 FlyingRC 0m30 为例，300 µΩ 对应 8.33 mA/码，±81.92 mV 约对应 ±273 A。25 ℃ 芯片最大分流失调 10 µV 对应约 33 mA，未计分流电阻容差和温漂。[厂家资料](https://www.flyingrc.cn/zh/products/i2c-current-meter/)标注 2–8S，8S 满电 33.6 V 需防尖峰。[样板背面](https://flyingrc-official.github.io/assets/products/i2c-current-meter/socket-back.jpg)标 MAX120Amp，120 A 时分流器约 36 mV、4.32 W，连续承载受连接器、线材、散热限制。[厂商 Wiki](https://www.flyingrctech.com/zh/wiki/i2c-current-meter/)提示核对版本，不据丝印推定持续额定值。

`Calibration::calculate(R_Ω, peakA, k)` 用正满度 32767 计算 15 位 CAL，按实际整数反推 `k.ampLsb`。300 µΩ、120 A 得 CAL 4660，约 3.6624 mA/电流寄存器码，功率每码为其 25 倍 W。设置更细寄存器刻度无法改善 ADC 分辨率。`setCalibration` 写并验证，`chipPower` 读取最新硬件电流、无符号功率并核对 CAL，它不负责判断新旧。原始值 `readNew` 无需 CAL，双向功率取 `sample.watts`。若同时使用两条路径，可在单次模式成功取样后调用 `chipPower`。

## 告警

`setAlert(bus, source, rawLimit, ready, activeHigh, latch)` 一次设置一个阈值源，可叠加转换就绪。`Alert::ShuntHigh/ShuntLow` 以 2.5 µV 为单位传 16 位补码，`BusHigh/BusLow` 用 1.25 mV，`PowerHigh` 需先标定，用 `k.wattLsb()`。例如 15 V 上限为 12000，调用 `setAlert(bus, Alert::BusHigh, 12000, false, false, true)`。先检查阈值范围再取整，禁止超限回绕。配置中断途中失败应重新完整配置。`Alert::Disabled` 配合默认参数关闭。ALERT 为开漏引脚，需要上拉和外接线；FlyingRC 四针没有引出 ALERT，软件可检查 `flags.alarm()`。阈值轮询无法替代独立硬件保护。

## 验证

在库根目录执行 `g++ -std=c++11 -Wall -Wextra -Werror -pedantic -Isrc test/test_portable.cpp -o test226` 并运行产物。测试采用寄存器模型，覆盖所有公开时序组合、身份、读回、触发、异常、软硬件定标和告警。实物接入需先确认上拉电平、板卡版本和负载安全。数据依据 [TI INA226 SBOS547C](https://www.ti.com/lit/ds/symlink/ina226.pdf) §5.5、§6.5、§7。

## 手册与资料

- TI INA226 官方数据手册（SBOS547C）、MinerU 转换文本与 FlyingRC 原厂产品手册见 [`doc/`](doc/README.md)（含版本、SHA-256 与转换档位清单）。
