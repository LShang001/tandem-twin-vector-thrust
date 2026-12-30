/**
 * @file    sensor_imu_init.cpp
 * @module  固件/输入适配
 * @brief   装配六轴 IMU 与磁力计并初始化滤波状态
 * @details 沿用板级总线、器件配置、磁标定和启动采样；采样和姿态运算由 sensor_imu 执行。
 * @theory  N/A（现有器件及协议入口的装配）
 * @frame   传感器原始坐标系 RUB 和 Madgwick 输入 FLU
 * @units   加速度 g，角速度 dps，时间 ms，磁场 µT
 */
#include "sensor_imu_init.h"
#include "state_data.h"
#include "imu_factory.h"
#include "imu_odr_config.h"
#include "MagCalStore.h"
#include "mag_cal_defaults.h"

namespace
{
  constexpr uint32_t IMU_INIT_SAMPLE_TIMEOUT_MS = 20; // 单个初始化样本等待超时，避免IMU异常时卡死setup
  constexpr int IMU_INIT_DATA_TIMEOUT_ERROR = -1001;  // 自定义错误码：初始化阶段等待数据超时
}

/**
 * @brief 初始化磁力计：按机型选总线、探测芯片、加载 Flash 标定、启动采样
 * @return true=找到并初始化成功；false=总线无应答或芯片未识别
 * @note ① IST8310 上限 400 kHz，默认使用 I2C1。
 *       ② 探测顺序 IST8310@0x0E 优先，其次 QMC5883L@0x0D。
 *       ③ 标定数据从 Flash 保留区（0x081E0000）载入，烧录固件不会擦除它；
 *         但 magprobe 类命令会用 begin() 冲掉 RAM 副本，之后必须复位 MCU。
 */
bool initMagnetometer()
{
  Serial8.println("----------------------------------------");
  Serial8.println("[Init] Starting Magnetometer Setup...");

  // 1. 启动 I2C 总线硬件
  //    I2C1 按原顺序启动。仅磁力计改接 I2C2 时提前初始化气压计总线。
  MagWire.begin();
  MagWire.setClock(400000); // 400kHz Fast Mode
  Serial8.println("[Init] I2C Bus (MagWire PB7/PB6) Started at 400kHz");
#if BFS_MAG_ON_IIC2
  IIC2.begin();
  IIC2.setClock(400000);
  Serial8.println("[Init] Magnetometer + DPS310: I2C2 PB11/PB10 400kHz");
#else
  Serial8.println("[Init] Magnetometer: I2C1 PB7/PB6 400kHz");
#endif

  // 2. 自动探测磁力计（IST8310@0x0E 优先，其次 QMC5883L@0x0D）
  //    轴对齐与硬铁偏置统一在 MagSensor 层完成，上层只看到机体 FRD 数据。
  //    ★ 2026-11-17 实测：同一块板上电后立刻探测会失败（芯片尚未就绪/总线上气压计
  //      还处于未配置状态），而运行期重新探测必然成功（DBG magprobe ret=1）。
  //      因此这里做有限次重试，而不是一次失败就判「无磁力计」。
  bool mag_ok = false;
  uint8_t mag_attempts = 0;
  for (; mag_attempts < 5 && !mag_ok; ++mag_attempts)
  {
    if (mag_attempts > 0)
    {
      delay(50); // 给 IST8310 上电稳定与总线空闲留时间
    }
#if defined(ARDUINO_ARCH_STM32)
    if (!ensureI2cMaster(magnetometerWire())) continue;
#endif
    mag_ok = magSensor.begin(&magnetometerWire());
#if defined(ARDUINO_ARCH_STM32)
    if (!mag_ok) ensureI2cMaster(magnetometerWire());
#endif
  }

  if (!mag_ok)
  {
    Serial8.print("[Error] Magnetometer Not Found! (attempts=");
    Serial8.print(mag_attempts);
    Serial8.println(")");
    Serial8.println("[Error] Probed: IST8310 (0x0E), QMC5883L (0x0D).");
    Serial8.println("[Error] Please check wiring (SDA/SCL) and Power.");
    return false;
  }

  Serial8.print("[Init] Magnetometer: ");
  Serial8.print(magSensor.chipName());
  Serial8.print(" (attempts=");
  Serial8.print(mag_attempts);
  Serial8.println(")");

  // 3. 从内部 Flash 加载上次椭球标定（magic/版本/CRC 校验通过才应用；
  //    失败静默保持未标定直通，不影响飞行）
  magcal::MagCalParams storedCal;
  storedCal.identity();
  if (magcal::storeLoad(storedCal) && magSensor.setCal(storedCal))
  {
    Serial8.print("[Init] MagCal loaded from flash: bias=(");
    Serial8.print(storedCal.hardIron[0], 1);
    Serial8.print(", ");
    Serial8.print(storedCal.hardIron[1], 1);
    Serial8.print(", ");
    Serial8.print(storedCal.hardIron[2], 1);
    Serial8.println(") uT");
  }
  else if (magcal_defaults::kValid)
  {
    // 3b. Flash 无有效标定 → 尝试编译期固化的默认参数（mag_cal_defaults.h）。
    //     换板、擦除 Flash 或重新烧录后无需重新做两圈标定；参数须为本机型
    //     标定结果（机型/安装/磁环境专属，见该文件头 note）。
    magcal::MagCalParams d;
    d.identity();
    d.valid = true;
    d.scale = magcal_defaults::kScale;
    for (int i = 0; i < 3; ++i)
    {
      d.hardIron[i] = magcal_defaults::kHardIron[i];
      for (int j = 0; j < 3; ++j)
        d.softIron[i][j] = magcal_defaults::kSoftIron[i][j];
    }
    if (magSensor.setCal(d)) // 内部 paramsSanity 校验（scale 5–200 µT 等）
    {
      // 写回内部 Flash；失败只影响持久化，不影响本次运行。
      magcal::storeSave(d, 0, 0.0f);
      Serial8.println("[Init] MagCal loaded from compiled defaults (flash write-back attempted).");
    }
    else
    {
      Serial8.println("[Init] MagCal: compiled defaults rejected by sanity check (uncalibrated pass-through).");
    }
  }
  else
  {
    Serial8.println("[Init] MagCal: no valid stored calibration (uncalibrated pass-through).");
  }
  Serial8.println("----------------------------------------");

  return true;
}

/**
 * @brief 初始化 IMU 六轴惯性测量单元（型号由 imu_factory 按编译期宏选定）
 *
 * 完整初始化流程：
 * 1. 配置 SPI 总线 (PA5-SCLK, PA6-MISO, PA7-MOSI, PA4-CS, 10MHz, Mode3)
 * 2. 创建型号无关 IMU 实例（编译期选定后端，见 imu_factory）
 * 3. 配置数字低通滤波器 (陀螺仪100Hz, 加速度计50Hz)
 * 4. 配置量程和采样率 (加速度±8G，陀螺仪±2000dps，ODR 见 imu_odr_config.h)
 * 5. 采集 100 个样本计算加速度平均值
 * 6. 初始化互补滤波器 (使用原始 RUB 坐标系数据)
 * 7. 坐标系适配 (RUB -> FLU) 后初始化 Madgwick 姿态滤波器
 *
 * @return 0 初始化成功
 * @return 负值 错误码 (-1001: 数据读取超时, 其他: IMU.begin() 错误)
 */
int initImu()
{
  // === 步骤 1: 配置 SPI 总线 ===
  // ICM42688 使用 SPI Mode3 (CPOL=1, CPHA=1): 时钟空闲高电平，第二个边沿采样
  SPI.setMISO(SPI_MISO);                                            // PA6: 主入从出
  SPI.setMOSI(SPI_MOSI);                                            // PA7: 主出从入
  SPI.setSCLK(SPI_SCLK);                                            // PA5: 时钟线
  SPI.beginTransaction(SPISettings(24000000, MSBFIRST, SPI_MODE3)); // 10MHz, 高位先发, Mode3

  // === 步骤 2: 创建型号无关实例（编译期选定，见 imu_factory.cpp）===
  IMU = createImuDevice(SPI, SPI_CS, 24000000);
  if (IMU == nullptr)
  {
    Serial8.println("[Error] IMU device creation failed.");
    return -1002;
  }

  // === 步骤 3: 用统一配置初始化（ODR/FSR/LPF 一次配齐）===
  // 默认配置 = 现役硬件参数（accel ±8g / gyro ±2000dps / ODR 目标 2000Hz /
  // LPF 陀螺 100Hz + 加速度 50Hz），与改造前逐项等价。
  // ★ ICM-45686 ODR 档位（手册 GYRO_CONFIG0）：6.4k / 3.2k / 1.6k / 800 是 LN 档，
  //   400Hz 及以下是 LP/LN 可选档。实测 1600Hz 与 3200Hz 的 Navigation 耗时几乎相同
  //   （2.45 vs 2.51ms），说明瓶颈在 EKF 计算本身、不在 IMU 帧数，故固定 1600Hz：
  //   控制环 200Hz 有 8 倍过采样，每拍只积 8 帧，排空负担与正反馈风险都更低。
  //   ★ 关键不变量：imu_cfg 的 ODR、kTargetRateHz、批量帧 dt 三者必须一致。
  //   不一致会让 EKF 每帧积分时间错配——dt 偏小会让姿态/速度积分欠量，
  //   表现就是"姿态响应变慢"，这是排查传感器驱动时最容易漏掉的一处。
  ImuConfig imu_cfg;
  imu_cfg.accelOdrHz = bfs_imu_odr::kOdrHz;   // ★ 唯一真源（src/imu_odr_config.h）
  imu_cfg.gyroOdrHz = bfs_imu_odr::kOdrHz;    //   换档位只改那里或用 -DBFS_IMU_ODR_HZ
  const int status = IMU->begin(imu_cfg);
  if (status != 0)
  {
    Serial8.print("[Error] IMU init failed: ");
    Serial8.print(IMU->modelName());
    Serial8.print(" code=");
    Serial8.print(status);
    Serial8.print(" (");
    Serial8.print(IMU->lastError());
    Serial8.println(")");
    // ★ 诊断：IMU 失败会让 setup 进 while(1)，Serial8（USB 调试口）未接时看不到原因，
    //   因此同一份信息再送 Serial6（数传口），串口侧可直接定位。
    Serial6.print("[FATAL] IMU init failed: ");
    Serial6.print(IMU->modelName());
    Serial6.print(" code=");
    Serial6.print(status);
    Serial6.print(" (");
    Serial6.print(IMU->lastError());
    Serial6.println(")");
    return status;
  }

  Serial8.print("[Init] IMU: ");
  Serial8.print(IMU->modelName());
  Serial8.print(" accelODR=");
  Serial8.print(IMU->actualAccelOdrHz());
  Serial8.print("Hz gyroODR=");
  Serial8.print(IMU->actualGyroOdrHz());
  Serial8.println("Hz");
  // 配置回读校验：0=一致；非 0 时把位图和回读值打出来，便于上板核对
  // （bit0 PWR_MGMT0 / bit1 GYRO_CONFIG0 / bit2 ACCEL_CONFIG0 / bit3 GYRO_ACCEL_CONFIG0）。
  if (IMU->configCheckMask() != 0U)
  {
    Serial8.print("[Warn] IMU cfg readback mismatch mask=0x");
    Serial8.print(IMU->configCheckMask(), HEX);
    Serial8.print(" pwr=0x");
    Serial8.print(static_cast<unsigned>(IMU->configReadbackByte(0)), HEX);
    Serial8.print(" gyro=0x");
    Serial8.print(static_cast<unsigned>(IMU->configReadbackByte(1)), HEX);
    Serial8.print(" accel=0x");
    Serial8.print(static_cast<unsigned>(IMU->configReadbackByte(2)), HEX);
    Serial8.print(" lpf=0x");
    Serial8.println(static_cast<unsigned>(IMU->configReadbackByte(3)), HEX);
  }

  delay(500); // 等待 500ms，让传感器稳定并开始输出数据

  // === 步骤 5: 采集初始样本并计算平均值 ===
  // 目的: 为滤波器提供合理的初始值，避免启动时的阶跃响应
  float ax = 0, ay = 0, az = 0; // 加速度累加器 (单位: g)
  for (int i = 0; i < 100; i++) // 采集 100 个样本
  {
    // 带超时的数据等待，防止 SPI 总线异常时永久阻塞
    const uint32_t sample_wait_start_ms = millis();
    while (IMU->dataReady() != 1) // 轮询数据就绪（型号无关接口；返回 1 表示有新样本）
    {
      // 超时保护: 单个样本等待超过 20ms 则认为传感器异常
      // 这避免了系统卡死在 setup() 中无法进入故障处理分支
      if ((millis() - sample_wait_start_ms) > IMU_INIT_SAMPLE_TIMEOUT_MS)
      {
        Serial8.println("[Error] IMU init data timeout.");
        return IMU_INIT_DATA_TIMEOUT_ERROR; // 返回自定义错误码 -1001
      }
    }
    // 读取原始加速度数据 (单位: g，传感器 RUB 坐标系)
    float axRaw = IMU->accX(); // X轴: 传感器板右方向
    float ayRaw = IMU->accY(); // Y轴: 传感器板上方向
    float azRaw = IMU->accZ(); // Z轴: 传感器板后方向
    ax += axRaw;              // 累加 X 轴
    ay += ayRaw;              // 累加 Y 轴
    az += azRaw;              // 累加 Z 轴

    digitalToggle(LED_green); // 翻转绿灯指示采样进度
  }
  ax /= 100.0; // 计算 X 轴加速度平均值
  ay /= 100.0; // 计算 Y 轴加速度平均值
  az /= 100.0; // 计算 Z 轴加速度平均值 (静止时应接近 1g)

  // === 步骤 6: 初始化互补滤波器 ===
  // 使用原始 RUB 坐标系数据初始化，避免滤波器启动时的阶跃响应
  accelXFilter.initialize(ax);         // X轴加速度滤波器初值
  accelYFilter.initialize(ay);         // Y轴加速度滤波器初值
  accelZFilter.initialize(az);         // Z轴加速度滤波器初值
  gyroXFilter.initialize(IMU->gyrX()); // X轴陀螺仪滤波器初值 (单位: dps)
  gyroYFilter.initialize(IMU->gyrY()); // Y轴陀螺仪滤波器初值
  gyroZFilter.initialize(IMU->gyrZ()); // Z轴陀螺仪滤波器初值

  // === 步骤 7: 坐标系适配后初始化 Madgwick 滤波器 ===
  // 传感器物理安装坐标系为 RUB (右-上-后)
  // Madgwick 算法期望的输入坐标系为 FLU (前-左-上)
  // 坐标变换关系:
  //   FLU_X (前) = -RUB_Z (后取反)
  //   FLU_Y (左) = -RUB_X (右取反)
  //   FLU_Z (上) = +RUB_Y (上保持)
  float axForMadgwick = -az; // FLU_X = -RUB_Z
  float ayForMadgwick = -ax; // FLU_Y = -RUB_X
  float azForMadgwick = ay;  // FLU_Z = +RUB_Y

  // 使用经过坐标适配的加速度数据初始化 Madgwick 滤波器
  // 该函数会根据重力方向计算初始姿态四元数
  madgwick.initializeFromAccelerometer(axForMadgwick, ayForMadgwick, azForMadgwick);

  return 0; // 初始化成功
}

// IMU 原始值诊断通道（2026-11-07）：无条件编译，不依赖 ISR ring 架构。
// 用途是回答"信号差异来自传感器本身还是来自校准/滤波"，不参与解算。
