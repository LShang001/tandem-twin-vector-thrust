/**
 * @file    sensor_baro.cpp
 * @module  固件/气压计采集
 * @brief   初始化并读取板载 DPS310，发布相对高度和采集诊断
 * @details 使用现有 IIC2 和 DPS310 驱动，按原任务周期读取。压力和温度先滤波，
 *          再计算相对高度并滤波。HIL 期间由原注入路径更新气压状态。
 * @theory  高度换算见 Dps310::calculateAltitude()
 * @ref     lib/DPS310-Pressure-Sensor/doc/器件参数核对-2026-11-01.md
 * @frame   高度以启动点或解锁时重置的位置为基准，竖直向上为正
 * @units   气压 Pa、温度 °C、高度 m、采集诊断时间 ms 或 µs
 * @see     main.cpp、Dps310FifoPolicy.h
 */
#include "sensor_baro.h"
#include "state_data.h"
#include "Dps310FifoPolicy.h"
#include "PreflightBaroReference.h"

#include <cmath>

#ifndef BFS_DPS310_TEMP_MEAS_RATE
#define BFS_DPS310_TEMP_MEAS_RATE DPS__MEASUREMENT_RATE_1
#endif

#ifndef BFS_DPS310_PRESS_MEAS_RATE
#define BFS_DPS310_PRESS_MEAS_RATE DPS__MEASUREMENT_RATE_128
#endif

#ifndef BFS_DPS310_TEMP_OSR
#define BFS_DPS310_TEMP_OSR DPS__OVERSAMPLING_RATE_4
#endif

#ifndef BFS_DPS310_PRESS_OSR
#define BFS_DPS310_PRESS_OSR DPS__OVERSAMPLING_RATE_2
#endif

#ifdef BFS_PROFILE_TO_ANOCOM_SERIAL
#define BFS_PROFILE_SERIAL Serial6
#else
#define BFS_PROFILE_SERIAL Serial8
#endif

namespace
{
  constexpr int DPS310_INIT_MAX_ATTEMPTS = 150;         // 10ms一次, 约1.5s内等待首次数据
  constexpr int DPS310_INIT_DATA_TIMEOUT_ERROR = -1002; // 自定义错误码：初始化阶段等待气压数据超时
  constexpr uint32_t BARO_RETRY_INTERVAL_MS = 2000U;      // 运行期非阻塞重初始化限频：每轮失败后至少间隔 2 s
  constexpr uint32_t BARO_RETRY_RESET_WAIT_MS = 50U;      // 软复位后非阻塞等待芯片就绪的最小时间（与手册 40ms 对齐）
  int16_t dps310_last_read_status = DPS__FAIL_UNFINISHED;
  bfs::BaroSampleStatus s_baro_sample_status;
  bool s_baro_init_ok = false;                // 驱动初始化成功标志：init 失败置 false，非阻塞重试成功后置回 true
  bool s_baro_retry_timer_started = false;    // 首次上电后先满 2 s 再发起首轮重试，避免与启动流程争总线
  uint32_t s_baro_last_retry_ms = 0;          // 上一轮重试开始时间戳 [ms]
  uint8_t s_baro_retry_state = 0;             // 非阻塞重试状态机：0=等待间隔 1=软复位已发等待50ms 2=分步初始化中
  uint32_t s_baro_retry_state_ms = 0;         // 当前状态进入时间戳 [ms]
  bool s_baro_ref_pending = false;            // 重初始化成功后待 8 帧均值样本重建气压参考零点
  bool s_baro_filter_resync = false;          // 恢复后首帧成功样本同步压力/温度滤波器初值
  bool s_baro_ever_valid_ref = false;         // 是否已建立过有效参考零点（防止飞行中恢复时清零参考）
  float s_ref_p_sum = 0.0f;                   // 参考零点重建期累计压力样本 [Pa]
  float s_ref_t_sum = 0.0f;                   // 参考零点重建期累计温度样本 [°C]
  uint8_t s_ref_settle_n = 0U;                // 参考零点重建已累计样本数
  uint32_t s_baro_retry_attempts = 0;         // 重初始化发起轮次累计
  uint32_t s_baro_retry_recovered = 0;        // 重初始化成功累计
  ComplementaryFilter baro_altitude_filter(0.4f);
  ComplementaryFilter temperature_filter(0.1f);
  ComplementaryFilter pressure_filter(0.2f);
  float baro_altitude_offset = 0.0f;
#ifdef BFS_COAXIAL_VTVL
  bfs::PreflightBaroReference s_ground_baro;
#endif

  int resetDps310OnBus()
  {
    // 固件上传只复位 MCU, 不一定给 DPS310 断电。初始化前软复位传感器,
    // 清除可能残留的命令测量状态, 再让驱动重新读取系数并配置连续模式。
    IIC2.beginTransmission(0x77);
    IIC2.write(0x0C);
    IIC2.write(0x09);
    const int ret = IIC2.endTransmission();
    delay(50);
    return ret;
  }

  /**
   * @brief 在周期任务内非阻塞推进一轮气压初始化失败恢复状态机（单次调用零 delay、最多少量短 I2C 写/读）
   * @param now_ms 当前 MCU 毫秒时间戳
   * @details 限频 2 s 发起一轮：先发软复位（约 3 字节 I2C 写），用 millis 差值跨拍等非阻塞 50 ms，
   *          再逐拍调用驱动 initNonBlockingStep()；全部通过后启动正式连续测量并标记首帧重建参考零点。
   *          只在驱动 init 失败（s_baro_init_ok==false）时运行；正常测量期间绝不触发重初始化。
   */
  void stepBaroInitRetry(const uint32_t now_ms)
  {
    // 恢复触发：①驱动 init 失败；②曾正常采集但连续 >1.5 s 无成功压力样本（持续通信中断）。
    // 健康时仅做整数比较即返回，零 I2C 操作；1.5 s 门限避免把偶发 FIFO 空读当成断线重初始化。
    const bool comm_stalled = s_baro_init_ok && s_baro_sample_status.has_sample &&
        s_baro_sample_status.samples > 0U &&
        static_cast<uint32_t>(now_ms - s_baro_sample_status.last_sample_ms) > 1500U;

    if (s_baro_retry_state == 0U)
    {
      if (s_baro_init_ok && !comm_stalled)
      {
        return;
      }
      if (!s_baro_retry_timer_started)
      {
        s_baro_retry_timer_started = true;
        s_baro_last_retry_ms = now_ms;
        return;
      }
      if (static_cast<uint32_t>(now_ms - s_baro_last_retry_ms) < BARO_RETRY_INTERVAL_MS)
      {
        return;
      }
      s_baro_last_retry_ms = now_ms;
      s_baro_init_ok = false; // 重初始化期间暂停气压融合
      ++s_baro_retry_attempts;
      IIC2.beginTransmission(0x77);
      IIC2.write(0x0C); IIC2.write(0x09);
      (void)IIC2.endTransmission(); // 普通带 STOP 写（无 repeated-start），NACK 立即返回约 0.1 ms
      s_baro_retry_state = 1U;
      s_baro_retry_state_ms = now_ms;
      Dps310Sensor.resetNonBlockingInit();
      return;
    }

    if (s_baro_retry_state == 1U)
    {
      if (static_cast<uint32_t>(now_ms - s_baro_retry_state_ms) < BARO_RETRY_RESET_WAIT_MS)
      {
        return; // 软复位后的 50 ms 非阻塞计时等待，本拍零 I2C
      }
      s_baro_retry_state = 2U;
    }

    // 每次推进分步初始化前先做带 STOP 的地址级探测：芯片 NACK 立刻收工，绝不调用带 repeated-start 的 readByte。
    IIC2.beginTransmission(0x77);
    if (IIC2.endTransmission() != 0)
    {
      s_baro_retry_state = 0U;
      s_baro_last_retry_ms = now_ms;
      return;
    }

#ifdef BFS_DPS310_PRESSURE_ONLY_CONT
    const bool prs_only = true;
#else
    const bool prs_only = false;
#endif
    const int16_t r = Dps310Sensor.initNonBlockingStep(
        now_ms, BFS_DPS310_TEMP_MEAS_RATE, BFS_DPS310_TEMP_OSR,
        BFS_DPS310_PRESS_MEAS_RATE, BFS_DPS310_PRESS_OSR, prs_only);
    if (r <= 0)
    {
      if (r < 0)
      {
        s_baro_retry_state = 0U;
        s_baro_last_retry_ms = now_ms;
      }
      return;
    }

    // 连续测量已在分步内启动：清 FIFO 后交给正常采样流程同步滤波器（必要时重建参考零点）。
    Dps310Sensor.flushFIFO();
    s_baro_init_ok = true;
    s_baro_filter_resync = true;
    // 从未建立过有效参考且当前未解锁才重建零点；飞行中/解锁后恢复必须保留原起飞参考压力偏移。
    s_baro_ref_pending = (!s_baro_ever_valid_ref && !g_is_unlocked);
    s_ref_p_sum = 0.0f;
    s_ref_t_sum = 0.0f;
    s_ref_settle_n = 0U;
    s_baro_retry_state = 0U;
    ++s_baro_retry_recovered;
  }

#ifdef BFS_DPS310_DIAG
  struct Dps310Diag
  {
    uint32_t ok = 0;
    uint32_t unfinished = 0;
    uint32_t overflow = 0;
    uint32_t other_fail = 0;
    uint32_t flush_overflow = 0;
    uint32_t flush_unknown = 0;
    uint32_t sum_us = 0;
    uint32_t max_us = 0;
    uint32_t last_success_ms = 0;
    uint32_t sample_count = 0;
    float pressure_mean_pa = 0.0f;
    float pressure_m2_pa = 0.0f;
    float raw_alt_mean_m = 0.0f;
    float raw_alt_m2_m = 0.0f;
    int16_t last_status = 0;
  };

  Dps310Diag dps310_diag;

  void printDps310InitDiag(int16_t start_status, int init_attempts, int16_t last_read_status)
  {
    BFS_PROFILE_SERIAL.print("[DPS310_INIT] start=");
    BFS_PROFILE_SERIAL.print(start_status);
    BFS_PROFILE_SERIAL.print(" attempts=");
    BFS_PROFILE_SERIAL.print(init_attempts);
    BFS_PROFILE_SERIAL.print(" last=");
    BFS_PROFILE_SERIAL.print(last_read_status);
    BFS_PROFILE_SERIAL.print(" temp_mr=");
    BFS_PROFILE_SERIAL.print(BFS_DPS310_TEMP_MEAS_RATE);
    BFS_PROFILE_SERIAL.print(" temp_osr=");
    BFS_PROFILE_SERIAL.print(BFS_DPS310_TEMP_OSR);
    BFS_PROFILE_SERIAL.print(" prs_mr=");
    BFS_PROFILE_SERIAL.print(BFS_DPS310_PRESS_MEAS_RATE);
    BFS_PROFILE_SERIAL.print(" prs_osr=");
    BFS_PROFILE_SERIAL.print(BFS_DPS310_PRESS_OSR);
    BFS_PROFILE_SERIAL.println();
  }

  void printDps310RegisterSnapshot(const char *stage)
  {
    BFS_PROFILE_SERIAL.print("[DPS310_REG] stage=");
    BFS_PROFILE_SERIAL.print(stage);
    BFS_PROFILE_SERIAL.print(" prs_cfg=");
    BFS_PROFILE_SERIAL.print(Dps310Sensor.readDebugRegister(0x06));
    BFS_PROFILE_SERIAL.print(" tmp_cfg=");
    BFS_PROFILE_SERIAL.print(Dps310Sensor.readDebugRegister(0x07));
    BFS_PROFILE_SERIAL.print(" meas_cfg=");
    BFS_PROFILE_SERIAL.print(Dps310Sensor.readDebugRegister(0x08));
    BFS_PROFILE_SERIAL.print(" cfg_reg=");
    BFS_PROFILE_SERIAL.print(Dps310Sensor.readDebugRegister(0x09));
    BFS_PROFILE_SERIAL.print(" int_sts=");
    BFS_PROFILE_SERIAL.print(Dps310Sensor.readDebugRegister(0x0A));
    BFS_PROFILE_SERIAL.print(" fifo_sts=");
    BFS_PROFILE_SERIAL.print(Dps310Sensor.readDebugRegister(0x0B));
    BFS_PROFILE_SERIAL.print(" fifo_fl=");
    BFS_PROFILE_SERIAL.print(Dps310Sensor.readDebugRegister(0x0C));
    BFS_PROFILE_SERIAL.println();
  }

  void recordDps310Read(int16_t status, uint32_t elapsed_us)
  {
    dps310_diag.last_status = status;
    dps310_diag.sum_us += elapsed_us;
    if (elapsed_us > dps310_diag.max_us)
    {
      dps310_diag.max_us = elapsed_us;
    }

    if (status == DPS__SUCCEEDED)
    {
      dps310_diag.ok++;
      dps310_diag.last_success_ms = millis();
    }
    else if (status == DPS__FAIL_UNFINISHED)
    {
      dps310_diag.unfinished++;
    }
    else if (status == DPS__FAIL_OVERFLOW)
    {
      dps310_diag.overflow++;
    }
    else
    {
      dps310_diag.other_fail++;
    }
  }

  void recordDps310Sample(float pressure_pa, float raw_alt_m)
  {
    dps310_diag.sample_count++;

    const float pressure_delta = pressure_pa - dps310_diag.pressure_mean_pa;
    dps310_diag.pressure_mean_pa += pressure_delta / static_cast<float>(dps310_diag.sample_count);
    const float pressure_delta2 = pressure_pa - dps310_diag.pressure_mean_pa;
    dps310_diag.pressure_m2_pa += pressure_delta * pressure_delta2;

    const float raw_alt_delta = raw_alt_m - dps310_diag.raw_alt_mean_m;
    dps310_diag.raw_alt_mean_m += raw_alt_delta / static_cast<float>(dps310_diag.sample_count);
    const float raw_alt_delta2 = raw_alt_m - dps310_diag.raw_alt_mean_m;
    dps310_diag.raw_alt_m2_m += raw_alt_delta * raw_alt_delta2;
  }

  void printDps310DiagIfDue()
  {
    static uint32_t last_print_ms = 0;
    const uint32_t now_ms = millis();
    if (now_ms - last_print_ms < 1000)
    {
      return;
    }
    last_print_ms = now_ms;

    const uint32_t total = dps310_diag.ok + dps310_diag.unfinished +
                           dps310_diag.overflow + dps310_diag.other_fail;
    const uint32_t avg_us = total > 0 ? dps310_diag.sum_us / total : 0;
    const uint32_t stale_ms = dps310_diag.last_success_ms > 0
                                  ? now_ms - dps310_diag.last_success_ms
                                  : now_ms;
    const float pressure_std_pa = dps310_diag.sample_count > 1
                                      ? sqrtf(dps310_diag.pressure_m2_pa /
                                              static_cast<float>(dps310_diag.sample_count - 1U))
                                      : 0.0f;
    const float raw_alt_std_m = dps310_diag.sample_count > 1
                                    ? sqrtf(dps310_diag.raw_alt_m2_m /
                                            static_cast<float>(dps310_diag.sample_count - 1U))
                                    : 0.0f;

    BFS_PROFILE_SERIAL.print("[DPS310] ok=");
    BFS_PROFILE_SERIAL.print(dps310_diag.ok);
    BFS_PROFILE_SERIAL.print(" unfin=");
    BFS_PROFILE_SERIAL.print(dps310_diag.unfinished);
    BFS_PROFILE_SERIAL.print(" ovf=");
    BFS_PROFILE_SERIAL.print(dps310_diag.overflow);
    BFS_PROFILE_SERIAL.print(" other=");
    BFS_PROFILE_SERIAL.print(dps310_diag.other_fail);
    BFS_PROFILE_SERIAL.print(" flush_ovf=");
    BFS_PROFILE_SERIAL.print(dps310_diag.flush_overflow);
    BFS_PROFILE_SERIAL.print(" flush_unk=");
    BFS_PROFILE_SERIAL.print(dps310_diag.flush_unknown);
    BFS_PROFILE_SERIAL.print(" avg_us=");
    BFS_PROFILE_SERIAL.print(avg_us);
    BFS_PROFILE_SERIAL.print(" max_us=");
    BFS_PROFILE_SERIAL.print(dps310_diag.max_us);
    BFS_PROFILE_SERIAL.print(" stale_ms=");
    BFS_PROFILE_SERIAL.print(stale_ms);
    BFS_PROFILE_SERIAL.print(" status=");
    BFS_PROFILE_SERIAL.print(dps310_diag.last_status);
    BFS_PROFILE_SERIAL.print(" pstd=");
    BFS_PROFILE_SERIAL.print(pressure_std_pa, 3);
    BFS_PROFILE_SERIAL.print(" astd=");
    BFS_PROFILE_SERIAL.print(raw_alt_std_m, 4);
    BFS_PROFILE_SERIAL.print(" raw_alt=");
    BFS_PROFILE_SERIAL.print(baro_altitude_raw, 3);
    BFS_PROFILE_SERIAL.print(" alt=");
    BFS_PROFILE_SERIAL.print(baro_altitude, 3);
    BFS_PROFILE_SERIAL.print(" pressure=");
    BFS_PROFILE_SERIAL.print(pressure, 2);
    BFS_PROFILE_SERIAL.print(" temp=");
    BFS_PROFILE_SERIAL.print(temperature, 2);
#ifdef BFS_EKF_BARO_ALTITUDE_UPDATE
      BFS_PROFILE_SERIAL.print(" b_innov=");
      BFS_PROFILE_SERIAL.print(baro_ekf_innovation_m, 3);
      BFS_PROFILE_SERIAL.print(" b_nis_r=");
      BFS_PROFILE_SERIAL.print(baro_ekf_test_ratio, 2);
      BFS_PROFILE_SERIAL.print(" b_fused=");
      BFS_PROFILE_SERIAL.print(baro_ekf_fused);
#endif
    BFS_PROFILE_SERIAL.println();

    if (dps310_diag.ok == 0 && dps310_diag.last_status == DPS__FAIL_UNFINISHED)
    {
      printDps310RegisterSnapshot("no_pressure");
    }

    dps310_diag = Dps310Diag{};
  }
#endif
}
/**
 * @brief 初始化 DPS310：软复位 → 读系数 → 连续测量（温度 1Hz/OSR×4，压力 128Hz/OSR×2）
 * @return 0 成功；-1002 = 初始化阶段等待首帧数据超时（`DPS310_INIT_DATA_TIMEOUT_ERROR`）
 * @note 本函数设置地址选择脚并启动 IIC2。
 * @note 上电前先软复位传感器（寄存器 0x0C←0x09）：固件重刷只复位 MCU，DPS310 可能残留
 *       上一次的命令测量状态。失败不阻塞系统，主流程降级为“无气压计”运行。
 */
int initDPS310()
{
  s_baro_init_ok = false;
  pinMode(DPS310_ADDR_SEL, OUTPUT);
  digitalWrite(DPS310_ADDR_SEL, HIGH); // 设置地址选择为 0x77

  IIC2.begin(); // 自定义 SCL 和 SDA 引脚已在对象创建时指定
  const int reset_status = resetDps310OnBus();
#ifndef BFS_DPS310_DIAG
  (void)reset_status;
#endif

  // 初始化 DPS310
  Dps310Sensor.begin(IIC2, 0x77); // 设置 DPS310 I2C 地址
  //  注意: Dps310Sensor.begin() 是 void 函数，没有返回值
  // 驱动 begin() 会重新 begin 总线。与 INA226 或磁力计共享时保持 Fast Mode。
#if BFS_IIC2_SHARED
  IIC2.setClock(400000);
#else
  HAL_I2CEx_EnableFastModePlus(I2C_FASTMODEPLUS_I2C2);
  IIC2.setClock(1000000);
#endif
#ifdef BFS_DPS310_DIAG
  BFS_PROFILE_SERIAL.print("[DPS310_RESET] status=");
  BFS_PROFILE_SERIAL.println(reset_status);
  printDps310RegisterSnapshot("after_begin");
#endif

#ifndef BFS_DPS310_PRESSURE_ONLY_CONT
  // 温度测量速率 (取值范围 0 到 7)
  // 每秒进行 2^temp_mr 次温度测量
  int16_t temp_mr = BFS_DPS310_TEMP_MEAS_RATE;

  // 温度过采样率 (取值范围 0 到 7)
  // 每个温度测量结果基于 2^temp_osr 次内部温度测量
  // 温度仅用于压力补偿, 不参与高度动态响应; 降低速率可减少 FIFO/I2C 负载。
  int16_t temp_osr = BFS_DPS310_TEMP_OSR;
#endif

  // 压力测量速率 (取值范围 0 到 7)
  // 每秒进行 2^prs_mr 次压力测量
  int16_t prs_mr = BFS_DPS310_PRESS_MEAS_RATE;

  // 压力过采样率 (取值范围 0 到 7)
  // 每个压力测量结果基于 2^prs_osr 次内部压力测量
  // 更高的值可以提高精度
  int16_t prs_osr = BFS_DPS310_PRESS_OSR;

  // 启动连续测量模式
#ifdef BFS_DPS310_PRESSURE_ONLY_CONT
  // 仅用于气压计延迟 profile：去掉 FIFO 中的温度样本, 用初始化阶段的温度补偿压力。
  // 正式飞行默认仍使用温度+压力连续测量，避免长时间温漂补偿失效。
  int ret = Dps310Sensor.startMeasurePressureCont(prs_mr, prs_osr);
#else
  int ret = Dps310Sensor.startMeasureBothCont(temp_mr, temp_osr, prs_mr, prs_osr);
#endif
  if (ret != 0)
  {
#ifdef BFS_DPS310_DIAG
    printDps310InitDiag(ret, 0, ret);
    printDps310RegisterSnapshot("start_fail");
#endif
    return ret;
  }
#ifdef BFS_DPS310_DIAG
  printDps310RegisterSnapshot("after_start");
#endif

  int init_count = 0;
  int16_t init_read_status = DPS__FAIL_UNFINISHED;
  // 读取初始数据
  while ((init_read_status = Dps310Sensor.getLatestResults(temperature_raw, pressure_raw)) != 0)
  {
    init_count++;
    if ((init_count % 50) == 0)
    {
      Dps310Sensor.flushFIFO(); // 周期性清空 FIFO 缓冲区
    }
    if (init_count >= DPS310_INIT_MAX_ATTEMPTS)
    {
      Serial8.println("[Error] DPS310 init data timeout.");
#ifdef BFS_DPS310_DIAG
      printDps310InitDiag(ret, init_count, init_read_status);
      printDps310RegisterSnapshot("init_timeout");
#endif
      return DPS310_INIT_DATA_TIMEOUT_ERROR;
    }
    digitalToggle(LED_green);
    delay(10);
  }
  temperature = temperature_raw;
  pressure = pressure_raw;
#ifdef BFS_DPS310_DIAG
  printDps310InitDiag(ret, init_count, init_read_status);
#endif

  // 保存启动点的气压绝对高度，外部只发布相对此点的高度。
  baro_altitude_offset = Dps310Sensor.calculateAltitude(pressure, temperature);
#ifdef BFS_COAXIAL_VTVL
  // 首个 FIFO 压力样本可能先于温度样本到达。地面相对高度只保存参考压力。
  s_ground_baro.start(pressure);
#endif
  baro_altitude_raw = 0.0f;
  baro_altitude = 0.0f;

  // 后续输入是相对高度，滤波器也必须从相对零点启动。
  baro_altitude_filter.initialize(0.0f);
  temperature_filter.initialize(temperature);
  pressure_filter.initialize(pressure);
  s_baro_ever_valid_ref = true;

  Dps310Sensor.flushFIFO(); // 清空 FIFO 缓冲区
  s_baro_init_ok = true;
  return 0;
}

/**
 * @brief 读一帧 DPS310 结果 → 滤波 → 计算相对起飞点气压高度
 * @return true = 本拍拿到新数据并更新 `baro_altitude`；false = 无新数据或读失败
 * @details 顺序固定：先滤波（气压/温度）再算高度，避免非线性气压-高度关系放大噪声；
 *          `resetBaroAltitudeReference()` 在解锁时以当前绝对气压高度更新基准。
 * @note 发布的是**相对起飞点**高度；进 EKF 前必须加 `origin_alt_m` 还原绝对高度
 *       （见 AGENTS.md 模块化架构：不得直接把相对值传给气压观测）。
 */
bool readDPS310Data()
{
  // 获取最新的温度和压力
#ifdef BFS_DPS310_DIAG
  const uint32_t read_start_us = micros();
#endif
  int16_t result = Dps310Sensor.getLatestResults(temperature_raw, pressure_raw);
  dps310_last_read_status = result;
  if (result == DPS__FAIL_INIT_FAILED)
  {
    s_baro_init_ok = false;
  }
  const bool received = result == DPS__SUCCEEDED;
  s_baro_sample_status.recordRead(result, received, received ? millis() : 0U);
#ifdef BFS_DPS310_DIAG
  const uint32_t elapsed_us = micros() - read_start_us;
  recordDps310Read(result, elapsed_us);
#endif
  if (result == 0)
  {
    temperature = temperature_filter.filter(temperature_raw);
    pressure = pressure_filter.filter(pressure_raw);

    if (s_baro_filter_resync)
    {
      // 恢复后首帧真实样本只同步压力/温度滤波器，原参考偏移默认保留。
      s_baro_filter_resync = false;
      temperature_filter.initialize(temperature_raw);
      pressure_filter.initialize(pressure_raw);
    }

    if (s_baro_ref_pending)
    {
      // 冷启动无参考情形：累计连续 8 帧原始压力/温度样本取均值后重建参考零点（滤掉启动首帧瞬态样本）。
      s_ref_p_sum += pressure_raw;
      s_ref_t_sum += temperature_raw;
      ++s_ref_settle_n;
      if (s_ref_settle_n < 8U)
      {
        return true; // 零点建好前 baroMeasurementReady() 保持 false，高度与融合暂不更新
      }
      const float avg_p = s_ref_p_sum * 0.125f;
      const float avg_t = s_ref_t_sum * 0.125f;
      s_baro_ref_pending = false;
      s_ref_p_sum = 0.0f;
      s_ref_t_sum = 0.0f;
      s_ref_settle_n = 0U;
      temperature = avg_t;
      pressure = avg_p;
      temperature_filter.initialize(avg_t);
      pressure_filter.initialize(avg_p);
      baro_altitude_offset = Dps310Sensor.calculateAltitude(avg_p, avg_t);
#ifdef BFS_COAXIAL_VTVL
      s_ground_baro.start(avg_p);
#endif
      s_baro_ever_valid_ref = true;
      baro_altitude_raw = 0.0f;
      baro_altitude = 0.0f;
      baro_altitude_filter.initialize(0.0f);
      return true;
    }

    float calculated_altitude;
#ifdef BFS_COAXIAL_VTVL
    if (s_ground_baro.active() && !g_is_unlocked)
    {
      // bit0 静止检测器连续确认，bit1 静止辅助可用。只跟踪假原点下的缓慢地面变化。
      const bool at_rest = nav_system_initialized && nav_initialized_with_fake_origin &&
          (g_nav_static_flag & 3U) == 3U && g_nav_static_frames >= 400U &&
          throttlePercent < 3.0f && !g_baro_health_suspect && !g_hil_mode;
      s_ground_baro.update(pressure, millis(), at_rest);
      baro_altitude_raw = s_ground_baro.relative(pressure_raw);
      calculated_altitude = s_ground_baro.relative(pressure);
    }
    else
#endif
    {
      // 解锁后沿用原来的起飞点定义和温度补偿，其他机型全程保持原路径。
      baro_altitude_raw = Dps310Sensor.calculateAltitude(pressure_raw, temperature_raw) - baro_altitude_offset;
      calculated_altitude = Dps310Sensor.calculateAltitude(pressure, temperature) - baro_altitude_offset;
    }
#ifdef BFS_DPS310_DIAG
    recordDps310Sample(pressure_raw, baro_altitude_raw);
#endif
    baro_altitude = baro_altitude_filter.filter(calculated_altitude);
    return true;
  }
  else
  {
    // Serial8.print("Failed to get latest DPS310 results, code: "); Serial8.println(result); // 可选调试
    return false; // 读取失败
  }
}

/** @brief 返回气压读数诊断快照，供 DBG 查询。 */
bfs::BaroSampleStatus baroSampleStatus()
{
  return s_baro_sample_status;
}

/** @brief 查询驱动初始化状态，供融合新鲜度门控与 DBG health 输出使用。 */
bool baroDriverInitOk()
{
  return s_baro_init_ok;
}

/** @brief 查询气压是否已初始化且参考零点就绪（可立即用于融合与高度发布）。 */
bool baroMeasurementReady()
{
  return s_baro_init_ok && !s_baro_ref_pending;
}

/** @brief 返回非阻塞重初始化已发起轮数。 */
uint32_t baroRetryAttemptCount()
{
  return s_baro_retry_attempts;
}

/** @brief 返回非阻塞重初始化成功恢复次数。 */
uint32_t baroRetryRecoveredCount()
{
  return s_baro_retry_recovered;
}

/**
 * @brief 把当前气压高度设为相对零点（解锁时调用，使后续高度以起飞点为 0 m）
 * @return true = 压力/温度有效且零点已重置；false = 输入无效（保留旧零点）
 * @note 只改气压高度参考，不动压力/温度原始值与导航绝对位置。
 */
bool resetBaroAltitudeReference()
{
  const float absolute_altitude_m =
      Dps310Sensor.calculateAltitude(pressure, temperature);
  if (!std::isfinite(absolute_altitude_m))
  {
    return false;
  }

  baro_altitude_offset = absolute_altitude_m;
  s_baro_ever_valid_ref = true;
#ifdef BFS_COAXIAL_VTVL
  s_ground_baro.finish();
#endif
  baro_altitude_raw = 0.0f;
  baro_altitude = 0.0f;
  baro_altitude_filter.initialize(0.0f);
  return true;
}

/**
 * @brief DPS310 任务入口（周期见 main.cpp `BFS_DPS310_TASK_INTERVAL_MS`）
 *
 * 失败处理：仅当失败原因是 FIFO 溢出或通信异常时清 FIFO；“暂无新数据”不清
 * （清 FIFO 会丢已采样本，反而降低 128Hz 有效吞吐）。
 * @note 周期 7.735ms 由分数 tick 机制表达（见 task_scheduler_interval.h）。
 */
void handleDPS310()
{
  // ★ HIL 模式跳过：气压改由上位机按 plant 真值注入（协议 0x05）。
  //   不跳的话 DPS310 是真实器件、静止在桌面上，会以 71Hz 把注入值覆盖回 0。
  if (g_hil_mode || run_mode::bench())
  {
    dps310_read_success = true;
    return;
  }
#if defined(ARDUINO_ARCH_STM32) && BFS_IIC2_SHARED
  // 共享外设缺席或探测 NACK 后，避免对 LISTEN 状态重复发起阻塞式传输。
  if (!ensureI2cMaster(IIC2)) {
    dps310_read_success = false;
    dps310_last_read_status = DPS__FAIL_TOOBUSY;
    s_baro_sample_status.recordRead(dps310_last_read_status, false, 0U);
    return;
  }
#endif
  // 非阻塞气压通信恢复状态机（init 失败或持续 >1.5s 断流时推进；健康时立即返回、零 I2C、零 delay）。
  stepBaroInitRetry(millis());
  dps310_read_success = readDPS310Data(); // 读取并处理DPS310数据

  if (!dps310_read_success)
  {
    // digitalWrite(LED_yellow, HIGH); // 点亮黄灯指示DPS310读取问题
    if (dps310::shouldFlushFifoAfterReadStatus(dps310_last_read_status))
    {
      Dps310Sensor.flushFIFO(); // 仅对真实 FIFO/通信异常做恢复，暂无新数据不清空。
#ifdef BFS_DPS310_DIAG
      if (dps310_last_read_status == DPS__FAIL_OVERFLOW)
        dps310_diag.flush_overflow++;
      else
        dps310_diag.flush_unknown++;
#endif
    }
  }
  else
  {
    // 如果IMU也成功，则熄灭黄灯
    // if (imu_read_success) digitalWrite(LED_yellow, LOW);
    // digitalWrite(LED_yellow, LOW); // 简化：只要DPS310成功就尝试熄灭黄灯
  }
#ifdef BFS_DPS310_DIAG
  printDps310DiagIfDue();
#endif
}
