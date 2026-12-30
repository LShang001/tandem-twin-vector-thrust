/**
 * @file    sensor_imu.cpp
 * @module  固件/传感器（IMU 运行态采集与解算）
 * @brief   逐帧完成校准、滤波、轴变换、Madgwick 姿态与数据打包
 * @details 输入：SPI 原始加速度(g)/角速度(dps)/温度、I2C 磁力计样本；
 *          启动配置见 sensor_imu_init.cpp；
 *          `readIMUData()` 每帧：自动校准 → 一阶互补滤波 → RUB→FRD 轴映射 →
 *          累加双子样增量（关中断）→ FRD→FLU 适配 → Madgwick → 四元数修正 →
 *          欧拉角 → 写 `IMU_Packet` 与后台 AHRS 变量；
 *          输出：`IMU_Packet`、`icm_*`、`backup_ahrs_*`、`imu_delta_*`、`imu_die_temp_c`。
 *          不变量：所有对外物理量在写包前统一换算为 rad/s 与 m/s²。
 * @theory  四元数姿态修正 q_FRD_from_NED = q_FRD_from_FLU⊗q_FLU_from_NWU⊗q_NWU_from_NED
 *          @ref REF-120 §9.2.2 p.256、§9.2.5 p.264（规范化）；
 *          轴映射与悬停基态（机头朝天 roll=pitch=0）@ref MOD-002 §1.2；
 *          欧拉角提取 theta=-asin(R13) @ref MOD-002 §3
 * @frame   传感器 RUB（右-上-后）→ 机体系 FRD（前右下）→ Madgwick 输入 FLU/NWU；
 *          输出四元数为 FRD←NED，欧拉角为 NED 系 3-2-1
 * @units   原始 g/dps，输出 m/s²/rad/s，时间 µs/s，温度 °C，磁场 uT
 * @redline 传感器轴映射（bX=-sZ、bY=+sX、bZ=-sY）与四元数分量顺序 [w,x,y,z]；
 *          改动会导致 roll/Heading 退化耦合（2026-08-07 实机事故），
 *          必须与实飞存档版逐字一致（见 TandemVec_FCS/AGENTS.md）
 * @note    磁力计馈入 Madgwick 的开关 `kMagFeedMadgwick` 默认关闭（未完成
 *          轴映射上板标定与椭球标定）；磁力计轮询不受开关影响，样本始终新鲜。
 *          `AHRS_Packet` 由 `navigation_task.cpp` 输出桥写，本文件只写 backup_ahrs_*。
 * @see     `sensor_imu.h`、`navigation_task.cpp`、`sensor_imu_init.cpp`
 */

#include "sensor_imu.h"
#include "navigation_task.h"
#include "hil_link.h"     // HIL 注入链路
#ifdef BFS_UNIFIED_RUN_MODE
#include "MissionWire.h"
#endif
#include "hil_gnss_input.h"
#include "math_utils.h"
#include "QuaternionMath.h"
#include "imu_range.h"   // 量程常量：换 FS 时必须同步改这里
#include "imu_odr_config.h" // 采样率唯一真源：ODR/排空速率/帧 dt/ISR 频率全部由它派生
#include "ins_vibration_hf.h"
#include "ImuSampleRing.h"
#include "ImuDrainPlan.h"
#include "ImuRawChannel.h" // 原始值诊断通道：留档校准/滤波之前的六轴（2026-11-07）
#include "NavImuIncrementSelect.h" // 导航增量源选择（默认宏关闭时不参与累加）

namespace
{
  // ★ 磁力计馈入 Madgwick 的总开关（当前关闭，与既有"临时禁用磁力计"行为一致）。
  // 启用前必须完成：① 对应芯片轴映射上板标定（MagMath.h 常量表）；
  //                ② 椭球标定（DBG 命令 `magcal start/fit/save`，见 communication.cpp）。
  // 磁力计轮询不受此开关影响（见步骤 7），样本始终保持新鲜，
  // 供遥测 / EKF 初始化与磁矢量融合使用；本开关只决定是否馈入 Madgwick。
  constexpr bool kMagFeedMadgwick = false;
}

#ifdef BFS_IMU_PROF
float g_imu_prof_total_us = 0.0f;
float g_imu_prof_mag_us = 0.0f;
float g_imu_prof_madg_us = 0.0f;
float g_imu_prof_pre_us = 0.0f;
float g_imu_prof_delta_us = 0.0f;
float g_imu_prof_spi_us = 0.0f;
#endif

static ImuRawChannel s_imu_raw_channel;

/// DBG `imuraw` 的只读入口（主循环同线程访问，见 ImuRawChannel.h 的并发说明）
const ImuRawChannel &imuRawChannel()
{
  return s_imu_raw_channel;
}

// ★ 2026-11-09：批量 FIFO 帧的固定时间增量（秒），0 表示不用。
//   背景：readIMUData 原用 micros() 差分算 dt。单帧轮询时这没问题，
//   但批量排空时 16 帧在同一拍内处理完，每帧差只有几微秒（实测 8µs），
//   而真实帧间隔是 1/ODR（3.2kHz → 312.5µs），dt 小 39 倍会把
//   角速度/加速度增量积分得严重偏小，EKF 直接发散（实测 vel=-139 m/s、
//   pos_sig=529）。这里在排空循环里按后端 ODR 写入固定 dt。
//
// ★ 2026-11-10：声明必须留在宏外。使用点（readIMUData 的时间步选择）在宏外，
//   而 [env:CoaxialVTVL] 用 -UBFS_IMU_ISR_RING 取消了该宏 → 声明若留在宏内，
//   共轴直接编译失败（'s_fifo_frame_dt_s' was not declared）。共轴走单帧轮询，
//   本值保持 0、时间步走 micros() 差分，正是期望行为。
static double s_fifo_frame_dt_s = 0.0;

#ifdef BFS_IMU_ISR_RING
static ImuSampleRing s_imu_ring;
static volatile bool s_imu_ring_ready = false;
static bool s_ring_processing = false;
static bool s_fifo_fallback = false;
static volatile uint32_t s_imu_isr_empty = 0;


// ── ★ 2026-11-09 探针：实测生产/消费两侧的真实速率，定位 3.2kHz 丢包瓶颈 ──
//   背景：ODR 3.2k 时 ring_drop 持续增长，但按 elapsed_us 算 allowed 理论够用。
//   不测就没法定性（是 ISR 生产太快、还是单帧处理太慢、还是 allowed 算错）。
static volatile uint32_t s_isr_calls = 0;      // ISR 调用次数
static volatile uint32_t s_isr_frames = 0;     // ISR 累计取到帧数
static volatile uint32_t s_isr_batch_max = 0;  // 单次 ISR 最多取到几帧
static uint32_t s_drain_calls = 0;             // readIMUData 排空入口次数
static uint32_t s_imu_last_sample_us = 0;      // 最近一次被消费样本的 ISR 采样时刻
static uint16_t s_imu_prev_ts = 0;             // 上一帧芯片时间戳（算真实 dt 用）
static uint16_t s_imu_last_dts_us = 0;         // 最近一次帧间时间戳差分（µs，诊断用）
static uint32_t s_fifo_pending_sum = 0;        // FIFO 水位累计（诊断积压）
static uint32_t s_fifo_pending_n = 0;          // FIFO 水位采样次数
static uint16_t s_fifo_pending_max = 0;        // FIFO 水位历史最大值
static uint32_t s_drain_frames = 0;            // 排空累计处理帧数
static uint32_t s_trim_frames = 0, s_peak_depth = 0;
uint32_t imuTrimFrames() { return s_trim_frames; }
uint32_t imuPeakDepth() { return s_peak_depth; }
static uint32_t s_drain_allowed_sum = 0;       // allowed 累计（算平均每拍允许几帧）
static uint32_t s_frame_us_max = 0;            // 单帧处理最大耗时
static uint32_t s_frame_us_sum = 0;            // 单帧处理累计耗时
static uint32_t s_frame_cycles = 0;            // 计时过的帧数

uint32_t imuIsrCallCount() { return s_isr_calls; }
uint32_t imuIsrFrameCount() { return s_isr_frames; }
uint32_t imuIsrBatchMax() { return s_isr_batch_max; }
uint32_t imuDrainCallCount() { return s_drain_calls; }
uint32_t imuDrainFrameCount() { return s_drain_frames; }
/**
 * @brief 每次排空调用平均允许读取的帧数（排空激进度指标）
 * @return 平均值；无调用记录时返回 0
 * @note 突然接近上限说明 FIFO 在积压（取数跟不上出帧），配合 imuRingDropCount
 *       一起看才能区分"硬件 FIFO 积压"与"候选帧被丢弃"。
 */
uint32_t imuDrainAllowedAvg()
{
  return (s_drain_calls == 0U) ? 0U : (s_drain_allowed_sum / s_drain_calls);
}
uint32_t imuFrameUsMax() { return s_frame_us_max; }
/**
 * @brief 每帧 SPI 读取的平均耗时 [us]
 * @return 平均值；无记录时返回 0
 */
uint32_t imuFrameUsAvg()
{
  return (s_frame_cycles == 0U) ? 0U : (s_frame_us_sum / s_frame_cycles);
}

/**
 * @brief IMU 累计丢帧总数（环形缓冲满 + 积压裁剪 + 后端批量排空三路之和）
 * @return 丢帧累计值
 * @note 必须把后端 batchDroppedCount 算进来：45686 的排空策略只交出最新一包，
 *       漏掉这一路会低估主丢帧路径，健康判据看上去正常而实际在丢数据。
 */
uint32_t imuRingDropCount()
{
  // 丢弃总数 = ring 满丢弃 + 积压裁剪丢弃 + 后端批量排空丢弃。
  // 45686 的排空策略只交出最新一包，若不计入后端计数，健康判据会漏掉主丢帧路径。
  const uint32_t ring_drop = s_imu_ring.drop_count();
  const uint32_t batch_drop = (IMU != nullptr) ? IMU->batchDroppedCount() : 0U;
  return ring_drop + batch_drop;
}

uint32_t imuIsrEmptyCount()
{
  return s_imu_isr_empty;
}

/**
 * @brief 当前 IMU 环形缓冲中的待消费样本数
 * @note 与 imuIsrFrameCount/imuDrainFrameCount 配合判断积压：队列长期非空且
 *       深度上涨说明消费端（导航任务）跟不上采样率。
 */
uint32_t imuRingSize()
{
  return static_cast<uint32_t>(s_imu_ring.size());
}

/// 最近一次被消费的 IMU 样本距今多少微秒 = IMU 采样→控制可用 的真实延迟。
uint32_t imuLastSampleAgeUs()
{
  if (s_imu_last_sample_us == 0U) { return 0U; }
  return micros() - s_imu_last_sample_us;
}

/// ISR 取数时芯片 FIFO 的平均水位（包数）。持续 >1 = 取数欠量、FIFO 积压。
uint32_t imuFifoPendingAvg()
{
  return (s_fifo_pending_n == 0U) ? 0U : (s_fifo_pending_sum / s_fifo_pending_n);
}

uint32_t imuFifoPendingMax() { return s_fifo_pending_max; }

uint32_t imuFifoPendingSamples() { return s_fifo_pending_n; }

/// 最近一次帧间时间戳差分（µs）。判据：应稳定在 1e6/实际ODR 附近（≈594~605µs）；
/// 若恒为 16 的倍数，说明芯片 TMST_RESOL=1（16µs 分辨率），dt 需改乘 16。
uint32_t imuLastTsDeltaUs() { return s_imu_last_dts_us; }

void imuSampleIsr()
{
  if (!s_imu_ring_ready || IMU == nullptr) { return; }

  s_isr_calls++;
  // ISR 取数策略按后端区分，两者都只做「搬运 + 反量化」，不做滤波/积分：
  //   · ICM-42688：readFifo(&one, 1) 每次真取 1 包（硬件 FIFO 单包读）；
  //   · ICM-45686：驱动内部「FIFO 排空到最新」——一次最多读 kDrainMax=8 包，
  //     只交出最新一包，其余计入 batchDroppedCount()。硬件 FIFO 先进先出，
  //     积压时读到的必然是旧样本，唯一正确用法是读到空、只保留最新；前提是
  //     dt 由芯片时间戳差分驱动（下方 P0），否则丢帧会让时间轴压缩。
  ImuFifoSample one{};
  if (IMU->readFifo(&one, 1U) <= 0)
  {
    s_imu_isr_empty++;
    return;
  }
  // ★ 2026-11-11：采样 FIFO 水位。ISR 每次只取 1 包，若水位持续 >1，
  //   说明取数节奏落后于芯片采样，FIFO 在积压；FIFO 先进先出 → 读到的是
  //   旧包，控制看到的角速度越来越旧（"节拍差别越来越大"）。
  {
    const uint16_t pending = IMU->lastFifoFrameCount();
    s_fifo_pending_sum += pending;
    s_fifo_pending_n++;
    if (pending > s_fifo_pending_max) { s_fifo_pending_max = pending; }
  }
  s_isr_frames += 1U;
  if (s_isr_batch_max < 1U) { s_isr_batch_max = 1U; }
  ImuRingSample s{};
  for (int i = 0; i < 3; ++i)
  {
    s.acc[i] = one.acc[i];
    s.gyr[i] = one.gyr[i];
  }
  s.timestamp = one.timestamp;
  s.t_us = micros();      // 采样时刻戳：health 的 imu_age_ms 由此算出读取链路延迟
  s_imu_ring.push(s);
}
#endif

// ISR 继续排空传感器硬件，防止退出 HIL 时积压。消费端按入口深度丢弃实物样本，
// 保留排空/丢帧累计计数，不在关中断区复制整个环形队列。
static void discardHardwareImu()
{
#ifdef BFS_IMU_ISR_RING
  ImuRingSample sample{};
  const size_t count=s_imu_ring.size();
  for (size_t i=0;i<count;++i) if (!s_imu_ring.pop(sample)) break;
#endif
}

void resetHilImuInput()
{
  discardHardwareImu();
  if (run_mode::bench()) resetMissionBenchNavigation();
  // 注入和物理采集都只在协作任务内更新这些量，ISR 只写独立的硬件队列。
  acc_sum_x=acc_sum_y=acc_sum_z=0.f;
  gyro_sum_x=gyro_sum_y=gyro_sum_z=0.f;
  imu_sample_count=imu_delta_sample_count=0;
  imu_delta_time_sum_s=0.f;
  imu_delta_overflow=false;
  imu_read_success=false;
  g_hil_last_imu_ms=0U;
#ifdef BFS_IMU_ISR_RING
  s_imu_last_sample_us=0U;
  s_imu_prev_ts=0U;
#endif
}

bool readIMUData()
{
  // Navigation 和 GNC 都会在任务入口额外调用此函数。HIL 期间这两处也必须隔离硬件。
  if (g_hil_mode || run_mode::bench()) {
    discardHardwareImu();
    return false;
  }
#ifdef BFS_IMU_ISR_RING
  if (!s_ring_processing && !s_fifo_fallback)
  {
    if (!s_imu_ring_ready)
    {
      if (IMU != nullptr && IMU->enableFifo() >= 0) { s_imu_ring_ready = true; }
      else { s_fifo_frame_dt_s = 0.0; s_fifo_fallback = true; }
    }
    if (!s_fifo_fallback)
    {
    bool any = false;
    // 只消费入口已有的帧。芯片时钟只用于积分，不能累计成 MCU 侧的读取预算。
    const size_t backlog = s_imu_ring.size();
    const auto plan = bfs::planImuDrain(backlog);
    if (backlog > s_peak_depth) s_peak_depth = static_cast<uint32_t>(backlog);
    for (size_t i = 0; i < plan.discard; ++i)
    {
      ImuRingSample stale{};
      if (!s_imu_ring.pop(stale)) { break; }
      s_imu_ring.noteDropped(1U);
      ++s_trim_frames;
    }
    s_drain_calls++;
    s_drain_allowed_sum += static_cast<uint32_t>(plan.consume);
    for (size_t k = 0; k < plan.consume; ++k)
    {
      ImuRingSample rs{};
      if (!s_imu_ring.pop(rs)) { break; }
      // 记录本帧采样时刻：排空是从旧到新顺序消费，故循环结束后这里就是
      // 最新已消费样本的采样时刻，可用于量"采样→消费"的真实延迟。
      s_imu_last_sample_us = rs.t_us;
      ImuFifoSample one{};
      for (int i = 0; i < 3; ++i) { one.acc[i] = rs.acc[i]; one.gyr[i] = rs.gyr[i]; }
      one.timestamp = rs.timestamp;
      if (IMU->injectFifo(one) < 0)
      {
        // 降级回轮询：固定 dt 必须清掉，否则轮询路径继续按 1/3200 算 dt，
        // 而实际节奏是 200Hz，增量会被严重低估。
        s_fifo_frame_dt_s = 0.0;
        s_fifo_fallback = true;
        break;
      }
      // 根据后端 ODR 给首帧和异常时间戳提供备用 dt。
      // ★ 同上：帧 dt 由唯一真源派生，避免与 ODR 失配导致 EKF 每帧积分欠量
      s_fifo_frame_dt_s = 1.0 / static_cast<double>(bfs_imu_odr::kOdrHz);
      // ★ 2026-11-11 P0：dt 改由芯片 FIFO 时间戳差分驱动（根治时间轴失配）。
      //   芯片时间戳 16 位、TMST_RESOL=0 时分辨率 1µs，回绕周期 65536µs；
      //   帧间隔约 600µs 远小于回绕周期，16 位无符号减法自动处理回绕。
      //   背景：标称 ODR 1600 但实测 1656~1685（RC 晶振 ±5%），原固定 dt
      //   有 3.5% 系统误差；一旦按"最新优先"丢帧，误差会放大数倍并让 EKF 发散
      //   （2026-11-11 实测 rpy 145°、vel 782 m/s）。用芯片自己的时钟做时间轴后，
      //   丢帧与否都不影响积分正确性。
      //   异常保护：首帧 / 差分为 0 / 差分 >10ms（明显异常）一律回退固定值。
      {
        const uint16_t ts_now = rs.timestamp;
        const uint16_t dts_us = static_cast<uint16_t>(ts_now - s_imu_prev_ts);
        s_imu_last_dts_us = dts_us;
        if (s_imu_prev_ts != 0U && dts_us != 0U && dts_us <= 10000U)
        {
          s_fifo_frame_dt_s = static_cast<double>(dts_us) * 1e-6;
        }
        s_imu_prev_ts = ts_now;
      }
      const uint32_t t_frame0 = micros();
      s_ring_processing = true;
      any = readIMUData() || any;
      s_ring_processing = false;
      const uint32_t dt_frame = micros() - t_frame0;
      s_frame_us_sum += dt_frame;
      s_frame_cycles++;
      if (dt_frame > s_frame_us_max) { s_frame_us_max = dt_frame; }
      s_drain_frames++;
    }
    return any;
    }
  }
#endif
#ifdef BFS_IMU_PROF
  const uint32_t t_prof_start = micros();
  uint32_t t_prof_mag = 0;
  uint32_t t_prof_madg = 0;
#endif
  // ★2026-11-01 防御：IMU 已由全局对象改为 setup() 中创建的指针，
  //   极端时序（初始化失败后仍有任务调用）下判空，按“无数据”处理。
  if (IMU == nullptr)
  {
    return false;
  }

  // 检查 IMU 数据是否就绪（型号无关接口；1 = 有新样本）
  //
  // ★ 2026-11-09 关键修复：ring 模式下不能再判 DRDY。
  //   样本由 ISR 从硬件 FIFO 取出（readFifo 返回 >0 才入 ring，本身就是"有新数据"
  //   的证明）。而 dataReady() 读的 INT1_STATUS0 是**读清**寄存器：同一拍内处理
  //   16 帧时，第 1 帧把 DRDY 读清，余下 15 帧全部在这里被拒。
  //   后果有两层：①ins_imu_health 的 sample_count 每 5ms 只 +1 → rate 显示 200Hz；
  //   ②EKF 实际只用到 1/16 的样本，固定 dt 却按每帧给，动态下积分时间不足。
  bool sample_ready = false;
#ifdef BFS_IMU_ISR_RING
  // 递归处理 ring 样本时，注入的就是刚取到的新帧，直接放行。
  sample_ready = s_ring_processing ? true : (IMU->dataReady() == 1);
#else
  sample_ready = (IMU->dataReady() == 1);
#endif
  if (sample_ready)
  {
#ifdef BFS_IMU_PROF
    const uint32_t t_spi_end = micros();
#endif
    // ========================================================================
    // 步骤 1: 计算时间差 (Delta Time)
    // ========================================================================
    static unsigned long lastTimeMicros = 0;    // 静态变量，记录上次调用的时间
    unsigned long currentTimeMicros = micros(); // 获取当前时间（微秒）

    // ★ 2026-11-09：批量 FIFO 帧走固定 dt（=1/ODR），不用 micros() 差分。
    //   差分会把"同一拍内处理 16 帧"误算成每帧只隔几微秒，积分严重偏小。
    double deltaTimeSecs;
    if (s_fifo_frame_dt_s > 0.0)
    {
      deltaTimeSecs = s_fifo_frame_dt_s;
    }
    else
    {
      // 如果是首次运行，则使用一个小的默认时间差；否则，计算实际时间差
      deltaTimeSecs = (lastTimeMicros == 0) ? 0.0001 : (currentTimeMicros - lastTimeMicros) / 1000000.0;
    }
    lastTimeMicros = currentTimeMicros; // 更新上次时间戳

    // 防御性编程：防止因系统计时问题导致时间差为零或负数，这会破坏姿态解算
    if (deltaTimeSecs <= 0)
    {
      deltaTimeSecs = 0.0005; // 分配一个合理的最小时间差
    }

    // ========================================================================
    // 步骤 2: 读取原始数据 (Raw Data Acquisition)
    // ========================================================================
    // 读取 IMU 原始数据（型号无关接口，输出单位 g / dps）
    // 加速度计单位: g (重力加速度倍数)
    float raw_ax_g = IMU->accX();
    float raw_ay_g = IMU->accY();
    float raw_az_g = IMU->accZ();
    // 陀螺仪单位: dps (度/秒)
    float raw_gx_dps = IMU->gyrX();
    float raw_gy_dps = IMU->gyrY();
    float raw_gz_dps = IMU->gyrZ();

    // ---- 原始值留档（2026-11-07，诊断用）--------------------------------
    // 这里是校准/滤波/轴变换**之前**唯一的位置：存的是传感器原始轴序 RUB、
    // acc=g、gyr=dps。目的：让"是滤波吃掉了信号还是传感器本来就抖"可证伪。
    // ★ 只做全局赋值与环形入档，不改变本函数后续任何数据通路；
    //   DBG `imuraw` 与 AnoVars watch 都在主循环读，无并发问题。
    g_imu_raw_acc_g[0] = raw_ax_g;
    g_imu_raw_acc_g[1] = raw_ay_g;
    g_imu_raw_acc_g[2] = raw_az_g;
    g_imu_raw_gyr_dps[0] = raw_gx_dps;
    g_imu_raw_gyr_dps[1] = raw_gy_dps;
    g_imu_raw_gyr_dps[2] = raw_gz_dps;
    {
      ImuRawSample raw_sample{};
      raw_sample.acc_g[0] = raw_ax_g;
      raw_sample.acc_g[1] = raw_ay_g;
      raw_sample.acc_g[2] = raw_az_g;
      raw_sample.gyr_dps[0] = raw_gx_dps;
      raw_sample.gyr_dps[1] = raw_gy_dps;
      raw_sample.gyr_dps[2] = raw_gz_dps;
      raw_sample.stamp_us = static_cast<uint32_t>(currentTimeMicros);
      s_imu_raw_channel.push(raw_sample);
    }

    // ========================================================================
    // 步骤 3: 自动校准与修正 (Auto-Calibration & Correction)
    // ========================================================================

    // 转换角速度为 rad/s (校准模块和后续解算都需要 rad/s)
    float gx_rads = raw_gx_dps * DEG_TO_RAD;
    float gy_rads = raw_gy_dps * DEG_TO_RAD;
    float gz_rads = raw_gz_dps * DEG_TO_RAD;

    // 3.2 获取当前解锁状态
    // raw_rc_values[4] 是通道5，>1500 表示解锁。
    // 只有在未解锁（Locked/Disarmed）状态下，才允许进入校准模式。
    bool is_armed = (raw_rc_values[4] > 1500);

    // 3.3 更新校准器状态
    // 该函数会自动检测静止状态，并在满足条件后采集数据、计算零偏。
    // 如果刚刚完成了一次校准，返回 true，我们可以打印调试信息。
    if (imuCalibrator.update(gx_rads, gy_rads, gz_rads, raw_ax_g, raw_ay_g, raw_az_g, is_armed))
    {
      Serial8.println(">> IMU Re-Calibration Completed!");
      imuCalibrator.printDebug(Serial8);
    }

    // 3.4 应用校准参数
    // apply() 函数会修改传入的变量：
    imuCalibrator.apply(gx_rads, gy_rads, gz_rads, raw_ax_g, raw_ay_g, raw_az_g);

    // 3.5 将校准后的数据转换回原流程需要的单位 (g 和 dps)
    float gx_cal_dps = gx_rads * RAD_TO_DEG;
    float gy_cal_dps = gy_rads * RAD_TO_DEG;
    float gz_cal_dps = gz_rads * RAD_TO_DEG;

    // ========================================================================
    // 步骤 4: 低通滤波 (Low-Pass Filtering)
    // ========================================================================
    // 使用校准后的数据进行滤波。
    // 传感器物理安装定义的坐标系为：右(X+), 上(Y+), 后(Z+)
    float axFilteredRaw = accelXFilter.filter(raw_ax_g);  // 滤波加速度X (单位: g)
    float ayFilteredRaw = accelYFilter.filter(raw_ay_g);  // 滤波加速度Y (单位: g)
    float azFilteredRaw = accelZFilter.filter(raw_az_g);  // 滤波加速度Z (单位: g)
    float gxFilteredRaw = gyroXFilter.filter(gx_cal_dps); // 滤波陀螺仪X (单位: dps)
    float gyFilteredRaw = gyroYFilter.filter(gy_cal_dps); // 滤波陀螺仪Y (单位: dps)
    float gzFilteredRaw = gyroZFilter.filter(gz_cal_dps); // 滤波陀螺仪Z (单位: dps)

    // ========================================================================
    // 步骤 4.5: 高频振动监测（不改变任何控制/导航数据通路）
    // ========================================================================
    // hp = raw − lp 是软件低通的补滤波器（高通），保留低通截止（fc≈6/16 Hz）以上
    // 的带内能量。`ins_vibration_adaptive.h` 的 0.5 Hz 高通吃在低通**之后**，
    // 对弹载 80–120 Hz 主谱只有 2–8% 灵敏度，而本通道在 2 kHz 历元上直接测到。
    {
      const float hf_raw_g[3] = {raw_ax_g, raw_ay_g, raw_az_g};
      const float hf_lp_g[3] = {axFilteredRaw, ayFilteredRaw, azFilteredRaw};
      g_ins_hf_vibration.Update(hf_raw_g, hf_lp_g, static_cast<float>(deltaTimeSecs));
    }

    // ========================================================================
    // 步骤 5: 第一次坐标变换 (Sensor Frame -> Body Frame)
    // ========================================================================
    // 传感器系 (右-上-后) -> 机体系
    // ★ 2026-08-07 实机轴重映射（构型迁移修正）：
    //   旧 VTVL 项目板子安装 = NED 标准（x 水平前 / z 竖直下）；
    //   纵列双发 VTOL 悬停构型约定 x_b=机头(竖直朝天) / z_b=水平后。
    // ★ 与原始 VTVL 实飞存档版完全一致（板子安装未变，响应逻辑必须一致）：
    //   机体X (前) = -传感器Z (后)
    //   机体Y (右) = +传感器X (右)
    //   机体Z (下) = -传感器Y (上)   ← z_b = 推力轴（机头朝天时指向地面）
    //   手性：bX×bY = (-sZ)×(sX) = -sY = bZ ✓ 右手系
    //   ⚠️ 关键：此约定下"机头竖直朝天静止"解算为 roll=pitch=0（悬停基态），
    //      天然避开欧拉奇异点。2026-08-07 曾误改为"x_b 竖直"，导致
    //      pitch≈+89° 落进万向锁、roll 与 Heading 退化耦合（实测
    //      roll=-110/Heading=-121，二者和≈-231），打杆与目标姿态关系错乱。
    float axBody = -azFilteredRaw;
    float ayBody = axFilteredRaw;
    float azBody = -ayFilteredRaw;
    float gxBody = -gzFilteredRaw; // 陀螺仪应用相同的旋转关系
    float gyBody = gxFilteredRaw;
    float gzBody = -gyFilteredRaw;

    // EKF使用与IMU_Packet一致的轻微低通后FRD机体系数据，避免平均值和增量路径数据源不一致。
#ifdef BFS_NAVIGATION_RAW_IMU_INCREMENT
    // 导航累加（均值 + 双子样增量）改用**未过软件低通**的同轴映射值，绕开低通的
    // 时变群延迟；惯导健康 Failed 时由选择器回退到滤波值（含 5 s 后持）。
    // ★ 打开本宏即刻意打破上行"与 IMU_Packet 同源"的口径：导航侧吃未滤波增量，
    //   IMU_Packet/Madgwick/控制侧仍吃滤波值——§4.24 的提带宽正是靠这个不一致。
    // 低通在传感器系做、轴映射是定常带符号置换，两者可交换 ⇒ 这里的 raw 分支
    // 与"SIL 里先映射后低通"逐轴等价。Madgwick 与控制侧不受影响（仍用 axBody 等）。
    // ★ 自参考回路：`acc_sum_*` 同时喂 IMU 健康监测（navigation_task 的 Failed 判据），
    //   而 Failed 又决定本拍用哪一路 ⇒ 提带宽后监测吃的是 raw 样本（方差更大，
    //   但饱和/振动按模块不变量只进 Warning、不进 Failed）。该回路只由 47 格矩阵
    //   （41/47 逐 seed 不变、无格变差 >1%）与 K2 四风险格 nrfb=0 覆盖，实机需盯
    //   navi_raw/navi_fb 占空比。
    constexpr uint8_t kImuHealthFailed = 2U; // 与 ins_imu_health.h::ImuHealthState 一致

    // 两条路径共用同一份 RUB→FRD 置换（宿主 T10–T13 锁死）；选源必须六轴一次性
    // 取齐（`NavImuSelectIncrement` 返回整结构），不允许逐轴混选。
    const float accel_rub_filtered_g[3] = {axFilteredRaw, ayFilteredRaw, azFilteredRaw};
    const float gyro_rub_filtered_dps[3] = {gxFilteredRaw, gyFilteredRaw, gzFilteredRaw};
    const bfs::NavImuBodySample nav_body_filtered =
        bfs::NavImuSensorRubToBodyFrd(accel_rub_filtered_g, gyro_rub_filtered_dps);

    static bfs::NavImuIncrementSelector s_nav_increment_sel(
        true, bfs::NavImuIncrementSelector::kDefaultHoldTicks);
    const bfs::NavImuSource nav_source = s_nav_increment_sel.select(
        g_imu_health_state == kImuHealthFailed);
    g_nav_increment_raw_ticks = s_nav_increment_sel.rawTicks();
    g_nav_increment_fallback_ticks = s_nav_increment_sel.fallbackTicks();

    const float accel_rub_raw_g[3] = {raw_ax_g, raw_ay_g, raw_az_g};
    const float gyro_rub_raw_dps[3] = {gx_cal_dps, gy_cal_dps, gz_cal_dps};
    const bfs::NavImuBodySample nav_body_raw =
        bfs::NavImuSensorRubToBodyFrd(accel_rub_raw_g, gyro_rub_raw_dps);
    const bfs::NavImuBodySample nav_body =
        bfs::NavImuSelectIncrement(nav_body_filtered, nav_body_raw, nav_source);

    const float accel_body_x_mps2 = nav_body.accel_g[0] * G_TO_MS2;
    const float accel_body_y_mps2 = nav_body.accel_g[1] * G_TO_MS2;
    const float accel_body_z_mps2 = nav_body.accel_g[2] * G_TO_MS2;
    const float gyro_body_x_radps = nav_body.gyro_dps[0] * DEG_TO_RAD;
    const float gyro_body_y_radps = nav_body.gyro_dps[1] * DEG_TO_RAD;
    const float gyro_body_z_radps = nav_body.gyro_dps[2] * DEG_TO_RAD;
#else
    const float accel_rub_filtered_g[3] = {axFilteredRaw, ayFilteredRaw, azFilteredRaw};
    const float gyro_rub_filtered_dps[3] = {gxFilteredRaw, gyFilteredRaw, gzFilteredRaw};
    const bfs::NavImuBodySample nav_body =
        bfs::NavImuSensorRubToBodyFrd(accel_rub_filtered_g, gyro_rub_filtered_dps);

    const float accel_body_x_mps2 = nav_body.accel_g[0] * G_TO_MS2;
    const float accel_body_y_mps2 = nav_body.accel_g[1] * G_TO_MS2;
    const float accel_body_z_mps2 = nav_body.accel_g[2] * G_TO_MS2;
    const float gyro_body_x_radps = nav_body.gyro_dps[0] * DEG_TO_RAD;
    const float gyro_body_y_radps = nav_body.gyro_dps[1] * DEG_TO_RAD;
    const float gyro_body_z_radps = nav_body.gyro_dps[2] * DEG_TO_RAD;
#endif

#ifdef BFS_IMU_PROF
    const uint32_t t_pre_end = micros();
#endif
    noInterrupts();
    acc_sum_x += accel_body_x_mps2;
    acc_sum_y += accel_body_y_mps2;
    acc_sum_z += accel_body_z_mps2;

    gyro_sum_x += gyro_body_x_radps;
    gyro_sum_y += gyro_body_y_radps;
    gyro_sum_z += gyro_body_z_radps;

    if (imu_delta_sample_count < NAV_IMU_DELTA_BUFFER_SIZE)
    {
      const int imu_delta_idx = imu_delta_sample_count;
      imu_delta_theta_x[imu_delta_idx] = gyro_body_x_radps * deltaTimeSecs;
      imu_delta_theta_y[imu_delta_idx] = gyro_body_y_radps * deltaTimeSecs;
      imu_delta_theta_z[imu_delta_idx] = gyro_body_z_radps * deltaTimeSecs;
      imu_delta_v_x[imu_delta_idx] = accel_body_x_mps2 * deltaTimeSecs;
      imu_delta_v_y[imu_delta_idx] = accel_body_y_mps2 * deltaTimeSecs;
      imu_delta_v_z[imu_delta_idx] = accel_body_z_mps2 * deltaTimeSecs;
      imu_delta_dt_s[imu_delta_idx] = deltaTimeSecs;
      imu_delta_time_sum_s += deltaTimeSecs;
      imu_delta_sample_count++;
    }
    else
    {
      imu_delta_overflow = true;
    }

    imu_sample_count++;
    interrupts();
#ifdef BFS_IMU_PROF
    const uint32_t t_delta_end = micros();
#endif

    // ========================================================================
    // 步骤 6: 第二次坐标变换 (Body Frame -> Madgwick Frame)
    // ========================================================================
    // 机体FRD系 -> Madgwick算法输入系 (伪NWU/FLU)
    // 这一步是为了适配 Madgwick 算法的内部坐标系定义。
    // ★ 与原始 VTVL 实飞存档版完全一致：算法输入 X 取 +机体 X、
    //   算法输入 Y 取 −机体 Y、算法输入 Z 取 −机体 Z。

    float axForMadgwick = axBody;
    float ayForMadgwick = -ayBody;
    float azForMadgwick = -azBody;
    float gxForMadgwick_dps = gxBody;
    float gyForMadgwick_dps = -gyBody;
    float gzForMadgwick_dps = -gzBody;

    // ========================================================================
    // 步骤 7: 使用Madgwick算法更新姿态估计
    // ========================================================================
    // 7.1 磁力计非阻塞轮询（无论是否馈入姿态解算都保持采样新鲜）：
    //     驱动内部 FSM 限速，绝大多数调用只做一次 micros() 比较（~微秒级）；
    //     I2C 事务仅在采样点发生（IST8310 约每 7ms、QMC5883L 约每 10ms 一次突发读）。
    //     输出已由 MagSensor 层完成椭球标定（若有效）并对齐到机体 FRD。
#ifdef BFS_IMU_PROF
    const uint32_t t_mag_start = micros();
#endif
    // 解锁或进入失联保护立即终止采样，禁止在飞行中触发拟合或改写标定。
    if ((magSensor.guideActive() || magSensor.calCollecting()) &&
        (g_is_unlocked || failsafe_in_flight || raw_rc_values[4] > 1500))
    {
      magSensor.guideStop();
      magSensor.calStop();
      magSensor.forgetFit();
    }
    if (magSensor.isPresent())
    {
      magSensor.update();
    }

    // 7.1b 大疆式两圈引导校准状态机（DBG `magcal guided`；判定帧率 = IMU 帧率）
    if (magSensor.guideActive())
    {
      // SI 单位转换：g → m/s²、dps → rad/s（axBody/gxBody 为机体系 FRD）。
      // ★ 符号约定：MagCalGuide 的姿态门期望「重力方向」（水平阶段 az≈+g、
      //   机头朝下阶段 ax≈+g，见 MagCalGuide.h 姿态门）；而 axBody/ayBody/azBody
      //   是比力（支撑力，静止机头朝天时 az≈−g）。必须取反后再喂入，否则两个
      //   阶段的姿态门永远不通过，引导校准一帧都采不到、无法推进。
      //   同源共轴 VTVL 固件 2026-11-15 户外标定实测确认此约定（其 main.cpp
      //   显式取反并注释「否则姿态门都会永远不通过」）；本调用点此前漏了取反。
      //   回归锚点：test_host/test_mag_guide.cpp S9（比力直接喂入必须被拒绝）。
      const float accFrd[3] = {-axBody * G_TO_MS2, -ayBody * G_TO_MS2, -azBody * G_TO_MS2};
      const float gyrFrd[3] = {gxBody * DEG_TO_RAD, gyBody * DEG_TO_RAD, gzBody * DEG_TO_RAD};
      magSensor.guideUpdate(accFrd, gyrFrd, micros());
    }
#ifdef BFS_IMU_PROF
    t_prof_mag = micros() - t_mag_start;
#endif

#ifdef BFS_IMU_PROF
    const uint32_t t_madg_start = micros();
#endif
#ifdef BFS_IMU_ATT_DECIMATE
    static uint16_t s_att_div = 0;
    static float s_att_dt = 0.0f;
    s_att_dt += static_cast<float>(deltaTimeSecs);
    const bool do_attitude = (++s_att_div >= 7U);
    const float attitude_dt_s = do_attitude ? s_att_dt : 0.0f;
    if (do_attitude) { s_att_div = 0; s_att_dt = 0.0f; }
#else
    const bool do_attitude = true;
    const float attitude_dt_s = static_cast<float>(deltaTimeSecs);
#endif
    if (do_attitude)
    {
    if (kMagFeedMadgwick)
    {
      // 7.2 磁力计馈入路径（开关 kMagFeedMadgwick，见文件头）
      if (magSensor.fresh())
      {
        // 1. 读取统一 FRD 样本 (单位: uT)
        MagSample mag_frd = magSensor.sampleFRD();

        // 2. 执行坐标系映射：机体 FRD(前右下) -> Madgwick 输入系 (前左上)
        //    即 (x, -y, -z)，与下方加速度计/陀螺仪的 FLU 转换约定一致。
        double mx_flu = mag_frd.x;
        double my_flu = -mag_frd.y;
        double mz_flu = -mag_frd.z;

        // 3. 传入 Madgwick 算法
        madgwick.update(
            gxForMadgwick_dps,
            gyForMadgwick_dps,
            gzForMadgwick_dps,
            axForMadgwick,
            ayForMadgwick,
            azForMadgwick,
            mx_flu,
            my_flu,
            mz_flu,
            attitude_dt_s);
      }
      else
      {
        // 尚无有效磁样本：回退纯 IMU
        madgwick.updateIMU(
            gxForMadgwick_dps,
            gyForMadgwick_dps,
            gzForMadgwick_dps,
            axForMadgwick,
            ayForMadgwick,
            azForMadgwick,
            attitude_dt_s);
      }
    }
    else
    {
      // 输入参数：陀螺仪(dps), 加速度计(g), 时间差(s)
      madgwick.updateIMU(
          gxForMadgwick_dps,
          gyForMadgwick_dps,
          gzForMadgwick_dps,
          axForMadgwick,
          ayForMadgwick,
          azForMadgwick,
          deltaTimeSecs);
    }

#ifdef BFS_IMU_PROF
    t_prof_madg = micros() - t_madg_start;
#endif
    // ========================================================================
    // 步骤 8: 获取并打包姿态数据 (Data Packing)
    // ========================================================================
    // 从Madgwick获取原始的 q_FLU_from_NWU 四元数
    double q_flu_nwu[4];
    madgwick.getQuaternion(q_flu_nwu);
    Quaternion q_FLU_from_NWU = {q_flu_nwu[0], q_flu_nwu[1], q_flu_nwu[2], q_flu_nwu[3]};

    // 定义修正四元数，将算法输出转换为 NED->机体 标准
    // 新机体系（x=竖直机头）：静止机头朝天 = 相对 NED 绕 y 转 -90°
    //   （x_b = -z_NED：绕 NED y 轴 -90° 把 x 转到 -z ✓）
    // ★ 与原始 VTVL 实飞存档版完全一致：绕 X 轴旋转 180°
    // （FLU→FRD：y/z 同时取反，即 q = {w=0, x=1, y=0, z=0}）
    Quaternion q_FRD_from_FLU = {0.0, 1.0, 0.0, 0.0};
    Quaternion q_NWU_from_NED = {0.0, -1.0, 0.0, 0.0}; // 绕X轴旋转-180度

    // 执行转换: q_FRD_from_NED = q_FRD_from_FLU * q_FLU_from_NWU * q_NWU_from_NED
    Quaternion temp_q = quaternionMultiply(q_FRD_from_FLU, q_FLU_from_NWU);
    Quaternion q_FRD_from_NED = quaternionMultiply(temp_q, q_NWU_from_NED);
    q_FRD_from_NED = normalizeQuaternion(q_FRD_from_NED);

    // 更新用于显示的辅助变量
    icm_Qw = q_FRD_from_NED.w;
    icm_Qx = q_FRD_from_NED.x;
    icm_Qy = q_FRD_from_NED.y;
    icm_Qz = q_FRD_from_NED.z;

    /* =========================================================
     *  姿态解算：获取当前机体欧拉角（Roll / Pitch / Yaw）
     * ---------------------------------------------------------
     *  1. 从 Madgwick 滤波器读取 NED 系下的姿态角（弧度）
     *  2. 叠加长沙地区磁偏角，得到真航向
     *  3. 将结果同步至 AHRS 数据包与全局调试变量
     * ========================================================= */

    // 磁偏角补偿当前关闭：Madgwick 由伪磁/未标定磁力计驱动时，叠加长沙磁偏角
    // （约 -4.13°）只会把未标定的航向基准再平移，故暂不引入（见文件头 note）。
    double roll, pitch, yaw; // 机体欧拉角（弧度）

    // 1. 获取磁航向 (NED系, -PI ~ +PI)
    madgwick.getEulerAngles_NED_FRD(roll, pitch, yaw);

    // 2. 真航向 = 磁航向 + 磁偏角（西偏为负）；当前关闭，见上方说明。

    // 3. 归一化到 [-PI, +PI]：由下方 wrapAnglePi() 统一完成（避免与 0/2π
    //    边界处的 EKF/AHRS 差值跳变冲突），此处不再手写分支。

    // 后台 AHRS 航向叠加 EKF 校正偏置，保持与 EKF 航向基准对齐。
    backup_ahrs_roll = roll;
    backup_ahrs_pitch = pitch;
    // 内部计算统一使用 [-pi, pi]，避免0/2pi边界导致EKF/AHRS差值出现跳变。
    backup_ahrs_yaw = wrapAnglePi(static_cast<float>(yaw) + ahrs_yaw_correction_rad);
    Quaternion corrected_backup_q = eulerToQuaternion(backup_ahrs_roll,
                                                      backup_ahrs_pitch,
                                                      backup_ahrs_yaw);
    backup_ahrs_Qw = corrected_backup_q.w;
    backup_ahrs_Qx = corrected_backup_q.x;
    backup_ahrs_Qy = corrected_backup_q.y;
    backup_ahrs_Qz = corrected_backup_q.z;

    // AHRS_Packet 由 navigation_task.cpp 的 EKF 输出桥统一写入，
    // IMU 任务只维护 backup_ahrs_* 后台变量供 EKF 输出桥在 GNSS 失效时回退使用。

    icm_Roll = backup_ahrs_roll; // 同步至后台 AHRS 调试变量
    icm_Pitch = backup_ahrs_pitch;
    icm_Yaw = wrapAngleTwoPi(backup_ahrs_yaw);
    }
    // ========================================================================
    // 步骤 9: 打包处理后的传感器数据 (IMU Packet)
    // ========================================================================
    // 将机体坐标系下的数据存入IMU数据包，并转换为标准单位 (rad/s, m/s^2)
    // 注意：这里使用的是 axBody, gxBody，它们源自校准并滤波后的数据

    IMU_Packet.gyroscope_x = gxBody * DEG_TO_RAD; // 角速度 (rad/s)
    IMU_Packet.gyroscope_y = gyBody * DEG_TO_RAD;
    IMU_Packet.gyroscope_z = gzBody * DEG_TO_RAD;
    icm_gyro_x = gxBody * DEG_TO_RAD; // 更新全局辅助变量
    icm_gyro_y = gyBody * DEG_TO_RAD;
    icm_gyro_z = gzBody * DEG_TO_RAD;

    IMU_Packet.accelerometer_x = axBody * G_TO_MS2; // 加速度 (m/s^2)
    IMU_Packet.accelerometer_y = ayBody * G_TO_MS2;
    IMU_Packet.accelerometer_z = azBody * G_TO_MS2;
    icm_accel_x = axBody * G_TO_MS2; // 更新全局辅助变量
    icm_accel_y = ayBody * G_TO_MS2;
    icm_accel_z = azBody * G_TO_MS2;

    // IMU 芯片温度：1 Hz 更新，用于后续温漂建模/诊断（型号无关接口）。
    static uint32_t last_temp_ms = 0;
    if (millis() - last_temp_ms >= 1000U)
    {
      last_temp_ms = millis();
      const float t_c = IMU->dieTempC();
      if (std::isfinite(t_c)) imu_die_temp_c = t_c;
    }

#ifdef BFS_IMU_PROF
    {
      const float total = static_cast<float>(micros() - t_prof_start);
      g_imu_prof_total_us = 0.9f * g_imu_prof_total_us + 0.1f * total;
      g_imu_prof_mag_us = 0.9f * g_imu_prof_mag_us + 0.1f * static_cast<float>(t_prof_mag);
      g_imu_prof_madg_us = 0.9f * g_imu_prof_madg_us + 0.1f * static_cast<float>(t_prof_madg);
      const float spi_us = static_cast<float>(t_spi_end - t_prof_start);
      const float pre_us = static_cast<float>(t_pre_end - t_spi_end);
      g_imu_prof_spi_us = 0.9f * g_imu_prof_spi_us + 0.1f * spi_us;
      const float delta_us = static_cast<float>(t_delta_end - t_pre_end);
      g_imu_prof_pre_us = 0.9f * g_imu_prof_pre_us + 0.1f * pre_us;
      g_imu_prof_delta_us = 0.9f * g_imu_prof_delta_us + 0.1f * delta_us;
    }
#endif
    return true; // 返回成功标志，表示姿态已更新
  }
  return false;
}

void handleImuTask()
{
  static bool hil_crsf_active = false;
  // Serial8 的最新样本送给控制与遥测，同一批样本的累加值交给导航。
  // 此协议不携带子样时标，走导航已有的均值和实测周期路径，不合成双子样时间。
  if (g_hil_mode)
  {
    const hil_link::UpFrame f = hil_link::poll(Serial8);

    // ★ 文本逃生（2026-12-05）：上位机在 Serial8 上发 "hil off\n" 即可退出。
    //   没有这条通道时只能接 Serial6 发命令或断电复位——实测上位机 close()
    //   写的 hil off 会被二进制解析器当垃圾丢掉，板子永远停在 HIL 模式；
    //   而 HIL 下行是 50Hz 持续回帧，下一次 open() 等不到静默窗口（12s 超时），
    //   结果就是「每次重连都得先复位板子」。
    // 超时只结束会话，输出安全门由开机模式保持，不随 g_hil_mode 改变。
    const bool sensorLost=run_mode::bench() && pilot_hil::receiver().expired(millis(),g_hil_last_imu_ms,
        g_hil_last_baro_ms,hil_link::kImuTimeoutMs,hil_link::kBaroTimeoutMs);
    if (f.exit_requested || sensorLost)
    {
      g_hil_mode = false;
      hil_link::monitoring()=false;
      resetHilGnssInput();
      g_hil_last_rc_ms = 0U;
      resetHilImuInput();
      g_hil_last_baro_ms = 0U;
      isLinkUp = false;  // 退出即断链，等真实接收机重新建立
#ifdef BFS_UNIFIED_RUN_MODE
      run_mode::physical()=run_mode::PhysicalRc{}; // 会话结束后必须重新观察真实低档。
      if (run_mode::automatic()) for (int n=Serial1.available();n>0;--n) Serial1.read();
#endif
      hil_crsf_active=false;
      if (run_mode::bench()) {
        pilot_hil::receiver().reset();
        g_is_unlocked=false;
        failsafe_in_flight=false;
      }
      hil_link::resetParser();
      if (sensorLost) Serial8.println(F("[DBG] HIL OFF SENSOR_TIMEOUT LOCKED"));
      else if (run_mode::pilot()) Serial8.println(F("[DBG] HIL OFF PILOT LOCKED"));
      else Serial8.println(F("[DBG] HIL OFF (text command on Serial8)"));
      return;
    }

    const uint32_t now_ms = millis();
#ifdef BFS_UNIFIED_RUN_MODE
    // 仅已禁物理输出的自动 HIL 可在注入串口执行任务，仍走真实授权、时效和包线检查。
    if (f.routeLength && run_mode::automatic() && !run_mode::outputs() && hil_link::monitoring() &&
        Serial8.availableForWrite()>=mission::kReplyBytes+6) {
      uint8_t ack[mission::kReplyBytes+6]={0xAA,0x55,hil_link::kTypeMissionAck,mission::kReplyBytes};
      if (mission::exchange(mission::controller(),now_ms,f.route,f.routeLength,ack+4)==mission::kReplyBytes) {
        const uint16_t crc=hil_link::crc16(ack+2,mission::kReplyBytes+2);
        ack[mission::kReplyBytes+4]=uint8_t(crc>>8);ack[mission::kReplyBytes+5]=uint8_t(crc);
        Serial8.write(ack,sizeof(ack));
      }
    }
#endif
    if (f.imu.valid)
    {
      icm_gyro_x = f.imu.gyro[0];
      icm_gyro_y = f.imu.gyro[1];
      icm_gyro_z = f.imu.gyro[2];
      icm_accel_x = f.imu.accel[0];
      icm_accel_y = f.imu.accel[1];
      icm_accel_z = f.imu.accel[2];
      IMU_Packet.gyroscope_x = f.imu.gyro[0];
      IMU_Packet.gyroscope_y = f.imu.gyro[1];
      IMU_Packet.gyroscope_z = f.imu.gyro[2];
      IMU_Packet.accelerometer_x = f.imu.accel[0];
      IMU_Packet.accelerometer_y = f.imu.accel[1];
      IMU_Packet.accelerometer_z = f.imu.accel[2];
      acc_sum_x+=f.accel_sum[0]; acc_sum_y+=f.accel_sum[1]; acc_sum_z+=f.accel_sum[2];
      gyro_sum_x+=f.gyro_sum[0]; gyro_sum_y+=f.gyro_sum[1]; gyro_sum_z+=f.gyro_sum[2];
      imu_sample_count+=f.imu_count;
      imu_read_success = true;
      g_hil_last_imu_ms = now_ms;
    }
    if (!run_mode::pilot() && f.rc.valid)
    {
      // 遥控注入：写 raw_rc_values 并置链路有效，让解锁判据（CH5>1500）与
      // 各模式开关走真实逻辑，不需要接真遥控器。
      for (int i = 0; i < 16; ++i)
      {
        raw_rc_values[i] = f.rc.ch[i];
      }
      isLinkUp = true;
      hil_crsf_active = false;
      g_hil_last_rc_ms = now_ms;
      if (run_mode::automatic()) pilot_hil::receiver().received(raw_rc_values,now_ms);
    }
    if (!run_mode::pilot() && f.crsf.valid)
    {
      // CRSF 原始字节透传：喂给固件自己的 CRSF 解析器，走与实飞完全相同的
      // 解析链（帧头/地址表/长度校验/CRC8/11bit 解包 → onPacketChannels →
      // packetChannels → raw_rc_values + isLinkUp）。与 0x02 直接写通道的区别是：
      // 0x02 只验证「通道值进得去」，0x04 连解析器本身一起验。
      crsf.injectBytes(f.crsf.bytes, f.crsf.len);
      hil_crsf_active = true;
    }
    else if (hil_crsf_active)
    {
      // 串口轮询在 HIL 中停用；没有新字节时仍要执行 CRSF 的原有超时检查。
      crsf.injectBytes(nullptr, 0);
    }
    if (run_mode::bench() && f.mag_valid) {
      auto &mag=hil_link::benchMag();
      for(int i=0;i<3;++i) mag.field[i]=f.mag[i];
      mag.stamp=micros();++mag.seq;
    }
    if (f.baro.valid)
    {
      // 气压注入：语义同 baro_altitude（相对起飞点向上为正）。
      // 注意 DPS310 驱动在 HIL 模式下已停写，否则这里会被 71Hz 的真实读数覆盖。
      baro_altitude = f.baro.alt_up_m;
      baro_altitude_raw = f.baro.alt_up_m;
      g_hil_last_baro_ms = now_ms;
    }
    if (f.gnss.valid)
    {
      // GNSS 注入：只做数据搬运，质量门限、降级融合、锚点重置全部走
      // navigation_task 的原逻辑，不因为来源是 HIL 而放宽任何判据。
      g_hil_gnss.publish(f.gnss, now_ms, micros());
    }
    // --- 四路独立的超时兜底 ---
    // 只停某一路时（例如上位机只停 IMU、遥控照发），飞控会拿冻结的旧值继续
    // 积分与控制，表现成「系统很稳」。这种虚假收敛比明显发散更难发现，
    // 所以每一路都要有自己的门限，不能只靠遥控超时兜底。
    if (!run_mode::pilot() && hil_link::rcTimedOut(now_ms, g_hil_last_rc_ms))
    {
      // ★ 安全兜底：上位机崩溃/拔线/进程被杀时不会再有 RC 帧进来。
      //   没有这一条，isLinkUp 会永远停在 true，飞控保持解锁——
      //   台架上等于「人走了、飞机还在解锁等着」。
      //   与真实遥测链路同一语义：超时即断链，后续由 flight_control 的
      //   isLinkUp 门控走安全分支。
      isLinkUp = false;
      g_hil_last_rc_ms = 0U;  // 复位，下次收到帧重新起算
    }
    if (hil_link::stale(now_ms, g_hil_last_imu_ms, hil_link::kImuTimeoutMs))
    {
      // IMU 停发：判失效。继续用最后一帧积分等于把姿态估计冻住，
      // 而控制环还在按冻结姿态输出，属于最危险的一类静默失效。
      imu_read_success = false;
      g_hil_last_imu_ms = 0U;
    }
    g_hil_gnss.expire(now_ms);
    if (hil_link::stale(now_ms, g_hil_last_baro_ms, hil_link::kBaroTimeoutMs))
    {
      // 气压停发：清时间戳，让 navigation_task 的气压观测门控生效，
      // 避免同一个高度值被反复观测把估计「钉住」。
      g_hil_last_baro_ms = 0U;
    }
    return;
  }
  hil_crsf_active = false;
  if (run_mode::bench()) { discardHardwareImu();return; }

#ifdef BFS_IMU_ISR_RING
  // 采样/处理由 2k ISR 捕获、Navigation 每5ms排空；本任务不再抢消费。
  imu_read_success = true;
  return;
#else
  imu_read_success = readIMUData(); // 读取并处理 IMU 数据
#endif

  // 如果IMU读取失败，点亮黄灯作为指示；成功则熄灭 (或根据其他传感器状态决定)
  if (!imu_read_success)
  {
    digitalWrite(LED_yellow, HIGH); // 指示IMU读取问题
  }
  else
  {
    // 黄灯也可能由DPS310控制，这里简化为仅IMU成功时熄灭，实际应用中可能需要更复杂的逻辑
    // if (dps310_read_success) digitalWrite(LED_yellow, LOW);
  }
}
