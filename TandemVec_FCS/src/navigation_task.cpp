/**
 * @file    navigation_task.cpp
 * @module  固件/导航（EKF 组合导航任务实现）
 * @brief   实现 200 Hz 导航状态机：IMU 双子样预测、静止/ZUPT/重力/AHRS 辅助、
 *          GNSS 位置速度更新、双矢量航向、气压高度、光流速度与输出桥
 * @details 输入：IMU 平均比力与角速度、双子样增量、UBX epoch 队列、DPS310 相对高度、
 *          光流速度/测距、MagSensor FRD 磁样本（缺测时仅调平）、DETA100（可选直出）；
 *          处理：取数（关中断快照）→ 静止检测 → EKF 初始化/预测 →
 *          静止辅助或 AHRS 姿态 → GNSS 全质量/降级更新或首次重锚 →
 *          光流速度 → 气压高度 → 输出桥（EKF→全局状态）；
 *          输出：`AHRS_Packet`/`INS_GNSS_Packet`/`Geodetic_Pos_Packet`/
 *          `relative_*`/`estimated_height`/`estimated_velocity` 与 `gnc_tel` 诊断。
 *          不变量：GNSS 只用本帧出队 epoch 快照；静止确认由外部速度可推翻；
 *          EKF 是唯一姿态输出源（DETA100 直出与未初始化两情形除外）。
 * @theory  姿态四元数右乘更新 q⊗Exp(ωΔt) @ref REF-120 §9.2 (9.2.14) p.268；
 *          比力方程 V̇ⁿ=Cⁿ_b f^b−(2ω_ie+ω_en)×Vⁿ+gⁿ @ref REF-120 §7.4 (7.4.6) p.189；
 *          双子样速度增量（旋转/划摇补偿）@ref REF-120 §9.6 (9.6.9)(9.6.17)(9.6.19) p.298–299；
 *          位置速率 L̇=V_N/(R_m+h) 等 @ref REF-120 §7.2/§8.1；
 *          KF 五方程与 Joseph 形式 @ref REF-121 §2.2.1 p.33–34、§2.2.4 p.42–43；
 *          NIS 门控/系统级 FDI @ref REF-121 §7.3.1 p.255–259；
 *          组合导航阻尼须用外来信息 @ref REF-121 §8.2.3 p.291；
 *          初始对准与航向可观性 @ref REF-120 §9.9 p.322–338；
 *          3-2-1 欧拉角 theta=-asin(R13) @ref MOD-002 §3
 * @frame   NED（北东地）/ FRD（前右下）；LLA 为 WGS84 弧度；机体系加速度为比力
 * @units   rad、rad/s、m、m/s、m/s²、s/ms/µs（时间）、°C、uT
 * @redline 四元数/双子样姿态更新、theta=-asin(R13)、ZUPT 与静止退出门限、
 *          GNSS R 地板、光流速度/测距双新鲜度通道、static gyro 的 throttle≥3% 跳过
 *          （逐条见行为保持红线清单与 TandemVec_FCS/AGENTS.md 踩坑记录）
 * @note    本文件是导航算法的主要“事实源”，但 EKF 内部方程在
 *          `lib/navigation-main/src/ekf_15_state.h`（fw-ekf 区域）。
 *          修改门限/参数前先读 AGENTS.md 的 EKF 踩坑记录与核查报告。
 * @see     `navigation_task.h`、`FW-NAV-代码理论核查.md`、`docs/04-数学建模/代码理论核查/`
 */

// 导航分段统计运行时开关（2026-12-05）：默认关闭，飞行零开销；
// DBG `prof nav on` / `navprof` 命令按需开启。
volatile bool g_navProfEnabled = false;
static constexpr double kGeoDegPerRad = 180.0 / 3.14159265358979323846;

#ifdef BFS_NAV_PROFILE
#include <stdint.h>
void recordNavProfileStage(uint8_t stage, uint32_t elapsed_us);
#define BFS_NAVIGATION_EMBEDDED_PROFILE_ENABLED 1
#define BFS_NAVIGATION_EMBEDDED_PROFILE_NOW_US() micros()
#define BFS_NAVIGATION_EMBEDDED_PROFILE_MARK(stage, elapsed_us) \
  recordNavProfileStage(static_cast<uint8_t>(stage), static_cast<uint32_t>(elapsed_us))
#endif

#include "sensor_imu.h"
#include "navigation_task.h"
#include "s05_link.h"
#include "math_utils.h"
#include "QuaternionMath.h"
#include "imu_odr_config.h"   // IMU 采样率唯一真源（健康判据的期望速率由它派生）
#include "accel_observer.h"   // 三轴运动加速度观测器（只读观测量，供上位机制导）
#include "hil_gnss_input.h"   // 注入 GNSS 的历元与新鲜度

#include "ins_gnss_dynamic_weight.h"
#include "ins_rtk_vertical_trust.h"
#include "ins_gnss_epoch_timing.h"
#include "ins_gnss_delay_auto.h"
#include "ins_vibration_adaptive.h"
#include "ins_vibration_hf.h"
#include "ins_inertial_reference.h"
#include "ins_bias_jump_monitor.h"
#include "ins_bias_temp_observer.h"
#include "ins_bias_temp_table.h"
#include "ins_param_align.h"
#include "ins_altitude_reference.h"
#include "ins_static_detector.h"
#include "ins_static_aid_profile.h"
#include "state_data.h"
#include "sensor_baro.h"

/**
 * @brief 判定当前气压高度是否可送入气压高度估计（EKF 与独立垂向 KF 共用同一新鲜度判据）
 * @return true = 气压样本有效且新鲜，或处于由注入通道供气压的 HIL/SIL 环境；false = 禁止融合气压
 * @details 实机非 HIL 下要求驱动 init 成功且样本年龄 ≤ kInsBaroMaxFusionAgeMs（默认 300 ms），
 *          防止气压计 init 失败后的初值 0.0 m 被当作真实气压反复融合（产生 fused 假绿并拉偏高度）。
 *          HIL 实板与 SIL 宿主构建中气压由仿真/上位机注入，不走 DPS310 采样统计（HIL 新鲜度由 hil_baro_fresh 另行门控）。
 */
static bool baroFusionObservationFresh()
{
#if defined(ARDUINO_ARCH_STM32) && !defined(FW_SIL_REAL_NAV)
  if (g_hil_mode)
  {
    return true;
  }
  const bfs::BaroSampleStatus bs = baroSampleStatus();
  return InsBaroObservationFresh(millis(), bs.last_sample_ms, bs.samples,
                                 baroMeasurementReady(), kInsBaroMaxFusionAgeMs);
#else
  return true;
#endif
}

// 室内（假原点）气压相对高度状态：相对高度以参考 EKF 高度为零点，
// 由气压+IMU 融合结果驱动，供室内定高控制环与 0x05 ALT_FU 遥测共同使用。
static double s_indoor_baro_ref_ekf_alt_m = 0.0;
static bool s_indoor_baro_ref_ready = false;
static float s_indoor_baro_conv_s = 0.0f;
static bool s_indoor_baro_conv_ok = false;

/**
 * @brief 推进室内气压相对高度的地面解锁收敛保持计时（每导航拍调用一次）
 * @param dt_s 本次导航周期步长 [s]
 * @note 非假原点或使用 DETA100 直出导航时清零，保证该判据只在假原点内置 EKF 模式成立。
 */
static void stepIndoorBaroConvergence(const float dt_s, const bool deta100_output_active)
{
  if (!nav_initialized_with_fake_origin || deta100_output_active)
  {
    s_indoor_baro_conv_s = 0.0f;
    s_indoor_baro_conv_ok = false;
    return;
  }
  float v_diag[3] = {0.0f, 0.0f, 0.0f};
  for (int i = 0; i < 3; ++i)
  {
    v_diag[i] = std::sqrt(std::fmax(nav_ekf.covariance_diag(3 + i), 0.0f));
  }
  const float vel_sigma = std::fmax(v_diag[0], std::fmax(v_diag[1], v_diag[2]));
  const float vel_pos_sigma =
      std::sqrt(std::fmax(nav_ekf.covariance_diag(2), 0.0f));
  const InsIndoorArmConvInput in{
      nav_system_initialized,
      nav_ekf.covariance_is_healthy(),
      baroFusionObservationFresh() && s_indoor_baro_ref_ready,
      vel_pos_sigma,
      vel_sigma,
      nav_ekf.tilt_sigma_rad() * 57.29578f,
      nav_ekf.body_xy_sigma_rad() * 57.29578f,
      nav_ekf.ned_vel_mps().norm()};
  if (InsIndoorBaroConvOk(in) && dt_s > 0.0f)
  {
    s_indoor_baro_conv_s += dt_s;
  }
  else
  {
    s_indoor_baro_conv_s = 0.0f;
  }
  s_indoor_baro_conv_ok = (s_indoor_baro_conv_s >= kInsIndoorArmHoldS);
}

void resetIndoorBaroRelativeHeightOrigin()
{
  s_indoor_baro_ref_ready = false;
  s_indoor_baro_conv_s = 0.0f;
  s_indoor_baro_conv_ok = false;
  if (baroFusionObservationFresh() && std::isfinite(nav_ekf.alt_m()))
  {
    s_indoor_baro_ref_ekf_alt_m = nav_ekf.alt_m();
    s_indoor_baro_ref_ready = true;
  }
}

bool indoorBaroRelativeHeightValid()
{
  return s_indoor_baro_ref_ready && baroFusionObservationFresh();
}

bool indoorBaroRelativeArmReady()
{
  return s_indoor_baro_conv_ok && indoorBaroRelativeHeightValid();
}
#ifdef BFS_PRELAUNCH_ALIGN_STABILITY_GATE
#include "ins_prelaunch_align.h"
#endif
// AHRS 重力方向门默认启用（2026-10-27 导弹 SIL：姿态 RMSE 6.6°→0.4°，
// VTOL 30 例验收失败集不变）。需要复现旧行为时定义
// BFS_DISABLE_AHRS_GRAVITY_DIR_GATE。
#if !defined(BFS_AHRS_GRAVITY_DIR_GATE) && !defined(BFS_DISABLE_AHRS_GRAVITY_DIR_GATE)
#define BFS_AHRS_GRAVITY_DIR_GATE
#endif
// 方向门原语无条件包含：运动段重力方向量测（g_att_aid_mode=1）恒定用它，
// 与 AHRS 门是否启用无关（2026-11-01）。
#include "ins_ahrs_gravity_gate.h"
// 无 GNSS 运动段姿态辅助的噪声模型与模式默认值（2026-11-01）。
#include "ins_gravity_aid_noise.h"
// AHRS 姿态辅助的机型策略：VTOL 低倾角包线内它约束姿态漂移，保留；
// 导弹/高动态构型在 GNSS 低刷新、延迟或振动下，Madgwick 重力参考会
// 被持续比力/振动污染（2026-10-27 SIL：5 Hz 5.79°、1 g 振动 6.95°）。
// 高动态构型建议定义 BFS_DISABLE_AHRS_ATTITUDE_AID 关闭该辅助。
#if defined(BFS_DISABLE_AHRS_ATTITUDE_AID)
#define BFS_AHRS_ATTITUDE_AID 0
#else
#define BFS_AHRS_ATTITUDE_AID 1
#endif
// AHRS/重力辅助的 GNSS 新鲜度门（2026-11-01 由 opt-in 改为默认启用）：
// 旧行为用“本帧 GNSS 是否出队”作条件，10 Hz GNSS / 200 Hz 导航下辅助
// 在 90% 的帧里都可尝试（导弹 SIL 2026-10-27：2022 次尝试/171 次融合）。
// 改为 data-fresh（GNSS_NAV_DATA_TIMEOUT_MS 内）后：导弹 armed 21 格中
// 19 格逐项相同、振动格 1 g 6.94→1.94°；VTOL 100 seeds 尾部 4 条
// 9–24 m / 17–19° 消掉（291 vs 290 计数不可区分，见报告 §4.9）。
// 复现旧行为：-DBFS_AHRS_GNSS_FRESH_GATE=0。
#if !defined(BFS_AHRS_GNSS_FRESH_GATE)
#define BFS_AHRS_GNSS_FRESH_GATE 1
#endif
// opt-in：IMU 非有限/健康失效时保持上一有效样本继续传播，并保留本帧
// GNSS/磁/气压更新；默认关闭（实机未验证）。原行为是整帧 return，1 s 6 g
// 段 NaN 会丢掉这段 GNSS 更新，SIL 位置误差 122 m。
// 超过 BFS_NAV_IMU_OUTAGE_HOLD_MAX_S 后恢复原 return，避免永久失效时无限
// 用陈旧样本传播。
// #define BFS_NAV_IMU_OUTAGE_HOLD_LAST
// 备选：COAST 用“重力抵消比力 + 零角速率”传播（等速滑行），保留 GNSS 更新；
// 对冻结样本比 hold-last 更合理，但同样受 2 s 上限约束。二选一。
// #define BFS_NAV_IMU_OUTAGE_COAST
// 组合策略：非有限用 hold-last，有限但健康 Failed（冻结）用 coast；
// 2026-10-27 SIL：NaN 1 s 3.1 m、冻结 1 s 2.0 m，优于单独任一策略。
// #define BFS_NAV_IMU_OUTAGE_FALLBACK
#ifndef BFS_NAV_IMU_OUTAGE_FALLBACK_MAX_S
#define BFS_NAV_IMU_OUTAGE_FALLBACK_MAX_S 2.0f
#endif
#ifndef BFS_NAV_IMU_OUTAGE_HOLD_MAX_S
#define BFS_NAV_IMU_OUTAGE_HOLD_MAX_S 2.0f
#endif
#ifndef BFS_NAV_IMU_OUTAGE_COAST_MAX_S
#define BFS_NAV_IMU_OUTAGE_COAST_MAX_S 2.0f
#endif
// 大过载饱和自适应（opt-in）：生产 IMU 为 ±8 g，超量程时比力被削顶，
// 幅值不可信但方向仍可用。锁存期间膨胀加计过程噪声，让 GNSS 主导速度/位置，
// 避免削顶误差被当成“真实比力”后在 NIS 拒帧中退化为纯惯导。
// 2026-10-27 导弹 SIL 10.1 g 验证见报告 §4.11；默认关闭。
// #define BFS_IMU_SATURATION_Q_INFLATE
// ★ opt-in：导航 IMU 增量绕过控制链软件低通（提带宽），惯导健康 Failed 时回退。
// 依据（TandemVec-EKF-Report/导弹6DOF-导航SIL-2026-10-27.md §4.24/§4.24h/§4.24k-终/§4.24m）：
// 30.5 g 生产路径群体退化的驱动是 `sensor_imu.cpp` 步骤 4 一阶低通的**时变群延迟**
// 被自动 GNSS 延时估计吸收后当成接收机延迟回放；让导航增量绕过该低通可把 47 格
// 矩阵位置误差压低 20–66%，但同一改动在 IMU 冻结故障格上代价 +67.5%（40 seeds）。
// 回退键必须用**需要确认时间**的 ImuHealthState::Failed（非有限/确认冻结/无样本），
// 而不是逐帧即时信号——§4.24m-W 组：跳过故障前沿、覆盖后半段与恢复期 34.20→2.52 m，
// 在故障第一帧就切只拿到默认水平。饱和/高振动是 Warning，不参与回退。
// 实机未验证，默认关闭（宏关闭时 `sensor_imu.cpp` 累加路径与现网逐位一致）。
// #define BFS_NAVIGATION_RAW_IMU_INCREMENT
#ifndef BFS_IMU_SATURATION_Q_ENTER_S
#define BFS_IMU_SATURATION_Q_ENTER_S 0.269f
#endif
#ifndef BFS_IMU_SATURATION_Q_RELEASE_S
#define BFS_IMU_SATURATION_Q_RELEASE_S 0.27f
#endif
#ifndef BFS_IMU_SATURATION_Q_MPS2
// 2026-10-27 连续优化 + 独立 seeds 复核（seeds 1–20/21–40）：
// Q=4.87、enter=0.269 s、release=0.27 s。10.1 g 位置 622.6→3.5 m、
// 拒帧 20→0；8.4 g 代价 +0.03° 姿态/+0.15° 航向；6.4 g 逐位相同。
// Q 低于 ~0.5 会重新退化到 km 级，因此不再往更小取。
#define BFS_IMU_SATURATION_Q_MPS2 4.87f
#endif
#include "mag_reference.h"
#include "mag_measurement_gate.h"
#include "HeadingAidingGate.h"
#include "ins_imu_health.h"
#include "ins_imu_saturation.h"
#include "ins_baro_health.h"
#include "imu_range.h"
#include "ins_gnss_consistency.h"

#include <cmath>

#ifdef BFS_NAV_PROFILE
// ★2026-11-01 可选 hAcc 门控（默认关闭，保持既有行为）：
//   GNSS 位置标准差 ≥ 阈值时，把该帧视为“非全质量”，交给下方
//   gnss_downgrade_quality_for_nav 分支（位置 R=1e4、仅融合速度）。
//   仿真依据：test_host/test_imu_nav_perf.cpp 的 IMUPERF_HACC_VALID
//   （低端 5m GNSS 姿态 3.09°→1.31°、位置 2.00m→1.16m；M8N 2.5m 不受影响）。
#ifndef BFS_NAVIGATION_GNSS_HACC_GATE
#define BFS_NAVIGATION_GNSS_HACC_GATE 0
#endif
#ifndef BFS_NAVIGATION_GNSS_HACC_GATE_M
#define BFS_NAVIGATION_GNSS_HACC_GATE_M 3.0f
#endif

// ★大新息硬重锚（默认关闭）：长失锁后 EKF 位置协方差发散，NIS 门控会
// 拒绝所有 GNSS 更新，位置永远拉不回。连续 N 帧水平新息超阈值且方向一致时，
// 把位置/速度重置到 GNSS（姿态/零偏保持连续）。仿真依据：
// test_imu_nav_perf 的 IMUPERF_REANCHOR/REANCHOR2（25s 失锁恢复后 86-3851m
// → streak=2 时 4.5-25m；单帧 100m 野值不误触发）。
#ifndef BFS_NAVIGATION_GNSS_REANCHOR
#define BFS_NAVIGATION_GNSS_REANCHOR 0

// IMU 卡死健康监测（默认关闭）：0.2s 窗口陀螺/加计方差≈0 判卡死并告警。
#ifndef BFS_NAVIGATION_IMU_HEALTH
#define BFS_NAVIGATION_IMU_HEALTH 0

// IMU 温度补偿（默认关闭）：用温度-零偏表插值，补偿相对参考温度的增量。
#ifndef BFS_NAVIGATION_IMU_TEMP_COMP
#define BFS_NAVIGATION_IMU_TEMP_COMP 0

// 参数辨识法精对准（默认关闭）：静止时用速度误差三次曲线估计失准角。
#ifndef BFS_NAVIGATION_PARAM_ALIGN
#define BFS_NAVIGATION_PARAM_ALIGN 0
#endif
#endif
#endif
#endif
#ifndef BFS_NAVIGATION_GNSS_REANCHOR_M
#define BFS_NAVIGATION_GNSS_REANCHOR_M 25.0f
#endif
#ifndef BFS_NAVIGATION_GNSS_REANCHOR_STREAK
#define BFS_NAVIGATION_GNSS_REANCHOR_STREAK 2
#endif

namespace
{
struct NavProfileBucket
{
  uint32_t sum_us = 0;
  uint32_t max_us = 0;
  uint32_t count = 0;
};

constexpr uint8_t NAV_PROFILE_STAGE_COUNT = 12;
NavProfileBucket nav_profile_buckets[NAV_PROFILE_STAGE_COUNT];
uint32_t nav_profile_zupt_fuse_count = 0;
uint32_t nav_profile_zupt_reject_count = 0;
uint32_t nav_profile_zupt_skip_count = 0;
uint32_t nav_profile_zupt_scale_sum_x100 = 0;
uint32_t nav_profile_zupt_scale_count = 0;
float nav_profile_zupt_residual_max_mps = 0.0f;

void recordNavProfileZupt(const bool fused,
                          const bool skipped,
                          const float residual_mps,
                          const float noise_scale)
{
  if (skipped)
  {
    nav_profile_zupt_skip_count++;
  }
  else if (fused)
  {
    nav_profile_zupt_fuse_count++;
  }
  else
  {
    nav_profile_zupt_reject_count++;
  }
  if (std::isfinite(residual_mps) &&
      residual_mps > nav_profile_zupt_residual_max_mps)
  {
    nav_profile_zupt_residual_max_mps = residual_mps;
  }
  if (std::isfinite(noise_scale) && noise_scale > 0.0f)
  {
    nav_profile_zupt_scale_sum_x100 +=
        static_cast<uint32_t>(noise_scale * 100.0f + 0.5f);
    nav_profile_zupt_scale_count++;
  }
}

/**
 * @brief 打印单个 navprof 分段桶（avg/max/计数）到 Serial8
 * @param[in] name   桶名（tu/pos/gnss/baro 等，打印成 <name>_avg 等键）
 * @param[in] bucket 统计桶
 * @note 供 `navprof` 机器可读输出用，格式固定为 " 名_avg=N 名_max=N 名_cnt=N"。
 */
void printNavProfileBucket(const char *name, const NavProfileBucket &bucket)
{
  const uint32_t avg_us = bucket.count > 0 ? bucket.sum_us / bucket.count : 0;
  Serial8.print(" ");
  Serial8.print(name);
  Serial8.print("_avg=");
  Serial8.print(avg_us);
  Serial8.print(" ");
  Serial8.print(name);
  Serial8.print("_max=");
  Serial8.print(bucket.max_us);
  Serial8.print(" ");
  Serial8.print(name);
  Serial8.print("_cnt=");
  Serial8.print(bucket.count);
}

/**
 * @brief 清零全部 navprof 分段桶
 * @note 由 `navprof reset` 与打印后自动调用；清零后 avg/max/cnt 全部重新累计。
 */
void clearNavProfileBuckets()
{
  for (uint8_t idx = 0; idx < NAV_PROFILE_STAGE_COUNT; ++idx)
  {
    nav_profile_buckets[idx] = NavProfileBucket{};
  }
}

/**
 * @brief 到周期就打印一次 navprof 分段耗时（Serial8，含零偏/ZUPT 诊断计数）
 * @note 打印本身耗时数百 µs，会污染正在测量的导航节拍；定量验收时应先关闭
 *       navprof 周期打印，或改用 `navprof` 单次主动查询。
 */
void printNavProfileIfDue()
{
  // 2026-12-05：运行时开关默认关闭——导航分段统计与 2s 周期打印都不做，
  // 飞行零开销；DBG `prof nav on` 或 `navprof` 命令按需开启。
  if (!g_navProfEnabled)
  {
    return;
  }
  static uint32_t last_print_ms = 0;
  const uint32_t now_ms = millis();
  if (now_ms - last_print_ms < 2000)
  {
    return;
  }
  last_print_ms = now_ms;

  Serial8.print("[NAVP]");
  printNavProfileBucket("geo", nav_profile_buckets[1]);
  printNavProfileBucket("mech", nav_profile_buckets[2]);
  printNavProfileBucket("lin", nav_profile_buckets[3]);
  printNavProfileBucket("cov", nav_profile_buckets[4]);
  printNavProfileBucket("stab", nav_profile_buckets[5]);
  printNavProfileBucket("time", nav_profile_buckets[6]);
  printNavProfileBucket("aid", nav_profile_buckets[7]);
  printNavProfileBucket("out", nav_profile_buckets[8]);
  printNavProfileBucket("total", nav_profile_buckets[9]);
#ifdef BFS_EKF_Z_BIAS_TUNING
  Serial8.print(" z_bias=");
  Serial8.print(ekf_accel_bias_z_mps2, 4);
#endif
#ifdef BFS_EKF_BARO_ALTITUDE_UPDATE
  Serial8.print(" b_innov=");
  Serial8.print(baro_ekf_innovation_m, 3);
  Serial8.print(" b_fused=");
  Serial8.print(baro_ekf_fused ? 1 : 0);
  Serial8.print(" b_nis_r=");
  Serial8.print(baro_ekf_test_ratio, 2);
#endif
  Serial8.print(" zf=");
  Serial8.print(nav_profile_zupt_fuse_count);
  Serial8.print(" zr=");
  Serial8.print(nav_profile_zupt_reject_count);
  Serial8.print(" zs=");
  Serial8.print(nav_profile_zupt_skip_count);
  Serial8.print(" zres_max=");
  Serial8.print(nav_profile_zupt_residual_max_mps, 3);
  Serial8.print(" zscale_avg=");
  const float zupt_scale_avg =
      nav_profile_zupt_scale_count > 0
          ? static_cast<float>(nav_profile_zupt_scale_sum_x100) /
                (100.0f * static_cast<float>(nav_profile_zupt_scale_count))
          : 0.0f;
  Serial8.print(zupt_scale_avg, 2);
  Serial8.println();

  clearNavProfileBuckets();
  nav_profile_zupt_fuse_count = 0;
  nav_profile_zupt_reject_count = 0;
  nav_profile_zupt_skip_count = 0;
  nav_profile_zupt_scale_sum_x100 = 0;
  nav_profile_zupt_scale_count = 0;
  nav_profile_zupt_residual_max_mps = 0.0f;
}
} // namespace
/**
 * @brief 记录一个 navprof 分段的耗时到对应桶
 * @param[in] stage      分段编号（tu/pos/gnss/baro/mag 等，见 NavProfileStage）
 * @param[in] elapsed_us 该段耗时 [µs]
 * @note 只累加 sum/max/count，不算方差；stage 超界时忽略，不覆盖已有桶。
 */
void recordNavProfileStage(uint8_t stage, uint32_t elapsed_us)
{
  // 2026-12-05：运行时开关默认关闭，关闭时不做累加（每拍 9 段 × 200Hz）。
  if (!g_navProfEnabled)
  {
    return;
  }
  if (stage >= NAV_PROFILE_STAGE_COUNT)
  {
    return;
  }
  NavProfileBucket &bucket = nav_profile_buckets[stage];
  bucket.sum_us += elapsed_us;
  if (elapsed_us > bucket.max_us)
  {
    bucket.max_us = elapsed_us;
  }
  bucket.count++;
}
#endif
// ================================================================================================
// GNSS 动态权重配置（替代旧硬门限）
static constexpr Icm45686GnssDynamicWeightConfig kGnssDwCfg{
    .floor_pos_ne_m   = 2.0f,
    .floor_pos_d_m    = 3.0f,
    .floor_vel_ne_mps = 0.15f,
    .floor_vel_d_mps  = 0.25f,
    .cap_pos_ne_m     = 30.0f,
    .cap_pos_d_m      = 50.0f,
    .cap_vel_mps      = 3.0f,
    .pdop_ref         = 2.0f,
    .min_sv           = 3,
};
// ★ 2026-11-13：降级门不得严于全质量门——否则低星数帧以全质量身份融合位置
//   （h_acc 直接进 R），降级路径（只融速度）永远进不去。实测 sv=7 正落在倒挂区。
static_assert(GNSS_MIN_SV <= kGnssDwCfg.min_sv,
              "GNSS 降级路径的星数门限不得严于全质量门限（门限倒挂）");
// 统一静止检测器（ins_static_detector.h，平台无关纯算法）
static Icm45686StaticDetector static_det;
#ifdef BFS_PRELAUNCH_ALIGN_STABILITY_GATE
// 起飞前对准稳定性门：只在 EKF 首次初始化前使用，允许陀螺零偏大于
// 统一静止检测器的绝对角速率门限（见 ins_prelaunch_align.h）。
static InsPreLaunchAlign prelaunch_align;
#endif
static constexpr float GNSS_FIRST_REANCHOR_MAX_AGE_S = 0.15f;

/**
 * @brief 判断一个 UBX epoch 是否通过全部质量门限，并只在此刻刷新 GNSS 快照
 * @details 输入：出队 epoch；处理：pvt/eoe iTOW 一致性 → 重复 iTOW 判重 →
 *          动态权重最小门限 → 写 `gnss_status.last_obs_*`；输出：是否可用于
 *          全质量融合。不变量：快照只反映通过全部检查的 epoch，避免地面站
 *          显示 fix 而 EKF 实际拒收（2026-08-10 审查修复）。
 * @param[in] epoch 本帧出队的 UBX 历元（iTOW、fix、精度、LLA、NED 速度）
 * @return true 通过全部门限；false 任一检查失败（同时登记对应计数器）
 * @note 最小门限是 fix≥3D、卫星数≥3、h_acc>0，精度本身不丢弃、只作为 R 权重。
 * @see `Icm45686ComputeGnssDynamicWeights()`、`applyDowngradedGnssUpdate()`
 */
// EKF 初始化的 GNSS 质量门：初始位置一旦被单帧野值污染，后续好帧会被
// 反向拒绝。要求接收机自报精度足够好；差分解/RTK 更严格，普通 3D 解
// 的 h_acc 通常 1–3 m。不合格时先用伪原点初始化，等首个可信 GNSS 再重锚。
static constexpr float GNSS_INIT_MAX_H_ACC_M = 5.0f;
static constexpr float GNSS_INIT_MAX_V_ACC_M = 10.0f;
// NMEA 兜底 epoch 的 vAcc=0、sAcc=3.0（ubx.cpp），部分 UBX 接收机也不上报
// 精度；0 视为未知而不是“不合格”，sAcc 门放到 5 m/s 仍能挡住野值。
static constexpr float GNSS_INIT_MAX_S_ACC_MPS = 5.0f;

static bool gnssEpochPassesFullQuality(const bfs::UbxEpoch &epoch)
{
  // 动态权重：最小门限仅需 fix>=3D + sv>=3 + h_acc>0，接收机精度直接作为 R
  const auto dw = Icm45686ComputeGnssDynamicWeights(
      static_cast<int8_t>(epoch.fix), epoch.num_sv,
      epoch.horz_acc_m, epoch.vert_acc_m, epoch.spd_acc_mps,
      epoch.pvt_pdop, kGnssDwCfg);

  // ★ 2026-08-10 全面审查修复：gnss_status 快照已移至本函数全部质量检查
  //   通过后（return true 前）——原实现在检查前写 has_obs/last_obs_*，
  //   被拒 epoch（tow 不匹配/重复 iTOW/h_acc 不达标）也留下 3D fix 快照，
  //   地面站显示 fix 而 EKF 实际未融合该帧

  if (epoch.pvt_tow_ms != epoch.eoe_tow_ms)
  {
    gnss_status.tow_mismatch_count++;
    aid_tracker.MarkAvailable(bfs::AidSource::Gnss, false);
    return false;
  }

  if (gnss_status.has_last_tow && epoch.pvt_tow_ms == gnss_status.last_tow_ms)
  {
    gnss_status.duplicate_itow_count++;
    aid_tracker.MarkAvailable(bfs::AidSource::Gnss, false);
    return false;
  }

  if (!dw.passed_minimum)
  {
    gnss_status.quality_fail_count++;
    return false;
  }

  gnss_status.fix3d_count++;
  // ★ 2026-08-10 全面审查修复：快照只反映通过全部质量检查的 epoch
  gnss_status.has_obs = true;
  gnss_status.last_obs_fix_type = static_cast<float>(epoch.fix);
  gnss_status.last_obs_num_sv = static_cast<float>(epoch.num_sv);
  gnss_status.last_obs_h_acc_m = epoch.horz_acc_m;
  gnss_status.last_obs_v_acc_m = epoch.vert_acc_m;
  gnss_status.last_obs_s_acc_mps = epoch.spd_acc_mps;
  gnss_status.last_obs_p_dop = epoch.pvt_pdop;
  gnss_status.last_obs_vel_n_mps = epoch.north_vel_mps;
  gnss_status.last_obs_vel_e_mps = epoch.east_vel_mps;
  gnss_status.last_obs_vel_d_mps = epoch.down_vel_mps;
  gnss_status.last_obs_lla_rad_m = Eigen::Vector3d(
      epoch.lat_rad, epoch.lon_rad, static_cast<double>(epoch.alt_wgs84_m));
  return true;
}

/**
 * @brief 判断 epoch 是否满足“只融速度、位置降权”的降级门限
 * @details 输入：epoch；处理：iTOW 一致性与重复判重 → fix≥3D、卫星数、
 *          速度精度与 pDOP 门限；输出：是否可走降级路径。
 * @param[in] epoch 本帧 UBX 历元
 * @return true 可降级融合；false 完全不融合
 * @note 降级门限比全质量门限宽松（位置精度不参与），但速度精度必须可信。
 * @see `gnssEpochPassesFullQuality()`、`applyDowngradedGnssUpdate()`
 */
static bool gnssEpochQualifiesForDowngrade(const bfs::UbxEpoch &epoch)
{
  if (epoch.pvt_tow_ms != epoch.eoe_tow_ms)
  {
    return false;
  }
  if (gnss_status.has_last_tow && epoch.pvt_tow_ms == gnss_status.last_tow_ms)
  {
    return false;
  }

  const auto fix = static_cast<bfs::Ubx::Fix>(epoch.fix);
  // ★ 2026-11-13：星数门与全质量对齐（GNSS_MIN_SV == kGnssDwCfg.min_sv）。
  //   降级的本意是「位置精度不可信时只融速度」，与星数无关；原先写 9 会让
  //   3–8 星帧以全质量身份融合位置（h_acc 直接进 R），而降级路径永远进不去。
  //   本路径真正兜底的场景是 h_acc 无效/缺失但速度精度可信的帧。
  return (fix >= bfs::Ubx::FIX_3D) &&
         (epoch.num_sv >= GNSS_MIN_SV) &&
         (epoch.spd_acc_mps > 0.0f && epoch.spd_acc_mps < GNSS_DOWNGRADE_MAX_SPD_ACC_MPS) &&
         (epoch.pvt_pdop <= 0.0f || epoch.pvt_pdop < GNSS_MAX_PDOP);
}

/**
 * @brief 用首次真实 GNSS 把 EKF 位置/速度硬重锚到真值，并恢复真实起飞点
 * @details 输入：GNSS 速度、GNSS LLA、量测年龄；处理：按速度把 LLA 外推到当前
 *          时刻 → `ResetPositionVelocityToGnss()` → 若解锁过则用重锚前后相对
 *          位移反推真实起飞点并重设原点 → 否则把原点设为当前点；
 *          输出：EKF 位置/速度、`relative_*`、导航原点。
 *          不变量：只改位置/速度与原点，姿态与 IMU 零偏保持连续。
 * @param[in] gnss_vel_ned      本帧 GNSS 速度 [m/s]（NED）
 * @param[in] gnss_lla          已归算到 IMU 的 GNSS 位置（WGS84 弧度 + 椭球高 m）
 * @param[in] measurement_age_s 量测年龄 [s]，用于把位置外推到当前时刻
 * @note 无 GNSS 假原点启动后的“首次真实锚定”专用；普通帧走残差门控更新。
 * @see `InsGnssShouldReanchor()`、`setNavigationOriginFromLlaRad()`
 */
static void reanchorNavigationToGnss(const Eigen::Vector3f &gnss_vel_ned,
                                     const Eigen::Vector3d &gnss_lla,
                                     const float measurement_age_s)
{
  const Eigen::Vector3d current_gnss_lla = bfs::ned2lla(
      gnss_vel_ned.cast<double>() * static_cast<double>(measurement_age_s),
      gnss_lla, bfs::AngPosUnit::RAD);
  Eigen::Vector3d takeoff_to_current_ned = Eigen::Vector3d::Zero();
  // 假原点初始化时 EKF 的“历史位移”没有真实起飞点语义；若此时 reacquire
  // 已先重置过位置，再用 EKF 位置反推会把假原点当成起飞点。直接以当前
  // GNSS 为原点，避免污染 origin。
  const bool preserve_takeoff_origin =
      g_is_unlocked && is_origin_lla_set && !nav_initialized_with_fake_origin;
  if (preserve_takeoff_origin)
  {
    const Eigen::Vector3d old_origin_lla(
        origin_lat_rad, origin_lon_rad, origin_alt_m);
    takeoff_to_current_ned = bfs::lla2ned(
        nav_ekf.lla_rad_m(), old_origin_lla, bfs::AngPosUnit::RAD);
  }

  nav_ekf.ResetPositionVelocityToGnss(gnss_vel_ned, current_gnss_lla);

  if (preserve_takeoff_origin)
  {
    // GNSS 给出当前绝对位置，反向平移已积累的相对位移即可恢复真实起飞点。
    Eigen::Vector3d takeoff_lla = bfs::ned2lla(
        -takeoff_to_current_ned, current_gnss_lla, bfs::AngPosUnit::RAD);
    takeoff_lla(2) = InsTakeoffOriginAltitudeFromCurrent(
        current_gnss_lla(2), takeoff_to_current_ned(2));
    setNavigationOriginFromLlaRad(
        takeoff_lla(0), takeoff_lla(1), takeoff_lla(2));
    relative_north = static_cast<float>(takeoff_to_current_ned(0));
    relative_east = static_cast<float>(takeoff_to_current_ned(1));
    relative_down = static_cast<float>(takeoff_to_current_ned(2));
  }
  else
  {
    setNavigationOriginFromLlaRad(current_gnss_lla(0), current_gnss_lla(1),
                                 current_gnss_lla(2));
    relative_north = 0.0f;
    relative_east = 0.0f;
    relative_down = 0.0f;
  }
  is_origin_lla_set = true;
}

/**
 * @brief 边缘 GNSS 解（仅速度可靠、位置不可信）的降级融合
 * @details 输入：epoch、步长、量测年龄；处理：把位置 R 放大到 1e4（等价关闭
 *          位置融合，防止弱位置把原点拉偏）→ 速度 R 用接收机 spd_acc →
 *          `MeasurementUpdateDetailed()` → 慢速校正后台 AHRS 航向偏置；
 *          输出：EKF 速度更新结果与 `gnss_status.last_test_ratio`。
 *          不变量：位置量测使用 epoch 的真实 LLA，不能用 EKF 自身估计当量测。
 * @formula R_pos = 1e4，R_vel = spd_acc；K→0 仅对位置通道生效
 * @ref REF-121 §2.2.1 p.33（量测噪声 R 的物理含义与降权处理）；
 *          航向弱可观时不要用速度新息“造”航向观测 @ref REF-121 §8.2.3 p.291
 * @frame NED / WGS84
 * @units m、m/s、s
 * @note 降级帧也计为有效 3D fix（`fix3d_count++`），但不刷新全质量快照。
 * @see `gnssEpochQualifiesForDowngrade()`
 */
static bool applyDowngradedGnssUpdate(const bfs::UbxEpoch &epoch,
                                      float dt_s,
                                      float measurement_age_s,
                                      const bfs::GnssLeverOffset *lever)
{
  const Eigen::Vector3f gnss_vel_ned(epoch.north_vel_mps,
                                     epoch.east_vel_mps,
                                     epoch.down_vel_mps);
  const float inflated_pos_std_m = 1.0e4f; // 等价于关闭位置融合，避免弱 GNSS 位置拉偏原点。
  nav_ekf.gnss_pos_ne_std_m(inflated_pos_std_m);
  nav_ekf.gnss_pos_d_std_m(inflated_pos_std_m);
  nav_ekf.gnss_vel_ne_std_mps(epoch.spd_acc_mps);
  nav_ekf.gnss_vel_d_std_mps(epoch.spd_acc_mps);

  // ★ 2026-08-12 审查修复：原实现把 nav_ekf.lla_rad_m()（EKF 自身当前估计）
  // 当作"GNSS 位置量测"，位置新息变成"EKF 当前 vs EKF 重放快照"的自差≈0，
  // 是语义错误（R=1e4 下当前影响小，但未来调低 R 会形成假位置融合）。
  // 改传 epoch 的真实 LLA，与全质量路径（`MeasurementUpdateDetailed()` 调用点）一致；
  // 位置融合关闭仍由 R=1e4 保证（防止弱位置拉偏原点），语义不再依赖"自差=0"。
  const Eigen::Vector3d gnss_lla_rad(
      epoch.lat_rad, epoch.lon_rad, static_cast<double>(epoch.alt_wgs84_m));

  const bfs::MeasurementUpdateResult result =
      nav_ekf.MeasurementUpdateAtImu(gnss_vel_ned, gnss_lla_rad,
                                        dt_s, measurement_age_s, true, lever);
  gnss_status.last_test_ratio = result.test_ratio;
  gnss_status.fix3d_count++;  // 降级帧也是有效 3D fix
  aid_tracker.RecordAttempt(bfs::AidSource::Gnss, result);

  // 降级融合后也执行 AHRS yaw 慢对齐
  {
    // ★ 2026-08-12 审查修复：backup_ahrs_yaw 在数据源处已叠加校正量
    // （sensor_imu.cpp:406 backup_ahrs_yaw = wrap(yaw + ahrs_yaw_correction_rad)），
    // 原式再减 ahrs_yaw_correction_rad 会双重抵消，使 yaw_err = EKF - raw 与校正量无关，
    // 闭环退化为开环积分器，长降级下校正量持续缠绕。此处与全质量路径的
    // AHRS 慢校正段统一。
    float yaw_err = wrapAnglePi(nav_ekf.yaw_rad() - backup_ahrs_yaw);
    yaw_err = constrain(yaw_err, -0.0025f, 0.0025f /* ~28.6 deg/s @200Hz */);
    ahrs_yaw_correction_rad = wrapAnglePi(ahrs_yaw_correction_rad + yaw_err);
  }
  return result.fused;
}


/// @brief 取当前来源的一帧历元。HIL 缺帧或超时等同于 GNSS 不可用。
static bool popNavigationGnssEpoch(bfs::UbxEpoch &epoch)
{
  if (!g_hil_mode)
  {
    return ubx.PopEpoch(&epoch);
  }
  const auto *sample = g_hil_gnss.take(millis());
  if (!sample)
  {
    return false;
  }

  const auto &frame = sample->frame;
  constexpr double kRadToDeg = 57.29577951308232;
  epoch = bfs::UbxEpoch{};
  epoch.lat_rad = frame.lat_rad;
  epoch.lon_rad = frame.lon_rad;
  epoch.lat_deg = frame.lat_rad * kRadToDeg;
  epoch.lon_deg = frame.lon_rad * kRadToDeg;
  epoch.alt_wgs84_m = frame.alt_wgs84_m;
  epoch.alt_msl_m = frame.alt_wgs84_m;
  epoch.north_vel_mps = frame.vn;
  epoch.east_vel_mps = frame.ve;
  epoch.down_vel_mps = frame.vd;
  epoch.horz_acc_m = frame.horz_acc_m;
  epoch.vert_acc_m = frame.vert_acc_m;
  epoch.spd_acc_mps = frame.spd_acc_mps;
  epoch.fix = frame.fix;
  epoch.num_sv = frame.num_sv;
  // 注入协议没有接收机 iTOW。每个样本使用固定的本地收帧时标。
  epoch.pvt_tow_ms = sample->received_ms;
  epoch.eoe_tow_ms = sample->received_ms;
  epoch.receive_time_us = sample->received_us;
  return true;
}

/**
 * @brief 判定 GNSS 数据是否新鲜（最近一帧导航数据未超时）
 * @return true=有新数据且在 GNSS_NAV_DATA_TIMEOUT_MS 窗口内
 * @note 只看"数据到达时间"，不看定位质量；质量判据见 isGnssInstantValidForNav。
 */
bool isGnssDataFreshForNav()
{
  if (g_hil_mode)
  {
    return g_hil_gnss.fresh(millis());
  }
  if (last_gnss_data_ms == 0)
    return false;
  return (millis() - last_gnss_data_ms) <= GNSS_NAV_DATA_TIMEOUT_MS;
}

/**
 * @brief 判定本拍 GNSS 是否可直接用于量测更新
 * @return true=定位等级 ≥ FIX_3D 且数据新鲜
 */
bool isGnssInstantValidForNav()
{
  const auto fix = g_hil_mode ? g_hil_gnss.fix() : ubx.fix();
  return fix >= bfs::Ubx::FIX_3D && isGnssDataFreshForNav();
}

/**
 * @brief 判定 GNSS 是否可用于对外发布（允许短时保持最近一次有效状态）
 * @return true=本拍即时有效，或失锁未超过 GNSS_NAV_DROPOUT_HOLD_MS
 * @note ① 引入保持窗口是为了避免瞬时失锁导致下游（控制层/遥测）状态抖变。
 *       ② 保持期内不得把 EKF 的假原点 LLA 当成真实 GNSS 输出——即本函数只
 *         回答"能否继续用旧值"，不回答"当前有定位"。
 */
bool isGnssOutputValidForNav()
{
  // 导航输出允许短时间保持最近一次有效GNSS状态，但不能把EKF假原点LLA误判为真实GNSS。
  if (isGnssInstantValidForNav())
  {
    return true;
  }
  if (last_gnss_nav_valid_ms == 0)
  {
    return false;
  }
  return (millis() - last_gnss_nav_valid_ms) <= GNSS_NAV_DROPOUT_HOLD_MS;
}

/**
 * @brief UBX 定位等级 → DETA100 协议定位类型枚举
 * @param[in] ubx_fix UBX NAV-PVT 的 fixType（0–5 + RTK）
 * @return DETA100_GPS_FIX_TYPE_*（NO_FIX/2D/3D/DGPS/RTK_FLOAT/RTK_FIXED）
 * @note 未知取值一律降级为 NO_FIX，不猜测。
 */
GPSFixType mapUbxFixToDeta100FixType(bfs::Ubx::Fix ubx_fix)
{
  switch (ubx_fix)
  {
  case bfs::Ubx::FIX_NONE:
    return DETA100_GPS_FIX_TYPE_NO_FIX;
  case bfs::Ubx::FIX_2D:
    return DETA100_GPS_FIX_TYPE_2D_FIX;
  case bfs::Ubx::FIX_3D:
    return DETA100_GPS_FIX_TYPE_3D_FIX;
  case bfs::Ubx::FIX_DGNSS:
    return DETA100_GPS_FIX_TYPE_DGPS;
  case bfs::Ubx::FIX_RTK_FLOAT:
    return DETA100_GPS_FIX_TYPE_RTK_FLOAT;
  case bfs::Ubx::FIX_RTK_FIXED:
    return DETA100_GPS_FIX_TYPE_RTK_FIXED;
  default:
    return DETA100_GPS_FIX_TYPE_NO_FIX;
  }
}
/**
 * @brief 用 LLA（弧度）重设本地导航原点
 * @param[in] lat_rad 纬度 [rad]
 * @param[in] lon_rad 经度 [rad]
 * @param[in] alt_m   海拔 [m]
 * @note 重设原点会让已算出的 NED 相对位置全部平移，只在首次定位或显式重锚时
 *       调用；飞行中随意调用会造成位置跳变。
 */
void setNavigationOriginFromLlaRad(const double lat_rad, const double lon_rad, const double alt_m)
{
  origin_lat_rad = lat_rad;
  origin_lon_rad = lon_rad;
  // @formula deg = rad × 180/π。@ref MOD-002 §0。Arduino 的 RAD_TO_DEG 可能是 float，
  // 绝对坐标在 113° 附近会平移约 13 cm，不能在写入双精度原点前损失有效位。
  origin_lat_deg = lat_rad * kGeoDegPerRad;
  origin_lon_deg = lon_rad * kGeoDegPerRad;
  origin_alt_m = alt_m;
}

/**
 * @brief 双矢量航向观测：由 GNSS 航迹角与光流侧滑角反解机头航向并送入 EKF
 * @details 输入：本帧 GNSS 速度快照（NED）、光流机体速度（FRD）、滤波后角速度；
 *          处理：静止/GNSS 不新鲜/光流不新鲜直接跳过 → 三道门控（低速、大机动、
 *          尺度一致性）→ 航向 = 航迹角 − 侧滑角 → 动态 R → 标量航向更新；
 *          输出：EKF 航向量测（无返回值，失败静默跳过）。
 *          不变量：只用“同一历元”的 GNSS 速度快照与新鲜光流；航向是相对真北的
 *          绝对观测，但仅在速度方向与机头存在确定几何关系时成立。
 *
 * @formula ψ = atan2(v_E,v_N) − atan2(v_y^b,v_x^b)，σ_ψ = max(σ_min, σ_0/(v−v_min+1))
 * @ref REF-120 §9.8.14 p.320–322（航迹角/侧滑角几何与航向弱可观性：失准角
 *          通过比力水平分量进入速度观测）；双矢量定姿思想 @ref REF-120 §9.9.1 p.323
 * @frame v^{n} 为 NED，v^{b} 为机体 FRD，ψ 为绕 NED z 轴的航向角
 * @units rad、m/s、rad/s
 * @approx 忽略风（真空速≠地速时侧滑角含风致偏差）与光流安装臂效应；
 *          偏航角速度门限 0.35 rad/s 用于压制时间不同步误差。
 * @deviation 本观测把“GNSS 航迹 − 光流侧滑”当绝对航向：悬停/匀速直线时航迹角
 *          退化、侧滑角≈0，此时观测退化为“航向≈航迹角”，只在有速度时成立；
 *          这不是磁航向，也不是秦书意义的罗经对准。
 * @test 仿真 SC4 过渡段 kick、test_host 航向相关回归（见核查记录）
 */
void handleDualVectorYawFusion()
{
  // ========================= 参数配置 (Tuning) =========================

  // 1. 速度门限: 速度越快，航向几何解算越准
  // 共轴机震动大，建议设高一点，比如 1.5m/s
  const float MIN_SPEED_MPS = 1.0f;

  // 2. 角速度门限: 仅在转弯平缓时信任解算 (单位: rad/s)
  // 0.35 rad/s ≈ 20 deg/s。超过这个转速认为是在剧烈机动，暂停修正。
  const float MAX_TURN_RATE_RADPS = 0.35f;

  // 3. 模长一致性容忍度: GPS速度与光流速度的比例差异
  // 0.3 表示允许 30% 的误差 (0.7 ~ 1.3)。如果光流高度算错，这个比例会严重偏离。
  const float SCALE_CHECK_TOLERANCE = 0.35f;

  // 4. 观测噪声模型
  const float BASE_NOISE_RAD = 0.08f; // 基础噪声 (~4.5度)
  const float MIN_NOISE_RAD = 0.03f;  // 最小噪声 (~1.7度)，防止过拟合

  // ========================= 1. 状态预检查 =========================

  // ★ 2026-08-12 审查修复：静止时 GNSS 速度纯噪声（多径可达 0.5-1 m/s），
  // 若仍用原始 GNSS 速度解算航迹角，会把噪声航向当真实航向融合（静止+噪声下
  // 约 9% 帧穿过三道门控、航向噪声 σ≈145°）。静止时位置更新已强制速度=0
  // （`is_static_confirmed` 分支的 meas_vel_ned 置零段），航向融合应同步跳过，
  // 避免与"静止即零速"语义矛盾。
  if (static_det.confirmed_static)
  {
    return;
  }

  // 检查 GPS 状态：必须是新鲜的 3D Fix，不能使用UBX缓存中的旧速度矢量修正航向。
  if (!isGnssInstantValidForNav())
    return;

  // 检查 光流 状态 (必须有效且新鲜)
  if (!flow_data.is_flow_valid)
    return;

  // 光流数据陈旧保护：超过 kFlowDataStaleTimeoutMs 未收到新帧时，
  // 不再用旧速度参与航向融合，避免传感器停流后继续污染 EKF。
  if ((millis() - flow_data.last_update_ms) > kFlowDataStaleTimeoutMs)
    return;

  // ========================= 2. 数据获取与预处理 =========================

  // A. 获取 GNSS 速度 (NED系) - 使用本帧已通过质量检查的 epoch 快照，
  //    而非 UBX 最新缓存，避免 epoch 队列堆积时速度矢量与融合位置属不同历元。
  float v_n_gps = gnss_status.last_obs_vel_n_mps;
  float v_e_gps = gnss_status.last_obs_vel_e_mps;
  // 计算 GPS 地速模长
  float speed_gps = sqrtf(v_n_gps * v_n_gps + v_e_gps * v_e_gps);

  // B. 获取 光流 速度 (机体系, 已做旋转补偿)
  float v_x_flow = flow_data.velocity_x_mps;
  float v_y_flow = flow_data.velocity_y_mps;
  // 计算 光流 速度模长
  float speed_flow = sqrtf(v_x_flow * v_x_flow + v_y_flow * v_y_flow);

  // C. 获取 当前角速度 (用于判断是否飞直线)
  // 使用低通滤波后的角速度 (单位: rad/s)
  // 注意：current_omega_dps_body_filtered 是 deg/s，需要转 rad/s
  float gyro_z_radps = fabsf(current_omega_dps_body_filtered.z * DEG_TO_RAD);

  // ========================= 3. 核心防御逻辑 (Gatekeepers) =========================

  // [防御 1] 低速保护
  // 速度太低时，atan2 极其敏感，稍微一点噪声就会导致角度乱跳
  if (speed_gps < MIN_SPEED_MPS || speed_flow < MIN_SPEED_MPS)
  {
    return;
  }

  // [防御 2] 大机动保护 (新增)
  // 如果飞机正在快速转弯，光流和GPS的时间同步误差、安装臂效应会放大
  // 此时解算出的航向不可信，暂停修正，依靠陀螺仪短时积分即可
  if (gyro_z_radps > MAX_TURN_RATE_RADPS)
  {
    return;
  }

  // [防御 3] 尺度一致性检查 (Scale Consistency)
  // 物理上 V_gps 和 V_flow 应该是相等的。
  // 如果差异过大，说明光流的高度数据(distance_m)可能有误（例如飞过障碍物上方）
  float ratio = speed_flow / speed_gps;
  if (fabsf(ratio - 1.0f) > SCALE_CHECK_TOLERANCE)
  {
    return;
  }

  // ========================= 4. 几何解算 =========================

  // A. 计算 航迹角 (Track Angle) - 飞机相对于地面的运动方向
  // atan2(Y, X) -> atan2(East, North) -> 0度朝北, 90度朝东
  float track_angle_rad = atan2f(v_e_gps, v_n_gps);

  // B. 计算 侧滑角 (Sideslip Angle) - 飞机运动方向相对于机头的夹角
  // atan2(Y, X) -> atan2(Right, Front)
  float sideslip_angle_rad = atan2f(v_y_flow, v_x_flow);

  // C. 推算 真实航向 (True Heading)
  // 关系式: 航迹角 = 航向角 + 侧滑角
  // 所以:   航向角 = 航迹角 - 侧滑角
  float estimated_yaw = track_angle_rad - sideslip_angle_rad;

  // D. 角度归一化 (-PI ~ +PI)
  estimated_yaw = wrapAnglePi(estimated_yaw);

  // ========================= 5. 动态观测噪声模型 =========================

  // 策略：飞得越快，几何解算越准，噪声 R 越小（EKF 越信任）
  // 模型：Noise = Base / (Speed_Excess + 1)
  // 当 Speed = 2.0 (门限) 时, Noise = Base / 1 = 0.08 (约4.5度)
  // 当 Speed = 10.0 时,       Noise = Base / 9 ≈ 0.01 (极小)
  float speed_excess = speed_gps - MIN_SPEED_MPS;
  float dynamic_noise = BASE_NOISE_RAD / (speed_excess + 1.0f);

  // 限制下限，防止过度自信 (Over-confidence)
  if (dynamic_noise < MIN_NOISE_RAD)
    dynamic_noise = MIN_NOISE_RAD;

  // ========================= 6. 执行 EKF 更新 =========================

  // 调用 Ekf15State 中新增的标量更新接口
  // 这一步会将计算出的 Yaw 融合进滤波器，并修正陀螺仪零偏
  const bfs::MeasurementUpdateResult result = nav_ekf.MeasurementUpdateYawDetailed(estimated_yaw, dynamic_noise);
  aid_tracker.RecordAttempt(bfs::AidSource::YawGsf, result);

  // 调试建议：需要观察融合效果时用 DBG vars / 0xF2 上报 estimated_yaw 与
  // dynamic_noise，不要在 200 Hz 路径里加串口打印（会破坏导航时序）。
}

void updateUbxRelativePosition()
{
  // 1. 基础检查：原点已设置、导航已初始化、GNSS 新鲜，且不是“假原点未重锚”。
  //    ★ 假原点（室内 hAcc>5m）下 GNSS 相对硬编码原点的偏移可达几 km，
  //    发布出去会被 GUIDED/遥测当成真实相对位置；这里保持 0，等首次
  //    高质量 GNSS 重锚（fake_origin→0）后再发布。
  if (!is_origin_lla_set || !isGnssInstantValidForNav() || !nav_system_initialized ||
      nav_initialized_with_fake_origin)
  {
    // GNSS无效/假原点时不能用UBX缓存覆盖Home Point，只清零原始相对位移。
    ubx_relative_north = 0.0f;
    ubx_relative_east = 0.0f;
    ubx_relative_down = 0.0f;
    return;
  }

  // 2. 使用本帧已通过质量检查的 GNSS 观测快照 (来自 gnssEpochPassesFullQuality)，
  //    而非 UBX 最新缓存，确保相对位置与 EKF 融合的 GNSS 量测属同一历元。
  Eigen::Vector3d current_lla_rad = gnss_status.last_obs_lla_rad_m;
  Eigen::Vector3d origin_lla_rad;
  origin_lla_rad << origin_lat_rad, origin_lon_rad, origin_alt_m;

  // 3. 执行坐标转换 (LLA -> NED)，显式指定输入为 RAD
  Eigen::Vector3d ned_pos = bfs::lla2ned(current_lla_rad, origin_lla_rad, bfs::AngPosUnit::RAD);

  // 4. 更新全局变量 (转为 float 供控制/回传使用)
  ubx_relative_north = (float)ned_pos(0);
  ubx_relative_east = (float)ned_pos(1);
  ubx_relative_down = (float)ned_pos(2);
}

// ----------------------------------------------------------------------
// 室内无 GNSS 光流速度融合（NED）
// 仅在：导航已初始化、GNSS 无效、非静止确认、光流数据有效且新鲜时执行。
// 光流采样约 50Hz，而导航调度 200Hz；用 last_update_ms 门控，保证每个
// 新光流样本只融合一次，避免重复注入同一观测。
//
// ★ 2026-08-21 失锁重锚：底层速度更新走 MeasurementUpdateAidingVelocityDetailed
//   （豁免 ZUPT 零速守卫——悬停时近零测量是合法观测，漂移超 5.5m/s 后旧接口
//   会永久硬拒）。若光流量测连续 50 次被拒（≈1s @50Hz，EKF 速度漂移超门或
//   P 坍缩），把水平速度重锚到光流测量值，速度协方差抬回 0.5m/s 量级。
// ----------------------------------------------------------------------
/**
 * @brief 室内无 GNSS 时的光流速度融合（含失锁重锚）
 * @details 输入：光流机体速度 FRD、EKF 姿态四元数、当前垂直速度；
 *          处理：新鲜度判重（每个光流样本只融合一次）→ 用 C_b2n 旋转到 NED →
 *          水平两轴动态 R、垂直通道 R=1e3 近似关闭 → 走豁免 ZUPT 守卫的
 *          辅助速度接口 → 连续 50 次被拒时把水平速度重锚到光流值并抬 P；
 *          输出：EKF 速度更新（失败计数/重锚计数进 `g_flow_fusion_*`）。
 *          不变量：垂直通道不可观，不参与修正；本函数不进入静止确认分支。
 * @formula v^n = C_b^n·[v_x^b, v_y^b, 0]^T，C_b^n = (C_n^b)^T = quat2dcm(q)^T
 * @ref REF-120 §7.4 (7.4.6) p.189（速度量测的坐标变换与 R 建模）；
 *          EKF 量测更新/NIS 门控 @ref REF-121 §2.2.1 p.33–34、§7.3.1 p.255
 * @frame 光流 FRD → NED；水平可视、垂向不可观
 * @units m/s、m/s²、rad
 * @approx 光流 z 分量取 0，误差 ≈ v_z·sin(tilt)，室内小垂速下可忽略。
 * @deviation 光流速度失锁重锚是 2026-08-21 加的恢复路径（豁免 ZUPT 零速守卫），
 *          与 ZUPT 路径行为不同；重锚会改变速度状态，故用连续拒绝计数而非单帧触发。
 * @test test_host/test_ekf_aiding_velocity.cpp（16 断言，fw-tests 区域）
 */
static void handleIndoorOpticalFlowVelocityFusion()
{
  static uint32_t s_last_fused_flow_update_ms = 0;
  static uint32_t s_consecutive_rejects = 0;

  if (!nav_system_initialized)
  {
    return;
  }
  if (isGnssInstantValidForNav())
  {
    return;
  }
  if (static_det.confirmed_static)
  {
    return;
  }
  if (!flow_data.is_flow_valid)
  {
    return;
  }
  if ((millis() - flow_data.last_update_ms) > kFlowDataStaleTimeoutMs)
  {
    return;
  }
  if (flow_data.last_update_ms == s_last_fused_flow_update_ms)
  {
    return; // 本光流样本已经融合过，等待下一个新样本
  }
  s_last_fused_flow_update_ms = flow_data.last_update_ms;

  // 光流速度在机体 FRD 下，经 EKF 全姿态四元数旋转到 NED（C_b2n = quat2dcm(q)^T，
  // 与库内 t_b2ned 同一约定）。机体系 Z 分量光流不可观，置 0 引入的误差
  // ≈ v_z·sin(tilt)，室内小垂直速度下可忽略。
  // 室内无磁/无 GNSS 时航向由 EKF 陀螺积分维持，长时间航向漂移仍会使
  // NED 分量产生旋转误差。
  const Eigen::Matrix3f c_b2ned = bfs::quat2dcm(nav_ekf.quat()).transpose();
  // volatile 先拷到本地：单点读取，也避免 volatile 无法绑定 Eigen 常量引用。
  const float flow_vx_mps = flow_data.velocity_x_mps;
  const float flow_vy_mps = flow_data.velocity_y_mps;
  const Eigen::Vector3f vel_body(flow_vx_mps, flow_vy_mps, 0.0f);
  const Eigen::Vector3f vel_ned = c_b2ned * vel_body;
  const float vel_north = vel_ned(0);
  const float vel_east = vel_ned(1);

  // 动态噪声：速度越大光流通常越抖；质量低时进一步降信任。
  const float speed_mps = sqrtf(vel_north * vel_north + vel_east * vel_east);
  float noise_mps = kf_h_r_vel_base + 0.10f * speed_mps;
  if (flow_data.flow_quality < 50)
  {
    noise_mps += 0.20f;
  }
  noise_mps = constrain(noise_mps, 0.10f, 2.0f);

  // 光流不观测垂直通道：D 分量用 EKF 当前值 + 极大噪声（1e3），该通道 K≈0，
  // 状态与协方差都不受无信息压缩，数值上等价于纯 N/E 二维更新。
  const Eigen::Vector3f measured_vel_ned(
      vel_north, vel_east, nav_ekf.ned_vel_mps()(2));
  const float down_noise_mps = 1000.0f;

  const bfs::MeasurementUpdateResult result =
      nav_ekf.MeasurementUpdateAidingVelocityDetailed(measured_vel_ned,
                                                      noise_mps,
                                                      down_noise_mps);
  g_flow_fusion_attempts++;
  if (result.fused)
  {
    g_flow_fusion_fused++;
    s_consecutive_rejects = 0;
  }
  else if (result.attempted)
  {
    g_flow_fusion_rejected++;
    s_consecutive_rejects++;
    if (s_consecutive_rejects >= 50U)
    {
      // 失锁恢复：水平速度重置到光流测量；垂直保持 EKF 当前值（光流不可观）。
      nav_ekf.ResetVelocityToExternal(measured_vel_ned, 0.5f);
      s_consecutive_rejects = 0;
      g_flow_fusion_reanchors++;
    }
  }
}

#if BFS_NAVIGATION_GNSS_DELAY_AUTO_ESTIMATE
static InsGnssDelayAutoEstimator s_gnss_delay_auto;
static uint32_t s_gnss_delay_auto_last_ms = 0;
static InsInertialReference s_ins_ref;
#endif
// ★ 2026-11-11：零偏跳变/温度观测与延时估计无关——它们被 handleNavigationSystem
//   尾部的「温度-零偏诊断」段无条件使用（4061 行起），以及 2486 行的跳变保持逻辑。
//   原实现把它们一起包在 BFS_NAVIGATION_GNSS_DELAY_AUTO_ESTIMATE 里，
//   关闭该宏后编译期报"未声明"，所以定义必须放在宏外。
static InsBiasJumpMonitor s_bias_jump_monitor;
static uint32_t s_bias_jump_hold_until_ms = 0;
static InsBiasTempObserver s_bias_temp_observer;
static InsBiasTempTable s_bias_temp_table;
static uint32_t s_bias_temp_table_last_ms = 0;
// 高频振动通道全局单例：定义放在编译条件之外，`sensor_imu.cpp`（生产 2 kHz 历元）
// 与宿主 SIL（复刻软件低通处）都无条件更新，导航侧按 `BFS_VIB_HIGH_SOURCE_HF`
// 或 SIL 运行时开关选择读哪个通道，避免两个编译分支下的链接不对称。
InsHfVibrationMonitor g_ins_hf_vibration;

// 运行时站点磁偏副本（说明见 include/mag_reference.h）。
// 默认值与 kDefaultMagReference 完全一致：未执行 DBG `magdec` 时，
// 航向初始化与磁门控参考都与改前逐位相同。
namespace bfs
{
MagReferenceNed g_mag_reference = kDefaultMagReference;
}

static InsVibrationEstimator s_vib_estimator;
static uint32_t s_vib_gnss_bad_until_ms = 0;
static bfs::MagMeasurementGate s_mag_gate;
static bfs::HeadingAidingGate s_heading_aiding_gate;
static uint32_t s_mag_last_consumed_seq = 0;
static uint32_t s_mag_last_attempt_us = 0xFFFFFFFFu; // 首帧立即允许

// IMU 无样本/非有限/Failed 时导航本帧不更新，但位置保持门控必须立即失效；
// 否则上一帧的“磁航向有效”会继续放行位置闭环（控制仍用最后有效姿态）。
static void markHeadingAidingInvalid()
{
  bfs::HeadingAidingInput heading_in; // 年龄默认 FLT_MAX = 无源
  (void)s_heading_aiding_gate.update(heading_in);
  g_heading_aiding_valid = false;
  g_heading_aiding_age_s = -1.0f;
  g_pos_hold_degraded = true;
}
static bfs::ImuHealthMonitor s_imu_health = []() {
  bfs::ImuHealthConfig cfg;
  cfg.accel_range_mps2 = bfs::kIcm42688AccelRangeMps2;
  cfg.gyro_range_radps = bfs::kIcm42688GyroRangeRadps;
  // 期望采样率跟编译期真源，不再写死 2000；LowSampleRate 由 0.5s 窗口均值判断，
  // 单拍 FIFO 排空波动不会造成假告警（45686@1600 档阈值为 800Hz）。
  cfg.expected_sample_rate_hz = static_cast<float>(bfs_imu_odr::kOdrHz);
  return bfs::ImuHealthMonitor(cfg);
}();
#ifdef BFS_IMU_SATURATION_Q_INFLATE
static bfs::ImuSaturationQMonitor s_imu_sat_q = []() {  bfs::ImuSaturationQConfig cfg;
  cfg.enter_s = BFS_IMU_SATURATION_Q_ENTER_S;
  cfg.release_s = BFS_IMU_SATURATION_Q_RELEASE_S;
  cfg.inflate_accel_std_mps2 = BFS_IMU_SATURATION_Q_MPS2;
  return bfs::ImuSaturationQMonitor(cfg);
}();
static bool s_imu_sat_q_was_active = false;
#ifdef FW_SIL_REAL_NAV
// 研究设施：SIL 运行时覆盖锁存期间的加计噪声标准差（<=0 用编译期默认）。
// 固件路径不受影响；用于同二进制扫描 Q 取值。
float g_sil_imu_sat_q_inflate_mps2 = 0.0f;
float g_sil_imu_sat_q_enter_s = 0.0f;
float g_sil_imu_sat_q_release_s = 0.0f;
#endif
#endif
static bfs::InsGnssConsistencyMonitor s_gnss_consistency;
static Eigen::Vector3f s_gnss_imu_dv_accum = Eigen::Vector3f::Zero();
static uint32_t s_gnss_last_epoch_us = 0;

// 气压健康监测（BFS_BARO_HEALTH_GATE）：Drift/Spike/Stuck 置 Suspect 后
// 暂停气压 EKF 更新，并让垂直重锚门控不再用气压替换 GNSS 高度。
// 恢复采用 5 s 连续正常保持，避免单帧抖动反复开关仲裁。
static bfs::BaroHealthMonitor s_baro_health;
static bool s_baro_health_have_gnss = false;
static double s_baro_health_gnss_alt_m = 0.0;
static uint32_t s_baro_health_gnss_ms = 0;
static float s_baro_health_clear_s = 0.0f;
static float s_baro_health_hold_s = 5.0f;
static bool s_baro_health_distrust = false;
static uint32_t s_baro_health_last_ms = 0;
static uint32_t s_baro_health_start_ms = 0;
// 起飞前后气压计可能仍在热稳定/建立参考，前 5 s 只采集不动作。
static constexpr float kBaroHealthBlankingS = 5.0f;

#ifdef BFS_BARO_OFF_ON_RTK_FIXED
// 高精度 RTK 固定解接管高度（用户 2026-11-11 要求，2026-11-12 完善）：
// 「fix==RTK_FIXED(6) + vAcc≤门限 + GNSS 新鲜 + 无垂直 spoof」连续确认 1 s 后，
// 停用气压高度观测，同时取消 GNSS 垂直位置/速度噪声地板（vAcc/s_acc 原样进 R），
// 让 EKF 真正利用 F9P 厘米级高度与垂速；任一条件破坏立即恢复气压、地板回升。停气压与降地板
// 共用同一确认态（ins_rtk_vertical_trust.h），地板 3 s 渐降防 NIS 门拒收。
// fix 枚举锚点：FIX_RTK_FIXED=6（lib/ublox-main/src/ubx.h，carr_soln==2 映射）。
static constexpr float kRtkFixedBaroOffFixType = 6.0f;
static constexpr bfs::RtkVerticalTrustConfig kRtkVertTrustCfg{
    0.1f,   // max_v_acc_m：高精度门限（F9P 好条件 vAcc≈0.02 m）
    1.0f,   // confirm_s：进入迟滞
    3.0f,   // floor_default_m：与 kGnssDwCfg.floor_pos_d_m 一致
    0.0f,   // floor_rtk_m：0=取消位置地板，vAcc 原样进 R
    0.25f,  // floor_vel_default_mps：与 kGnssDwCfg.floor_vel_d_mps 一致
    0.0f,   // floor_vel_rtk_mps：0=取消速度地板，s_acc 原样进 R
    3.0f,   // ramp_s：地板渐降时长
    0.25f,  // max_dt_s：单周期 dt 上限
};
static bfs::RtkVerticalTrustState s_rtk_vert_trust =
    bfs::RtkVerticalTrustMakeState(kRtkVertTrustCfg);
#endif

static void publishImuHealth(const bfs::ImuHealthStatus &status)
{
  g_imu_health_state = static_cast<uint8_t>(status.state);
  g_imu_health_flags = status.flags;
  g_imu_health_frozen_s = status.frozen_s;
  g_imu_health_no_sample_s = status.no_sample_s;
  g_imu_health_sample_rate_hz = status.sample_rate_hz;
#ifdef FW_SIL_REAL_NAV
  g_sil_nav_debug_imu_failed =
      (status.state == bfs::ImuHealthState::Failed);
#endif
}

static bfs::ImuHealthStatus updateImuHealth(
    const Eigen::Vector3f &accel, const Eigen::Vector3f &gyro,
    const uint32_t sample_count, const float dt_s)
{
#ifdef FW_SIL_REAL_NAV
  // 研究设施：SIL 可把健康门限量程改成与实际注入 FS 一致（默认 0=用常量）。
  if (g_sil_imu_health_accel_range_mps2 > 0.0f)
  {
    bfs::ImuHealthConfig cfg = s_imu_health.config();
    cfg.accel_range_mps2 = g_sil_imu_health_accel_range_mps2;
    s_imu_health.set_config(cfg);
  }
#endif
  const float vib_g = s_vib_estimator.last().accel_rms_g;
  // 复用既有零偏跳变监测的保持标志（上一帧写入）作为健康 Warning 输入，
  // 不重复实现跳变检测；一帧延迟对 5 s 保持窗口无影响。
  const bool bias_jump_hint = gnc_tel.bias_jump_hold;
  const bfs::ImuHealthStatus status = s_imu_health.update(
      accel, gyro, sample_count, dt_s, vib_g, g_is_unlocked, throttlePercent,
      bias_jump_hint);
  publishImuHealth(status);
  return status;
}

static void publishGnssConsistency(const bfs::GnssConsistencyStatus &status)
{
  gnss_status.consistency_suspect =
      (status.state == bfs::GnssConsistencyState::Suspect);
  gnss_status.consistency_accel_res = status.accel_res_mps2;
  gnss_status.consistency_pos_res = status.pos_res_m;
  gnss_status.consistency_flow_res = status.flow_res_mps;
  gnss_status.consistency_baro_span = status.baro_span_m;
  gnss_status.consistency_reason = static_cast<uint8_t>(status.last_reason);
  gnss_status.consistency_suspect_count = status.suspect_count;
}

// 参考场按 home 站点固定；origin 尚未建立时按 home 处理（GNSS 首帧前）。
static bool magReferenceValidForCurrentOrigin()
{
  if (!bfs::kDefaultMagReference.valid)
  {
    return false;
  }
  if (!is_origin_lla_set)
  {
    return true;
  }
  const float distance_km = bfs::magref::siteDistanceKm(
      static_cast<float>(origin_lat_deg), static_cast<float>(origin_lon_deg),
      bfs::kDefaultMagReference.site_lat_deg,
      bfs::kDefaultMagReference.site_lon_deg);
  return distance_km <= 50.0f;
}

void resetMissionBenchNavigation()
{
  // 实板可能以任意角度放在桌上，不能把物理 IMU 初始化的四元数传给虚拟机体。
  // 清除对准和来源状态，后续由生产 Initialize、静止检测和融合门重新建立，不注入姿态真值。
  hil_link::benchMag()=hil_link::BenchMag{};
  nav_system_initialized=false;
  nav_initialized_with_fake_origin=true;
  nav_has_real_gnss_anchor=false;
  is_origin_lla_set=false;
  g_ekf_converged=false;g_ekf_converged_s=0;
  g_ekf_level_hold_s=0;
  g_heading_aiding_valid=false;g_heading_aiding_age_s=-1.f;
  g_gnss_outage_age_s=1.0e5f;s_gnss_last_epoch_us=0u;
  relative_north=relative_east=relative_down=0.f;
  estimated_height=estimated_velocity=0.f;
  s_indoor_baro_ref_ready = false;
  s_indoor_baro_conv_s = 0.0f;
  s_indoor_baro_conv_ok = false;
  INS_GNSS_Packet.velocity_north=INS_GNSS_Packet.velocity_east=INS_GNSS_Packet.velocity_down=0.f;
  for (unsigned i=0;i<16;++i) raw_rc_values[i]=0;
  g_imu_static_calibrated=false;g_static_calib_s=0;
  g_heading_hold_allowed=false;g_pos_hold_degraded=true;g_pos_hold_reanchor=false;
  aid_tracker=bfs::AidSourceStatusTracker{};
  s_heading_aiding_gate.reset();s_gnss_consistency.reset();
  s_mag_last_consumed_seq=0;s_mag_last_attempt_us=0;
  Icm45686StaticDetectorReset(static_det);
}

/**
 * @brief 导航主任务（200 Hz）：取 IMU → 静止检测 → EKF 初始化/预测 →
 *        静止/AHRS 辅助 → GNSS/光流/气压量测 → 输出桥
 * @details 完整时序见文件头 `@details`。本函数在 200 Hz 调度 tick 内调用，
 *          禁止阻塞（不可加 `delay()`/长串口打印）；所有共享量在取数时关中断
 *          快照，量测更新使用本帧出队 epoch，避免跨历元混用。
 *          不变量：
 *          1) 时间更新每帧必做；量测更新按质量门限条件执行；
 *          2) 静止确认可被 GNSS/光流速度推翻（只出不进，非对称）；
 *          3) GNSS 联合更新失败时，子集更新与 `consider_heading` 只在本次生效；
 *          4) 输出桥的 `relative_*`/`estimated_*` 与控制接口单位一致（m、m/s）。
 * @note 关键数值（静止进 20 帧/出 5 帧、GNSS 退出门限 0.8 m/s、气压 25 Hz、
 *       振动 Q 回退 0.25）改动前必须走行为红线流程并重采回归基线。
 * @see `handleVerticalEstimation()`、`handleHorizontalEstimation()`、
 *      `handleDualVectorYawFusion()`、`handleIndoorOpticalFlowVelocityFusion()`
 */
#ifdef FW_SIL_REAL_NAV
int g_sil_nav_debug_imu_count = 0;
int g_sil_nav_debug_imu_invalid = 0;
bool g_sil_nav_debug_imu_failed = false;
float g_sil_nav_debug_accel[3] = {0.0f, 0.0f, 0.0f};
float g_sil_nav_debug_gyro[3] = {0.0f, 0.0f, 0.0f};
// [0]=实际写入 EKF 的加计 Q、[1]=高通加速度 RMS [g]、[2]=估计器建议加计 Q、
// [3]=实际写入 EKF 的陀螺 Q
// 用途：审计"振动自适应 Q"在真实过载剖面上到底有没有生效（占空比）。
float g_sil_nav_debug_vib[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
// 研究设施：在线改陀螺 Q 上界，用于同一二进制内做保守夹持 A/B（0=用宏默认）。
float g_sil_gyro_q_cap_radps = 0.0f;
// 研究设施：在线改自动延时应用死区 [s]（-1=用宏默认），用于同一二进制 A/B。
float g_sil_delay_deadband_s = -1.0f;
// 研究设施：在线开关 `vib_high` 否决（-1=用宏默认，0/1=强制），用于同一二进制 A/B。
int g_sil_delay_vib_veto = -1;
// 研究设施：在线切换 vib_high 取中频(0)还是高频(1)通道（-1=用宏默认）。
int g_sil_vib_hf_source = -1;
// 研究设施：在线设拟合窗最大 GNSS 缺口 [s]（-1=用宏默认），用于同一二进制 A/B。
float g_sil_delay_max_gap_s = -1.0f;
// 研究设施（§4.24ax）：应用量平滑时间常数 [s]（0=不平滑）。用于"同配置只改抖动"的对照。
float g_sil_delay_apply_lpf_s = 0.0f;
// 研究设施（§4.24ax）：锁存首次应用量（1=冻结），构造零抖动对照。
int g_sil_delay_apply_freeze = 0;
// 研究设施：在线设应用侧残差门限 [m/s]（-1=用宏默认）。
float g_sil_delay_max_resid_mps = -1.0f;
// 研究设施：在线设搜索网格上界 [ms]（-1=用宏默认 150）。放大必须与
// `g_sil_delay_cap_ms` 同步，否则估出的 τ̂ 会被调用方的偏差门限挡掉。
float g_sil_delay_grid_max_ms = -1.0f;
// 研究设施：在线设"τ̂ 与编译期先验的最大偏差"门限 [ms]（-1=用宏默认）。
float g_sil_delay_cap_ms = -1.0f;
bool g_sil_nav_debug_static = false;
float g_sil_imu_health_accel_range_mps2 = 0.0f;
float g_sil_nav_debug_static_confidence = 0.0f;
uint32_t g_sil_nav_debug_static_frames = 0;
bool g_sil_nav_debug_gnss_epoch = false;
bool g_sil_nav_debug_initialized = false;
bool g_sil_pre_stable = false;
bool g_sil_pre_ok = false;
float g_sil_pre_accel_norm = 0.0f;
float g_sil_pre_accel_std = 0.0f;
float g_sil_pre_gyro_norm = 0.0f;
float g_sil_pre_gyro_std = 0.0f;
#endif

#ifdef BFS_AHRS_GRAVITY_DIR_GATE
// AHRS 姿态量测前检查比力方向是否仍是重力方向（详见 ins_ahrs_gravity_gate.h）。
// 只在超出 VTOL 低倾角/低过载包线（|roll|/|pitch|>15° 或 >1.5 g）时启用方向门：
// 包线内保留原 AHRS 行为（SIL 验收 mag_clean 50 seeds 依赖它稳住位置保持），
// 包线外（导弹爬升/转弯/俯冲）加速度计已不是重力仪，必须方向一致才允许融合。
static bool ahrsGravityDirectionAllowed(const Eigen::Quaternionf &q_b2n,
                                        const Eigen::Vector3f &accel_body_mps2,
                                        const float roll_rad,
                                        const float pitch_rad)
{
  const float load_g = accel_body_mps2.norm() / 9.80665f;
  if (!InsAhrsGravityGateRequired(roll_rad, pitch_rad, load_g))
  {
    return true;
  }
  const Eigen::Vector3f expected_specific_force_dir =
      bfs::quat2dcm(q_b2n) * (-Eigen::Vector3f::UnitZ());
  return InsAhrsGravityDirectionAllowed(expected_specific_force_dir,
                                        accel_body_mps2,
                                        10.0f * 0.0174532925f);
}
#endif

#ifdef BFS_AHRS_ATT_GNSS_OUTAGE_GATE
// Madgwick 的 roll/pitch 来自“陀螺积分 + 加速度重力修正”。GNSS 失联且
// 持续推力时比力≈mg，AHRS 会把倾斜航迹逐渐拉回水平；以 2° 噪声把它
// 灌进 EKF 会覆盖陀螺，形成姿态锁平。仅在 GNSS 曾成功融合且当前已失联
// 时禁用该量测；首次定位前仍允许 AHRS 辅助启动。
static bool ahrsAttitudeAidAllowed(const float roll_rad)
{
  (void)roll_rad;
  const bfs::AidSourceStatus &gnss = aid_tracker.status(bfs::AidSource::Gnss);
  const bool gnss_was_used = gnss.fuse_count > 0U;
  const bool gnss_recent =
      !std::isfinite(gnss.age_s) || gnss.age_s <= 0.5f;
#ifdef BFS_AHRS_ATT_GNSS_OUTAGE_BOUNDED
  // 长失联不再禁用 AHRS：20 s 50 seeds 出现 roll 179.7° 尾部反噬。
  const bool beyond_gate_window =
      std::isfinite(gnss.age_s) && gnss.age_s > 10.0f;
#else
  const bool beyond_gate_window = false;
#endif
#if defined(BFS_AHRS_ATT_ROLL_GUARD_45) || defined(BFS_AHRS_ATT_ROLL_GUARD_60)
  // 大滚转时临时恢复 AHRS，避免失联尾巴滚到 180°。
#ifdef BFS_AHRS_ATT_ROLL_GUARD_45
  constexpr float kGuardRad = 45.0f * 0.017453292f;
#else
  constexpr float kGuardRad = 60.0f * 0.017453292f;
#endif
  if (gnss_was_used && !gnss_recent &&
      std::isfinite(roll_rad) && std::fabs(roll_rad) > kGuardRad)
  {
    return true;
  }
#endif
  return !gnss_was_used || gnss_recent || beyond_gate_window;
}
#endif

#ifdef BFS_GNSS_VERTICAL_REANCHOR_GATE
#ifndef BFS_GNSS_VERTICAL_REANCHOR_GATE_DIFF_M
#define BFS_GNSS_VERTICAL_REANCHOR_GATE_DIFF_M 25.0f
#endif
#ifndef BFS_GNSS_VERTICAL_REANCHOR_GATE_CLEAR_M
#define BFS_GNSS_VERTICAL_REANCHOR_GATE_CLEAR_M 10.0f
#endif
#ifndef BFS_GNSS_VERTICAL_REANCHOR_GATE_ACTIVATE_FRAMES
#define BFS_GNSS_VERTICAL_REANCHOR_GATE_ACTIVATE_FRAMES 3U
#endif
#ifndef BFS_GNSS_VERTICAL_REANCHOR_GATE_CLEAR_FRAMES
#define BFS_GNSS_VERTICAL_REANCHOR_GATE_CLEAR_FRAMES 10U
#endif
/**
 * @brief GNSS 垂直位置与气压高度的持续矛盾检测（重锚门控，opt-in）。
 * @details 输入：本帧 GNSS epoch、气压相对高度与导航原点；处理：把气压换算为
 *          绝对椭球高，比较 |Δh|；连续 3 帧 >25 m 判为可疑，连续 10 帧 <10 m
 *          恢复。可疑期间禁止 EKF 把位置硬重锚到 GNSS（仍允许正常 NIS 融合）。
 * @return true 表示当前可疑，应禁止重锚。
 * @note 气压无效时 fail-open，不改变旧行为；阈值/帧数均可宏覆盖。
 *       气压健康监测判 Suspect（漂移/尖峰/卡死）时同样 fail-open——不能拿
 *       不可信气压去否定 GNSS 垂直；恢复后重新累积矛盾帧数。
 *       依据：2026-10-26 SIL 垂直 spoof 矩阵，50–100 m 台阶经
 *       TryResetAfterPersistentImplausibleGnss 被接受后会导致高度保持降到地面。
 */
static bool updateGnssVerticalReanchorGate(const bfs::UbxEpoch &epoch)
{
  static uint16_t s_bad_streak = 0;
  static uint16_t s_good_streak = 0;
  if (!g_gnss_v_gate_enable ||
      (g_baro_health_gate_enable && s_baro_health_distrust))
  {
    s_bad_streak = 0;
    s_good_streak = 0;
    g_gnss_vert_suspect = false;
    return false;
  }
  double baro_absolute_altitude_m = 0.0;
  if (!InsComputeAbsoluteBaroAltitude(origin_alt_m, baro_altitude,
                                      &baro_absolute_altitude_m) ||
      !std::isfinite(epoch.alt_wgs84_m))
  {
    s_bad_streak = 0;
    s_good_streak = 0;
    g_gnss_vert_suspect = false;
    return false;
  }
  const float diff_m = std::fabs(
      static_cast<float>(baro_absolute_altitude_m) - epoch.alt_wgs84_m);
  if (diff_m > BFS_GNSS_VERTICAL_REANCHOR_GATE_DIFF_M)
  {
    if (s_bad_streak < 255U) ++s_bad_streak;
    s_good_streak = 0;
  }
  else if (diff_m < BFS_GNSS_VERTICAL_REANCHOR_GATE_CLEAR_M)
  {
    if (s_good_streak < 255U) ++s_good_streak;
    s_bad_streak = 0;
  }
  if (!g_gnss_vert_suspect &&
      s_bad_streak >= BFS_GNSS_VERTICAL_REANCHOR_GATE_ACTIVATE_FRAMES)
  {
    g_gnss_vert_suspect = true;
  }
  if (g_gnss_vert_suspect &&
      s_good_streak >= BFS_GNSS_VERTICAL_REANCHOR_GATE_CLEAR_FRAMES)
  {
    g_gnss_vert_suspect = false;
  }
  if (g_gnss_vert_suspect) ++g_gnss_vert_gate_frames;
  return g_gnss_vert_suspect;
}
#endif

/**
 * @brief EKF 静置调平诊断与地面综合收敛检查分别计时。
 * @details 调平诊断需要静止确认。首次解锁仍用原位置、速度、倾斜及机体 XY 检查。
 */
static void updateEkfConvergence(const float dt_s, const bool confirmed_static)
{
  g_ekf_pos_sigma_m = 0.0f;
  g_ekf_vel_sigma_mps = 0.0f;
  g_ekf_tilt_sigma_deg = nav_ekf.tilt_sigma_rad() * 57.29578f;
  g_ekf_converged = false;
  if (!nav_system_initialized || !nav_ekf.covariance_is_healthy() ||
      !(dt_s > 0.0f) || !std::isfinite(dt_s))
  {
    g_ekf_converged_s = 0.0f;
    g_ekf_level_hold_s = 0.0f;
    return;
  }
  float p_diag[3] = {0.0f, 0.0f, 0.0f};
  float v_diag[3] = {0.0f, 0.0f, 0.0f};
  for (int i = 0; i < 3; ++i)
  {
    p_diag[i] = std::sqrt(std::fmax(nav_ekf.covariance_diag(i), 0.0f));
    v_diag[i] = std::sqrt(std::fmax(nav_ekf.covariance_diag(3 + i), 0.0f));
  }
  g_ekf_pos_sigma_m = std::fmax(p_diag[0], std::fmax(p_diag[1], p_diag[2]));
  g_ekf_vel_sigma_mps = std::fmax(v_diag[0], std::fmax(v_diag[1], v_diag[2]));
  const float speed = nav_ekf.ned_vel_mps().norm();
  // @ref MOD-002 §3。仅用于静置诊断，绕地垂线的不可观旋转不计入倾斜。
  // 与解锁、绝对位置、航向有效性相互独立，不能替代 g_ekf_converged。
  const bool level_ok = confirmed_static && speed < 0.5f &&
      g_ekf_vel_sigma_mps < 1.0f && g_ekf_tilt_sigma_deg < 3.0f;
  g_ekf_level_hold_s = level_ok ? std::fmin(3.0f,g_ekf_level_hold_s+dt_s) : 0.0f;
  // 不用 is_static_confirmed 作硬条件：地面未解锁时静止检测器可能一直 false，
  // 会永久阻止首次解锁。用速度/σ/连续时间判 EKF 收敛即可。
  const bool ok = speed < 0.5f &&
                  g_ekf_pos_sigma_m < 10.0f &&
                  g_ekf_vel_sigma_mps < 1.0f &&
                  g_ekf_tilt_sigma_deg < 3.0f &&
                  // 保留原有地面检查，避免修正倾斜投影后仅凭小倾斜方差放行。
                  nav_ekf.body_xy_sigma_rad() * 57.29578f < 3.0f;
  if (ok)
  {
    g_ekf_converged_s += dt_s;
    g_ekf_converged = g_ekf_converged_s >= 3.0f;
  }
  else
  {
    g_ekf_converged_s = 0.0f;
  }
}

/**
 * @brief 导航主任务：单拍完成惯性传播、量测更新与状态发布
 * @param 无
 * @return 无
 * @pre  IMU 采样环形缓冲已有新样本；GNSS/气压/磁/光流数据由各自任务写入
 *       全局量，本函数只消费
 * @note ① 单拍顺序：IMU 传播 → GNSS 位置/速度更新 → 气压高度更新 →
 *         静止辅助（ZARU/零偏）→ 磁矢量更新 → 收敛判定 → 向控制层发布。
 *       ② 各观测源独立门控：单个源被拒（磁、气压、GNSS 质量）不阻塞其余
 *         更新，降级由 HeadingAidingGate / MagMeasurementGate 各自决定。
 *       ③ 耗时用 navprof 分段打点（tu/pos/gnss 等），health 与 navprof 读取；
 *         DBG 输出本身会扰动调度，定量验收不要开着 DBG 跑。
 */
void handleNavigationSystem()
{
  if (run_mode::bench() && !g_hil_mode) return; // 等待传感器会话，不回退物理导航
  // EKF 总耗时测量 + 零偏诊断
  const uint32_t _ekf_t0 = micros();
  // 任务入口间隔上界：调试接口 health/linkstat 用，定位长停顿。
  static uint32_t s_nav_last_entry_us = 0;
  if (s_nav_last_entry_us != 0U)
  {
    const uint32_t gap_us = _ekf_t0 - s_nav_last_entry_us;
    if (gap_us > g_nav_gap_max_us) { g_nav_gap_max_us = gap_us; }
  }
  s_nav_last_entry_us = _ekf_t0;
#ifdef BFS_NAV_PROFILE
  const uint32_t _nav_profile_total_start = _ekf_t0;
  uint32_t _nav_profile_stage_start = _ekf_t0;
#endif
  static uint32_t _ekf_time_sum = 0, _ekf_time_cnt = 0, _ekf_last = 0;
  uint32_t t_nav_stage = micros();
  auto nav_stage = [](int i, uint32_t us) {
    if (i >= 0 && i < 4 && us > g_nav_stage_max_us[i]) { g_nav_stage_max_us[i] = us; }
  };
  // 静止零角速度量测计数（全局，供 DBG `ekfbias` 观测）

  // 1. 获取当前时间与 dt
  unsigned long now_us = micros();
  float dt_s = (now_us - last_ekf_update_us) / 1e6f;
  last_ekf_update_us = now_us;

  // 保护：防止 dt 异常导致 EKF 发散
  if (dt_s <= 0.0001f || dt_s > 0.1f)
    dt_s = 0.005f;

  // ====================================================================
  // 2. 准备传感器数据 (IMU & Mag)
  // ====================================================================
  // 从全局变量获取 IMU 数据 (已由 readIMUData 处理过，单位: rad/s, m/s^2)
  // 注意：BFS EKF 期望 IMU 数据为 FRD (前右下) 坐标系
  // 代码中 icm_accel_x 已经是机体系(FRD)下的 m/s^2
  // icm_gyro_x 已经是机体系(FRD)下的 rad/s (在 readIMUData 中被转换过)

  Eigen::Vector3f imu_accel_mps2;
  Eigen::Vector3f imu_gyro_radps;
  Eigen::Vector3f mag_ut;
  MagSample mag_sample{};
  bool mag_real_for_init = false;
  Eigen::Vector3f delta_theta_1_rad = Eigen::Vector3f::Zero();
  Eigen::Vector3f delta_theta_2_rad = Eigen::Vector3f::Zero();
  Eigen::Vector3f delta_v_1_mps = Eigen::Vector3f::Zero();
  Eigen::Vector3f delta_v_2_mps = Eigen::Vector3f::Zero();
  float local_acc_sum_x = 0.0f;
  float local_acc_sum_y = 0.0f;
  float local_acc_sum_z = 0.0f;
  float local_gyro_sum_x = 0.0f;
  float local_gyro_sum_y = 0.0f;
  float local_gyro_sum_z = 0.0f;
  float local_delta_theta_x[NAV_IMU_DELTA_BUFFER_SIZE];
  float local_delta_theta_y[NAV_IMU_DELTA_BUFFER_SIZE];
  float local_delta_theta_z[NAV_IMU_DELTA_BUFFER_SIZE];
  float local_delta_v_x[NAV_IMU_DELTA_BUFFER_SIZE];
  float local_delta_v_y[NAV_IMU_DELTA_BUFFER_SIZE];
  float local_delta_v_z[NAV_IMU_DELTA_BUFFER_SIZE];
  float local_delta_dt_s[NAV_IMU_DELTA_BUFFER_SIZE];

#ifdef BFS_IMU_ISR_RING
  readIMUData(); // 每次Navigation排空ISR ring（≤64），消费全部2k样本
#endif
  noInterrupts();
  const int local_imu_sample_count = imu_sample_count;
#ifdef FW_SIL_REAL_NAV
  g_sil_nav_debug_imu_count = local_imu_sample_count;
#endif
  if (local_imu_sample_count == 0)
  {
    interrupts();
    // 无样本也要推进健康计时，否则冻结/丢样会被静默跳过。
    updateImuHealth(Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero(), 0U, dt_s);
#ifdef BFS_NAV_PROFILE
    recordNavProfileStage(9U, micros() - _nav_profile_total_start);
    printNavProfileIfDue();
#endif
    markHeadingAidingInvalid();
    return; // 防止除零
  }
  local_acc_sum_x = acc_sum_x;
  local_acc_sum_y = acc_sum_y;
  local_acc_sum_z = acc_sum_z;
  local_gyro_sum_x = gyro_sum_x;
  local_gyro_sum_y = gyro_sum_y;
  local_gyro_sum_z = gyro_sum_z;
  const int local_delta_sample_count = imu_delta_sample_count;
  const bool local_delta_overflow = imu_delta_overflow;
  const int local_delta_count =
      (local_delta_sample_count < NAV_IMU_DELTA_BUFFER_SIZE)
          ? local_delta_sample_count
          : NAV_IMU_DELTA_BUFFER_SIZE;
  const float local_delta_time_sum_s = imu_delta_time_sum_s;
  for (int idx = 0; idx < local_delta_count; ++idx)
  {
    local_delta_theta_x[idx] = imu_delta_theta_x[idx];
    local_delta_theta_y[idx] = imu_delta_theta_y[idx];
    local_delta_theta_z[idx] = imu_delta_theta_z[idx];
    local_delta_v_x[idx] = imu_delta_v_x[idx];
    local_delta_v_y[idx] = imu_delta_v_y[idx];
    local_delta_v_z[idx] = imu_delta_v_z[idx];
    local_delta_dt_s[idx] = imu_delta_dt_s[idx];
  }
  acc_sum_x = 0;
  acc_sum_y = 0;
  acc_sum_z = 0;
  gyro_sum_x = 0;
  gyro_sum_y = 0;
  gyro_sum_z = 0;
  imu_sample_count = 0;
  imu_delta_time_sum_s = 0.0f;
  imu_delta_sample_count = 0;
  imu_delta_overflow = false;
  interrupts();

  const float scale = 1.0f / local_imu_sample_count;

  // 使用 IMU 数据降采样后的平均值
  imu_accel_mps2 << local_acc_sum_x * scale, local_acc_sum_y * scale, local_acc_sum_z * scale;
  imu_gyro_radps << local_gyro_sum_x * scale, local_gyro_sum_y * scale, local_gyro_sum_z * scale;
  // 健康监测先于 NaN 门和静止检测：非有限/冻结/丢样要留下状态，
  // 不能只在控制侧“保持上一帧”而让导航继续积分。
  const bfs::ImuHealthStatus imu_health_status =
      updateImuHealth(imu_accel_mps2, imu_gyro_radps,
                      static_cast<uint32_t>(local_imu_sample_count), dt_s);

#if BFS_NAVIGATION_IMU_TEMP_COMP
  // ── 温度补偿（默认关闭）────────────────────────────────────────────
  // 用温度-零偏表插值，只补偿相对参考温度的增量，避免与 EKF 在线零偏
  // 估计重复补偿。表由 navigation_task 在静止+GNSS 健康时采点（见
  // s_bias_temp_table.AddPoint）。
  {
    static Eigen::Vector3f s_ref_gyro_bias = Eigen::Vector3f::Zero();
    static Eigen::Vector3f s_ref_accel_bias = Eigen::Vector3f::Zero();
    static bool s_ref_ready = false;
    Eigen::Vector3f pred_gyro;
    Eigen::Vector3f pred_accel;
    if (s_bias_temp_table.Interpolate(imu_die_temp_c, &pred_gyro, &pred_accel))
    {
      if (!s_ref_ready)
      {
        s_ref_gyro_bias = pred_gyro;
        s_ref_accel_bias = pred_accel;
        s_ref_ready = true;
      }
      else
      {
        imu_gyro_radps -= (pred_gyro - s_ref_gyro_bias);
        imu_accel_mps2 -= (pred_accel - s_ref_accel_bias);
      }
    }
  }
#endif

  // 传感器 NaN/Inf 安全门：跳过本帧传播，保持上一有效导航输出；控制侧另有
  // 陀螺有限值守卫。不能把 NaN 灌进 EKF/姿态环（SIL 故障注入已复现崩溃）。
#ifdef BFS_NAV_IMU_OUTAGE_HOLD_LAST
  static Eigen::Vector3f s_last_valid_accel_mps2 = Eigen::Vector3f::Zero();
  static Eigen::Vector3f s_last_valid_gyro_radps = Eigen::Vector3f::Zero();
  static bool s_have_last_valid_imu = false;
  static float s_imu_hold_s = 0.0f;
#endif
  bool imu_bad = false;
  bool imu_coast_active = false;
  const bool imu_nonfinite =
      !imu_accel_mps2.allFinite() || !imu_gyro_radps.allFinite();
  if (imu_nonfinite)
  {
#ifdef FW_SIL_REAL_NAV
    ++g_sil_nav_debug_imu_invalid;
#endif
    markHeadingAidingInvalid();
    imu_bad = true;
  }
  // 速度子集软恢复（GNSS 速度-only 截断惯导位置发散）的前提是“两次 GNSS 之间
  // 惯导传播可信”。IMU 非有限/健康 Failed 时惯导速度是停滞的，GNSS-惯导速度
  // 残差既巨大又自洽（惯导根本没动），会被当成“持续偏差”吸收：SIL 实测
  // 30.5 g + 1 s IMU NaN 时位置误差 332→551 m（10/10 seeds 全部变差）。
  // 故故障期间及其后 5 s 锁存抑制该通道（默认关闭时不影响任何行为）。
  // ★ 必须放在 imu_bad 的 early-return 之前，否则故障帧永远走不到这里。
  static float s_vel_subset_inhibit_s = 0.0f;
  constexpr float kVelSubsetImuInhibitS = 5.0f;
  if (imu_bad || imu_health_status.state == bfs::ImuHealthState::Failed)
  {
    s_vel_subset_inhibit_s = kVelSubsetImuInhibitS;
  }
  else if (s_vel_subset_inhibit_s > 0.0f)
  {
    s_vel_subset_inhibit_s -= dt_s;
    if (s_vel_subset_inhibit_s < 0.0f)
    {
      s_vel_subset_inhibit_s = 0.0f;
    }
  }
  // 单 IMU 失效没有独立姿态源：确认 Failed 后保持最后有效导航输出，
  // 不继续用冻结样本积分，也不伪称“受控下降”。控制侧仍按最后有效陀螺值保持。
  if (imu_health_status.state == bfs::ImuHealthState::Failed)
  {
    markHeadingAidingInvalid();
    imu_bad = true;
  }
#ifdef BFS_NAV_IMU_OUTAGE_FALLBACK
  static Eigen::Vector3f s_fb_last_accel = Eigen::Vector3f::Zero();
  static Eigen::Vector3f s_fb_last_gyro = Eigen::Vector3f::Zero();
  static bool s_fb_have_last = false;
  static float s_fb_s = 0.0f;
  if (imu_bad)
  {
    if (s_fb_s >= BFS_NAV_IMU_OUTAGE_FALLBACK_MAX_S ||
        (!s_fb_have_last && imu_nonfinite))
    {
      return;
    }
    if (imu_nonfinite)
    {
      imu_accel_mps2 = s_fb_last_accel;
      imu_gyro_radps = s_fb_last_gyro;
    }
    else
    {
      imu_accel_mps2 = nav_ekf.quat().conjugate() *
                       Eigen::Vector3f(0.0f, 0.0f,
                                       -static_cast<float>(nav_ekf.gravity_mps2()));
      imu_gyro_radps.setZero();
      imu_coast_active = true;
    }
    s_fb_s += dt_s;
  }
  else
  {
    s_fb_last_accel = imu_accel_mps2;
    s_fb_last_gyro = imu_gyro_radps;
    s_fb_have_last = true;
    s_fb_s = 0.0f;
  }
#elif defined(BFS_NAV_IMU_OUTAGE_HOLD_LAST)
  if (imu_bad)
  {
    if (s_have_last_valid_imu && s_imu_hold_s < BFS_NAV_IMU_OUTAGE_HOLD_MAX_S)
    {
      imu_accel_mps2 = s_last_valid_accel_mps2;
      imu_gyro_radps = s_last_valid_gyro_radps;
      s_imu_hold_s += dt_s;
    }
    else
    {
      return;
    }
  }
  else
  {
    s_last_valid_accel_mps2 = imu_accel_mps2;
    s_last_valid_gyro_radps = imu_gyro_radps;
    s_have_last_valid_imu = true;
    s_imu_hold_s = 0.0f;
  }
#elif defined(BFS_NAV_IMU_OUTAGE_COAST)
  static float s_imu_coast_s = 0.0f;
  if (imu_bad)
  {
    if (!nav_system_initialized ||
        s_imu_coast_s >= BFS_NAV_IMU_OUTAGE_COAST_MAX_S)
    {
      return;
    }
    // 等速滑行：用“抵消重力的比力 + 零角速率”代替冻结样本；EKF 继续推进
    // 时间并保留 GNSS/磁/气压更新。姿态仍由 EKF 维持，GNSS 修正位置/速度。
    imu_accel_mps2 = nav_ekf.quat().conjugate() *
                     Eigen::Vector3f(0.0f, 0.0f,
                                     -static_cast<float>(nav_ekf.gravity_mps2()));
    imu_gyro_radps.setZero();
    s_imu_coast_s += dt_s;
    imu_coast_active = true;
  }
  else
  {
    s_imu_coast_s = 0.0f;
  }
#else
  if (imu_bad)
  {
    return;
  }
#endif
#ifdef FW_SIL_REAL_NAV
  g_sil_nav_debug_accel[0] = imu_accel_mps2(0);
  g_sil_nav_debug_accel[1] = imu_accel_mps2(1);
  g_sil_nav_debug_accel[2] = imu_accel_mps2(2);
  g_sil_nav_debug_gyro[0] = imu_gyro_radps(0);
  g_sil_nav_debug_gyro[1] = imu_gyro_radps(1);
  g_sil_nav_debug_gyro[2] = imu_gyro_radps(2);
#endif

  {
    const InsVibrationEstimate vib =
        s_vib_estimator.Update(imu_accel_mps2, imu_gyro_radps, dt_s);
    gnc_tel.vib_accel_rms_g = vib.accel_rms_g;
    gnc_tel.vib_gyro_rms_dps = vib.gyro_rms_dps;
    gnc_tel.vib_accel_std_suggest = vib.accel_std_suggest;
#ifdef FW_SIL_REAL_NAV
    const bool hf_source =
        (g_sil_vib_hf_source >= 0)
            ? (g_sil_vib_hf_source != 0)
            : (BFS_VIB_HIGH_SOURCE_HF != 0);
#else
    const bool hf_source = (BFS_VIB_HIGH_SOURCE_HF != 0);
#endif
    // 中频通道吃在软件低通之后，弹道上由确定性机动决定；高频通道才对应机械振动。
    gnc_tel.vib_high = hf_source ? g_ins_hf_vibration.last().high_vibration
                                 : vib.high_vibration;
  }
  const float first_sample_target_dt_s = 0.5f * local_delta_time_sum_s;
  float accumulated_delta_time_s = 0.0f;
  for (int idx = 0; idx < local_delta_count; ++idx)
  {
    Eigen::Vector3f sample_delta_theta;
    Eigen::Vector3f sample_delta_v;
    const float sample_dt_s = local_delta_dt_s[idx];
    sample_delta_theta << local_delta_theta_x[idx],
        local_delta_theta_y[idx],
        local_delta_theta_z[idx];
    sample_delta_v << local_delta_v_x[idx],
        local_delta_v_y[idx],
        local_delta_v_z[idx];
    if (sample_dt_s <= 0.0f)
    {
      continue;
    }
    const float next_accumulated_delta_time_s = accumulated_delta_time_s + sample_dt_s;
    if (next_accumulated_delta_time_s <= first_sample_target_dt_s)
    {
      delta_theta_1_rad += sample_delta_theta;
      delta_v_1_mps += sample_delta_v;
    }
    else if (accumulated_delta_time_s >= first_sample_target_dt_s)
    {
      delta_theta_2_rad += sample_delta_theta;
      delta_v_2_mps += sample_delta_v;
    }
    else
    {
      // 单个IMU样本跨越导航周期中点时按时间比例拆分，避免采样抖动破坏双子样半周期定义。
      const float first_fraction =
          (first_sample_target_dt_s - accumulated_delta_time_s) / sample_dt_s;
      const float clamped_first_fraction = fminf(fmaxf(first_fraction, 0.0f), 1.0f);
      delta_theta_1_rad += clamped_first_fraction * sample_delta_theta;
      delta_v_1_mps += clamped_first_fraction * sample_delta_v;
      delta_theta_2_rad += (1.0f - clamped_first_fraction) * sample_delta_theta;
      delta_v_2_mps += (1.0f - clamped_first_fraction) * sample_delta_v;
    }
    accumulated_delta_time_s = next_accumulated_delta_time_s;
  }
  const bool use_two_sample_imu =
      (!local_delta_overflow) && (local_delta_count >= 2) &&
      (local_delta_time_sum_s > 0.0001f) && (local_delta_time_sum_s <= 0.1f) &&
      ((delta_theta_1_rad + delta_theta_2_rad).allFinite()) &&
      ((delta_v_1_mps + delta_v_2_mps).allFinite()) && (!imu_coast_active);
  // EKF 传播和 GNSS 延迟回放统一使用本帧实际消费的 IMU 时间跨度，避免调度抖动带来比例误差。
  // ★ 2026-08-12 审查修复：缓冲溢出时（任务卡顿 >32ms）imu_delta_time_sum_s 只含前 64 样本，
  // 直接使用会低估传播 dt（卡顿 64-100ms 时低估 20-36%），使速度/姿态积分欠量。
  // 改为以"本帧消费的真实时间跨度"为准：双子样路径用缓冲内时间（增量与时间同源自洽），
  // 溢出/降级路径用 micros 差分（覆盖全部样本时间）。
  const float nav_update_dt_s =
      (use_two_sample_imu)
          ? local_delta_time_sum_s
          : dt_s;  // 单样本/溢出路径：micros 差分覆盖全部样本，已含卡顿时长
  aid_tracker.BeginFrame(nav_update_dt_s);

  // ★ 2026-10 P0-3：ZUPT 外部参照门控。
  //   理论依据：秦永元、张洪钺、汪叔华《卡尔曼滤波与组合导航原理（第3版）》，
  //   西北工业大学出版社 2015，§8.2.3 p.291：“在间接法滤波中，要实现对某一
  //   导航系统的阻尼，必须利用来自其他导航系统的外来信息，而不能利用自身
  //   信息作为阻尼”；§7.3.1 p.255 系统级 FDI 用 χ² 检验。
  //   失联/无光流时，静止检测仍可能误确认；同时 P_vv 被膨胀后 NIS 门限失效，
  //   ZUPT 会把慢速巡航（尤其 1.0–1.5 m/s）速度拉零。这里按"是否存在外部速度
  //   参照"做结构门控：无外部参照且 |v|>0.75 m/s 立即拒绝 ZUPT；无参照 3 s 后
  //   噪声下限 0.30 m/s；30 s 后默认停用，仅共轴首次解锁前可按静置条件续用。
  //   详见 ins_static_aid_profile.h。
  static Icm45686ZuptExtRefGuard s_zupt_ext_ref_guard;
#if defined(BFS_COAXIAL_VTVL) && defined(FCS_IMU_MODEL_ICM45686)
  static PreflightStaticWindow preflight_static;
  preflight_static.observe(g_is_unlocked, g_hil_mode);
#endif
  const bool has_external_velocity_reference =
      isGnssDataFreshForNav() ||
      (flow_data.is_flow_valid &&
       (millis() - flow_data.last_update_ms) <= kFlowDataStaleTimeoutMs);
  s_zupt_ext_ref_guard = Icm45686UpdateZuptExtRefGuard(
      s_zupt_ext_ref_guard, has_external_velocity_reference, nav_update_dt_s);

  // 缺少可信磁观测时只调平，使用预设局部方位。
  // MagSensor 已完成芯片系→FRD 对齐、椭球标定与标定有效性校验；
  // 这里只做初始化前的粗量程检查，完整门控在 EKF 运行阶段执行。
  const uint32_t mag_now_us = micros();
  bool mag_present = magSensor.isPresent();
  bool mag_cal_valid = magSensor.calValid();
  float mag_cal_scale_ut = magSensor.calParams().scale;
  bool mag_fresh = magSensor.fresh();
  mag_sample = magSensor.sampleFRD();
  mag_fresh = mag_fresh && mag_sample.timestamp_us != 0U &&
              mag_now_us - mag_sample.timestamp_us <= bfs::MagGateConfig{}.max_age_us;
  if (run_mode::bench() && g_hil_mode) {
    const auto &mag=hil_link::benchMag();
    mag_sample={mag.field[0],mag.field[1],mag.field[2],mag.seq,mag.stamp};
    mag_fresh=mag.seq && mag_now_us-mag.stamp<100000u;
    mag_present=mag_cal_valid=mag_fresh;
    mag_cal_scale_ut=bfs::kDefaultMagReference.total_ut;
  }
  const bool mag_ref_valid = magReferenceValidForCurrentOrigin();
  const float mag_norm_ut = std::sqrt(
      mag_sample.x * mag_sample.x + mag_sample.y * mag_sample.y +
      mag_sample.z * mag_sample.z);
  mag_status.present = mag_present;
  mag_status.fresh = mag_fresh;
  mag_status.cal_valid = mag_cal_valid;
  mag_status.ref_valid = mag_ref_valid;
  mag_status.seq = mag_sample.seq;
  mag_status.norm_ut = mag_norm_ut;
  // 显示口径与模长偏差门一致：优先标定拟合场强，无效时回退站点总场
  // （见 mag_measurement_gate.h note；避免 ndev 显示与门控判据两套参考）。
  const float mag_norm_ref_ut =
      (mag_cal_valid && std::isfinite(mag_cal_scale_ut) && mag_cal_scale_ut > 5.0f)
          ? mag_cal_scale_ut
          : bfs::g_mag_reference.total_ut;
  mag_status.norm_dev_ut = std::fabs(mag_norm_ut - mag_norm_ref_ut);
  mag_status.age_ms = (mag_sample.seq == 0U || mag_sample.timestamp_us == 0U)
                          ? 0xFFFFFFFFu
                          : (mag_now_us - mag_sample.timestamp_us) / 1000U;
  mag_status.last_gate_reason =
      static_cast<uint8_t>(bfs::MagGateReason::None);
  mag_real_for_init =
      g_heading_aid_mode != 2U &&
      mag_present && mag_fresh && mag_sample.seq != 0U && mag_cal_valid && mag_ref_valid &&
      std::isfinite(mag_sample.x) && std::isfinite(mag_sample.y) &&
      std::isfinite(mag_sample.z) &&
      mag_norm_ut >= 15.0f && mag_norm_ut <= 100.0f;
  if (mag_real_for_init)
  {
    mag_ut << mag_sample.x, mag_sample.y, mag_sample.z;
  }
  else
  {
    mag_ut.setZero();
    bfs::MagGateReason init_reason = bfs::MagGateReason::None;
    if (!mag_present || !mag_fresh || mag_sample.seq == 0U)
    {
      init_reason = bfs::MagGateReason::Stale;
    }
    else if (!mag_cal_valid)
    {
      init_reason = bfs::MagGateReason::CalInvalid;
    }
    else if (!mag_ref_valid)
    {
      init_reason = bfs::MagGateReason::RefInvalid;
    }
    else if (!std::isfinite(mag_sample.x) || !std::isfinite(mag_sample.y) ||
             !std::isfinite(mag_sample.z))
    {
      init_reason = bfs::MagGateReason::NonFinite;
    }
    else if (mag_norm_ut < 15.0f)
    {
      init_reason = bfs::MagGateReason::NormLow;
    }
    else
    {
      init_reason = bfs::MagGateReason::NormHigh;
    }
    mag_status.last_gate_reason = static_cast<uint8_t>(init_reason);
  }

  // ====================================================================
  // 3. 统一静止检测 (Unified Static Detection)
  // ====================================================================
  //
  // 检测条件：
  // 1. 加速度模长在 9.5 ~ 10.1 m/s² 范围内（接近重力）
  // 2. 角速度模长足够小 (< 0.01 rad/s)
  // 3. 相邻帧的加速度和角速度变化都很小（防止单帧噪声误触发）
  // 4. 连续 50 帧满足条件才认为真正静止（约 250ms @200Hz）
  //
  // 注意：不依赖 GNSS 速度条件，避免 GNSS 噪声导致漏触发
  //

  // A. 统一静止检测（Icm45686StaticDetector，含迟滞+置信度）
  static bool static_det_configured = false;
  if (!static_det_configured) {
    Icm45686StaticDetectorConfigureThresholds(
        static_det,
        9.5f, 10.1f, 0.01f, 0.5f, 0.05f);
    // 减少"运动→静止"死区：原 50 帧(250ms) 改为 20 帧(100ms)。
    // 减少后 ZUPT 更早启动，运动停止后速度积分误差更小；代价是误判概率略增，
    // 但迟滞机制（exit_min_frames=5）足以过滤单帧抖动。
    static_det.enter_min_frames = 20;
    static_det.exit_min_frames = 5;
    static_det_configured = true;
  }
  Icm45686StaticDetectorUpdate(imu_accel_mps2, imu_gyro_radps, static_det);
  // 有油门出力且 EKF 已初始化时，禁止把“静止”用于 ZUPT/重力/静止陀螺辅助：
  // 螺旋桨振动/机体微动可能在个别帧同时满足模长与角速率门限，误判静止会把
  // 真实垂直速度拉零。用 g_is_unlocked 门控，避免地面未解锁时摇杆微动
  // （throttlePercent>3%）阻断 EKF 初始化；初始化后重置检测器，落地收油门后
  // 重新积累。检测器本身继续更新，不改变初始化语义。
  if (g_is_unlocked && nav_system_initialized && throttlePercent >= 3.0f)
  {
    Icm45686StaticDetectorReset(static_det);
  }
  // ★ 2026-08-21 光流静止出口：检测器原有唯一出口是 GNSS 速度>1.5m/s（见下方
  //   GNSS 分支），室内无 GNSS 时恒速平飞会误确认静止 → ZUPT 钉零速度 → 光流
  //   融合又被 confirmed_static 门控自我禁用（唯一能证伪静止的传感器被静止假设
  //   关掉）。这里用新鲜有效的光流速度做第二出口：模长>1m/s 期间持续按住复位，
  //   检测器无法积累确认帧（与 GNSS 出口同构：只出不进，非对称；光流静止噪声
  //   ≪1m/s，不误挡真静止确认）。
  if (flow_data.is_flow_valid &&
      (millis() - flow_data.last_update_ms) <= kFlowDataStaleTimeoutMs)
  {
    const float flow_speed_mps =
        sqrtf(flow_data.velocity_x_mps * flow_data.velocity_x_mps +
              flow_data.velocity_y_mps * flow_data.velocity_y_mps);
    if (flow_speed_mps > 1.0f)
    {
      Icm45686StaticDetectorReset(static_det);
    }
  }
#ifdef BFS_PRELAUNCH_ALIGN_STABILITY_GATE
  // 仅初始化前生效；初始化后立即让位于统一静止检测器，ZUPT/静止陀螺
  // 语义完全不变。GNSS 零速条件用于排除“匀速转动平台”（如发射自旋）。
  const bool prelaunch_window_ok =
      InsPreLaunchAlignUpdate(prelaunch_align, imu_accel_mps2, imu_gyro_radps);
  const bool gnss_recent_for_align =
      (last_gnss_nav_valid_ms != 0U) &&
      (static_cast<uint32_t>(millis() - last_gnss_nav_valid_ms) < 500U);
  const float gnss_speed_align_mps = std::hypot(
      gnss_status.last_obs_vel_n_mps, gnss_status.last_obs_vel_e_mps);
  const bool prelaunch_align_ok =
      !nav_system_initialized && prelaunch_window_ok &&
      gnss_recent_for_align && (gnss_speed_align_mps < 0.5f) &&
      s_imu_health.staticAidsAllowed();
  g_sil_pre_stable = prelaunch_window_ok;
  g_sil_pre_ok = prelaunch_align_ok;
  g_sil_pre_accel_norm = prelaunch_align.accel_mean_body.norm();
  g_sil_pre_accel_std = prelaunch_align.accel_std_mps2;
  g_sil_pre_gyro_norm = prelaunch_align.gyro_mean_norm_radps;
  g_sil_pre_gyro_std = prelaunch_align.gyro_std_norm_radps;
  if (nav_system_initialized)
  {
    InsPreLaunchAlignReset(prelaunch_align);
  }
#else
  const bool prelaunch_align_ok = false;
#endif
  // ★ HIL 模式下静止确认恒为 false。
  //   静止判据基于 IMU 方差，而 HIL 的 plant 在自由落体时比力恒为 0（失重，
  //   物理上正确），方差也是 0——飞控会把自由落体判成静止。一旦判成静止，
  //   ZUPT 会把速度强制归零、高度永不积分；同时气压观测因 innovation 过大被
  //   NIS 拒收，形成死锁。实测：plant 落地 15 m，estimated_height 纹丝不动。
  //   这条门会一并禁掉 ZUPT、静止重力辅助、静态陀螺零偏与静止零位移保持。
  //   真实飞行不会自由落体，HIL 外的行为不变。
  bool is_static_confirmed =
      // 只有台架上锁且有新鲜模拟观测时允许初始静止对准，飞行模式保留原有静止判据。
      (!g_hil_mode || (run_mode::bench() && !g_is_unlocked && g_hil_last_imu_ms && mag_fresh && isGnssInstantValidForNav())) &&
      (static_det.confirmed_static || prelaunch_align_ok) &&
      s_imu_health.staticAidsAllowed();
  // 诊断镜像：静止检测状态（DBG `ekfbias` 读，判「静止校准有没有真正触发」）
  g_nav_static_frames = static_det.confirmed_static_frames;
  g_nav_static_flag = static_cast<uint8_t>((static_det.confirmed_static ? 1U : 0U) |
                                           (is_static_confirmed ? 2U : 0U));

#if BFS_NAVIGATION_PARAM_ALIGN
  {
    // 书本参数辨识法精对准（§9.9.2）：静止时速度误差做三次曲线拟合，
    // 反解失准角与等效漂移。只记录/打印，不改姿态（上层决策）。
    static InsParamAlign s_param_align;
    static uint32_t s_param_start_ms = 0;
    static bool s_param_reported = false;
    if (is_static_confirmed)
    {
      if (s_param_align.count() == 0)
      {
        s_param_start_ms = millis();
        s_param_reported = false;
      }
      const float t_s = static_cast<float>(millis() - s_param_start_ms) * 1e-3f;
      const Eigen::Vector3f v = nav_ekf.ned_vel_mps();
      (void)s_param_align.Update(t_s, v(1), v(0));
    }
    else
    {
      s_param_align.Reset();
    }
    if (!s_param_reported && s_param_align.full())
    {
      const InsParamAlign::Result r =
          s_param_align.Solve(nav_ekf.lat_rad(), 9.79f);
      if (r.valid)
      {
        Serial8.printf("[Nav] ParamAlign phi_e=%.3f phi_n=%.3f phi_u=%.3f deg (n=%d, res=%.4f)\n",
                       static_cast<double>(r.phi_e_rad) * 57.2958,
                       static_cast<double>(r.phi_n_rad) * 57.2958,
                       static_cast<double>(r.phi_u_rad) * 57.2958,
                       r.sample_count, static_cast<double>(r.fit_residual_rms));
        s_param_reported = true;
      }
    }
  }
#endif
  // 地面静止门：EKF 已初始化、油门未上量且检测器确认静止才累计。
  // ★ 它只置「静止已确认」标志（供无磁位置保持放行），**不估计也不修正任何
  //   零偏或航向**。静止时没有绝对航向源（磁矢量在 mode>=1 被关闭，GNSS 速度为 0），
  //   yaw 与 gyro_bias_z 均不可观，姿态只随陀螺积分漂移——见 L2270 附近的对准语义。
  // g_static_calib_required_s 当前无赋值点（默认 0 s），即「确认静止当帧置位」；
  // 若要按 30 s 静置才放行无磁保持，需显式给它赋值。
  if (!g_imu_static_calibrated && nav_system_initialized &&
      throttlePercent < 3.0f && is_static_confirmed &&
      std::isfinite(nav_update_dt_s) && nav_update_dt_s > 0.0f)
  {
    g_static_calib_s += nav_update_dt_s;
    if (g_static_calib_s >= g_static_calib_required_s)
    {
      g_imu_static_calibrated = true;
    }
  }
    // 静止零位移伪量测（相对定位）：p(t)=p(t0)，锚点只在静止确认后保存。
    // 仅无GNSS新鲜量测、fake origin、油门<3%时启用；运动/恢复GNSS立即退出。
    // 注意：这是相对位置保持，不是绝对位置；不能替代GNSS。
    {
      static Eigen::Vector3d s_static_pos_anchor = Eigen::Vector3d::Zero();
      static bool s_static_pos_anchor_valid = false;
      // ★ HIL 模式下必须禁用这条相对位置保持。
      //   它的前提是「静止确认」，而静止判据基于 IMU 方差——plant 自由落体时
      //   比力恒为 0（失重，物理上正确），方差也是 0，飞控会把下落误判成静止；
      //   再叠加「油门<3% + 假原点」，就把位置死锚在原点，把气压与 GNSS 观测
      //   全部覆盖掉。实测现象：plant 已落地 15 m，estimated_height 仍纹丝不动，
      //   油门一上来锚定解除再想追已经追不上。
      //   真实飞行不会自由落体，这条门只对 HIL 关闭。
      const bool static_pos_hold =
          !g_hil_mode && is_static_confirmed && throttlePercent < 3.0f &&
          nav_initialized_with_fake_origin;
      if (static_pos_hold)
      {
        if (!s_static_pos_anchor_valid)
        {
          s_static_pos_anchor = nav_ekf.lla_rad_m();
          s_static_pos_anchor_valid = true;
        }
        const uint32_t _pos_start_us = micros();
        nav_ekf.MeasurementUpdatePositionDetailed(
            s_static_pos_anchor, 0.5f, 1.0f);
        const uint32_t _pos_us = micros() - _pos_start_us;
        if (_pos_us > g_nav_prof_pos_max_us) { g_nav_prof_pos_max_us = _pos_us; }
      }
      else
      {
        s_static_pos_anchor_valid = false;
      }
    }
  const float static_confidence = static_det.confidence;
#ifdef FW_SIL_REAL_NAV
  g_sil_nav_debug_static = is_static_confirmed;
  g_sil_nav_debug_static_confidence = static_confidence;
  g_sil_nav_debug_static_frames = static_det.confirmed_static_frames;
  g_sil_nav_debug_initialized = nav_system_initialized;
#endif

  // GNSS 数据新鲜度由 UBX epoch 队列驱动；每次成功出队就是唯一消费凭证。
  gnss_status.epoch_count = ubx.queued_epoch_count();
  gnss_status.pending_epoch_count = ubx.pending_epoch_count();
  gnss_status.parser_queue_overflow_count = ubx.queue_overflow_count();
  gnss_status.parser_eoe_without_pvt_count = ubx.eoe_without_pvt_count();
  gnss_status.parser_nav_pvt_count = ubx.nav_pvt_count();
  gnss_status.parser_nav_eoe_count = ubx.nav_eoe_count();
  gnss_status.tow_mismatch_count = ubx.tow_mismatch_count();

  // 串口和 S05 扩展保留天线原始观测。供 EKF、航向、静止门和重锚的副本只修正一次。
  bfs::UbxEpoch antenna_epoch;
  const bool has_gnss_epoch = popNavigationGnssEpoch(antenna_epoch);
  bfs::UbxEpoch gnss_epoch = antenna_epoch;
#ifdef FW_SIL_REAL_NAV
  g_sil_nav_debug_gnss_epoch = has_gnss_epoch;
#endif
  // 注：NMEA 兜底已内聚进库（2026-08-09）——kAuto 模式下 UBX 失效时库内自动
  // 合成 NMEA epoch 入同一队列，导航层无感（见 lib/ublox-main Ubx::TryPushNmeaEpoch）。
  const bool perform_measurement_update =
      InsGnssShouldConsumeEpoch(has_gnss_epoch, false);
  float gnss_measurement_age_s = BFS_NAVIGATION_GNSS_DELAY_S;
  bool gnss_time_mapping_valid = false;
  if (has_gnss_epoch)
  {
    gnss_status.pending_epoch_count = ubx.pending_epoch_count();
    gnss_status.has_measurement = true;
    gnss_status.has_last_epoch_tow = true;
    gnss_status.last_epoch_tow_ms = gnss_epoch.pvt_tow_ms;
    constexpr auto kBaseGnssDelayUs =
        static_cast<uint32_t>(BFS_NAVIGATION_GNSS_DELAY_S * 1000000.0f);
    // 注入历元的接收时刻已在本地时基上，参考真实接收机的 iTOW 会串源。
    const InsGnssEpochTimeMapping time_mapping = g_hil_mode
        ? InsGnssEpochTimeMapping{true, gnss_epoch.receive_time_us - kBaseGnssDelayUs}
        : InsGnssMapEpochToLocalTime(
              gnss_epoch.pvt_tow_ms, gnss_epoch.receive_time_us,
              ubx.latest_epoch_tow_ms(), ubx.latest_epoch_receive_time_us(),
              kBaseGnssDelayUs);
    if (time_mapping.valid)
    {
      gnss_time_mapping_valid = true;
      gnss_measurement_age_s = InsGnssEpochAgeSeconds(time_mapping, micros());
#if BFS_NAVIGATION_GNSS_DELAY_AUTO_ESTIMATE && BFS_NAVIGATION_GNSS_DELAY_AUTO_APPLY
      // 仅在估计有效、曲线尖锐、与先验偏差合理时替换固定 15 ms。
      // 偏差门限必须 ≥ 估计器的搜索上界，否则上界附近的 τ 永远被丢弃
      // （0~150 ms 网格 + 15 ms 先验 + 100 ms 门限 ⇒ 实际最多只能用到 115 ms）。
      const uint32_t now_auto_apply_ms = millis();
      uint8_t block = 0U;
      if (!gnss_status.auto_delay_valid) block |= 1U << 5;
      // 该否决按 `accel_rms_g > 0.15 g` 判定（ins_vibration_adaptive.h），
      // 而导弹 6.4 g→0 的推力台阶本身就把窗口 RMS 顶满 ⇒ 在弹道上恒真，
      // 拦掉的是确定性机动而不是振动。2026-10-27 追踪实测：t=21–24 s 时
      // 估计已 valid、锐度 0.09、偏差在限内，唯一否决位就是这一位。
      // 宏仍决定默认值，SIL 可用 `--vib-veto 0|1` 在同一二进制内做 A/B。
#ifdef FW_SIL_REAL_NAV
      const bool vib_veto_on =
          (g_sil_delay_vib_veto >= 0)
              ? (g_sil_delay_vib_veto != 0)
              : (BFS_NAVIGATION_GNSS_DELAY_AUTO_VIB_VETO != 0);
#else
      const bool vib_veto_on = (BFS_NAVIGATION_GNSS_DELAY_AUTO_VIB_VETO != 0);
#endif
      if (vib_veto_on && gnc_tel.vib_high) block |= 1U << 0;
      if ((now_auto_apply_ms - gnss_status.auto_delay_last_ms) > 5000U)
      {
        block |= 1U << 1;
      }
      if (gnss_status.auto_delay_sharpness < 0.003f) block |= 1U << 2;
      // 死区：|τ̂−先验| 小于一个网格步时，估计差落在自己的量化误差内，保留先验。
#ifdef FW_SIL_REAL_NAV
      const float auto_deadband_s =
          (g_sil_delay_deadband_s >= 0.0f)
              ? g_sil_delay_deadband_s
              : BFS_NAVIGATION_GNSS_DELAY_AUTO_DEADBAND_S;
#else
      const float auto_deadband_s = BFS_NAVIGATION_GNSS_DELAY_AUTO_DEADBAND_S;
#endif
      if (auto_deadband_s > 0.0f &&
          std::fabs(gnss_status.auto_delay_tau_s -
                    BFS_NAVIGATION_GNSS_DELAY_S) < auto_deadband_s)
      {
        block |= 1U << 4;
      }
#ifdef FW_SIL_REAL_NAV
      const float auto_cap_s = (g_sil_delay_cap_ms > 0.0f)
                                   ? g_sil_delay_cap_ms * 1.0e-3f
                                   : BFS_NAVIGATION_GNSS_DELAY_AUTO_CAP_S;
#else
      const float auto_cap_s = BFS_NAVIGATION_GNSS_DELAY_AUTO_CAP_S;
#endif
      if (std::fabs(gnss_status.auto_delay_tau_s -
                    BFS_NAVIGATION_GNSS_DELAY_S) > auto_cap_s)
      {
        block |= 1U << 3;
      }
      /* 拟合质量门：自报残差过大说明"参考轨迹与 GNSS 同步"这一前提本身不成立
      //  （强振动污染纯 IMU 参考、IMU 冻结使参考停止推进）。与 `vib_high` 不同，
      //  这是估计器对自己拟合质量的度量，不会被确定性机动顶满。
      //  实测：取消否决后 `vib2g_8p4g` 位置 RMSE 3.07→28.06 m、
      //  `imu_stuck` 3.11→34.37 m，而 100 ms 延时档同切换得到 −12.75 m。 */
#ifdef FW_SIL_REAL_NAV
      const float resid_cap =
          (g_sil_delay_max_resid_mps >= 0.0f)
              ? g_sil_delay_max_resid_mps
              : BFS_NAVIGATION_GNSS_DELAY_AUTO_MAX_RESIDUAL_MPS;
#else
      const float resid_cap = BFS_NAVIGATION_GNSS_DELAY_AUTO_MAX_RESIDUAL_MPS;
#endif
      if (resid_cap > 0.0f &&
          gnss_status.auto_delay_residual_mps > resid_cap)
      {
        block |= 1U << 6;
      }
      gnss_status.auto_delay_apply_block = block;
      if (block == 0U)
      {
        gnss_measurement_age_s = gnss_status.auto_delay_tau_s;
        gnss_status.auto_delay_applied_count++;
#ifdef FW_SIL_REAL_NAV
        // §4.24ax：把"应用量抖动"与"其它配置差异"分离。freeze=锁存首次应用值（零抖动、
        // 保留同一常量偏差）；lpf>0 用 0.1 s（GNSS 历元）步长做一阶平滑。两者默认关。
        if (g_sil_delay_apply_freeze || g_sil_delay_apply_lpf_s > 0.0f)
        {
          static float s_applied_age_latch_s = -1.0f;
          if (s_applied_age_latch_s < 0.0f)
          {
            s_applied_age_latch_s = gnss_measurement_age_s;
          }
          else if (g_sil_delay_apply_lpf_s > 0.0f)
          {
            const float alpha = 0.1f / (g_sil_delay_apply_lpf_s + 0.1f);
            s_applied_age_latch_s +=
                (gnss_measurement_age_s - s_applied_age_latch_s) * alpha;
          }
          gnss_measurement_age_s = s_applied_age_latch_s;
        }
#endif
      }
#endif
      gnss_status.last_measurement_age_s = gnss_measurement_age_s;
    }
    else
    {
      gnss_status.time_mapping_invalid_count++;
    }
  }

  // GNSS 一致性监视所需的机体系比力→NED 速度增量（每帧积累，epoch 消费后清零）。
  if (nav_system_initialized)
  {
    const Eigen::Matrix3f c_b2n = bfs::quat2dcm(nav_ekf.quat()).transpose();
    const Eigen::Vector3f specific_force_ned =
        c_b2n * (imu_accel_mps2 - nav_ekf.accel_bias_mps2());
    Eigen::Vector3f gravity_ned;
    gravity_ned << 0.0f, 0.0f,
        static_cast<float>(nav_ekf.gravity_mps2());
    const Eigen::Vector3f accel_ned = specific_force_ned + gravity_ned;
    s_gnss_imu_dv_accum += accel_ned * nav_update_dt_s;

    // ── 三轴运动加速度观测器（只读观测量，供上位机制导使用）────────────
    // 把比力（快但带振动）与 EKF 位置/速度（干净但滞后）融合成低噪声、
    // 无滞后的加速度估计。结果只写全局观测量供遥测上报，**不参与任何控制
    // 计算**，因此不改变现有控制行为。见 include/accel_observer.h。
    {
      static bfs::AccelObserver3 s_accel_obs;
      const Eigen::Vector3f vel_ned = nav_ekf.ned_vel_mps();
      // 位置观测要有可信原点；速度/比力只要导航初始化即可用
      const bool pos_ok = is_origin_lla_set;
      s_accel_obs.step(nav_update_dt_s,
                       relative_north, relative_east, relative_down,
                       vel_ned(0), vel_ned(1), vel_ned(2),
                       specific_force_ned(0), specific_force_ned(1),
                       specific_force_ned(2),
                       static_cast<float>(nav_ekf.gravity_mps2()),
                       pos_ok, true, true);
      bfs::g_accel_est_north_mps2 = s_accel_obs.accel_north();
      bfs::g_accel_est_east_mps2 = s_accel_obs.accel_east();
      bfs::g_accel_est_up_mps2 = s_accel_obs.accel_up();
      bfs::g_accel_est_valid = pos_ok ? 1.0f : 0.0f;
      bfs::g_accel_noise_north_mps2 = s_accel_obs.noise_north();
      bfs::g_accel_noise_east_mps2 = s_accel_obs.noise_east();
      bfs::g_accel_noise_up_mps2 = s_accel_obs.noise_up();
    }
  }
  else
  {
    // 导航未初始化：观测量归零并置无效，避免上位机拿到上一状态残值
    bfs::g_accel_est_north_mps2 = 0.0f;
    bfs::g_accel_est_east_mps2 = 0.0f;
    bfs::g_accel_est_up_mps2 = 0.0f;
    bfs::g_accel_est_valid = 0.0f;
  }

  const bool gnss_data_fresh_for_nav = isGnssDataFreshForNav();
  bfs::GnssLeverOffset lever_offset;
  bool lever_ready = true;
  if (has_gnss_epoch && nav_system_initialized && nav_ekf.has_gnss_lever()) {
    Eigen::Vector3d imu_lla(antenna_epoch.lat_rad, antenna_epoch.lon_rad, antenna_epoch.alt_wgs84_m);
    Eigen::Vector3f imu_vel(antenna_epoch.north_vel_mps, antenna_epoch.east_vel_mps, antenna_epoch.down_vel_mps);
    // 本段在 TimeUpdate 之前，姿态历史止于上一拍。对准观测所在的时刻再做速度外推。
    // @formula age_history = max(0, age_gnss − Δt_nav)。@ref S05-机载制导协议 §4、MOD-002 §0
    const float age = std::max(0.f, gnss_measurement_age_s - nav_update_dt_s);
    lever_ready = gnss_time_mapping_valid && std::isfinite(gnss_measurement_age_s) &&
                  gnss_measurement_age_s >= 0.f && nav_ekf.AntennaToImu(imu_vel, imu_lla, age, &lever_offset);
    if (lever_ready) {
      gnss_epoch.lat_rad = imu_lla.x(); gnss_epoch.lon_rad = imu_lla.y();
      gnss_epoch.lat_deg = imu_lla.x() * kGeoDegPerRad; gnss_epoch.lon_deg = imu_lla.y() * kGeoDegPerRad;
      gnss_epoch.alt_wgs84_m = static_cast<float>(imu_lla.z());
      gnss_epoch.north_vel_mps = imu_vel.x(); gnss_epoch.east_vel_mps = imu_vel.y();
      gnss_epoch.down_vel_mps = imu_vel.z();
    }
  }
  const auto *lever = nav_system_initialized && nav_ekf.has_gnss_lever() ? &lever_offset : nullptr;
  const bool gnss_quality_ok = has_gnss_epoch && lever_ready && gnssEpochPassesFullQuality(gnss_epoch);
#if BFS_NAVIGATION_GNSS_HACC_GATE
  // hAcc 门控：位置精度差于阈值时不再按“全质量”融合，改走降级路径。
  const bool hacc_gate_for_nav =
      gnss_quality_ok && gnss_epoch.horz_acc_m >= BFS_NAVIGATION_GNSS_HACC_GATE_M;
#else
  const bool hacc_gate_for_nav = false;
#endif
  const bool full_quality = gnss_quality_ok && !hacc_gate_for_nav;
  // 首次真实重锚必须使用高精度解；低精度/野值帧不能把 EKF 从假原点锚到错误位置。
  const bool gnss_quality_for_reanchor =
      full_quality &&
      gnss_epoch.horz_acc_m > 0.0f &&
      gnss_epoch.horz_acc_m <= GNSS_INIT_MAX_H_ACC_M &&
      (gnss_epoch.vert_acc_m <= 0.0f ||
       gnss_epoch.vert_acc_m <= GNSS_INIT_MAX_V_ACC_M) &&
      (gnss_epoch.spd_acc_mps <= 0.0f ||
       gnss_epoch.spd_acc_mps <= GNSS_INIT_MAX_S_ACC_MPS);
  const bool first_anchor_ready = InsGnssShouldReanchor(
      has_gnss_epoch, gnss_quality_for_reanchor, gnss_time_mapping_valid,
      gnss_measurement_age_s, GNSS_FIRST_REANCHOR_MAX_AGE_S,
      nav_initialized_with_fake_origin, nav_has_real_gnss_anchor);
  // 初始化仍按原逻辑选择真/假原点。假原点已建立后，仅首个合格历元能切换基准。
  const bool origin_allows_update = !nav_system_initialized || InsGnssOriginAllowsUpdate(
      nav_initialized_with_fake_origin, g_is_unlocked, first_anchor_ready);
  const bool gnss_full_quality_for_nav = full_quality && origin_allows_update;
  const bool gnss_downgrade_quality_for_nav = origin_allows_update && has_gnss_epoch &&
      lever_ready && !full_quality && gnssEpochQualifiesForDowngrade(gnss_epoch);
  bool gnss_instant_valid_for_nav = gnss_full_quality_for_nav;

  // 慢漂移/欺骗一致性：只在完整质量 epoch 上做窗口检验；Suspect 时把
  // gnss_instant_valid_for_nav 置 false，让后续 GNSS 更新跳过，并让 AHRS/光流
  // 辅助接管。它不是瞬时野值门（后者仍在 EKF 内保留）。
  if (nav_system_initialized && gnss_full_quality_for_nav)
  {
    const uint32_t now_us = micros();
    const float epoch_dt_s =
        (s_gnss_last_epoch_us == 0U)
            ? 0.0f
            : static_cast<float>(static_cast<uint32_t>(now_us -
                                                        s_gnss_last_epoch_us)) *
                  1.0e-6f;
    Eigen::Vector3d gnss_pos_ned = Eigen::Vector3d::Zero();
    bool pos_valid = false;
    if (is_origin_lla_set)
    {
      const Eigen::Vector3d gnss_lla(gnss_epoch.lat_rad, gnss_epoch.lon_rad,
                                     static_cast<double>(gnss_epoch.alt_wgs84_m));
      const Eigen::Vector3d origin_lla(origin_lat_rad, origin_lon_rad,
                                       origin_alt_m);
      if (gnss_lla.allFinite() && origin_lla.allFinite())
      {
        gnss_pos_ned = bfs::lla2ned(gnss_lla, origin_lla, bfs::AngPosUnit::RAD);
        pos_valid = gnss_pos_ned.allFinite();
      }
    }
    bool flow_valid = false;
    Eigen::Vector3f flow_ned = Eigen::Vector3f::Zero();
    if (flow_data.is_flow_valid && flow_data.flow_quality >= 50 &&
        (millis() - flow_data.last_update_ms) <= kFlowDataStaleTimeoutMs &&
        std::isfinite(flow_data.velocity_x_mps) &&
        std::isfinite(flow_data.velocity_y_mps))
    {
      const Eigen::Matrix3f c_b2n = bfs::quat2dcm(nav_ekf.quat()).transpose();
      Eigen::Vector3f flow_body;
      flow_body << static_cast<float>(flow_data.velocity_x_mps),
          static_cast<float>(flow_data.velocity_y_mps), 0.0f;
      flow_ned = c_b2n * flow_body;
      flow_valid = flow_ned.allFinite();
    }
    bfs::GnssConsistencyInput consistency_input;
    consistency_input.dt_s = (epoch_dt_s > 0.0f && epoch_dt_s <= 0.35f)
                                 ? epoch_dt_s
                                 : 0.1f;
    consistency_input.gnss_vel_ned
        << gnss_epoch.north_vel_mps, gnss_epoch.east_vel_mps,
        gnss_epoch.down_vel_mps;
    consistency_input.imu_dv_ned = s_gnss_imu_dv_accum;
    consistency_input.pos_valid = pos_valid;
    consistency_input.gnss_pos_ned = gnss_pos_ned.cast<float>();
    consistency_input.flow_valid = flow_valid;
    consistency_input.flow_vel_ned = flow_ned;
    consistency_input.baro_valid = pos_valid && std::isfinite(baro_altitude);
    consistency_input.gnss_alt_up_m =
        pos_valid ? -static_cast<float>(gnss_pos_ned.z()) : 0.0f;
    consistency_input.baro_alt_up_m = baro_altitude;
    consistency_input.reset =
        (s_gnss_last_epoch_us == 0U || !(epoch_dt_s > 0.0f) ||
         epoch_dt_s > 0.35f);
    const bfs::GnssConsistencyStatus consistency_status =
        s_gnss_consistency.update(consistency_input);
    publishGnssConsistency(consistency_status);
    if (consistency_status.state == bfs::GnssConsistencyState::Suspect &&
        g_gnss_consistency_reject_enabled)
    {
      ++gnss_status.consistency_reject_count;
      gnss_instant_valid_for_nav = false;
    }
    s_gnss_last_epoch_us = now_us;
    s_gnss_imu_dv_accum.setZero();
  }
  else if (!gnss_data_fresh_for_nav)
  {
    s_gnss_consistency.reset();
    publishGnssConsistency(s_gnss_consistency.status());
    s_gnss_last_epoch_us = 0U;
    s_gnss_imu_dv_accum.setZero();
  }

  // 复制已出队、判过时间与质量的同一历元，绝不额外 PopEpoch 或让物理数据跨进 HIL。
  if (has_gnss_epoch) s05::observe(antenna_epoch,gnss_instant_valid_for_nav);
  if (gnss_instant_valid_for_nav || gnss_downgrade_quality_for_nav)
  {
    gnss_status.has_last_tow = true;
    gnss_status.last_tow_ms = gnss_epoch.pvt_tow_ms;
    aid_tracker.MarkAvailable(bfs::AidSource::Gnss, true);
  }
  else if (has_gnss_epoch)
  {
    aid_tracker.MarkAvailable(bfs::AidSource::Gnss, false);
  }

  if (gnss_instant_valid_for_nav)
  {
    last_gnss_nav_valid_ms = millis();
  }

  // ====================================================================
  // 4. EKF 状态机管理
  // ====================================================================

  if (!nav_system_initialized)
  {
    // --- 初始化阶段 ---
    // 只要确认静止，即使没有 GPS 也允许初始化
    //
    // ★ 对准语义（必须读懂，避免误称为“罗经对准”）：
    //   本机**没有**秦书 §9.9 的静基座罗经/自对准：MEMS 陀螺零偏（配置的初始
    //   不确定度 0.4 dps）远大于地球自转水平分量（长沙 28.2°N 时 ω_ie·cosL≈13.25°/h），
    //   无法用 ω_ie 定向；§9.9 的粗对准双矢量是 g^b 与 ω_ie^b，这里第二把
    //   “尺子”使用可信磁场；缺少磁场时重力不提供真北方位。
    //   参考：@ref REF-120 §9.9 p.322–338（对准与可观测性）、
    //        notes/06 §1（φ_U≈ε_E/(ω_ie·cosL)）。局部初始方位的先验不代表真北精度。
    // 发射振动下用对准窗口的平均矢量初始化；默认宏未定义时行为不变。
    Eigen::Vector3f init_accel_mps2 = imu_accel_mps2;
    Eigen::Vector3f init_gyro_radps = imu_gyro_radps;
#ifdef BFS_PRELAUNCH_ALIGN_STABILITY_GATE
    if (prelaunch_align_ok)
    {
      init_accel_mps2 = prelaunch_align.accel_mean_body;
      init_gyro_radps = prelaunch_align.gyro_mean_body;
    }
#endif
    // 在选择台架入口、先验和磁偏角之前，用实际对准比力检查磁场可观测性。
    Eigen::Matrix3f init_basis;
    if (is_static_confirmed && mag_real_for_init &&
        !TiltCompassBasis(init_accel_mps2,mag_ut,init_basis)) {
      mag_real_for_init = false;
      mag_ut.setZero();
    }
    if (is_static_confirmed
        && (!run_mode::bench() || (gnss_instant_valid_for_nav && mag_real_for_init))
       )
    {
      Serial8.println("[Nav] Static Detected. Attempting EKF Init...");

      // 如果 EKF 未初始化，用原始GNSS经纬高覆盖 Geodetic_Pos_Packet (大地坐标系位置)
      if (gnss_instant_valid_for_nav)
      {
        Geodetic_Pos_Packet.latitude = gnss_epoch.lat_rad;
        Geodetic_Pos_Packet.longitude = gnss_epoch.lon_rad;
        Geodetic_Pos_Packet.height = gnss_epoch.alt_wgs84_m;
      }

      // 同时也把位置填进去 (注意 INS 包通常是 NED 相对位置，或者也是 LLA)
      // 如果 INS_GNSS_Packet.location_north 是绝对位置 (如 UTM)，这里很难填
      // 如果是相对位置，设为 0
      INS_GNSS_Packet.location_north = 0.0f;
      INS_GNSS_Packet.location_east = 0.0f;
      INS_GNSS_Packet.location_down = 0.0f;

      // 准备初始状态向量
      Eigen::Vector3f init_vel_ned = Eigen::Vector3f::Zero(); // 初始速度设为0
      Eigen::Vector3d init_lla;

      // 检查 GPS 质量
      const bool gps_available =
          gnss_instant_valid_for_nav &&
          gnss_epoch.horz_acc_m > 0.0f &&
          gnss_epoch.horz_acc_m <= GNSS_INIT_MAX_H_ACC_M &&
          (gnss_epoch.vert_acc_m <= 0.0f ||
           gnss_epoch.vert_acc_m <= GNSS_INIT_MAX_V_ACC_M) &&
          (gnss_epoch.spd_acc_mps <= 0.0f ||
           gnss_epoch.spd_acc_mps <= GNSS_INIT_MAX_S_ACC_MPS);

      if (gps_available)
      {
        // [情况A] 有 GPS: 使用真实坐标
        init_lla << gnss_epoch.lat_rad, gnss_epoch.lon_rad,
            static_cast<double>(gnss_epoch.alt_wgs84_m);
        Serial8.println("[Nav] Init with VALID GPS Fix.");
      }
      else
      {
        // [情况B] 无 GPS: 使用默认坐标 (伪造原点)
        // 默认坐标设为长沙 (28.2N, 112.9E) 或任意合理值
        // 这对于局部姿态解算没有影响，但能让 EKF 建立重力模型
        double def_lat = 28.2 * DEG_TO_RAD;
        double def_lon = 112.9 * DEG_TO_RAD;
        double def_alt = 50.0;
        init_lla << def_lat, def_lon, def_alt;
        Serial8.println("[Nav] Init with FAKE Origin (No GPS).");
      }

      // ------------------------------------------------------------
      // EKF 噪声参数配置 (针对 ICM-42688 调优)
      // ------------------------------------------------------------

      // 1. 陀螺仪参数 (ICM-42688 精度极高，可以信任)
      // 降低测量噪声，提高姿态响应速度
      nav_ekf.gyro_std_radps(0.0015f);              // 减小 gyro_std 告诉 EKF："陀螺仪很准，别轻易改我的航向"
      // 零偏一阶 Gauss-Markov 驱动噪声: 设为 0.3 dps = 0.00524 rad/s。
      // 之前 0.05dps 过小导致 P 矩阵坍缩, Kalman 增益趋于零, Z 轴零偏无法修正。
      // 提高到 0.3dps 确保 EKF 持续信任新量测, 不会在长静止后锁死旧零偏估计。
      nav_ekf.gyro_markov_bias_std_radps(0.00524f); // 0.3 dps → rad/s
      nav_ekf.gyro_tau_s(180.0f);                    // 零偏时间常数 180s (参考 esp32-ins-gnss-fusion)

      // 2. 加速度计参数 (受共轴双桨震动影响大，需保守)
      // 适当增大测量噪声，防止震动导致状态发散
      nav_ekf.accel_std_mps2(0.25f);             // 设为 0.15~0.2 以抵抗震动

      // 3. 初始状态不确定度 (参考 esp32-ins-gnss-fusion)
      //    ★ 2026-08-13 优化研究修正（原 π，仿真实证"航向弱可观踢动"机制）：
      //    ① 缺磁时局部航向由预设初值确定，不声称具有真北精度；
      //    ② 仿真证明 P0(8,8)=π 时，大比力水平分量（VTOL 过渡/转弯）会把 GNSS
      //      速度噪声放大为 ±10-25°/epoch 的航向踢动（K[8,v] ∝ f_x·P(8,8)/Q_a），
      //      继而 GNSS 联合更新被 NIS 拒绝、位置/速度永久失锁（闭环悬停 5 场景
      //      全崩，位置误差 2.5-6.7km）；P0=0.2 rad 后闭环姿态误差 55-170°→5-17°。
      //    航向先验独立于水平调平不确定度。
      nav_ekf.init_pos_err_std_m(2.0f);            // 初始位置不确定度 2m
      nav_ekf.init_vel_err_std_mps(0.08f);         // 初始速度不确定度 0.08 m/s
      nav_ekf.init_att_err_std_rad(0.08f);         // 初始姿态 (roll/pitch) 不确定度 ~4.6度
      // 保留现有手动方位、实磁以及连续辅助模式各自的航向先验。
      nav_ekf.init_heading_err_std_rad(
          (g_heading_aid_mode >= 1U)
              ? (mag_real_for_init ? 0.1f : 0.05f)
              : 0.2f);
      nav_ekf.init_accel_bias_std_mps2(0.196f);    // 初始加速度零偏不确定度 0.02g
      nav_ekf.init_gyro_bias_std_radps(0.00698f);  // 初始陀螺零偏不确定度 0.4度/s

      // 协方差稳定化分频: 每8帧做一次完整稳定化 (200Hz/8=25Hz), 节省 CPU。
      // 2026-06-23 H743 实测该配置把 Navigation 平均耗时压到约0.58ms；
      // 主机全精度/FAST A-B 60场景回归通过后才作为默认值。
      nav_ekf.propagation_stabilize_divider(8U);
      nav_ekf.static_aid_stabilize_divider(8U);

      // 4. GNSS 参数 (使用 UBX 报告的精度)
      // 根据是否有 GPS 调整初始位置/速度的不确定度
      if (gps_available)
      {
        // 如果 GPS 信号很好，UBX 可能会报 0.1m，这会让 EKF 过于信任 GPS 而忽略 IMU
        // 建议设置一个下限 (Floor)，防止过度修正导致“抽搐”
        float h_acc = fmaxf(gnss_epoch.horz_acc_m, 0.15f);    // 水平定位精度，限制最小 0.15m
        float v_acc = fmaxf(gnss_epoch.vert_acc_m, 0.25f);    // 垂直定位精度，限制最小 0.25m
        float spd_acc = fmaxf(gnss_epoch.spd_acc_mps, 0.05f); // 速度定位精度，限制最小 0.05m/s

        nav_ekf.gnss_pos_ne_std_m(h_acc);
        nav_ekf.gnss_pos_d_std_m(v_acc);
        nav_ekf.gnss_vel_ne_std_mps(spd_acc);
        nav_ekf.gnss_vel_d_std_mps(spd_acc);
      }
      // 无 GPS 时 GNSS R 不会被消费 (perform_measurement_update 为 false),
      // 不需要设伪值. 删除了原来的 else { nav_ekf.gnss_pos_ne_std_m(0.5); ... } 死代码.

      // 执行初始化。真实磁样本给的是磁北航向，需加站点磁偏角转到真北；
      // 2026-11-07：磁偏改用运行时副本（默认值与 kDefaultMagReference 相同，
      // 异地飞行可用 DBG `magdec` 现场修正；未设置时行为不变）。
      const float mag_init_yaw_offset =
          mag_real_for_init
              ? bfs::g_mag_reference.declination_rad
              : ((g_heading_aid_mode >= 1U)
                     ? g_heading_align_deg * 0.0174532925f
                     : 0.0f);
      // 重新初始化会重置零偏估计，静止校准必须重新累积。
      g_imu_static_calibrated = false;
      g_static_calib_s = 0.0f;
      // 静止磁重对准是一次性动作，EKF 重初始化后必须重新允许一次
      g_nav_mag_realign_state = 0U;
      g_nav_mag_realign_deg = 0.0f;
      g_nav_mag_realign_done = false;
      nav_ekf.set_q_accel_scale(g_ekf_q_accel_scale);
#ifdef BFS_UNIFIED_RUN_MODE
      s05::setLever();
#else
      nav_ekf.gnss_lever_arm_body_m(
          Eigen::Vector3f(kFlightCtrlParams.gnss_lever_x_m,
                          kFlightCtrlParams.gnss_lever_y_m,
                          kFlightCtrlParams.gnss_lever_z_m));
#endif
      nav_ekf.Initialize(init_accel_mps2, init_gyro_radps, mag_ut, init_vel_ned,
                         init_lla, mag_init_yaw_offset, gps_available);
      // 初始参考点与后续解锁取点都用 IMU，伪原点和零杆臂保持原位。
      if (gps_available && nav_ekf.has_gnss_lever()) init_lla = nav_ekf.lla_rad_m();
      // IMU 合理值门限随量程缩放（默认 8 g/2000 dps 与旧 120/40 等价）；
      // 否则换 16/32 g 量程后 >12.2 g 的合法样本会被 TimeUpdate 丢弃。
      nav_ekf.set_imu_plausibility_limits(
          bfs::kIcm42688AccelRangeMps2 * 1.6f,
          bfs::kIcm42688GyroRangeRadps * 1.2f);
      mag_status.init_source = mag_real_for_init ? 1U : 0U;

      nav_system_initialized = true;

      // 设置系统原点 (Home Point)
      if (gps_available)
      {
        // Home 必须与本次 Initialize 使用同一个出队 epoch，不能回读可能已前移的 UBX 最新缓存。
        setNavigationOriginFromLlaRad(init_lla(0), init_lla(1), init_lla(2));
        nav_initialized_with_fake_origin = false;
        nav_has_real_gnss_anchor = true;
      }
      else
      {
        setNavigationOriginFromLlaRad(init_lla(0), init_lla(1), init_lla(2));
        nav_initialized_with_fake_origin = true;
        nav_has_real_gnss_anchor = false;
      }
      is_origin_lla_set = true;

      Serial8.println("[Nav] System Active (Dead Reckoning Yaw Mode)!");
    }
  }

  else
  {
    // --- 运行阶段 ---

    // [A] 陀螺仪输入准备
    // EKF底层会在初始化和传播中显式处理地球自转/导航系转动；静止时不能再把陀螺强行改成bias，
    // 否则会把真实物理角速度也抹掉，长时间无GNSS静置会重新引入慢姿态漂移。
#if BFS_NAVIGATION_VIBRATION_ADAPTIVE
    // 仅显式打开时改变 EKF 噪声；默认保持 0.25/0.0015。
    // GNSS 失效时不能把加速度 Q 降到保守值以下。
    // 安全策略：振动自适应只允许把 Q 降到固定值以下；
    // 延时/失锁/恢复/低精度时一律回到保守 0.25。
    float vib_q = std::clamp(s_vib_estimator.last().accel_std_suggest, 0.15f, 0.25f);
    if (!gnss_instant_valid_for_nav) {
      s_vib_gnss_bad_until_ms = millis() + 10000U;
    }
    if (static_cast<int32_t>(millis() - s_vib_gnss_bad_until_ms) < 0 ||
        gnss_measurement_age_s > 0.05f ||
        gnss_status.last_obs_h_acc_m > 2.0f ||
        gnss_status.last_obs_h_acc_m < 0.0f) {
      vib_q = 0.25f;
    }
    nav_ekf.accel_std_mps2(vib_q);
    // 陀螺侧沿用与加计同构的保守夹持：实测弹道/前飞上 `gyro_rms_dps` 主要由
    // 确定性机动贡献（0.5 Hz 高通还吃在软件低通之后），过去每拍无条件写入
    // suggest 会把 gyro Q 长期抬到标称 0.0015 的数倍。
#ifdef FW_SIL_REAL_NAV
    const float gyro_cap = (g_sil_gyro_q_cap_radps > 0.0f)
                               ? g_sil_gyro_q_cap_radps
                               : BFS_NAVIGATION_VIBRATION_GYRO_STD_MAX;
#else
    const float gyro_cap = BFS_NAVIGATION_VIBRATION_GYRO_STD_MAX;
#endif
    const float vib_gyro =
        InsClampGyroStd(s_vib_estimator.last().gyro_std_suggest, gyro_cap);
    nav_ekf.gyro_std_radps(vib_gyro);
#ifdef FW_SIL_REAL_NAV
    // 审计用：真正写入 EKF 的加计/陀螺 Q 与高通加速度 RMS，用于统计振动自适应
    // Q 的占空比（弹道上曾被证明 100% 卡在保守端）。
    g_sil_nav_debug_vib[0] = vib_q;
    g_sil_nav_debug_vib[1] = s_vib_estimator.last().accel_rms_g;
    g_sil_nav_debug_vib[2] = s_vib_estimator.last().accel_std_suggest;
    g_sil_nav_debug_vib[3] = vib_gyro;
    g_sil_nav_debug_vib[4] = g_ins_hf_vibration.last().rms_g;
#endif
#endif
#ifdef BFS_IMU_SATURATION_Q_INFLATE
    // 削顶期间比力幅值误差上界≈真实比力−量程，必须计入过程噪声而不是量测噪声；
    // 未锁存时不改变上面的振动自适应结果，释放时恢复标称 0.25。
    {
      const bool sat_frame = imu_health_status.saturation_s > 0.0f;
#ifdef FW_SIL_REAL_NAV
      if (g_sil_imu_sat_q_inflate_mps2 > 0.0f) {
        bfs::ImuSaturationQConfig sat_cfg = s_imu_sat_q.config();
        sat_cfg.inflate_accel_std_mps2 = g_sil_imu_sat_q_inflate_mps2;
        if (g_sil_imu_sat_q_enter_s > 0.0f) {
          sat_cfg.enter_s = g_sil_imu_sat_q_enter_s;
        }
        if (g_sil_imu_sat_q_release_s > 0.0f) {
          sat_cfg.release_s = g_sil_imu_sat_q_release_s;
        }
        s_imu_sat_q.set_config(sat_cfg);
      }
#endif
      const bool sat_q_active = s_imu_sat_q.update(sat_frame, dt_s);
      if (sat_q_active) {
        nav_ekf.accel_std_mps2(
            s_imu_sat_q.accelStdMps2(nav_ekf.accel_std_mps2()));
      } else if (s_imu_sat_q_was_active) {
        nav_ekf.accel_std_mps2(0.25f);
      }
      s_imu_sat_q_was_active = sat_q_active;
    }
#endif
    const bool bias_jump_hold =
        static_cast<int32_t>(millis() - s_bias_jump_hold_until_ms) < 0;
    // GNSS 失锁 >2 s 时冻结加计零偏更新：无外部速度/位置基准，
    // 继续让零偏跟踪会把姿态/振动误差吸收进零偏。
    // ★ 2026-12-05 修正判据变量（原实现这道防线实际不存在）：
    //   原先用 gnss_measurement_age_s，而它在函数开头被初始化为
    //   BFS_NAVIGATION_GNSS_DELAY_S(0.015)，只有本拍真拿到 epoch 才被更新成
    //   真实年龄。也就是说越接近失锁、该值越恒等于 0.015，`> 2.0` 永远不成立，
    //   gnss_bias_freeze 恒 false —— 注释描述的"失锁冻结"从未生效过。
    //   改用 g_gnss_outage_age_s：它由 aid_tracker 的 Gnss 源 age 维护（本文件
    //   末段），失锁时持续增长、从未定位过为 1e5，正是本判据要的量。该量在
    //   本拍稍后才更新，此处取到的是上一拍值，@200 Hz 即 5 ms 滞后，可忽略。
    const bool gnss_bias_freeze =
        !gnss_instant_valid_for_nav && g_gnss_outage_age_s > 2.0f;
    // 2026-10-23 组合故障 A/B 发现：把“非激励”加计零偏 Q 压到 0.001
    // 会在阶跃+温漂场景产生 30 km 级位置发散；撤销该宽门控。
    // 只在跳变保持/失锁冻结时使用 0.0001，其余恢复正常 0.010。
    nav_ekf.accel_markov_bias_std_mps2(
        (bias_jump_hold || gnss_bias_freeze) ? 0.0001f : 0.010f);

    Eigen::Vector3f ekf_gyro_input = imu_gyro_radps;

#if BFS_NAVIGATION_IMU_HEALTH
    // ── IMU 卡死健康监测 ────────────────────────────────────────────────
    // 0.2s 滑动窗口（40 拍 @200Hz）内陀螺/加计方差≈0 → 判卡死。
    // 阈值与宿主仿真一致（test_imu_nav_perf IMUPERF_IMU_HEALTH：
    // 陀螺 1e-12、加计 1e-8，0.12s 检出、强振动零误报）。
    // 这里只做告警（打印一次）；隔离/降级动作留给上层策略。
    {
      static float s_hgyro[40][3];
      static float s_haccel[40][3];
      static uint16_t s_hidx = 0;
      static uint16_t s_hcnt = 0;
      static bool s_hgyro_frozen = false;
      static bool s_haccel_frozen = false;
      s_hgyro[s_hidx][0] = ekf_gyro_input.x();
      s_hgyro[s_hidx][1] = ekf_gyro_input.y();
      s_hgyro[s_hidx][2] = ekf_gyro_input.z();
      s_haccel[s_hidx][0] = imu_accel_mps2.x();
      s_haccel[s_hidx][1] = imu_accel_mps2.y();
      s_haccel[s_hidx][2] = imu_accel_mps2.z();
      s_hidx = static_cast<uint16_t>((s_hidx + 1U) % 40U);
      if (s_hcnt < 40U)
      {
        ++s_hcnt;
      }
      if (s_hcnt >= 40U)
      {
        float gm[3] = {0.0f, 0.0f, 0.0f};
        float am[3] = {0.0f, 0.0f, 0.0f};
        for (uint16_t i = 0U; i < 40U; ++i)
        {
          for (int a = 0; a < 3; ++a)
          {
            gm[a] += s_hgyro[i][a];
            am[a] += s_haccel[i][a];
          }
        }
        for (int a = 0; a < 3; ++a)
        {
          gm[a] /= 40.0f;
          am[a] /= 40.0f;
        }
        float gvar = 0.0f;
        float avar = 0.0f;
        for (uint16_t i = 0U; i < 40U; ++i)
        {
          for (int a = 0; a < 3; ++a)
          {
            const float dg = s_hgyro[i][a] - gm[a];
            const float da = s_haccel[i][a] - am[a];
            gvar += dg * dg;
            avar += da * da;
          }
        }
        gvar /= 40.0f;
        avar /= 40.0f;
        if (!s_hgyro_frozen && gvar < 1.0e-12f)
        {
          s_hgyro_frozen = true;
          Serial8.println(F("[Nav] IMU fault: gyro frozen (0.2s variance ~0)"));
        }
        if (!s_haccel_frozen && avar < 1.0e-8f)
        {
          s_haccel_frozen = true;
          Serial8.println(F("[Nav] IMU fault: accel frozen (0.2s variance ~0)"));
        }
      }
    }
#endif


    // [B] 时间更新 (预测) - 始终执行
    // 这一步负责 EKF 内部短时惯导外推；无 GNSS 时还会用 AHRS 姿态量测约束漂移。
    // ── 双子样时间更新（速度增量在 EKF 内做旋转/划摇补偿）──────────────
    // 公式：V^n_m = V^n_{m−1} + C^n_b(m−1)·ΔV_sf,m + ΔV_g/cor,m
    //       ΔV_sf,m = ΔV_m + ΔV_rot,m + ΔV_scull,m
    //       ΔV_rot,m = ½Δθ_m×ΔV_m；ΔV_scull,m = (2/3)(Δθ₁×Δv₂ + Δv₁×Δθ₂)
    // 符号：Δθ 角增量 [rad]、Δv 速度增量 [m/s]、C^n_b 机体系→导航系、下标 1/2 为
    //       导航周期内的前后两个子样（本函数按时间中点拆分样本）
    // 来源：@ref REF-120 §9.6 (9.6.9)(9.6.17)(9.6.19) p.298–299、
    //       (9.6.25) p.301；姿态阵取区间起始时刻，旋转项正是把它补到区间中点
    // 实现：`TimeUpdateTwoSample()`（EKF 内），本段只负责把 IMU 缓冲拆成两子样
    // 等价变换：秦书 ENU/RFU ↔ 本项目 NED/FRD，矢量方程整体协变，分量次序见
    //       @ref MOD-002 §2；旋转效应只允许计一次（2026-10 P0-0 修复）
    // 数值证据：test_host/test_ekf_15state.cpp T7（速度增量残差 1.25e-4）
    // ────────────────────────────────────────────────────────────────
    const uint32_t _tu_start_us = micros();
    if (use_two_sample_imu)
    {
      nav_ekf.TimeUpdateTwoSample(delta_theta_1_rad,
                                  delta_theta_2_rad,
                                  delta_v_1_mps,
                                  delta_v_2_mps,
                                  nav_update_dt_s);
    }
    else
    {
      nav_ekf.TimeUpdate(imu_accel_mps2, ekf_gyro_input, nav_update_dt_s);
    }
    {
      const uint32_t _tu_us = micros() - _tu_start_us;
      if (_tu_us > g_nav_prof_tu_max_us) { g_nav_prof_tu_max_us = _tu_us; }
      nav_stage(0, micros() - t_nav_stage);
      t_nav_stage = micros();
    }
#ifdef BFS_NAV_PROFILE
    {
      const uint32_t now_stage_us = micros();
      recordNavProfileStage(6U, now_stage_us - _nav_profile_stage_start);
      _nav_profile_stage_start = now_stage_us;
    }
#endif

    // [B2] 姿态量测更新 - 统一的静止辅助 + 条件性 AHRS 辅助
    //
    // 设计思路：
    //   有 GNSS 时：EKF 通过 GNSS 位置/速度更新 + 零偏估计，姿态估计已经足够好
    //              静止时只需要重力方向辅助 + ZUPT 约束，不需要 AHRS 辅助
    //   无 GNSS 时：纯惯导会漂移，需要额外的姿态约束
    //              静止时用重力方向辅助 + ZUPT，运动时用 AHRS 姿态量测
    const float accel_norm = imu_accel_mps2.norm();
    //
    // 重力取 EKF 的 WGS-84 当地值（随经纬高），不用固定 9.79：静止判据是
    // “比力模长 ≈ 当地重力”，口径不一致会把正常帧判成异常。
    const float accel_norm_error =
        fabsf(accel_norm - static_cast<float>(nav_ekf.gravity_mps2()));
    const bool accel_gravity_trusted = (accel_norm_error < 2.0f);
    // ★ 2026-08-13 升级修复：原 1.2 rad/s(≈69°/s) 门限近乎恒真——剧烈机动时
    //   Madgwick roll/pitch 本身不准，作为 EKF 姿态量测等于周期灌入低质量姿态。
    //   收紧到 0.5 rad/s(≈28°/s)，与双矢量航向 20°/s 门限一致量级，仅在平缓
    //   运动下用 AHRS 约束姿态漂移。
    const bool angular_rate_quiet = (imu_gyro_radps.norm() < 0.5f); // ≈28 deg/s

      // ── 独立于加速度计的“运动加速度可忽略”判据（2026-11-01 原理修正）──
      // 加速度计输出是比力 f^b = a^b − g^b：未知 a 时姿态从 f 不可观（对任意
      // 候选姿态都存在一个 a 使观测完全一致）。只有把 a 锚定在外部参考上，
      // 比力方向才携带重力信息。这里要求“外部速度参考新鲜（GNSS 或光流）且
      // 1 s 窗口内速度变化 < 0.5 m/s²”；没有外部参考（失联且无光流）时无法
      // 证明 a≈0，本段不做任何比力方向修正，姿态交给陀螺并让协方差增长。
      bool motion_accel_trusted = false;
      {
        // 必须用“fix 有效 + 数据新鲜”的即时判据：只有数据新鲜但 fix 失效时，
        // 速度并没有被外界锚定，不能用来证明 a≈0。
        const bool ext_vel_fresh =
            gnss_instant_valid_for_nav ||
            (flow_data.is_flow_valid &&
             (millis() - flow_data.last_update_ms) <= kFlowDataStaleTimeoutMs);
        static Eigen::Vector3f s_ext_vel_ref = Eigen::Vector3f::Zero();
        static uint32_t s_ext_vel_ms = 0;
        static bool s_ext_vel_valid = false;
        const uint32_t now_ms = millis();
        if (!ext_vel_fresh)
        {
          s_ext_vel_valid = false;
        }
        else if (!s_ext_vel_valid)
        {
          s_ext_vel_ref = nav_ekf.ned_vel_mps();
          s_ext_vel_ms = now_ms;
          s_ext_vel_valid = true;
        }
        else if ((now_ms - s_ext_vel_ms) >= 1000U)
        {
          const float span_s = static_cast<float>(now_ms - s_ext_vel_ms) * 1.0e-3f;
          const Eigen::Vector3f a_ext =
              (nav_ekf.ned_vel_mps() - s_ext_vel_ref) / span_s;
          motion_accel_trusted = (a_ext.norm() < 0.5f) && angular_rate_quiet;
          s_ext_vel_ref = nav_ekf.ned_vel_mps();
          s_ext_vel_ms = now_ms;
        }
      }

    // ========================================================================
    // 静止辅助：分频调度 + 置信度自适应（ins_static_aid_profile.h）
    // 参考 esp32-ins-gnss-fusion: ZUPT 每 2 帧(100Hz), Gravity 每 4 帧(50Hz),
    // 独立 divider + 错开 phase, 同帧优先 ZUPT。
    // ========================================================================
    if (is_static_confirmed) {
      static uint32_t static_aid_frame_counter = 0;
      ++static_aid_frame_counter;

      // 静止重力均值累加器: 累加静止期间的加速度, 用于 Gravity 辅助而非单帧值,
      // 参考 esp32-ins-gnss-fusion Icm45686StaticGravityAccumulator.
      static Eigen::Vector3f static_gravity_acc = Eigen::Vector3f::Zero();
      static uint32_t static_gravity_count = 0;
      static uint32_t static_gravity_last_frame = 0;
      // 如果刚进入静止 (confirmed_static_frames 回绕), 或非连续静止帧, 则重置累加器
      const uint32_t frame_seq = static_det.confirmed_static_frames;
      if (frame_seq < static_gravity_last_frame || frame_seq == 1U)
      {
        static_gravity_acc = Eigen::Vector3f::Zero();
        static_gravity_count = 0;
      }
      static_gravity_last_frame = frame_seq;
      static_gravity_acc += imu_accel_mps2;
      static_gravity_count++;

      auto profile = Icm45686SelectStaticAidProfile(
          static_confidence, static_det.confirmed_static_frames,
          nav_ekf.covariance_is_healthy());
      Icm45686ApplyZuptExtRefNoiseFloor(profile, s_zupt_ext_ref_guard);

      // 三层自适应降频: 静止越久、收敛越充分, 辅助量测频率越低以节约 CPU。
      // 参考 esp32-ins-gnss-fusion: 长静止下 ZUPT 可降到 10-25Hz 无损零偏收敛。
      const bool relaxed  = (static_confidence > 0.85f && static_det.confirmed_static_frames > 1000U);
      const bool deep_rlx = (static_confidence > 0.90f && static_det.confirmed_static_frames > 4000U);
      uint32_t zupt_div, gravity_div, gyro_div;
      if (deep_rlx) {
        zupt_div = 16U; gravity_div = 32U; gyro_div = 32U;   // 12.5 / 6.25 / 6.25 Hz
      } else if (relaxed) {
        zupt_div = 8U;  gravity_div = 16U; gyro_div = 16U;   // 25 / 12.5 / 12.5 Hz
      } else {
        zupt_div = 4U;  gravity_div = 8U;  gyro_div = 8U;    // 50 / 25 / 25 Hz (过渡期)
      }

      const bool zupt_due_raw = (static_aid_frame_counter % zupt_div) == 0U;
      const bool gravity_due = (static_aid_frame_counter % gravity_div) == 1U;
      const bool static_gyro_due = (static_aid_frame_counter % gyro_div) == 3U;
      // 静止陀螺修正是高信任量测（1e-4 rad/s），必须同时满足：
      // 速度残差小、重力模长可信、角速率低、静止已持续足够久。
      // 仅靠 is_static_confirmed 不够：低速漂移/地面滑行/外力推动可能误判。
      const bool static_gyro_consistent =
          (nav_ekf.ned_vel_mps().norm() < 0.30f) &&
          (accel_norm_error < 0.50f) &&
          (imu_gyro_radps.norm() < 0.15f) &&
          (static_det.confirmed_static_frames >= 200U);

      if (static_gyro_consistent) { g_nav_static_flag |= 4U; }
      bool stationary_preflight = false;
#if defined(BFS_COAXIAL_VTVL) && defined(FCS_IMU_MODEL_ICM45686)
      if (s_zupt_ext_ref_guard.disable_zupt && zupt_due_raw) {
        stationary_preflight = preflight_static.eligible(
            nav_initialized_with_fake_origin && !nav_has_real_gnss_anchor,
            g_imu_static_calibrated && nav_system_initialized && !imu_coast_active,
            !g_baro_health_suspect && baroFusionObservationFresh() && baro_ekf_fused,
            throttlePercent, static_det.confirmed_static_frames,
            static_det.exit_candidate_frames, static_gyro_consistent);
      }
#endif
      const bool zupt_due = zupt_due_raw && Icm45686ZuptExternalRefAllowsFusion(
          s_zupt_ext_ref_guard, nav_ekf.ned_vel_mps().norm(), stationary_preflight);
      const Icm45686StaticAidAction static_aid_action =
          Icm45686SelectStaticAidAction(
              zupt_due, gravity_due, static_gyro_due,
              profile.prefer_gravity_first);

      // ── 零速修正（ZUPT）：静止时把速度真值 0 作为三轴速度量测 ──────────
      // 公式：z = 0 − v̂，S = H P Hᵀ + R，K = P Hᵀ S⁻¹，x ← x + K·z
      // 符号：v̂ 为 EKF 当前 NED 速度估计 [m/s]；R 由静止档位给出（水平/垂直分设）
      // 来源：@ref REF-121 §8.2.3 p.291（间接法阻尼须用外来信息，ZUPT 的“0”来自
      //       静止假设而非滤波器自身）；静基座观测条件 @ref REF-120 §9.9.3 p.336
      // 实现：`MeasurementUpdateVelocityDetailed()`（EKF 内做 NIS 门控/子集更新）
      // 等价变换：无；三轴速度的观测矩阵 H=[0₃ I₃ 0₃…]
      // 边界：残差 >1.5 m/s 跳过（已非“刚停稳残速”）；无外部参照时噪声封底
      //       0.30 m/s、30 s 后停用（见 ins_static_aid_profile.h）
      // 证据：ZUPT NIS 门限 1000→χ²(3)≈16.3 修正（AGENTS.md EKF 踩坑记录）
      // ────────────────────────────────────────────────────────────────
      if (static_aid_action == Icm45686StaticAidAction::Zupt) {
        const float zupt_residual_mps = nav_ekf.ned_vel_mps().norm();
        const auto zupt_noise = Icm45686AdaptZuptNoiseForResidual(
            profile, zupt_residual_mps);
        if (zupt_noise.allow_fusion) {
          const bfs::MeasurementUpdateResult result =
              nav_ekf.MeasurementUpdateVelocityDetailed(
                  Eigen::Vector3f::Zero(),
                  zupt_noise.vel_ne_std_mps,
                  zupt_noise.vel_d_std_mps);
          aid_tracker.RecordAttempt(bfs::AidSource::StaticZupt, result);
#ifdef BFS_NAV_PROFILE
          recordNavProfileZupt(result.fused,
                               false /*skipped*/,
                               zupt_residual_mps,
                               zupt_noise.noise_scale);
#endif
        } else {
          aid_tracker.MarkAvailable(bfs::AidSource::StaticZupt, false);
#ifdef BFS_NAV_PROFILE
          recordNavProfileZupt(false /*fused*/,
                               true /*skipped*/,
                               zupt_residual_mps,
                               zupt_noise.noise_scale);
#endif
        }
      } else if (static_aid_action == Icm45686StaticAidAction::Gravity) {
        // 使用静止加速度均值 (降噪), 而非单帧 imu_accel_mps2
        const Eigen::Vector3f gravity_mean =
            (static_gravity_count > 0)
                ? (static_gravity_acc / static_cast<float>(static_gravity_count))
                : imu_accel_mps2;
        static_gravity_acc = Eigen::Vector3f::Zero();
        static_gravity_count = 0;
        const bfs::MeasurementUpdateResult result =
            nav_ekf.MeasurementUpdateGravityDetailed(gravity_mean, profile.gravity_noise_rad);
        aid_tracker.RecordAttempt(bfs::AidSource::Gravity, result);
      } else if (static_aid_action == Icm45686StaticAidAction::StaticGyro &&
                 throttlePercent < 3.0f && static_gyro_consistent &&
                 !bias_jump_hold) {
        // 静止陀螺观测仅修正零偏，重力无法约束绕地垂线的旋转。
        // ★2026-10 守卫: 油门 >3% 说明电机已出力/已离地，即使 IMU 判“静止”
        // 也不能把机体缓慢漂移当成零角速率去估零偏；否则会污染 bg 并反过来
        // 让姿态估计漂移（hifi 闭环复现：static gyro 在不该融合时把 bg 拉偏）。
        // 参考 esp32-ins-gnss-fusion applyStaticGyroUpdate.
        // 上锁静止按 NED 的 D 方向强约束，N/E 弱约束。解锁后沿用原机体系权重。
        static constexpr float kStaticGyroZNoiseRadps = 0.0005f;
        static constexpr float kStaticGyroXYNoiseRadps = 1.0f;
        const Eigen::Vector3f static_gyro_noise(
            kStaticGyroXYNoiseRadps, kStaticGyroXYNoiseRadps,
            kStaticGyroZNoiseRadps);
        const bfs::MeasurementUpdateResult result =
            nav_ekf.MeasurementUpdateStaticGyroDetailed(
                imu_gyro_radps, static_gyro_noise, !g_is_unlocked);
        aid_tracker.RecordAttempt(bfs::AidSource::StaticGyro, result);
        g_nav_sg_attempt++; if (result.fused) { g_nav_sg_fused++; }
      }
    }

    // 退出静止后重力累加器在下一次进入静止时由 static_gravity_acc=0,count=0 自然重置
    // ========================================================================
    // 无 GNSS + 运动时：姿态辅助（模式可切，默认重力方向直连）
    //   g_att_aid_mode = 0：仅 AHRS 姿态量测（2026-10 旧行为，A/B 基线）
    //   g_att_aid_mode = 1：仅重力方向直连（默认）——EKF 直接用归一化比力方向，
    //                        不经 Madgwick，避免同一陀螺既进 EKF 又进 AHRS 的
    //                        信息重复计数（新息不白、NIS 统计不成立）
    //   g_att_aid_mode = 2：重力优先，被门控/NIS 拒绝时回退 AHRS 姿态量测
    //   g_att_aid_mode = 3：重力方向直连 + 控制层加速度指令扣比力污染 + 比力 EMA
    //                        （2026-11-01；指令不可用时退化为 EMA+方向门）
    // 高动态构型可通过 BFS_DISABLE_AHRS_ATTITUDE_AID 整体关闭（见文件头）。
    // ========================================================================
#if BFS_AHRS_ATTITUDE_AID
    else if (
#if BFS_AHRS_GNSS_FRESH_GATE
             // 辅助是“无 GNSS”兜底，不是帧间填补：GNSS 10 Hz、导航 200 Hz 时
             // gnss_instant_valid 只在出队帧为真，用它作条件会让辅助在 90%
             // 的帧里持续工作（导弹 SIL 2026-10-27 实测 2022 次尝试/171 次融合）。
             !gnss_data_fresh_for_nav
#else
             !gnss_instant_valid_for_nav
#endif
             && accel_gravity_trusted && angular_rate_quiet
            ) {
      Eigen::Vector3f gravity_aid_sf_body = imu_accel_mps2;  // 前馈后的比力
      // mode 3 的指令加速度残差噪声（|a_cmd| 的 25%，单位 m/s²）。
      float gravity_aid_noise_base_mps2 = 0.25f;
      float gravity_aid_vib_scale = 1.0f;  // mode 3 振动段的比力低通衰减
      bool tilt_aided = false;
      // mode 4：mode 3 + 强振动段（RMS>0.5 g）改回 AHRS 姿态量测。
      // 依据 2026-11-01 MC：1 g 振动条线 AHRS 2.40°/0% 失败，重力直连 2.85°/14%。
      const float vib_g_now = s_vib_estimator.last().accel_rms_g;
      const bool mode3_like = (g_att_aid_mode == 3U || g_att_aid_mode == 4U);
      const bool vib_prefers_ahrs = (g_att_aid_mode == 4U && vib_g_now > 0.5f);
      // mode 5：无外部参考时先纯陀螺（无偏但无界），倾斜 1σ 超过门限后启用
      // AHRS 有界兜底（有偏但有界）——满足“无 GNSS 不发散、且不差于 AHRS”。
      // 限频脉冲：每 500 ms 最多一次 AHRS 收口；用 σ 作为“滤波器自身不确定度”
      // 的判据（2026-11-02 实测：换成“漂移预算=bias×t”会在长失联段持续打脉冲
      // 把 AHRS 偏置累积进来，out30 1.19°→5.01°、风 1.23°→2.56°，已回退）。
      static uint32_t s_tilt_fb_last_ms = 0;
      const uint32_t tilt_fb_now_ms = millis();
      const bool tilt_sigma_high =
          (g_att_aid_mode == 5U) &&
          (nav_ekf.tilt_sigma_rad() > BFS_ATT_AID_TILT_FALLBACK_RAD);
      // 磁航向也失效时不要兜底：AHRS 的倾斜同样来自被污染的比力，且没有
      // 航向参考时脉冲只会累积偏置（SIL：GNSS+磁同时失效 1.19°→4.01°）。
      const bool fallback_heading_ref_ok =
          aid_tracker.status(bfs::AidSource::Mag).age_s < 5.0f;
      const bool tilt_sigma_fallback =
          tilt_sigma_high && fallback_heading_ref_ok &&
          (s_tilt_fb_last_ms == 0U ||
           (tilt_fb_now_ms - s_tilt_fb_last_ms) >= 500U);
      g_nav_tilt_fb_active = tilt_sigma_high && fallback_heading_ref_ok;
      if (g_att_aid_mode != 0U && !vib_prefers_ahrs && motion_accel_trusted)
      {
        // 运动段方向门恒定启用（不像 AHRS 门那样只在 VTOL 包线外启用）：
        // 比力模长≈g 不代表比力方向=重力，无坡度转弯/持续推力时升力沿
        // 机体系 z，裸喂会把机体拉平。门限 15° 见 ins_gravity_aid_noise.h。
        // 依据：2026-10-27 导弹 SIL 加方向门后姿态 RMSE 9.80°→0.65–0.91°。
        // 2026-11-02：加速度前馈——运动时比力 = 重力 + 加速度，直接把比力当
        // 重力方向会让姿态跟随加速度（ABI 自检：2 m/s² → pitch 漂 15°）。
        if (mode3_like)
        {
          // mode 3：用控制层的加速度指令（独立于 IMU 的反馈量）扣比力污染；
          // 仅当振动 RMS > 0.25 g 时才对比力做 τ≈30 ms 一阶低通（σ 衰减约
          // 0.285），静止/低振动的自由飞行段保持原始比力，避免低通滞后把
          // 倾角信息抹掉（2026-11-01 MC：常开 60 ms 低通使无位置环条线
          // 1.59°→2.67°）。
          // 不用“EKF 速度差分”：速度由同一 IMU 积分，自参照会把真实倾角
          // 信息一起扣掉（同批 MC：无位置环 1.59°→4.26°）。
          static Eigen::Vector3f s_sf_lpf = imu_accel_mps2;
          const float vib_g = vib_g_now;
          const bool smooth_sf = (vib_g > 0.25f);
          if (smooth_sf)
          {
            constexpr float kSfLpfAlpha = 0.15f;  // τ≈30 ms @200 Hz
            s_sf_lpf += kSfLpfAlpha * (imu_accel_mps2 - s_sf_lpf);
          }
          else
          {
            s_sf_lpf = imu_accel_mps2;  // 同步状态，避免再进入振动段时阶跃
          }
          Eigen::Vector3f a_cmd_body = Eigen::Vector3f::Zero();
          if (g_nav_cmd_accel_valid)
          {
            const Eigen::Vector3f a_cmd_ned(g_nav_cmd_accel_n_mps2,
                                            g_nav_cmd_accel_e_mps2,
                                            -g_nav_cmd_accel_up_mps2);
            a_cmd_body = bfs::quat2dcm(nav_ekf.quat()) * a_cmd_ned;
            // 指令跟踪残差按 25% 计入观测噪声；指令不可用（手动/速率）时
            // 退化为纯比力 + 方向门。
            gravity_aid_noise_base_mps2 += 0.25f * a_cmd_ned.norm();
          }
          gravity_aid_sf_body = s_sf_lpf - a_cmd_body;
          gravity_aid_vib_scale = smooth_sf ? 0.3f : 1.0f;
        }
        else
        {
#if BFS_GRAVITY_AID_VEL_FF
          // mode 1/2（2026-11-02 提交）：EKF 速度差分估 NED 加速度，转到机体系
          // 后从比力中扣除；速度差分低通 0.1 s 抑制噪声。
          static Eigen::Vector3f s_prev_vel = Eigen::Vector3f::Zero();
          static bool s_prev_vel_valid = false;
          static Eigen::Vector3f s_acc_est_body = Eigen::Vector3f::Zero();
          const Eigen::Vector3f vel_now = nav_ekf.ned_vel_mps();
          if (s_prev_vel_valid && dt_s > 1e-5f)
          {
            const Eigen::Vector3f a_ned = (vel_now - s_prev_vel) / dt_s;
            const Eigen::Vector3f a_body =
                bfs::quat2dcm(nav_ekf.quat()) * a_ned;
            s_acc_est_body = 0.9f * s_acc_est_body + 0.1f * a_body;
          }
          s_prev_vel = vel_now;
          s_prev_vel_valid = true;
          gravity_aid_sf_body = imu_accel_mps2 - s_acc_est_body;
#else
          // 默认关闭速度差分前馈：速度由同一 IMU 积分，自参照会连同真实倾角
          // 信息一起扣掉（见 BFS_GRAVITY_AID_VEL_FF 注释与 2026-11-01 MC）。
          gravity_aid_sf_body = imu_accel_mps2;
#endif
        }
        const Eigen::Vector3f expected_sf_dir_body =
            bfs::quat2dcm(nav_ekf.quat()) * (-Eigen::Vector3f::UnitZ());
        if (InsAhrsGravityDirectionAllowed(expected_sf_dir_body,
                                           gravity_aid_sf_body,
                                           BFS_MOTION_GRAVITY_GATE_RAD))
        {
          // 噪声由比力模长反解的线加速度 + 振动 RMS + 指令残差自适应给出；
          // 重力取 EKF 的当地重力（ekf_gravity_mps2），不硬编码 9.8。
          // mode 3 若开启比力低通，振动 RMS 按 √(α/(2−α))≈0.285 折减
          // （取 0.3）后再计入噪声，否则振动下会被噪声模型整帧否决。
          const float vib_for_noise =
              gravity_aid_vib_scale * s_vib_estimator.last().accel_rms_g;
          const float grav_noise_rad =
              InsGravityAidNoiseRad(gravity_aid_sf_body.norm(),
                                    vib_for_noise,
                                    ekf_gravity_mps2,
                                    gravity_aid_noise_base_mps2);
          const bfs::MeasurementUpdateResult grav_result =
              nav_ekf.MeasurementUpdateGravityDetailed(gravity_aid_sf_body,
                                                       grav_noise_rad);
          aid_tracker.RecordAttempt(bfs::AidSource::Gravity, grav_result);
          tilt_aided = grav_result.fused;
        }
      }
      if (!tilt_aided &&
          (g_att_aid_mode == 0U || g_att_aid_mode == 2U || vib_prefers_ahrs ||
           tilt_sigma_fallback))
      {
        // AHRS 兜底 / 旧行为：Madgwick 的 roll/pitch 来自“陀螺积分 + 加速度
        // 重力修正”，作为 EKF 姿态量测可在运动中约束姿态漂移。
        const bool ahrs_gate_ok =
#ifdef BFS_AHRS_GRAVITY_DIR_GATE
            // 比力方向一致性检查（包线内不启用，保留原 AHRS 行为）
            ahrsGravityDirectionAllowed(nav_ekf.quat(), imu_accel_mps2,
                                        nav_ekf.roll_rad(), nav_ekf.pitch_rad());
#else
            true;
#endif
        const bool ahrs_outage_ok =
#ifdef BFS_AHRS_ATT_GNSS_OUTAGE_GATE
            ahrsAttitudeAidAllowed(nav_ekf.roll_rad());
#else
            true;
#endif
        if (ahrs_gate_ok && ahrs_outage_ok)
        {
          Eigen::Vector3f ahrs_ypr_rad;
          ahrs_ypr_rad << backup_ahrs_yaw, backup_ahrs_pitch, backup_ahrs_roll;

          // 动态噪声：加速度误差越大，对 AHRS 的信任越低
          const float roll_pitch_noise_rad = linearInterpolate(
              accel_norm_error, 0.3f, 2.0f, 0.04f, 0.30f);
          // yaw 噪声设为极大值 (≈π), 等效告诉 EKF "忽略 AHRS 的 yaw 量测,
          // 只使用 roll/pitch"。Madgwick 无磁力计时 yaw 纯陀螺积分会漂移,
          // 强行喂入 EKF 会反向污染 EKF 零偏估计。
          // 参考 esp32-ins-gnss-fusion: yaw 残差恒设为 0 (nav.yaw_rad() 作为测量),
          // 这里用极高测量噪声达到同样效果。
          const float yaw_noise_rad = 3.14159f;  // π rad, 等效忽略 yaw 量测
          const bfs::MeasurementUpdateResult result =
              nav_ekf.MeasurementUpdateAttitudeDetailed(ahrs_ypr_rad,
                                                        roll_pitch_noise_rad,
                                                        yaw_noise_rad);
          aid_tracker.RecordAttempt(bfs::AidSource::Attitude, result);
          if (g_att_aid_mode == 5U)
          {
            s_tilt_fb_last_ms = tilt_fb_now_ms;  // 兜底脉冲时间戳
          }
        }
      }
    }
#endif  // BFS_AHRS_ATTITUDE_AID
    // 有 GNSS + 运动时：不需要 AHRS 辅助
    // EKF 通过 GNSS 位置/速度更新 + 零偏估计，姿态估计已经足够好
#ifdef BFS_NAV_PROFILE
    {
      const uint32_t now_stage_us = micros();
      recordNavProfileStage(7U, now_stage_us - _nav_profile_stage_start);
      _nav_profile_stage_start = now_stage_us;
    }
#endif

    // ── 静止磁重对准（一次性）：零偏收敛后用磁把绝对航向拉正 ────────────
    // 为什么需要：mode>=1 时磁不参与连续融合，初始化那一刻的航向误差（无磁对准，
    //   或初始时磁受扰）会被一直带着；静止且零偏收敛后姿态已不再漂，此时注入一次
    //   纯航向观测量，就能消掉该残差，又不必承担飞行中磁干扰污染姿态的风险。
    // 门控（全部满足才执行）：静止确认累计 ≥10 s、零偏模长 <0.05 dps（已收敛）、
    //   未解锁、油门 <3%、无零偏跳变保持、磁标定有效、模长偏差 <8 uT。
    // 观测值用「静止窗口磁航向均值」而非单帧：实测单帧磁航向 60 s 内自身波动 1.4°，
    //   用 sin/cos 单位向量累加（避免 ±180° 环绕），窗口上限 2000 帧（10 s）后冻结。
    // 一次性语义：每轮 EKF 生命周期只尝试一次（EKF 重新初始化时清零），
    //   避免磁受扰时逐帧反复拉扯航向；修正量本身由 EKF 的残差门（1.0 rad）+ NIS 兜底。
    {
      // 静止窗口磁航向累积器（sin/cos 求和，除以帧数即均值方向）
      static float s_mag_yaw_sin_sum = 0.0f;
      static float s_mag_yaw_cos_sum = 0.0f;
      static uint16_t s_mag_yaw_n = 0;

      float mag_yaw_mean_rad = NAN;
      const bool mag_sample_usable =
          is_static_confirmed && mag_present && mag_fresh && mag_cal_valid && mag_ref_valid &&
          mag_sample.seq != 0U && mag_status.norm_dev_ut < 8.0f;
      if (mag_sample_usable) {
        const Eigen::Vector3f mag_body(mag_sample.x, mag_sample.y, mag_sample.z);
        const Eigen::Vector3f mag_ref(bfs::g_mag_reference.field_ut[0],
                                      bfs::g_mag_reference.field_ut[1],
                                      bfs::g_mag_reference.field_ut[2]);
        // 倾角补偿航向：只用 roll/pitch，不依赖 EKF yaw（否则残差被自身吸收）
        const float yaw_inst_rad = bfs::magTiltCompensatedHeadingRad(
            mag_body, nav_ekf.roll_rad(), nav_ekf.pitch_rad(), mag_ref);
        if (!std::isfinite(yaw_inst_rad)) {
          s_mag_yaw_sin_sum = s_mag_yaw_cos_sum = 0.f;
          s_mag_yaw_n = 0;
        } else if (s_mag_yaw_n < 2000U) {
          s_mag_yaw_sin_sum += sinf(yaw_inst_rad);
          s_mag_yaw_cos_sum += cosf(yaw_inst_rad);
          ++s_mag_yaw_n;
        }
        if (s_mag_yaw_n > 0U) {
          mag_yaw_mean_rad = atan2f(s_mag_yaw_sin_sum, s_mag_yaw_cos_sum);
        }
      } else {
        s_mag_yaw_sin_sum = 0.0f;
        s_mag_yaw_cos_sum = 0.0f;
        s_mag_yaw_n = 0;
      }

      const float gb_norm_dps = nav_ekf.gyro_bias_radps().norm() * 57.2957795f;
      if (!g_nav_mag_realign_done && is_static_confirmed && !g_is_unlocked &&
          throttlePercent < 3.0f && !bias_jump_hold &&
          mag_status.norm_dev_ut < 8.0f && g_nav_static_frames >= 2000U &&
          gb_norm_dps < 0.05f && std::isfinite(mag_yaw_mean_rad) &&
          s_mag_yaw_n >= 200U) {
        const float yaw_before_rad = nav_ekf.yaw_rad();
        const bfs::MeasurementUpdateResult mr =
            nav_ekf.MeasurementUpdateYawDetailed(mag_yaw_mean_rad, 0.0349066f); // 2°
        float dyaw_rad = mag_yaw_mean_rad - yaw_before_rad;
        while (dyaw_rad > 3.14159265f) { dyaw_rad -= 6.28318531f; }
        while (dyaw_rad < -3.14159265f) { dyaw_rad += 6.28318531f; }
        g_nav_mag_realign_deg = dyaw_rad * 57.2957795f;
        g_nav_mag_realign_state = mr.fused ? 1U : 2U;
        g_nav_mag_realign_done = true; // 成败都只做一次，避免逐帧重试
      }
    }

    // [B3] 磁矢量量测（20 Hz）：真实磁传感器路径，门控通过才进 EKF。
    // 不改变位置/速度；只约束绝对航向。磁默认不存在时 MarkUnavailable，
    // 缺失磁样本不会被视为真实方向。
    {
      const uint32_t mag_now_us = micros();
      const bool mag_rate_due =
          static_cast<uint32_t>(mag_now_us - s_mag_last_attempt_us) >= 100000U;
      if (g_heading_aid_mode == 0U && mag_present && mag_sample.seq != 0U &&
          mag_rate_due)
      {
        bool gnss_course_valid = false;
        float gnss_course_rad = 0.0f;
        float speed_mps = 0.0f;
        if (gnss_instant_valid_for_nav && has_gnss_epoch)
        {
          speed_mps = std::hypot(gnss_epoch.north_vel_mps,
                                 gnss_epoch.east_vel_mps);
          if (std::isfinite(speed_mps) && speed_mps > 1.0f)
          {
            gnss_course_rad =
                std::atan2(gnss_epoch.east_vel_mps, gnss_epoch.north_vel_mps);
            gnss_course_valid = std::isfinite(gnss_course_rad);
          }
        }
        const Eigen::Vector3f mag_body(mag_sample.x, mag_sample.y,
                                       mag_sample.z);
        bfs::MagGateInput gate_input;
        gate_input.mag_body_ut = mag_body;
        gate_input.sample_timestamp_us = mag_sample.timestamp_us;
        gate_input.now_us = mag_now_us;
        gate_input.sample_seq = mag_sample.seq;
        gate_input.last_consumed_seq = s_mag_last_consumed_seq;
        gate_input.cal_valid = mag_cal_valid;
        // 模长偏差门参考优先用标定拟合场强（见 mag_measurement_gate.h note）
        gate_input.cal_scale_ut = mag_cal_scale_ut;
        gate_input.ref = &bfs::g_mag_reference;
        gate_input.c_n_b = bfs::quat2dcm(nav_ekf.quat());
        gate_input.gnss_course_valid = gnss_course_valid;
        gate_input.gnss_course_rad = gnss_course_rad;
        gate_input.estimated_yaw_rad = nav_ekf.yaw_rad();
        gate_input.speed_mps = speed_mps;
        gate_input.tilt_sigma_rad = nav_ekf.tilt_sigma_rad();
        gate_input.throttle_pct = throttlePercent;
        const bfs::MagGateResult gate = s_mag_gate.Evaluate(gate_input);
        s_mag_last_attempt_us = mag_now_us;
        mag_status.norm_ut = gate.norm_ut;
        mag_status.norm_dev_ut = gate.norm_dev_ut;
        mag_status.dip_deg = bfs::magref::radToDeg(gate.dip_rad);
        mag_status.dip_dev_deg = bfs::magref::radToDeg(gate.dip_dev_rad);
        mag_status.heading_error_deg =
            bfs::magref::radToDeg(gate.heading_error_rad);
        mag_status.track_dev_deg =
            bfs::magref::radToDeg(gate.track_dev_rad);
        if (!gate.pass)
        {
          mag_status.last_gate_reason = static_cast<uint8_t>(gate.reason);
          ++mag_status.gate_rejected;
          // 逐条门计数：直接回答「哪一条在拒」。reason 落在 0..14 归本桶，
          // 越界或 Count 值归 unknown 桶（配合 reason=none 场景定位漏设路径）。
          {
            const uint8_t rej_idx = static_cast<uint8_t>(gate.reason);
            ++mag_status.reject_hist[
                (rej_idx < MagRuntimeStatus::kRejectHistUnknown)
                    ? rej_idx
                    : MagRuntimeStatus::kRejectHistUnknown];
          }
          aid_tracker.MarkAvailable(bfs::AidSource::Mag, false);
        }
        else
        {
          // 三轴磁矢量只观测 2 个姿态自由度（绕磁场方向的滚转不可观）；
          // 仅当加速度方向仍可信时先做重力方向辅助，形成“重力+磁”双矢量
          // 姿态观测，避免磁更新沿不可观方向把 roll/pitch 慢慢拉走。
          // 大水平加速度/大角速率时跳过，防止把线加速度误当重力方向。
          if (!is_static_confirmed)
          {
            const Eigen::Vector3f gravity_dir_body =
                bfs::quat2dcm(nav_ekf.quat()) *
                (-Eigen::Vector3f::UnitZ());
            const float accel_norm_safe =
                std::fmax(imu_accel_mps2.norm(), 1.0e-3f);
            const float dot = std::fmax(
                -1.0f, std::fmin(1.0f, imu_accel_mps2.dot(gravity_dir_body) /
                                          accel_norm_safe));
            const float gravity_dir_error_rad = std::acos(dot);
            if (accel_norm_error < 0.5f && angular_rate_quiet &&
                motion_accel_trusted &&
                gravity_dir_error_rad < 15.0f * 0.017453292f)
            {
              const bfs::MeasurementUpdateResult grav_result =
                  nav_ekf.MeasurementUpdateGravityDetailed(imu_accel_mps2,
                                                           0.05f);
              aid_tracker.RecordAttempt(bfs::AidSource::Gravity, grav_result);
            }
          }

          // 无论 EKF 是否融合，本样本只尝试一次，避免 NIS 拒绝后逐帧重试。
          s_mag_last_consumed_seq = mag_sample.seq;
          // 复用本拍通过门控的参考场，现场磁偏覆盖同时作用于门控与融合。
          const Eigen::Vector3f mag_ref_field(gate_input.ref->field_ut);
          const float yaw_before_rad = nav_ekf.yaw_rad();
          const float roll_before_rad = nav_ekf.roll_rad();
          const float pitch_before_rad = nav_ekf.pitch_rad();
          bool mag_update_allowed = true;
#ifdef BFS_MAG_YAW_GYRO_GATE
          // 物理约束：两次磁更新之间真实航向变化不可能远大于陀螺积分。
          // 磁扰造成的 yaw 翻转通常伴随很小的陀螺 z；用 2° 地板 + 3 倍
          // 陀螺积分作为单次修正上限，既挡住翻转、又允许正常转弯收敛。
          {
            constexpr float kMagNominalDtS = 0.10f;
            const float gyro_yaw_step_rad =
                std::fabs(imu_gyro_radps.z()) * kMagNominalDtS;
            nav_ekf.mag_yaw_jump_limit_rad(
                0.035f + 3.0f * gyro_yaw_step_rad);
          }
#endif
#ifdef BFS_MAG_YAW_MULTIFRAME_GATE
          // 多帧一致性：单帧限幅只允许 2°，但记录“期望修正是否持续超限”。
          // 连续 5 帧（约 0.5 s）都要求大修正 → 磁矢量受扰，暂停磁融合 3 s；
          // 正常收敛的期望修正会随航向接近而减小，不会持续超限。
          static int s_mag_clamp_streak = 0;
          static uint32_t s_mag_untrusted_until_ms = 0;
          const uint32_t now_ms = millis();
          if (s_mag_untrusted_until_ms != 0 &&
              static_cast<int32_t>(now_ms - s_mag_untrusted_until_ms) < 0)
          {
            mag_update_allowed = false;
          }
          else
          {
            s_mag_untrusted_until_ms = 0;
            nav_ekf.mag_yaw_jump_limit_rad(0.035f);
          }
#endif
          bfs::MeasurementUpdateResult result;
          if (mag_update_allowed)
          {
            result = nav_ekf.MeasurementUpdateMagVectorDetailed(
                mag_body, mag_ref_field, gate.noise_ut);
          }
          else
          {
            result.input_valid = true;
            result.attempted = true;
          }
#ifdef BFS_MAG_YAW_MULTIFRAME_GATE
          if (result.fused && result.yaw_correction_clamped)
          {
            if (++s_mag_clamp_streak >= 5)
            {
              s_mag_untrusted_until_ms = now_ms + 3000u;
              s_mag_clamp_streak = 0;
            }
          }
          else if (result.fused)
          {
            s_mag_clamp_streak = 0;
          }
#endif
          mag_status.last_kick_deg = bfs::magref::radToDeg(bfs::magWrapPi(
              nav_ekf.yaw_rad() - yaw_before_rad));
          mag_status.last_kick_rp_deg = bfs::magref::radToDeg(std::fmax(
              std::fabs(bfs::magWrapPi(nav_ekf.roll_rad() - roll_before_rad)),
              std::fabs(bfs::magWrapPi(nav_ekf.pitch_rad() - pitch_before_rad))));
          aid_tracker.RecordAttempt(bfs::AidSource::Mag, result);
          if (result.fused)
          {
            ++mag_status.fused;
            mag_status.last_gate_reason =
                static_cast<uint8_t>(bfs::MagGateReason::None);
          }
          else
          {
            ++mag_status.ekf_rejected;
            mag_status.last_gate_reason =
                static_cast<uint8_t>(bfs::MagGateReason::EkfRejected);
          }
        }
      }
      else if (!mag_present || mag_sample.seq == 0U)
      {
        mag_status.last_gate_reason =
            static_cast<uint8_t>(bfs::MagGateReason::Stale);
        aid_tracker.MarkUnavailable(bfs::AidSource::Mag);
      }
    }

    // [C] 测量更新 (修正) - GNSS 位置/速度更新
    if (perform_measurement_update && gnss_instant_valid_for_nav)
    {
      // --- GNSS 可用时的位置/速度更新 ---

      // ============================================================
      // 1. 双矢量航向融合 (Dual-Vector Yaw Fusion)
      //    在进行位置/速度更新前，先尝试修正航向。
      //    这能让后续的速度更新使用更准确的旋转矩阵。
      // ============================================================
      handleDualVectorYawFusion();

      // ============================================================
      // 2. 标准 GNSS 位置/速度更新
      // ============================================================
      Eigen::Vector3f meas_vel_ned;
      Eigen::Vector3d meas_lla;

      // 使用本导航帧弹出的 epoch 快照，避免 UBX 解析缓存被后续串口字节覆盖。
      meas_lla << gnss_epoch.lat_rad, gnss_epoch.lon_rad, static_cast<double>(gnss_epoch.alt_wgs84_m);

      // 气压健康监测的 GNSS 高度参照：只记录实际参与导航的有效历元。
      if (std::isfinite(gnss_epoch.alt_wgs84_m))
      {
        s_baro_health_have_gnss = true;
        s_baro_health_gnss_alt_m = gnss_epoch.alt_wgs84_m;
        s_baro_health_gnss_ms = millis();
      }

      // ★ 2026-08-13 静态门控（仿真实证 F1）：水平巡航恒速时 |a|≈g、|ω|≈0、
      //   Δa≈0，静止检测器会误确认静止 → 下面把 GNSS 速度强制为 0 → 6 维联合
      //   更新 NIS 爆炸 → 位置一并被拒 → 位置纯惯导漂移（仿真 120s 漂 330m）。
      //   修复：GNSS 速度模长超过门限时强制退出静止（仅退出不进入——非对称，
      //   避免 GNSS 噪声妨碍真静止确认）。
      //   理论依据：秦永元、张洪钺、汪叔华《卡尔曼滤波与组合导航原理（第3版）》，
      //   西北工业大学出版社 2015，§8.2.3 p.291：间接法滤波的阻尼必须利用来自
      //   其他导航系统的外来信息，不能用自身信息；§7.3.1 p.255：系统级 FDI 用
      //   χ² 检验，检测应与故障源独立。这里的 GNSS 速度就是推翻“静止”假设的
      //   外来信息。
      //   2026-10 P0-3 仿真 SC9b：1.5 m/s 门在 1.0 m/s 慢速巡航时不触发，静止
      //   确认把 GNSS 速度强制 0，失联 40 s 位置误差 51.6 m；门限降到 0.8 m/s
      //   + 外部参照门控后 SC9b 位置 RMSE 25.4→4.19 m（5 种子，
      //   sim-data/opt/upgrade_P0_guard.json）。0.8 约为典型 GNSS 速度噪声的
      //   3–5 倍；真静止偶发越门只会短暂退出，100 ms 后可重新确认。
      if (is_static_confirmed)
      {
        const float gnss_speed_mps =
            std::sqrt(gnss_epoch.north_vel_mps * gnss_epoch.north_vel_mps +
                      gnss_epoch.east_vel_mps * gnss_epoch.east_vel_mps);
        if (gnss_speed_mps > 0.8f)
        {
          Icm45686StaticDetectorReset(static_det);
          is_static_confirmed = false;
        }
      }

      if (is_static_confirmed)
      {
        // 如果静止，强制告诉 EKF 速度为 0。
        // 这防止了 GNSS 的随机漂移速度去”拉动”航向。
        meas_vel_ned = Eigen::Vector3f::Zero();
      }
      else
      {
        // 运动中，使用真实 GNSS NED 速度。
        meas_vel_ned << gnss_epoch.north_vel_mps, gnss_epoch.east_vel_mps, gnss_epoch.down_vel_mps;
#if BFS_NAVIGATION_GNSS_DELAY_AUTO_ESTIMATE
        {
          Eigen::Vector3d origin_lla_auto;
          origin_lla_auto << origin_lat_rad, origin_lon_rad, origin_alt_m;
          const Eigen::Vector3d meas_ned_auto =
              bfs::lla2ned(meas_lla, origin_lla_auto, bfs::AngPosUnit::RAD);
          // 批处理时间戳用“投递时刻”，量测值仍是该 age 对应的旧值；
          // 这样 Fit 的 p_ref(t-tau) 模型才成立。
          const double t_deliver_auto =
              static_cast<double>(millis()) * 1.0e-3;
          s_gnss_delay_auto.PushGnss(t_deliver_auto, meas_ned_auto,
                                     meas_vel_ned.cast<double>());
        }
#endif
      }

      // 动态权重：接收机精度经 clamp→pDOP 缩放后直接作为 EKF R 矩阵噪声
      auto gnss_dw_cfg = kGnssDwCfg;
#ifdef BFS_BARO_OFF_ON_RTK_FIXED
      // RTK 垂直可信态期间用渐降后的地板（终态 0=取消地板，vAcc/s_acc 原样进 R）；
      // 非可信态位置地板回落 3 m、速度地板回落 0.25 m/s。与停气压判据共用
      // s_rtk_vert_trust（气压块更新，本块读上一气压周期结果，滞后 ≤40 ms 可忽略）。
      // 只影响全质量融合路径，降级路径 applyDowngradedGnssUpdate 自带 R，不受覆盖。
      gnss_dw_cfg.floor_pos_d_m = s_rtk_vert_trust.floor_m;
      gnss_dw_cfg.floor_vel_d_mps = s_rtk_vert_trust.floor_vel_mps;
#endif
      const auto meas_dw = Icm45686ComputeGnssDynamicWeights(
          static_cast<int8_t>(gnss_epoch.fix), gnss_epoch.num_sv,
          gnss_epoch.horz_acc_m, gnss_epoch.vert_acc_m, gnss_epoch.spd_acc_mps,
          gnss_epoch.pvt_pdop, gnss_dw_cfg);
      nav_ekf.gnss_pos_ne_std_m(meas_dw.eff_pos_ne_std_m);
      nav_ekf.gnss_pos_d_std_m(meas_dw.eff_pos_d_std_m);
      nav_ekf.gnss_vel_ne_std_mps(meas_dw.eff_vel_ne_std_mps);
      nav_ekf.gnss_vel_d_std_mps(meas_dw.eff_vel_d_std_mps);

      // ★ 2026-10 P1-5：按飞行相位启用“航向 consider”。
      //   过渡/大倾斜（|pitch| 或 |roll| > 0.5 rad ≈ 28.6°）且水平速度 >3 m/s 时，
      //   F(v,β) 的比力方向变化大，GNSS 速度新息经 P(8,v) 会把航向拉偏；
      //   此时把 GNSS 更新的航向行清零（速度/位置/水平姿态仍修正）。
      //   悬停（pitch≈90°）速度<3 m/s 不触发；巡航小坡度不触发。
      //   理论依据：notes/06 §6；秦永元《卡尔曼滤波与组合导航原理（第3版）》
      //   §8.2.3 p.291：间接法阻尼必须利用外来信息，航向弱可观时不能靠速度新息“造”观测。
      const bool phase_consider_heading =
          (fabsf(nav_ekf.pitch_rad()) > 0.5f ||
           fabsf(nav_ekf.roll_rad()) > 0.5f) &&
          (nav_ekf.ned_vel_mps().norm() > 3.0f) &&
          !is_static_confirmed;
      nav_ekf.set_gnss_consider_heading(phase_consider_heading);
      // IMU 故障锁存见上面 s_vel_subset_inhibit_s 的更新点（必须在 early-return
      // 之前），这里只读取。
      nav_ekf.set_gnss_velocity_subset_recovery_enabled(
          g_gnss_vel_subset_recovery_enable && s_vel_subset_inhibit_s <= 0.0f);
      // §4.24q：部分更新只在状态仍一致（位置残差小）时介入，避免把位置留在错误值上。
      nav_ekf.set_gnss_velocity_subset_max_pos_resid_m(
          g_gnss_vel_subset_max_pos_resid_m);
      // §4.24w：每个完整更新历元只给一次子集配额（害处来自反复触发，不是单次幅值）。
      nav_ekf.set_gnss_velocity_subset_max_fires_per_epoch(
          static_cast<uint8_t>(g_gnss_vel_subset_max_fires_per_epoch < 0 ? 0 :
                               (g_gnss_vel_subset_max_fires_per_epoch > 255 ? 255 :
                                g_gnss_vel_subset_max_fires_per_epoch)));

#ifdef BFS_GNSS_VERTICAL_REANCHOR_GATE
      // 垂直位置与气压高度持续矛盾时：把送入 EKF 的 GNSS 高度替换为气压高度，
      // 避免物理野值门（|Δz|>40 m）整帧拒绝导致 GNSS 新鲜度丢失、位置保持降级；
      // 同时忽略 z 的 R 并禁止硬重锚。水平位置/速度仍按 GNSS 融合。
      const bool vert_suspect = updateGnssVerticalReanchorGate(gnss_epoch);
      nav_ekf.set_gnss_reanchor_allowed(!vert_suspect);
      if (vert_suspect)
      {
        double baro_absolute_altitude_m = 0.0;
        if (InsComputeAbsoluteBaroAltitude(origin_alt_m, baro_altitude,
                                           &baro_absolute_altitude_m))
        {
          meas_lla(2) = baro_absolute_altitude_m;
        }
        nav_ekf.gnss_pos_d_std_m(1.0e4f);
      }
#endif

      // 气压被健康监测判 Drift/Stuck 时，持久不可信 GNSS 的硬重锚只重置水平：
      // 垂直通道保留 INS，避免“垂直 spoof → 持续拒绝 → 重锚”把高度拉到假值。
      nav_ekf.set_gnss_vertical_reanchor_allowed(
          !(g_baro_health_gate_enable && s_baro_health_distrust));

      // 带fake origin且已解锁：无GNSS姿态模式，首次GNSS不硬重锚（会重置位置/
      // 速度）；等上锁后再锚定。位置保持功能在无GNSS时不可用。
      if (first_anchor_ready && !g_is_unlocked)
      {
        // 无 GNSS 时使用假原点启动后，首次真实 GNSS 与假原点可能相差很远。
        // 此时不能走普通残差门控，应直接把位置/速度重锚定到真实 GNSS，姿态和 IMU 零偏保持连续。
        // 将最多 150 ms 的位置按 GNSS NED 速度外推到当前时刻，再执行硬重锚。
        reanchorNavigationToGnss(meas_vel_ned, meas_lla,
                                 gnss_measurement_age_s);
        nav_initialized_with_fake_origin = false;
        nav_has_real_gnss_anchor = true;
        aid_tracker.RecordReset(bfs::AidSource::Gnss);
        aid_tracker.RecordAttempt(bfs::AidSource::Gnss, true, 0.0f, 0.0f);
        s_gnss_consistency.reset();
        publishGnssConsistency(s_gnss_consistency.status());
        s_gnss_last_epoch_us = 0U;
        s_gnss_imu_dv_accum.setZero();
        Serial8.println("[Nav] Re-anchored EKF to first valid GNSS fix.");
      }
      else
      {
#if BFS_NAVIGATION_GNSS_REANCHOR
        // 大新息硬重锚：连续 N 帧水平新息超阈值且方向一致才触发，
        // 单帧野值（多路径/欺骗）不会误触发。
        {
          static uint8_t s_reanchor_streak = 0;
          static float s_last_reanchor_dn = 0.0f;
          static float s_last_reanchor_de = 0.0f;
          static uint32_t s_reanchor_count = 0;
          const float est_lat = nav_ekf.lat_rad();
          const float est_lon = nav_ekf.lon_rad();
          const float dn = static_cast<float>(meas_lla(0) - est_lat) * 6378137.0f;
          const float de = static_cast<float>(meas_lla(1) - est_lon) *
                           6378137.0f * cosf(est_lat);
          const float dist = sqrtf(dn * dn + de * de);
          if (dist > BFS_NAVIGATION_GNSS_REANCHOR_M)
          {
            if (s_reanchor_streak > 0 &&
                (dn * s_last_reanchor_dn + de * s_last_reanchor_de) > 0.0f)
            {
              ++s_reanchor_streak;
            }
            else
            {
              s_reanchor_streak = 1;
            }
            s_last_reanchor_dn = dn;
            s_last_reanchor_de = de;
            if (s_reanchor_streak >= BFS_NAVIGATION_GNSS_REANCHOR_STREAK)
            {
              nav_ekf.ResetPositionVelocityToGnss(meas_vel_ned, meas_lla);
              s_reanchor_streak = 0;
              ++s_reanchor_count;
              Serial8.printf("[Nav] Large-innovation re-anchor %.1f m (#%lu)\n",
                             static_cast<double>(dist),
                             static_cast<unsigned long>(s_reanchor_count));
            }
          }
          else
          {
            s_reanchor_streak = 0;
          }
        }
#endif
        // ── GNSS 位置/速度联合更新（6 维量测）─────────────────────────
        // 公式：z = [p_gnss−p̂; v_gnss−v̂]（NED/LLA 混合残差），
        //       rᵀS⁻¹r ~ χ²(6) 门控，拒绝时退化为 3D 位置/3D 速度子集 χ² 检验
        // 符号：p̂/v̂ 为 EKF 预测，z 为同历元 GNSS 观测；R 由动态权重给出
        // 来源：@ref REF-121 §2.2.1 p.33–34（五方程）、§7.3.1 p.255–259（NIS/FDI），
        //       §8.2.3 p.291（外来信息阻尼）
        // 实现：`MeasurementUpdateDetailed()`（EKF 内：年龄补偿、门控、子集更新）
        // 等价变换：位置残差在 LLA→NED 后与速度同系比较 @ref MOD-002 §2
        // 边界：静止确认时 meas_vel 强制 0（由 GNSS 速度>0.8 先推翻静止）；
        //       过渡/大倾斜+速度>3 m/s 时启用 consider_heading（P1-5，按相位）
        // 数值证据：test_host/test_ekf_15state.cpp T9–T11（子集 FDI）
        // ──────────────────────────────────────────────────────────────
        const uint32_t _gnss_start_us = micros();
        const bfs::MeasurementUpdateResult result =
            nav_ekf.MeasurementUpdateAtImu(meas_vel_ned, meas_lla,
                                              nav_update_dt_s, gnss_measurement_age_s,
                                              true, lever, is_static_confirmed);
        const uint32_t _gnss_us = micros() - _gnss_start_us;
        if (_gnss_us > g_nav_prof_gnss_max_us) { g_nav_prof_gnss_max_us = _gnss_us; }
        gnss_status.last_test_ratio = result.test_ratio;
        aid_tracker.RecordAttempt(bfs::AidSource::Gnss, result);
        if (result.reacquired)
        {
          // 长失联后连续不可信 GNSS 触发的位置/速度硬重锚，单独计入 reset_count，
          // 便于 DBG 区分“普通融合”和“恢复重锚”。
          aid_tracker.RecordReset(bfs::AidSource::Gnss);
          s_gnss_consistency.reset();
          publishGnssConsistency(s_gnss_consistency.status());
          s_gnss_last_epoch_us = 0U;
          s_gnss_imu_dv_accum.setZero();
        }
      }
    }
    else if (perform_measurement_update && gnss_downgrade_quality_for_nav &&
             !gnss_status.consistency_suspect)
    {
      // 边缘 GNSS 解只融合速度，位置噪声放大为近似关闭，避免弱位置观测拉偏原点。
      gnss_status.downgrade_count++;
      applyDowngradedGnssUpdate(gnss_epoch, nav_update_dt_s,
                                gnss_measurement_age_s, lever);
    }

    // consider 只对本次 GNSS 更新生效；下一帧若相位不满足，恢复原行为。
    nav_ekf.set_gnss_consider_heading(false);

    // 无 GNSS 且非静止时，用光流速度约束 EKF 水平速度。
    // 这是室内无 GPS 悬停/定点的主要速度观测源；EKF 积分得到相对位置。
    if (!gnss_instant_valid_for_nav)
    {
      handleIndoorOpticalFlowVelocityFusion();
    }

    if (gnss_full_quality_for_nav)
    {
      // 只有新鲜GNSS有效时，才按导航周期慢速校正后台 AHRS 航向偏置。
      // 输出保持期只用于避免EKF/AHRS输出抖动，不能继续用旧EKF航向牵引备用AHRS。
      // 这样 GNSS 丢失后 AHRS 接管时航向基准已对齐，避免10Hz量测分支过慢造成硬切换跳变。
      const float MAX_AHRS_YAW_CORRECTION_STEP_RAD = 0.0025f; // 200Hz 下约 28.6 deg/s
      float yaw_error = wrapAnglePi(nav_ekf.yaw_rad() - backup_ahrs_yaw);
      yaw_error = constrain(yaw_error,
                            -MAX_AHRS_YAW_CORRECTION_STEP_RAD,
                            0.0025f /* ~28.6 deg/s @200Hz */);
      ahrs_yaw_correction_rad = wrapAnglePi(ahrs_yaw_correction_rad + yaw_error);
    }

    // --- DETA100 在线时，用 DETA100 航向慢速校正 backup_ahrs 航向偏置 ---
    // 确保从 DETA100 直出回退到内置 EKF/AHRS 时航向基准对齐，实现丝滑切换。
    if (nav_data_source == NavDataSource::DETA100 && deta100_online)
    {
      const float MAX_AHRS_YAW_CORRECTION_STEP_RAD = 0.0025f;
      float yaw_error = wrapAnglePi(AHRS_Packet.Heading - backup_ahrs_yaw);
      yaw_error = constrain(yaw_error,
                            -MAX_AHRS_YAW_CORRECTION_STEP_RAD,
                            MAX_AHRS_YAW_CORRECTION_STEP_RAD);
      ahrs_yaw_correction_rad = wrapAnglePi(ahrs_yaw_correction_rad + yaw_error);
    }
  }

#ifdef BFS_EKF_BARO_ALTITUDE_UPDATE
  // ====================================================================
  // 气压高度标量量测更新 (对标 GNSS 位置 D 分量观测)
  // ====================================================================
  // ★ HIL 模式下气压由上位机注入（协议 0x05，见 sensor_imu 的 f.baro.valid 分支），
  //   DPS310 驱动在 handleDPS310 里已停写。所以这里不再需要跳过——HIL 现在有
  //   和实飞同频（71 Hz）的气压观测，高度环带宽才够。
  {
    static int baro_ekf_update_counter = 0;
    if (++baro_ekf_update_counter >= 8 &&
        nav_system_initialized && is_origin_lla_set)
    {
      baro_ekf_update_counter = 0;

      // 气压健康监测：以最近 1 s 内有效 GNSS 高度为参照；GNSS 垂直门控
      // 自身疑似期间暂停漂移判定（否则垂直 spoof 会被误判成气压漂移）。
      const uint32_t health_now_ms = millis();
      const float health_dt_s =
          (s_baro_health_last_ms == 0U)
              ? 0.0f
              : static_cast<float>(health_now_ms - s_baro_health_last_ms) *
                    0.001f;
      s_baro_health_last_ms = health_now_ms;
      if (s_baro_health_start_ms == 0U)
      {
        s_baro_health_start_ms = health_now_ms;
      }
      const bool health_armed =
          static_cast<float>(health_now_ms - s_baro_health_start_ms) * 0.001f >=
          kBaroHealthBlankingS;
      bool baro_ref_valid =
          s_baro_health_have_gnss &&
          (health_now_ms - s_baro_health_gnss_ms) <= 1000U &&
          !nav_initialized_with_fake_origin &&
          gnss_status.last_obs_h_acc_m > 0.0f &&
          gnss_status.last_obs_h_acc_m <= 5.0f;
#ifdef BFS_GNSS_VERTICAL_REANCHOR_GATE
      if (g_gnss_vert_suspect)
      {
        baro_ref_valid = false;
      }
#endif
      const bfs::BaroHealthStatus baro_health = s_baro_health.update(
          baro_altitude, static_cast<float>(s_baro_health_gnss_alt_m),
          nav_ekf.ned_vel_mps().z(), baro_ref_valid, health_dt_s);
      g_baro_health_flags = baro_health.flags;
      g_baro_health_flags_cum |= baro_health.flags;
      g_baro_health_drift_mps = baro_health.drift_rate_mps;
      if (health_armed &&
          baro_health.state == bfs::BaroHealthState::Suspect)
      {
        const uint16_t severe_mask =
            bfs::baroHealthFlagBit(bfs::BaroHealthFlag::Drift) |
            bfs::baroHealthFlagBit(bfs::BaroHealthFlag::Stuck);
        if ((baro_health.flags & severe_mask) != 0U)
        {
          s_baro_health_hold_s = 5.0f;
          // 只有 Drift/Stuck 才让垂直门控放弃气压基准；单帧 Spike 不能
          // 用来否决 GNSS 垂直 spoof 检测（否则一次毛刺会掩护 100 m 欺骗）。
          s_baro_health_distrust = true;
        }
        else if (!g_baro_health_suspect)
        {
          // 单帧 Spike 只跳过短窗，不为一次毛刺损失 5 s 气压更新。
          s_baro_health_hold_s = 1.0f;
        }
        if (!g_baro_health_suspect)
        {
          ++g_baro_health_sus_count;
        }
        g_baro_health_suspect = true;
        s_baro_health_clear_s = 0.0f;
      }
      else if (g_baro_health_suspect && health_dt_s > 0.0f && baro_ref_valid)
      {
        // 只在有 GNSS 参照且当前判正常时累计恢复，防止失联期间“无参照”
        // 把刚诊断出的漂移自动放行。
        s_baro_health_clear_s += health_dt_s;
        if (s_baro_health_clear_s >= s_baro_health_hold_s)
        {
          g_baro_health_suspect = false;
          s_baro_health_distrust = false;
          s_baro_health_hold_s = 5.0f;
        }
      }
      const bool baro_gated =
          g_baro_health_gate_enable && g_baro_health_suspect;

#ifdef BFS_BARO_OFF_ON_RTK_FIXED
      // ★ 高精度 RTK 固定解接管高度（2026-11-12 完善）：四条件全满足连续 1 s
      //   才停气压——fix==6（精确匹配，防枚举扩展误纳）、vAcc>0 且≤0.1 m
      //   （高精度门；vAcc=0 是 NMEA 兜底的「未知」不算）、GNSS 新鲜（断流即
      //   恢复气压，防快照停 6 导致高度纯 IMU 递推）、无垂直 spoof（与
      //   BFS_GNSS_VERTICAL_REANCHOR_GATE 互锁：该门把 GNSS z 换成气压并 R=1e4，
      //   此时若再停气压则垂直两路全空）。任一条件破坏立即恢复气压。
      //   同一确认态还驱动 GNSS 垂直位置/速度地板渐降（见 GNSS 动态权重块），终态
      //   取消地板让 vAcc/s_acc 原样进 R，兑现 F9P 厘米级高度与垂速。g_gnss_vert_suspect 恒声明
      //   （state_data.cpp），重锚门宏关闭时恒 false，故可无条件引用。
      const bool rtk_fixed_now =
          gnss_status.last_obs_fix_type == kRtkFixedBaroOffFixType;
      bfs::RtkVerticalTrustUpdate(
          s_rtk_vert_trust, kRtkVertTrustCfg, isGnssDataFreshForNav(),
          rtk_fixed_now, gnss_status.last_obs_v_acc_m, g_gnss_vert_suspect,
          health_dt_s);
      const bool baro_off_by_rtk = s_rtk_vert_trust.trusted;
      baro_off_rtk_active = baro_off_by_rtk;
#else
      const bool baro_off_by_rtk = false;
#endif

      // HIL 气压新鲜度：注入停发后不能再把同一个高度值反复当观测。
      // 不做这一条时，上位机一停发气压，EKF 就每 40ms 把冻结值喂一次，
      // 高度被「钉」在最后那个点上——表现成完美收敛，其实没有任何新信息。
      // 非 HIL 时恒为 true，实飞路径一个分支都不多。
      const bool hil_baro_fresh =
          !g_hil_mode ||
          (!hil_link::stale(millis(), g_hil_last_baro_ms, hil_link::kBaroTimeoutMs) &&
           g_hil_last_baro_ms != 0U);

      double baro_absolute_altitude_m = 0.0;
      if (!baro_gated && !baro_off_by_rtk && hil_baro_fresh &&
          baroFusionObservationFresh() &&
          InsComputeAbsoluteBaroAltitude(
              origin_alt_m, baro_altitude, &baro_absolute_altitude_m))
      {
        baro_ekf_innovation_m = static_cast<float>(
            baro_absolute_altitude_m - nav_ekf.alt_m());
        const bfs::MeasurementUpdateResult result =
            nav_ekf.MeasurementUpdateBaroAltitudeDetailed(
                static_cast<float>(baro_absolute_altitude_m), BARO_NOISE_STD);
        aid_tracker.RecordAttempt(bfs::AidSource::Baro, result);
        baro_ekf_test_ratio = result.test_ratio;
        baro_ekf_fused = result.fused;
      }
      else
      {
        if (baro_gated)
        {
          ++g_baro_health_skips;
        }
        baro_ekf_fused = false;
      }
    }
  }
#endif

#ifdef BFS_BARO_VERTICAL_VELOCITY_AID
#ifndef BFS_BARO_VERTICAL_VELOCITY_AID_STD_MPS
#define BFS_BARO_VERTICAL_VELOCITY_AID_STD_MPS 0.5f
#endif
#ifndef BFS_BARO_VERTICAL_VELOCITY_AID_MIN_AGE_S
#define BFS_BARO_VERTICAL_VELOCITY_AID_MIN_AGE_S 1.0f
#endif
#ifndef BFS_BARO_VERTICAL_VELOCITY_AID_RATE_DIV
#define BFS_BARO_VERTICAL_VELOCITY_AID_RATE_DIV 20U
#endif
#ifndef BFS_BARO_VERTICAL_VELOCITY_AID_MIN_ALT_M
#define BFS_BARO_VERTICAL_VELOCITY_AID_MIN_ALT_M 10.0f
#endif
  // GNSS 失联时垂直速度只剩惯导/气压位置更新，长失联下 EKF vz 可被倾斜
  // 和零偏污染到符号相反（60 s trace：真值 −1.91、EKF +0.76 m/s）。
  // 这里用 0.5 s 气压高度回归得到垂速伪量测：H 只保留速度 D 分量，
  // 水平分量填当前估计并给 1e3 m/s 噪声（K≈0），等价于只更新 v_d。
  // @formula y=v_d，H=[0,0,0,0,1,0…]，R_d=σ²；σ 由 0.5 s 气压高度回归斜率给出
  // @ref REF-121 §7.3.1 p.255–259（速度量测/NIS 门控）
  // 默认关闭；仅在 GNSS 已失效 >1 s 且高度 >1 m 时以 10 Hz 尝试，NIS 门控
  // 仍由 MeasurementUpdateAidingVelocityDetailed 统一把关。
  {
    static float s_baro_vz_hist[25] = {0.0f};
    static uint8_t s_baro_vz_idx = 0U;
    static uint8_t s_baro_vz_count = 0U;
    static uint8_t s_baro_vz_div = 0U;
    static uint8_t s_baro_vz_rate = 0U;
    static float s_baro_vz_filt = 0.0f;
    if (++s_baro_vz_div >= 4U)
    {
      s_baro_vz_div = 0U;
      s_baro_vz_hist[s_baro_vz_idx] = baro_altitude;
      s_baro_vz_idx = static_cast<uint8_t>((s_baro_vz_idx + 1U) % 25U);
      if (s_baro_vz_count < 25U) ++s_baro_vz_count;
    }
    if (++s_baro_vz_rate >= BFS_BARO_VERTICAL_VELOCITY_AID_RATE_DIV)
    {
      s_baro_vz_rate = 0U;
      // 只在 GNSS 失联且无新鲜光流、位置保持已降级为定高时启用：
      // 前飞+光流时 aid 会与位置/高度环耦合，NE 风下出现 3–4 m 掉高
      // （2026-10-26 前飞 20 s 失联矩阵：aid on 4/40 vs off 0/40）。
      // 另按“激活瞬间高度”锁存：10 m 格在 age>8 s 已降到 ~8 m，aid 反而
      // 让触地中位 0.96→1.41 m/s；<10 m 不武装，避免低高度扰动。
      static bool s_aid_armed = false;
      static bool s_aid_arm_evaluated = false;
      const bool outage_ctx =
          !gnss_instant_valid_for_nav && g_mode_degraded_gnss;
      if (!outage_ctx)
      {
        s_aid_armed = false;
        s_aid_arm_evaluated = false;
      }
      else if (!s_aid_arm_evaluated &&
               g_gnss_outage_age_s >
                   BFS_BARO_VERTICAL_VELOCITY_AID_MIN_AGE_S)
      {
        s_aid_arm_evaluated = true;
        s_aid_armed =
            std::isfinite(baro_altitude) &&
            baro_altitude >= BFS_BARO_VERTICAL_VELOCITY_AID_MIN_ALT_M;
      }
      const bool gnss_stale =
          outage_ctx && s_aid_armed &&
          g_gnss_outage_age_s > BFS_BARO_VERTICAL_VELOCITY_AID_MIN_AGE_S;
      if (g_baro_vel_aid_enable && nav_system_initialized && gnss_stale &&
          !(g_baro_health_gate_enable && g_baro_health_suspect) &&
          s_baro_vz_count >= 10U &&
          std::isfinite(baro_altitude) && fabsf(baro_altitude) > 1.0f)
      {
        const int n = s_baro_vz_count;
        const float mean_i = 0.5f * static_cast<float>(n - 1);
        float mean_a = 0.0f, num = 0.0f, den = 0.0f;
        for (int i = 0; i < n; ++i)
        {
          const int k = (static_cast<int>(s_baro_vz_idx) + 25 - n + i) % 25;
          mean_a += s_baro_vz_hist[k];
        }
        mean_a /= static_cast<float>(n);
        for (int i = 0; i < n; ++i)
        {
          const int k = (static_cast<int>(s_baro_vz_idx) + 25 - n + i) % 25;
          const float di = static_cast<float>(i) - mean_i;
          num += di * (s_baro_vz_hist[k] - mean_a);
          den += di * di;
        }
        const float slope = (den > 1.0e-6f) ? (num / den) / 0.02f : 0.0f;
        s_baro_vz_filt += 0.2f * (slope - s_baro_vz_filt);

        Eigen::Vector3f measured_vel = nav_ekf.ned_vel_mps();
        measured_vel(2) = -s_baro_vz_filt;  // 气压高度向上为正，NED D 向下为正
        const bfs::MeasurementUpdateResult result =
            nav_ekf.MeasurementUpdateAidingVelocityDetailed(
                measured_vel, 1000.0f,
                BFS_BARO_VERTICAL_VELOCITY_AID_STD_MPS);
        g_baro_vel_aid_attempts++;
        if (result.fused)
        {
          g_baro_vel_aid_fused++;
        }
        else if (result.attempted)
        {
          g_baro_vel_aid_rejected++;
        }
      }
    }
  }
#endif

  if (perform_measurement_update && gnss_instant_valid_for_nav)
  {
    // UBX原始相对位置必须在EKF初始化/假原点重锚定之后更新，避免首帧真实GNSS用旧原点发布跳变。
    updateUbxRelativePosition();
  }

  // ====================================================================
  // 5. 将 EKF 结果注入全局状态 (Bridge to Global State)
  // ====================================================================
  nav_stage(2, micros() - t_nav_stage);
  t_nav_stage = micros();
  // 核心策略：DETA100 在线时直接透传其数据给飞控，EKF 输出桥跳过写入；
  //           DETA100 离线时 EKF 始终作为唯一姿态输出源（参考 esp32-ins-gnss-fusion 架构），
  //           无 GNSS 时靠静止辅助(ZUPT+Gravity)和 AHRS 姿态量测持续闭环修正，
  //           不再回退到 backup_ahrs(Madgwick)。EKF 未初始化的启动阶段仍用 backup_ahrs 填充。

  const bool use_deta100_output = (nav_data_source == NavDataSource::DETA100) && deta100_online;

  // --- A. 注入 EKF 解算结果 (仅当 EKF 初始化后 且 非 DETA100 直出模式) ---
  if (nav_system_initialized)
  {
    if (use_deta100_output)
    {
      // --- DETA100 直出模式：EKF 结果不写入全局状态，仅同步 icm_ 辅助变量 ---
      // DETA100 的 DataUnpacking() 已直接写入 AHRS_Packet / INS_GNSS_Packet /
      // Geodetic_Pos_Packet，飞控直接消费这些全局变量，无需 EKF 覆盖。
      // EKF 仍在后台预测运行，作为 DETA100 离线时的无缝备份。
      icm_Roll = AHRS_Packet.Roll;
      icm_Pitch = AHRS_Packet.Pitch;
      icm_Yaw = AHRS_Packet.Heading;
      use_ekf_attitude_output = false;
      g_ekf_level_hold_s = 0.0f;

      // 同步相对位置：DETA100 输出绝对 LLA (弧度, WGS84 椭球高, 见 deta100_types.h)，
      // 需要从 Geodetic_Pos_Packet 计算相对于导航原点的 NED 位移。
      // DETA100 模式下内置 UBX 无 fix，EKF 只能用假原点初始化，
      // 因此当 DETA100 首次获得 3D 定位时，用其 LLA 重设导航原点，
      // 使 relative_* 基准为真实起飞点而非假原点。
      const bool deta100_has_absolute_position =
          Status_Packet.filter_status.gnss_fix_status >= DETA100_GPS_FIX_TYPE_3D_FIX &&
          std::isfinite(Geodetic_Pos_Packet.latitude) &&
          std::isfinite(Geodetic_Pos_Packet.longitude) &&
          std::isfinite(Geodetic_Pos_Packet.height) &&
          Geodetic_Pos_Packet.latitude != 0.0 &&
          Geodetic_Pos_Packet.longitude != 0.0;
      if (nav_initialized_with_fake_origin && !nav_has_real_gnss_anchor &&
          deta100_has_absolute_position)
      {
        Eigen::Vector3d deta100_lla(
            Geodetic_Pos_Packet.latitude,
            Geodetic_Pos_Packet.longitude,
            Geodetic_Pos_Packet.height);
        if (g_is_unlocked && is_origin_lla_set)
        {
          const Eigen::Vector3d old_origin_lla(
              origin_lat_rad, origin_lon_rad, origin_alt_m);
          const Eigen::Vector3d takeoff_to_current_ned = bfs::lla2ned(
              nav_ekf.lla_rad_m(), old_origin_lla, bfs::AngPosUnit::RAD);
          Eigen::Vector3d takeoff_lla = bfs::ned2lla(
              -takeoff_to_current_ned, deta100_lla, bfs::AngPosUnit::RAD);
          takeoff_lla(2) = InsTakeoffOriginAltitudeFromCurrent(
              deta100_lla(2), takeoff_to_current_ned(2));
          setNavigationOriginFromLlaRad(
              takeoff_lla(0), takeoff_lla(1), takeoff_lla(2));
        }
        else
        {
          setNavigationOriginFromLlaRad(
              deta100_lla(0), deta100_lla(1), deta100_lla(2));
        }
        is_origin_lla_set = true;
        nav_initialized_with_fake_origin = false;
        nav_has_real_gnss_anchor = true;
        Serial8.println("[Nav] DETA100 3D fix: re-anchored origin to DETA100 LLA.");
      }

      if (is_origin_lla_set && deta100_has_absolute_position)
      {
        Eigen::Vector3d current_lla_rad;
        current_lla_rad << Geodetic_Pos_Packet.latitude, Geodetic_Pos_Packet.longitude, Geodetic_Pos_Packet.height;
        Eigen::Vector3d origin_lla_rad;
        origin_lla_rad << origin_lat_rad, origin_lon_rad, origin_alt_m;
        Eigen::Vector3d relative_ned = bfs::lla2ned(current_lla_rad, origin_lla_rad, bfs::AngPosUnit::RAD);
        relative_north = relative_ned(0);
        relative_east = relative_ned(1);
        relative_down = relative_ned(2);
      }
    }
    else
    {
      // --- 内置 EKF 输出模式：EKF 始终作为唯一姿态输出源 ---
      // 参考 esp32-ins-gnss-fusion 架构：EKF 始终输出姿态，不再按 GNSS 状态回退到 backup_ahrs。
      // 无 GNSS 时 EKF 靠静止辅助(ZUPT+Gravity)和无 GNSS 运动时 AHRS 姿态量测持续闭环修正，
      // 姿态连续性和响应优于 Madgwick 回退方案。backup_ahrs(Madgwick) 仅作后台对照，
      // 不再直接写入 AHRS_Packet（EKF 未初始化的启动阶段除外）。
      use_ekf_attitude_output = true;
      {
        Eigen::Quaternionf q_ekf = nav_ekf.quat();

        AHRS_Packet.Qw = q_ekf.w();
        AHRS_Packet.Qx = q_ekf.x();
        AHRS_Packet.Qy = q_ekf.y();
        AHRS_Packet.Qz = q_ekf.z();

        AHRS_Packet.Roll = nav_ekf.roll_rad();
        AHRS_Packet.Pitch = nav_ekf.pitch_rad();
        AHRS_Packet.Heading = wrapAngleTwoPi(nav_ekf.yaw_rad()); // 注意：这是真北航向

        // 无 GNSS/无光流时倾斜只有陀螺：把倾斜 1σ 与零偏模长送遥测，
        // 上层用它设失联时限/降级（物理下限判据，2026-11-02）。
        updateEkfConvergence(nav_update_dt_s, is_static_confirmed && !imu_coast_active);
        g_nav_tilt_sigma_deg = g_ekf_tilt_sigma_deg;
        g_nav_gyro_bias_norm_dps = nav_ekf.gyro_bias_radps().norm() * 57.29578f;
        // 无参考漂移预算（遥测/降级判据，不改飞控模式）：零偏漂移在无参考时
        // 不可观测，唯一能“有界”的方式是把它量化并按任务时限降级。
        {
          static uint32_t s_no_ref_ms = 0;
          const uint32_t budget_now_ms = millis();
          const bool ext_ref_ok =
              gnss_instant_valid_for_nav ||
              (flow_data.is_flow_valid &&
               (budget_now_ms - flow_data.last_update_ms) <= kFlowDataStaleTimeoutMs);
          if (ext_ref_ok)
          {
            s_no_ref_ms = 0;
          }
          else if (s_no_ref_ms == 0U)
          {
            s_no_ref_ms = budget_now_ms;
          }
          const float t_no_ref_s =
              (s_no_ref_ms == 0U)
                  ? 0.0f
                  : static_cast<float>(budget_now_ms - s_no_ref_ms) * 1.0e-3f;
          // 零偏预算 bias* = max(floor, ||bg|| + k·σ_b)：floor 覆盖“失联后零偏
          // 突变”这一不可观部分（SIL 0.6 dps 阶跃时纯陀螺 30 s 漂 7°）；σ_b 按
          // 随机游走增长，提供随无参考时长自校准的保守分量。
          const float bias_budget = std::fmax(
              BFS_TILT_DRIFT_BIAS_FLOOR_RADPS,
              nav_ekf.gyro_bias_radps().norm() +
                  BFS_TILT_DRIFT_SIGMA_K * nav_ekf.gyro_bias_sigma_radps());
          g_nav_tilt_drift_deg = bias_budget * t_no_ref_s * 57.29578f;
          // 两级：3° 告警（尽早提示），10° 硬降级建议（配合自动动作）。
          g_nav_tilt_degraded = (g_nav_tilt_drift_deg > BFS_TILT_DG_WARN_DEG);
          g_nav_tilt_hard = (g_nav_tilt_drift_deg > BFS_TILT_DG_HARD_DEG);
        }

      // 2026-11-10 说明：曾用 -DBFS_AHRS_BACKUP_ONLY 把姿态输出临时切到 backup_ahrs(Madgwick)，
      // 实测该路径姿态明显滞后（被重力缓慢拉回），不适合做主姿态，分支已删除。

        icm_Roll = AHRS_Packet.Roll;
        icm_Pitch = AHRS_Packet.Pitch;
        icm_Yaw = AHRS_Packet.Heading;

        // 导出 WGS-84 当地重力（Somigliana, 随经纬高）供控制律消费；
        // 仅在 EKF 初始化分支刷新，未初始化时保持回退值 G_ACCEL_CONST。
        //
        // 防护（防突变/异常定位数据/噪声）：
        //   1. 合理性范围检查：WGS-84 正常重力全局范围 9.78~9.83 m/s²，
        //      加高度/异常余量取 [9.0, 10.5]，范围外（GNSS 野值/重锚定
        //      导致的 LLA 跳变）整拍丢弃，保持上一有效值；
        //   2. 一阶低通：重力随位置变化极慢（纬度敏感度 ~5e-3 m/s²/度），
        //      tau≈1s 低通滤除 LLA 噪声与瞬态跳变，初始化后平滑收敛；
        //   3. 与回退值偏差限幅 ±0.5 m/s²：防御性兜底，杜绝任何路径
        //      把异常值灌入控制律。
        {
          static const float kGravityAlpha = 0.005f;   // 一阶低通系数（tau≈1s @200Hz）
          static const float kGravityMin = 9.0f;       // 合理性范围下界
          static const float kGravityMax = 10.5f;      // 合理性范围上界
          static const float kGravityDevMax = 0.5f;    // 与回退值最大偏差
          static float filtered_gravity = G_ACCEL_CONST;
          const float raw_gravity = static_cast<float>(nav_ekf.gravity_mps2());
          if (raw_gravity >= kGravityMin && raw_gravity <= kGravityMax)
          {
            filtered_gravity += kGravityAlpha * (raw_gravity - filtered_gravity);
            filtered_gravity = constrain(filtered_gravity,
                                         G_ACCEL_CONST - kGravityDevMax,
                                         G_ACCEL_CONST + kGravityDevMax);
            ekf_gravity_mps2 = filtered_gravity;
          }
          // 范围外（异常）丢弃本拍，ekf_gravity_mps2 保持上一有效值
        }
      }

      // --- 2. 注入位置与速度 (INS_GNSS_Packet) ---
      INS_GNSS_Packet.velocity_north = nav_ekf.ned_vel_mps()(0);
      INS_GNSS_Packet.velocity_east = nav_ekf.ned_vel_mps()(1);
      INS_GNSS_Packet.velocity_down = nav_ekf.ned_vel_mps()(2);
      ekf_accel_bias_z_mps2 = nav_ekf.accel_bias_mps2()(2);  // 机体系FRD Z轴 (下) 零偏, m/s^2

      // 注入绝对位置 (用于原点设置逻辑)
      Geodetic_Pos_Packet.latitude = nav_ekf.lat_rad();
      Geodetic_Pos_Packet.longitude = nav_ekf.lon_rad();
      Geodetic_Pos_Packet.height = nav_ekf.alt_m();

      // --- 3. 注入融合相对位置 (每4帧计算一次, 桌面静止时位置几乎不变)
      stepIndoorBaroConvergence(nav_update_dt_s, use_deta100_output);
      if (is_origin_lla_set && nav_initialized_with_fake_origin)
      {
        // 假原点水平位置无可靠参考系（直接 lla2ned 可能有几 km 偏移），水平相对位置仍保持 0；
        // 垂直方向按用户要求用气压参与 EKF 融合后的相对高度：气压新鲜时输出相对参考基准的
        // 融合高度（基准在首次就绪或解锁沿对齐归零）；气压从未就绪保持 0，不用纯惯导漂高；
        // 曾就绪后短暂断流则冻结最后有效值并由 alt_sta bit1=0 如实上报失效。
        relative_north = 0.0f;
        relative_east = 0.0f;
        if (baroFusionObservationFresh())
        {
          if (!s_indoor_baro_ref_ready && std::isfinite(nav_ekf.alt_m()))
          {
            s_indoor_baro_ref_ekf_alt_m = nav_ekf.alt_m();
            s_indoor_baro_ref_ready = true;
          }
          float indoor_rd_m = 0.0f;
          if (s_indoor_baro_ref_ready &&
              InsComputeBaroRelativeDown(s_indoor_baro_ref_ekf_alt_m,
                                         static_cast<float>(nav_ekf.alt_m()),
                                         &indoor_rd_m))
          {
            relative_down = indoor_rd_m;
          }
        }
        else if (!s_indoor_baro_ref_ready)
        {
          relative_down = 0.0f;
        }
      }
      else if (is_origin_lla_set)
      {
        s_indoor_baro_ref_ready = false;
        // 垂直控制需要 200Hz 更新；局部飞行范围内高度差与 NED Down 严格反号。
        relative_down = static_cast<float>(origin_alt_m - nav_ekf.alt_m());
        static uint32_t lla2ned_skip = 0;
        if (++lla2ned_skip >= 4U) {
          lla2ned_skip = 0;
          Eigen::Vector3d current_lla_rad = nav_ekf.lla_rad_m();
          Eigen::Vector3d origin_lla_rad;
          origin_lla_rad << origin_lat_rad, origin_lon_rad, origin_alt_m;
          Eigen::Vector3d relative_ned = bfs::lla2ned(current_lla_rad, origin_lla_rad, bfs::AngPosUnit::RAD);
          relative_north = relative_ned(0);
          relative_east = relative_ned(1);
          relative_down = relative_ned(2);
        }
      }
    }
  }
  else
  {
    g_ekf_level_hold_s = 0.0f;
    // --- EKF 未初始化时，用后台 AHRS 填充 AHRS_Packet，避免飞控读到空值 ---
    // ★ 2026-08-13 升级修复：DETA100 直出模式下 DETA100 的 DataUnpacking() 已写入
    //   AHRS_Packet，此分支原不检查 use_deta100_output，会逐帧用 Madgwick 值覆盖
    //   DETA100 输出，使直出通道在 EKF 尚未初始化（静止检测未通过）期间失效。
    //   加 !use_deta100_output 隔离，仅内置 EKF 模式用备份填充。
    if (!use_deta100_output)
    {
      AHRS_Packet.Qw = backup_ahrs_Qw;
      AHRS_Packet.Qx = backup_ahrs_Qx;
      AHRS_Packet.Qy = backup_ahrs_Qy;
      AHRS_Packet.Qz = backup_ahrs_Qz;
      AHRS_Packet.Roll = backup_ahrs_roll;
      AHRS_Packet.Pitch = backup_ahrs_pitch;
      AHRS_Packet.Heading = wrapAngleTwoPi(backup_ahrs_yaw);
    }
  }

  if (nav_system_initialized && is_origin_lla_set)
  {
    INS_GNSS_Packet.location_north = relative_north;
    INS_GNSS_Packet.location_east = relative_east;
    INS_GNSS_Packet.location_down = relative_down;
    estimated_height = InsRelativeHeightUpFromNedDown(relative_down);
    estimated_velocity = InsVerticalVelocityUpFromNedDown(
        INS_GNSS_Packet.velocity_down);
  }

  // --- 注入 GNSS 原始状态 (覆盖 DETA100 的 Geodetic_Pos & Status) ---
  // 无论 EKF 是否初始化，只要有 GPS 数据就应该更新这些包，以便地面站看到卫星状态
  // 精度因子来自GNSS接收机缓存；GNSS超时后必须清零，避免地面站显示“无fix但仍有旧精度”。
  // ★ 2026-08-13 升级修复：hAcc/vAcc 与下方 fix 类型一致加 gnss_data_fresh_for_nav
  //   门控——原实现 has_obs 超时后从不清零，GNSS 断电后地面站仍显示最后一次通过
  //   质量帧的旧精度（与注释"必须清零"矛盾）。
  if (gnss_status.has_obs && gnss_data_fresh_for_nav)
  {
    Geodetic_Pos_Packet.hAcc = gnss_status.last_obs_h_acc_m; // 最近一帧 GNSS 水平精度
    Geodetic_Pos_Packet.vAcc = gnss_status.last_obs_v_acc_m; // 最近一帧 GNSS 垂直精度
  }
  else
  {
    Geodetic_Pos_Packet.hAcc = 0.0f;
    Geodetic_Pos_Packet.vAcc = 0.0f;
  }

  // [A] 映射 GPS 定位状态 (Fix Type)
  // BFS UBX Fix: 0=None, 2=2D, 3=3D, 4=DGNSS, 5=RTK-Float, 6=RTK-Fixed
  // DETA100 Enum: 0=NoModule, 1=NoFix, 2=2D, 3=3D, 4=DGPS, 5=RTK_Float, 6=RTK_Fixed
  // 注意：DETA100 用 0=无模块/1=无定位，2~6 与 UBX Fix 逐项相同（仅无定位档差 1）；
  //       mapUbxFixToDeta100FixType 只做 None(0)→NoFix(1) 搬移，其余恒等。

  bfs::Ubx::Fix ubx_fix = (gnss_data_fresh_for_nav && gnss_status.has_obs)
                             ? static_cast<bfs::Ubx::Fix>(static_cast<int>(gnss_status.last_obs_fix_type))
                             : bfs::Ubx::FIX_NONE;
  GPSFixType mapped_fix_type = mapUbxFixToDeta100FixType(ubx_fix);
  Status_Packet.filter_status.gnss_fix_status = mapped_fix_type;
#ifdef BFS_NAV_PROFILE
  {
    const uint32_t now_stage_us = micros();
    recordNavProfileStage(8U, now_stage_us - _nav_profile_stage_start);
    recordNavProfileStage(9U, now_stage_us - _nav_profile_total_start);
    printNavProfileIfDue();
  }
#endif

#if BFS_NAVIGATION_GNSS_DELAY_AUTO_ESTIMATE
  {
    const uint32_t now_ms_auto = millis();
    const Eigen::Vector3d p_nav(relative_north, relative_east, relative_down);
    const Eigen::Vector3d v_nav(fused_north_vel, fused_east_vel,
                                INS_GNSS_Packet.velocity_down);
    // 2026-11-02：参考是纯惯导积分，20 s 不重同步会漂 ~88 m（陀螺零偏
    // 0.13°/s → 姿态 2.6°），粗差门（50 m）把 GNSS 样本剔光（OutlierStarved）。
    // 每 2 s 从 EKF 位置/速度重同步（起点是 GNSS 更新后的状态），把窗内漂移
    // 限制在 <1 m，同时保留 20 s 拟合窗的可观测性。
    {
      static uint32_t s_ins_ref_reset_ms = 0;
      if (!s_ins_ref.valid() || (now_ms_auto - s_ins_ref_reset_ms) >= 2000U) {
        s_ins_ref.Reset(p_nav, v_nav);
        s_ins_ref_reset_ms = now_ms_auto;
      }
    }
    s_ins_ref.Update(imu_accel_mps2, nav_ekf.quat(),
                     nav_ekf.accel_bias_mps2(), dt_s);
    s_gnss_delay_auto.PushReference(
        static_cast<double>(now_ms_auto) * 1.0e-3,
        s_ins_ref.pos(), s_ins_ref.vel());
    if ((now_ms_auto - s_gnss_delay_auto_last_ms) >= 1000U)
    {
      s_gnss_delay_auto_last_ms = now_ms_auto;
#ifdef FW_SIL_REAL_NAV
      if (g_sil_delay_max_gap_s >= 0.0f)
      {
        s_gnss_delay_auto.set_max_gap_s(g_sil_delay_max_gap_s);
      }
      if (g_sil_delay_grid_max_ms > 0.0f)
      {
        s_gnss_delay_auto.set_max_tau_s(
            static_cast<double>(g_sil_delay_grid_max_ms) * 1.0e-3);
      }
#endif
      // 诊断字段无论估计成功与否都要刷新：失败原因（没激励/被粗差门饿死/
      // 代价平底）正是判断"为什么补偿没生效"的唯一线索。
      // 静止/地面待机不做延时估计：室内 GNSS 速度噪声>0.5 m/s 会绕过速度门，
      // 200Hz 导航被单次225ms网格搜索拖住。飞行中静止检测为 false 才估计。
      bool auto_ok = false;
      if (!is_static_confirmed)
      {
        const uint32_t _delay_t0 = micros();
        auto_ok = s_gnss_delay_auto.TryEstimate();
        const uint32_t _delay_us = micros() - _delay_t0;
        if (_delay_us > g_nav_prof_delay_max_us) { g_nav_prof_delay_max_us = _delay_us; }
      }
      const auto &d = s_gnss_delay_auto.diag();
      gnss_status.auto_delay_reject = static_cast<uint8_t>(d.reject);
      gnss_status.auto_delay_n_gnss = d.n_gnss;
      gnss_status.auto_delay_n_erased = d.n_erased;
      gnss_status.auto_delay_speed_max_mps = d.speed_max_mps;
      // ★ 失败必须立刻撤销 valid：旧写法只在成功分支写 `auto_delay_valid`，
      //   于是估计器一旦拒绝（失锁、缺激励、窗跨缺口），上层仍保留上一次的
      //   τ̂ 并继续应用，直到 5 s 新鲜度闸才生效——最长 5 s 用陈旧估计。
      //   导弹 SIL 实测：纯失联段 20/20 seed 位置 RMSE 变差即源于此。
      gnss_status.auto_delay_valid = auto_ok;
      if (auto_ok)
      {
        const auto &r = s_gnss_delay_auto.last_result();
        gnss_status.auto_delay_last_ms = now_ms_auto;
        gnss_status.auto_delay_tau_s = r.tau_s;
        gnss_status.auto_delay_residual_mps = r.residual_mps;
        gnss_status.auto_delay_sharpness = r.sharpness;
      }
    }
  }
#endif

  // 温度-零偏诊断：只在静止 + GNSS 健康时采样，不参与控制。
  {
    const auto tr = s_bias_temp_observer.Update(
        imu_die_temp_c, nav_ekf.gyro_bias_radps(),
        is_static_confirmed, gnss_instant_valid_for_nav, nav_update_dt_s);
    gnc_tel.bias_temp_slope_dps_c = tr.gyro_slope_radps_per_c(2) * 57.2958f;
    gnc_tel.bias_temp_span_c = tr.temp_span_c;
    gnc_tel.bias_temp_confidence = tr.confidence;
    // 温度-零偏表只采点，不参与补偿；温度点重复时覆盖旧点。
    if (is_static_confirmed && gnss_instant_valid_for_nav &&
        tr.confidence > 0.2f &&
        static_cast<int32_t>(millis() - s_bias_temp_table_last_ms) >= 5000)
    {
      s_bias_temp_table_last_ms = millis();
      s_bias_temp_table.AddPoint(imu_die_temp_c,
                                 nav_ekf.gyro_bias_radps(),
                                 nav_ekf.accel_bias_mps2());
    }
  }

  // 零偏跳变监控：只告警，不直接回滚，避免把一次坏更新当成真实零偏。
  if (!s_bias_jump_monitor.initialized()) {
    s_bias_jump_monitor.Reset(nav_ekf.accel_bias_mps2(),
                              nav_ekf.gyro_bias_radps());
  }
  {
    const auto bj = s_bias_jump_monitor.Update(
        nav_ekf.accel_bias_mps2(), nav_ekf.gyro_bias_radps(),
        nav_update_dt_s);
    gnc_tel.bias_jump_accel_delta = bj.accel_delta;
    gnc_tel.bias_jump_gyro_delta = bj.gyro_delta;
    gnc_tel.bias_jump_count = bj.jump_count;
    gnc_tel.bias_slow_drift = bj.accel_slow_drift || bj.gyro_slow_drift;
    gnc_tel.bias_drift_accel_rate = bj.accel_drift_rate;
    gnc_tel.bias_drift_gyro_rate = bj.gyro_drift_rate;
    if (bj.accel_jump || bj.gyro_jump) {
      s_bias_jump_hold_until_ms = millis() + 5000U;
    }
    gnc_tel.bias_jump_hold =
        static_cast<int32_t>(millis() - s_bias_jump_hold_until_ms) < 0;
  }

  // EKF 总耗时统计
  _ekf_time_sum += micros() - _ekf_t0;
  _ekf_time_cnt++;
#ifdef BFS_NAV_EKF_VERBOSE
  if (millis() - _ekf_last >= 60000) { // 60秒一次, 基本静默
    _ekf_last = millis();
    Serial8.print("[EKF] avg=");
    // ★ 2026-08-13 升级修复：原整型除法把 60s 平均耗时截断为整数微秒（诊断精度损失）。
    Serial8.print(static_cast<float>(_ekf_time_sum) / static_cast<float>(_ekf_time_cnt));
    Serial8.print("us cnt=");
    Serial8.print(_ekf_time_cnt);
    Serial8.print(" SG=");
    Serial8.print(g_nav_sg_fused);
    Serial8.print("/");
    Serial8.print(g_nav_sg_attempt);
    const Eigen::Vector3f gb = nav_ekf.gyro_bias_radps();
    Serial8.print(" gbias=[");
    Serial8.print(gb(0)*57.2958f, 4); Serial8.print(",");
    Serial8.print(gb(1)*57.2958f, 4); Serial8.print(",");
    Serial8.print(gb(2)*57.2958f, 4);
    Serial8.print("]dps");
    Serial8.println();
    _ekf_time_sum = _ekf_time_cnt = 0;
    g_nav_sg_attempt = g_nav_sg_fused = 0U;
  }
#endif // BFS_NAV_EKF_VERBOSE

  // EKF 三轴陀螺零偏镜像（dps，供 DBG `ekfbias` 观测漂移根因；开销为一次向量拷贝）
  {
    const Eigen::Vector3f gb_now = nav_ekf.gyro_bias_radps();
    g_nav_gyro_bias_dps[0] = gb_now(0) * 57.2958f;
    g_nav_gyro_bias_dps[1] = gb_now(1) * 57.2958f;
    g_nav_gyro_bias_dps[2] = gb_now(2) * 57.2958f;
  }

  // GNSS 失联 → 重捕获：请求位置保持把当前点重设为目标，避免失联期间
  // 累积的位置误差在重捕获后变成大姿态指令（seed7 的 runaway 触发条件）。
  {
    static bool s_gnss_was_out = false;
    const float gnss_age_s = aid_tracker.status(bfs::AidSource::Gnss).age_s;
    // 从未拿到过 GNSS（age 为负/无穷）按“永远失联”处理，供上层失效保护
    // 触发；此前写成 0 会让“无 GNSS 起飞”绕过所有长失联保护。
    g_gnss_outage_age_s =
        (std::isfinite(gnss_age_s) && gnss_age_s >= 0.0f && gnss_age_s < 1.0e5f)
            ? gnss_age_s
            : 1.0e5f;
    if (std::isfinite(gnss_age_s) && gnss_age_s > 0.5f)
    {
      s_gnss_was_out = true;
    }
    else if (s_gnss_was_out && gnss_age_s >= 0.0f && gnss_age_s < 0.2f)
    {
      g_pos_hold_reanchor = true;
      s_gnss_was_out = false;
    }
  }

  // 绝对航向辅助可用性 → 位置保持门控（2026-10）：
  // 磁矢量只有 EKF **成功融合**才把 age 清零；门控拒绝/无样本都会让年龄增长。
  // YawGsf 是“GNSS 航迹 − 光流侧滑”的航向观测，只在有速度时成立，不能替代
  // 悬停磁航向。失效时上层 AUTO_POSITION/GUIDED 必须降级为定高，否则位置
  // 保持会追逐不可观航向估计，形成姿态-位置耦合发散（AGENTS.md EKF-in-loop）。
  {
    bfs::HeadingAidingInput heading_in;
    heading_in.mag_age_s = aid_tracker.status(bfs::AidSource::Mag).age_s;
    heading_in.yaw_gsf_age_s =
        aid_tracker.status(bfs::AidSource::YawGsf).age_s;
    const Eigen::Vector3f vel_ned = nav_ekf.ned_vel_mps();
    heading_in.horizontal_speed_mps =
        std::hypot(vel_ned(0), vel_ned(1));
    heading_in.heading_mode = g_heading_aid_mode;
    // 离地判据：解锁且油门已出力。SIL 地面会滑跑/自动油门，长地面等待
    // 场景不代表实机；窗口语义由门控单元测试 T9b/T9c 锁定。
    heading_in.airborne = g_is_unlocked && throttlePercent >= 3.0f;
    heading_in.calibrated = g_imu_static_calibrated;

    heading_in.yaw_sigma_deg = nav_ekf.yaw_sigma_rad() * 57.2957795f;
    {
      // 无磁一致性：EKF 航向变化率应有陀螺 z 支撑；纯平移时估计器自漂
      // 会表现为“航向在变、陀螺没动”。仅用于无磁模式门控。
      static float s_prev_drift_heading_rad = 0.0f;
      static bool s_prev_drift_heading_valid = false;
      const float heading_now_rad = AHRS_Packet.Heading;
      float heading_rate_dps = 0.0f;
      if (s_prev_drift_heading_valid && nav_update_dt_s > 1.0e-4f)
      {
        float d = heading_now_rad - s_prev_drift_heading_rad;
        while (d > 3.14159265f) d -= 6.2831853f;
        while (d < -3.14159265f) d += 6.2831853f;
        heading_rate_dps = d * 57.2957795f / nav_update_dt_s;
      }
      s_prev_drift_heading_rad = heading_now_rad;
      s_prev_drift_heading_valid = true;
      heading_in.yaw_drift_dps =
          heading_rate_dps - current_omega_dps_body_filtered.z;
    }
    if (gnss_instant_valid_for_nav && has_gnss_epoch)
    {
      const float gnss_speed_mps =
          std::hypot(gnss_epoch.north_vel_mps, gnss_epoch.east_vel_mps);
      heading_in.gnss_motion_valid =
          std::isfinite(gnss_speed_mps) && gnss_speed_mps > 2.0f;
    }
    // 纯平移（风推、无倾斜）不能观测机头航向；只有“速度+倾斜”运动激励
    // 才允许无磁位置保持。倾斜门限 5° 高于配平抖动、低于正常前飞姿态。
    {
      const float tilt_deg =
          std::fmax(std::fabs(nav_ekf.roll_rad()),
                    std::fabs(nav_ekf.pitch_rad())) *
          57.2957795f;
      heading_in.motion_excitation_valid =
          heading_in.gnss_motion_valid && tilt_deg > 5.0f;
    }
#ifdef BFS_YAW_SIGMA_GATE
    // 航向协方差是比“事后速率”更早的不可观信号：P(8,8) 持续大时，
    // 位置保持不应继续依赖该航向估计。
    heading_in.monitor_yaw_sigma = true;
    heading_in.yaw_sigma_deg = nav_ekf.yaw_sigma_rad() * 57.2957795f;
#endif
#ifdef BFS_YAW_OSC_GATE
    // 监测航向估计自身的跳变速率（不是陀螺 z）：seed7 的 yaw 翻转来自
    // 磁融合修正，实际机体角速度很小；只监测陀螺会漏掉这种失效。
    static float s_prev_heading_rad = 0.0f;
    static bool s_prev_heading_valid = false;
    const float heading_now_rad = AHRS_Packet.Heading;
    float heading_rate_dps = 0.0f;
    if (s_prev_heading_valid && nav_update_dt_s > 1.0e-4f)
    {
      float d = heading_now_rad - s_prev_heading_rad;
      while (d > 3.14159265f) d -= 6.2831853f;
      while (d < -3.14159265f) d += 6.2831853f;
      heading_rate_dps = d * 57.2957795f / nav_update_dt_s;
    }
    s_prev_heading_rad = heading_now_rad;
    s_prev_heading_valid = true;
    heading_in.monitor_yaw_oscillation = true;
    heading_in.yaw_rate_dps = heading_rate_dps;
#endif
    heading_in.dt_s = nav_update_dt_s;
    const bfs::HeadingAidingOutput heading_out =
        s_heading_aiding_gate.update(heading_in);
    g_heading_aiding_valid = heading_out.source_fresh;
    g_heading_aiding_age_s =
        (heading_out.best_age_s < 1.0e6f) ? heading_out.best_age_s : -1.0f;
    g_heading_hold_allowed = heading_out.heading_hold_allowed;
    g_pos_hold_degraded = heading_out.position_hold_degraded;
    // valid_for_s 为负表示无时限（2026-11-18 取消无磁 20 s 窗），原样透传为 -1，
    // 遥测 hdg_win=-1 即「无窗口」，不与真 0（窗口刚用完）混淆。
    g_nomag_hold_left_s =
        (g_heading_aid_mode != 0U)
            ? ((heading_out.valid_for_s < 0.0f)
                   ? -1.0f
                   : std::fmax(0.0f, heading_out.valid_for_s))
            : -1.0f;
    // 无磁离地：限制零偏 z。GNSS 位置/速度更新会通过姿态-速度耦合把机体
    // 真实偏航率误估成陀螺零偏，导致 EKF 航向冻结而真值在转（SIL 风扰
    // 消融：GNSS 正常时 bias_z 40 s 吸收到 0.41 rad/s，断 GNSS 时保持 0.008）。
    // 航向门控降级时同样钳制：磁模式机动 + GNSS 失联后，GNSS 更新经
    // 姿态-速度耦合把真实偏航率吸收成 bias_z；SIL 200 Hz 实测降级后
    // bias_z 达 -37 rad/s，EKF 航向与真值反向并进入 179° 滚转尾部。
    // 航向源陈旧 0.5 s 即提前钳制，不等 position_hold_degraded 的 2 s。
    const bool heading_source_stale = g_heading_aiding_age_s > 0.5f;
    const bool heading_degraded = (g_heading_aid_mode != 0U ||
                                   g_pos_hold_degraded ||
                                   heading_source_stale);
    if (heading_in.airborne)
    {
      // 正常磁模式也硬限 bias_z：风扰下真值 yaw 可先旋转、航向仍新鲜，
      // 真实偏航率被吸到 ~96 deg/s（wind_S_10_s10 trace）；0.05 rad/s
      // 保留正常 ~0.039 零偏，降级时仍用无磁验证的 0.01。
      nav_ekf.ClampGyroBiasZ(heading_degraded ? g_nomag_bias_z_max_radps
                                              : 0.05f);
    }
  }
  nav_stage(3, micros() - t_nav_stage);
}

/**
 * @brief 估算“向上为正”的垂直速度：优先 EKF 融合值，否则由高度差分校准
 * @details 输入：`INS_GNSS_Packet.velocity_down`（GNSS 输出有效时）或激光/气压
 *          高度及其新鲜度；处理：GNSS 有效直接用 −v_D 并复位差分基准，否则按
 *          “激光优先（测距通道新鲜度）、气压兜底”做一阶差分 + 低通；
 *          输出：`estimated_velocity` [m/s]（向上为正）。
 *          不变量：切换数据源时清对应首次标志，避免跨源差分跳变。
 * @formula v_up = −v_D；无 GNSS 时 v_up ≈ Δh/Δt（h 向上为正），再经一阶低通
 * @ref REF-120 §7.5 p.190–191（高度通道需外部高度反馈才稳定）；
 *          NED z 向下与“向上为正”的符号关系 @ref MOD-002 §5.1
 * @frame NED（v_D 向下为正）→ 向上为正
 * @units m、m/s、µs
 * @note **测距用 `flow_data.last_range_update_ms`，不是 `last_update_ms`**：
 *       光流速度与测距是两条独立新鲜度通道，测距帧不得刷新速度通道时间戳
 *       （2026-08-21 踩坑，见 TandemVec_FCS/AGENTS.md）。
 * @see `handleNavigationSystem()` 气压更新、`flow_data.last_range_update_ms`
 */
void updateEstimatedVerticalVelocity()
{
  // --- 1. 静态状态变量 ---
  // 这些变量必须是静态的，以便在函数调用之间保持它们的值，用于差分计算。
  static float last_flow_height_for_vel = 0.0f;
  static float last_baro_height_for_vel = 0.0f;
  static unsigned long last_vel_calc_time_micros = 0;
  // 状态标志，用于处理首次计算，避免使用无效的旧数据。
  static bool is_first_run_flow_vel = true;
  static bool is_first_run_baro_vel = true;

  // --- 2. 数据源选择与速度计算 ---
  // 条件1: 检查是否有可用GNSS导航输出。
  // 注意：Geodetic_Pos_Packet 会被EKF假原点/惯导结果写回，不能再用经纬度非零判断GNSS有效。
  if (isGnssOutputValidForNav())
  {
    // --- 优先级1: 使用最高质量的INS/GNSS融合速度 ---
    // 这是最理想的情况，直接获取高精度速度，无需估算。
    // INS_GNSS_Packet.velocity_down 是NED坐标系，向下为正，所以需要取反得到向上为正的速度。
    estimated_velocity = -INS_GNSS_Packet.velocity_down;

    // 当GNSS有效时，重置差分估算的首次运行标志，以便在GNSS丢失时能平滑启动估算。
    is_first_run_flow_vel = true;
    is_first_run_baro_vel = true;

    // 同时，用高质量的GNSS速度来“预热”或重置估算速度滤波器，确保切换时无跳变。
    estimatedVerticalVelocityFilter.initialize(estimated_velocity);
  }
  else
  {
    // --- 无GNSS数据，需要通过高度差分来估算垂直速度 ---

    // 获取当前时间戳和时间差 (dt)
    unsigned long current_time_micros = micros();
    float dt = (last_vel_calc_time_micros == 0) ? 0.005f : (current_time_micros - last_vel_calc_time_micros) / 1000000.0f;
    last_vel_calc_time_micros = current_time_micros;

    // 防御性编程：保证dt有效，防止除零
    if (dt < 0.001f)
      dt = 0.001f;

    float raw_estimated_velocity = 0.0f;

    // 条件2: 检查激光测距是否有效、在合理范围内且数据新鲜
    // ★ 2026-09-01 修复：测距消费用测距通道新鲜度 last_range_update_ms
    //   （原误用速度通道 last_update_ms——流活距死时陈旧距离会冒充新鲜）
    if (flow_data.is_range_valid && flow_data.distance_m > 0.08f &&
        (millis() - flow_data.last_range_update_ms) <= kFlowDataStaleTimeoutMs)
    {
      // --- 优先级2: 使用激光高度进行差分 ---
      if (is_first_run_flow_vel)
      {
        // 首次运行时，速度为0，只记录当前高度作为下一次计算的基准
        last_flow_height_for_vel = flow_data.distance_m;
        is_first_run_flow_vel = false;
        raw_estimated_velocity = 0.0f;
      }
      else
      {
        // 计算原始速度 = (当前高度 - 上次高度) / 时间差
        raw_estimated_velocity = (flow_data.distance_m - last_flow_height_for_vel) / dt;
        // 更新上次高度，为下一次计算做准备
        last_flow_height_for_vel = flow_data.distance_m;
      }
      // 当切换到气压计时，需要重置气压计的首次运行标志
      is_first_run_baro_vel = true;
    }
    else
    {
      // --- 优先级3: 光流无效，使用气压计高度进行差分 ---
      if (is_first_run_baro_vel)
      {
        // 首次运行，速度为0，记录当前高度
        last_baro_height_for_vel = baro_altitude;
        is_first_run_baro_vel = false;
        raw_estimated_velocity = 0.0f;
      }
      else
      {
        // 计算原始速度
        raw_estimated_velocity = (baro_altitude - last_baro_height_for_vel) / dt;
        // 更新上次高度
        last_baro_height_for_vel = baro_altitude;
      }
      // 当切换到光流时，需要重置光流的首次运行标志
      is_first_run_flow_vel = true;
    }

    // *** 关键步骤：对估算出的原始速度进行强力低通滤波 ***
    // 无论来源是光流还是气压计，都需要滤波来平滑噪声。
    estimated_velocity = estimatedVerticalVelocityFilter.filter(raw_estimated_velocity);
  }
}

/**
 * @brief 独立二状态垂直 KF 任务：由 IMU 天向加速度预测、气压高度更新
 * @details 输入：`IMU_Packet` 比力、`AHRS_Packet` 四元数、`baro_altitude`；
 *          处理：比力旋转到 NED → 减重力并翻转为“向上为正” → `predict()` →
 *          气压 50 Hz 降采样 `update()`；输出：`vfk_height`/`vfk_velocity`。
 *          该滤波器与 EKF 并行独立运行，只作遥测对照，不写控制量。
 * @formula a_up = −(C_n^b f^b + g_n)_z，其中 g_n=(0,0,+g)（NED 向下为正）
 * @ref REF-120 §7.4 (7.4.6) p.189（比力方程）；KF 五方程与 Joseph
 *          形式 @ref REF-121 §2.2.1 p.33–34、§2.2.4 p.42–43
 * @frame 机体系 FRD 比力 → NED → 向上为正的标量
 * @units m/s²、m、m/s、s
 * @note 激光分支已被 `if (0)` 暂时禁用，实际只用气压；`LASER_NOISE_STD`
 *       仍在编译期保留。不要用本滤波器输出替换 EKF 的 estimated_height。
 * @see `VerticalKF_2State.h`、`updateEstimatedVerticalVelocity()`
 */
void handleVerticalEstimation()
{
  // ========================================================================
  // 步骤 1: 计算时间差 (dt)
  // ========================================================================
  // 程序说明：
  // 使用静态变量来记录上次调用的时间，以计算精确的时间间隔 dt。
  // dt 是卡尔曼滤波运动学模型中的关键参数。
  static unsigned long last_time_micros = 0;
  unsigned long current_time_micros = micros();
  // 计算时间差（秒）。首次运行时，使用一个默认的较小值。
  float dt = (last_time_micros == 0) ? 0.01f : (current_time_micros - last_time_micros) / 1000000.0f;
  last_time_micros = current_time_micros; // 更新时间戳为下一次计算做准备
  // 安全检查：防止dt为零或负数，这会导致计算错误。
  if (dt <= 0)
    dt = 0.001f;

  // ========================================================================
  // 步骤 2: 获取并转换IMU加速度数据
  // ========================================================================
  // 程序说明：
  // 我们的卡尔曼滤波器是在世界坐标系（NED）下工作的，但IMU测量的是机体坐标系（FRD）下的加速度。
  // 因此，必须先将机体系的加速度向量旋转到世界系。

  // 1. 从传感器数据包中获取机体坐标系下的加速度向量。
  Vector3 accel_body = {IMU_Packet.accelerometer_x, IMU_Packet.accelerometer_y, IMU_Packet.accelerometer_z};

  // 2. 获取当前的姿态四元数，它表示从机体系(B)到导航系(N)的旋转。
  Quaternion q_N_from_B = {AHRS_Packet.Qw, AHRS_Packet.Qx, AHRS_Packet.Qy, AHRS_Packet.Qz};

  // 3. 使用库中的 rotateVector 函数执行坐标变换。
  //    将机体系下的加速度向量 accel_body，通过 q_N_from_B 旋转，得到其在导航系下的表示 accel_ned。
  Vector3 accel_ned = rotateVector(q_N_from_B, accel_body);

  // 4. 从世界系下的总加速度中减去重力，得到纯粹的线性加速度。
  //    在NED坐标系中，重力沿 +Z 轴（地向），取 WGS-84 当地重力
  //    ekf_gravity_mps2（未初始化时回退 G_ACCEL_CONST），加表测量值取其负值。
  float linear_accel_z_ned = accel_ned.z + ekf_gravity_mps2;

  // 5. 适配卡尔曼滤波器的坐标系。
  //    我们的KF模型假设Z轴向上为正，而NED系的Z轴向下为正，因此需要取反。
  float linear_accel_z_up_is_positive = -linear_accel_z_ned;

  // ========================================================================
  // 步骤 3: 执行卡尔曼滤波的预测步骤
  // ========================================================================
  // 程序说明：
  // 调用我们之前创建的 vertical_estimator 对象的 predict 方法，
  // 将处理好的垂直线性加速度和时间差 dt 作为输入。
  vertical_estimator_2state.predict(linear_accel_z_up_is_positive, dt);

  // ========================================================================
  // 步骤 4: 根据可用的传感器数据，执行更新步骤
  // ========================================================================
  // 程序说明：
  // 这一步是数据融合的核心。我们检查哪个高度传感器的数据是可用的，并用它来修正预测结果。
  // 传感器的优先级和噪声参数在这里起关键作用。

  // 1. 优先使用精度更高的激光高度计。
  //    检查激光测距数据是否有效，并且高度在合理范围内（例如大于5cm，避免地面噪声）。
  // 为了降低计算负担，给激光高度计也加上降采样更新（例如，每2个预测周期更新一次）。
  static int laser_update_counter = 0;
  // if (flow_data.is_range_valid && flow_data.distance_m > 0.05f)
  if (0) // 暂时禁用激光数据
  {
    if (++laser_update_counter >= 1)
    {                           // 假设主循环200Hz，则激光高度计更新频率为 200/2 = 100Hz
      laser_update_counter = 0; // 重置计数器
      // 使用激光高度计的测量值和其对应的噪声标准差来更新滤波器。
      vertical_estimator_2state.update(flow_data.distance_m, LASER_NOISE_STD);
    }
  }
  // 2. 如果激光高度计不可用，则使用气压计。
  else
  {
    // 气压计读取任务约 71Hz，但垂向 KF 仍按 50Hz 更新，避免把气压噪声过密注入估计器。
    static int baro_update_counter = 0;
    if (++baro_update_counter >= 4)
    {                          // 假设主循环200Hz，则气压计更新频率为 200/4 = 50Hz
      baro_update_counter = 0; // 重置计数器
      // 使用气压计的高度测量值和其较大的噪声标准差来更新滤波器。
      // 气压断流/初始化失败时停止气压修正（仅保留加速度预测滑行），不再把失效恒 0 高度喂进 KF。
      if (baroFusionObservationFresh())
      {
        vertical_estimator_2state.update(baro_altitude, BARO_NOISE_STD);
      }
    }
  }

  // ========================================================================
  // 步骤 5: 更新独立输出变量（与 EKF 并行运行，不覆盖 estimated_height/velocity）
  // ========================================================================
  // 输出到 vfk_* 专用变量，供地面站遥测对比 EKF 与独立 VKF 的一致性。
  // 控制律仍消费 EKF 输出的 estimated_height / estimated_velocity。
  vfk_height = vertical_estimator_2state.getHeight();
  vfk_velocity = vertical_estimator_2state.getVelocity();
}

/**
 * @brief 独立水平双轴 KF 任务：IMU 水平加速度预测、光流速度更新
 * @details 输入：`IMU_Packet` 比力、`AHRS_Packet` 四元数与航向、光流机体速度；
 *          处理：比力旋转到 NED 取北/东分量 → 两轴 `predict()` → 每个新光流
 *          样本用航向做平面旋转后 `update()`；输出：`fused_north/east_pos/vel`。
 *          与 EKF 并行独立，只作对照/后备，不覆盖 EKF 的 relative_*。
 * @formula v^n = R(ψ)·v^b（仅航向平面旋转）；观测 H=[0,1]（速度量测）
 * @ref REF-121 §8.2.3 p.291（光流速度作为外部速度阻尼）；
 *          平面旋转的 DCM 语义 @ref MOD-002 §2
 * @frame 机体系 FRD（水平两轴）→ NED
 * @units m、m/s、m/s²、rad
 * @deviation 本函数只用航向 ψ 做二维旋转（`bodyToNed`），忽略俯仰/滚转；
 *          机体倾斜时水平投影会含 cos(tilt) 尺度差，EKF 路径用全姿态四元数
 *          旋转（`handleIndoorOpticalFlowVelocityFusion()`）。两者结果不严格一致，
 *          属已知差异（仅影响遥测对照/后备，不影响控制）。
 * @note 判重条件用 `last_update_ms` 且不清 `is_flow_valid`：该标志被多个消费者
 *       共享，清标志会让同帧其它消费者丢数据（2026-08-21 修复）。
 * @see `HorizontalKF.h`、`handleIndoorOpticalFlowVelocityFusion()`
 */
void handleHorizontalEstimation()
{
  // --- 1. 计算时间差 dt ---
  static unsigned long last_hkf_time_micros = 0;
  unsigned long current_time_micros = micros();

  // 首次运行保护
  if (last_hkf_time_micros == 0)
  {
    last_hkf_time_micros = current_time_micros;
    return;
  }

  float dt = (float)(current_time_micros - last_hkf_time_micros) / 1000000.0f;
  last_hkf_time_micros = current_time_micros;

  // 异常时间间隔保护
  if (dt <= 0.0001f || dt > 0.1f)
    return;

  // --- 2. 准备预测输入: 水平加速度 (NED系) ---

  // 2.1 获取机体坐标系加速度 (m/s^2)
  // 注意: 这里使用去除了重力成分还是原始值取决于 rotateVector 的定义。
  // 通常 IMU_Packet 输出的是包含重力的比力 (Specific Force)。
  // 当我们将比力旋转到 NED 系后，Z轴分量约为 -9.8 (或+9.8)，X/Y 轴分量即为运动加速度。
  Vector3 accel_body = {IMU_Packet.accelerometer_x, IMU_Packet.accelerometer_y, IMU_Packet.accelerometer_z};

  // 2.2 获取当前姿态四元数 (Body -> NED)
  Quaternion q_body_to_ned = {AHRS_Packet.Qw, AHRS_Packet.Qx, AHRS_Packet.Qy, AHRS_Packet.Qz};

  // 2.3 旋转向量到 NED 系
  Vector3 accel_ned = rotateVector(q_body_to_ned, accel_body);

  // 2.4 提取水平分量
  // 在 NED 系下，水平加速度即为 X (North) 和 Y (East) 分量。
  // 不需要显式减去重力，因为重力矢量在 NED 系下垂直于水平面 (仅在 Z 轴)。
  float accel_north_input = accel_ned.x;
  float accel_east_input = accel_ned.y;

  // --- 3. 执行预测 (Predict) ---
  kf_north.predict(accel_north_input, dt);
  kf_east.predict(accel_east_input, dt);

  // --- 4. 准备更新输入: 光流速度 (NED系) ---

  // 检查光流数据有效性 (使用去旋转后的纯平移速度 flow_data.velocity_x/y_mps)
  // 并且高度不能太低 (例如 > 5cm)，否则光流数据不可靠
  // ★ 2026-08-21 判重改用 last_update_ms 时间戳，不再清 is_flow_valid——
  //   该标志由传感器任务写入、多个消费者共享（EKF 光流融合/双矢量航向），
  //   清标志会让同帧其他消费者丢数据。
  static uint32_t s_last_consumed_flow_update_ms = 0;
  if (flow_data.is_flow_valid && estimated_height > 0.05f &&
      (millis() - flow_data.last_update_ms) <= kFlowDataStaleTimeoutMs &&
      flow_data.last_update_ms != s_last_consumed_flow_update_ms)
  {
    s_last_consumed_flow_update_ms = flow_data.last_update_ms;

    // 4.1 获取机体坐标系下的光流速度
    float flow_vel_body_x = flow_data.velocity_x_mps;
    float flow_vel_body_y = flow_data.velocity_y_mps;

    // 4.2 旋转到 NED 坐标系
    float vel_meas_north, vel_meas_east;
    float yaw_rad = AHRS_Packet.Heading;
    bodyToNed(flow_vel_body_x, flow_vel_body_y, yaw_rad, vel_meas_north, vel_meas_east);

    // 4.3 确定观测噪声 (R)
    // 使用全局基础噪声变量，并结合运行状态动态调整
    float flow_noise_std = kf_h_r_vel_base;

    // 动态增加噪声：速度越快，光流通常越抖
    float total_vel = sqrtf(flow_data.velocity_x_mps * flow_data.velocity_x_mps +
                            flow_data.velocity_y_mps * flow_data.velocity_y_mps);
    flow_noise_std += 0.1f * total_vel;

    // --- 5. 执行更新 (Update) ---
    kf_north.update(vel_meas_north, flow_noise_std);
    kf_east.update(vel_meas_east, flow_noise_std);
  }

  // --- 6. 获取结果并注入系统 ---
  fused_north_pos = kf_north.getPosition();
  fused_north_vel = kf_north.getVelocity();
  fused_east_pos = kf_east.getPosition();
  fused_east_vel = kf_east.getVelocity();

  // EKF 输出桥已写入 relative_north/east (lla→NED 转换) 和 INS_GNSS_Packet.velocity_*。
  // 不再用 kf_north/kf_east 覆盖——水平 KF 纯加速度积分无零速更新, 会持续漂移。
  // kf_north/kf_east 保留为光流融合后备 (AUTO_POSITION 可切换使用 fused_north_pos/vel),
  // 但不再无条件替换 EKF 的 relative 和 INS 速度。历史实现曾按
  // “无 GNSS 输出有效”分支整体覆盖，已因漂移问题移除，勿恢复。
}
