/**
 * @file    ins_altitude_reference.h
 * @module  固件/导航（高度基准换算）
 * @brief   在“相对起飞点气压高度”与“绝对 WGS84 高度”之间做确定性换算
 * @details 输入：起飞点绝对高度 origin_alt_m、DPS310 相对高度（向上为正）、
 *          EKF 的 NED 垂直分量；处理：只做一次加减与符号翻转，不做滤波/限幅；
 *          输出：送入 EKF 的绝对高度观测、供控制/遥测使用的相对高度与爬升率。
 *          不变量：所有函数都不修改输入，非有限值一律判失败而非钳位。
 * @theory  绝对高度 = 起飞点绝对高度 + 相对高度（同一 WGS84 基准，
 *          见 REF-120 §7.2 大地坐标与高度基准的定义）；
 *          NED“下正”与“向上为正”的符号关系 @ref MOD-002 §2
 * @frame   NED（z 向下为正）→ 向上为正的高度/垂速，仅翻转符号
 * @units   m、m/s；相对高度以起飞点为 0
 * @note    DPS310 对外发布的是相对起飞点高度，进入 EKF 前必须恢复为绝对高度，
 *          否则会把相对值当绝对观测（项目约定见 TandemVec_FCS/AGENTS.md 模块化架构节）。
 * @see     `handleNavigationSystem()` 气压高度更新段、`BARO_NOISE_STD`
 */

#pragma once

#include <cmath>
#include <cstdint>

// 气压观测允许送入 EKF/垂向 KF 的最大样本年龄（ms）。正常 DPS310 约 129 Hz（约 7.8 ms/样本），
// 300 ms 约容忍 38 次未读到新压力，仍能在一个控制周期量级内切断断流后的陈旧/初值气压。
static constexpr uint32_t kInsBaroMaxFusionAgeMs = 300U;

/**
 * @brief 判定气压观测是否新鲜有效、允许送入 EKF 或垂向 KF 融合
 * @param now_ms 当前 MCU 时间戳 [ms]
 * @param last_sample_ms 最近一次成功读到压力样本的时间戳 [ms]（0 为从未成功读取哨兵）
 * @param sample_count 累计成功样本计数
 * @param driver_init_ok 驱动初始化是否成功（m_initFail 未置位）
 * @param max_age_ms 最大允许样本年龄 [ms]
 * @return true = 初始化成功、已有成功样本且年龄在门限内；false = 禁止融合
 * @note 公式：fresh = init_ok ∧ (samples > 0) ∧ (last_ms ≠ 0) ∧ ((now_ms - last_ms) mod 2^32 ≤ max_age_ms)。
 *       无符号差值跨毫秒回卷有效；从未成功读取时 last_sample_ms 保持 0 哨兵直接判否，
 *       防止把 baro_altitude 的初值 0.0 m 当作真实气压观测送入 EKF（历史假绿事故根因）。
 * @see test_host/test_altitude_reference.cpp
 */
inline bool InsBaroObservationFresh(const uint32_t now_ms,
                                    const uint32_t last_sample_ms,
                                    const uint32_t sample_count,
                                    const bool driver_init_ok,
                                    const uint32_t max_age_ms = kInsBaroMaxFusionAgeMs)
{
  if (!driver_init_ok || sample_count == 0U || last_sample_ms == 0U)
  {
    return false;
  }
  return static_cast<uint32_t>(now_ms - last_sample_ms) <= max_age_ms;
}

/**
 * @brief 组装 AnoCom 0x05 高度帧 ALT_STA 字节（本工程位定义）
 * @param baro_fresh 气压高度有效（驱动正常且样本新鲜）
 * @param fus_height_valid 融合相对高度有效（真实 GNSS 原点锚定，或假原点下气压相对基准已建立且气压新鲜）
 * @param baro_suspect 气压健康监测判疑似漂移/卡死（BaroHealth Suspect）
 * @return 位图：bit0(0x01)=气压高度有效，bit1(0x02)=融合相对高度有效，bit2(0x04)=气压健康疑似
 * @note 旧固件恒发 1；本工程从 2026-12-30 起按位表达真实可用性，供地面站区分
 *       “气压计故障/断流”（bit0=0）与“气压正常但融合相对高度未就绪”（bit0=1, bit1=0）。
 *       室内假原点气压相对高度融合就绪时 bit0=1 且 bit1=1（0x03）。
 *       帧格式与字节长度不变（@ref PROTOCOL-001 §5）。
 */
inline uint8_t InsAltitudeStatusByte(const bool baro_fresh,
                                     const bool fus_height_valid,
                                     const bool baro_suspect)
{
  return static_cast<uint8_t>((baro_fresh ? 0x01U : 0U) |
                              (fus_height_valid ? 0x02U : 0U) |
                              (baro_suspect ? 0x04U : 0U));
}

/**
 * @brief 把相对起飞点的气压高度恢复为绝对高度观测
 * @param[in]  takeoff_origin_altitude_m 起飞点绝对高度 [m]
 * @param[in]  relative_altitude_up_m    相对起飞点高度（向上为正）[m]
 * @param[out] absolute_altitude_m       绝对高度 [m]，失败时不写
 * @return true 输入有限且结果有限；false 含空指针/NaN/Inf
 * @pre  takeoff_origin_altitude_m 与相对高度属于同一气压基准（同一 Home）
 * @note  失败返回 false 而非钳位，调用方据此跳过本帧量测，避免把 0 当观测。
 */
inline bool InsComputeAbsoluteBaroAltitude(
    const double takeoff_origin_altitude_m,
    const float relative_altitude_up_m,
    double *absolute_altitude_m)
{
  if (absolute_altitude_m == nullptr ||
      !std::isfinite(takeoff_origin_altitude_m) ||
      !std::isfinite(relative_altitude_up_m))
  {
    return false;
  }

  *absolute_altitude_m =
      takeoff_origin_altitude_m + static_cast<double>(relative_altitude_up_m);
  return std::isfinite(*absolute_altitude_m);
}

/** @brief NED 向下相对高度 → 向上高度（取负，导航内部统一用 up 为正） */
inline float InsRelativeHeightUpFromNedDown(const float relative_down_m)
{
  return -relative_down_m;
}

/**
 * @brief 由 EKF 参考基准高度与当前融合高度计算相对 NED 向下高度
 * @param[in] reference_ekf_alt_m 参考基准时刻的 EKF 绝对高度 [m]
 * @param[in] current_ekf_alt_m 当前 EKF 融合绝对高度 [m]
 * @param[out] relative_down_m 相对 NED 向下高度（向下为正）[m]，失败时不写
 * @return true 输入与结果均有限；false 空指针、NaN 或 Inf
 * @formula relative_down = reference_ekf_alt_m − current_ekf_alt_m；
 *          InsRelativeHeightUpFromNedDown(relative_down) = current_ekf_alt_m − reference_ekf_alt_m
 * @ref MOD-002 §2（NED 下正、高度向上为正）与 INS 相对高度换算约定
 * @units m
 * @see test_host/test_altitude_reference.cpp
 */
inline bool InsComputeBaroRelativeDown(const double reference_ekf_alt_m,
                                       const float current_ekf_alt_m,
                                       float *relative_down_m)
{
  if (relative_down_m == nullptr || !std::isfinite(reference_ekf_alt_m) ||
      !std::isfinite(current_ekf_alt_m))
  {
    return false;
  }
  const double rd = reference_ekf_alt_m - static_cast<double>(current_ekf_alt_m);
  if (!std::isfinite(rd))
  {
    return false;
  }
  *relative_down_m = static_cast<float>(rd);
  return std::isfinite(*relative_down_m);
}

/** 室内气压相对高度地面解锁收敛的最大垂向位置 σ [m]（水平 σ 在假原点下不可观，不入判据） */
static constexpr float kInsIndoorArmMaxVelPosSigmaM = 5.0f;
/** 室内气压相对高度地面解锁收敛的最大速度 σ [m/s]（与通用 EKF 收敛判据一致） */
static constexpr float kInsIndoorArmMaxVelSigmaMps = 1.0f;
/** 室内气压相对高度地面解锁收敛的最大倾角/机体 σ [deg]（与通用 EKF 收敛判据一致） */
static constexpr float kInsIndoorArmMaxSigmaDeg = 3.0f;
/** 室内气压相对高度地面解锁收敛的最大地面速度 [m/s]（与通用 EKF 收敛判据一致） */
static constexpr float kInsIndoorArmMaxSpeedMps = 0.5f;
/** 室内气压相对高度地面解锁连续满足时长要求 [s]（与通用 EKF 收敛判据一致） */
static constexpr float kInsIndoorArmHoldS = 3.0f;

/** @brief 室内气压相对高度地面解锁收敛判据输入（全部为显式标量，不读全局量） */
struct InsIndoorArmConvInput
{
  bool nav_initialized;
  bool cov_healthy;
  bool baro_rel_fresh;
  float vel_pos_sigma_m;
  float vel_sigma_mps;
  float tilt_sigma_deg;
  float body_xy_sigma_deg;
  float speed_mps;
};

/**
 * @brief 判定室内假原点气压相对高度模式下当前帧是否满足地面解锁收敛条件（不含保持时长）
 * @param[in] in 判据输入结构体
 * @return true = 各项有界且有限；false = 任一超门限、非有限、气压未就绪或未初始化
 * @details 仅豁免假原点下无水平观测源时物理上不可观的水平位置 σ；垂直位置 σ、速度 σ、
 *          倾角 σ、机体 XY σ、地面速度、协方差健康与气压新鲜度门全部保留且与通用判据同严。
 *          保持时长（≥ kInsIndoorArmHoldS）由调用方用 dt 累加判定。
 * @ref MOD-002 §2 与 EKF 收敛判据（协方差对角索引 2 为垂直位置方差）
 * @units m、m/s、deg
 * @see test_host/test_altitude_reference.cpp
 */
inline bool InsIndoorBaroConvOk(const InsIndoorArmConvInput &in)
{
  if (!in.nav_initialized || !in.cov_healthy || !in.baro_rel_fresh)
  {
    return false;
  }
  if (!std::isfinite(in.vel_pos_sigma_m) || !std::isfinite(in.vel_sigma_mps) ||
      !std::isfinite(in.tilt_sigma_deg) || !std::isfinite(in.body_xy_sigma_deg) ||
      !std::isfinite(in.speed_mps))
  {
    return false;
  }
  return in.vel_pos_sigma_m < kInsIndoorArmMaxVelPosSigmaM &&
         in.vel_sigma_mps < kInsIndoorArmMaxVelSigmaMps &&
         in.tilt_sigma_deg < kInsIndoorArmMaxSigmaDeg &&
         in.body_xy_sigma_deg < kInsIndoorArmMaxSigmaDeg &&
         in.speed_mps < kInsIndoorArmMaxSpeedMps;
}

/** @brief NED 向下垂速 → 向上垂速（取负） */
inline float InsVerticalVelocityUpFromNedDown(const float velocity_down_mps)
{
  return -velocity_down_mps;
}

inline double InsTakeoffOriginAltitudeFromCurrent(
    const double current_absolute_altitude_m,
    const double takeoff_to_current_down_m)
{
  return current_absolute_altitude_m + takeoff_to_current_down_m;
}
