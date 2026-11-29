/**
 * @file    LiquidRocketAdaptive.h
 * @module  固件/机型层（液体火箭 VTVL 自适应与鲁棒性增强）
 * @brief   在线质量估计、姿态权限评估、抗积分饱和三个可独立验证的纯函数模块
 * @details 背景：2026-11-29 包线扫描暴露固件不做在线质量估计——推力指令用标称
 *          16.5 kg 而实际已烧到 15.8 kg，定速下降指令 −0.5 m/s 实测只剩 −0.264，
 *          偏差 47%。本模块用比力法观测 + 一维卡尔曼融合给出运行态质量，
 *          控制层用估计值而非标称值，参数表保持标称不被污染。
 *
 *          三个模块互不依赖，可分别测试：
 *            ①质量估计  liquidRocketMassEstimateStep()
 *            ②权限评估  liquidRocketAuthorityRatio()
 *            ③抗饱和    liquidRocketAntiWindupScale()
 * @theory  加速度计测非引力比力 f = T·ŝ/m（气动可忽略时），沿推力轴投影得
 *          T/m，故 m_obs = T / f_thrust；推力轴在机体系为 −z_b（FRD 存档系），
 *          取 f_thrust = −(accel_z − bias_z)。
 *          一维卡尔曼：预测 m⁻ = m − T·dt/(g0·Isp)，P⁻ = P + q·dt；
 *          更新 K = P⁻/(P⁻ + r)，m = m⁻ + K·(m_obs − m⁻)。
 * @ref     CTL-009 §6.1（质量估计缺陷）、CTL-006（分配契约）、
 *          MOD-002 §0（FRD 存档系、推沿 −z_b）
 * @frame   机体系 FRD（x=机头前、y=右、z=下）；推力沿 −z_b，故比力投影取 −z 分量
 * @units   kg、kg²、s、N、m/s²、rad/s²、deg
 * @note    ★ 比力法依赖加速度计绝对精度与推力模型。偏置 0.05 m/s² 对应质量误差
 *          约 0.5%（T/m≈g 时），可接受；但推力标定误差会直接进入观测，故本模块
 *          只做慢速修正（每拍上限 2%），并带野值门与不可观门。
 *          g0 用 9.80665（Isp 定义值），不是当地重力。
 * @see     include/LiquidRocketVtvControl.h、CTL-009
 */
#pragma once

#include <cmath>
#include <cstdint>

#include "LiquidRocketVtvControl.h"

namespace bfs
{

// ============================================================================
// ① 在线质量估计
// ============================================================================

/** @brief 质量估计器调参（全部可在线改，给保守默认值） */
struct LiquidRocketMassEstimatorParams
{
    /** 过程噪声谱密度 [kg²/s]：质量按 Isp 积分已知，不确定度增长很慢 */
    float process_noise_kg2_per_s = 2.0e-5f;
    /** 观测噪声方差 [kg²]：对应约 0.14 kg 标准差（偏置+振动+模型误差） */
    float measurement_noise_kg2 = 2.0e-2f;
    /** 比力门限 [m/s²]：低于此值推力不可观（自由落体/低油门/关机） */
    float min_specific_force_mps2 = 2.0f;
    /** 每拍最大修正比例：防止单次观测把控制用质量拽跳变 */
    float max_correction_ratio = 0.02f;
    /** 野值门：观测相对预测偏离超过此比例则丢弃（气动/振动/碰撞） */
    float outlier_ratio = 0.35f;
    /** 初始方差 [kg²]：首次注入时的不确定度（约 1 kg 标准差） */
    float initial_variance_kg2 = 1.0f;
};

/** @brief 质量估计器运行态（固件里是一个静态实例，测试里可任意构造） */
struct LiquidRocketMassEstimator
{
    float mass_kg = 0.0f;          /**< 当前质量估计 [kg] */
    float variance_kg2 = 1.0f;     /**< 协方差（标量） */
    bool initialized = false;      /**< 是否已用标称值注入 */
    bool last_observation_used = false; /**< 上一拍观测是否被采纳 */
    uint32_t reject_count = 0;     /**< 累计丢弃的野值/不可观拍数（诊断用） */
    uint32_t update_count = 0;     /**< 累计采纳的观测拍数（诊断用） */
};

/**
 * @brief 用标称起飞质量初始化估计器
 * @param[out] est 估计器
 * @param[in]  p   机型参数（用 mass_kg / dry_mass_kg 作边界）
 * @param[in]  ep  估计器调参
 * @note  ★ 只在起飞前或上电时调用一次；飞行中重复调用会把已收敛的质量冲掉。
 */
inline void liquidRocketMassEstimateInit(LiquidRocketMassEstimator &est,
                                         const LiquidRocketHwParams &p,
                                         const LiquidRocketMassEstimatorParams &ep)
{
    if (!liquidRocketParamsValid(p))
    {
        est.initialized = false;
        return;
    }
    est.mass_kg = p.mass_kg;
    est.variance_kg2 = (ep.initial_variance_kg2 > 0.0f) ? ep.initial_variance_kg2 : 1.0f;
    est.initialized = true;
    est.last_observation_used = false;
    est.reject_count = 0u;
    est.update_count = 0u;
}

/**
 * @brief 一拍质量估计：先按 Isp 积分预测，再用比力观测做标量卡尔曼更新
 * @param[in,out] est          估计器（未初始化时函数内自动用标称值注入）
 * @param[in] thrust_n         本拍实际推力指令 [N]（不是油门%，是算出来的推力）
 * @param[in] accel_body_z_mps2 机体系 z 轴加速度计读数 [m/s²]（FRD，含重力，下为正）
 * @param[in] accel_bias_z     机体系 z 轴加表零偏估计 [m/s²]（EKF 给出，可传 0）
 * @param[in] dt_s             控制周期 [s]
 * @param[in] p                机型参数
 * @param[in] ep               估计器调参
 * @return true = 本拍采纳了观测（质量被修正）；false = 仅预测或整拍跳过
 * @note  ★ 推力为 0（关机/未点火）时只做预测不做观测：此时飞行器自由落体，
 *        比力≈0，除零会放大噪声；这种情况下质量本来也不该变。
 *        ★ 观测被采纳时，每拍修正量上限 = max_correction_ratio × 当前质量，
 *        避免标定误差大的推力模型把控制用质量一次性拽偏。
 */
inline bool liquidRocketMassEstimateStep(LiquidRocketMassEstimator &est,
                                         const float thrust_n,
                                         const float accel_body_z_mps2,
                                         const float accel_bias_z,
                                         const float dt_s,
                                         const LiquidRocketHwParams &p,
                                         const LiquidRocketMassEstimatorParams &ep)
{
    est.last_observation_used = false;
    if (!liquidRocketParamsValid(p) || !std::isfinite(dt_s) || dt_s <= 0.0f)
    {
        return false;
    }
    if (!est.initialized || !std::isfinite(est.mass_kg) || est.mass_kg <= 0.0f)
    {
        liquidRocketMassEstimateInit(est, p, ep);
    }

    // ---- 预测：按 Isp 积分推进（与 liquidRocketMassStep 同式，但不夹干重）----
    float m_pred = est.mass_kg;
    float var_pred = est.variance_kg2;
    if (std::isfinite(thrust_n) && thrust_n > 0.0f)
    {
        const float g0 = 9.80665f;
        const float mdot = thrust_n / (g0 * p.isp_s);
        m_pred -= mdot * dt_s;
    }
    if (m_pred < p.dry_mass_kg) m_pred = p.dry_mass_kg;
    var_pred += ((ep.process_noise_kg2_per_s > 0.0f) ? ep.process_noise_kg2_per_s : 0.0f) * dt_s;

    // ---- 观测：比力法 ----
    // 推力沿 −z_b；比力 f = T/m 沿推力轴，故 f_thrust = −(accel_z − bias_z)。
    bool used = false;
    if (std::isfinite(thrust_n) && thrust_n > 0.0f &&
        std::isfinite(accel_body_z_mps2))
    {
        const float bias = std::isfinite(accel_bias_z) ? accel_bias_z : 0.0f;
        const float f_thrust = -(accel_body_z_mps2 - bias);
        if (f_thrust >= ep.min_specific_force_mps2)
        {
            const float m_obs = thrust_n / f_thrust;
            const float dev_ratio =
                (m_pred > 1.0e-6f) ? std::fabs(m_obs - m_pred) / m_pred : 1.0f;
            const bool plausible = std::isfinite(m_obs) && m_obs >= p.dry_mass_kg &&
                                   m_obs <= p.mass_kg * 1.5f &&
                                   dev_ratio <= ep.outlier_ratio;
            if (plausible)
            {
                const float r = (ep.measurement_noise_kg2 > 0.0f)
                                    ? ep.measurement_noise_kg2
                                    : 1.0e-2f;
                const float k = var_pred / (var_pred + r);
                float m_new = m_pred + k * (m_obs - m_pred);
                // 每拍修正限幅（相对量），防止大步长/野值把控制用质量拽跳变
                const float max_step = ((ep.max_correction_ratio > 0.0f)
                                            ? ep.max_correction_ratio
                                            : 1.0f) *
                                       m_pred;
                const float dm = m_new - m_pred;
                if (dm > max_step) m_new = m_pred + max_step;
                if (dm < -max_step) m_new = m_pred - max_step;
                if (m_new < p.dry_mass_kg) m_new = p.dry_mass_kg;
                est.mass_kg = m_new;
                est.variance_kg2 = (1.0f - k) * var_pred;
                used = true;
                ++est.update_count;
            }
            else
            {
                ++est.reject_count;
            }
        }
        else
        {
            ++est.reject_count;
        }
    }
    else
    {
        ++est.reject_count;
    }

    if (!used)
    {
        est.mass_kg = m_pred;
        est.variance_kg2 = var_pred;
    }
    if (!std::isfinite(est.mass_kg) || est.mass_kg < p.dry_mass_kg)
    {
        // 数值兜底：任何非有限或越界都退回标称，绝不让坏值进控制
        est.mass_kg = p.mass_kg;
        est.variance_kg2 = ep.initial_variance_kg2;
        est.last_observation_used = false;
        return false;
    }
    est.last_observation_used = used;
    return used;
}

/**
 * @brief 取控制用质量：估计器有效用估计值，否则退回标称
 * @return 质量 [kg]
 * @note  ★ 这是控制层唯一应该读质量的地方；直接读 p.mass_kg 会让估计器形同虚设。
 */
inline float liquidRocketControlMass(const LiquidRocketMassEstimator &est,
                                     const LiquidRocketHwParams &p)
{
    if (est.initialized && std::isfinite(est.mass_kg) && est.mass_kg >= p.dry_mass_kg &&
        est.mass_kg <= p.mass_kg * 1.5f)
    {
        return est.mass_kg;
    }
    return p.mass_kg;
}

// ============================================================================
// ② 姿态权限评估
// ============================================================================

/** @brief 姿态权限评估结果 */
struct LiquidRocketAuthority
{
    float alpha_available_radps2 = 0.0f; /**< 满摆角可提供的角加速度 [rad/s²] */
    float ratio = 0.0f;                  /**< |α_指令| / α_可用（>1 即权限不足） */
    bool limited = false;                /**< 权限比超过告警阈值 */
    bool gimbal_saturated = false;       /**< 摆角已撞限幅 */
};

/**
 * @brief 评估当前推力下的姿态权限，并给出指令占用比例
 * @param[in] alpha_cmd_radps2 本轴角加速度指令 [rad/s²]
 * @param[in] thrust_n         本拍推力 [N]
 * @param[in] p                机型参数
 * @param[in] warn_ratio       告警阈值（如 0.85）
 * @return 权限评估
 * @formula α_avail = L·T·sin(δ_max)/I，δ_max = min(机械满偏, 软件上限)
 * @note  ★ 姿态权限与推力成正比：40% 油门时只剩 663 deg/s²（100% 时 1658）。
 *        权限比持续 >1 意味着姿态环已无法执行指令，应降级而不是继续积分。
 */
inline LiquidRocketAuthority liquidRocketAuthorityRatio(
    const float alpha_cmd_radps2, const float thrust_n,
    const LiquidRocketHwParams &p, const float warn_ratio = 0.85f)
{
    LiquidRocketAuthority out;
    if (!liquidRocketParamsValid(p) || !std::isfinite(thrust_n) || thrust_n <= 0.0f)
    {
        return out;
    }
    const float delta_max_rad = liquidRocketGimbalLimitDeg(p) * 0.017453292519943295f;
    const float inertia = p.inertia_kgm2[0];
    if (!std::isfinite(inertia) || inertia <= 0.0f)
    {
        return out;
    }
    out.alpha_available_radps2 = p.lever_m * thrust_n * std::sin(delta_max_rad) / inertia;
    if (!std::isfinite(out.alpha_available_radps2) || out.alpha_available_radps2 <= 0.0f)
    {
        return out;
    }
    const float mag = std::fabs(alpha_cmd_radps2);
    out.ratio = std::isfinite(mag) ? mag / out.alpha_available_radps2 : 0.0f;
    out.limited = out.ratio > warn_ratio;
    out.gimbal_saturated = out.ratio > 1.0f;
    return out;
}

// ============================================================================
// ③ 抗积分饱和
// ============================================================================

/**
 * @brief 按权限占用比例衰减姿态环积分累积系数
 * @param[in] authority_ratio 权限比（|α_指令|/α_可用）
 * @param[in] start_ratio     开始衰减的比例（如 0.8）
 * @return 0..1 的积分保留系数（1=正常积分，0=完全冻结）
 * @note  ★ 摆角接近限幅时继续积分只会加深饱和，退饱和要等误差反号，表现为
 *        "指令反了但不响应"。按比例冻结积分是标准做法，比硬截断平滑。
 *        ★ 只在正方向衰减：权限比越大系数越小，线性过渡到 0。
 */
inline float liquidRocketAntiWindupScale(const float authority_ratio,
                                         const float start_ratio = 0.8f)
{
    if (!std::isfinite(authority_ratio)) return 0.0f;
    const float start = (start_ratio > 0.0f) ? start_ratio : 0.8f;
    if (authority_ratio <= start) return 1.0f;
    if (authority_ratio >= 1.0f) return 0.0f;
    return (1.0f - authority_ratio) / (1.0f - start);
}

} // namespace bfs