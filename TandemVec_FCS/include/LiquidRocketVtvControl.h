/**
 * @file    LiquidRocketVtvControl.h
 * @module  固件/控制（液体火箭 VTVL 机型专用控制与输出映射）
 * @brief   摆座几何分解、推力联锁、舵机/RCS/阀门输出标定；纯函数、无硬件依赖
 * @details 本文件收敛"液体火箭机型层"里所有与具体构型绑定的换算，控制律和
 *          导航层不感知：
 *            ① 摆座几何：机体系 roll/pitch 修正角 → 两路摆座舵机目标角。
 *               Gimbal45 = 两推杆正交 45° 布置（源工程实飞构型的几何，
 *               先 √2/2 旋转再球面投影）；Direct = 两轴直连（新构型/台架）。
 *            ② 推力联锁：未解锁 / 未点火 / 大倾角 → 油门限幅而不是切断。
 *               火箭与多旋翼不同，切断推力会同时失去姿态权限，必须保留
 *               最低推力让摆座继续工作（源工程 45° 限油门语义）。
 *            ③ 输出标定：摆角/RCS 百分比/阀门百分比 → 舵机与执行器占空比，
 *               含机械零位补偿与硬限位。
 * @theory  力矩与推力几何：τ = L·T·sin δ ⇒ δ = asin(τ/(L·T))；
 *          45° 布置正交分解：gx = (sin δr − sin δp)/√2，gy = (sin δr + sin δp)/√2；
 *          球面投影：δ1 = asin(gy/cos δ2)，δ2 = asin(gx)。
 *          @ref THY-003 §3（控制分配）、CTL-003（机型解耦）、
 *               CTL-006（控制机型解耦契约与分配器）、
 *               源工程 VTVL_LiquidRocket_FC flight_control.cpp 的
 *               mix_and_output_commands()/controlTVCServos() 几何口径。
 * @frame  机体系 FRD（x=滚转轴、y=俯仰轴、z=推力轴，竖直构型 z 指地）；
 *         摆座角为相对箭体纵轴的机械转角，单位 deg
 * @units  deg、%、N、kg、kg·m²、s、N·m
 * @note   ★ 所有默认值为 MODEL-DEFAULT（源工程 16.5 kg 起飞质量 / 干重 13.5 kg /
 *          Tmax 200 N / Tmin 80 N / Isp 200 s），未做本机标定；几何符号须按
 *          CTL-008 §7 类标定流程逐舵核对后再上箭。
 *         ★ 本文件不写引脚、不读全局；引脚映射在 flight_control.cpp 的输出层。
 * @redline ① 未解锁或未点火时推力必须为 0；② 大倾角联锁只能限油门，不得切断
 *          摆座与 RCS；③ 摆角限幅取 min(机械满偏, 软件控制上限)。
 * @test    test_host/test_liquid_rocket_firmware.cpp（几何/联锁/输出映射）
 * @see     include/LiquidRocketAllocator.h、include/LiquidRocketModel.h、
 *          include/FlightCtrlParams.h、src/flight_control.cpp
 */
#ifndef BFS_LIQUID_ROCKET_VTV_CONTROL_H
#define BFS_LIQUID_ROCKET_VTV_CONTROL_H

#include <cmath>
#include <cstdint>

namespace bfs
{

/** @brief 摆座安装几何：决定修正角到两路舵机角的分解方式 */
enum class LiquidRocketNozzleFrame : uint8_t
{
    Direct = 0,   /**< 两轴直连：舵机 1 = 俯仰轴、舵机 2 = 滚转轴（台架/新构型） */
    Gimbal45 = 1, /**< 正交 45° 推杆布置：源工程实飞构型的几何 */
};

/**
 * @brief 液体火箭机型硬件与安全参数
 * @note  数值来自源工程 VTVL_LiquidRocket_FC（实飞构型）与 LiquidRocketModel 默认值：
 *        起飞质量 16.5 kg、干重 13.5 kg、推进剂 3.0 kg、Tmax 200 N、Tmin 80 N、
 *        Isp 200 s。力臂 0.50 m 与惯量三轴为模型估计值，未实测。
 */
struct LiquidRocketHwParams
{
    float mass_kg = 16.5f;              /**< 起飞总质量 [kg]（含推进剂） */
    float dry_mass_kg = 13.5f;          /**< 结构干重 [kg] */
    float propellant_kg = 3.0f;         /**< 初始推进剂 [kg] */
    float max_thrust_n = 200.0f;        /**< 发动机最大推力 [N] */
    float min_thrust_n = 80.0f;         /**< 稳定工作最小推力 [N]（节流下限） */
    float isp_s = 200.0f;               /**< 比冲 [s]（质量估计用） */
    float lever_m = 0.50f;              /**< 摆心到推力作用点力臂 [m] */
    float max_gimbal_deg = 15.0f;       /**< 摆座机械满偏角 [deg]（源工程舵机限幅） */
    float ctrl_gimbal_deg = 10.0f;      /**< 软件控制摆角上限 [deg]（保守飞行） */
    float rcs_moment_nm = 2.0f;         /**< 单侧 RCS 满行程滚转力矩 [N·m] */
    float inertia_kgm2[3] = {0.60f, 0.60f, 0.25f}; /**< Ixx/Iyy/Izz [kg·m²] */
    float attitude_limit_deg = 45.0f;   /**< 大倾角联锁阈值 [deg]（超限只限油门） */
    LiquidRocketNozzleFrame nozzle_frame = LiquidRocketNozzleFrame::Gimbal45;
    // ---- 摆座舵机输出标定（占空比 %，50% = 1500µs）----
    float nozzle_center_pct = 50.0f;    /**< 舵机中位 [%] */
    float nozzle_span_pct = 16.67f;     /**< 满摆角对应占空比增量 [%] */
    float nozzle_min_pct = 33.33f;      /**< 舵机占空比硬下限 [%] */
    float nozzle_max_pct = 66.66f;      /**< 舵机占空比硬上限 [%] */
    float nozzle_trim_pct[2] = {0.0f, 0.0f}; /**< 两路机械零位补偿 [%]（标定后填） */
    // ---- RCS 与主阀 ----
    float rcs_center_pct = 50.0f;       /**< RCS 中位 [%] */
    float rcs_span_pct = 50.0f;         /**< 满推力对应占空比增量 [%] */
    float valve_min_pct = 0.0f;         /**< 主阀最低开度 [%] */
    float valve_max_pct = 100.0f;       /**< 主阀最大开度 [%] */
    float dt_s = 0.005f;                /**< 控制周期 [s]（200 Hz） */
};

/** @brief 两路摆座舵机目标角 [deg] 与饱和标记 */
struct LiquidRocketNozzleAngles
{
    float servo1_deg = 0.0f;
    float servo2_deg = 0.0f;
    bool saturated = false;
    bool valid = false;
};

/** @brief 推力联锁结果：允许的油门区间与是否被大倾角限幅 */
struct LiquidRocketThrustLimits
{
    float min_pct = 0.0f;
    float max_pct = 0.0f;
    bool tilt_limited = false;
    bool enabled = false;
};

/** @brief 参数有效性：非有限、非正值、上下限倒置一律判非法 */
inline bool liquidRocketParamsValid(const LiquidRocketHwParams &p)
{
    const bool base =
        std::isfinite(p.mass_kg) && p.mass_kg > 0.0f &&
        std::isfinite(p.dry_mass_kg) && p.dry_mass_kg > 0.0f &&
        p.mass_kg >= p.dry_mass_kg &&
        std::isfinite(p.propellant_kg) && p.propellant_kg >= 0.0f &&
        std::isfinite(p.max_thrust_n) && p.max_thrust_n > 0.0f &&
        std::isfinite(p.min_thrust_n) && p.min_thrust_n >= 0.0f &&
        p.min_thrust_n < p.max_thrust_n &&
        std::isfinite(p.isp_s) && p.isp_s > 0.0f &&
        std::isfinite(p.lever_m) && p.lever_m > 0.0f &&
        std::isfinite(p.max_gimbal_deg) && p.max_gimbal_deg > 0.0f &&
        std::isfinite(p.ctrl_gimbal_deg) && p.ctrl_gimbal_deg > 0.0f &&
        std::isfinite(p.rcs_moment_nm) && p.rcs_moment_nm > 0.0f &&
        std::isfinite(p.attitude_limit_deg) && p.attitude_limit_deg > 0.0f &&
        std::isfinite(p.dt_s) && p.dt_s > 0.0f;
    if (!base)
    {
        return false;
    }
    for (int i = 0; i < 3; ++i)
    {
        if (!std::isfinite(p.inertia_kgm2[i]) || p.inertia_kgm2[i] <= 0.0f)
        {
            return false;
        }
    }
    return p.nozzle_min_pct <= p.nozzle_center_pct &&
           p.nozzle_center_pct <= p.nozzle_max_pct &&
           std::isfinite(p.nozzle_span_pct) && p.nozzle_span_pct >= 0.0f &&
           std::isfinite(p.rcs_center_pct) && std::isfinite(p.rcs_span_pct) &&
           p.valve_min_pct <= p.valve_max_pct;
}

/** @brief 摆角限幅：机械满偏与软件控制上限取更保守者 */
inline float liquidRocketGimbalLimitDeg(const LiquidRocketHwParams &p)
{
    return (p.ctrl_gimbal_deg < p.max_gimbal_deg) ? p.ctrl_gimbal_deg
                                                  : p.max_gimbal_deg;
}

/**
 * @brief 修正角 → 两路摆座舵机目标角
 * @param[in] roll_correction_deg  机体系滚转修正角 [deg]（右滚为正）
 * @param[in] pitch_correction_deg 机体系俯仰修正角 [deg]（抬头为正）
 * @param[in] p 机型参数（几何枚举与限幅）
 * @return 两路舵机角；输入非法时 valid=false 且输出回零
 * @formula Direct ：servo1 = pitch、servo2 = roll；
 *          Gimbal45：gx=(sin r − sin p)/√2、gy=(sin r + sin p)/√2、
 *                    servo2=asin(gx)、servo1=asin(gy/cos(servo2))
 * @note  Gimbal45 与源工程 flight_control.cpp 的 mix_and_output_commands()
 *        逐项一致（含 asin 参数钳位防 NaN）；限幅在投影之后执行。
 */
inline LiquidRocketNozzleAngles liquidRocketNozzleAngles(
    const float roll_correction_deg, const float pitch_correction_deg,
    const LiquidRocketHwParams &p)
{
    LiquidRocketNozzleAngles out;
    if (!std::isfinite(roll_correction_deg) ||
        !std::isfinite(pitch_correction_deg) || !liquidRocketParamsValid(p))
    {
        return out;
    }
    const float deg2rad = 0.017453292519943295f;
    const float rad2deg = 57.29577951308232f;
    const float limit_deg = liquidRocketGimbalLimitDeg(p);

    if (p.nozzle_frame == LiquidRocketNozzleFrame::Direct)
    {
        out.servo1_deg = pitch_correction_deg;
        out.servo2_deg = roll_correction_deg;
    }
    else
    {
        // 源工程口径：roll 分量取正、pitch 分量取负，再 45° 正交分解。
        const float roll_thrust = std::sin(roll_correction_deg * deg2rad);
        const float pitch_thrust = std::sin(-pitch_correction_deg * deg2rad);
        const float sqrt2_over_2 = 0.70710678f;
        float gimbal_x = (roll_thrust - pitch_thrust) * sqrt2_over_2;
        float gimbal_y = (roll_thrust + pitch_thrust) * sqrt2_over_2;
        // asin 参数必须 ∈ [-1,1]，否则 NaN 会传播到舵机输出（源工程 CRITICAL BUG FIX）
        gimbal_x = (gimbal_x < -1.0f) ? -1.0f : ((gimbal_x > 1.0f) ? 1.0f : gimbal_x);
        gimbal_y = (gimbal_y < -1.0f) ? -1.0f : ((gimbal_y > 1.0f) ? 1.0f : gimbal_y);
        out.servo2_deg = std::asin(gimbal_x) * rad2deg;
        float cos_s2 = std::cos(out.servo2_deg * deg2rad);
        if (std::fabs(cos_s2) < 1.0e-6f)
        {
            cos_s2 = 1.0e-6f;
        }
        float ratio = gimbal_y / cos_s2;
        ratio = (ratio < -1.0f) ? -1.0f : ((ratio > 1.0f) ? 1.0f : ratio);
        out.servo1_deg = std::asin(ratio) * rad2deg;
    }

    const bool sat1 = std::fabs(out.servo1_deg) > limit_deg;
    const bool sat2 = std::fabs(out.servo2_deg) > limit_deg;
    out.saturated = sat1 || sat2;
    out.servo1_deg = (out.servo1_deg < -limit_deg)
                         ? -limit_deg
                         : ((out.servo1_deg > limit_deg) ? limit_deg : out.servo1_deg);
    out.servo2_deg = (out.servo2_deg < -limit_deg)
                         ? -limit_deg
                         : ((out.servo2_deg > limit_deg) ? limit_deg : out.servo2_deg);
    out.valid = true;
    return out;
}

/**
 * @brief 推力联锁：未解锁/未点火归零，大倾角压到最低节气（保留摆座权限）
 * @param[in] throttle_pct 期望油门 [%]
 * @param[in] unlocked    解锁状态
 * @param[in] ignition_enabled 点火使能（PE6）
 * @param[in] tilt_from_up_deg 推力轴偏离天向的夹角 [deg]（acos|R33|）
 * @param[in] p 机型参数
 * @return 允许油门区间；enabled=false 时区间为 [0,0]
 * @note  与源工程混控末尾的大倾角保护同语义：超阈值只把油门压到 T_MIN，
 *        不切摆座/RCS，因为火箭失去推力等于失去全部姿态权限。
 */
inline LiquidRocketThrustLimits liquidRocketThrustLimits(
    const float throttle_pct, const bool unlocked, const bool ignition_enabled,
    const float tilt_from_up_deg, const LiquidRocketHwParams &p)
{
    LiquidRocketThrustLimits out;
    if (!liquidRocketParamsValid(p) || !std::isfinite(throttle_pct) ||
        !std::isfinite(tilt_from_up_deg))
    {
        return out;
    }
    if (!unlocked || !ignition_enabled)
    {
        out.min_pct = 0.0f;
        out.max_pct = 0.0f;
        out.enabled = false;
        return out;
    }
    const float min_pct = (p.min_thrust_n / p.max_thrust_n) * 100.0f;
    out.min_pct = 0.0f;
    out.max_pct = 100.0f;
    out.enabled = true;
    if (tilt_from_up_deg > p.attitude_limit_deg)
    {
        // 大倾角：只允许最低维持油门，摆座继续可用等待姿态恢复
        out.max_pct = min_pct;
        out.tilt_limited = true;
    }
    (void)throttle_pct;
    return out;
}

/** @brief 摆角 → 舵机占空比 [%]：中位 + 摆角×每度行程 + 零位补偿，再夹硬限位 */
inline float liquidRocketNozzlePct(const float angle_deg, const int channel,
                                   const LiquidRocketHwParams &p)
{
    if (!std::isfinite(angle_deg) || channel < 0 || channel > 1)
    {
        return p.nozzle_center_pct;
    }
    const float per_deg = p.nozzle_span_pct / liquidRocketGimbalLimitDeg(p);
    float pct = p.nozzle_center_pct + angle_deg * per_deg +
                p.nozzle_trim_pct[channel];
    pct = (pct < p.nozzle_min_pct) ? p.nozzle_min_pct
                                   : ((pct > p.nozzle_max_pct) ? p.nozzle_max_pct : pct);
    return pct;
}

/** @brief RCS 单侧推力 [%] → 占空比 [%]，夹 0–100 */
inline float liquidRocketRcsPct(const float thrust_pct)
{
    if (!std::isfinite(thrust_pct))
    {
        return 50.0f;
    }
    const float v = thrust_pct;
    return (v < 0.0f) ? 0.0f : ((v > 100.0f) ? 100.0f : v);
}

/** @brief 主阀开度 [%] → 占空比 [%]，按机型上下限夹取 */
inline float liquidRocketValvePct(const float valve_pct,
                                  const LiquidRocketHwParams &p)
{
    if (!std::isfinite(valve_pct))
    {
        return p.valve_min_pct;
    }
    return (valve_pct < p.valve_min_pct)
               ? p.valve_min_pct
               : ((valve_pct > p.valve_max_pct) ? p.valve_max_pct : valve_pct);
}

/**
 * @brief 质量随时间线性消耗（Isp 积分口径），下限为干重
 * @formula m(t+dt) = max(m_dry, m − T·dt/(g0·Isp))
 * @note  g0 用标准重力 9.80665（Isp 定义值），不是当地重力。
 */
inline float liquidRocketMassStep(const float mass_kg, const float thrust_n,
                                  const float dt_s, const LiquidRocketHwParams &p)
{
    if (!std::isfinite(mass_kg) || !std::isfinite(thrust_n) ||
        !std::isfinite(dt_s) || dt_s <= 0.0f || !liquidRocketParamsValid(p) ||
        thrust_n <= 0.0f)
    {
        return mass_kg;
    }
    const float g0 = 9.80665f;
    const float mdot = thrust_n / (g0 * p.isp_s);
    float m = mass_kg - mdot * dt_s;
    return (m < p.dry_mass_kg) ? p.dry_mass_kg : m;
}

// ============================================================================
// 实飞构型分配器：两路 45° 摆座（roll+pitch）+ 两路偏航差动舵
// ----------------------------------------------------------------------------
// 源工程 VTVL_LiquidRocket_FC 的实飞执行器拓扑：
//   SERVO1/SERVO2 = TVC 摆座（正交 45° 推杆，合力矩同时产生 roll 与 pitch）
//   SERVO3/SERVO4 = 偏航差动舵（一正一反，单侧出力产生 yaw 力矩）
//   SERVO7        = 主阀 / 发动机油门
// 控制层给的是机体系三轴角加速度 α，本分配器按 τ = I·α 反解：
//   δroll  = asin(τx/(L·T))、δpitch = asin(τy/(L·T))（推力不足时归中）
//   u_yaw  = τz/M_yaw（|u|≤1，单侧舵机出力）
// 再做 45° 几何分解得到两路摆座舵机角（见 liquidRocketNozzleAngles）。
// ============================================================================

/** @brief 实飞构型分配器的附加参数（偏航舵与饱和位） */
struct LiquidRocketVtvAllocParams
{
    float yaw_moment_nm = 2.0f;   /**< 偏航差动舵满行程力矩 [N·m]（MODEL-DEFAULT） */
    float yaw_trim_pct = 0.0f;    /**< 偏航舵中位配平 [%]（抵消发动机反扭矩） */
};

/** @brief 分配输入：α + 油门/推力估计 */
struct LiquidRocketVtvAllocInput
{
    float alpha_body_radps2[3] = {0.0f, 0.0f, 0.0f};
    float gyro_body_radps[3] = {0.0f, 0.0f, 0.0f};
    float throttle_pct = 0.0f;
    float thrust_estimate_n = 0.0f;   /**< ≤0 时按 throttle×Tmax 估计 */
    bool compensate_rate_coupling = false;
};

/** @brief 分配输出：两路摆座角、两路偏航舵、阀门、力矩诊断 */
struct LiquidRocketVtvAllocOutput
{
    bool valid = false;
    float servo1_deg = 0.0f;
    float servo2_deg = 0.0f;
    float yaw_servo1_pct = 0.0f;
    float yaw_servo2_pct = 0.0f;
    float valve_pct = 0.0f;
    float thrust_used_n = 0.0f;
    float torque_requested_nm[3] = {0.0f, 0.0f, 0.0f};
    float torque_achieved_nm[3] = {0.0f, 0.0f, 0.0f};
    float torque_residual_nm = 0.0f;
    uint16_t sat_mask = 0u;
    bool gimbal_available = false;
};

/** @brief 饱和位（与 ControlContracts 的 kSat* 位序对齐，避免跨头文件依赖） */
enum LiquidRocketSatBits : uint16_t
{
    kLrSatRoll = 1u << 0,
    kLrSatPitch = 1u << 1,
    kLrSatYaw = 1u << 2,
    kLrSatGimbal = 1u << 13,
    kLrSatLowThrust = 1u << 6,
    kLrSatInvalid = 1u << 8,
};

/**
 * @brief 实飞构型三轴分配
 * @param[in] in α（机体系 FRD）、油门、推力估计
 * @param[in] p 机型参数
 * @param[in] ap 偏航舵与配平参数
 * @return 摆座两路角度、偏航两路百分比、阀门百分比
 * @formula τ=I·α；δ=asin(τ/(L·T))；u=τz/M_yaw；摆座 45° 分解
 * @note  输入非法时 valid=false 且全部输出回零（安全方向：不动作）。
 *        α 超过物理权限时按权限钳位并置饱和位，不放大指令。
 */
inline LiquidRocketVtvAllocOutput allocateLiquidRocketVtv(
    const LiquidRocketVtvAllocInput &in, const LiquidRocketHwParams &p,
    const LiquidRocketVtvAllocParams &ap)
{
    LiquidRocketVtvAllocOutput out;
    for (int i = 0; i < 3; ++i)
    {
        if (!std::isfinite(in.alpha_body_radps2[i]) ||
            !std::isfinite(in.gyro_body_radps[i]) ||
            !std::isfinite(p.inertia_kgm2[i]) || p.inertia_kgm2[i] <= 0.0f)
        {
            out.sat_mask |= kLrSatInvalid;
            return out;
        }
    }
    if (!liquidRocketParamsValid(p) || !std::isfinite(in.throttle_pct) ||
        !std::isfinite(in.thrust_estimate_n) ||
        !std::isfinite(ap.yaw_moment_nm) || ap.yaw_moment_nm <= 0.0f)
    {
        out.sat_mask |= kLrSatInvalid;
        return out;
    }

    const float deg2rad = 0.017453292519943295f;
    const float throttle = (in.throttle_pct < 0.0f)
                               ? 0.0f
                               : ((in.throttle_pct > 100.0f) ? 100.0f : in.throttle_pct);
    const float thrust =
        (in.thrust_estimate_n > 0.0f)
            ? ((in.thrust_estimate_n > p.max_thrust_n) ? p.max_thrust_n
                                                       : in.thrust_estimate_n)
            : throttle * 0.01f * p.max_thrust_n;
    out.thrust_used_n = thrust;
    out.valve_pct = liquidRocketValvePct(throttle, p);

    // τ = I·α（+ 可选陀螺耦合前馈）
    float tau[3];
    for (int i = 0; i < 3; ++i)
    {
        tau[i] = p.inertia_kgm2[i] * in.alpha_body_radps2[i];
        out.torque_requested_nm[i] = tau[i];
    }
    if (in.compensate_rate_coupling)
    {
        const float wx = in.gyro_body_radps[0];
        const float wy = in.gyro_body_radps[1];
        const float wz = in.gyro_body_radps[2];
        const float ix = p.inertia_kgm2[0];
        const float iy = p.inertia_kgm2[1];
        const float iz = p.inertia_kgm2[2];
        tau[0] += wy * iz * wz - wz * iy * wy;
        tau[1] += wz * ix * wx - wx * iz * wz;
        tau[2] += wx * iy * wy - wy * ix * wx;
    }

    // 摆座可用性：推力低于门限时摆座无力矩权限，归中但保留下游联锁
    const float authority = p.lever_m * thrust;
    const float min_authority = p.lever_m * p.min_thrust_n * 0.5f;
    out.gimbal_available = authority > min_authority;
    const float limit_deg = liquidRocketGimbalLimitDeg(p);
    const float sin_limit = std::sin(limit_deg * deg2rad);

    float roll_correction_deg = 0.0f;
    float pitch_correction_deg = 0.0f;
    if (out.gimbal_available)
    {
        const float sy = tau[1] / authority;
        const float sx = tau[0] / authority;
        if (std::fabs(sy) > sin_limit || std::fabs(sx) > sin_limit)
        {
            out.sat_mask |= kLrSatGimbal;
        }
        pitch_correction_deg =
            std::asin((sy > sin_limit) ? sin_limit
                                       : ((sy < -sin_limit) ? -sin_limit : sy)) /
            deg2rad;
        roll_correction_deg =
            std::asin((sx > sin_limit) ? sin_limit
                                       : ((sx < -sin_limit) ? -sin_limit : sx)) /
            deg2rad;
    }
    else
    {
        out.sat_mask |= kLrSatLowThrust;
    }

    // 45° 几何分解（含软件摆角限幅）
    const LiquidRocketNozzleAngles angles =
        liquidRocketNozzleAngles(roll_correction_deg, pitch_correction_deg, p);
    if (!angles.valid)
    {
        out.sat_mask |= kLrSatInvalid;
        return out;
    }
    if (angles.saturated)
    {
        out.sat_mask |= kLrSatGimbal;
    }
    out.servo1_deg = angles.servo1_deg;
    out.servo2_deg = angles.servo2_deg;

    // 偏航差动舵：τz/M_yaw → 单侧出力（一正一反）
    float u = tau[2] / ap.yaw_moment_nm;
    if (u > 1.0f)
    {
        u = 1.0f;
        out.sat_mask |= kLrSatYaw;
    }
    else if (u < -1.0f)
    {
        u = -1.0f;
        out.sat_mask |= kLrSatYaw;
    }
    if (u >= 0.0f)
    {
        out.yaw_servo1_pct = (u + ap.yaw_trim_pct) * 100.0f;
        out.yaw_servo2_pct = 0.0f;
    }
    else
    {
        out.yaw_servo1_pct = 0.0f;
        out.yaw_servo2_pct = (-u + ap.yaw_trim_pct) * 100.0f;
    }
    out.yaw_servo1_pct = (out.yaw_servo1_pct < 0.0f)
                             ? 0.0f
                             : ((out.yaw_servo1_pct > 100.0f) ? 100.0f
                                                              : out.yaw_servo1_pct);
    out.yaw_servo2_pct = (out.yaw_servo2_pct < 0.0f)
                             ? 0.0f
                             : ((out.yaw_servo2_pct > 100.0f) ? 100.0f
                                                              : out.yaw_servo2_pct);

    // 实际力矩与残差（诊断用）：把限幅后的两路角度按 45° 逆变换还原成
    // roll/pitch 分量。注意源工程 pitch 分量取负号（sin(−δp)），逆变换
    // 得到的是 sin(−δp)，还原 pitch 时再取一次负。
    const float s2 = std::sin(out.servo2_deg * deg2rad);
    const float c2 = std::cos(out.servo2_deg * deg2rad);
    const float gy = std::sin(out.servo1_deg * deg2rad) * c2;
    const float gx = s2;
    const float sqrt2_over_2 = 0.70710678f;
    const float sin_roll_out = (gx + gy) * sqrt2_over_2;
    const float neg_sin_pitch_out = (gy - gx) * sqrt2_over_2;
    out.torque_achieved_nm[0] =
        out.gimbal_available ? authority * sin_roll_out : 0.0f;
    out.torque_achieved_nm[1] =
        out.gimbal_available ? -authority * neg_sin_pitch_out : 0.0f;
    out.torque_achieved_nm[2] = ap.yaw_moment_nm * u;

    float residual = 0.0f;
    for (int i = 0; i < 3; ++i)
    {
        const float d = std::fabs(out.torque_requested_nm[i] -
                                  out.torque_achieved_nm[i]);
        if (d > residual)
        {
            residual = d;
        }
    }
    out.torque_residual_nm = residual;
    out.valid = true;
    return out;
}

} // namespace bfs

#endif // BFS_LIQUID_ROCKET_VTV_CONTROL_H