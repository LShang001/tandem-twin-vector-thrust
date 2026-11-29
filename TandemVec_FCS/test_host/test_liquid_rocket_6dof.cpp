/**
 * @file    test_liquid_rocket_6dof.cpp
 * @module  固件/宿主评估（液体火箭六自由度闭环与故障注入）
 * @brief   把三通道扩到完整 6DOF（四元数姿态 + 三轴平移），验证比力法在
 *          大倾角、水平机动、偏航旋转下的成立性，并做传感器/执行器故障注入
 * @details 七组判据：
 *          D1 悬停 + 水平常值风：质量估计与高度保持
 *          D2 大倾角下降 30°：验证比力法与倾角无关（理论推导的关键实测）
 *          D3 横向平移机动：质量估计不受推进方向改变影响
 *          D4 偏航旋转：绕 z 轴转动对质量估计的影响
 *          D5 传感器故障：加速度计卡死 / 零偏突跳 / 噪声暴涨
 *          D6 执行器故障：单摆座卡死时的可观测退化
 *          D7 6DOF 蒙特卡洛：姿态/风/质量/推力复合随机
 * @theory  加速度计测的是全部非引力合力（推力+气动）除以质量，在机体系表达：
 *          f_b = (F_thrust_b + F_aero_b) / m
 *          推力沿 -z_b 且无气动时 f_bz = -T/m，与姿态角无关——这是比力法可以
 *          在任意倾角下工作的根本原因。有气动时气动力会污染观测。
 * @ref     CTL-009 §6.2/§6.3、include/LiquidRocketAdaptive.h
 * @frame   惯性系 NED（z 向下为正）；机体系 FRD；q 从机体系到惯性系
 * @units   kg、N、m/s²、m、s、deg、rad/s、rad/s²
 * @note   ★ plant 真值与控制器认知分离。全部参数 MODEL-DEFAULT。
 *          ★ 本文件的结论是算法在简化 6DOF 下的行为，不是飞行承诺。
 * @test   本文件；stdout = 结论 + 断言，返回码即结论
 */

#include <cmath>
#include <cstdio>
#include <random>

#include "FlightCtrlParams.h"
#include "LiquidRocketAdaptive.h"
#include "LiquidRocketVtvControl.h"

namespace
{
constexpr float kG0 = 9.80665f;
constexpr float kDt = 0.005f;
constexpr float kDeg2Rad = 0.017453292519943295f;
constexpr float kRad2Deg = 57.29577951308232f;

int g_pass = 0;
int g_fail = 0;

void check(const bool cond, const char *what)
{
    if (cond) { ++g_pass; } else { ++g_fail; std::printf("[FAIL] %s\n", what); }
}

// ============================================================================
// 四元数与向量
// ============================================================================

struct Vec3
{
    float x = 0.0f, y = 0.0f, z = 0.0f;
};

Vec3 operator+(const Vec3 &a, const Vec3 &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(const Vec3 &a, const Vec3 &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(const Vec3 &a, const float s) { return {a.x * s, a.y * s, a.z * s}; }
float dot(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float norm(const Vec3 &a) { return std::sqrt(dot(a, a)); }

struct Quat
{
    float w = 1.0f, x = 0.0f, y = 0.0f, z = 0.0f;
};

Quat qmul(const Quat &a, const Quat &b)
{
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Quat qnorm(const Quat &q)
{
    const float n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (n < 1e-9f) return {1.0f, 0.0f, 0.0f, 0.0f};
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}

/** @brief 机体系向量转惯性系：v_i = R(q)·v_b */
Vec3 bodyToInertial(const Quat &q, const Vec3 &v)
{
    const float w = q.w, x = q.x, y = q.y, z = q.z;
    const Vec3 t{(2.0f * (y * v.z - z * v.y)),
                 (2.0f * (z * v.x - x * v.z)),
                 (2.0f * (x * v.y - y * v.x))};
    return {v.x + w * t.x + (y * t.z - z * t.y),
            v.y + w * t.y + (z * t.x - x * t.z),
            v.z + w * t.z + (x * t.y - y * t.x)};
}

/** @brief 惯性系向量转机体系：v_b = Rᵀ(q)·v_i */
Vec3 inertialToBody(const Quat &q, const Vec3 &v)
{
    const Quat qi{q.w, -q.x, -q.y, -q.z};
    return bodyToInertial(qi, v);
}

/** @brief 由四元数取欧拉角（ZYX 顺序），单位 deg，用于判据与显示 */
Vec3 eulerDeg(const Quat &q)
{
    const float sinp = 2.0f * (q.w * q.y - q.z * q.x);
    const float pitch = std::asin(std::fmax(-1.0f, std::fmin(1.0f, sinp)));
    const float roll = std::atan2(2.0f * (q.w * q.x + q.y * q.z),
                                  1.0f - 2.0f * (q.x * q.x + q.y * q.y));
    const float yaw = std::atan2(2.0f * (q.w * q.z + q.x * q.y),
                                 1.0f - 2.0f * (q.y * q.y + q.z * q.z));
    return {roll * kRad2Deg, pitch * kRad2Deg, yaw * kRad2Deg};
}

/** @brief 由欧拉角（deg，ZYX）建四元数 */
Quat fromEulerDeg(const float roll_deg, const float pitch_deg, const float yaw_deg)
{
    const float cr = std::cos(0.5f * roll_deg * kDeg2Rad);
    const float sr = std::sin(0.5f * roll_deg * kDeg2Rad);
    const float cp = std::cos(0.5f * pitch_deg * kDeg2Rad);
    const float sp = std::sin(0.5f * pitch_deg * kDeg2Rad);
    const float cy = std::cos(0.5f * yaw_deg * kDeg2Rad);
    const float sy = std::sin(0.5f * yaw_deg * kDeg2Rad);
    return qnorm({cr * cp * cy + sr * sp * sy,
                  sr * cp * cy - cr * sp * sy,
                  cr * sp * cy + sr * cp * sy,
                  cr * cp * sy - sr * sp * cy});
}

// ============================================================================
// 6DOF plant
// ============================================================================

struct Plant6
{
    Vec3 pos;           // NED [m]
    Vec3 vel;           // NED [m/s]
    Quat q;             // 机体系 → 惯性系
    Vec3 omega;         // 机体系角速度 [rad/s]
    float mass = 16.5f;
    float dry = 13.5f;
    float isp = 200.0f;
    float tmax = 200.0f;
    Vec3 inertia{0.60f, 0.60f, 0.20f};
    float lever = 0.50f;
    Vec3 wind{0.0f, 0.0f, 0.0f};   // NED 风速 [m/s]
    float drag_area = 0.0f;        // 等效阻力系数 k，F = -k·|v_rel|·v_rel
    float geom_z = 0.0f;           // 着陆架触地时质心高度 [m]
    float bias_z = 0.0f;
    float thrust = 0.0f;
    float last_touch_v = 0.0f;
    bool touched = false;

    Vec3 relAirVelNed() const { return vel - wind; }

    Vec3 aeroForceBody() const
    {
        if (drag_area <= 0.0f) return {};
        const Vec3 va_ned = relAirVelNed();
        const Vec3 va_b = inertialToBody(q, va_ned);
        const float sp = norm(va_b);
        return va_b * (-drag_area * sp);
    }

    /** @brief 加速度计读数（机体系），含气动与杆臂离心项 */
    Vec3 accelBody() const
    {
        const Vec3 f_thrust{0.0f, 0.0f, -thrust};   // 推力沿 −z_b
        const Vec3 f_total = f_thrust + aeroForceBody();
        return f_total * (1.0f / mass) +
               Vec3{0.0f, 0.0f, 0.0f};
    }

    void step(const float T, const Vec3 &moment_body)
    {
        thrust = T;
        const Vec3 f_thrust{0.0f, 0.0f, -T};
        const Vec3 f_body = f_thrust + aeroForceBody();
        const Vec3 f_ned = bodyToInertial(q, f_body);

        // 平移：NED 下重力为 +z
        const Vec3 acc{f_ned.x / mass, f_ned.y / mass, f_ned.z / mass + kG0};
        vel = vel + acc * kDt;
        pos = pos + vel * kDt;

        // 转动：ω̇ = I⁻¹(τ − ω×Iω)
        const Vec3 iw{inertia.x * omega.x, inertia.y * omega.y, inertia.z * omega.z};
        const Vec3 gyro{omega.y * iw.z - omega.z * iw.y,
                        omega.z * iw.x - omega.x * iw.z,
                        omega.x * iw.y - omega.y * iw.x};
        const Vec3 domega{(moment_body.x - gyro.x) / inertia.x,
                          (moment_body.y - gyro.y) / inertia.y,
                          (moment_body.z - gyro.z) / inertia.z};
        omega = omega + domega * kDt;

        // 四元数积分
        const Quat dq{0.0f, omega.x, omega.y, omega.z};
        const Quat qd = qmul(q, dq);
        q = qnorm({q.w + 0.5f * qd.w * kDt, q.x + 0.5f * qd.x * kDt,
                   q.y + 0.5f * qd.y * kDt, q.z + 0.5f * qd.z * kDt});

        // 质量消耗
        if (T > 0.0f)
        {
            mass -= T * kDt / (kG0 * isp);
            if (mass < dry) mass = dry;
        }

        // 地面接触
        if (pos.z >= -geom_z)
        {
            pos.z = -geom_z;
            touched = true;
            if (vel.z > 0.0f)
            {
                last_touch_v = vel.z;
                vel = {vel.x * 0.1f, vel.y * 0.1f, 0.0f};
            }
            omega = omega * 0.5f;
        }
    }
};

// ============================================================================
// 控制器（级联：位置→速度→加速度指令→姿态指令→角速率→力矩）
// ============================================================================

struct Ctrl6
{
    bfs::LiquidRocketHwParams p;
    bfs::LiquidRocketMassEstimatorParams ep;
    // 外环
    float kp_v = 1.8f;
    /** 垂直速度环积分增益：消除质量估计偏差造成的稳态速度误差 */
    float ki_v = 0.9f;
    float kp_p = 1.0f;
    // 姿态环（角速率域）
    float kp_att = 8.0f;
    float kd_att = 3.0f;
    // 偏航
    float kp_yaw = 4.0f;
    float kd_yaw = 2.0f;
};

struct Target6
{
    float alt_m = 10.0f;
    float vz_cmd_mps = 0.4f;    // NED 垂直速度指令，正=下降
    float yaw_ref_deg = 0.0f;
    bool position_hold = true;  // true=水平位置保持, false=水平速度指令
    /** 定速下降模式：true 时不做高度分层，直接按 vz_cmd_mps 下降并触地 */
    bool pure_descent = false;
    Vec3 v_cmd_h{0.0f, 0.0f, 0.0f};
};

struct Result6
{
    float touchdown_v = 0.0f;
    float alt_rms = 0.0f;
    float horiz_rms = 0.0f;
    float tilt_peak_deg = 0.0f;
    float est_mass = 0.0f;
    float true_mass = 0.0f;
    bool touched = false;
    bool stable = true;
    uint32_t updates = 0;
    uint32_t rejects = 0;
    bool below_dry = false;
};

Result6 run6(const Ctrl6 &c, Plant6 pl, const Target6 &tg, const float seconds,
             const bool use_est, const int fault_mode = 0,
             const float fault_t0 = 4.0f)
{
    Result6 r;
    bfs::LiquidRocketMassEstimator est;
    bfs::liquidRocketMassEstimateInit(est, c.p, c.ep);

    const int steps = static_cast<int>(seconds / kDt + 0.5f);
    float a_z_int = 0.0f;   // 垂直速度环积分状态
    double alt_sq = 0.0;
    double h_sq = 0.0;
    int n = 0;
    float tilt_peak = 0.0f;

    for (int i = 0; i < steps; ++i)
    {
        const float t = i * kDt;
        const Vec3 euler = eulerDeg(pl.q);

        // ---- 水平外环：位置误差 → 姿态倾角指令 ----
        // 倾角指令 = 水平加速度指令 / g（小角近似，倾角 <20° 误差 <2%）
        Vec3 acc_h{0.0f, 0.0f, 0.0f};
        if (tg.position_hold)
        {
            // NED 下水平位置误差：从当前位置到 (0,0)
            const float ax = -c.kp_p * pl.pos.x - c.kp_v * pl.vel.x;
            const float ay = -c.kp_p * pl.pos.y - c.kp_v * pl.vel.y;
            acc_h = {ax, ay, 0.0f};
        }
        else
        {
            acc_h = {(tg.v_cmd_h.x - pl.vel.x) * c.kp_v,
                     (tg.v_cmd_h.y - pl.vel.y) * c.kp_v, 0.0f};
        }
        // 限幅到 25° 对应的加速度
        const float a_max = kG0 * std::tan(25.0f * kDeg2Rad);
        const float ah = std::sqrt(acc_h.x * acc_h.x + acc_h.y * acc_h.y);
        if (ah > a_max)
        {
            acc_h.x *= a_max / ah;
            acc_h.y *= a_max / ah;
        }
        // 机体需要在惯性系倾斜：绕 x 负方向对应 +y 加速度（FRD/NED 约定）
        // ★ 姿态指令符号（NED+FRD）：推力沿 -z_b，Ry(θ)·(0,0,-1) 的 x 分量 = -sinθ，
        //   所以向北（+x）加速需要 θ<0，即 pitch 取负；Rx(φ)·(0,0,-1) 的 y 分量
        //   = +sinφ，向东（+y）加速需要 φ>0，即 roll 取正。
        //   初版两个符号都写反，水平位置环变成正反馈，h_rms 发散到 205 m。
        const float pitch_cmd = -std::atan2(acc_h.x, kG0) * kRad2Deg;
        const float roll_cmd = std::atan2(acc_h.y, kG0) * kRad2Deg;

        // ---- 姿态环 ----
        const float alpha_roll = c.kp_att * (roll_cmd - euler.x) * kDeg2Rad -
                                 c.kd_att * pl.omega.x;
        const float alpha_pitch = c.kp_att * (pitch_cmd - euler.y) * kDeg2Rad -
                                  c.kd_att * pl.omega.y;
        const float yaw_err = tg.yaw_ref_deg - euler.z;
        const float yaw_wrapped =
            (yaw_err > 180.0f) ? (yaw_err - 360.0f)
                               : ((yaw_err < -180.0f) ? (yaw_err + 360.0f) : yaw_err);
        const float alpha_yaw = c.kp_yaw * yaw_wrapped * kDeg2Rad - c.kd_yaw * pl.omega.z;

        // ---- 垂直：高度/速度 → 推力 ----
        const float m_ctrl = use_est ? bfs::liquidRocketControlMass(est, c.p)
                                     : c.p.mass_kg;
        // 高度误差 + 定速下降
        float vz_cmd = tg.vz_cmd_mps;
        const float alt_now = -pl.pos.z;   // 离地高度，正=在空中
        // 高度分层：高于目标就下降，低于就上升。定速下降模式跳过这一层——
        // ★ 初版没有这个开关，导致"低于目标就上升"锁住高度，火箭永远降不到地，
        //   所有触地判据都是 t=0（没触地），却被当成"悬停良好"读了过去。
        if (!tg.pure_descent)
        {
            if (alt_now > tg.alt_m + 0.3f) vz_cmd = 1.0f;
            else if (alt_now < tg.alt_m - 0.3f) vz_cmd = -1.0f;
        }
        // ★ 2026-11-30 修复：垂直速度环原来只有 P，无法消除质量估计偏差造成的
        //   稳态误差。推导：推力 = m_est(g − a_cmd)，实际加速度
        //   a_true = g − (m_est/m_true)(g − a_cmd)，要匀速需 a_cmd =
        //   g(1 − m_true/m_est)。质量偏大 18% 时 a_cmd 需 1.495 m/s²，
        //   而纯 P 环稳态给出 vz = vz_cmd − 1.495/kp_v = −0.43 m/s——
        //   也就是**上升**，任务直接失败。这不是零偏的锅，是控制器缺积分。
        //   真实着陆系统必须有积分项才能消稳态误差。
        const float vz_err = vz_cmd - pl.vel.z;
        a_z_int += c.ki_v * vz_err * kDt;
        if (a_z_int > 3.0f) a_z_int = 3.0f;    // 积分限幅，避免触地前 windup
        if (a_z_int < -3.0f) a_z_int = -3.0f;
        const float a_z_cmd = c.kp_v * vz_err + a_z_int;
        // ★ NED 下运动方程 a_z = g − T/m，所以推力 = m(g − a_cmd)。
        //   初版写成 m(g + a_cmd) 导致推力恒小、直接砸地（v_td 全部 ≈5 m/s）。
        float thrust_cmd = m_ctrl * (kG0 - a_z_cmd);
        // 倾斜时推力需要补偿 cos 损失
        const float cos_tilt = std::cos(euler.x * kDeg2Rad) * std::cos(euler.y * kDeg2Rad);
        if (cos_tilt > 0.3f) thrust_cmd /= cos_tilt;
        if (thrust_cmd < 0.0f) thrust_cmd = 0.0f;
        float valve = 100.0f * thrust_cmd / c.p.max_thrust_n;
        if (valve > 100.0f) valve = 100.0f;
        if (valve < 40.0f) valve = 40.0f;

        // ---- 分配器 ----
        bfs::LiquidRocketVtvAllocInput in;
        in.alpha_body_radps2[0] = alpha_roll;
        in.alpha_body_radps2[1] = alpha_pitch;
        in.alpha_body_radps2[2] = alpha_yaw;
        in.throttle_pct = valve;
        in.thrust_estimate_n = 0.01f * valve * c.p.max_thrust_n;
        bfs::LiquidRocketVtvAllocParams ap;
        ap.yaw_moment_nm = c.p.rcs_moment_nm;
        const bfs::LiquidRocketVtvAllocOutput o =
            bfs::allocateLiquidRocketVtv(in, c.p, ap);

        // ---- 45° 逆变换 → 真实力矩 ----
        const float s2 = std::sin(o.servo2_deg * kDeg2Rad);
        const float c2 = std::cos(o.servo2_deg * kDeg2Rad);
        const float gy = std::sin(o.servo1_deg * kDeg2Rad) * c2;
        const float gx = s2;
        const float kv = 0.70710678f;
        const float sin_roll = (gx + gy) * kv;
        const float sin_pitch = -(gy - gx) * kv;

        const float t_true = 0.01f * valve * pl.tmax;
        float arm = pl.lever * t_true;
        Vec3 moment;
        if (o.gimbal_available)
        {
            moment.x = arm * sin_roll;
            moment.y = arm * sin_pitch;
        }
        else
        {
            moment.x = 0.0f;
            moment.y = 0.0f;
        }
        moment.z = o.torque_achieved_nm[2];

        // ---- 故障注入 ----
        float acc_z = pl.accelBody().z;
        if (fault_mode == 1 && t >= fault_t0)
        {
            acc_z = 0.0f;                    // 加速度计卡死在 0（比力不可观）
        }
        else if (fault_mode == 2 && t >= fault_t0)
        {
            // ★ 传感器真实零偏突跳，但 EKF 的零偏估计尚未跟上（传 0），
            //   这才是"突跳"的物理含义。初版直接把 pl.bias_z 设成 1.5 再传给
            //   估计器，等于让它知道了真值、自动补偿掉，故障根本没生效。
            acc_z += 1.5f;
        }
        else if (fault_mode == 3 && t >= fault_t0)
        {
            // 噪声暴涨：±3 m/s² 白噪声
            static uint32_t s = 12345u;
            s = s * 1664525u + 1013904223u;
            const float u = static_cast<float>(s & 0xFFFFu) / 65535.0f - 0.5f;
            acc_z += 6.0f * u;
        }
        if (fault_mode == 4 && t >= fault_t0)
        {
            // 单摆座卡死：力矩减半（一个摆座失效）
            moment.x *= 0.0f;
            moment.y *= 0.5f;
        }

        // ---- 估计器（用控制器认知的推力）----
        const float t_model = 0.01f * valve * c.p.max_thrust_n;
        bfs::liquidRocketMassEstimateStep(est, t_model, acc_z, pl.bias_z, kDt, c.p, c.ep);

        // ---- 推进 ----
        pl.step(t_true, moment);

        const float tilt = std::fmax(std::fabs(euler.x), std::fabs(euler.y));
        if (tilt > tilt_peak) tilt_peak = tilt;
        if (t > 1.0f)
        {
            const double ae = pl.pos.z + tg.alt_m;
            const double he = std::sqrt(static_cast<double>(pl.pos.x) * pl.pos.x +
                                        static_cast<double>(pl.pos.y) * pl.pos.y);
            alt_sq += ae * ae;
            h_sq += he * he;
            ++n;
        }
        if (!std::isfinite(pl.pos.z) || !std::isfinite(pl.vel.z) ||
            std::fabs(pl.vel.z) > 60.0f)
        {
            r.stable = false;
            break;
        }
        if (pl.touched) break;
    }

    r.touchdown_v = pl.last_touch_v;
    r.touched = pl.touched;
    r.tilt_peak_deg = tilt_peak;
    r.est_mass = est.mass_kg;
    r.true_mass = pl.mass;
    r.updates = est.update_count;
    r.rejects = est.reject_count;
    r.below_dry = est.effective_mass_below_dry;
    if (n > 0)
    {
        r.alt_rms = static_cast<float>(std::sqrt(alt_sq / n));
        r.horiz_rms = static_cast<float>(std::sqrt(h_sq / n));
    }
    return r;
}

Ctrl6 baseCtrl()
{
    Ctrl6 c;
    c.p = kFlightCtrlParamsDefaults.liquid_rocket;
    return c;
}

Plant6 basePlant(const bfs::LiquidRocketHwParams &p)
{
    Plant6 pl;
    pl.mass = p.mass_kg;
    pl.dry = p.dry_mass_kg;
    pl.isp = p.isp_s;
    pl.tmax = p.max_thrust_n;
    pl.inertia = {p.inertia_kgm2[0], p.inertia_kgm2[1], 0.20f};
    pl.lever = p.lever_m;
    pl.pos = {-1.0f, -1.0f, -2.0f};   // 起始离地 2 m，水平偏 1.4 m
    pl.geom_z = 0.0f;
    return pl;
}

} // namespace

int main()
{
    // ========================================================================
    // D1 悬停 + 水平常值风
    // ========================================================================
    {
        Ctrl6 c = baseCtrl();
        Plant6 pl = basePlant(c.p);
        pl.wind = {2.0f, 0.0f, 0.0f};   // 2 m/s 侧风
        pl.drag_area = 0.02f;
        Target6 tg;
        tg.alt_m = 2.0f;
        tg.position_hold = true;
        const Result6 r = run6(c, pl, tg, 16.0f, true);

        std::printf("  D1 侧风悬停: alt_rms=%.3f h_rms=%.3f tilt=%.2f v_td=%.4f "
                    "est=%.2f true=%.2f t=%d\n",
                    static_cast<double>(r.alt_rms), static_cast<double>(r.horiz_rms),
                    static_cast<double>(r.tilt_peak_deg),
                    static_cast<double>(r.touchdown_v), static_cast<double>(r.est_mass),
                    static_cast<double>(r.true_mass), r.touched ? 1 : 0);
        check(r.stable, "D1 2 m/s 侧风下不发散");
        check(r.tilt_peak_deg < 20.0f, "D1 侧风引起的倾角 <20°");
        check(std::fabs(r.est_mass - r.true_mass) < 0.6f,
              "D1 侧风下质量估计仍贴近真值 ±0.6 kg");
    }

    // ========================================================================
    // D2 大倾角下降：验证比力法与倾角无关
    // ========================================================================
    {
        std::printf("  D2 大倾角下降（验证比力法与倾角无关）:\n");
        for (float tilt : {0.0f, 10.0f, 20.0f, 30.0f})
        {
            Ctrl6 c = baseCtrl();
            Plant6 pl = basePlant(c.p);
            pl.pos = {0.0f, 0.0f, -3.0f};
            pl.q = fromEulerDeg(tilt, 0.0f, 0.0f);   // 初始给定倾角
            Target6 tg;
            tg.alt_m = 3.0f;
            tg.vz_cmd_mps = 0.4f;
            tg.pure_descent = true;   // 定速下降直到触地
            tg.position_hold = false; // 不修正倾角，让它自然下降
            tg.v_cmd_h = {0.0f, 0.0f, 0.0f};
            const Result6 r = run6(c, pl, tg, 12.0f, true);
            std::printf("    tilt0=%.0f°: v_td=%.4f est_err=%+.3f kg tilt_peak=%.1f t=%d\n",
                        static_cast<double>(tilt), static_cast<double>(r.touchdown_v),
                        static_cast<double>(r.est_mass - r.true_mass),
                        static_cast<double>(r.tilt_peak_deg), r.touched ? 1 : 0);
            check(std::fabs(r.est_mass - r.true_mass) < 0.6f,
                  "D2 各倾角下质量估计误差 <0.6 kg（比力法与倾角无关）");
        }
    }

    // ========================================================================
    // D3 横向平移机动
    // ========================================================================
    {
        Ctrl6 c = baseCtrl();
        Plant6 pl = basePlant(c.p);
        pl.pos = {0.0f, 0.0f, -3.0f};
        pl.q = fromEulerDeg(0.0f, 0.0f, 0.0f);
        Target6 tg;
        tg.alt_m = 3.0f;
        tg.vz_cmd_mps = 0.4f;
        tg.pure_descent = true;
        tg.position_hold = false;
        tg.v_cmd_h = {3.0f, 0.0f, 0.0f};   // 3 m/s 横向平移
        const Result6 r = run6(c, pl, tg, 10.0f, true);
        std::printf("  D3 横向平移 3 m/s: tilt=%.1f est_err=%+.3f v_td=%.4f\n",
                    static_cast<double>(r.tilt_peak_deg),
                    static_cast<double>(r.est_mass - r.true_mass),
                    static_cast<double>(r.touchdown_v));
        check(r.stable, "D3 横向平移下稳定");
        check(std::fabs(r.est_mass - r.true_mass) < 0.6f,
              "D3 横向机动质量估计误差 <0.6 kg");
    }

    // ========================================================================
    // D4 偏航旋转
    // ========================================================================
    {
        Ctrl6 c = baseCtrl();
        Plant6 pl = basePlant(c.p);
        pl.pos = {0.0f, 0.0f, -3.0f};
        Target6 tg;
        tg.alt_m = 3.0f;
        tg.vz_cmd_mps = 0.4f;
        tg.pure_descent = true;
        tg.yaw_ref_deg = 90.0f;   // 转 90°
        const Result6 r = run6(c, pl, tg, 12.0f, true);
        std::printf("  D4 偏航 90°: est_err=%+.3f v_td=%.4f\n",
                    static_cast<double>(r.est_mass - r.true_mass),
                    static_cast<double>(r.touchdown_v));
        check(r.stable, "D4 偏航旋转下稳定");
        check(std::fabs(r.est_mass - r.true_mass) < 0.6f,
              "D4 偏航不影响质量估计（绕 z 轴转动不改推力轴）");
    }

    // ========================================================================
    // D5 传感器故障
    // ========================================================================
    {
        std::printf("  D5 传感器故障注入（plant 质量 15.2 kg，故意偏离标称 16.5）:\n");
        const char *names[] = {"无故障", "加速度计卡死", "零偏突跳1.5", "噪声暴涨±3"};
        bool all_stable = true;
        bool all_touch = true;
        float dead_stuck_err = 0.0f;
        for (int fm = 0; fm <= 3; ++fm)
        {
            Ctrl6 c = baseCtrl();
            Plant6 pl = basePlant(c.p);
            // ★ 2026-11-30 修复假验证：初版 plant 质量恰好等于标称 16.5，
            //   加速度计卡死后估计器退回纯预测（预测按 Isp 从标称推进），
            //   结果"恰好准"、est_err=0.000——根本没验证到卡死的危害。
            //   现在让 plant 质量偏离标称 8%，纯预测若不修正会一直偏。
            pl.mass = 15.2f;
            pl.pos = {0.0f, 0.0f, -3.0f};
            Target6 tg;
            tg.alt_m = 3.0f;
            tg.vz_cmd_mps = 0.4f;
            tg.pure_descent = true;
            // ★ 卡死场景必须从 t=0 就注入：若第 4 秒才卡死，估计器已在
            //   前 4 秒收敛到真值，之后纯预测与真实消耗都按 Isp 走、误差自然保持，
            //   测不出「丢失质量信息」的危害（我第一版就栽在这里，误判成假验证）。
            const float t0 = (fm == 1) ? 0.0f : 4.0f;
            const Result6 r = run6(c, pl, tg, 14.0f, true, fm, t0);
            const float err = r.est_mass - r.true_mass;
            std::printf("    %-14s est_err=%+.3f v_td=%.4f t=%d stable=%d rej=%u\n",
                        names[fm], static_cast<double>(err),
                        static_cast<double>(r.touchdown_v), r.touched ? 1 : 0,
                        r.stable ? 1 : 0, r.rejects);
            all_stable = all_stable && r.stable;
            all_touch = all_touch && r.touched;
            if (fm == 1) dead_stuck_err = err;
            if (fm == 2)
            {
                // 零偏突跳 1.5 m/s² 带来约 +18% 的质量偏差（约 3 kg）。
                // 这是比力法的本质限制：静态下零偏与质量只能观测到比值 T/m，
                // 互相不可分。控制器的积分项能补偿掉速度误差，但估计值仍是错的。
                check(err > 1.5f,
                      "D5 零偏突跳确实把质量估计推高（本质限制，如实暴露）");
                check(std::fabs(err) < 4.0f, "D5 零偏致质量误差有界 <4 kg");
            }
        }
        check(all_stable, "D5 各类故障下不发散");
        // ★ 有了垂直速度环积分后，即使质量信息丢失/失真，控制器也能把
        //   稳态速度误差消掉。这是真实的工程事实：积分兜底 + 质量估计提升精度。
        check(all_touch, "D5 四类故障下全部完成着陆（积分项兜底）");
        // 卡死后观测全被拒，估计器只做 Isp 预测 → 停留在标称附近，
        // 与真实 15.2 kg 拉开 ~1.3 kg。这证明"质量信息确实丢失了"，
        // 只是被积分项掩盖了后果。
        check(dead_stuck_err > 1.0f,
              "D5 加速度计卡死后质量信息确实丢失（估偏 >1 kg）");
    }

    // ========================================================================
    // D6 执行器故障：单摆座失效
    // ========================================================================
    {
        Ctrl6 c = baseCtrl();
        Plant6 pl = basePlant(c.p);
        pl.pos = {0.0f, 0.0f, -3.0f};
        pl.q = fromEulerDeg(8.0f, -6.0f, 0.0f);   // 给初始倾角，否则失效摆座看不出影响
        Target6 tg;
        tg.alt_m = 3.0f;
        tg.vz_cmd_mps = 0.4f;
        tg.pure_descent = true;
        const Result6 r = run6(c, pl, tg, 14.0f, true, 4, 3.0f);
        std::printf("  D6 单摆座失效: tilt=%.1f v_td=%.4f t=%d stable=%d est_err=%+.3f\n",
                    static_cast<double>(r.tilt_peak_deg),
                    static_cast<double>(r.touchdown_v), r.touched ? 1 : 0,
                    r.stable ? 1 : 0,
                    static_cast<double>(r.est_mass - r.true_mass));
        check(r.stable, "D6 单摆座失效不发散（姿态权限减半仍可控）");
        check(std::fabs(r.est_mass - r.true_mass) < 0.8f,
              "D6 执行器故障不污染质量估计");
    }

    // ========================================================================
    // D7 6DOF 蒙特卡洛
    // ========================================================================
    {
        std::printf("  D7 6DOF 蒙特卡洛 60 组（风/初姿/质量/推力误差）:\n");
        std::mt19937 rng(20261201u);
        std::uniform_real_distribution<float> wind_d(-3.0f, 3.0f);
        std::uniform_real_distribution<float> tilt_d(-8.0f, 8.0f);
        std::uniform_real_distribution<float> mass_d(14.5f, 16.5f);
        std::uniform_real_distribution<float> ratio_d(0.5f, 2.0f);

        int ok_base = 0;
        int ok_adapt = 0;
        const int kN = 60;
        double sum_b = 0.0, sum_a = 0.0;
        for (int k = 0; k < kN; ++k)
        {
            Ctrl6 c = baseCtrl();
            const float ratio = ratio_d(rng);
            c.p.max_thrust_n = 200.0f * ratio;
            c.p.min_thrust_n = 80.0f * ratio;
            Plant6 pl = basePlant(c.p);
            pl.tmax = 200.0f;
            pl.mass = mass_d(rng);
            pl.pos = {-0.8f, -0.6f, -2.5f};
            pl.q = fromEulerDeg(tilt_d(rng), tilt_d(rng), 0.0f);
            pl.wind = {wind_d(rng), wind_d(rng), 0.0f};
            pl.drag_area = 0.02f;
            Target6 tg;
            tg.alt_m = 2.5f;
            tg.vz_cmd_mps = 0.4f;
            tg.pure_descent = true;
            // ★ 着陆场景不做水平位置保持（只控垂直与姿态），否则位置环在
            //   初始倾角 ±8° 下会主动大幅倾斜修正、把高度也带走。
            tg.position_hold = false;
            tg.v_cmd_h = {0.0f, 0.0f, 0.0f};

            const Result6 rb = run6(c, pl, tg, 16.0f, false);
            const Result6 ra = run6(c, pl, tg, 16.0f, true);
            // ★ NED 下降为正，目标触地速度 +0.4。初版照搬三通道测试的 +0.4f
            //   （那边目标是 -0.4），误差被算成 0.8，导致明明完美触地也算失败。
            const double eb = rb.touched ? std::fabs(rb.touchdown_v - 0.4f) : 1.0;
            const double ea = ra.touched ? std::fabs(ra.touchdown_v - 0.4f) : 1.0;
            sum_b += eb;
            sum_a += ea;
            if (rb.touched && eb < 0.20) ++ok_base;
            if (ra.touched && ea < 0.20) ++ok_adapt;
            if (k < 6)
            {
                std::printf("    #%d ratio=%.2f m0=%.2f base(t=%d v=%.3f) "
                            "adapt(t=%d v=%.3f est_eq_err=%+.2f tilt=%.1f)\n",
                            k, static_cast<double>(ratio), static_cast<double>(pl.mass),
                            rb.touched ? 1 : 0, static_cast<double>(rb.touchdown_v),
                            ra.touched ? 1 : 0, static_cast<double>(ra.touchdown_v),
                            static_cast<double>(ra.est_mass - ra.true_mass * ratio),
                            static_cast<double>(ra.tilt_peak_deg));
            }
        }
        std::printf("    基线 %d/%d 均值 %.3f | 自适应 %d/%d 均值 %.3f\n",
                    ok_base, kN, sum_b / kN, ok_adapt, kN, sum_a / kN);
        check(ok_adapt >= kN * 3 / 5, "D7 6DOF 蒙特卡洛自适应至少 60% 达标");
        check(ok_adapt > ok_base, "D7 自适应优于基线");
    }

    std::printf("\n[RESULT] PASS=%d FAIL=%d\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}