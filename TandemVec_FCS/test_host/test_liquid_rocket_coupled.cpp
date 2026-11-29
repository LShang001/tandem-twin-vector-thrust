/**
 * @file    test_liquid_rocket_coupled.cpp
 * @module  固件/宿主回归（液体火箭三通道耦合与鲁棒性边界）
 * @brief   把上一轮的单通道仿真扩到姿态+质量耦合，并验证两件上一轮没测的事：
 *          ①姿态机动是否污染质量估计（含加速度计杆臂效应）
 *          ②推力模型误差是否被质量估计自补偿
 * @details 五组判据：
 *          C1 三通道闭环：定高 + 定速下降，同时做姿态阶跃，质量估计仍收敛
 *          C2 杆臂效应：加速度计不在质心时 α×r 与 ω×(ω×r) 的污染量级
 *          C3 推力模型误差扫描 ±30%：验证自补偿，找出估计器失效边界
 *          C4 气动阻力：线性阻尼对质量观测的偏置
 *          C5 纵向一致性：与单通道测试在同一工况下结论一致（防口径漂移）
 * @theory  推力模型 T_model = (1+δ)·T_true 时，估计器收敛到 m_true/(1+δ)，
 *          控制器推力指令 m_ctrl·(g+a) 经阀门换算后实际推力恰为 m_true·(g+a)，
 *          即模型误差被质量估计完全吸收。前提是估计值不越物理门。
 *          杆臂：a_sensor = a_cg + α×r + ω×(ω×r)
 * @ref     CTL-009 §6.2、include/LiquidRocketAdaptive.h
 * @frame   机体系 FRD；推力沿 −z_b；杆臂 r 从质心指向加速度计
 * @units   kg、N、m/s²、m、s、deg、rad/s、rad/s²
 * @note   ★ 全部参数为 MODEL-DEFAULT；结论用于判定算法边界，不是飞行承诺。
 *          ★ plant 真值与控制器认知分离（沿用前两轮的教训）。
 *          g 取 9.80665（与 Isp 的 g0 同口径）。
 * @test   本文件；stdout = 断言摘要 + CSV，返回码即结论
 */

#include <cmath>
#include <cstdio>
#include <cstdlib>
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
    if (cond)
    {
        ++g_pass;
    }
    else
    {
        ++g_fail;
        std::printf("[FAIL] %s\n", what);
    }
}

bool near(const float a, const float b, const float tol)
{
    return std::fabs(a - b) <= tol;
}

// ============================================================================
// 三通道 plant：垂直 + 滚转 + 俯仰，RK4
// ============================================================================

struct Planar3
{
    float h = 10.0f;
    float v = 0.0f;
    float roll = 0.0f;
    float proll = 0.0f;
    float pitch = 0.0f;
    float ppitch = 0.0f;
    float mass = 16.5f;
    float isp_true = 200.0f;
    float tmax_true = 200.0f;
    float ixx = 0.60f;
    float iyy = 0.60f;
    float lever_true = 0.50f;
    float drag_coef = 0.0f;   // 线性阻尼 [N·s/m]，0=无气动
    float arm_z = 0.0f;       // 加速度计沿 z_b 的杆臂 [m]（负=在质心上方）
    float bias_z = 0.0f;
    float thrust = 0.0f;
    float last_touch_v = 0.0f;
    bool touched = false;

    void deriv(const float s[6], const float T, const float tx, const float ty,
               float d[6]) const
    {
        const float cos_tilt = std::cos(s[2]) * std::cos(s[4]);
        // 阻力沿速度反向（垂直通道），低速线性阻尼
        const float drag = drag_coef * s[1];
        d[0] = s[1];
        d[1] = (T * cos_tilt - drag - mass * kG0) / mass;
        d[2] = s[3];
        d[3] = tx / ixx;
        d[4] = s[5];
        d[5] = ty / iyy;
    }

    void step(const float T, const float tx, const float ty)
    {
        float s[6] = {h, v, roll, proll, pitch, ppitch};
        float k1[6], k2[6], k3[6], k4[6], tmp[6];
        deriv(s, T, tx, ty, k1);
        for (int i = 0; i < 6; ++i) tmp[i] = s[i] + 0.5f * kDt * k1[i];
        deriv(tmp, T, tx, ty, k2);
        for (int i = 0; i < 6; ++i) tmp[i] = s[i] + 0.5f * kDt * k2[i];
        deriv(tmp, T, tx, ty, k3);
        for (int i = 0; i < 6; ++i) tmp[i] = s[i] + kDt * k3[i];
        deriv(tmp, T, tx, ty, k4);
        for (int i = 0; i < 6; ++i)
            s[i] += kDt / 6.0f * (k1[i] + 2.0f * k2[i] + 2.0f * k3[i] + k4[i]);
        h = s[0];
        v = s[1];
        roll = s[2];
        proll = s[3];
        pitch = s[4];
        ppitch = s[5];
        thrust = T;
        if (T > 0.0f)
        {
            mass -= T * kDt / (kG0 * isp_true);
            if (mass < 13.5f) mass = 13.5f;
        }
        if (h < 0.0f)
        {
            h = 0.0f;
            touched = true;
            if (v < 0.0f)
            {
                last_touch_v = v;
                v = 0.0f;
            }
        }
    }

    /**
     * @brief 加速度计 z 轴读数：比力（推力+气动合力）+ 杆臂项 + 偏置
     * @note  ★ 2026-11-29 修正：初版漏了气动力，导致 C4 是假验证——plant 里加了
     *        阻力却没有进加速度计读数。加速度计测的是所有非引力力的合力，
     *        下降时阻力向上，会让 |accel_z| 变小、观测质量偏大。
     *        杆臂项 = α×r 的 z 分量（纯 x/y 转动时为 0）+ ω×(ω×r) 的 z 分量
     *        = −(ωx²+ωy²)·r_z。
     */
    float accelZ(const float alpha_roll, const float alpha_pitch) const
    {
        const float drag = drag_coef * v;           // 阻力沿速度反向
        const float f_thrust = -(thrust + drag) / mass;
        const float centrifugal =
            -(proll * proll + ppitch * ppitch) * arm_z;
        (void)alpha_roll;
        (void)alpha_pitch;
        return f_thrust + centrifugal + bias_z;
    }
};

/** @brief 控制器/估计器配置 */
struct CoupledCfg
{
    bfs::LiquidRocketHwParams p;   // 控制器认知（含推力模型误差）
    bfs::LiquidRocketMassEstimatorParams ep;
    Planar3 plant;
    float target_v = -0.4f;
    float kp_v = 1.6f;
    float kp_att = 6.0f;
    float kd_att = 2.4f;
    float seconds = 14.0f;
    bool roll_step = false;        // 是否在第 2 s 注入 3° 滚转阶跃
    bool use_estimator = true;
};

struct CoupledResult
{
    float touchdown_v = 0.0f;
    float v_err_rms = 0.0f;
    float est_mass_end = 0.0f;
    float true_mass_end = 0.0f;
    float peak_roll = 0.0f;
    float steady_roll = 0.0f;
    uint32_t est_updates = 0;
    bool touched = false;
};

CoupledResult runCoupled(const CoupledCfg &cfg)
{
    CoupledResult r;
    Planar3 pl = cfg.plant;
    bfs::LiquidRocketMassEstimator est;
    bfs::liquidRocketMassEstimateInit(est, cfg.p, cfg.ep);

    const int steps = static_cast<int>(cfg.seconds / kDt + 0.5f);
    double sum_sq = 0.0;
    int n_stat = 0;
    float peak = 0.0;
    float step_applied = 0.0f;

    for (int i = 0; i < steps; ++i)
    {
        const float t = i * kDt;

        // ---- 姿态参考：第 2 s 注入 3° 滚转阶跃 ----
        float roll_ref = 0.0f;
        if (cfg.roll_step && t >= 2.0f) roll_ref = 3.0f * kDeg2Rad;
        step_applied = roll_ref;

        // ---- 姿态环（PD，输出角加速度指令）----
        const float alpha_roll = cfg.kp_att * (roll_ref - pl.roll) -
                                 cfg.kd_att * pl.proll;
        const float alpha_pitch = cfg.kp_att * (0.0f - pl.pitch) -
                                  cfg.kd_att * pl.ppitch;

        // ---- 速度环 → 推力指令（用估计质量）----
        const float m_ctrl = cfg.use_estimator
                                 ? bfs::liquidRocketControlMass(est, cfg.p)
                                 : cfg.p.mass_kg;
        const float a_cmd = cfg.kp_v * (cfg.target_v - pl.v);
        float thrust_cmd = m_ctrl * (kG0 + a_cmd);
        if (thrust_cmd < 0.0f) thrust_cmd = 0.0f;
        float valve = 100.0f * thrust_cmd / cfg.p.max_thrust_n;
        if (valve > 100.0f) valve = 100.0f;
        if (valve < 40.0f) valve = 40.0f; // T_MIN 联锁

        // ---- 分配器（真实机型层）----
        bfs::LiquidRocketVtvAllocInput in;
        in.alpha_body_radps2[0] = alpha_roll;
        in.alpha_body_radps2[1] = alpha_pitch;
        in.alpha_body_radps2[2] = 0.0f;
        in.throttle_pct = valve;
        in.thrust_estimate_n = 0.01f * valve * cfg.p.max_thrust_n;
        bfs::LiquidRocketVtvAllocParams ap;
        ap.yaw_moment_nm = cfg.p.rcs_moment_nm;
        const bfs::LiquidRocketVtvAllocOutput o =
            bfs::allocateLiquidRocketVtv(in, cfg.p, ap);

        // ---- 45° 逆变换 → 真实力矩（用 plant 真值）----
        const float s2 = std::sin(o.servo2_deg * kDeg2Rad);
        const float c2 = std::cos(o.servo2_deg * kDeg2Rad);
        const float gy = std::sin(o.servo1_deg * kDeg2Rad) * c2;
        const float gx = s2;
        const float k = 0.70710678f;
        const float sin_roll = (gx + gy) * k;
        const float sin_pitch = -(gy - gx) * k;

        // 真实推力 = 阀门 × 真实最大推力（与控制器认知可能不同）
        const float t_true = 0.01f * valve * pl.tmax_true;
        const float authority = pl.lever_true * t_true;
        const float tx = o.gimbal_available ? authority * sin_roll : 0.0f;
        const float ty = o.gimbal_available ? authority * sin_pitch : 0.0f;

        // ---- 传感与估计 ----
        const float accel_z = pl.accelZ(alpha_roll, alpha_pitch);
        // 估计器拿到的是"控制器认知的推力"（阀门 × 模型最大推力）
        const float t_model = 0.01f * valve * cfg.p.max_thrust_n;
        bfs::liquidRocketMassEstimateStep(est, t_model, accel_z, pl.bias_z, kDt,
                                          cfg.p, cfg.ep);

        // ---- 推进 ----
        pl.step(t_true, tx, ty);

        const float rd = std::fabs(pl.roll * kRad2Deg);
        if (rd > peak) peak = rd;
        if (t > 3.0f && pl.h > 0.3f)
        {
            const double e = pl.v - cfg.target_v;
            sum_sq += e * e;
            ++n_stat;
        }
        if (pl.touched) break;
    }

    r.touchdown_v = pl.last_touch_v;
    r.touched = pl.touched;
    r.est_mass_end = est.mass_kg;
    r.true_mass_end = pl.mass;
    r.peak_roll = peak;
    r.steady_roll = pl.roll * kRad2Deg;
    r.est_updates = est.update_count;
    if (n_stat > 0) r.v_err_rms = static_cast<float>(std::sqrt(sum_sq / n_stat));
    (void)step_applied;
    return r;
}

CoupledCfg baseCfg()
{
    CoupledCfg c;
    c.p = kFlightCtrlParamsDefaults.liquid_rocket;
    c.plant.mass = c.p.mass_kg;
    c.plant.isp_true = c.p.isp_s;
    c.plant.tmax_true = c.p.max_thrust_n;
    c.plant.ixx = c.p.inertia_kgm2[0];
    c.plant.iyy = c.p.inertia_kgm2[1];
    c.plant.lever_true = c.p.lever_m;
    c.plant.h = 2.0f;
    return c;
}

} // namespace

int main()
{
    // CSV 走 stderr：供出图；断言走 stdout
    std::fprintf(stderr, "case,tmax_ratio,est_mass,true_mass,est_ratio,"
                         "v_err_rms,touchdown_v,peak_roll\n");

    // ========================================================================
    // C1 三通道闭环：定速下降 + 滚转阶跃，质量估计不受姿态机动影响
    // ========================================================================
    {
        CoupledCfg c = baseCfg();
        c.roll_step = true;
        const CoupledResult r = runCoupled(c);

        std::printf("  C1 闭环: v_td=%.4f v_rms=%.4f est_m=%.3f true_m=%.3f "
                    "peak_roll=%.2f steady=%.2f upd=%u\n",
                    static_cast<double>(r.touchdown_v),
                    static_cast<double>(r.v_err_rms),
                    static_cast<double>(r.est_mass_end),
                    static_cast<double>(r.true_mass_end),
                    static_cast<double>(r.peak_roll),
                    static_cast<double>(r.steady_roll), r.est_updates);

        check(r.touched, "C1 三通道闭环触地");
        check(std::fabs(r.touchdown_v - c.target_v) < 0.15f,
              "C1 触地速度误差 <0.15 m/s（含 3° 滚转机动）");
        // 估计值应贴近真实末质量（同口径比较，不是起始质量）
        check(std::fabs(r.est_mass_end - r.true_mass_end) < 0.45f,
              "C1 姿态机动下质量估计仍贴近真值 ±0.45 kg");
        check(r.peak_roll > 2.5f && r.peak_roll < 13.0f,
              "C1 滚转阶跃被响应且未发散");
        check(r.est_updates > 200u, "C1 观测持续被采纳（未被姿态污染大量拒绝）");
    }

    // ========================================================================
    // C2 杆臂效应：加速度计偏离质心时的污染量级
    // ========================================================================
    {
        // 静态推算：机动中 ω 典型 20 deg/s = 0.349 rad/s，杆臂 0.2 m
        const float omega = 20.0f * kDeg2Rad;
        const float arm = 0.2f;
        const float centrifugal = omega * omega * arm;
        const float rel = centrifugal / kG0;
        std::printf("  C2 杆臂: ω=20°/s r=0.2m → 离心 %.4f m/s²（%.3f%% 的 T/m）\n",
                    static_cast<double>(centrifugal), static_cast<double>(rel * 100.0f));
        check(rel < 0.01f, "C2 典型机动下杆臂污染 <1%（可忽略量级）");

        // 极端：ω=100°/s、杆臂 0.3 m
        const float omega2 = 100.0f * kDeg2Rad;
        const float arm2 = 0.3f;
        const float rel2 = omega2 * omega2 * arm2 / kG0;
        std::printf("  C2 极端: ω=100°/s r=0.3m → %.2f%% 的 T/m\n",
                    static_cast<double>(rel2 * 100.0f));
        check(rel2 > 0.01f && rel2 < 0.20f,
              "C2 极端机动污染 1-20%（会进质量估计，但不足以发散）");

        // 闭环：加速度计在质心上方 0.2 m，做滚转阶跃，看估计是否仍收敛
        CoupledCfg c = baseCfg();
        c.roll_step = true;
        c.plant.arm_z = -0.2f; // z_b 向下为正，质心上方 = 负
        const CoupledResult r = runCoupled(c);
        check(r.touched, "C2 带杆臂闭环触地");
        check(std::fabs(r.est_mass_end - r.true_mass_end) < 0.45f,
              "C2 带 0.2 m 杆臂质量估计仍收敛 ±0.45 kg");
    }

    // ========================================================================
    // C3 推力模型误差扫描：验证自补偿，找失效边界
    // ========================================================================
    {
        std::printf("  C3 推力模型误差扫描（正=模型高估）:\n");
        const float ratios[] = {0.70f, 0.80f, 0.90f, 1.00f, 1.10f, 1.20f, 1.30f};
        float err_at_090 = 0.0f;
        float err_at_110 = 0.0f;
        bool all_touch = true;
        bool all_ok = true;
        for (float ratio : ratios)
        {
            CoupledCfg c = baseCfg();
            // 模型最大推力 = 真值 × ratio
            c.p.max_thrust_n = c.plant.tmax_true * ratio;
            c.p.min_thrust_n = 80.0f * ratio;
            c.roll_step = true;
            const CoupledResult r = runCoupled(c);
            const float est_ratio =
                (r.true_mass_end > 1e-3f) ? (r.est_mass_end / r.true_mass_end) : 0.0f;
            const float verr = std::fabs(r.touchdown_v - c.target_v);
            std::printf("    ratio=%.2f: v_td=%.4f err=%.4f est/true=%.3f touched=%d\n",
                        static_cast<double>(ratio),
                        static_cast<double>(r.touchdown_v),
                        static_cast<double>(verr), static_cast<double>(est_ratio),
                        r.touched ? 1 : 0);
            std::fprintf(stderr, "C3,%.2f,%.3f,%.3f,%.3f,%.4f,%.4f,%.2f\n",
                         static_cast<double>(ratio),
                         static_cast<double>(r.est_mass_end),
                         static_cast<double>(r.true_mass_end),
                         static_cast<double>(est_ratio),
                         static_cast<double>(r.v_err_rms),
                         static_cast<double>(r.touchdown_v),
                         static_cast<double>(r.peak_roll));
            if (!r.touched) all_touch = false;
            if (verr > 0.15f) all_ok = false;
            if (ratio < 0.91f && ratio > 0.89f) err_at_090 = verr;
            if (ratio > 1.09f && ratio < 1.11f) err_at_110 = verr;
        }
        check(all_touch, "C3 ±30% 推力模型误差下全部触地");
        check(all_ok, "C3 ±30% 推力模型误差下触地速度误差全部 <0.15 m/s");
        check(err_at_090 < 0.15f && err_at_110 < 0.15f,
              "C3 ±10% 推力模型误差被质量估计吸收（误差仍达标）");
    }

    // ========================================================================
    // C4 气动阻力：线性阻尼对质量观测的偏置
    // ========================================================================
    {
        std::printf("  C4 气动阻力影响:\n");
        const float drags[] = {0.0f, 0.5f, 1.5f};
        for (float d : drags)
        {
            CoupledCfg c = baseCfg();
            c.plant.drag_coef = d;
            c.roll_step = false;
            const CoupledResult r = runCoupled(c);
            const float bias =
                (r.true_mass_end > 1e-3f) ? (r.est_mass_end / r.true_mass_end - 1.0f) : 0.0f;
            std::printf("    drag=%.1f N·s/m: est/true bias=%+.2f%% v_rms=%.4f\n",
                        static_cast<double>(d), static_cast<double>(bias * 100.0f),
                        static_cast<double>(r.v_err_rms));
            check(std::fabs(bias) < 0.10f,
                  "C4 阻力 ≤1.5 N·s/m 时质量估计偏置 <10%");
        }
    }

    // ========================================================================
    // C5 口径一致性：关掉估计器应复现第一轮的"降不下去"现象
    // ========================================================================
    {
        CoupledCfg c = baseCfg();
        c.use_estimator = false;
        c.plant.mass = 15.6f; // 已消耗到 15.6 kg，参数还是 16.5
        const CoupledResult r = runCoupled(c);
        const CoupledResult r2 = [&]()
        {
            CoupledCfg c2 = c;
            c2.use_estimator = true;
            return runCoupled(c2);
        }();

        std::printf("  C5 口径: 基线 touched=%d v_td=%.4f | 自适应 v_td=%.4f\n",
                    r.touched ? 1 : 0, static_cast<double>(r.touchdown_v),
                    static_cast<double>(r2.touchdown_v));

        // 基线与第一轮单通道结论一致：应表现为无法按指令下降
        // （可能未触地，或触地速度明显偏离 -0.4）
        const bool base_degraded = !r.touched ||
                                   std::fabs(r.touchdown_v - c.target_v) > 0.15f;
        check(base_degraded, "C5 基线复现降不下去（与第一轮单通道结论一致）");
        check(r2.touched && std::fabs(r2.touchdown_v - c.target_v) < 0.15f,
              "C5 自适应在本工况达标");
    }

    std::printf("\n[RESULT] PASS=%d FAIL=%d\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}