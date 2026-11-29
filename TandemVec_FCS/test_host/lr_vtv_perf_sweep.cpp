/**
 * @file    lr_vtv_perf_sweep.cpp
 * @module  固件/宿主评估（液体火箭 VTVL 性能包线扫描）
 * @brief   用真实机型层驱动三通道刚体 plant，扫描悬停时间、初始倾角恢复、
 *          常值干扰、力臂/惯量/推力/质量失配、姿态权限、着陆触地速度；
 *          CSV 走 stderr，断言摘要走 stdout，返回码即结论
 * @details ★ 关键设计：plant 持有一组"真值"（Truth），控制器只用参数
 *          （LiquidRocketHwParams）。两者分离，参数失配才会真正表现为控制退化；
 *          若两边共用同一套参数，失配扫描必然自洽通过，等于假验证。
 *          控制器结构与固件一致：高度串级 PD（推力指令用 P.mass_kg——固件不做
 *          在线质量估计）+ 姿态 PID（带积分，对应固件 rate_* 环的 ki），
 *          输出 α 给真实分配器，分配器输出经 45° 逆变换还原成真实力矩。
 * @theory  T_true = valve·Tmax_true；τ_true = L_true·T_true·sinδ；
 *          δ = asin(I_param·α/(L_param·T_est))；m_dot = T_true/(g0·Isp_param)；
 *          α_full = L·T·sin(δ_ctrl)/I
 * @ref     CTL-009（液体火箭机型移植）、CTL-006（分配契约）、CTL-002（可控性）
 * @frame   NED 高度向上；机体 roll 绕 x_b、pitch 绕 y_b（小角度）
 * @units  m、m/s、s、deg、rad/s、N、N·m、kg、kg·m²
 * @note   ★ 全部参数为 MODEL-DEFAULT；plant 未建模气动、伺服动态、传感器噪声、
 *          弹性模态与推力爬升。断言只锁「当前机型层在标称参数下的行为边界」，
 *          用于防回退，不作为飞行性能承诺，不外推实机。
 *          g 取 9.80665（与 Isp 的 g0 同口径；本扫描不涉及当地重力补偿）。
 * @test   本文件；stdout = 断言摘要，stderr = 完整 CSV
 * @see     test_host/test_liquid_rocket_vtv_sil.cpp、include/LiquidRocketVtvControl.h
 */
#include <cmath>
#include <cstdio>
#include <cstring>

#include "FlightCtrlParams.h"
#include "LiquidRocketVtvControl.h"

namespace
{
constexpr float kG = 9.80665f;
constexpr float kDt = 0.005f;
constexpr float kDeg2Rad = 0.017453292519943295f;
constexpr float kRad2Deg = 57.29577951308232f;

/** @brief 飞行器真实物理量（被控对象真值，控制器不知道） */
struct Truth
{
    float mass_kg = 16.5f;
    float dry_kg = 13.5f;
    float lever_m = 0.50f;
    float ixx = 0.60f;
    float iyy = 0.60f;
    float tmax_n = 200.0f;
};

struct Plant
{
    float h = 10.0f;
    float v = 0.0f;
    float roll = 0.0f;
    float proll = 0.0f;
    float pitch = 0.0f;
    float ppitch = 0.0f;
    float mass = 16.5f;
    float last_touch_v = 0.0f;
    bool touched_ground = false;
    Truth t;

    void deriv(const float s[6], const float T, const float tx, const float ty,
               float d[6]) const
    {
        const float cos_tilt = std::cos(s[2]) * std::cos(s[4]);
        d[0] = s[1];
        d[1] = (T * cos_tilt - mass * kG) / mass;
        d[2] = s[3];
        d[3] = tx / t.ixx;
        d[4] = s[5];
        d[5] = ty / t.iyy;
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
        if (h < 0.0f)
        {
            h = 0.0f;
            touched_ground = true;
            if (v < 0.0f)
            {
                last_touch_v = v;
                v = 0.0f;
            }
        }
    }
};

struct Ctrl
{
    float h_ref = 10.0f;
    bool constant_descent = false; // true = 速度指令模式（绕过高度环，用于触地扫描）
    float descent_rate_mps = -0.5f;
    float kp_h = 0.8f;
    float kv_h = 1.6f;
    float kp_att = 6.0f;
    float ki_att = 3.0f;
    float kd_att = 2.4f;
    float int_roll = 0.0f;
    float int_pitch = 0.0f;
};

struct CaseCfg
{
    bfs::LiquidRocketHwParams p; // 控制器认知
    Truth t;                     // 被控对象真值
    Ctrl c;
    float seconds = 15.0f;
    float init_h = 10.0f;
    float init_roll_deg = 0.0f;
    bool unlocked = true;
    bool ignition = true;
    float dist_torque_nm = 0.0f;
    bool hover_until_dry = false;
};

struct Metrics
{
    float alt_err_m = 0.0f;
    float settle_time_s = -1.0f; // 首次进入 |roll|<0.5° 且 |ω|<5°/s 的时刻
    float peak_roll_deg = 0.0f;
    float steady_roll_deg = 0.0f;
    float end_time_s = 0.0f;
    float final_mass_kg = 0.0f;
    float final_v_mps = 0.0f;
    float touchdown_v_mps = 0.0f;
    bool stable = true;
};

/** @brief 单拍：高度环 → 联锁 → 姿态环 → 分配器 → 真实力矩 → plant */
void controlStep(Plant &pl, Ctrl &c, const bfs::LiquidRocketHwParams &P,
                 const bool unlocked, const bool ignition,
                 const float dist_torque_nm)
{
    float v_cmd = (c.h_ref - pl.h) * c.kp_h;
    if (c.constant_descent) v_cmd = c.descent_rate_mps;
    const float v_cmd_lim = std::fmax(-2.0f, std::fmin(2.0f, v_cmd));
    const float a_cmd = c.kv_h * (v_cmd_lim - pl.v);
    float cos_tilt = std::cos(pl.roll) * std::cos(pl.pitch);
    if (cos_tilt < 0.5f) cos_tilt = 0.5f;
    const float thrust_cmd = P.mass_kg * (kG + a_cmd) / cos_tilt;
    float valve = (thrust_cmd / P.max_thrust_n) * 100.0f;
    valve = std::fmax(0.0f, std::fmin(100.0f, valve));

    const float e_roll = 0.0f - pl.roll;
    const float e_pitch = 0.0f - pl.pitch;
    c.int_roll += c.ki_att * e_roll * kDt;
    c.int_pitch += c.ki_att * e_pitch * kDt;
    c.int_roll = std::fmax(-6.0f, std::fmin(6.0f, c.int_roll));
    c.int_pitch = std::fmax(-6.0f, std::fmin(6.0f, c.int_pitch));
    const float alpha_roll = c.kp_att * e_roll + c.int_roll - c.kd_att * pl.proll;
    const float alpha_pitch = c.kp_att * e_pitch + c.int_pitch - c.kd_att * pl.ppitch;

    const float tilt_deg =
        std::fabs(std::acos(std::fmax(-1.0f, std::fmin(1.0f, cos_tilt)))) * kRad2Deg;
    const bfs::LiquidRocketThrustLimits lim =
        bfs::liquidRocketThrustLimits(valve, unlocked, ignition, tilt_deg, P);
    valve = lim.enabled ? std::fmax(lim.min_pct, std::fmin(lim.max_pct, valve)) : 0.0f;

    bfs::LiquidRocketVtvAllocInput in;
    in.alpha_body_radps2[0] = alpha_roll;
    in.alpha_body_radps2[1] = alpha_pitch;
    in.alpha_body_radps2[2] = 0.0f;
    in.throttle_pct = valve;
    in.thrust_estimate_n = 0.01f * valve * P.max_thrust_n; // 参数认知的推力
    bfs::LiquidRocketVtvAllocParams ap;
    ap.yaw_moment_nm = P.rcs_moment_nm;
    const bfs::LiquidRocketVtvAllocOutput o =
        bfs::allocateLiquidRocketVtv(in, P, ap);

    // 45° 逆变换（安装几何固定，与参数无关）
    const float s2 = std::sin(o.servo2_deg * kDeg2Rad);
    const float c2 = std::cos(o.servo2_deg * kDeg2Rad);
    const float gy = std::sin(o.servo1_deg * kDeg2Rad) * c2;
    const float gx = s2;
    const float k = 0.70710678f;
    const float sin_roll = (gx + gy) * k;
    const float sin_pitch = -(gy - gx) * k;

    // ★ 真实物理量：推力与力矩由 Truth 决定
    const float t_true = 0.01f * valve * pl.t.tmax_n;
    const float authority = pl.t.lever_m * t_true;
    const float tx = o.gimbal_available ? authority * sin_roll : 0.0f;
    const float ty = o.gimbal_available ? authority * sin_pitch : 0.0f;

    pl.step(t_true, tx + dist_torque_nm, ty);
    pl.mass = bfs::liquidRocketMassStep(pl.mass, t_true, kDt, P);
}

Metrics runCase(const CaseCfg &cfg)
{
    Metrics m;
    Plant pl;
    pl.t = cfg.t;
    pl.mass = cfg.t.mass_kg;
    pl.h = cfg.init_h;
    pl.roll = cfg.init_roll_deg * kDeg2Rad;
    Ctrl c = cfg.c;

    const float t_total = cfg.hover_until_dry ? 240.0f : cfg.seconds;
    const int steps = static_cast<int>(t_total / kDt + 0.5f);
    float peak = 0.0f;

    for (int i = 0; i < steps; ++i)
    {
        controlStep(pl, c, cfg.p, cfg.unlocked, cfg.ignition, cfg.dist_torque_nm);
        m.end_time_s = i * kDt;
        const float rd = std::fabs(pl.roll * kRad2Deg);
        if (rd > peak) peak = rd;
        if (m.settle_time_s < 0.0f && i * kDt > 0.2f && rd < 0.5f &&
            std::fabs(pl.proll * kRad2Deg) < 5.0f)
            m.settle_time_s = i * kDt;
        if (cfg.hover_until_dry && pl.mass <= cfg.t.dry_kg + 1e-4f) break;
        if (pl.touched_ground)
        {
            m.touchdown_v_mps = pl.last_touch_v;
            break;
        }
        if (!std::isfinite(pl.h) || !std::isfinite(pl.roll) ||
            std::fabs(pl.roll) > 1.4f || std::fabs(pl.pitch) > 1.4f)
        {
            m.stable = false;
            break;
        }
    }
    m.alt_err_m = pl.h - cfg.c.h_ref;
    m.peak_roll_deg = peak;
    m.steady_roll_deg = pl.roll * kRad2Deg;
    m.final_mass_kg = pl.mass;
    m.final_v_mps = pl.v;
    return m;
}

// ---- 结果收集与断言 ----
struct Row
{
    char name[48];
    Metrics m;
};
Row g_rows[24];
int g_row_count = 0;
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

void emit(const char *name, const Metrics &m)
{
    std::fprintf(stderr,
                 "%s,%.4f,%.4f,%.4f,%.4f,%.3f,%.4f,%.4f,%.4f,%d\n", name,
                 static_cast<double>(m.alt_err_m),
                 static_cast<double>(m.settle_time_s),
                 static_cast<double>(m.peak_roll_deg),
                 static_cast<double>(m.steady_roll_deg),
                 static_cast<double>(m.end_time_s),
                 static_cast<double>(m.final_mass_kg),
                 static_cast<double>(m.final_v_mps),
                 static_cast<double>(m.touchdown_v_mps), m.stable ? 1 : 0);
    if (g_row_count < 24)
    {
        std::snprintf(g_rows[g_row_count].name, sizeof(g_rows[0].name), "%s", name);
        g_rows[g_row_count].m = m;
        ++g_row_count;
    }
}

const Metrics *findRow(const char *name)
{
    for (int i = 0; i < g_row_count; ++i)
        if (std::strcmp(g_rows[i].name, name) == 0) return &g_rows[i].m;
    return nullptr;
}

CaseCfg nominal()
{
    CaseCfg c;
    c.p = kFlightCtrlParamsDefaults.liquid_rocket;
    c.t.mass_kg = c.p.mass_kg;
    c.t.dry_kg = c.p.dry_mass_kg;
    c.t.lever_m = c.p.lever_m;
    c.t.ixx = c.p.inertia_kgm2[0];
    c.t.iyy = c.p.inertia_kgm2[1];
    c.t.tmax_n = c.p.max_thrust_n;
    return c;
}

} // namespace

int main()
{
    std::fprintf(stderr,
                 "case,alt_err_m,settle_time_s,peak_roll_deg,steady_roll_deg,"
                 "end_time_s,final_mass_kg,final_v_mps,touchdown_v_mps,stable\n");

    // ---- S1 悬停到推进剂耗尽 ----
    {
        CaseCfg c = nominal();
        c.c.h_ref = 10.0f;
        c.hover_until_dry = true;
        emit("S1_hover_to_dry", runCase(c));
    }

    // ---- S2 初始倾角 5° 恢复（起竖误差量级）----
    {
        CaseCfg c = nominal();
        c.init_roll_deg = 5.0f;
        emit("S2_init_roll_5deg", runCase(c));
    }

    // ---- S3 常值干扰力矩 0.5 N·m ----
    {
        CaseCfg c = nominal();
        c.dist_torque_nm = 0.5f;
        emit("S3_disturb_0p5Nm", runCase(c));
    }

    // ---- S4 参数失配（plant 真值固定，只改控制器认知；3° 初始倾角作激励）----
    {
        CaseCfg c = nominal();
        c.init_roll_deg = 3.0f;
        emit("S4_nominal_3deg", runCase(c));

        const float scales[] = {0.8f, 1.2f};
        for (float s : scales)
        {
            char name[48];

            c = nominal();
            c.init_roll_deg = 3.0f;
            c.p.lever_m = c.t.lever_m * s;
            std::snprintf(name, sizeof(name), "S4_lever_param_x%.1f",
                          static_cast<double>(s));
            emit(name, runCase(c));

            c = nominal();
            c.init_roll_deg = 3.0f;
            c.p.inertia_kgm2[0] = c.t.ixx * s;
            c.p.inertia_kgm2[1] = c.t.iyy * s;
            std::snprintf(name, sizeof(name), "S4_inertia_param_x%.1f",
                          static_cast<double>(s));
            emit(name, runCase(c));

            c = nominal();
            c.init_roll_deg = 3.0f;
            c.p.max_thrust_n = c.t.tmax_n * s;
            c.p.min_thrust_n = c.p.min_thrust_n * s;
            std::snprintf(name, sizeof(name), "S4_thrust_param_x%.1f",
                          static_cast<double>(s));
            emit(name, runCase(c));
        }
    }

    // ---- S5 质量认知偏差：控制器以为满重，实际已到干重 ----
    {
        CaseCfg c = nominal();
        c.t.mass_kg = c.t.dry_kg;
        emit("S5_mass_param_full_true_dry", runCase(c));
    }

    // ---- S6 从 3 m 定速下降：无触地关机，估触地速度量级 ----
    {
        CaseCfg c = nominal();
        c.c.h_ref = 0.0f;
        c.c.constant_descent = true;
        c.init_h = 3.0f;
        c.seconds = 25.0f;
        emit("S6_touchdown_from_3m", runCase(c));
    }

    // ---- S7 姿态权限包线（解析式）：不同油门下的满摆角角加速度 ----
    float alpha_thr40 = 0.0f;
    float alpha_thr100 = 0.0f;
    {
        const bfs::LiquidRocketHwParams &P = kFlightCtrlParamsDefaults.liquid_rocket;
        std::fprintf(stderr, "# S7 authority sweep\n");
        std::fprintf(stderr,
                     "case,thrust_n,alpha_full_roll_dps2,alpha_full_yaw_dps2\n");
        const float gimbal_rad =
            ((P.ctrl_gimbal_deg < P.max_gimbal_deg) ? P.ctrl_gimbal_deg
                                                   : P.max_gimbal_deg) *
            kDeg2Rad;
        for (float thr : {40.0f, 60.0f, 80.0f, 100.0f})
        {
            const float t_n = 0.01f * thr * P.max_thrust_n;
            const float a_roll = P.lever_m * t_n * std::sin(gimbal_rad) /
                                 P.inertia_kgm2[0] * kRad2Deg;
            const float a_yaw = P.rcs_moment_nm / P.inertia_kgm2[2] * kRad2Deg;
            std::fprintf(stderr, "S7_authority_thr%.0f,%.2f,%.2f,%.2f\n",
                         static_cast<double>(thr), static_cast<double>(t_n),
                         static_cast<double>(a_roll), static_cast<double>(a_yaw));
            if (thr < 41.0f) alpha_thr40 = a_roll;
            if (thr > 99.0f) alpha_thr100 = a_roll;
        }
    }

    // ---- 断言：锁住标称参数下的行为边界（防回退，不是性能承诺）----
    {
        const Metrics *m = nullptr;
        m = findRow("S1_hover_to_dry");
        check(m && m->stable, "S1 悬停扫描稳定");
        check(m && m->end_time_s > 35.0f && m->end_time_s < 50.0f,
              "S1 悬停时间落在 35-50 s（3 kg 推进剂、Isp 200 s）");
        check(m && std::fabs(m->final_mass_kg - 13.5f) < 0.05f,
              "S1 质量消耗到干重 13.5 kg");

        m = findRow("S2_init_roll_5deg");
        check(m && m->stable && m->settle_time_s > 0.0f && m->settle_time_s < 4.0f,
              "S2 初始 5° 倾角 4 s 内收敛");
        check(m && std::fabs(m->steady_roll_deg) < 0.5f,
              "S2 稳态滚转 <0.5°（无静差）");

        m = findRow("S3_disturb_0p5Nm");
        check(m && m->stable, "S3 常值干扰下稳定");
        check(m && m->peak_roll_deg > 5.0f && m->peak_roll_deg < 15.0f,
              "S3 0.5 N·m 干扰的峰值偏转落在 5-15°");
        check(m && std::fabs(m->steady_roll_deg) < 0.5f,
              "S3 积分项把常值干扰静差压到 <0.5°");

        m = findRow("S4_nominal_3deg");
        check(m && m->settle_time_s > 0.0f && m->settle_time_s < 2.0f,
              "S4 3° 名义工况 2 s 内收敛");
        m = findRow("S4_lever_param_x0.8");
        check(m && m->settle_time_s > 0.0f && m->settle_time_s < 2.0f,
              "S4 力臂参数 -20% 仍收敛");
        m = findRow("S4_lever_param_x1.2");
        check(m && m->settle_time_s > 0.0f && m->settle_time_s < 2.0f,
              "S4 力臂参数 +20% 仍收敛");
        m = findRow("S4_inertia_param_x0.8");
        check(m && m->settle_time_s > 0.0f && m->settle_time_s < 2.0f,
              "S4 惯量参数 -20% 仍收敛");
        m = findRow("S4_inertia_param_x1.2");
        check(m && m->settle_time_s > 0.0f && m->settle_time_s < 2.0f,
              "S4 惯量参数 +20% 仍收敛");
        m = findRow("S4_thrust_param_x0.8");
        check(m && std::fabs(m->alt_err_m) > 0.5f,
              "S4 推力参数 -20% 产生 >0.5 m 高度偏差（敏感项可见）");
        m = findRow("S4_thrust_param_x1.2");
        check(m && std::fabs(m->alt_err_m) > 0.5f,
              "S4 推力参数 +20% 产生 >0.5 m 高度偏差");

        m = findRow("S5_mass_param_full_true_dry");
        check(m && std::fabs(m->alt_err_m) > 0.5f,
              "S5 质量认知偏差 >0.5 m（无在线质量估计的代价）");

        m = findRow("S6_touchdown_from_3m");
        check(m && m->stable, "S6 下降过程稳定");
        check(m && std::fabs(m->touchdown_v_mps) < 0.5f,
              "S6 3 m 定速下降触地速度 <0.5 m/s");

        check(alpha_thr40 > 500.0f && alpha_thr40 < 800.0f,
              "S7 40% 油门姿态权限 500-800 deg/s²");
        check(std::fabs(alpha_thr100 / alpha_thr40 - 2.5f) < 0.05f,
              "S7 姿态权限随推力线性（100%/40% ≈ 2.5）");
    }

    std::printf("[RESULT] PASS=%d FAIL=%d\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}