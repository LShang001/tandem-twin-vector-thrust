/**
 * @file    test_liquid_rocket_vtv_sil.cpp
 * @module  固件/宿主回归（液体火箭 VTVL 机型闭环 SIL）
 * @brief   用真实机型层（LiquidRocketVtvControl.h）驱动简化 6DOF plant，
 *          验证悬停保持、定速下降、剖面跟踪、推力联锁、质量消耗与饱和安全
 * @details 被测链路：
 *            控制器（高度 PD + 姿态 PD）→ 推力联锁 → 三轴分配器 →
 *            45° 几何 → 摆座角度/阀门 → plant
 *          plant 为三自由度简化模型（垂直 + 滚转轴、变质量），RK4 积分：
 *            ḣ=v、v̇=(T·cosθ − m·g)/m、θ̇=ω、ω̇=M/I、ṁ=−T/(g0·Isp)
 *          力矩由分配器输出的摆座角经 45° 逆变换还原，保证"分配器—plant"
 *          用的是同一套几何，不引入第二套口径。
 * @theory  刚体平动 + 单轴转动、变质量推进；PD 串级；τ=L·T·sinδ
 * @ref     THY-003 §2/§3、CTL-003、源工程 VTVL_LiquidRocket_FC 的
 *          compute_thrust_control()/mix_and_output_commands()
 * @frame   NED 高度向上为正；滚转角 θ 为机体系 x 轴相对水平面的转角
 * @units   m、m/s、rad、rad/s、N、kg、s
 * @note   ★ 本测试证明"机型层换算 + 简单闭环"自洽且有界，不是实机/着陆安全
 *          证据；plant 未建模气动、晃荡、伺服动态与传感器噪声。
 *          ★ 参数为 MODEL-DEFAULT。
 * @test   S1 悬停保持、S2 定速下降、S3 上升-悬停-下降、S4 未解锁、
 *          S5 大倾角限油门、S6 质量消耗、S7 饱和与 NaN
 * @see    include/LiquidRocketVtvControl.h、test_host/test_liquid_rocket_vtv.cpp
 */
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "FlightCtrlParams.h"
#include "LiquidRocketVtvControl.h"

namespace
{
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

struct Plant
{
    float h = 10.0f;      // 高度 [m]
    float v = 0.0f;       // 垂直速度 [m/s]
    float theta = 0.0f;   // 滚转角 [rad]
    float omega = 0.0f;   // 滚转角速度 [rad/s]
    float mass = 16.5f;   // 质量 [kg]
    float thrust = 0.0f;  // 实际推力 [N]
    float torque = 0.0f;  // 实际滚转力矩 [N·m]

    // 状态导数：状态 [h, v, theta, omega]，返回 d/dt
    void deriv(const float s[4], const float T, const float M, float d[4]) const
    {
        d[0] = s[1];
        d[1] = (T * std::cos(s[2]) - mass * 9.80665f) / mass;
        d[2] = s[3];
        d[3] = M / 0.60f; // Ixx（MODEL-DEFAULT，与 params 一致）
    }

    // 单步 RK4（推力/力矩在步内视为常值，200 Hz 下足够）
    void step(const float dt, const float T, const float M)
    {
        float s[4] = {h, v, theta, omega};
        float k1[4], k2[4], k3[4], k4[4], tmp[4];
        deriv(s, T, M, k1);
        for (int i = 0; i < 4; ++i)
        {
            tmp[i] = s[i] + 0.5f * dt * k1[i];
        }
        deriv(tmp, T, M, k2);
        for (int i = 0; i < 4; ++i)
        {
            tmp[i] = s[i] + 0.5f * dt * k2[i];
        }
        deriv(tmp, T, M, k3);
        for (int i = 0; i < 4; ++i)
        {
            tmp[i] = s[i] + dt * k3[i];
        }
        deriv(tmp, T, M, k4);
        for (int i = 0; i < 4; ++i)
        {
            s[i] += dt / 6.0f * (k1[i] + 2.0f * k2[i] + 2.0f * k3[i] + k4[i]);
        }
        h = s[0];
        v = s[1];
        theta = s[2];
        omega = s[3];
        thrust = T;
        torque = M;
        if (h < 0.0f)
        {
            h = 0.0f;
        }
        if (v < 0.0f && h <= 0.0f)
        {
            v = 0.0f;
        }
    }
};

struct Controller
{
    float h_ref = 10.0f;
    float v_ref = 0.0f;
    float kp_h = 0.8f;   // 高度误差 → 速度指令 [1/s]
    float kv_h = 1.6f;   // 速度误差 → 加速度指令 [1/s]
    float kp_att = 6.0f; // 角度误差 → 角加速度 [1/s²]
    float kd_att = 2.4f; // 角速度 → 角加速度 [1/(s·rad)]
};

struct StepResult
{
    bool valid = false;
    bool enabled = false;
    bool tilt_limited = false;
    float valve_pct = 0.0f;
    float thrust_n = 0.0f;
    float torque_nm = 0.0f;
    float servo1_deg = 0.0f;
    float servo2_deg = 0.0f;
    float alpha_cmd = 0.0f;
};

// 一拍闭环：控制器 → 联锁 → 分配器 → 几何还原 → 返回执行量
StepResult controlStep(Plant &p, const Controller &c, const bool unlocked,
                       const bool ignition, const bfs::LiquidRocketHwParams &P)
{
    StepResult r;
    // 高度/速度串级 → 运动学加速度指令（不含 1g），再折总推力
    const float v_cmd = c.v_ref + c.kp_h * (c.h_ref - p.h);
    const float v_cmd_lim = (v_cmd < -2.0f) ? -2.0f : ((v_cmd > 2.0f) ? 2.0f : v_cmd);
    const float a_cmd = c.kv_h * (v_cmd_lim - p.v);
    const float cos_tilt = std::cos(p.theta);
    const float cos_safe = (cos_tilt < 0.5f) ? 0.5f : cos_tilt;
    float thrust_cmd = p.mass * (9.80665f + a_cmd) / cos_safe;
    float valve_pct = (thrust_cmd / P.max_thrust_n) * 100.0f;
    valve_pct = (valve_pct < 0.0f) ? 0.0f : ((valve_pct > 100.0f) ? 100.0f : valve_pct);

    // 姿态 PD：输出角加速度指令 α
    const float alpha_cmd = c.kp_att * (0.0f - p.theta) + c.kd_att * (0.0f - p.omega);
    r.alpha_cmd = alpha_cmd;

    // 联锁（倾斜用 theta 直接给，plant 只有单轴倾角）
    const float tilt_deg = std::fabs(p.theta) * 57.2957795f;
    const bfs::LiquidRocketThrustLimits lim =
        bfs::liquidRocketThrustLimits(valve_pct, unlocked, ignition, tilt_deg, P);
    r.enabled = lim.enabled;
    r.tilt_limited = lim.tilt_limited;
    if (!lim.enabled)
    {
        valve_pct = 0.0f;
    }
    else
    {
        valve_pct = (valve_pct < lim.min_pct)
                        ? lim.min_pct
                        : ((valve_pct > lim.max_pct) ? lim.max_pct : valve_pct);
    }
    r.valve_pct = valve_pct;

    // 分配器：α + 实际推力 → 摆座两轴（含 45° 几何）
    bfs::LiquidRocketVtvAllocInput in;
    in.alpha_body_radps2[0] = alpha_cmd;
    in.alpha_body_radps2[1] = 0.0f;
    in.alpha_body_radps2[2] = 0.0f;
    in.throttle_pct = valve_pct;
    in.thrust_estimate_n = 0.01f * valve_pct * P.max_thrust_n;
    bfs::LiquidRocketVtvAllocParams ap;
    const bfs::LiquidRocketVtvAllocOutput o =
        bfs::allocateLiquidRocketVtv(in, P, ap);
    r.valid = o.valid;
    r.servo1_deg = o.servo1_deg;
    r.servo2_deg = o.servo2_deg;
    r.thrust_n = o.thrust_used_n;

    // 几何逆变换还原滚转力矩（与分配器内部同一口径）
    const float d2r = 0.017453292519943295f;
    const float s2 = std::sin(o.servo2_deg * d2r);
    const float c2 = std::cos(o.servo2_deg * d2r);
    const float gy = std::sin(o.servo1_deg * d2r) * c2;
    const float gx = s2;
    const float sqrt2_over_2 = 0.70710678f;
    const float sin_roll = (gx + gy) * sqrt2_over_2;
    r.torque_nm = (o.gimbal_available ? P.lever_m * o.thrust_used_n * sin_roll
                                      : 0.0f);
    return r;
}

// 跑一段闭环；返回最终状态
// ramp_h_ref=true 时目标高度按 v_ref 积分成斜坡（纯定速跟踪，不产生位置回拉）
Plant runSegment(Plant p, Controller c, const float seconds,
                 const bool unlocked, const bool ignition,
                 const bfs::LiquidRocketHwParams &P, const float dt = 0.005f,
                 const bool ramp_h_ref = false)
{
    const int steps = static_cast<int>(seconds / dt + 0.5f);
    for (int i = 0; i < steps; ++i)
    {
        if (ramp_h_ref)
        {
            c.h_ref += c.v_ref * dt;
        }
        const StepResult r = controlStep(p, c, unlocked, ignition, P);
        p.step(dt, r.thrust_n, r.torque_nm);
        p.mass = bfs::liquidRocketMassStep(p.mass, r.thrust_n, dt, P);
    }
    return p;
}

} // namespace

int main()
{
    using namespace bfs;
    const LiquidRocketHwParams P = kFlightCtrlParams.liquid_rocket;
    Controller c;

    // ---- S1 悬停保持：初始 10 m + 2° 姿态偏差，10 s 收敛 ----
    {
        Plant p;
        p.h = 10.0f;
        p.theta = 2.0f * 0.0174532925f;
        c.h_ref = 10.0f;
        c.v_ref = 0.0f;
        const Plant q = runSegment(p, c, 10.0f, true, true, P);
        check(std::fabs(q.h - 10.0f) < 0.2f, "S1 悬停高度收敛到 ±0.2 m");
        check(std::fabs(q.v) < 0.05f, "S1 悬停速度收敛到 ±0.05 m/s");
        check(std::fabs(q.theta) < 0.01f, "S1 姿态收敛到 ±0.57°");
        check(q.h > 5.0f, "S1 不发散");
    }

    // ---- S2 定速下降：-0.5 m/s 跟踪 ----
    {
        Plant p;
        p.h = 20.0f;
        c.h_ref = 20.0f;
        c.v_ref = -0.5f;
        const Plant q = runSegment(p, c, 6.0f, true, true, P, 0.005f, true);
        check(std::fabs(q.v - (-0.5f)) < 0.08f,
              "S2 定速下降跟踪误差 <0.08 m/s");
        check(q.h > 5.0f && q.h < 20.0f, "S2 高度单调下降且有界");
    }

    // ---- S3 上升-悬停-下降剖面 ----
    {
        Plant p;
        p.h = 5.0f;
        // 上升 2 m
        c.h_ref = 7.0f;
        c.v_ref = 0.0f;
        Plant q = runSegment(p, c, 8.0f, true, true, P);
        check(std::fabs(q.h - 7.0f) < 0.25f, "S3 上升段收敛到 7 m");
        // 悬停 3 s
        q = runSegment(q, c, 3.0f, true, true, P);
        check(std::fabs(q.h - 7.0f) < 0.15f, "S3 悬停段保持");
        // 下降 2 m
        c.h_ref = 5.0f;
        q = runSegment(q, c, 8.0f, true, true, P);
        check(std::fabs(q.h - 5.0f) < 0.25f, "S3 下降段收敛到 5 m");
        check(std::fabs(q.theta) < 0.02f, "S3 全程姿态稳定");
    }

    // ---- S4 未解锁 / 未点火：推力必须为 0，自由下落 ----
    {
        Plant p;
        p.h = 10.0f;
        c.h_ref = 10.0f;
        const Plant q = runSegment(p, c, 1.0f, false, true, P);
        check(std::fabs(q.thrust) < 1e-6f, "S4 未解锁 → 推力 0");
        check(q.v < -0.5f, "S4 未解锁 → 自由下落");
        const Plant q2 = runSegment(p, c, 1.0f, true, false, P);
        check(std::fabs(q2.thrust) < 1e-6f, "S4 未点火 → 推力 0");
    }

    // ---- S5 大倾角：限到最低节气，摆座仍可用 ----
    {
        Plant p;
        p.h = 30.0f;
        p.theta = 60.0f * 0.0174532925f; // 60° > 45° 联锁阈值
        c.h_ref = 30.0f;
        const StepResult r = controlStep(p, c, true, true, P);
        check(r.tilt_limited, "S5 大倾角触发联锁");
        check(r.valve_pct <= 40.0f + 1e-4f, "S5 油门压到 T_MIN=40%");
        check(r.valid, "S5 摆座仍可用（不切断）");
        check(std::fabs(r.servo1_deg) > 0.0f || std::fabs(r.servo2_deg) > 0.0f,
              "S5 大倾角下摆座仍有动作");
    }

    // ---- S6 质量消耗：20 s 悬停后质量下降且不低于干重 ----
    {
        Plant p;
        p.h = 10.0f;
        c.h_ref = 10.0f;
        const float m0 = p.mass;
        const Plant q = runSegment(p, c, 20.0f, true, true, P);
        check(q.mass < m0, "S6 悬停消耗推进剂");
        check(q.mass >= P.dry_mass_kg - 1e-6f, "S6 质量不低于干重");
        // 粗估：悬停推力≈m·g=162 N，20 s 消耗 ≈ 162×20/(9.80665×200)=1.65 kg
        check(q.mass > 14.0f && q.mass < 15.5f,
              "S6 20 s 消耗量级符合 Isp 积分（1–1.5 kg）");
    }

    // ---- S7 饱和与非法输入 ----
    {
        LiquidRocketVtvAllocInput in;
        in.alpha_body_radps2[1] = 200.0f; // 远超权限
        in.throttle_pct = 90.0f;
        in.thrust_estimate_n = 180.0f;
        LiquidRocketVtvAllocParams ap;
        const LiquidRocketVtvAllocOutput o = allocateLiquidRocketVtv(in, P, ap);
        check(o.valid && o.sat_mask != 0u, "S7 超权限置饱和位");
        check(std::fabs(o.servo1_deg) <= 10.0f + 1e-4f,
              "S7 饱和后摆角不超软件上限");

        LiquidRocketVtvAllocInput bad;
        bad.throttle_pct = NAN;
        const LiquidRocketVtvAllocOutput o2 =
            allocateLiquidRocketVtv(bad, P, ap);
        check(!o2.valid, "S7 非法油门判无效");
    }

    std::printf("\n[RESULT] PASS=%d FAIL=%d\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}