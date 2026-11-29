/**
 * @file    test_liquid_rocket_vtv.cpp
 * @module  固件/宿主回归（液体火箭 VTVL 机型层：几何/联锁/分配器）
 * @brief   验证 LiquidRocketVtvControl.h 的 45° 摆座几何、推力联锁、实飞构型
 *          三轴分配与质量消耗；纯数学用例，不接 plant
 * @details 被测：include/LiquidRocketVtvControl.h（纯函数）与
 *          include/FlightCtrlParams.h 的液体火箭默认参数。
 *          判据分四组：
 *            G1 参数与默认值锁定（质量/推力/摆角/几何枚举）
 *            G2 摆座几何：零位、正交性、限幅、NaN
 *            G3 推力联锁：未解锁/未点火/大倾角
 *            G4 分配器：τ=I·α、摆座饱和、偏航单侧、推力不足
 *            G5 质量消耗：Isp 积分与干重下限
 * @theory  τ = I·α；δ = asin(τ/(L·T))；45° 正交分解 gx/gy；
 *          m_dot = T/(g0·Isp)
 * @ref     THY-003 §3、CTL-003、CTL-006、源工程 VTVL_LiquidRocket_FC
 * @frame   机体系 FRD（x=滚转、y=俯仰、z=推力轴）
 * @units  deg、%、N、kg、kg·m²、rad/s²
 * @note   ★ MODEL-DEFAULT 参数，结论只证明换算自洽，不是实机标定证据。
 * @test   本文件；编译：g++ -std=c++17 -Iinclude -Isrc test_host/test_liquid_rocket_vtv.cpp
 */
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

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

bool near(const float a, const float b, const float tol)
{
    return std::fabs(a - b) <= tol;
}

constexpr float kDeg2Rad = 0.017453292519943295f;
constexpr float kRad2Deg = 57.29577951308232f;

} // namespace

int main()
{
    using namespace bfs;
    const LiquidRocketHwParams P = kFlightCtrlParams.liquid_rocket;

    // ---- G1 参数与默认值 ----
    check(liquidRocketParamsValid(P), "G1 默认参数有效");
    check(near(P.mass_kg, 16.5f, 1e-6f), "G1 起飞质量 16.5kg");
    check(near(P.dry_mass_kg, 13.5f, 1e-6f), "G1 干重 13.5kg");
    check(near(P.max_thrust_n, 200.0f, 1e-6f), "G1 最大推力 200N");
    check(near(P.min_thrust_n, 80.0f, 1e-6f), "G1 最小推力 80N");
    check(near(liquidRocketGimbalLimitDeg(P), 10.0f, 1e-6f),
          "G1 联合摆角限幅取 min(机械15,软件10)=10");
    check(P.nozzle_frame == LiquidRocketNozzleFrame::Gimbal45,
          "G1 默认几何为 45° 万向节");

    LiquidRocketHwParams bad = P;
    bad.max_thrust_n = -1.0f;
    check(!liquidRocketParamsValid(bad), "G1 负推力判非法");
    bad = P;
    bad.ctrl_gimbal_deg = 20.0f; // 大于机械满偏：参数本身合法（限幅取小）
    check(liquidRocketParamsValid(bad), "G1 软件限幅大于机械仍合法");

    // ---- G2 摆座几何 ----
    {
        const LiquidRocketNozzleAngles z =
            liquidRocketNozzleAngles(0.0f, 0.0f, P);
        check(z.valid && near(z.servo1_deg, 0.0f, 1e-5f) &&
                  near(z.servo2_deg, 0.0f, 1e-5f),
              "G2 零修正角 → 两舵机零位");
    }
    {
        // 纯 roll：两路同号；球面投影使 servo1 略大于 servo2（cos 补偿）
        const float r = 5.0f;
        const LiquidRocketNozzleAngles a =
            liquidRocketNozzleAngles(r, 0.0f, P);
        check(a.valid && a.servo1_deg > 0.0f && a.servo2_deg > 0.0f,
              "G2 纯滚转 → 两舵机同号");
        check(std::fabs(a.servo1_deg - a.servo2_deg) < 0.05f,
              "G2 纯滚转两路幅值接近（球面补偿差 <0.05°）");
        const float expect2 =
            std::asin(std::sin(r * kDeg2Rad) * 0.70710678f) * kRad2Deg;
        check(near(a.servo2_deg, expect2, 1e-3f), "G2 纯滚转 servo2 符合几何");
        check(a.servo1_deg >= a.servo2_deg, "G2 纯滚转 servo1 ≥ servo2（cos 补偿方向）");
    }
    {
        // 纯 pitch：两路反号，幅值近似相等（差同样只来自球面补偿）
        const float p = 4.0f;
        const LiquidRocketNozzleAngles a =
            liquidRocketNozzleAngles(0.0f, p, P);
        check(a.valid && a.servo1_deg < 0.0f && a.servo2_deg > 0.0f,
              "G2 纯俯仰 → 两舵机反号");
        check(std::fabs(a.servo1_deg + a.servo2_deg) < 0.05f,
              "G2 纯俯仰两路幅值接近（球面补偿差 <0.05°）");
    }
    {
        // 大输入必须被限幅到软件上限，不产生 NaN
        const LiquidRocketNozzleAngles a =
            liquidRocketNozzleAngles(60.0f, 45.0f, P);
        check(a.valid && a.saturated, "G2 大修正角标记饱和");
        check(std::fabs(a.servo1_deg) <= 10.0f + 1e-4f &&
                  std::fabs(a.servo2_deg) <= 10.0f + 1e-4f,
              "G2 输出不超过软件摆角上限");
        check(std::isfinite(a.servo1_deg) && std::isfinite(a.servo2_deg),
              "G2 大输入无 NaN（asin 钳位）");
    }
    {
        const LiquidRocketNozzleAngles a =
            liquidRocketNozzleAngles(NAN, 0.0f, P);
        check(!a.valid && near(a.servo1_deg, 0.0f, 1e-9f),
              "G2 NaN 输入判非法且回零");
    }
    {
        // Direct 几何：两轴直连
        LiquidRocketHwParams d = P;
        d.nozzle_frame = LiquidRocketNozzleFrame::Direct;
        const LiquidRocketNozzleAngles a =
            liquidRocketNozzleAngles(3.0f, -2.0f, d);
        check(near(a.servo1_deg, -2.0f, 1e-5f) &&
                  near(a.servo2_deg, 3.0f, 1e-5f),
              "G2 Direct 几何：伺服1=俯仰、伺服2=滚转");
    }

    // ---- G3 推力联锁 ----
    {
        const LiquidRocketThrustLimits l =
            liquidRocketThrustLimits(60.0f, false, true, 0.0f, P);
        check(!l.enabled && near(l.max_pct, 0.0f, 1e-9f),
              "G3 未解锁 → 推力禁用");
        const LiquidRocketThrustLimits l2 =
            liquidRocketThrustLimits(60.0f, true, false, 0.0f, P);
        check(!l2.enabled, "G3 未点火 → 推力禁用");
        const LiquidRocketThrustLimits l3 =
            liquidRocketThrustLimits(60.0f, true, true, 0.0f, P);
        check(l3.enabled && near(l3.max_pct, 100.0f, 1e-6f) &&
                  !l3.tilt_limited,
              "G3 解锁+点火+直立 → 全油门区间");
        const LiquidRocketThrustLimits l4 =
            liquidRocketThrustLimits(60.0f, true, true, 60.0f, P);
        check(l4.enabled && l4.tilt_limited &&
                  near(l4.max_pct, 40.0f, 1e-4f),
              "G3 大倾角 → 限到 T_MIN/T_MAX=40%");
    }

    // ---- G4 分配器 ----
    {
        LiquidRocketVtvAllocInput in;
        in.alpha_body_radps2[0] = 1.0f; // roll 1 rad/s²
        in.throttle_pct = 80.0f;        // 160 N
        in.thrust_estimate_n = 160.0f;
        LiquidRocketVtvAllocParams ap;
        const LiquidRocketVtvAllocOutput o = allocateLiquidRocketVtv(in, P, ap);
        check(o.valid && o.gimbal_available, "G4 分配有效且摆座可用");
        check(near(o.torque_requested_nm[0], 0.60f, 1e-4f),
              "G4 τx = Ixx·α = 0.60 N·m");
        check(near(o.torque_achieved_nm[0], 0.60f, 5e-3f),
              "G4 摆座实际力矩与请求一致（未饱和）");
        check(o.torque_residual_nm < 5e-3f, "G4 未饱和时残差近零");
        check(near(o.valve_pct, 80.0f, 1e-6f), "G4 阀门开度=油门");
    }
    {
        // 偏航：τz = Izz·αz = 0.25×2 = 0.5 N·m，满行程 2 N·m → u=0.25
        LiquidRocketVtvAllocInput in;
        in.alpha_body_radps2[2] = 2.0f;
        in.throttle_pct = 80.0f;
        in.thrust_estimate_n = 160.0f;
        LiquidRocketVtvAllocParams ap;
        const LiquidRocketVtvAllocOutput o = allocateLiquidRocketVtv(in, P, ap);
        check(o.valid && near(o.yaw_servo1_pct, 25.0f, 1e-3f) &&
                  near(o.yaw_servo2_pct, 0.0f, 1e-6f),
              "G4 正偏航 → 舵1 出力 25%、舵2 零");
        in.alpha_body_radps2[2] = -2.0f;
        const LiquidRocketVtvAllocOutput o2 =
            allocateLiquidRocketVtv(in, P, ap);
        check(o2.valid && near(o2.yaw_servo1_pct, 0.0f, 1e-6f) &&
                  near(o2.yaw_servo2_pct, 25.0f, 1e-3f),
              "G4 负偏航 → 舵2 出力 25%、舵1 零");
    }
    {
        // 推力不足：摆座无权限，α 不被放大（输出归中）
        LiquidRocketVtvAllocInput in;
        in.alpha_body_radps2[1] = 3.0f;
        in.throttle_pct = 5.0f;
        in.thrust_estimate_n = 10.0f;
        LiquidRocketVtvAllocParams ap;
        const LiquidRocketVtvAllocOutput o = allocateLiquidRocketVtv(in, P, ap);
        check(o.valid && !o.gimbal_available, "G4 低推力 → 摆座不可用");
        check(near(o.servo1_deg, 0.0f, 1e-6f) &&
                  near(o.servo2_deg, 0.0f, 1e-6f),
              "G4 低推力摆座归中");
        check((o.sat_mask & kLrSatLowThrust) != 0u, "G4 置低推力饱和位");
    }
    {
        // 饱和：大 α 必须被权限钳位并报残差
        LiquidRocketVtvAllocInput in;
        in.alpha_body_radps2[1] = 100.0f;
        in.throttle_pct = 80.0f;
        in.thrust_estimate_n = 160.0f;
        LiquidRocketVtvAllocParams ap;
        const LiquidRocketVtvAllocOutput o = allocateLiquidRocketVtv(in, P, ap);
        check(o.valid && (o.sat_mask & (kLrSatGimbal | kLrSatPitch)) != 0u,
              "G4 大 α 置摆座饱和位");
        check(o.torque_residual_nm > 1.0f, "G4 饱和时残差显著");
        check(std::fabs(o.servo1_deg) <= 10.0f + 1e-4f &&
                  std::fabs(o.servo2_deg) <= 10.0f + 1e-4f,
              "G4 饱和后输出仍在软件限幅内");
    }
    {
        LiquidRocketVtvAllocInput in;
        in.alpha_body_radps2[0] = NAN;
        in.throttle_pct = 50.0f;
        in.thrust_estimate_n = 100.0f;
        LiquidRocketVtvAllocParams ap;
        const LiquidRocketVtvAllocOutput o = allocateLiquidRocketVtv(in, P, ap);
        check(!o.valid && (o.sat_mask & kLrSatInvalid) != 0u,
              "G4 NaN α 判非法");
    }

    // ---- G5 质量消耗 ----
    {
        const float m1 = liquidRocketMassStep(16.5f, 200.0f, 0.005f, P);
        const float expect = 16.5f - 200.0f * 0.005f / (9.80665f * 200.0f);
        check(near(m1, expect, 1e-6f), "G5 单步质量消耗符合 m_dot");
        const float m2 = liquidRocketMassStep(13.5001f, 200.0f, 0.005f, P);
        check(near(m2, 13.5f, 1e-6f), "G5 质量不低于干重");
        const float m3 = liquidRocketMassStep(16.5f, 0.0f, 0.005f, P);
        check(near(m3, 16.5f, 1e-6f), "G5 零推力不消耗");
    }

    std::printf("\n[RESULT] PASS=%d FAIL=%d\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}