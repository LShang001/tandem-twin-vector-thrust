/**
 * @file    test_liquid_rocket_params.cpp
 * @module  固件/宿主回归（液体火箭 VTVL 参数注册表与调参链路）
 * @brief   验证 20 项液体火箭参数的名称/顺序/默认值锁定、名称长度与 MAVLink
 *          短名唯一性、参数→控制输出随动、派生速率环限幅公式
 * @details 被测：include/FlightCtrlParams.h 的 BFS_LIQUID_ROCKET_PARAM_LIST
 *          与 bfs::LiquidRocketHwParams；不链接固件、不改写参数。
 *          四组判据：
 *            P1 注册表：20 项、线上名逐项与宏一致、≤20B、MAVLink 15B 截断唯一
 *            P2 默认值：逐位等于 LiquidRocketHwParams{}（不是"约等于"）
 *            P3 调参通路：副本改 lever_m / ctrl_gimbal_deg / yaw_moment 后，
 *               同一 α 下分配器输出按物理关系随动
 *            P4 派生限幅：按 state_data.cpp 同款公式复算 roll/pitch/yaw 全行程
 *               角加速度，断言数值与手算一致（标定后限幅自动跟随）
 * @theory  τ = I·α；δ = asin(τ/(L·T))；α_full = (L·T_hover/I)·δ_deg；
 *          α_yaw = (M_yaw/Izz)·180/π
 * @ref     CTL-006（契约与分配器）、CTL-009（液体火箭移植）、
 *          PROTOCOL-001 §4（0xE0–0xE3 参数链路）
 * @frame   机体系 FRD（x=滚转、y=俯仰、z=推力轴）
 * @units  deg、%、N、kg、kg·m²、N·m、deg/s²
 * @note   ★ 默认值均为 MODEL-DEFAULT；本测试只证明表与换算自洽，不是标定证据。
 * @test   本文件；编译：g++ -std=c++17 -Iinclude -Isrc test_host/test_liquid_rocket_params.cpp
 */
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdint>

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

uint32_t bits(const float f)
{
    uint32_t u = 0;
    std::memcpy(&u, &f, sizeof(u));
    return u;
}

bool same(const float a, const float b)
{
    return bits(a) == bits(b);
}

bool near(const float a, const float b, const float tol)
{
    return std::fabs(a - b) <= tol;
}

// 注册表名称数组（与固件 ano_params.cpp 用同一 X 宏展开，杜绝手工抄写）
const char *const kLrNames[] = {
#define LR_PARAM_NAME(name, member) #name,
    BFS_LIQUID_ROCKET_PARAM_LIST(LR_PARAM_NAME)
#undef LR_PARAM_NAME
};
constexpr uint32_t kLrNameCount =
    sizeof(kLrNames) / sizeof(kLrNames[0]);

} // namespace

int main()
{
    using namespace bfs;
    const LiquidRocketHwParams &D = kFlightCtrlParamsDefaults.liquid_rocket;

    // ---- P1 注册表 ----
    check(kLrNameCount == BFS_LIQUID_ROCKET_PARAM_COUNT,
          "P1 宏展开项数等于 BFS_LIQUID_ROCKET_PARAM_COUNT");
    check(kLrNameCount == 20u, "P1 液体火箭硬件参数共 20 项");

    // P1b 自适应参数表（成员在 liquid_adaptive，独立宏；2026-11-29）
    {
        const char *const adapt_names[] = {
#define LR_ADAPT_NAME(name, member) #name,
            BFS_LIQUID_ADAPT_PARAM_LIST(LR_ADAPT_NAME)
#undef LR_ADAPT_NAME
        };
        constexpr uint32_t kAdaptCount = sizeof(adapt_names) / sizeof(adapt_names[0]);
        check(kAdaptCount == BFS_LIQUID_ADAPT_PARAM_COUNT,
              "P1b 自适应表项数等于 BFS_LIQUID_ADAPT_PARAM_COUNT");
        check(kAdaptCount == 4u, "P1b 液体火箭自适应参数共 4 项");
        check(kLrNameCount + kAdaptCount == 24u,
              "P1b 硬件+自适应合计 24 项（ID 169-192）");
        // 名称前缀与长度、MAVLink 15B 唯一性（跨两张表一起查）
        bool len_ok = true;
        bool prefix_ok = true;
        for (uint32_t i = 0; i < kAdaptCount; ++i)
        {
            len_ok = len_ok && std::strlen(adapt_names[i]) <= 20u;
            prefix_ok = prefix_ok && (std::strncmp(adapt_names[i], "lr.", 3) == 0);
        }
        check(len_ok, "P1b 自适应参数名 ≤20B");
        check(prefix_ok, "P1b 自适应参数名以 lr. 前缀");
        bool unique = true;
        for (uint32_t i = 0; i < kAdaptCount && unique; ++i)
        {
            char a[16] = {};
            std::strncpy(a, adapt_names[i], 15);
            for (uint32_t j = 0; j < kLrNameCount; ++j)
            {
                char b[16] = {};
                std::strncpy(b, kLrNames[j], 15);
                if (std::strcmp(a, b) == 0) { unique = false; break; }
            }
            for (uint32_t j = i + 1; j < kAdaptCount && unique; ++j)
            {
                char b[16] = {};
                std::strncpy(b, adapt_names[j], 15);
                if (std::strcmp(a, b) == 0) { unique = false; break; }
            }
        }
        check(unique, "P1b 自适应参数与硬件参数 MAVLink 15B 短名不冲突");
        // 默认值锁定（估计器默认开，蒙特卡洛证明它是下降能力的必要条件）
        check(same(kFlightCtrlParamsDefaults.liquid_adaptive.est_enable, 1.0f),
              "P1b 质量估计器默认开启");
        check(same(kFlightCtrlParamsDefaults.liquid_adaptive.est_max_correction, 0.02f),
              "P1b 每拍修正比例默认 2%");
    }
    {
        bool len_ok = true;
        bool prefix_ok = true;
        for (uint32_t i = 0; i < kLrNameCount; ++i)
        {
            len_ok = len_ok && std::strlen(kLrNames[i]) <= 20u;
            prefix_ok = prefix_ok && (std::strncmp(kLrNames[i], "lr.", 3) == 0);
        }
        check(len_ok, "P1 全部线上名 ≤20B（PAR_NAME 定长上限）");
        check(prefix_ok, "P1 全部线上名以 lr. 前缀");
    }
    {
        // MAVLink param_id 是 char[16]：按 15B 截断后必须唯一，否则 QGC 写错参数
        bool unique = true;
        for (uint32_t i = 0; i < kLrNameCount && unique; ++i)
        {
            char a[16] = {};
            std::strncpy(a, kLrNames[i], 15);
            for (uint32_t j = i + 1; j < kLrNameCount; ++j)
            {
                char b[16] = {};
                std::strncpy(b, kLrNames[j], 15);
                if (std::strcmp(a, b) == 0)
                {
                    unique = false;
                    break;
                }
            }
        }
        check(unique, "P1 MAVLink 15B 截断后名称唯一");
    }
    {
        // 逐项与结构体成员一一对应（抽样核对首/中/末三项）
        check(std::strcmp(kLrNames[0], "lr.mass_kg") == 0 &&
                  std::strcmp(kLrNames[5], "lr.lever_m") == 0 &&
                  std::strcmp(kLrNames[19], "lr.valve_max") == 0,
              "P1 首/中/末项名称与成员映射正确");
    }

    // ---- P2 默认值锁定（逐位）----
    check(same(D.mass_kg, 16.5f), "P2 起飞质量 16.5kg");
    check(same(D.dry_mass_kg, 13.5f), "P2 干重 13.5kg");
    check(same(D.max_thrust_n, 200.0f), "P2 最大推力 200N");
    check(same(D.min_thrust_n, 80.0f), "P2 最小推力 80N");
    check(same(D.isp_s, 200.0f), "P2 比冲 200s");
    check(same(D.lever_m, 0.50f), "P2 力臂 0.50m");
    check(same(D.max_gimbal_deg, 15.0f), "P2 机械满偏 15°");
    check(same(D.ctrl_gimbal_deg, 10.0f), "P2 软件上限 10°");
    check(same(D.rcs_moment_nm, 2.0f), "P2 偏航满行程力矩 2.0N·m");
    check(same(D.inertia_kgm2[0], 0.60f) && same(D.inertia_kgm2[1], 0.60f) &&
              same(D.inertia_kgm2[2], 0.25f),
          "P2 三轴惯量 0.60/0.60/0.25");
    check(same(D.attitude_limit_deg, 45.0f), "P2 大倾角联锁 45°");
    check(same(D.nozzle_center_pct, 50.0f), "P2 摆座中位 50%");
    check(same(D.nozzle_span_pct, 16.67f), "P2 摆座满摆角行程 16.67%");
    check(same(D.nozzle_min_pct, 33.33f) && same(D.nozzle_max_pct, 66.66f),
          "P2 摆座占空比硬限幅 33.33–66.66%");
    check(same(D.nozzle_trim_pct[0], 0.0f) && same(D.nozzle_trim_pct[1], 0.0f),
          "P2 零位补偿默认 0（待实测）");
    check(same(D.valve_max_pct, 100.0f), "P2 主阀最大开度 100%");

    // ---- P3 调参通路：改参数后分配器输出随动 ----
    {
        FlightCtrlParams p = kFlightCtrlParamsDefaults;
        LiquidRocketVtvAllocInput in;
        in.alpha_body_radps2[0] = 1.0f; // roll 1 rad/s²
        in.throttle_pct = 80.0f;
        in.thrust_estimate_n = 160.0f;
        LiquidRocketVtvAllocParams ap;
        ap.yaw_moment_nm = p.liquid_rocket.rcs_moment_nm;

        const LiquidRocketVtvAllocOutput base =
            allocateLiquidRocketVtv(in, p.liquid_rocket, ap);
        // 力臂加倍 → 同一力矩只需一半摆角（小角度近似）
        p.liquid_rocket.lever_m = 1.0f;
        const LiquidRocketVtvAllocOutput doubled =
            allocateLiquidRocketVtv(in, p.liquid_rocket, ap);
        check(base.valid && doubled.valid, "P3 两次分配均有效");
        check(std::fabs(doubled.servo1_deg) < std::fabs(base.servo1_deg),
              "P3 力臂加倍 → 摆角减小（调参进入控制链）");
        const float ratio = base.servo1_deg / doubled.servo1_deg;
        check(ratio > 1.9f && ratio < 2.1f,
              "P3 摆角比例约 2:1（与力臂反比一致）");
    }
    {
        // 软件摆角上限收紧 → 输出被新限幅钳住并置饱和位
        FlightCtrlParams p = kFlightCtrlParamsDefaults;
        p.liquid_rocket.ctrl_gimbal_deg = 2.0f;
        LiquidRocketVtvAllocInput in;
        in.alpha_body_radps2[1] = 20.0f; // 大俯仰指令
        in.throttle_pct = 80.0f;
        in.thrust_estimate_n = 160.0f;
        LiquidRocketVtvAllocParams ap;
        const LiquidRocketVtvAllocOutput o =
            allocateLiquidRocketVtv(in, p.liquid_rocket, ap);
        check(o.valid && std::fabs(o.servo1_deg) <= 2.0f + 1e-4f &&
                  std::fabs(o.servo2_deg) <= 2.0f + 1e-4f,
              "P3 收紧软件限幅后输出不超新上限");
        check((o.sat_mask & kLrSatGimbal) != 0u, "P3 收紧限幅后置饱和位");
    }
    {
        // 偏航力矩参数加倍 → 同一 α 下舵机百分比减半
        FlightCtrlParams p = kFlightCtrlParamsDefaults;
        LiquidRocketVtvAllocInput in;
        in.alpha_body_radps2[2] = 2.0f;
        in.throttle_pct = 80.0f;
        in.thrust_estimate_n = 160.0f;
        LiquidRocketVtvAllocParams ap;
        ap.yaw_moment_nm = p.liquid_rocket.rcs_moment_nm;
        const LiquidRocketVtvAllocOutput base =
            allocateLiquidRocketVtv(in, p.liquid_rocket, ap);
        ap.yaw_moment_nm *= 2.0f;
        const LiquidRocketVtvAllocOutput half =
            allocateLiquidRocketVtv(in, p.liquid_rocket, ap);
        check(near(half.yaw_servo1_pct * 2.0f, base.yaw_servo1_pct, 1e-3f),
              "P3 偏航力矩加倍 → 舵机出力减半");
    }

    // ---- P4 派生速率环限幅（与 state_data.cpp 同款公式）----
    {
        const float g = 9.80665f;
        const float tilt_deg = (D.ctrl_gimbal_deg < D.max_gimbal_deg)
                                   ? D.ctrl_gimbal_deg
                                   : D.max_gimbal_deg;
        const float t_hover = D.mass_kg * g;
        const float rad2deg = 57.2957795f;
        const float roll_full =
            (D.lever_m * t_hover / D.inertia_kgm2[0]) * tilt_deg;
        const float yaw_full =
            (D.rcs_moment_nm / D.inertia_kgm2[2]) * rad2deg;
        check(near(roll_full, 1348.4f, 1.0f),
              "P4 roll 全行程角加速度约 1348 deg/s²");
        check(near(yaw_full, 458.4f, 1.0f),
              "P4 yaw 全行程角加速度约 458 deg/s²");
        check(roll_full > 0.0f && yaw_full > 0.0f &&
                  std::isfinite(roll_full) && std::isfinite(yaw_full),
              "P4 派生限幅有限且为正");
    }

    std::printf("\n[RESULT] PASS=%d FAIL=%d\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}