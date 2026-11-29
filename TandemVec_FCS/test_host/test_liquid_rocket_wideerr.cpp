/**
 * @file    test_liquid_rocket_wideerr.cpp
 * @module  固件/宿主评估（液体火箭大范围模型误差与强适应验证）
 * @brief   把推力模型误差从 ±30% 扩到 0.15~6.0 倍，并叠加非线性推力曲线、
 *          时变推力衰减、推力死区、Isp 误差、起飞质量偏差，量化自适应层的
 *          真实适用边界与失效形态
 * @details 六组判据：
 *          W1 极端比例误差扫描：ratio 0.15~6.0（推力模型/真值），找自补偿边界
 *          W2 非线性推力曲线：T = Tmax·(valve/100)^n，n=0.6~1.6
 *          W3 时变推力衰减：飞行中 Tmax 每秒衰减 1%~8%（模拟贮箱压力下降）
 *          W4 推力死区：valve < d 时无推力，d=0~10%
 *          W5 复合误差：推力 × Isp × 起飞质量三者同时偏
 *          W6 失效形态：越界后是否安全退回（不振荡、不发散）
 * @theory  等效质量 m_eq = m_true × (T_model/T_true)。推力模型偏 ratio 倍时
 *          m_eq = m_true × ratio。自适应成立的前提是 m_eq 落在观测门内。
 * @ref     CTL-009 §6.2、include/LiquidRocketAdaptive.h
 * @frame   机体系 FRD；推力沿 −z_b
 * @units   kg、N、m/s²、m、s、%、倍
 * @note   ★ plant 真值与控制器认知分离。全部参数 MODEL-DEFAULT。
 *          ★ 本测试的目的是"找出算法在什么误差下失效"，不是证明它万能。
 * @test   本文件；stdout = 结论表 + 断言，返回码即结论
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

/** @brief 推力模型描述：控制器用它算阀门，真值可能是非线性/时变的 */
struct ThrustModel
{
    float tmax_model = 200.0f;   // 控制器认知的最大推力
    float tmax_true = 200.0f;    // 真值最大推力（可时变）
    float exponent_true = 1.0f;  // 真值推力曲线指数（1=线性）
    float deadband_pct = 0.0f;   // 真值死区 [%]
    float decay_per_s = 0.0f;    // 真值每秒衰减比例（0.02 = 每秒掉 2%）

    /** @brief 阀门% → 真值推力 [N]，t 为飞行时间 [s] */
    float trueThrust(const float valve_pct, const float t) const
    {
        if (valve_pct <= deadband_pct) return 0.0f;
        // 死区后重新归一化到 0-100%
        const float span = 100.0f - deadband_pct;
        if (span <= 1.0f) return 0.0f;
        const float u = (valve_pct - deadband_pct) / span; // 0..1
        float tmax = tmax_true;
        if (decay_per_s > 0.0f)
        {
            tmax *= (1.0f - decay_per_s * t);
            if (tmax < tmax_true * 0.2f) tmax = tmax_true * 0.2f;
        }
        return tmax * std::pow(u, exponent_true);
    }
};

struct VertPlant
{
    float h = 2.0f;
    float v = 0.0f;
    float mass = 16.5f;
    float dry = 13.5f;
    float isp_true = 200.0f;
    float thrust = 0.0f;
    float last_touch_v = 0.0f;
    bool touched = false;

    void step(const float T)
    {
        const float a = (T - mass * kG0) / mass;
        v += a * kDt;
        h += v * kDt;
        thrust = T;
        if (T > 0.0f)
        {
            mass -= T * kDt / (kG0 * isp_true);
            if (mass < dry) mass = dry;
        }
        if (h < 0.0f)
        {
            h = 0.0f;
            touched = true;
            if (v < 0.0f) { last_touch_v = v; v = 0.0f; }
        }
    }
    float accelZ() const { return -thrust / mass; }
};

struct WideCfg
{
    bfs::LiquidRocketHwParams p;
    bfs::LiquidRocketMassEstimatorParams ep;
    ThrustModel model;
    VertPlant plant;
    float target_v = -0.4f;
    float kp_v = 1.6f;
    float seconds = 16.0f;
    bool use_estimator = true;
};

struct WideResult
{
    float touchdown_v = 0.0f;
    float est_mass = 0.0f;
    float true_mass = 0.0f;
    float eq_ratio = 0.0f;   // est/true
    bool touched = false;
    bool stable = true;
    uint32_t updates = 0;
    uint32_t rejects = 0;
    bool below_dry = false;
};

WideResult runWide(const WideCfg &cfg)
{
    WideResult r;
    VertPlant pl = cfg.plant;
    bfs::LiquidRocketMassEstimator est;
    bfs::liquidRocketMassEstimateInit(est, cfg.p, cfg.ep);

    const int steps = static_cast<int>(cfg.seconds / kDt + 0.5f);
    for (int i = 0; i < steps; ++i)
    {
        const float t = i * kDt;
        const float m_ctrl = cfg.use_estimator
                                 ? bfs::liquidRocketControlMass(est, cfg.p)
                                 : cfg.p.mass_kg;
        const float a_cmd = cfg.kp_v * (cfg.target_v - pl.v);
        float thrust_cmd = m_ctrl * (kG0 + a_cmd);
        if (thrust_cmd < 0.0f) thrust_cmd = 0.0f;
        float valve = 100.0f * thrust_cmd / cfg.p.max_thrust_n;
        if (valve > 100.0f) valve = 100.0f;
        if (valve < 40.0f) valve = 40.0f;

        const float t_true = cfg.model.trueThrust(valve, t);
        pl.step(t_true);

        // 估计器拿模型口径的推力（线性 valve/100 × tmax_model）
        const float t_model = 0.01f * valve * cfg.p.max_thrust_n;
        bfs::liquidRocketMassEstimateStep(est, t_model, pl.accelZ(), 0.0f, kDt,
                                          cfg.p, cfg.ep);
        if (!std::isfinite(pl.h) || !std::isfinite(pl.v) ||
            std::fabs(pl.v) > 50.0f)
        {
            r.stable = false;
            break;
        }
        if (pl.touched) break;
    }
    r.touchdown_v = pl.last_touch_v;
    r.touched = pl.touched;
    r.est_mass = est.mass_kg;
    r.true_mass = pl.mass;
    r.eq_ratio = (pl.mass > 1e-3f) ? (est.mass_kg / pl.mass) : 0.0f;
    r.updates = est.update_count;
    r.rejects = est.reject_count;
    r.below_dry = est.effective_mass_below_dry;
    return r;
}

WideCfg baseCfg()
{
    WideCfg c;
    c.p = kFlightCtrlParamsDefaults.liquid_rocket;
    c.plant.mass = c.p.mass_kg;
    c.plant.dry = c.p.dry_mass_kg;
    c.plant.isp_true = c.p.isp_s;
    return c;
}

} // namespace

int main()
{
    std::fprintf(stderr, "case,param,ratio,est_mass,true_mass,touchdown_v,"
                         "touched,stable,updates,rejects,below_dry\n");

    // ========================================================================
    // W1 极端比例误差：ratio 0.15 ~ 6.0
    // ========================================================================
    {
        std::printf("W1 极端推力模型误差（ratio = Tmax_model/Tmax_true）:\n");
        const float ratios[] = {0.15f, 0.25f, 0.35f, 0.50f, 0.70f, 1.00f,
                                1.50f, 2.00f, 3.00f, 4.50f, 6.00f};
        int ok_count = 0;
        int total = 0;
        float worst_err = 0.0f;
        for (float ratio : ratios)
        {
            WideCfg c = baseCfg();
            c.p.max_thrust_n = 200.0f * ratio;
            c.p.min_thrust_n = 80.0f * ratio;
            c.model.tmax_model = c.p.max_thrust_n;
            c.model.tmax_true = 200.0f;
            const WideResult r = runWide(c);
            const float verr = std::fabs(r.touchdown_v - c.target_v);
            const bool ok = r.touched && verr < 0.15f && r.stable;
            ++total;
            if (ok) ++ok_count;
            if (verr > worst_err) worst_err = verr;
            std::printf("  ratio=%.2f: eq=%.3f v_td=%.4f err=%.4f t=%d s=%d "
                        "upd=%u rej=%u dry=%d\n",
                        static_cast<double>(ratio), static_cast<double>(r.eq_ratio),
                        static_cast<double>(r.touchdown_v),
                        static_cast<double>(verr), r.touched ? 1 : 0,
                        r.stable ? 1 : 0, r.updates, r.rejects,
                        r.below_dry ? 1 : 0);
            std::fprintf(stderr, "W1,%.2f,%.3f,%.3f,%.3f,%.4f,%d,%d,%u,%u,%d\n",
                         static_cast<double>(ratio),
                         static_cast<double>(r.eq_ratio),
                         static_cast<double>(r.est_mass),
                         static_cast<double>(r.true_mass),
                         static_cast<double>(r.touchdown_v), r.touched ? 1 : 0,
                         r.stable ? 1 : 0, r.updates, r.rejects,
                         r.below_dry ? 1 : 0);
        }
        std::printf("  → 达标 %d/%d，最差误差 %.4f m/s\n", ok_count, total,
                    static_cast<double>(worst_err));
        check(ok_count >= total * 3 / 4,
              "W1 极端误差下至少 75% 样本达标（0.15~6.0 倍）");
    }

    // ========================================================================
    // W2 非线性推力曲线
    // ========================================================================
    {
        std::printf("W2 非线性推力曲线（T ∝ u^n）:\n");
        const float exps[] = {0.6f, 0.8f, 1.0f, 1.2f, 1.6f};
        int ok_count = 0;
        for (float e : exps)
        {
            WideCfg c = baseCfg();
            c.model.exponent_true = e;
            const WideResult r = runWide(c);
            const float verr = std::fabs(r.touchdown_v - c.target_v);
            const bool ok = r.touched && verr < 0.20f && r.stable;
            if (ok) ++ok_count;
            std::printf("  n=%.1f: eq=%.3f v_td=%.4f err=%.4f t=%d\n",
                        static_cast<double>(e), static_cast<double>(r.eq_ratio),
                        static_cast<double>(r.touchdown_v),
                        static_cast<double>(verr), r.touched ? 1 : 0);
            std::fprintf(stderr, "W2,%.2f,%.3f,%.3f,%.3f,%.4f,%d,%d,%u,%u,%d\n",
                         static_cast<double>(e), static_cast<double>(r.eq_ratio),
                         static_cast<double>(r.est_mass),
                         static_cast<double>(r.true_mass),
                         static_cast<double>(r.touchdown_v), r.touched ? 1 : 0,
                         r.stable ? 1 : 0, r.updates, r.rejects,
                         r.below_dry ? 1 : 0);
        }
        check(ok_count >= 4, "W2 非线性指数 0.6~1.6 中至少 4/5 达标");
    }

    // ========================================================================
    // W3 时变推力衰减
    // ========================================================================
    {
        std::printf("W3 推力时变衰减（每秒）:\n");
        const float decays[] = {0.0f, 0.01f, 0.03f, 0.08f};
        int ok_count = 0;
        for (float d : decays)
        {
            WideCfg c = baseCfg();
            c.model.decay_per_s = d;
            const WideResult r = runWide(c);
            const float verr = std::fabs(r.touchdown_v - c.target_v);
            const bool ok = r.touched && verr < 0.15f && r.stable;
            if (ok) ++ok_count;
            std::printf("  decay=%.0f%%/s: eq=%.3f v_td=%.4f err=%.4f t=%d\n",
                        static_cast<double>(d * 100.0f),
                        static_cast<double>(r.eq_ratio),
                        static_cast<double>(r.touchdown_v),
                        static_cast<double>(verr), r.touched ? 1 : 0);
            std::fprintf(stderr, "W3,%.2f,%.3f,%.3f,%.3f,%.4f,%d,%d,%u,%u,%d\n",
                         static_cast<double>(d), static_cast<double>(r.eq_ratio),
                         static_cast<double>(r.est_mass),
                         static_cast<double>(r.true_mass),
                         static_cast<double>(r.touchdown_v), r.touched ? 1 : 0,
                         r.stable ? 1 : 0, r.updates, r.rejects,
                         r.below_dry ? 1 : 0);
        }
        check(ok_count >= 3, "W3 每秒 0~8% 推力衰减下至少 3/4 达标");
    }

    // ========================================================================
    // W4 推力死区
    // ========================================================================
    {
        std::printf("W4 推力死区:\n");
        const float deads[] = {0.0f, 2.0f, 5.0f, 10.0f};
        int ok_count = 0;
        for (float d : deads)
        {
            WideCfg c = baseCfg();
            c.model.deadband_pct = d;
            const WideResult r = runWide(c);
            const float verr = std::fabs(r.touchdown_v - c.target_v);
            const bool ok = r.touched && verr < 0.20f && r.stable;
            if (ok) ++ok_count;
            std::printf("  dead=%.0f%%: eq=%.3f v_td=%.4f err=%.4f t=%d\n",
                        static_cast<double>(d), static_cast<double>(r.eq_ratio),
                        static_cast<double>(r.touchdown_v),
                        static_cast<double>(verr), r.touched ? 1 : 0);
            std::fprintf(stderr, "W4,%.2f,%.3f,%.3f,%.3f,%.4f,%d,%d,%u,%u,%d\n",
                         static_cast<double>(d), static_cast<double>(r.eq_ratio),
                         static_cast<double>(r.est_mass),
                         static_cast<double>(r.true_mass),
                         static_cast<double>(r.touchdown_v), r.touched ? 1 : 0,
                         r.stable ? 1 : 0, r.updates, r.rejects,
                         r.below_dry ? 1 : 0);
        }
        check(ok_count >= 3, "W4 死区 0~10% 下至少 3/4 达标");
    }

    // ========================================================================
    // W5 复合误差蒙特卡洛：推力 × Isp × 起飞质量 同时偏
    // ========================================================================
    {
        std::printf("W5 复合误差蒙特卡洛（推力 0.3~3.0、Isp ±40%%、质量 14~17kg）:\n");
        std::mt19937 rng(20261130u);
        std::uniform_real_distribution<float> ratio_d(0.3f, 3.0f);
        std::uniform_real_distribution<float> isp_d(120.0f, 280.0f);
        std::uniform_real_distribution<float> mass_d(14.0f, 17.0f);
        const int kN = 120;
        int ok_base = 0;
        int ok_adapt = 0;
        double sum_base = 0.0;
        double sum_adapt = 0.0;
        for (int k = 0; k < kN; ++k)
        {
            WideCfg c = baseCfg();
            const float ratio = ratio_d(rng);
            c.p.max_thrust_n = 200.0f * ratio;
            c.p.min_thrust_n = 80.0f * ratio;
            c.model.tmax_model = c.p.max_thrust_n;
            c.plant.isp_true = isp_d(rng);
            c.plant.mass = mass_d(rng);

            WideCfg cb = c;
            cb.use_estimator = false;
            const WideResult rb = runWide(cb);
            WideCfg ca = c;
            ca.use_estimator = true;
            const WideResult ra = runWide(ca);

            const double eb = std::fabs(rb.touchdown_v - c.target_v);
            const double ea = std::fabs(ra.touchdown_v - c.target_v);
            // 未触地按 worst case 计
            const double eb_eff = rb.touched ? eb : 1.0;
            const double ea_eff = ra.touched ? ea : 1.0;
            sum_base += eb_eff;
            sum_adapt += ea_eff;
            if (rb.touched && eb < 0.15) ++ok_base;
            if (ra.touched && ea < 0.15) ++ok_adapt;
        }
        std::printf("  基线达标 %d/%d 平均误差 %.3f | 自适应达标 %d/%d 平均误差 %.3f\n",
                    ok_base, kN, sum_base / kN, ok_adapt, kN, sum_adapt / kN);
        check(ok_adapt > kN * 2 / 3,
              "W5 复合误差下自适应至少 2/3 样本达标");
        check(ok_adapt > ok_base * 3 + 10,
              "W5 自适应显著优于基线（达标数至少 3 倍 + 10）");
    }

    // ========================================================================
    // W6 失效形态：越界时是否安全退回
    // ========================================================================
    {
        std::printf("W6 失效形态检查:\n");
        // ratio 极端到 20 倍：等效质量必然越界
        WideCfg c = baseCfg();
        c.p.max_thrust_n = 200.0f * 20.0f;
        c.p.min_thrust_n = 80.0f * 20.0f;
        c.model.tmax_model = c.p.max_thrust_n;
        const WideResult r = runWide(c);
        std::printf("  ratio=20: t=%d s=%d eq=%.3f v_td=%.4f\n",
                    r.touched ? 1 : 0, r.stable ? 1 : 0,
                    static_cast<double>(r.eq_ratio),
                    static_cast<double>(r.touchdown_v));
        check(r.stable, "W6 极端越界时不发散（保持数值有限）");
        check(r.eq_ratio > 0.05f && r.eq_ratio < 20.0f,
              "W6 等效质量仍在合理量级（未出现 0 或无穷）");

        // 另一侧：ratio 0.05（模型严重低估）
        WideCfg c2 = baseCfg();
        c2.p.max_thrust_n = 200.0f * 0.05f;
        c2.p.min_thrust_n = 80.0f * 0.05f;
        c2.model.tmax_model = c2.p.max_thrust_n;
        const WideResult r2 = runWide(c2);
        std::printf("  ratio=0.05: t=%d s=%d eq=%.3f v_td=%.4f\n",
                    r2.touched ? 1 : 0, r2.stable ? 1 : 0,
                    static_cast<double>(r2.eq_ratio),
                    static_cast<double>(r2.touchdown_v));
        check(r2.stable, "W6 严重低估时也不发散");
        check(std::isfinite(r2.est_mass) && r2.est_mass > 0.0f,
              "W6 严重低估时估计值仍为正有限");
    }

    std::printf("\n[RESULT] PASS=%d FAIL=%d\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}