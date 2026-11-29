/**
 * @file    test_liquid_rocket_adaptive.cpp
 * @module  固件/宿主回归（液体火箭自适应与鲁棒性）
 * @brief   验证在线质量估计、姿态权限评估、抗积分饱和三个模块，并用闭环对比
 *          与蒙特卡洛量化"加估计前后"的下降速度精度改善
 * @details 五组判据：
 *          T1 估计器单元：理想观测收敛、比力门限、野值门、修正限幅、干重下限
 *          T2 闭环对比：同一起始条件，标称质量 vs 估计质量，定速下降 3 m
 *          T3 蒙特卡洛：200 组随机 Isp/推力/加表偏置/噪声，统计速度误差分布
 *          T4 鲁棒性：关机不可观段、推力模型系统偏差、连续野值注入
 *          T5 抗饱和：权限比超限时积分系数衰减、不影响正常段
 * @theory  比力法 m = T/f_thrust；一维卡尔曼；α_avail = L·T·sinδ/I
 * @ref     CTL-009 §6.1、include/LiquidRocketAdaptive.h
 * @frame   机体系 FRD：推力沿 −z_b，故 accel_z = −T/m（悬停静置 = −g）
 * @units   kg、N、m/s²、m、s、deg、rad/s²
 * @note   ★ plant 真值与控制器认知分离（沿用包线扫描的教训）：估计器看到的是真值
 *          加噪声，控制用的是估计值。若两边共用会自洽通过、构成假验证。
 *          ★ 全部参数是 MODEL-DEFAULT，本测试证明的是"算法在仿真里成立"，
 *          不是飞行性能承诺；实机需先标定推力曲线与加速度计偏置。
 *          g 取 9.80665（与 Isp 的 g0 同口径）。
 * @test   本文件；stdout = 断言摘要，返回码即结论
 */

#include <cmath>
#include <cstdio>
#include <cstring>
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
// 简化垂直通道 plant：真值质量按真实 Isp 消耗
// ============================================================================

struct VerticalPlant
{
    float h = 10.0f;
    float v = 0.0f;
    float mass = 16.5f;      // 真值质量
    float thrust = 0.0f;
    float isp_true = 200.0f; // 真值比冲（可能被随机化）
    float bias_z = 0.0f;     // 加表 z 轴零偏（真值）
    float noise_sigma = 0.0f;
    float last_touch_v = 0.0f; // 地面钳制前的垂速（触地冲击）

    void step(const float T, std::mt19937 &rng)
    {
        // 垂直：dv/dt = (T - m·g)/m
        const float a = (T - mass * kG0) / mass;
        v += a * kDt;
        h += v * kDt;
        if (h < 0.0f)
        {
            h = 0.0f;
            if (v < 0.0f)
            {
                last_touch_v = v; // 记录钳制前速度，触地冲击用它
                v = 0.0f;
            }
        }
        thrust = T;
        // 真值质量按真实 Isp 消耗
        if (T > 0.0f)
        {
            mass -= T * kDt / (kG0 * isp_true);
            if (mass < 13.5f) mass = 13.5f;
        }
        (void)rng;
    }

    /** @brief 加速度计 z 轴读数：FRD 下 accel_z = −T/m（悬停 −g），加偏置与噪声 */
    float accelZ(std::mt19937 &rng) const
    {
        float val = -thrust / mass;
        if (noise_sigma > 0.0f)
        {
            std::normal_distribution<float> nd(0.0f, noise_sigma);
            val += nd(rng);
        }
        return val + bias_z;
    }
};

/** @brief 一个闭环 case 的配置 */
struct CaseCfg
{
    bfs::LiquidRocketHwParams p;     // 控制器认知
    bfs::LiquidRocketMassEstimatorParams ep;
    VerticalPlant plant;
    bool use_estimator = false;      // false = 基线（用标称质量）
    float target_v = -0.5f;          // 定速下降指令 [m/s]
    float kp_v = 1.6f;
    float seconds = 12.0f;
    bool supply_bias_to_estimator = true; // 估计器是否拿到真零偏（模拟 EKF 已估）
    float accel_bias_supplied = 0.0f;
};

struct CaseResult
{
    float touchdown_v = 0.0f;    // 触地垂速 [m/s]
    float final_mass = 0.0f;     // 真值末质量
    float est_mass = 0.0f;       // 估计末质量
    float v_err_mean = 0.0f;     // 稳态速度误差均值
    float v_err_rms = 0.0f;      // 稳态速度误差 RMS
    uint32_t est_updates = 0;
    uint32_t est_rejects = 0;
    bool touched = false;
};

CaseResult runCase(const CaseCfg &cfg, std::mt19937 &rng)
{
    CaseResult r;
    VerticalPlant pl = cfg.plant;
    bfs::LiquidRocketMassEstimator est;
    bfs::liquidRocketMassEstimateInit(est, cfg.p, cfg.ep);

    const int steps = static_cast<int>(cfg.seconds / kDt + 0.5f);
    double sum_err = 0.0;
    double sum_sq = 0.0;
    int n_stat = 0;

    for (int i = 0; i < steps; ++i)
    {
        const float t = i * kDt;
        // ---- 控制：质量取标称或估计值 ----
        const float m_ctrl = cfg.use_estimator
                                 ? bfs::liquidRocketControlMass(est, cfg.p)
                                 : cfg.p.mass_kg;
        // 速度环：目标速度 → 加速度指令 → 推力
        const float a_cmd = cfg.kp_v * (cfg.target_v - pl.v);
        float thrust_cmd = m_ctrl * (kG0 + a_cmd);
        if (thrust_cmd < 0.0f) thrust_cmd = 0.0f;
        float valve = 100.0f * thrust_cmd / cfg.p.max_thrust_n;
        if (valve > 100.0f) valve = 100.0f;
        if (valve < 40.0f) valve = 40.0f; // T_MIN 联锁
        const float T_cmd = 0.01f * valve * cfg.p.max_thrust_n;
        if (std::getenv("LRDBG") && (i % 400 == 0))
            std::printf("    [dbg] t=%.2f h=%.3f v=%.3f valve=%.1f T=%.1f m=%.3f\n",
                        static_cast<double>(t), static_cast<double>(pl.h),
                        static_cast<double>(pl.v), static_cast<double>(valve),
                        static_cast<double>(T_cmd), static_cast<double>(pl.mass));

        // ---- 推进与传感 ----
        pl.step(T_cmd, rng);
        const float accel_z = pl.accelZ(rng);

        // ---- 估计器推进（基线段也跑，用于对比诊断）----
        const float bias_in = cfg.supply_bias_to_estimator ? pl.bias_z : 0.0f;
        bfs::liquidRocketMassEstimateStep(est, T_cmd, accel_z, bias_in, kDt,
                                          cfg.p, cfg.ep);

        // ---- 统计：进入稳态后（t>2s 且未触地）----
        if (t > 2.0f && pl.h > 0.5f)
        {
            const double e = pl.v - cfg.target_v;
            sum_err += e;
            sum_sq += e * e;
            ++n_stat;
        }
        if (pl.h <= 1.0e-4f)
        {
            r.touchdown_v = pl.last_touch_v;
            r.touched = true;
            break;
        }
    }
    r.final_mass = pl.mass;
    r.est_mass = est.mass_kg;
    r.est_updates = est.update_count;
    r.est_rejects = est.reject_count;
    if (n_stat > 0)
    {
        r.v_err_mean = static_cast<float>(sum_err / n_stat);
        r.v_err_rms = static_cast<float>(std::sqrt(sum_sq / n_stat));
    }
    return r;
}

/** @brief 标称配置：控制器认知与真值一致（用于单元验证） */
CaseCfg nominalCfg()
{
    CaseCfg c;
    c.p = kFlightCtrlParamsDefaults.liquid_rocket;
    c.plant.mass = c.p.mass_kg;
    c.plant.isp_true = c.p.isp_s;
    return c;
}

} // namespace

int main()
{
    std::mt19937 rng(20261129u); // 固定种子，结果可复现

    // ========================================================================
    // T1 估计器单元测试
    // ========================================================================
    {
        const bfs::LiquidRocketHwParams &P = kFlightCtrlParamsDefaults.liquid_rocket;
        bfs::LiquidRocketMassEstimatorParams ep;

        // T1.1 理想观测：无噪声、无偏置，估计应快速收敛到真值
        {
            bfs::LiquidRocketMassEstimator est;
            bfs::liquidRocketMassEstimateInit(est, P, ep);
            // 恒定推力，质量按真实 Isp 消耗；观测用解析真值 m(t)
            const float T = 16.0f * kG0;
            const int kN1 = 4000; // 20 s
            for (int i = 0; i < kN1; ++i)
            {
                const float t = i * kDt;
                const float m_true_t = P.mass_kg - T * t / (kG0 * P.isp_s);
                bfs::liquidRocketMassEstimateStep(est, T, -T / m_true_t, 0.0f, kDt, P, ep);
            }
            const float m_expect = P.mass_kg - T * (kN1 * kDt) / (kG0 * P.isp_s);
            check(near(est.mass_kg, m_expect, 0.06f),
                  "T1.1 理想观测 20 s 内跟踪消耗到 ±0.06 kg");
            check(est.update_count > 3000u, "T1.1 观测持续被采纳");
        }

        // T1.2 比力门限：低推力时不可观，不更新质量
        {
            bfs::LiquidRocketMassEstimator est;
            bfs::liquidRocketMassEstimateInit(est, P, ep);
            const float m0 = est.mass_kg;
            // 推力很小 → 比力 < 门限 → 只预测
            for (int i = 0; i < 200; ++i)
            {
                bfs::liquidRocketMassEstimateStep(est, 1.0f, -0.5f, 0.0f, kDt, P, ep);
            }
            check(est.update_count == 0u, "T1.2 低比力段不采纳观测");
            check(est.reject_count > 0u, "T1.2 低比力段计入丢弃计数");
            check(est.mass_kg < m0 && est.mass_kg > m0 - 0.01f,
                  "T1.2 低比力段只按 Isp 积分预测（微小下降）");
        }

        // T1.3 野值门：观测偏离预测太远被丢弃
        {
            bfs::LiquidRocketMassEstimator est;
            bfs::liquidRocketMassEstimateInit(est, P, ep);
            // 先喂正常观测让方差收敛
            for (int i = 0; i < 200; ++i)
            {
                bfs::liquidRocketMassEstimateStep(est, 16.0f * kG0, -16.0f * kG0 / 16.0f,
                                                  0.0f, kDt, P, ep);
            }
            const float m_before = est.mass_kg;
            const uint32_t rej_before = est.reject_count;
            // 注入野值：比力只有 60% → 观测质量偏大 67%
            for (int i = 0; i < 50; ++i)
            {
                bfs::liquidRocketMassEstimateStep(est, 16.0f * kG0,
                                                  -16.0f * kG0 / 16.0f * 0.6f, 0.0f,
                                                  kDt, P, ep);
            }
            check(est.reject_count > rej_before, "T1.3 野值被丢弃并计数");
            check(near(est.mass_kg, m_before, 0.3f),
                  "T1.3 野值注入后质量不被拽走（±0.3 kg）");
        }

        // T1.4 每拍修正限幅：首次大偏差不会一步跳到位
        {
            bfs::LiquidRocketMassEstimator est;
            bfs::liquidRocketMassEstimateInit(est, P, ep);
            // 第一次观测就给一个"质量偏小 20%"的值（但在野值门内）
            const float m_obs = P.mass_kg * 0.83f;
            bfs::liquidRocketMassEstimateStep(est, m_obs * kG0, -m_obs * kG0 / m_obs, 0.0f,
                                              kDt, P, ep);
            const float drop_ratio = (P.mass_kg - est.mass_kg) / P.mass_kg;
            check(drop_ratio <= ep.max_correction_ratio + 1e-4f,
                  "T1.4 单拍修正不超过 max_correction_ratio");
            check(est.mass_kg < P.mass_kg, "T1.4 单拍仍朝正确方向修正");
        }

        // T1.5 干重下限：任何情况下不估到干重以下
        {
            bfs::LiquidRocketMassEstimator est;
            bfs::liquidRocketMassEstimateInit(est, P, ep);
            for (int i = 0; i < 2000; ++i)
            {
                // 构造一个"质量偏小"的观测
                bfs::liquidRocketMassEstimateStep(est, P.dry_mass_kg * 0.5f * kG0,
                                                  -(P.dry_mass_kg * 0.5f * kG0) /
                                                      (P.dry_mass_kg * 0.5f),
                                                  0.0f, kDt, P, ep);
            }
            // ★ 2026-11-30 语义更新：估计器输出的是"等效控制质量"而不是物理质量。
            //   推力模型低估时等效质量 = m_true×(模型/真值)，可以远低于干重
            //   （大范围扫描实测 ratio=0.15 时等效质量只有 2.37 kg）。
            //   所以下限不再是干重，而是防荒谬的绝对值下限（0.02×标称）。
            check(est.mass_kg >= P.mass_kg * 0.02f - 1e-4f,
                  "T1.5 等效质量不低于绝对值下限（0.02×标称）");
            check(est.mass_kg < P.dry_mass_kg,
                  "T1.5 等效质量允许低于干重（推力模型低估场景）");
        }

        // T1.6 控制用质量兜底：未初始化 / 越界时退回标称
        {
            bfs::LiquidRocketMassEstimator est; // 未初始化
            check(near(bfs::liquidRocketControlMass(est, P), P.mass_kg, 1e-6f),
                  "T1.6 未初始化时控制用质量退回标称");
            est.initialized = true;
            est.mass_kg = 0.1f; // 低于绝对下限 0.02×16.5 = 0.33 kg
            check(near(bfs::liquidRocketControlMass(est, P), P.mass_kg, 1e-6f),
                  "T1.6 低于绝对下限时控制用质量退回标称");
            est.mass_kg = 1.0f; // 在等效质量合法区间内（可低于干重）
            check(near(bfs::liquidRocketControlMass(est, P), 1.0f, 1e-6f),
                  "T1.6 等效质量合法区间内不被退回");
        }
    }

    // ========================================================================
    // T2 闭环对比：标称质量 vs 估计质量
    // ========================================================================
    float base_v_err = 0.0f;
    float adapt_v_err = 0.0f;
    {
        CaseCfg c = nominalCfg();
        c.plant.h = 2.0f; // 基线稳态下降约 −0.24 m/s，2 m 在 12 s 内必触地
        c.plant.mass = 15.8f; // 已消耗到 15.8 kg，但参数表还是 16.5
        c.p.mass_kg = 16.5f;
        c.seconds = 12.0f;

        std::mt19937 r1(1u);
        c.use_estimator = false;
        const CaseResult base = runCase(c, r1);

        std::mt19937 r2(1u);
        c.use_estimator = true;
        const CaseResult adapt = runCase(c, r2);

        base_v_err = std::fabs(base.touchdown_v - c.target_v);
        adapt_v_err = std::fabs(adapt.touchdown_v - c.target_v);

        std::printf("  T2 base: v_td=%.4f err=%.4f | adapt: v_td=%.4f err=%.4f "
                    "(est_m=%.3f updates=%u)\n",
                    static_cast<double>(base.touchdown_v),
                    static_cast<double>(base_v_err),
                    static_cast<double>(adapt.touchdown_v),
                    static_cast<double>(adapt_v_err),
                    static_cast<double>(adapt.est_mass), adapt.est_updates);

        // 基线在质量消耗 5% 后净力反号、停止下降甚至上升——所以断言不能假设它能触地。
        check(adapt.touched, "T2 自适应组触地");
        check(adapt_v_err < 0.10f, "T2 自适应组触地速度误差 <0.10 m/s");
        check(!base.touched || base_v_err > 0.15f,
              "T2 基线要么无法触地、要么速度严重偏离（问题可复现）");
        check(near(adapt.est_mass, 15.8f, 0.40f),
              "T2 估计质量收敛到真值 ±0.40 kg");
        check(adapt.est_updates > 200u, "T2 观测持续被采纳");
    }

    // ========================================================================
    // T3 蒙特卡洛：200 组随机扰动，统计速度误差分布
    // ========================================================================
    {
        const int kN = 200;
        double sum_base = 0.0;
        double sum_adapt = 0.0;
        double sum_sq_base = 0.0;
        double sum_sq_adapt = 0.0;
        int better = 0;
        int base_ok = 0;
        int adapt_ok = 0;
        const float kOkTol = 0.10f; // 速度误差 0.1 m/s 视为达标

        std::uniform_real_distribution<float> isp_dist(160.0f, 240.0f);   // ±20%
        std::uniform_real_distribution<float> tmax_dist(0.9f, 1.1f);      // ±10%
        std::uniform_real_distribution<float> bias_dist(-0.08f, 0.08f);   // 加表偏置
        std::uniform_real_distribution<float> noise_dist(0.0f, 0.06f);    // 噪声
        std::uniform_real_distribution<float> mass_dist(14.0f, 16.5f);    // 起始质量

        for (int k = 0; k < kN; ++k)
        {
            CaseCfg c = nominalCfg();
            c.plant.h = 2.0f; // 与 T2 同高度口径，保证随机工况也能触地
            c.plant.isp_true = isp_dist(rng);
            c.p.max_thrust_n = 200.0f * tmax_dist(rng);
            c.p.min_thrust_n = 80.0f * (c.p.max_thrust_n / 200.0f);
            c.plant.bias_z = bias_dist(rng);
            c.plant.noise_sigma = noise_dist(rng);
            c.plant.mass = mass_dist(rng);
            c.seconds = 12.0f;
            c.supply_bias_to_estimator = false; // 保守：EKF 未给零偏

            CaseCfg cb = c;
            cb.use_estimator = false;
            std::mt19937 rb(1000u + static_cast<unsigned>(k));
            const CaseResult base = runCase(cb, rb);

            CaseCfg ca = c;
            ca.use_estimator = true;
            std::mt19937 ra(1000u + static_cast<unsigned>(k));
            const CaseResult adapt = runCase(ca, ra);

            const double eb = std::fabs(base.touchdown_v - c.target_v);
            const double ea = std::fabs(adapt.touchdown_v - c.target_v);
            // CSV 走 stderr：供 plot_lr_adaptive.py 出分布图（断言仍走 stdout）
            std::fprintf(stderr,
                         "mc,%d,%.5f,%.5f,%.3f,%.3f,%.5f,%.5f,%.4f,%d\n", k,
                         static_cast<double>(base.touchdown_v),
                         static_cast<double>(adapt.touchdown_v),
                         static_cast<double>(c.plant.isp_true),
                         static_cast<double>(c.plant.mass),
                         eb, ea,
                         static_cast<double>(adapt.est_mass),
                         (ea < eb) ? 1 : 0);
            sum_base += eb;
            sum_adapt += ea;
            sum_sq_base += eb * eb;
            sum_sq_adapt += ea * ea;
            if (ea < eb) ++better;
            if (eb <= kOkTol) ++base_ok;
            if (ea <= kOkTol) ++adapt_ok;
        }

        const double mean_base = sum_base / kN;
        const double mean_adapt = sum_adapt / kN;
        const double rms_base = std::sqrt(sum_sq_base / kN);
        const double rms_adapt = std::sqrt(sum_sq_adapt / kN);

        std::printf("  T3 MC(%d): base mean=%.4f rms=%.4f ok=%d/%d | "
                    "adapt mean=%.4f rms=%.4f ok=%d/%d | better=%d/%d\n",
                    kN, mean_base, rms_base, base_ok, kN, mean_adapt, rms_adapt,
                    adapt_ok, kN, better, kN);

        check(mean_adapt < mean_base * 0.5,
              "T3 蒙特卡洛平均误差降到基线 50% 以下");
        check(rms_adapt < rms_base * 0.7, "T3 蒙特卡洛 RMS 误差降到基线 70% 以下");
        check(better > kN * 3 / 4, "T3 至少 75% 的随机样本估计器更优");
        check(adapt_ok > base_ok, "T3 达标样本数增加");
    }

    // ========================================================================
    // T4 鲁棒性场景
    // ========================================================================
    {
        const bfs::LiquidRocketHwParams &P = kFlightCtrlParamsDefaults.liquid_rocket;
        bfs::LiquidRocketMassEstimatorParams ep;

        // T4.1 关机段不可观：推力归零后估计保持不漂
        {
            bfs::LiquidRocketMassEstimator est;
            bfs::liquidRocketMassEstimateInit(est, P, ep);
            for (int i = 0; i < 1000; ++i) // 先收敛
            {
                bfs::liquidRocketMassEstimateStep(est, 15.0f * kG0, -kG0, 0.0f, kDt, P, ep);
            }
            const float m_settled = est.mass_kg;
            // 关机：推力 0、自由落体 accel≈0
            for (int i = 0; i < 1000; ++i)
            {
                bfs::liquidRocketMassEstimateStep(est, 0.0f, 0.0f, 0.0f, kDt, P, ep);
            }
            check(near(est.mass_kg, m_settled, 1e-4f),
                  "T4.1 关机段质量保持不漂（只预测且推力为 0）");
        }

        // T4.2 推力模型系统偏差：真值推力比模型小 10%，估计应体现出来
        {
            bfs::LiquidRocketMassEstimator est;
            bfs::liquidRocketMassEstimateInit(est, P, ep);
            const float m_true = 15.0f;
            const float T_model = 16.0f * kG0;
            const float T_true = T_model * 0.9f; // 实际推力偏小
            for (int i = 0; i < 3000; ++i)
            {
                // 估计器拿模型推力，但加速度计看到真实比力
                bfs::liquidRocketMassEstimateStep(est, T_model, -T_true / m_true, 0.0f,
                                                  kDt, P, ep);
            }
            // 用模型推力除以真实比力 → 估出的质量 = T_model/(T_true/m_true) = 1.111·m_true
            const float expected = T_model / (T_true / m_true);
            check(near(est.mass_kg, expected, 1.0f),
                  "T4.2 推力模型偏差被折算进质量（误差可见不隐藏）");
            check(est.mass_kg > m_true, "T4.2 推力偏小时估出偏大质量（方向正确）");
        }

        // T4.3 收敛锁定后的野值拒绝
        // ★ 2026-11-30 语义更新：门限改成"收敛锁"之后，启动阶段是宽门
        //   （为了支持推力模型差几倍的失配），收敛后永久严门。
        //   所以野值拒绝能力必须在"已锁定"状态下测——这是实际飞行中的稳态。
        {
            bfs::LiquidRocketMassEstimator est;
            bfs::liquidRocketMassEstimateInit(est, P, ep);
            const float m_true = 15.5f;
            const float T = m_true * kG0;
            // 阶段一：喂真观测直到收敛锁定（残差为 0，必然锁定）
            for (int i = 0; i < 2000; ++i)
            {
                bfs::liquidRocketMassEstimateStep(est, T, -T / m_true, 0.0f, kDt, P, ep);
            }
            check(est.converged_locked, "T4.3 真观测下收敛锁已建立");
            const float m_before = est.mass_kg;
            const uint32_t rej_before = est.reject_count;
            // 阶段二：注入持续野值（比力减半 → 观测质量翻倍）
            for (int i = 0; i < 500; ++i)
            {
                bfs::liquidRocketMassEstimateStep(est, T, -(T / m_true) * 0.5f, 0.0f,
                                                  kDt, P, ep);
            }
            check(std::isfinite(est.mass_kg), "T4.3 锁定后注入野值估计仍有限");
            check(est.reject_count > rej_before + 400u,
                  "T4.3 锁定后野值被大量丢弃（500 拍里拒 >400）");
            check(near(est.mass_kg, m_before, 0.5f),
                  "T4.3 锁定后野值不拽动质量（±0.5 kg）");
        }
    }

    // ========================================================================
    // T5 姿态权限与抗饱和
    // ========================================================================
    {
        const bfs::LiquidRocketHwParams &P = kFlightCtrlParamsDefaults.liquid_rocket;

        // T5.1 权限随推力线性
        const bfs::LiquidRocketAuthority a_low =
            bfs::liquidRocketAuthorityRatio(0.0f, 80.0f, P);
        const bfs::LiquidRocketAuthority a_high =
            bfs::liquidRocketAuthorityRatio(0.0f, 200.0f, P);
        check(a_low.alpha_available_radps2 > 0.0f, "T5.1 权限为正");
        check(near(a_high.alpha_available_radps2 / a_low.alpha_available_radps2, 2.5f, 0.02f),
              "T5.1 权限与推力成正比（200/80 = 2.5）");

        // T5.2 权限比计算与饱和判定
        const float alpha_avail = a_high.alpha_available_radps2;
        const bfs::LiquidRocketAuthority a_ok =
            bfs::liquidRocketAuthorityRatio(alpha_avail * 0.5f, 200.0f, P);
        const bfs::LiquidRocketAuthority a_sat =
            bfs::liquidRocketAuthorityRatio(alpha_avail * 1.2f, 200.0f, P);
        check(near(a_ok.ratio, 0.5f, 0.02f) && !a_ok.limited, "T5.2 半权限不算受限");
        check(a_sat.gimbal_saturated, "T5.2 超权限判饱和");

        // T5.3 抗饱和系数
        check(near(bfs::liquidRocketAntiWindupScale(0.5f), 1.0f, 1e-5f),
              "T5.3 低权限比不衰减积分");
        check(near(bfs::liquidRocketAntiWindupScale(0.9f), 0.5f, 0.02f),
              "T5.3 0.9 权限比衰减到约 0.5");
        check(near(bfs::liquidRocketAntiWindupScale(1.0f), 0.0f, 1e-5f),
              "T5.3 满权限完全冻结积分");
        check(near(bfs::liquidRocketAntiWindupScale(1.5f), 0.0f, 1e-5f),
              "T5.3 超权限仍为 0（不发散）");
        check(near(bfs::liquidRocketAntiWindupScale(NAN), 0.0f, 1e-5f),
              "T5.3 NaN 权限比判 0（安全侧）");

        // T5.4 抗饱和实际效果：权限不足时积分不累积
        {
            float integral = 0.0f;
            const float ki = 3.0f;
            const float err = 0.2f; // 持续误差
            // 无抗饱和
            for (int i = 0; i < 2000; ++i) integral += ki * err * kDt * 1.0f;
            const float no_aw = integral;
            // 有抗饱和（权限比 1.1，全程冻结）
            integral = 0.0f;
            for (int i = 0; i < 2000; ++i)
                integral += ki * err * kDt * bfs::liquidRocketAntiWindupScale(1.1f);
            check(near(integral, 0.0f, 1e-5f) && no_aw > 5.0f,
                  "T5.4 抗饱和把 10 s 积分累积从 >5 压到 0");
        }
    }

    std::printf("\n[RESULT] PASS=%d FAIL=%d\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}