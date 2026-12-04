/**
 * @file    accel_observer.h
 * @module  固件/导航（三轴运动加速度观测器，只读观测量）
 * @brief   每轴一个三状态线性 KF [位置, 速度, 加速度]，把"带振动的比力"与
 *          "干净但滞后的位置/速度"融合成低噪声、无滞后的运动加速度估计，
 *          供上位机制导算法使用（前馈补偿、扰动观测、加速度闭环）。
 * @details 单轴动力学（dt 为导航更新周期）：
 *            p' = p + v·dt
 *            v' = v + a·dt
 *            a' = a                （加速度按随机游走建模，q_a 即跟踪带宽旋钮）
 *          三路观测：z_p = p（EKF 相对位置）、z_v = v（EKF 速度）、
 *                    z_a = 比力投影 + 重力（IMU，已扣零偏）。
 *          ★ 为什么不能直接对比力低通：低通要压掉数 m/s² 的振动就得把截止频率
 *            压到 0.1 Hz 量级，机动加速度会被一起滤掉并带来秒级滞后。这里把
 *            加速度当**状态**估计，比力新息方差在线自适应观测噪声：振动大时
 *            自动降低比力权重，改由位置/速度的微分关系约束加速度，因此既跟得上
 *            机动又不被振动带偏——这是单纯低通做不到的交叉校验。
 *          ★ 与 guided_thrust_kf.h 的区别：那个估的是**推力增益 k**（模型参数，
 *            要反馈进控制）；这里估的是**运动学加速度**（纯观测量，不参与任何
 *            控制计算），因此默认开启不改变任何控制行为。
 * @frame   内部 NED（北东地，down 为正）；对外输出 acc_up 转为向上为正，
 *          与上位机制导指令的 ENU 口径一致。重力只进 down 轴。
 * @units   m、m/s、m/s²；方差为对应单位的平方
 * @note    3x3 手写矩阵，无 Eigen 依赖；顺序标量更新，数值稳定。
 *          局部与成员一律多字母小写名：STM32 的 pinmap.h 把 P、NP 等定义成
 *          端口号/引脚数宏，用作标识符会被预处理替换成数字（宿主编译不含该头，
 *          只在 pio run 暴露）。
 * @ref     docs/memory/2026-12-03-GUIDED垂直加速度补偿与推力增益估计.md
 * @see     navigation_task.cpp 观测器更新点、ano_vars.cpp 的 acc_n/acc_e/acc_up
 */
#pragma once
#include <cmath>

namespace bfs {

// 单轴 [位置, 速度, 加速度] 观测器
struct AccelAxisObserver {
  float xs[3] = {0.0f, 0.0f, 0.0f};
  // 初始协方差：加速度先验放宽（机动可达数 m/s²），位置/速度按 EKF 量级
  float cov[3][3] = {{0.1f, 0, 0}, {0, 0.1f, 0}, {0, 0, 4.0f}};
  bool init = false;

  // 过程噪声（每步方差）：p/v 由积分关系强约束，a 随机游走决定跟踪带宽
  float q_p = 1e-8f;
  float q_v = 1e-6f;
  // ★ q_a 必须匹配真实运动加速度的变化率，不能按"想要平滑"来定小。
  //   物理量纲：q_a = 加速度随机游走强度 [(m/s²)²/s]；
  //   等效每分钟变化率 = sqrt(q_a·200 Hz) [(m/s²)/s]。
  //   q_a=4e-1 ⇒ 约 9 (m/s²)/s，与起飞实测匹配（1.6 s 内 −9.8→+10.9，
  //   即约 12.5 (m/s²)/s）。
  // ★ 曾取 2.5e-3（直觉"低带宽更平滑"），实测是错的：它把起飞响应限死，
  //   clean 档起飞段 RMSE 2.38（真值 4.34，误差 55%）、滞后 0.2~0.4 s；
  //   而定高段也没因此更平滑。扫参（窄带 100 Hz，观测 0.3 m+50 ms）：
  //     q_a      起飞段    定高段    n80 垂直RMSE
  //     2.5e-3   54.9%    14.1%     0.261
  //     1e-2     34.7%     5.1%     —
  //     4e-2     20.4%     3.3%     —
  //     1e-1     18.7%     2.7%     0.237
  //     4e-1     18.1%     2.4%     0.175
  //   两段同时改善且滞后降到 0 ms——因为本观测器的位置/速度观测很干净
  //   （EKF 输出），q_a 大使 KF 更充分利用它们，而不是更粗糙。
  float q_a = 4e-1f;
  // 观测噪声方差：位置/速度取 EKF 保守量级；比力自适应
  float noise_p = 0.04f;
  float noise_v = 0.01f;
  float noise_a = 1.0f;
  // 比力新息滑动方差（自适应观测噪声），约 1 s 时间常数 @200 Hz
  float noise_est = 1.0f;
  // 比力观测噪声方差下限 [（m/s²)²]。取值决定「多大程度上信任比力」：
  // ★ 原下限 0.04（σ=0.2）使比力在两者矛盾时完全压倒位置/速度。实测
  //   （test_host/test_accel_observer.cpp T15）：真实 a=1.2、比力含 0.4 的
  //   未建模外力偏置时，估计停在 1.5997（＝比力值），位置/速度的纠正量为零
  //   ——因为此时 p/v 状态已与观测一致、新息为零，而比力每拍仍把 a 拉向自己。
  //   这类偏置对应真实的气动阻力等未建模外力，低速小、高速大。
  //   提高下限相当于承认比力含未知偏置，让运动学约束有机会纠正。
  static constexpr float kNoiseAMin = 0.5f;

  // 协方差上限（见 step 内说明）
  static constexpr float kCovPMax = 1e4f;   // 位置 100 m (1σ)
  static constexpr float kCovVMax = 1e2f;   // 速度 10 m/s (1σ)
  static constexpr float kCovAMax = 1e2f;   // 加速度 10 m/s² (1σ)

  // 顺序标量更新：hrow 为 1x3 观测行向量
  void scalar_update(const float hrow[3], float z, float rvar)
  {
    float covh[3] = {0, 0, 0};
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) covh[i] += cov[i][j] * hrow[j];
    float sgain = rvar;
    for (int j = 0; j < 3; ++j) sgain += hrow[j] * covh[j];
    if (sgain < 1e-9f) return;
    float kgain[3] = {covh[0] / sgain, covh[1] / sgain, covh[2] / sgain};
    float innov = z;
    for (int j = 0; j < 3; ++j) innov -= hrow[j] * xs[j];
    for (int i = 0; i < 3; ++i) xs[i] += kgain[i] * innov;
    // cov ← (I − K·hrow)·cov
    float newcov[3][3];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        float acc = cov[i][j];
        for (int m = 0; m < 3; ++m) acc -= kgain[i] * hrow[m] * cov[m][j];
        newcov[i][j] = acc;
      }
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) cov[i][j] = newcov[i][j];
  }

  // 每拍调用。z_p/z_v/z_a 为三路观测，has_* 标记本拍该观测是否有效。
  void step(float dt, float z_p, bool has_p, float z_v, bool has_v,
            float z_a, bool has_a)
  {
    if (dt <= 0.0f || dt > 0.5f) return;   // 异常周期不推进，防协方差爆掉
    // ★ 输入有限性过滤：非有限观测一律视为本拍无效。
    //   必要性见 test_host/test_accel_observer.cpp T9/T10：不加这层时单个 NaN
    //   会经 innov 直接写进状态并永久保留，输出给上位机后没有任何报警。
    if (!std::isfinite(z_p)) has_p = false;
    if (!std::isfinite(z_v)) has_v = false;
    if (!std::isfinite(z_a)) has_a = false;
    if (!init) {
      xs[0] = has_p ? z_p : 0.0f;
      xs[1] = has_v ? z_v : 0.0f;
      xs[2] = has_a ? z_a : 0.0f;
      init = true;
    }
    // 预测前快照，供数值保护回滚
    const float s0 = xs[0], s1 = xs[1], s2 = xs[2];
    // 预测状态
    const float pos = xs[0], vel = xs[1], acc = xs[2];
    xs[0] = pos + vel * dt;
    xs[1] = vel + acc * dt;
    // xs[2] 随机游走，预测值不变
    // 预测协方差：fmat = [[1,dt,0],[0,1,dt],[0,0,1]]
    const float fmat[3][3] = {{1, dt, 0}, {0, 1, dt}, {0, 0, 1}};
    float fcov[3][3];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        float sum = 0;
        for (int m = 0; m < 3; ++m) sum += fmat[i][m] * cov[m][j];
        fcov[i][j] = sum;
      }
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        float sum = 0;
        for (int m = 0; m < 3; ++m) sum += fcov[i][m] * fmat[j][m];
        cov[i][j] = sum;
      }
    cov[0][0] += q_p; cov[1][1] += q_v; cov[2][2] += q_a;
    // 自适应比力观测噪声：新息滑动方差在线估计，振动大时自动降权；
    // 设下限防新息偶然过小导致过度信任裸加速度计。
    if (has_a) {
      const float innov_a = z_a - xs[2];
      noise_est = 0.995f * noise_est + 0.005f * (innov_a * innov_a);
      noise_a = noise_est > kNoiseAMin ? noise_est : kNoiseAMin;
    }
    if (has_p) { const float hrow[3] = {1, 0, 0}; scalar_update(hrow, z_p, noise_p); }
    if (has_v) { const float hrow[3] = {0, 1, 0}; scalar_update(hrow, z_v, noise_v); }
    if (has_a) { const float hrow[3] = {0, 0, 1}; scalar_update(hrow, z_a, noise_a); }
    // 加速度限幅：覆盖机动与气动扰动，防观测异常时输出跑飞
    if (xs[2] < -30.0f) xs[2] = -30.0f;
    if (xs[2] > 30.0f) xs[2] = 30.0f;
    // ★ 协方差上限：长期无有效观测时 covariance 按积分关系四阶增长
    //   （位置方差 ∝ (a·t²/2)²），100 s 量级可超出 float 有效范围并让后续
    //   任何观测的增益趋近 1（等于完全信任单拍观测）。取 100 m / 10 m/s /
    //   10 m/s² 的 1σ 上限，远大于任何合理飞行工况。
    if (cov[0][0] > kCovPMax) cov[0][0] = kCovPMax;
    if (cov[1][1] > kCovVMax) cov[1][1] = kCovVMax;
    if (cov[2][2] > kCovAMax) cov[2][2] = kCovAMax;
    // ★ 数值保护：状态或协方差若仍被污染（如浮点溢出产生 Inf），回滚本拍。
    //   宁可丢一拍预测，也不能让 NaN 永久驻留在输出里。
    if (!std::isfinite(xs[0]) || !std::isfinite(xs[1]) || !std::isfinite(xs[2]))
    {
      xs[0] = s0; xs[1] = s1; xs[2] = s2;
    }
    if (!std::isfinite(noise_est)) noise_est = 1.0f;
    // ★ 协方差污染保护（2026-12-05 补，通读复查发现）。
    //   仅保护状态是不够的：上面的上限判断 `cov > kCovPMax` 对 NaN 恒为 false，
    //   协方差一旦被污染就会永久停在 NaN——此后 scalar_update 的 sgain 是 NaN、
    //   `sgain < 1e-9` 也判 false，每拍都把状态改坏再被上面的状态回滚救回来，
    //   于是输出冻结在最后一个有效值、而 g_accel_est_valid 仍报 1，
    //   上位机拿到的是"看起来正常但永不更新"的加速度。
    //   处理：协方差整体重置并置 init=false，下一拍用当前观测重新起；
    //   状态保持本拍回滚值，避免输出跳变。
    bool cov_finite = true;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        if (!std::isfinite(cov[i][j])) cov_finite = false;
    if (!cov_finite)
    {
      cov[0][0] = 0.1f; cov[0][1] = 0.0f; cov[0][2] = 0.0f;
      cov[1][0] = 0.0f; cov[1][1] = 0.1f; cov[1][2] = 0.0f;
      cov[2][0] = 0.0f; cov[2][1] = 0.0f; cov[2][2] = 4.0f;
      init = false;
    }
  }

  float accel() const { return xs[2]; }
  float vel() const { return xs[1]; }
};

// 三轴观测器组（NED）。重力只加到 down 轴的比力观测上。
struct AccelObserver3 {
  AccelAxisObserver axis[3];

  // ── 比力观测预处理低通（**默认旁路**）────────────────────────────
  // 直觉上应当在比力进 KF 前把高频振动滤掉，但实测这条路是负收益：
  // 窄带 100 Hz、8 m/s²、n80 档，开 3 Hz 预处理 vs 旁路——
  //   水平 RMSE 0.020 → 0.064（3.9% → 13.1%），滞后 0 → 50 ms；
  //   clean 档同样恶化（0.018 → 0.065）。
  // 原因：KF 的自适应观测噪声（R_a 随比力新息在线估计）已经等效完成了
  // "噪声大时降比力权重、靠位置/速度约束"，而且**不引入相位滞后**；
  // 再前置一级低通等于把已经压好的信号又延迟一遍，纯亏。
  // 因此默认 pre_fc_hz=0（旁路），仅保留该旋钮供特殊工况实验。
  float pre_fc_hz = 0.0f;
  float pre_lp[3] = {0.0f, 0.0f, 0.0f};
  bool pre_init = false;

  AccelObserver3() = default;

  // 单独调垂直带宽（仅供实验；默认不建议改，理由见上）
  void set_vertical_qa(float q) { axis[2].q_a = q; }
  // 调预处理截止频率（Hz）；<=0 表示旁路预处理
  void set_prefilter_fc(float fc) { pre_fc_hz = fc; }

  // 各轴当前比力新息 RMS（m/s²）：观测噪声水平的在线度量。
  // 上位机可用它判断该轴加速度估计的可信度——经验上噪声 RMS 远大于
  // 该轴真实加速度幅度时（如定高垂直轴），估计不可用。
  float noise_north() const { return std::sqrt(axis[0].noise_est); }
  float noise_east() const { return std::sqrt(axis[1].noise_est); }
  float noise_up() const { return std::sqrt(axis[2].noise_est); }

  // f_ned 为已扣零偏的比力（NED），gravity 为当地重力大小（正数）
  void step(float dt, float p_n, float p_e, float p_d,
            float v_n, float v_e, float v_d,
            float f_n, float f_e, float f_d, float gravity,
            bool has_pos, bool has_vel, bool has_accel)
  {
    // 重力非有限时 down 轴比力观测失效（f_d + gravity 会变 NaN），
    // 但水平两轴不受影响，仍可正常更新。
    if (!std::isfinite(gravity)) has_accel = false;
    // 比力预处理：按 dt 折算一阶低通系数，与调用频率无关。
    // 重力是直流量，低通不改变它，故 down 轴可在滤波后再加重力。
    float fn = f_n, fe = f_e, fd = f_d;
    if (pre_fc_hz > 0.0f)
    {
      const float alpha = 1.0f - std::exp(-6.28318531f * pre_fc_hz * dt);
      if (!pre_init)
      {
        pre_lp[0] = fn; pre_lp[1] = fe; pre_lp[2] = fd;
        pre_init = true;
      }
      pre_lp[0] += alpha * (fn - pre_lp[0]);
      pre_lp[1] += alpha * (fe - pre_lp[1]);
      pre_lp[2] += alpha * (fd - pre_lp[2]);
      fn = pre_lp[0]; fe = pre_lp[1]; fd = pre_lp[2];
    }
    axis[0].step(dt, p_n, has_pos, v_n, has_vel, fn, has_accel);
    axis[1].step(dt, p_e, has_pos, v_e, has_vel, fe, has_accel);
    // down 轴：a_down = f_down + g（比力 f = a − g_vec，NED 下 g_vec = +g）
    axis[2].step(dt, p_d, has_pos, v_d, has_vel, fd + gravity, has_accel);
  }

  float accel_north() const { return axis[0].accel(); }
  float accel_east() const { return axis[1].accel(); }
  float accel_up() const { return -axis[2].accel(); }   // 转向上为正
};

// ---- 对外只读观测量（供 AnoVars / MAVLink 上报，不参与控制）----
// 未启用或导航未就绪时保持 0，valid 标志同步置 false。
inline float g_accel_est_north_mps2 = 0.0f;
inline float g_accel_est_east_mps2 = 0.0f;
inline float g_accel_est_up_mps2 = 0.0f;
inline float g_accel_est_valid = 0.0f;   // 1=可用，0=未就绪（float 便于统一上报）
// 各轴观测噪声水平（比力新息 RMS，m/s²）：供上位机判断该轴估计的可信度。
// 噪声远大于该轴真实加速度幅度时（典型：定高飞行的垂直轴 + 强振动），
// 该轴估计不可用，上位机应改用其他信息源而不是盲信。
inline float g_accel_noise_north_mps2 = 0.0f;
inline float g_accel_noise_east_mps2 = 0.0f;
inline float g_accel_noise_up_mps2 = 0.0f;

}  // namespace bfs