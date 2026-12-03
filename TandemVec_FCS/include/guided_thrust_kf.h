/**
 * @file    guided_thrust_kf.h
 * @module  固件/GUIDED 垂直通道推力增益估计（状态估计器版）
 * @brief   三状态线性 KF：[高度Up+, 垂直速度Up+, 推力增益k]，融合高度/速度/比力三路观测，
 *          输出干净的推力增益 k̂ 供垂直加速度补偿，替代"原始比力除指令+低通"的 THRUST_ADAPT。
 * @details 动力学（dt=0.005s，200Hz）：
 *            p' = p + v·dt
 *            v' = v + (k·u − g)·dt      u 为实际下发的期望比力 a_cmd+g
 *            k' = k                    （随机游走，慢变）
 *          观测：z_p = p（气压/EKF高度）、z_v = v（EKF垂直速度）、z_f = k·u（加速度计比力）。
 *          大噪声时观测噪声大，KF 自动降低比力权重，靠位置/速度观测＋动力学耦合约束 k，
 *          这是单纯低通做不到的交叉校验。重力模型偏差/加速度计零偏在稳态被 k̂ 吸收为
 *          等效增益（k̂ = k − δg/u），补偿式 k̂·u − g 一并覆盖；机动时引入的误差约 δg·a_cmd/g，
 *          因 δg~1e-3 m/s² 量级而可忽略。
 * @frame   对外 Up+（高度/速度向上为正）；内部比力取向上为正，与 NED 的
 *          down 正口径相反，转换在调用点完成（flight_control.cpp GUIDED 分支）
 * @units   m、m/s、无量纲k、m/s²
 * @note    3x3 手写矩阵，无 Eigen 依赖；顺序标量更新，数值稳定。
 *          仅估计器替换，补偿公式与限幅沿用 THRUST_ADAPT，保证对照公平。
 * @warning 本文件的局部变量与成员一律用多字母小写名（cov、noise_p、kgain、newcov、fmat）。
 *          STM32 的 pinmap.h 与 HAL 里存在 P、NP 等大写短宏（端口号、引脚数），
 *          若把它们当标识符写会被预处理替换成数字，报
 *          "expected unqualified-id before numeric constant" 与
 *          "invalid types 'unsigned int[int]' for array subscript"。
 *          宿主编译（g++/SIL）不含 pinmap.h，所以该类冲突只在固件目标上暴露。
 * @see     flight_control.cpp BFS_GUIDED_THRUST_KF 分支、BFS_GUIDED_THRUST_ADAPT
 */
#pragma once
#include <cmath>

namespace bfs {

// 当前生效的推力增益估计：垂直与水平通道共用同一个 k̂（都源于 T/m）。
// 由 GUIDED 分支每拍写入；导航未就绪时为 1.0（等于不修正）。
// 除供控制使用外，SIL 也读它落 CSV 与真值比对。
inline float g_guided_thrust_gain = 1.0f;

struct GuidedThrustKF {
  float xs[3] = {0.0f, 0.0f, 1.0f};  // [高度, 垂直速度, 推力增益k]
  // 初始协方差：k 必须覆盖可能的失配范围（换电池/推力曲线可到 ±40%），
  // 否则先验过强会把真实偏差当噪声拒掉——实测 k 初值方差 0.01 时
  // k_true=0.6 只估到 0.775（偏差被压回 1 的方向）。
  float cov[3][3] = {{0.1f, 0, 0}, {0, 0.1f, 0}, {0, 0, 0.09f}};
  bool init = false;

  // 过程噪声（每步方差）：高度/速度模型误差小，k 慢随机游走
  float q_p = 1e-8f, q_v = 1e-4f, q_k = 1e-8f;
  // 观测噪声方差：高度/速度取保守值（不依赖 SIL 理想无噪高度），比力自适应
  float noise_p = 0.01f, noise_v = 0.01f, noise_f = 1.0f;
  // 比力新息滑动方差（自适应噪声）：实飞无需预知噪声量级，大噪声自动降权
  float noise_est = 1.0f;

  void set_accel_noise(float rms) { noise_f = rms * rms + 1e-6f; }

  // 顺序标量更新：观测行向量 hrow 为 1x3
  void scalar_update(const float hrow[3], float z, float rvar) {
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

  // 每拍调用：u = a_cmd + g（实际下发的期望比力），g 为标称重力；
  // 三路观测与 has_* 标记。
  void step(float dt, float u, float g, float z_p, bool has_p, float z_v, bool has_v,
            float z_f, bool has_f) {
    if (!init) {
      xs[0] = z_p; xs[1] = z_v; xs[2] = 1.0f;
      init = true;
    }
    // 预测状态
    float pos = xs[0], vel = xs[1], kg = xs[2];
    xs[0] = pos + vel * dt;
    xs[1] = vel + (kg * u - g) * dt;
    // 预测协方差：fmat = [[1,dt,0],[0,1,u·dt],[0,0,1]]
    float fmat[3][3] = {{1, dt, 0}, {0, 1, u * dt}, {0, 0, 1}};
    float fcov[3][3];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        float acc = 0;
        for (int m = 0; m < 3; ++m) acc += fmat[i][m] * cov[m][j];
        fcov[i][j] = acc;
      }
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        float acc = 0;
        for (int m = 0; m < 3; ++m) acc += fcov[i][m] * fmat[j][m];
        cov[i][j] = acc;
      }
    cov[0][0] += q_p; cov[1][1] += q_v; cov[2][2] += q_k;
    // 自适应比力观测噪声：用比力新息滑动方差在线估计（~1 s 时间常数），
    // 大噪声自动降权、靠位置/速度观测约束 k；设下限防新息偶然过小导致过度信任。
    if (has_f) {
      float innov_f = z_f - u * xs[2];
      noise_est = 0.995f * noise_est + 0.005f * (innov_f * innov_f);
      noise_f = noise_est > 0.04f ? noise_est : 0.04f;
    }
    // 观测更新
    if (has_p) { const float hrow[3] = {1, 0, 0}; scalar_update(hrow, z_p, noise_p); }
    if (has_v) { const float hrow[3] = {0, 1, 0}; scalar_update(hrow, z_v, noise_v); }
    if (has_f) { const float hrow[3] = {0, 0, u}; scalar_update(hrow, z_f, noise_f); }
    // k 限幅（与 THRUST_ADAPT 同口径，防估计跑飞）
    if (xs[2] < 0.6f) xs[2] = 0.6f;
    if (xs[2] > 1.6f) xs[2] = 1.6f;
  }

  float gain() const { return xs[2]; }
  float accel_up(float u, float g) const { return xs[2] * u - g; }
};

}  // namespace bfs