/**
 * @file    guided_thrust_kf.h
 * @module  固件/GUIDED 垂直通道推力增益估计（状态估计器版）
 * @brief   三状态线性 KF：[高度Up+, 垂直速度Up+, 推力增益k]，融合高度/速度/比力三路观测，
 *          输出干净的推力增益 k̂ 供垂直加速度补偿，替代"原始比力除指令+低通"的 THRUST_ADAPT。
 * @details 动力学（dt=0.005s，200Hz）：
 *            p' = p + v·dt
 *            v' = v + (k·u − g)·dt      u = a_cmd + g 为已知指令比力
 *            k' = k                    （随机游走，慢变）
 *          观测：z_p = p（气压/EKF高度）、z_v = v（EKF垂直速度）、z_f = k·u（加速度计比力）。
 *          大噪声时 R_f 大，KF 自动降低比力权重，靠位置/速度观测＋动力学耦合约束 k，
 *          这是单纯低通做不到的交叉校验。重力模型偏差/加速度计零偏在稳态被 k̂ 吸收为
 *          等效增益（k̂ = k − δg/u），补偿式 k̂·u − g 一并覆盖；机动时引入的误差约 δg·a_cmd/g，
 *          因 δg~1e-3 m/s² 量级而可忽略。
 * @frame   Up+（高度/速度向上为正），比力向上为正
 * @units   m、m/s、无量纲k、m/s²
 * @note    3x3 手写矩阵，无 Eigen 依赖；顺序标量更新，数值稳定。
 *          仅估计器替换，补偿公式与限幅沿用 THRUST_ADAPT，保证对照公平。
 * @see     flight_control.cpp BFS_GUIDED_THRUST_KF 分支、BFS_GUIDED_THRUST_ADAPT
 */
#pragma once
#include <cmath>

namespace bfs {

// 仅诊断用：最近一次 k 估计，供 SIL 落 CSV 与 k̂ 对真值比较。
// 不参与任何控制计算；默认 1.0 表示"未启用/未更新"。
inline float g_guided_k_debug = 1.0f;

struct GuidedThrustKF {
  float x[3] = {0.0f, 0.0f, 1.0f};  // [p, v, k]
  // 初始协方差：k 必须覆盖可能的失配范围（换电池/推力曲线可到 ±40%），
  // 否则先验过强会把真实偏差当噪声拒掉——实测 P[2][2]=0.01 时
  // k_true=0.6 只估到 0.775（偏差被压回 1 的方向）。
  float P[3][3] = {{0.1f, 0, 0}, {0, 0.1f, 0}, {0, 0, 0.09f}};
  bool init = false;

  // 过程噪声（每步方差）：p/v 模型误差小，k 慢随机游走
  float q_p = 1e-8f, q_v = 1e-4f, q_k = 1e-8f;
  // 观测噪声方差：高度/速度取保守值（不依赖 SIL 理想无噪高度），比力自适应
  float R_p = 0.01f, R_v = 0.01f, R_f = 1.0f;
  // 比力新息滑动方差（自适应 R_f）：实飞无需预知噪声量级，大噪声自动降权
  float noise_est = 1.0f;

  void set_accel_noise(float rms) { R_f = rms * rms + 1e-6f; }

  // 顺序标量更新：H 为 1x3 行向量
  void scalar_update(const float H[3], float z, float R) {
    float PH[3] = {0, 0, 0};
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) PH[i] += P[i][j] * H[j];
    float S = R;
    for (int j = 0; j < 3; ++j) S += H[j] * PH[j];
    if (S < 1e-9f) return;
    float K[3] = {PH[0] / S, PH[1] / S, PH[2] / S};
    float innov = z;
    for (int j = 0; j < 3; ++j) innov -= H[j] * x[j];
    for (int i = 0; i < 3; ++i) x[i] += K[i] * innov;
    // P = (I − K H) P
    float NP[3][3];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        float s = P[i][j];
        for (int m = 0; m < 3; ++m) s -= K[i] * H[m] * P[m][j];
        NP[i][j] = s;
      }
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) P[i][j] = NP[i][j];
  }

  // 每拍调用：u = a_cmd + g（已知指令比力），g 为标称重力；
  // z_p/z_v/z_f 为三路观测，has_* 标记该观测本拍是否有效。
  void step(float dt, float u, float g, float z_p, bool has_p, float z_v, bool has_v,
            float z_f, bool has_f) {
    if (!init) {
      x[0] = z_p; x[1] = z_v; x[2] = 1.0f;
      init = true;
    }
    // 预测 x = F x
    float p = x[0], v = x[1], k = x[2];
    x[0] = p + v * dt;
    x[1] = v + (k * u - g) * dt;
    // x[2] 不变
    // 预测 P = F P Fᵀ + Q，F = [[1,dt,0],[0,1,u·dt],[0,0,1]]
    float F[3][3] = {{1, dt, 0}, {0, 1, u * dt}, {0, 0, 1}};
    float FP[3][3];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        float s = 0;
        for (int m = 0; m < 3; ++m) s += F[i][m] * P[m][j];
        FP[i][j] = s;
      }
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        float s = 0;
        for (int m = 0; m < 3; ++m) s += FP[i][m] * F[j][m];
        P[i][j] = s;
      }
    P[0][0] += q_p; P[1][1] += q_v; P[2][2] += q_k;
    // 自适应比力观测噪声：用比力新息滑动方差在线估 R_f（~1s 时间常数），
    // 大噪声自动降权、靠位置/速度观测约束 k；设下限防新息偶然过小导致过度信任。
    if (has_f) {
      float innov_f = z_f - u * x[2];
      noise_est = 0.995f * noise_est + 0.005f * (innov_f * innov_f);
      R_f = noise_est > 0.04f ? noise_est : 0.04f;
    }
    // 观测更新
    if (has_p) { const float H[3] = {1, 0, 0}; scalar_update(H, z_p, R_p); }
    if (has_v) { const float H[3] = {0, 1, 0}; scalar_update(H, z_v, R_v); }
    if (has_f) { const float H[3] = {0, 0, u}; scalar_update(H, z_f, R_f); }
    // k 限幅（与 THRUST_ADAPT 同口径，防估计跑飞）
    if (x[2] < 0.6f) x[2] = 0.6f;
    if (x[2] > 1.6f) x[2] = 1.6f;
  }

  float gain() const { return x[2]; }
  float accel_up(float u, float g) const { return x[2] * u - g; }
};

}  // namespace bfs