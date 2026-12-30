/**
 * @file gnss_lever_arm.h
 * @module 导航/天线相位中心与惯导参考点换算
 * @brief 只记录相对姿态和原始角速率。延迟外推时不回放协方差，也不把天线旋转当作平动。
 * @details 每次传播前存入上一个有效时刻的姿态及角速率。按实际 dt 回溯，跨四元数符号翻转取短弧。
 * @formula p_A = p_I + C_b^n r，v_A = v_I + C_b^n (ω_eb^b × r)
 * @ref MOD-002 §0、REF-120 §9.6、S05-机载制导协议 §4
 * @frame 机体系 FRD，导航系 NED。r 由 IMU 指向天线，速度为相对地球的速度。
 * @units m、m/s、s、rad/s
 */
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include "eigen.h"
#include "Eigen/Dense"

namespace bfs {
struct GnssLeverOffset {
  Eigen::Matrix3f rotation = Eigen::Matrix3f::Identity();
  Eigen::Vector3f position = Eigen::Vector3f::Zero();
  Eigen::Vector3f velocity = Eigen::Vector3f::Zero();
};

/// 输入的陀螺已经扣过零偏。减去地球自转后才是相对地球的角速度。
/// @formula Δv^n = C_b^n(ω_ib^b × r^b) − ω_ie^n × Δp^n
/// @ref REF-120 §9.6、MOD-002 §0
inline GnssLeverOffset gnssLeverOffset(const Eigen::Matrix3f &body_to_ned,
                                      const Eigen::Vector3f &gyro_unbiased,
                                      const Eigen::Vector3f &earth_rate_ned,
                                      const Eigen::Vector3f &arm_frd) {
  GnssLeverOffset out;
  out.rotation = body_to_ned;
  out.position = body_to_ned * arm_frd;
  out.velocity = body_to_ned * gyro_unbiased.cross(arm_frd) - earth_rate_ned.cross(out.position);
  return out;
}

/// 仅用于关闭整状态延迟回放的构型。80 个 5 ms 区间覆盖 400 ms；找不到时拒绝旧观测。
class GnssLeverHistory {
 public:
  static constexpr unsigned kDepth = 80;
  void clear() { count_ = next_ = 0; alignment_ = Eigen::Quaternionf::Identity(); }

  // 延迟超过相邻两次 GNSS 的间隔时，取出的旧姿态也要反映刚注入的姿态反馈。
  // @formula A ← (q_new q_old⁻¹) A，缓存存 A⁻¹q，读出恢复 A_now q_cache。
  // @ref S05-机载制导协议 §4。仅更新一个公共旋转，不逐条回放历史协方差。
  void align(const Eigen::Quaternionf &before,const Eigen::Quaternionf &after) {
    if (count_) alignment_=(after*before.conjugate()*alignment_).normalized();
  }
  void push(const Eigen::Quaternionf &q, const Eigen::Vector3f &gyro, float dt) {
    if (!(dt > 0.f && std::isfinite(dt)) || !gyro.allFinite() || !q.coeffs().allFinite()) {
      clear();
      return;
    }
    auto &entry = samples_[next_];
    entry.q = alignment_.conjugate()*q;
    entry.gyro = gyro;
    entry.dt = dt;
    if (++next_ == kDepth) next_ = 0;
    if (count_ < kDepth) ++count_;
  }

  /// age 是相对最后一拍传播终点的年龄。q 与 gyro 入参为当前值，成功时改写为量测时刻值。
  /// @formula q(t) = normalize((1−u)q_1 + u·sign(q_1·q_0)q_0)，u = (age−累计时长)/dt
  /// @ref MOD-002 §0、S05-机载制导协议 §4
  bool at(float age, Eigen::Quaternionf &q, Eigen::Vector3f &gyro) const {
    if (!std::isfinite(age) || age < 0.f) return false;
    if (age == 0.f) return true;
    unsigned i = next_;
    const Eigen::Quaternionf current = alignment_.conjugate()*q;
    const Eigen::Quaternionf *end = &current;
    const Eigen::Vector3f *rate = &gyro;
    const Eigen::Vector3f *newer = nullptr;
    float newer_dt = 0.f;
    for (unsigned n=0; n<count_; ++n) {
      if (i == 0) i = kDepth;
      const auto &entry = samples_[--i];
      if (age <= entry.dt + 1.e-6f) {
        const float u = age >= entry.dt ? 1.f : age / entry.dt;
        const float signed_u = end->dot(entry.q) < 0.f ? -u : u;
        Eigen::Quaternionf at;
        at.coeffs() = (1.f-u)*end->coeffs() + signed_u*entry.q.coeffs();
        if (!(at.squaredNorm() > .5f)) return false;
        // 陀螺是区间平均值，时标在区间中点。只在相邻中点之间插值，边界不外推。
        Eigen::Vector3f omega = *rate;
        if (u >= .5f && n+1 < count_) {
          const auto &older = samples_[i ? i-1 : kDepth-1];
          const float w = (2.f*age-entry.dt)/(entry.dt+older.dt);
          omega += std::min(1.f,w)*(entry.gyro-*rate);
        } else if (u < .5f && newer) {
          const float w = (entry.dt-2.f*age)/(entry.dt+newer_dt);
          omega += w*(*newer-*rate);
        }
        q = (alignment_*at).normalized();
        gyro = omega;
        return q.coeffs().allFinite() && gyro.allFinite();
      }
      age -= entry.dt;
      end = &entry.q;
      newer = rate;
      newer_dt = entry.dt;
      rate = &entry.gyro;
    }
    return false;
  }
 private:
  struct Sample { Eigen::Quaternionf q; Eigen::Vector3f gyro; float dt; };
  std::array<Sample,kDepth> samples_;
  Eigen::Quaternionf alignment_=Eigen::Quaternionf::Identity();
  unsigned next_ = 0, count_ = 0;
};
} // namespace bfs
