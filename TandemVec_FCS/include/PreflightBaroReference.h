/**
 * @file PreflightBaroReference.h
 * @module 固件/共轴起飞前气压基准
 * @brief 只在首次解锁前、无定位且静止时跟踪缓慢的地面气压变化。
 * @details 高度差的两项采用相同温标，避免板温自热造成假位移。解锁后回到原起飞基准。
 * @theory 标准大气气压高度差、一阶低通
 * @ref Dps310.cpp calculateAltitude，ISO 2533 标准大气
 * @frame NED，相对高度向上为正（−D）
 * @units Pa、m、ms、°C
 */
#pragma once
#include <cmath>
#include <stdint.h>

namespace bfs {
class PreflightBaroReference {
 public:
  // @formula h = T/L × (1 − (P/P_ref)^(R L / g M))，固定 T=288.15 K。
  // @ref ISO 2533，使用 log1p 和 expm1 保留近零小压差的精度。
  static float height(float p, float ref) {
    return -(288.15f / 0.0065f) * std::expm1(0.190266f * std::log1p((p-ref)/ref));
  }
  void start(float pressurePa) {
    reference_pa_ = pressurePa;
    trim_m_ = 0;
    tracking_ = false;
    active_ = std::isfinite(pressurePa) && pressurePa > 0;
  }
  void finish() { active_ = false; tracking_ = false; }
  bool active() const { return active_; }
  float trim() const { return trim_m_; }
  float relative(float pressurePa) const { return height(pressurePa, reference_pa_) - trim_m_; }
  void update(float pressurePa, uint32_t now, bool stationary) {
    if (!active_ || !stationary || !(pressurePa>0) || !std::isfinite(pressurePa)) {
      tracking_ = false;
      return;
    }
    const uint32_t elapsed = now - last_ms_;
    last_ms_ = now;
    const float residual = relative(pressurePa);
    // 跳变和断流均不得拿来更新零点。静止重获后先建立时间基准。
    const bool follow = tracking_ && elapsed <= 50U && std::fabs(residual) < 0.75f;
    tracking_ = true;
    if (!follow) return;
    // @formula Δb = clamp((h−b)dt/(30s+dt), ±0.01m/s × dt)。
    // @ref PreflightBaroReference.h，地面慢漂策略，不能吸收快速压力变化。
    const float dt = elapsed * 0.001f;
    const float step = residual * dt / (30.0f + dt);
    const float limit = 0.01f * dt;
    trim_m_ += step > limit ? limit : (step < -limit ? -limit : step);
  }
 private:
  float reference_pa_ = 0, trim_m_ = 0;
  uint32_t last_ms_ = 0;
  bool tracking_ = false, active_ = false;
};
} // namespace bfs
