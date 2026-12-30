/**
 * @file CoaxialOutputConstants.h
 * @module 固件/共轴执行器输出
 * @brief 共轴电调安全停机端与零推力端的独立标定常量。
 * @details 安全停机与有效推力分段处理，差速按两侧较小余量裁剪。
 * @frame N/A（双电机标量）
 * @units µs、%
 * @ref CTL-003 §2
 */
#pragma once

#include <cmath>

namespace bfs {
// 800 µs 是上锁/保护停机端。已解锁的零推力命令从 900 µs 起算。
inline constexpr float kCoaxialThrustZeroUs = 900.0f;
static_assert(kCoaxialThrustZeroUs == 900.f, "共轴零推力点为 900 µs");

inline bool coaxStopValid(float us) { return us >= 800.f && us <= kCoaxialThrustZeroUs; }
inline bool coaxMaxValid(float us) { return us >= 1900.f && us <= 2200.f; }

/// @formula PWM = 900 + clamp(u, 0, 100) × (max − 900) / 100
/// @ref CTL-003 §2。仅供已使能电机使用；上锁与保护由调用方单独选择停机端。
inline float coaxThrustPulseUs(float pct, float maximum)
{
    if (pct <= 0.f) return kCoaxialThrustZeroUs;
    if (pct >= 100.f) return maximum;
    return kCoaxialThrustZeroUs + pct * 0.01f * (maximum - kCoaxialThrustZeroUs);
}

/// @formula |差速| ≤ min(基准 − 零推力点, 满量程 − 基准)
/// @ref CTL-003 §2。均值保持不变，零推力和满推力时两侧均无差速余量。
inline float coaxYawMarginUs(float base, float maximum)
{
    return std::fmax(0.f, std::fmin(base - kCoaxialThrustZeroUs, maximum - base));
}
}
