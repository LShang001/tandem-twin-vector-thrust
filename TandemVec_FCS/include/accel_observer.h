/**
 * @file    accel_observer.h
 * @module  固件/公共库兼容入口
 * @brief   保留固件和宿主测试原有头文件路径
 * @details 通用实现由 UniGNC_Core 提供，外部项目可包含 <UniGNC/accel_observer.h>。
 * @theory  见 UniGNC_Core 同名头文件
 * @frame   NED（北、东）；垂直加速度向上为正
 * @units   见 UniGNC_Core 同名头文件
 */
#pragma once

#include "../lib/UniGNC_Core/src/UniGNC/accel_observer.h"

namespace bfs {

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