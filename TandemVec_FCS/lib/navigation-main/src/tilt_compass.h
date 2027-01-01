/**
 * @file    tilt_compass.h
 * @module  固件/导航（初始姿态对准/调平定向）
 * @brief   由重力方向与地磁方向解析出机体系初始横滚、俯仰与航向
 * @details 输入：机体系加速度计读数（比力，m/s²）与磁力计读数（任意单位）；
 *          处理：归一化 → 俯仰/横滚解析 → 磁矢量倾斜补偿后 atan2 求航向；
 *          输出：[Yaw, Pitch, Roll]（rad），作为 Ekf15State::Initialize() 的
 *          初始姿态。不变量：输入向量先归一化，故只使用方向信息；不做磁校准。
 * @theory  3-2-1 欧拉角调平 @ref REF-120 §9.9.1 p.323–324（粗对准：重力矢量定
 *          水平、磁矢量定方位）；倾斜补偿磁航向的坐标变换见 @ref REF-120 §9.2
 *          p.252–266（方向余弦阵与欧拉角关系）
 * @frame   输入为机体系 FRD（x 前 / y 右 / z 下）比力与磁场；输出为 NED 下的
 *          [Yaw, Pitch, Roll]，与全库 eul2quat()/quat2angle() 顺序一致
 * @units   输入加速度 m/s²，磁场任意单位（内部归一化）；输出 rad
 * @note    1) 要求静止或匀速（无显著线加速度），否则 roll/pitch 被运动污染；
 *          2) pitch=±90° 时 cos(pitch)=0，roll/yaw 落入万向节锁奇异区；
 *          3) 无磁时传零向量，调平结果不提供绝对航向。
 * @see     ekf_15_state.h::Initialize()、docs/08-参考资料/notes/04-航向与磁辅助.md
 */
#ifndef NAVIGATION_SRC_TILT_COMPASS_H_  // NOLINT
#define NAVIGATION_SRC_TILT_COMPASS_H_

#include "eigen.h"  // NOLINT
#include "Eigen/Dense"

namespace bfs {

/**
 * @brief 由重力方向与磁方位解析初始 [Yaw, Pitch, Roll]
 * @param[in] accel 机体系 FRD 三轴加速度计读数 [m/s²]，静止时方向为 −g
 * @param[in] mag   机体系 FRD 三轴磁力计读数（任意单位，内部归一化）
 * @return [Yaw(0), Pitch(1), Roll(2)]，单位 rad；yaw ∈ (−π, π]
 * @formula θ=atan2(f_x,hypot(f_y,f_z)), φ=atan2(−f_y,−f_z)。
 * @ref REF-120 §9.9.1，MOD-002 §3。静止比力沿天向，倒置时保留横滚象限。
 * @note 前向轴竖直时取零横滚规范；磁场无水平投影时只返回相对调平结果。
 */
inline Eigen::Vector3f TiltCompass(const Eigen::Vector3f &accel,
                                   const Eigen::Vector3f &mag) {
  const float norm = accel.norm();
  if (!(norm > 1e-3f) || !std::isfinite(norm)) return Eigen::Vector3f::Zero();
  const Eigen::Vector3f a = accel / norm;
  const float h = std::hypot(a.y(),a.z());
  const float roll = h > 1e-6f ? std::atan2(-a.y(),-a.z()) : 0.f;
  const float pitch = std::atan2(a.x(),h);
  const float sr = std::sin(roll), cr = std::cos(roll);
  const float east = mag.z()*sr - mag.y()*cr;
  const float north = mag.x()*h + a.x()*(mag.y()*sr + mag.z()*cr);
  const float yaw = mag.allFinite() && std::hypot(east,north) > 1e-4f*mag.norm()
      ? std::atan2(east,north) : 0.f;
  return {yaw,pitch,roll};
}

}  // namespace bfs

#endif  // NAVIGATION_SRC_TILT_COMPASS_H_ NOLINT
