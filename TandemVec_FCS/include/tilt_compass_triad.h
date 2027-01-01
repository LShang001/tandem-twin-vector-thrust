/**
 * @file tilt_compass_triad.h
 * @module 固件/导航初始对准
 * @brief 从静止比力和非共线磁场构造 FRD 到 NED 的方向余弦阵。
 * @details 单位为 m/s²、µT，归一化后仅使用方向。失败不覆盖调用者输出。
 * @frame FRD → NED，C 的三行分别为北、东、地在机体系的分量。
 * @units 输入 m/s²、µT，矩阵无量纲，角度 rad。
 * @ref REF-120 §9.9.1，MOD-002 §3。
 */
#pragma once

#include <cmath>
#include <Eigen/Dense>
#include <Eigen/Geometry>

// @formula d=−f/|f|，e=normalize(d×m)，n=e×d。水平磁分量消失时不定向。
// @ref REF-120 §9.9.1。先归一化再判断共线，阈值与磁场单位无关。
inline bool TiltCompassBasis(const Eigen::Vector3f &accel, const Eigen::Vector3f &mag,
                             Eigen::Matrix3f &body_to_magnetic) {
  const float a = accel.norm(), m = mag.norm();
  if (!(a > 1e-3f && m > 1e-6f) || !std::isfinite(a) || !std::isfinite(m)) return false;
  const Eigen::Vector3f down = -accel / a;
  const Eigen::Vector3f cross = down.cross(mag / m);
  const float horizontal = cross.norm();
  if (!(horizontal > 1e-4f)) return false;
  const Eigen::Vector3f east = cross / horizontal;
  body_to_magnetic.row(0) = east.cross(down).transpose();
  body_to_magnetic.row(1) = east.transpose();
  body_to_magnetic.row(2) = down.transpose();
  return true;
}

// 兼容欧拉角调用者。竖直时固定横滚为零，航向只代表组合角。
// @formula C_b^n=R_z(δ) C_b^m，δ=atan2(m_E,m_N)。@ref MOD-002 §3。
inline Eigen::Vector3f TiltCompassTRIAD(const Eigen::Vector3f &accel,
                                       const Eigen::Vector3f &mag,
                                       const Eigen::Vector3f &reference) {
  Eigen::Matrix3f c;
  if (!TiltCompassBasis(accel,mag,c) || !reference.allFinite() ||
      !(reference.head<2>().norm() > 1e-6f)) return Eigen::Vector3f::Zero();
  const float h = c.row(2).tail<2>().norm();
  const float decl = std::atan2(reference.y(),reference.x());
  const float yaw = h > 1e-6f ? std::atan2(c(1,0),c(0,0)) : std::atan2(-c(0,1),c(1,1));
  const float roll = h > 1e-6f ? std::atan2(c(2,1),c(2,2)) : 0.f;
  return {std::atan2(std::sin(yaw+decl),std::cos(yaw+decl)),std::atan2(-c(2,0),h),roll};
}
