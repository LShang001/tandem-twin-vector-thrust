/**
 * @file    HeadingRotation.h
 * @module  固件/水平航向变换
 * @brief   实体定点摇杆与 LinkHub 共用机身水平前右和导航北东变换
 * @frame   存档系 FRD 的水平航向投影与导航 NED，不旋转垂向
 * @units   航向 rad，由北向东为正。水平分量同量纲。
 * @formula [N,E]ᵀ = R(ψ)[前,右]ᵀ，逆变换使用 R(−ψ)。
 * @ref     MOD-002 §2，PROTOCOL-001
 * @test    test_host/test_flight_mission.cpp
 */
#pragma once
#include <cmath>

/**
 * @brief NED坐标系到机体系的二维旋转
 */
inline void nedToBody(float ned_x, float ned_y, float yaw_rad, float &body_x, float &body_y)
{
  float cos_yaw = cosf(yaw_rad);
  float sin_yaw = sinf(yaw_rad);
  body_x = ned_x * cos_yaw + ned_y * sin_yaw;
  body_y = -ned_x * sin_yaw + ned_y * cos_yaw;
}

/**
 * @brief 机体系到NED坐标系的二维旋转
 */
inline void bodyToNed(float body_x, float body_y, float yaw_rad, float &ned_x, float &ned_y)
{
  float cos_yaw = cosf(yaw_rad);
  float sin_yaw = sinf(yaw_rad);
  ned_x = body_x * cos_yaw - body_y * sin_yaw;
  ned_y = body_x * sin_yaw + body_y * cos_yaw;
}
