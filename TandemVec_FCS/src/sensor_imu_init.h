/**
 * @file    sensor_imu_init.h
 * @module  固件/输入适配
 * @brief   声明 IMU 和磁力计启动入口
 * @details 启动完成后由 sensor_imu 接管运行态采集。
 * @theory  N/A（现有器件及协议入口的装配）
 * @frame   传感器原始坐标系 RUB 和 Madgwick 输入 FLU
 * @units   加速度 g，角速度 dps，时间 ms
 */
#pragma once

/// @brief 启动 I2C1、探测磁芯片并读取原有标定；成功时返回 true。
bool initMagnetometer();
/// @brief 装配六轴 IMU 并初始化滤波状态；0 成功，负值保留原驱动或超时错误码。
int initImu();
