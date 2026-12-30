/**
 * @file SensorI2cRouting.h
 * @module 固件/板载传感器总线
 * @brief 磁力计、电流计与气压计共用的物理布线选择。
 * @details I2C1 为 PB7/PB6，I2C2 为 PB11/PB10。只选择已有对象，不重复初始化总线。
 * @frame N/A @units N/A
 * @ref 电路拓扑参考.md @test test_sensor_i2c_routing.cpp
 */
#pragma once
#ifndef BFS_FLYINGRC_INA226
#if defined(ARDUINO_ARCH_STM32) && defined(BFS_COAXIAL_VTVL)
#define BFS_FLYINGRC_INA226 1
#else
#define BFS_FLYINGRC_INA226 0
#endif
#endif
#ifndef BFS_MAG_ON_IIC2
#define BFS_MAG_ON_IIC2 0
#endif
#ifndef BFS_INA226_ON_IIC2
// 旧装配显式把磁力计改回 I2C2 时，同时保留原来的 I2C1 电流计。
#if defined(BFS_COAXIAL_VTVL) && !BFS_MAG_ON_IIC2
#define BFS_INA226_ON_IIC2 1
#else
#define BFS_INA226_ON_IIC2 0
#endif
#endif
#define BFS_IIC2_SHARED (BFS_MAG_ON_IIC2 || (BFS_FLYINGRC_INA226 && BFS_INA226_ON_IIC2))

namespace sensor_i2c {
template<class Bus> inline Bus &magnetometer(Bus &one, Bus &two) {
  return BFS_MAG_ON_IIC2 ? two : one;
}
template<class Bus> inline Bus &currentMeter(Bus &one, Bus &two) {
  return BFS_INA226_ON_IIC2 ? two : one;
}
} // namespace sensor_i2c
