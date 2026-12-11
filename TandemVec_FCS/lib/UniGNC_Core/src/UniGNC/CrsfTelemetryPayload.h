/**
 * @file    CrsfTelemetryPayload.h
 * @module  通信/CRSF 传感器净荷
 * @brief   将传感器数值编码为固定长度的大端 CRSF 净荷
 * @details 使用标准 C++ 字节数组；调用方提供单位明确的数值，并负责帧类型、地址、CRC 和发送。
 *          数值须有限且换算后落在线格式的可表示范围内。角度归一化和传感器有效性由调用方处理。
 * @theory  N/A（协议字段缩放与字节序）
 * @ref     lib/CrsfSerial/crsf_protocol.h；固件文档 2026-11-24 ELRS 回传降载与模式帧纠错
 * @frame   GPS 使用 WGS84 经纬度；姿态和垂速符号由调用方按 CRSF 约定提供
 * @units   各参数名标明输入单位；净荷字段按各函数的协议约定缩放
 */
#pragma once

#include <array>
#include <cstdint>

namespace bfs {
namespace crsf {

namespace detail {

/** @brief 写入 CRSF 大端 16 位字段；有符号量先按位型转换为无符号。 */
inline void putBe16(std::uint8_t *out, std::uint16_t value)
{
  out[0] = static_cast<std::uint8_t>(value >> 8U);
  out[1] = static_cast<std::uint8_t>(value);
}

/** @brief 写入 CRSF 大端 32 位字段。 */
inline void putBe32(std::uint8_t *out, std::uint32_t value)
{
  putBe16(out, static_cast<std::uint16_t>(value >> 16U));
  putBe16(out + 2, static_cast<std::uint16_t>(value));
}

}  // namespace detail

/** @brief 电池净荷：电压 0.1 V、电流 0.1 A、耗电量 24 位 mAh、剩余百分比。 */
inline std::array<std::uint8_t, 8> batteryPayload(float voltage_mv, std::uint16_t current_deci_a,
                                                  std::uint32_t consumed_mah, std::uint8_t remaining_pct)
{
  std::array<std::uint8_t, 8> out{};
  detail::putBe16(out.data(), static_cast<std::uint16_t>(voltage_mv / 100.0f));
  detail::putBe16(out.data() + 2, current_deci_a);
  out[4] = static_cast<std::uint8_t>(consumed_mah >> 16U);
  detail::putBe16(out.data() + 5, static_cast<std::uint16_t>(consumed_mah));
  out[7] = remaining_pct;
  return out;
}

/** @brief 姿态净荷：俯仰、滚转、航向依次编码为有符号 rad × 10000。 */
inline std::array<std::uint8_t, 6> attitudePayload(float pitch_rad, float roll_rad, float yaw_rad)
{
  std::array<std::uint8_t, 6> out{};
  detail::putBe16(out.data(), static_cast<std::int16_t>(pitch_rad * 10000.0f));
  detail::putBe16(out.data() + 2, static_cast<std::int16_t>(roll_rad * 10000.0f));
  detail::putBe16(out.data() + 4, static_cast<std::int16_t>(yaw_rad * 10000.0f));
  return out;
}

/** @brief 气压高度与垂速净荷：分米加 10000，垂速单位 cm/s。 */
inline std::array<std::uint8_t, 4> baroPayload(float altitude_m, float vertical_speed_mps)
{
  std::array<std::uint8_t, 4> out{};
  const auto altitude_dm = static_cast<std::int16_t>(altitude_m * 10.0f);
  detail::putBe16(out.data(), static_cast<std::uint16_t>(altitude_dm + 10000));
  detail::putBe16(out.data() + 2, static_cast<std::int16_t>(vertical_speed_mps * 100.0f));
  return out;
}

using GpsPayload = std::array<std::uint8_t, 15>;

/** @brief GPS 净荷：经纬度 1e-7 度、地速 0.1 km/h、航迹角 0.01 度、高度加 1000 m。 */
inline GpsPayload gpsPayload(double latitude_deg, double longitude_deg, float ground_speed_mps,
                             float course_deg, double altitude_m, std::uint8_t satellites)
{
  GpsPayload out{};
  detail::putBe32(out.data(), static_cast<std::int32_t>(latitude_deg * 1e7));
  detail::putBe32(out.data() + 4, static_cast<std::int32_t>(longitude_deg * 1e7));
  detail::putBe16(out.data() + 8, static_cast<std::uint16_t>(ground_speed_mps * 3.6f * 10.0f));
  detail::putBe16(out.data() + 10, static_cast<std::uint16_t>(course_deg * 100.0f));
  detail::putBe16(out.data() + 12, static_cast<std::uint16_t>(altitude_m + 1000.0));
  out[14] = satellites;
  return out;
}

/** @brief 单路温度净荷：数据源编号和有符号温度 0.1 °C。 */
inline std::array<std::uint8_t, 3> temperaturePayload(std::uint8_t source_id, float temperature_c)
{
  std::array<std::uint8_t, 3> out{{source_id, 0, 0}};
  detail::putBe16(out.data() + 1, static_cast<std::int16_t>(temperature_c * 10.0f));
  return out;
}

}  // namespace crsf
}  // namespace bfs
