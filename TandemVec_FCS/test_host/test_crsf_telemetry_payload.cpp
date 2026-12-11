/**
 * @file    test_crsf_telemetry_payload.cpp
 * @module  固件/宿主回归/CRSF 遥测
 * @brief   按协议字节验证可独立复用的传感器净荷编码
 * @details 使用固定输入和预期字节核对字段顺序、长度、大端编码与有符号值。
 *          用两种模式文本核对短文本的零填充以及重复编码的一致性。
 * @theory  N/A（协议字节回归）
 * @ref     CrsfTelemetryPayload.h、ElrsFlightModeText.h
 * @frame   GPS 用 WGS84 经纬度，测试数值按线格式约定提供
 * @units   见编码函数形参；预期值均为净荷字节
 */
#include "CrsfTelemetryPayload.h"
#include "ElrsFlightModeText.h"

#include <cstdio>

int main()
{
  using namespace bfs::crsf;
  using namespace bfs::elrs;

  int failures = 0;
  const auto check = [&failures](const char *name, bool passed) {
    std::printf("[%s] %s\n", passed ? "PASS" : "FAIL", name);
    failures += !passed;
  };

  check("BATTERY: voltage, current, 24-bit capacity, remaining",
        batteryPayload(12650.0f, 0x0123, 0x045678, 71) ==
            std::array<std::uint8_t, 8>{{0, 0x7e, 0x01, 0x23, 0x04, 0x56, 0x78, 71}});
  check("ATTITUDE: signed pitch/roll/yaw in wire order",
        attitudePayload(-0.5f, 0.25f, 1.0f) ==
            std::array<std::uint8_t, 6>{{0xec, 0x78, 0x09, 0xc4, 0x27, 0x10}});
  check("BARO_ALTITUDE: negative altitude and vertical speed",
        baroPayload(-0.75f, -1.25f) == std::array<std::uint8_t, 4>{{0x27, 0x09, 0xff, 0x83}});
  check("GPS: signed latitude and double precision altitude",
        gpsPayload(-1.0, 2.0, 10.0f, 270.0f, 123.99999, 13) ==
            GpsPayload{{0xff, 0x67, 0x69, 0x80, 0x01, 0x31, 0x2d, 0x00,
                        0x01, 0x68, 0x69, 0x78, 0x04, 0x63, 13}});
  check("TEMP: source ID and signed tenths of a degree",
        temperaturePayload(2, -12.5f) == std::array<std::uint8_t, 3>{{2, 0xff, 0x83}});

  const FlightModeInput guided{true, Mode::kGuided, false, false, true};
  const FlightModeInput disarmed{false, Mode::kGuided, false, false, true};
  const auto guided_payload = buildFlightModePayload(guided);
  check("FLIGHT_MODE: zero-padded active mode", guided_payload ==
            std::array<char, kFlightModeFieldChars>{{'G', 'U', 'I', 'D', 'E', 'D', '-', 'D', 'E', 'G'}});
  check("FLIGHT_MODE: disarm clears previous text and padding",
        buildFlightModePayload(disarmed) ==
            std::array<char, kFlightModeFieldChars>{{'D', 'I', 'S', 'A', 'R', 'M'}});
  check("FLIGHT_MODE: same input produces identical bytes", buildFlightModePayload(guided) == guided_payload);

  return failures == 0 ? 0 : 1;
}
