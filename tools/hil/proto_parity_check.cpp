/**
 * @file    proto_parity_check.cpp
 * @brief   HIL 协议一致性对拍用的固件侧取样程序
 * @module  tools/hil/proto-parity
 *
 * 直接用固件真实的 hil_link.h 算 CRC、状态帧与遥控帧，供 check_proto_parity.py
 * 与 Python 实现逐字节对照。不需要板子，不碰串口。
 *
 * @note    编译见 check_proto_parity.py（g++ -O2 -std=c++14 -I TandemVec_FCS/src）。
 */
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>

// 最小 Uart 桩：只为让 hil_link.h 的 inline 定义通过编译。
// 本程序不实例化 poll()，桩方法不会被调用。
struct Uart
{
  int available() { return 0; }
  int read() { return -1; }
  size_t write(const uint8_t *, size_t) { return 0; }
};

#include "hil_link.h"

int main()
{
  // 固定取样集：两边必须完全一致，任何一项不同即视为协议不通
  const uint8_t a[] = {};
  printf("crc16_empty=0x%04X\n", hil_link::crc16(a, 0));

  const uint8_t b[] = {0x01};
  printf("crc16_one=0x%04X\n", hil_link::crc16(b, 1));

  const uint8_t c[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  printf("crc16_ccitt=0x%04X\n", hil_link::crc16(c, 9));

  const uint8_t d[] = {hil_link::kTypeUpImu, hil_link::kUpImuLen};
  printf("crc16_up_prefix=0x%04X\n", hil_link::crc16(d, 2));

  float vals[10] = {1.5f, -2.5f, 30.0f, 28.0f, 0.01f,
                    0.1f, -0.05f, 1.57f, 10.2f, 0.02f};
  uint8_t frame[64];
  const uint16_t n = hil_link::buildStatus(frame, vals);
  printf("down_len=%u\n", n);
  printf("down_hex=");
  for (uint16_t i = 0; i < n; ++i)
  {
    printf("%02X", frame[i]);
  }
  printf("\n");

  // 上行 IMU 帧的取样：用同一组固定的 gyro/accel
  float up[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -9.80665f};
  uint8_t upframe[64];
  upframe[0] = hil_link::kHead0;
  upframe[1] = hil_link::kHead1;
  upframe[2] = hil_link::kTypeUpImu;
  upframe[3] = hil_link::kUpImuLen;
  memcpy(&upframe[4], up, hil_link::kUpImuLen);
  uint8_t body[hil_link::kUpImuLen + 2];
  body[0] = hil_link::kTypeUpImu;
  body[1] = hil_link::kUpImuLen;
  memcpy(&body[2], up, hil_link::kUpImuLen);
  const uint16_t uc = hil_link::crc16(body, hil_link::kUpImuLen + 2);
  printf("up_crc_computed=0x%04X\n", uc);
  printf("up_body_hex=");
  for (int bi = 0; bi < hil_link::kUpImuLen + 2; ++bi) printf("%02X", body[bi]);
  printf("\n");
  upframe[4 + hil_link::kUpImuLen] = static_cast<uint8_t>(uc >> 8);
  upframe[5 + hil_link::kUpImuLen] = static_cast<uint8_t>(uc & 0xFF);
  printf("up_hex=");
  for (uint16_t i = 0; i < 6 + hil_link::kUpImuLen; ++i)
  {
    printf("%02X", upframe[i]);
  }
  printf("\n");

  // 遥控帧取样：16 通道，索引 4（CH5 解锁）拉高
  uint16_t rcbuf[16];
  for (int i = 0; i < 16; ++i) rcbuf[i] = 1500;
  rcbuf[4] = 1800;
  uint8_t rcbody[hil_link::kUpRcLen + 2];
  rcbody[0] = hil_link::kTypeUpRc;
  rcbody[1] = hil_link::kUpRcLen;
  memcpy(&rcbody[2], rcbuf, hil_link::kUpRcLen);
  const uint16_t rcc = hil_link::crc16(rcbody, hil_link::kUpRcLen + 2);
  uint8_t rcframe[64];
  rcframe[0] = hil_link::kHead0;
  rcframe[1] = hil_link::kHead1;
  memcpy(&rcframe[2], rcbody, hil_link::kUpRcLen + 2);
  rcframe[4 + hil_link::kUpRcLen] = static_cast<uint8_t>(rcc >> 8);
  rcframe[5 + hil_link::kUpRcLen] = static_cast<uint8_t>(rcc & 0xFF);
  printf("rc_hex=");
  for (uint16_t i = 0; i < 6 + hil_link::kUpRcLen; ++i)
  {
    printf("%02X", rcframe[i]);
  }
  printf("\n");

  // GNSS 帧取样：经纬用 double，与 Python 的 <dd7fbb 对拍
  uint8_t gnbody[hil_link::kUpGnssLen + 2];
  gnbody[0] = hil_link::kTypeUpGnss;
  gnbody[1] = hil_link::kUpGnssLen;
  const double lat = 0.5, lon = 1.9;
  const float alt = 100.0f;
  const float vel[3] = {0.0f, 0.0f, 0.0f};
  const float acc3[3] = {5.0f, 5.0f, 5.0f};
  memcpy(&gnbody[2 + hil_link::kGnssOffLat], &lat, 8);
  memcpy(&gnbody[2 + hil_link::kGnssOffLon], &lon, 8);
  memcpy(&gnbody[2 + hil_link::kGnssOffAlt], &alt, 4);
  memcpy(&gnbody[2 + hil_link::kGnssOffVel], vel, 12);
  memcpy(&gnbody[2 + hil_link::kGnssOffAcc], acc3, 12);
  gnbody[2 + hil_link::kGnssOffFix] = 3;
  gnbody[2 + hil_link::kGnssOffSv] = 12;
  const uint16_t gc = hil_link::crc16(gnbody, hil_link::kUpGnssLen + 2);
  uint8_t gnframe[64];
  gnframe[0] = hil_link::kHead0;
  gnframe[1] = hil_link::kHead1;
  memcpy(&gnframe[2], gnbody, hil_link::kUpGnssLen + 2);
  gnframe[4 + hil_link::kUpGnssLen] = static_cast<uint8_t>(gc >> 8);
  gnframe[5 + hil_link::kUpGnssLen] = static_cast<uint8_t>(gc & 0xFF);
  // CRSF 通道帧对拍：照抄 communication.cpp sendCrsfRcChannels 的组帧逻辑
  {
    uint8_t crsfBody[26];
    crsfBody[0] = 0xC8;   // CRSF_SYNC_BYTE
    crsfBody[1] = 24;     // 类型+负载+CRC
    crsfBody[2] = 0x16;   // RC_CHANNELS_PACKED
    uint64_t acc = 0;
    int nbits = 0;
    int payIdx = 3;
    for (int i = 0; i < 16; ++i)
    {
      const uint16_t pwm = 1500;
      uint16_t raw = static_cast<uint16_t>(
          roundf(((static_cast<float>(pwm) - 988.0f) * 1638.0f / 1024.0f) + 172.0f));
      raw &= 0x07FF;
      acc = (acc << 11) | raw;
      nbits += 11;
      while (nbits >= 8 && payIdx < 25)
      {
        nbits -= 8;
        crsfBody[payIdx++] = static_cast<uint8_t>((acc >> nbits) & 0xFF);
      }
    }
    if (nbits > 0 && payIdx < 25)
    {
      crsfBody[payIdx++] = static_cast<uint8_t>((acc << (8 - nbits)) & 0xFF);
    }
    while (payIdx < 25) crsfBody[payIdx++] = 0;
    // CRC8-DVB-S2：查表法等价于逐位 poly=0xD5
    uint8_t crc = 0;
    for (int i = 2; i < 25; ++i)
    {
      crc ^= crsfBody[i];
      for (int b = 0; b < 8; ++b)
        crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0xD5) : static_cast<uint8_t>(crc << 1);
    }
    crsfBody[25] = crc;
    // 气压帧取样
  {
    float baroAlt = 3.25f;
    uint8_t bbody[6];
    bbody[0] = hil_link::kTypeUpBaro;
    bbody[1] = 4;
    memcpy(&bbody[2], &baroAlt, 4);
    const uint16_t bc = hil_link::crc16(bbody, 6);
    uint8_t bframe[10];
    bframe[0] = hil_link::kHead0;
    bframe[1] = hil_link::kHead1;
    memcpy(&bframe[2], bbody, 6);
    bframe[8] = static_cast<uint8_t>(bc >> 8);
    bframe[9] = static_cast<uint8_t>(bc & 0xFF);
    printf("baro_hex=");
    for (int i = 0; i < 10; ++i) printf("%02X", bframe[i]);
    printf("\n");
  }

  printf("crsf_hex=");
    for (int i = 0; i < 26; ++i) printf("%02X", crsfBody[i]);
    printf("\n");
  }

  printf("gnss_hex=");
  for (uint16_t i = 0; i < 6 + hil_link::kUpGnssLen; ++i)
  {
    printf("%02X", gnframe[i]);
  }
  printf("\n");
  return 0;
}
