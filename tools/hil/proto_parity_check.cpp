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
  return 0;
}
