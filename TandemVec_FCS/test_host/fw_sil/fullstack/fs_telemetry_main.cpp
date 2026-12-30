/**
 * @file    fs_telemetry_main.cpp
 * @module  固件/全链路数字孪生（fs：遥测帧字节级验证）
 * @brief   让真实 `communication.cpp` 构造机载链路帧，导出字节并按协议解析回原值
 * @details 被测为真实 sendPositionVelocityData() 的 S05 状态与扩展。
 *          输入：直接赋值 `AHRS_Packet`、`IMU_Packet`、`relative_north/east`、
 *                `relative_down/velocity_down` 等固件全局量；
 *          处理：调用真实组帧函数，从 `ONBOARD_LINK_UART` 捕获写出的字节；
 *          输出：帧头/帧尾/长度/逐字段值，与注入值比对。
 * @theory  N/A（帧契约验证）
 * @ref     src/communication.cpp:1940 sendPositionVelocityData、
 *          docs（机载链路 0xAA…0x55 小端 float 帧）
 * @frame   机载链路机体系/相对坐标系字段见函数内注释（[3] p_n、[5] p_u 等）
 * @units   位姿字段单位见字段注释（m / m/s / rad / rad/s / m/s²）
 * @note    ★这条链只能证明"固件写出的字节符合它自己声明的布局"，不能证明
 *          上位机按同一布局解析——后者要在 GCS 侧另做一次解析对拍。
 *          字节序是小端（memcpy 直拷 STM32 内存），不是网络序。
 * @test    本文件即测试：退出码 0 = 通过。
 */

#include "Arduino.h"
#include "state_data.h"
#include "communication.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace
{
int g_fail = 0;
void check(bool cond, const char *name)
{
  std::printf(cond ? "[PASS] %s\n" : "[FAIL] %s\n", name);
  if (!cond) ++g_fail;
}

/// 按固件声明的布局取第 i 个 float（小端）。
float fieldAt(const uint8_t *buf, int i)
{
  float v = 0.0f;
  std::memcpy(&v, &buf[1 + i * 4], sizeof(float));
  return v;
}
}  // namespace

int main()
{
  std::printf("== 真实 communication.cpp 遥测帧字节验证 ==\n");

  // ---------- 注入已知状态 ----------
  g_sil_time_us = 12'345'000U;  // millis() = 12345 ms
  AHRS_Packet.Roll = 0.25f;
  AHRS_Packet.Pitch = -0.5f;
  AHRS_Packet.Heading = 1.5f;
  IMU_Packet.gyroscope_x = 0.01f;
  IMU_Packet.gyroscope_y = -0.02f;
  IMU_Packet.gyroscope_z = 0.03f;
  relative_north = 12.5f;
  relative_east = -3.25f;
  relative_down = -7.75f;
  INS_GNSS_Packet.velocity_down = -0.5f;
  nav_system_initialized=true;
  is_origin_lla_set=true;
  nav_data_source=NavDataSource::INTERNAL;
  origin_lat_deg=28.2000003;origin_lon_deg=112.9000001;origin_alt_m=50.67;
  INS_GNSS_Packet.velocity_north = 1.25f;
  INS_GNSS_Packet.velocity_east = -1.5f;
  check(g_onboard_link_proto==2, "上电默认 S05");
  g_nav_cmd_accel_valid = true;
  g_nav_cmd_accel_up_mps2 = 0.11f;
  g_nav_cmd_accel_e_mps2 = 0.22f;
  g_nav_cmd_accel_n_mps2 = 0.33f;

  // ---------- 调用真实组帧函数 ----------
  Serial5.silClearTx();
  Serial8.silClearTx();
  sendPositionVelocityData();

  const uint8_t *src = nullptr;
  size_t len = 0;
  const char *which = "";
  if (Serial8.silTxLen() > 0) { src = Serial8.silTxBuf(); len = Serial8.silTxLen(); which = "Serial8"; }
  else if (Serial5.silTxLen() > 0) { src = Serial5.silTxBuf(); len = Serial5.silTxLen(); which = "Serial5"; }

  std::printf("  帧从 %s 写出，长度 %u 字节\n", which, static_cast<unsigned>(len));
  check(src != nullptr, "组帧函数确实写出了字节");

  if (src == nullptr)
  {
    std::printf("\n=== 存在失败 ===（失败 %d 项）\n", g_fail);
    return 1;
  }

  // ---------- 帧结构 ----------
  check(len == 194, "状态与首次扩展合计 98 + 96 字节");
  if (len!=194) return 1;
  check(src[0]==0xAA && src[97]==0x55,"状态帧定界");
  double lla[3];std::memcpy(lla,src+73,sizeof(lla));
  check(lla[0]==origin_lon_deg && lla[1]==origin_lat_deg && lla[2]==origin_alt_m,"原点经纬高二进制精度");
  check(src[98]==0xd3 && src[99]==0x91 && src[100]==1 && src[101]==90 && !(src[111]&1),"首次无定位扩展不得有 fresh");

  // ---------- 逐字段回读 ----------
  struct { int idx; float expect; const char *name; } cases[] = {
      {2, 12.345f, "时间戳 = millis()/1000（12345 ms → 12.345 s）"},
      {3, 12.5f, "p_n = relative_north"},
      {4, -3.25f, "p_e = relative_east"},
      {5, 7.75f, "p_u = -relative_down"},
      {6, 1.25f, "v_n = INS_GNSS velocity_north"},
      {7, -1.5f, "v_e = INS_GNSS velocity_east"},
      {8, 0.5f, "v_u = -velocity_down"},
      {9, 0.25f, "roll = AHRS_Packet.Roll"},
      {10, -0.5f, "pitch = AHRS_Packet.Pitch"},
      {11, 1.5f, "heading = AHRS_Packet.Heading"},
      {12, 0.01f, "gx = IMU gyroscope_x"},
      {13, -0.02f, "gy = IMU gyroscope_y"},
      {14, 0.03f, "gz = IMU gyroscope_z"},
      {15, 0.11f, "acc_u"},
      {16, 0.22f, "acc_e"},
      {17, 0.33f, "acc_n"},
  };
  for (const auto &c : cases)
  {
    const float got = fieldAt(src, c.idx);
    const bool ok = std::fabs(got - c.expect) < 1e-6f;
    std::printf("  [%2d] %-28s 期望 %10.4f  实测 %10.4f  %s\n", c.idx, c.name,
                static_cast<double>(c.expect), static_cast<double>(got), ok ? "OK" : "MISMATCH");
    check(ok, c.name);
  }

  std::printf("\n%s（失败 %d 项）\n", g_fail == 0 ? "=== 全部通过 ===" : "=== 存在失败 ===",
              g_fail);
  return g_fail == 0 ? 0 : 1;
}