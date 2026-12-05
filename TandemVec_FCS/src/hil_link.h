/**
 * @file    hil_link.h
 * @brief   硬件在环（HIL）链路：Serial8 上行注入 IMU、下行回执行器与状态。
 * @module  固件/调试/hil-link
 *
 * @details 为什么不用 DETA100 协议：那份协议的 CRC16 表在源文件里只填了 128 项
 *          （C 语言其余自动补 0，不是标准 CCITT），且 IMU timestamp、Geodetic vAcc、
 *          Status filterStatus 三处字段与 CRC16 存储区重叠。复用它等于把对方的缺陷
 *          继承进台架。本链路自带标准 CRC16 全表，帧头 0xAA 0x55 与 DBG 的 ASCII
 *          文本可区分，上下行对称。
 *
 * @frame   机体系 FRD（上行 IMU 的角速度与加速度）；NED（上行 GNSS 的速度）；
 *          下行执行器为指令量、姿态为欧拉角。帧结构本身与坐标系无关。
 *          下行 AA 55 81 LEN <payload> CRC16(大端)
 *          上行 payload: 6 x float32 小端 = gyro_x,y,z(rad/s) + accel_x,y,z(m/s^2)
 *          下行 payload: 10 x float32 小端 =
 *              上摆角deg / 下摆角deg / 前电机% / 尾电机% / 差速 /
 *              roll(rad) / pitch(rad) / yaw(rad) / 高度m / 差速原始
 * @units   角速度 rad/s、加速度 m/s^2（含重力，机体系 FRD）
 * @note    只在 g_hil_mode 为真时由 Serial8 解析；Serial4 完全不受影响。
 * @ref     TandemVec_FCS/AGENTS.md §安全关键修改规则
 * @version 1.0
 * @date    2025-12-05
 */

#pragma once

#include <stdint.h>
#include <string.h>

namespace hil_link
{

constexpr uint8_t kHead0 = 0xAA;
constexpr uint8_t kHead1 = 0x55;
constexpr uint8_t kTypeUpImu = 0x01;
constexpr uint8_t kTypeUpRc = 0x02;
constexpr uint8_t kTypeUpGnss = 0x03;
constexpr uint8_t kTypeUpCrsf = 0x04;  ///< CRSF 原始字节透传（长度可变）
constexpr uint8_t kTypeUpBaro = 0x05;  ///< 气压高度（float，相对起飞点向上为正）
constexpr uint8_t kTypeDownStatus = 0x81;
constexpr uint8_t kTypeDownDiag = 0x82;   ///< 垂直环诊断（10 x float32）
constexpr uint8_t kTypeDownRc = 0x83;     ///< 遥控注入诊断（10 x float32）
constexpr uint8_t kUpImuLen = 24;    // 6 x float32
constexpr uint8_t kUpRcLen = 32;     // 16 x uint16（PWM 微秒）
constexpr uint8_t kUpGnssLen = 46;   // 见 buildGnss 的字段表
constexpr uint8_t kDownLen = 40;
constexpr uint8_t kDiagLen = 40;     // 10 x float32
constexpr uint8_t kMaxPayload = 64;

// 遥控注入超时（ms）：超过这么久没有新的 RC 帧就把链路判为断开。
// 与真实遥控链路的超时语义一致；上位机崩溃/拔线时靠它把 isLinkUp 拉回 false，
// 否则飞控会停在解锁状态等一个永远不会来的指令。
constexpr uint32_t kRcTimeoutMs = 500;

/**
 * @brief 遥控注入超时判定（纯函数，供宿主单测与固件共用）
 * @param now_ms  当前 millis()
 * @param last_ms 最后一次收到 RC 帧的 millis()；0 表示还没收到过，不判超时
 * @return true = 已超时，应把 isLinkUp 判为断开
 * @note  用无符号差值，millis() 49.7 天回绕时仍然正确。
 */
inline bool rcTimedOut(uint32_t now_ms, uint32_t last_ms)
{
  return last_ms != 0U && (uint32_t)(now_ms - last_ms) > kRcTimeoutMs;
}

// 标准 CRC16-CCITT（多项式 0x1021，初值 0），与上位机同一实现。
inline uint16_t crc16(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0;
  for (uint16_t i = 0; i < len; ++i)
  {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (uint8_t b = 0; b < 8; ++b)
    {
      crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                            : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

inline float readF32(const uint8_t *p)
{
  float v;
  memcpy(&v, p, 4);  // 小端（Cortex-M7 LE）
  return v;
}

/// 上行 IMU 解析结果
struct ImuFrame
{
  float gyro[3];   ///< rad/s，机体系
  float accel[3];  ///< m/s^2，机体系（含重力）
  bool valid;
};

/// 上行遥控解析结果（16 通道 PWM 微秒，与 raw_rc_values 同口径）
struct RcFrame
{
  uint16_t ch[16];
  bool valid;
};

/// 上行 GNSS 解析结果：字段与 bfs::UbxEpoch 的消费面一一对应。
/// 只带导航实际用到的部分（经纬高/速度/精度/fix），不复制 UBX 全部诊断字段。
struct GnssFrame
{
  double lat_rad = 0.0;
  double lon_rad = 0.0;
  float alt_wgs84_m = 0.0f;
  float vn = 0.0f, ve = 0.0f, vd = 0.0f;
  float horz_acc_m = 0.0f, vert_acc_m = 0.0f, spd_acc_mps = 0.0f;
  int8_t fix = 3;      // 3 = 3D fix
  int8_t num_sv = 12;
  bool valid = false;
};

/// CRSF 原始字节（HIL 上行 0x04）：不解析，只搬运。
/// 固件把它喂给 crsf.injectBytes()，让 HIL 走与实飞完全相同的 CRSF 解析链。
struct CrsfFrame
{
  uint8_t bytes[kMaxPayload] = {0};
  uint8_t len = 0;
  bool valid = false;
};

/// 气压注入（HIL 上行 0x05）：单个 float，语义同 baro_altitude
struct BaroFrame
{
  float alt_up_m = 0.0f;
  bool valid = false;
};

/// 一次 poll 的汇总：五条上行可能在同一批字节里先后到达
struct UpFrame
{
  ImuFrame imu;
  RcFrame rc;
  GnssFrame gnss;
  CrsfFrame crsf;
  BaroFrame baro;
};

/// 上行 GNSS 载荷布局（小端）：
///   [0..7]   lat_rad   double
///   [8..15]  lon_rad   double
///   [16..19] alt_wgs84_m float
///   [20..31] vn/ve/vd  float×3
///   [32..43] horz/vert/spd_acc float×3
///   [44]     fix   int8
///   [45]     num_sv int8
constexpr uint8_t kGnssOffLat = 0;
constexpr uint8_t kGnssOffLon = 8;
constexpr uint8_t kGnssOffAlt = 16;
constexpr uint8_t kGnssOffVel = 20;
constexpr uint8_t kGnssOffAcc = 32;
constexpr uint8_t kGnssOffFix = 44;
constexpr uint8_t kGnssOffSv = 45;

inline double readF64(const uint8_t *p)
{
  double v;
  memcpy(&v, p, 8);
  return v;
}

// 解析状态机（static：单实例，只被 HIL 轮询调用）
enum ParseState : uint8_t
{
  WAIT_H0,
  WAIT_H1,
  WAIT_TYPE,
  WAIT_LEN,
  WAIT_PAYLOAD,
  WAIT_CRC_HI,
  WAIT_CRC_LO
};

inline UpFrame poll(class Uart &serial)
{
  static ParseState st = WAIT_H0;
  static uint8_t type = 0;
  static uint8_t need = 0;
  static uint8_t got = 0;
  static uint8_t buf[kMaxPayload];
  static uint8_t crc_hi = 0;
  static uint32_t drop = 0;

  UpFrame out{};
  out.imu.valid = false;
  out.rc.valid = false;
  out.gnss.valid = false;
  out.crsf.valid = false;
  out.baro.valid = false;

  while (serial.available() > 0)
  {
    const uint8_t b = static_cast<uint8_t>(serial.read());
    switch (st)
    {
    case WAIT_H0:
      if (b == kHead0) st = WAIT_H1;
      break;
    case WAIT_H1:
      st = (b == kHead1) ? WAIT_TYPE : (b == kHead0 ? WAIT_H1 : WAIT_H0);
      break;
    case WAIT_TYPE:
      type = b;
      st = WAIT_LEN;
      break;
    case WAIT_LEN:
      need = b;
      got = 0;
      if (need == 0U || need > kMaxPayload)
      {
        st = WAIT_H0;
        ++drop;
      }
      else
      {
        st = WAIT_PAYLOAD;
      }
      break;
    case WAIT_PAYLOAD:
      buf[got++] = b;
      if (got >= need) st = WAIT_CRC_HI;
      break;
    case WAIT_CRC_HI:
      crc_hi = b;
      st = WAIT_CRC_LO;
      break;
    case WAIT_CRC_LO:
    {
      // 校验范围 = 类型 + 长度 + 载荷（与上位机一致，不含两个帧头字节）
      uint8_t frame[kMaxPayload + 2];
      frame[0] = type;
      frame[1] = need;
      memcpy(&frame[2], buf, need);
      const uint16_t calc = crc16(frame, static_cast<uint16_t>(need + 2));
      const uint16_t recv = static_cast<uint16_t>((crc_hi << 8) | b);
      if (calc == recv && type == kTypeUpImu && need == kUpImuLen)
      {
        for (int i = 0; i < 3; ++i)
        {
          out.imu.gyro[i] = readF32(&buf[i * 4]);
          out.imu.accel[i] = readF32(&buf[12 + i * 4]);
        }
        out.imu.valid = true;
      }
      else if (calc == recv && type == kTypeUpRc && need == kUpRcLen)
      {
        // 16 通道小端 u16
        for (int i = 0; i < 16; ++i)
        {
          out.rc.ch[i] = static_cast<uint16_t>(buf[i * 2] | (buf[i * 2 + 1] << 8));
        }
        out.rc.valid = true;
      }
      else if (calc == recv && type == kTypeUpGnss && need == kUpGnssLen)
      {
        out.gnss.lat_rad = readF64(&buf[kGnssOffLat]);
        out.gnss.lon_rad = readF64(&buf[kGnssOffLon]);
        out.gnss.alt_wgs84_m = readF32(&buf[kGnssOffAlt]);
        out.gnss.vn = readF32(&buf[kGnssOffVel]);
        out.gnss.ve = readF32(&buf[kGnssOffVel + 4]);
        out.gnss.vd = readF32(&buf[kGnssOffVel + 8]);
        out.gnss.horz_acc_m = readF32(&buf[kGnssOffAcc]);
        out.gnss.vert_acc_m = readF32(&buf[kGnssOffAcc + 4]);
        out.gnss.spd_acc_mps = readF32(&buf[kGnssOffAcc + 8]);
        out.gnss.fix = static_cast<int8_t>(buf[kGnssOffFix]);
        out.gnss.num_sv = static_cast<int8_t>(buf[kGnssOffSv]);
        out.gnss.valid = true;
      }
      else if (calc == recv && type == kTypeUpCrsf && need > 0 && need <= kMaxPayload)
      {
        // 长度可变：CRSF 帧长由自身 LEN 决定（典型通道帧 26B），这里只做上限保护
        memcpy(out.crsf.bytes, &buf[0], need);
        out.crsf.len = need;
        out.crsf.valid = true;
      }
      else if (calc == recv && type == kTypeUpBaro && need == 4)
      {
        out.baro.alt_up_m = readF32(&buf[0]);
        out.baro.valid = true;
      }
      else
      {
        ++drop;
      }
      st = WAIT_H0;
      break;
    }
    default:
      st = WAIT_H0;
      break;
    }
  }
  return out;
}

/// 组装下行状态帧（返回整帧长度）
/// 组装下行遥控诊断帧（0x83）
inline uint16_t buildDiag2(uint8_t *out, const float values[10])
{
  out[0] = kHead0;
  out[1] = kHead1;
  out[2] = kTypeDownRc;
  out[3] = kDiagLen;
  memcpy(&out[4], values, kDiagLen);
  uint8_t body[kDiagLen + 2];
  body[0] = out[2];
  body[1] = out[3];
  memcpy(&body[2], &out[4], kDiagLen);
  const uint16_t c = crc16(body, kDiagLen + 2);
  out[4 + kDiagLen] = static_cast<uint8_t>(c >> 8);
  out[5 + kDiagLen] = static_cast<uint8_t>(c & 0xFF);
  return 6 + kDiagLen;
}

/// 组装下行诊断帧：与状态帧同构，只换类型码
inline uint16_t buildDiag(uint8_t *out, const float values[10])
{
  out[0] = kHead0;
  out[1] = kHead1;
  out[2] = kTypeDownDiag;
  out[3] = kDiagLen;
  memcpy(&out[4], values, kDiagLen);
  uint8_t body[kDiagLen + 2];
  body[0] = out[2];
  body[1] = out[3];
  memcpy(&body[2], &out[4], kDiagLen);
  const uint16_t c = crc16(body, kDiagLen + 2);
  out[4 + kDiagLen] = static_cast<uint8_t>(c >> 8);
  out[5 + kDiagLen] = static_cast<uint8_t>(c & 0xFF);
  return 6 + kDiagLen;
}

inline uint16_t buildStatus(uint8_t *out, const float values[10])
{
  out[0] = kHead0;
  out[1] = kHead1;
  out[2] = kTypeDownStatus;
  out[3] = kDownLen;
  memcpy(&out[4], values, kDownLen);
  uint8_t frame[kMaxPayload + 2];
  frame[0] = kTypeDownStatus;
  frame[1] = kDownLen;
  memcpy(&frame[2], values, kDownLen);
  const uint16_t c = crc16(frame, kDownLen + 2);
  out[4 + kDownLen] = static_cast<uint8_t>(c >> 8);
  out[5 + kDownLen] = static_cast<uint8_t>(c & 0xFF);
  return static_cast<uint16_t>(6 + kDownLen);
}

}  // namespace hil_link
