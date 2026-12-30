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
 * @note    只在 g_hil_mode 为真时由 Serial8 解析；串口归属由主程序管理。
 *          HIL 模式下 Serial8 是二进制口，额外接受 ASCII 文本 "hil off" 退出
 *          （见 poll 的 WAIT_H0 分支）：没有这条通道，上位机断开后固件会一直
 *          停在 HIL 模式，只能断电复位才能重新接上。
 * @ref     TandemVec_FCS/AGENTS.md §安全关键修改规则
 * @version 1.1
 * @date    2025-12-05
 */

#pragma once

#include <stdint.h>
#include <cmath>
#include <string.h>
#include "../include/RunMode.h"
#include "../include/PilotHil.h"

namespace hil_link
{

constexpr uint8_t kHead0 = 0xAA;
constexpr uint8_t kHead1 = 0x55;
constexpr uint8_t kTypeUpImu = 0x01;
constexpr uint8_t kTypeUpRc = 0x02;
constexpr uint8_t kTypeUpGnss = 0x03;
constexpr uint8_t kTypeUpCrsf = 0x04;  ///< CRSF 原始字节透传（长度可变）
constexpr uint8_t kTypeUpBaro = 0x05;  ///< 气压高度（float，相对起飞点向上为正）
constexpr uint8_t kTypeUpMag=0x06; // 机体系已标定磁场，三轴 µT
// 自动 HIL 的小型测试任务复用 v3 F6/F7。最多 5 点，无分片、无手动或实机通路。
constexpr uint8_t kTypeUpMission=0x07, kTypeMissionAck=0x87;
constexpr uint8_t kTypeDownMission=0x84;
constexpr uint8_t kTypeMonitor=0x86;
constexpr uint8_t kMonitorLength=248;
inline bool &monitoring() { static bool enabled=false;return enabled; }
// 隔离注入磁场，不写入物理传感器的标定参数或最近一次样本。
struct BenchMag {
  float field[3]{};
  uint32_t seq=0, stamp=0;
};
inline BenchMag &benchMag() { static BenchMag mag; return mag; }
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
// 其余各路注入的新鲜度门限。都比真实传感器周期宽一个数量级，只拦「停发」，
// 不误伤调度抖动；0 表示还没收到过，不判超时（与 rcTimedOut 同语义）。
constexpr uint32_t kImuTimeoutMs = 100;   ///< 真实 IMU 1600Hz，100ms 无帧即失效
constexpr uint32_t kGnssTimeoutMs = 500;  ///< GNSS 10Hz
constexpr uint32_t kBaroTimeoutMs = 500;  ///< DPS310 约 71Hz

/**
 * @brief 数据新鲜度判定（纯函数，供宿主单测与固件共用）
 * @param now_ms     当前 millis()
 * @param last_ms    最后一次收到该路数据的 millis()；0 表示还没收到过，不判超时
 * @param timeout_ms 允许的最大间隔
 * @return true = 已超时，该路数据应判为失效
 * @note  用无符号差值，millis() 49.7 天回绕时仍然正确。
 */
inline bool stale(uint32_t now_ms, uint32_t last_ms, uint32_t timeout_ms)
{
  return last_ms != 0U && (uint32_t)(now_ms - last_ms) > timeout_ms;
}

/**
 * @brief 遥控注入超时判定（stale 的专用包装，保留原有调用点语义）
 */
inline bool rcTimedOut(uint32_t now_ms, uint32_t last_ms)
{
  return stale(now_ms, last_ms, kRcTimeoutMs);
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
  ImuFrame imu; ///< 最新帧供控制使用，同一轮询中的所有有效帧都纳入导航均值
  float gyro_sum[3], accel_sum[3];
  uint16_t imu_count;
  RcFrame rc;
  GnssFrame gnss;
  CrsfFrame crsf;
  BaroFrame baro;
  float mag[3];
  bool mag_valid;
#ifdef BFS_UNIFIED_RUN_MODE
  uint8_t route[kMaxPayload], routeLength;
#endif
  /// 收到 ASCII 文本 "hil off" 时为真：HIL 模式下 Serial8 是二进制口，
  /// 没有这条通道就只能接线到 Serial6 才能退出，否则要拔电复位。
  bool exit_requested;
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

// 解析状态机（单实例，只被 HIL 轮询调用）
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

/**
 * @brief 解析器内部状态
 * @note  提到 namespace 级（而不是 poll 内 static）是为了让 resetParser()
 *        能清干净。半帧残留跨越一次 hil off/on 会把首帧拼错。
 */
struct ParserState
{
  ParseState st;
  uint8_t type;
  uint8_t need;
  uint8_t got;
  uint8_t buf[kMaxPayload];
  uint8_t crc_hi;
  uint32_t drop;
  uint8_t line[16];   ///< ASCII 文本逃生缓冲（识别 "hil off"）
  uint8_t line_len;
};

inline ParserState &parserState()
{
  static ParserState s = {WAIT_H0, 0, 0, 0, {0}, 0, 0, {0}, 0};
  return s;
}

/// 复位解析器：进入 HIL 前调用，丢掉上一次会话残留的半帧与行缓冲。
inline void resetParser()
{
  ParserState &s = parserState();
  s.st = WAIT_H0;
  s.type = 0;
  s.need = 0;
  s.got = 0;
  s.crc_hi = 0;
  s.drop = 0;
  s.line_len = 0;
}

/// 协议轮询：从串口取字节并累积成帧。
/// @tparam SerialT 串口类型。必须是模板参数而不能写死 `Uart`：固件里 `Uart` 是
///         STM32 core 的真 class，而 SIL 桩（test_host/fw_sil/stub/Arduino.h）里
///         是 `using Uart = HardwareSerial` 的 typedef，`class Uart &` 在那边是
///         语法错误。用模板两边都能推导，不需要 include 任何 Arduino 头。
template <typename SerialT>
inline UpFrame poll(SerialT &serial)
{
  ParserState &s = parserState();

  UpFrame out{};
  out.imu.valid = false;
  out.rc.valid = false;
  out.gnss.valid = false;
  out.crsf.valid = false;
  out.baro.valid = false;
  out.exit_requested = false;

  while (serial.available() > 0)
  {
    const uint8_t b = static_cast<uint8_t>(serial.read());
    switch (s.st)
    {
    case WAIT_H0:
      if (b == kHead0)
      {
        s.st = WAIT_H1;
        s.line_len = 0;  // 二进制帧开始，丢弃可能残留的文本前缀
      }
      else if (b == '\n' || b == '\r')
      {
        // 文本逃生：上位机发 "hil off\n" 即可退出 HIL，不必另接 Serial6。
        // 为什么需要：HIL 模式下 Serial8 只解二进制帧，文本命令无人受理，
        // 上位机 close() 写的 hil off 会被当垃圾丢掉，固件永远停在 HIL 模式。
        if (s.line_len == 7 && memcmp(s.line, "hil off", 7) == 0)
        {
          out.exit_requested = true;
        }
        s.line_len = 0;
      }
      else if (b >= 0x20 && b < 0x7F)
      {
        if (s.line_len < sizeof(s.line) - 1)
        {
          s.line[s.line_len++] = b;
        }
      }
      else
      {
        s.line_len = 0;  // 非 ASCII 控制字节：行缓冲作废
      }
      break;
    case WAIT_H1:
      s.st = (b == kHead1) ? WAIT_TYPE : (b == kHead0 ? WAIT_H1 : WAIT_H0);
      break;
    case WAIT_TYPE:
      s.type = b;
      s.st = WAIT_LEN;
      break;
    case WAIT_LEN:
      s.need = b;
      s.got = 0;
      if (s.need == 0U || s.need > kMaxPayload)
      {
        s.st = WAIT_H0;
        ++s.drop;
      }
      else
      {
        s.st = WAIT_PAYLOAD;
      }
      break;
    case WAIT_PAYLOAD:
      s.buf[s.got++] = b;
      if (s.got >= s.need) s.st = WAIT_CRC_HI;
      break;
    case WAIT_CRC_HI:
      s.crc_hi = b;
      s.st = WAIT_CRC_LO;
      break;
    case WAIT_CRC_LO:
    {
      // 校验范围 = 类型 + 长度 + 载荷（与上位机一致，不含两个帧头字节）
      uint8_t frame[kMaxPayload + 2];
      frame[0] = s.type;
      frame[1] = s.need;
      memcpy(&frame[2], s.buf, s.need);
      const uint16_t calc = crc16(frame, static_cast<uint16_t>(s.need + 2));
      const uint16_t recv = static_cast<uint16_t>((s.crc_hi << 8) | b);
      if (calc == recv && s.type == kTypeUpImu && s.need == kUpImuLen)
      {
        ImuFrame value{};
        bool ok = true;
        for (int i = 0; i < 3; ++i)
        {
          value.gyro[i] = readF32(&s.buf[i * 4]);
          value.accel[i] = readF32(&s.buf[12 + i * 4]);
          ok = ok && std::isfinite(value.gyro[i]) && std::isfinite(value.accel[i]);
        }
        if (ok && out.imu_count < 65535u)
        {
          value.valid = true;
          out.imu = value;
          ++out.imu_count;
          for (int i = 0; i < 3; ++i)
          {
            out.gyro_sum[i] += value.gyro[i];
            out.accel_sum[i] += value.accel[i];
          }
        }
        else ++s.drop;
      }
      else if (!run_mode::pilot() && calc == recv && s.type == kTypeUpRc && s.need == kUpRcLen)
      {
        // 16 通道小端 u16
        for (int i = 0; i < 16; ++i)
        {
          out.rc.ch[i] = static_cast<uint16_t>(s.buf[i * 2] | (s.buf[i * 2 + 1] << 8));
        }
        out.rc.valid = true;
      }
      else if (calc == recv && s.type == kTypeUpGnss && s.need == kUpGnssLen)
      {
        out.gnss.lat_rad = readF64(&s.buf[kGnssOffLat]);
        out.gnss.lon_rad = readF64(&s.buf[kGnssOffLon]);
        out.gnss.alt_wgs84_m = readF32(&s.buf[kGnssOffAlt]);
        out.gnss.vn = readF32(&s.buf[kGnssOffVel]);
        out.gnss.ve = readF32(&s.buf[kGnssOffVel + 4]);
        out.gnss.vd = readF32(&s.buf[kGnssOffVel + 8]);
        out.gnss.horz_acc_m = readF32(&s.buf[kGnssOffAcc]);
        out.gnss.vert_acc_m = readF32(&s.buf[kGnssOffAcc + 4]);
        out.gnss.spd_acc_mps = readF32(&s.buf[kGnssOffAcc + 8]);
        out.gnss.fix = static_cast<int8_t>(s.buf[kGnssOffFix]);
        out.gnss.num_sv = static_cast<int8_t>(s.buf[kGnssOffSv]);
        const auto &g=out.gnss;
        out.gnss.valid=std::isfinite(g.lat_rad) && std::isfinite(g.lon_rad) &&
          std::isfinite(g.alt_wgs84_m) && std::isfinite(g.vn) && std::isfinite(g.ve) && std::isfinite(g.vd) &&
          std::isfinite(g.horz_acc_m) && std::isfinite(g.vert_acc_m) && std::isfinite(g.spd_acc_mps);
        if (!out.gnss.valid) ++s.drop;
      }
      else if (!run_mode::pilot() && calc == recv && s.type == kTypeUpCrsf && s.need > 0 && s.need <= kMaxPayload)
      {
        // 长度可变：CRSF 帧长由自身 LEN 决定（典型通道帧 26B），这里只做上限保护
        memcpy(out.crsf.bytes, &s.buf[0], s.need);
        out.crsf.len = s.need;
        out.crsf.valid = true;
      }
#ifdef BFS_UNIFIED_RUN_MODE
      else if (run_mode::automatic() && !run_mode::outputs() && monitoring() && calc==recv &&
               s.type==kTypeUpMission && s.need>=16 && s.buf[0]==3 && s.buf[1]<=5 && !out.routeLength) {
        memcpy(out.route,s.buf,s.need);
        out.routeLength=s.need;
      }
#endif
      else if (run_mode::bench() && calc==recv && s.type==kTypeUpMag && s.need==12) {
        out.mag_valid=true;
        for (int i=0;i<3;++i) {
          out.mag[i]=readF32(s.buf+i*4);
          out.mag_valid=out.mag_valid && std::isfinite(out.mag[i]);
        }
        if (!out.mag_valid) ++s.drop;
      }
      else if (calc == recv && s.type == kTypeUpBaro && s.need == 4)
      {
        out.baro.alt_up_m = readF32(&s.buf[0]);
        out.baro.valid = std::isfinite(out.baro.alt_up_m);
        if (!out.baro.valid) ++s.drop;
      }
      else
      {
        ++s.drop;
      }
      s.st = WAIT_H0;
      break;
    }
    default:
      s.st = WAIT_H0;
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
