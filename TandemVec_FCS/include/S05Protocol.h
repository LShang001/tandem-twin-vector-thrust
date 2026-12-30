/**
 * @file S05Protocol.h
 * @module 飞控/共轴机载制导/串口协议
 * @brief S05 的两种遥测和两种上行帧。逐字节定义，无动态分配，无硬件依赖。
 * @details 状态帧的原点经度在前，扩展帧的观测纬度在前。只有扩展帧有 CRC。
 * @frame 位置速度 NEU，控制加速度 UEN，天线相对 IMU 的 FRD 杆臂
 * @units m、m/s、m/s²、deg、rad、rad/s、ms、µs
 * @ref TandemVec_FCS/docs/S05-机载制导协议.md、MOD-002 §0
 */
#pragma once
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

namespace s05 {
static_assert(sizeof(float)==4 && sizeof(double)==8 && std::numeric_limits<float>::is_iec559 &&
              std::numeric_limits<double>::is_iec559,"S05 needs IEEE-754 binary32 / binary64");
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "S05 transport requires a little-endian target"
#endif
constexpr uint8_t kProtocol=2, kCommand=0xaa, kObservation=0xab, kEnd=0x55;
constexpr size_t kStateBytes=98, kNavBytes=96, kInputBytes=14;
constexpr uint32_t kWeekMs=604800000u, kFreshUs=100000u, kKeepaliveMs=250u;
constexpr float kMaxAcceleration=10.f;
// 此安装的相位中心在 IMU 前方 1 cm、上方 33 cm。传给 EKF 的值和线上的值共用这一处。
constexpr float kLeverX=0.01f, kLeverY=0.f, kLeverZ=-0.33f;
enum Flag : uint8_t { Fresh=1, Armed=2, Active=4, Lever=8, Request=16 };
struct Accel { float up=0, east=0, north=0; };
struct State {
  bool automatic=false, fire=false;
  uint32_t ms=0;
  float north=0, east=0, up=0, vn=0, ve=0, vu=0;
  float roll=0, pitch=0, yaw=0, wx=0, wy=0, wz=0;
  Accel acc{};
  double originLon=0, originLat=0, originAlt=0;
  float armX=kLeverX, armY=kLeverY, armZ=kLeverZ;
};
struct Epoch {
  uint32_t tow=0, receiveUs=0;
  uint8_t fix=0;
  double lat=0, lon=0;
  float alt=0, ve=0, vn=0, vu=0, ha=0, va=0, sa=0;
};
using StateFrame=std::array<uint8_t,kStateBytes>;
using NavFrame=std::array<uint8_t,kNavBytes>;

/// CRC-16/CCITT-FALSE 覆盖扩展帧前 94 字节。与 HIL 的初值和线序均不同。
inline uint16_t crc16(const uint8_t *p,size_t size) {
  uint16_t crc=0xffff;
  while (size--) {
    crc^=uint16_t(*p++)<<8;
    for (int bit=0;bit<8;++bit) crc=uint16_t((crc&0x8000u) ? (crc<<1)^0x1021u : crc<<1);
  }
  return crc;
}

inline bool finite(const Accel &a) {
  return std::isfinite(a.up) && std::isfinite(a.east) && std::isfinite(a.north);
}
inline bool sane(const Epoch &e) {
  return e.tow<kWeekMs && e.fix<=6 && std::abs(e.lat)<=90 && std::abs(e.lon)<=180 &&
      std::isfinite(e.alt) && std::isfinite(e.vn) && std::isfinite(e.ve) && std::isfinite(e.vu) &&
      std::isfinite(e.ha) && std::isfinite(e.va) && std::isfinite(e.sa) && e.ha>=0 && e.va>=0 && e.sa>=0;
}

/// 按 <18f3d 写入，保留经纬度的双精度。无效状态整帧抑制，禁止拼出伪造的零位置。
inline bool encodeState(const State &s,StateFrame &out) {
  constexpr size_t fields=1, origin=73, end=97;
  const float words[]={s.automatic?1.f:0.f,s.fire?1.f:0.f,float(s.ms)/1000.f,
      s.north,s.east,s.up,s.vn,s.ve,s.vu,s.roll,s.pitch,s.yaw,s.wx,s.wy,s.wz,
      s.acc.up,s.acc.east,s.acc.north};
  const double lla[]={s.originLon,s.originLat,s.originAlt};
  static_assert(fields+sizeof(words)==origin && origin+sizeof(lla)==end && end+1==kStateBytes,"S05 state offsets");
  for (float value:words) if (!std::isfinite(value)) return false;
  if (!(std::abs(s.originLat)<=90 && std::abs(s.originLon)<=180 && std::isfinite(s.originAlt))) return false;
  out[0]=kCommand;
  std::memcpy(out.data()+fields,words,sizeof(words));
  std::memcpy(out.data()+origin,lla,sizeof(lla));
  out[end]=kEnd;
  return true;
}

/// 仅与已经过有效性检查的状态同拍调用。扩展帧位置是未扣杆臂的天线原始定位。
inline void encodeNav(const State &s,const Epoch &g,const Accel &echo,uint8_t flags,NavFrame &out) {
  constexpr size_t tick=4,tow=8,fix=12,bits=13,latitude=14,longitude=22,fields=30,check=94;
  const uint8_t prefix[]={0xd3,0x91,1,90};
  const float words[]={g.alt,g.ve,g.vn,g.vu,g.ha,g.va,g.sa,s.roll,s.pitch,s.yaw,
      s.armX,s.armY,s.armZ,echo.up,echo.east,echo.north};
  static_assert(fields+sizeof(words)==check && check+2==kNavBytes,"S05 nav offsets");
  std::memcpy(out.data(),prefix,sizeof(prefix));
  std::memcpy(out.data()+tick,&s.ms,4);
  std::memcpy(out.data()+tow,&g.tow,4);
  out[fix]=g.fix; out[bits]=flags;
  std::memcpy(out.data()+latitude,&g.lat,8);
  std::memcpy(out.data()+longitude,&g.lon,8);
  std::memcpy(out.data()+fields,words,sizeof(words));
  const uint16_t crc=crc16(out.data(),check);
  std::memcpy(out.data()+check,&crc,2);
}

enum class Result : uint8_t { Pending, Bad, Command, Observation };
/// 14 字节无 CRC。按长度取值，载荷中 0xAA/AB/55 都是普通数据。跨断流不拼接半帧。
struct Parser {
  uint8_t data[kInputBytes]{};
  uint8_t used=0;
  uint32_t last=0;
  void reset() { used=0; }
  Result push(uint8_t b,uint32_t now,Accel &a) {
    if (used && now-last>20u) reset();
    last=now;
    const bool header=b==kCommand || b==kObservation;
    if (!used && !header) return Result::Pending;
    data[used++]=b;
    if (used<kInputBytes) return Result::Pending;
    used=0;
    if (b!=kEnd) {
      if (header) data[used++]=b;
      return Result::Bad;
    }
    Accel sample;
    std::memcpy(&sample.up,data+1,4);
    std::memcpy(&sample.east,data+5,4);
    std::memcpy(&sample.north,data+9,4);
    if (!finite(sample) || std::abs(sample.up)>=kMaxAcceleration ||
        std::abs(sample.east)>=kMaxAcceleration || std::abs(sample.north)>=kMaxAcceleration)
      return Result::Bad;
    a=sample;
    return data[0]==kCommand ? Result::Command : Result::Observation;
  }
};
} // namespace s05
