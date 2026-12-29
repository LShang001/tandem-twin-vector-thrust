/**
 * @file MissionArchive.h
 * @module 固件/航点交换
 * @brief ANO GPS 航点的易失计划库，传输永不触发执行。
 * @details 地面写入，与 MAVLink 的独立任务库分别管理。ANO 按 0x61 逐项写，0 表示 HOME。
 * @frame WGS84 经纬度，NED 的 D 取反为相对 HOME 高度
 * @units 1e-7 度、cm、cm/s、秒
 * @ref PROTOCOL-001
 */
#pragma once
#include "MissionWire.h"
#include <cstring>
namespace mission {
constexpr uint8_t kLimit=128;
struct GeoPoint {
  int32_t lat,lon,cm;
  uint16_t speed,yaw;
  uint8_t action[5];
  bool sane() const {
    return lat>=-900000000 && lat<=900000000 && lon>=-1800000000 && lon<=1800000000 &&
           cm>=-100000 && cm<=100000 && (yaw<360 || yaw==400);
  }
  void pack(uint8_t *p,uint8_t i) const {
    p[0]=i; put32(p+1,lon); put32(p+5,lat); put32(p+9,cm);
    put16(p+13,speed); put16(p+15,yaw); std::memcpy(p+17,action,5);
  }
  static GeoPoint decode(const uint8_t *p) {
    GeoPoint g{int32_t(read32(p+5)),int32_t(read32(p+1)),int32_t(read32(p+9)),
               read16(p+13),read16(p+15),{}};
    std::memcpy(g.action,p+17,5);return g;
  }
};
struct Archive {
  GeoPoint points[kLimit+1]{};
  uint8_t count=0;
  bool write(const uint8_t *p) {
    const unsigned i=p[0];
    if (i>kLimit || i>count) return false;
    const GeoPoint g=GeoPoint::decode(p);
    if (!g.sane()) return false;
    points[i]=g;
    if (i==0 || i==count) count=uint8_t(i+1);
    return true;
  }
};
inline Archive &archive(){static Archive a;return a;}
} // namespace mission
