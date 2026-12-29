/**
 * @file    MissionWire.h
 * @module  固件/局部任务协议
 * @brief   UART6 AnoCom F6 原子任务和 F7 状态回执，小端，附加 CRC16
 * @details 单帧上限 138 B，逐字段解码，禁止未对齐结构体强转。时间戳取板端最近回执。
 * @frame  NED 的 D 取反得到   北、东、上，位置均相对授权点
 * @units   cm、cm/s、0.1 s、ms
 * @ref     PROTOCOL-001 局部任务扩展
 */
#pragma once
#include "FlightMission.h"
namespace mission {
constexpr uint8_t kRequest=0xF6, kResponse=0xF7, kReplyBytes=37;
inline uint16_t read16(const uint8_t *p) { return uint16_t(p[0]) | uint16_t(p[1]<<8); }
inline uint32_t read32(const uint8_t *p) { return read16(p) | (uint32_t(read16(p+2))<<16); }
inline void put16(uint8_t *p, uint16_t v) { p[0]=uint8_t(v); p[1]=uint8_t(v>>8); }
inline void put32(uint8_t *p, uint32_t v) { put16(p,uint16_t(v)); put16(p+2,uint16_t(v>>16)); }
inline uint16_t checksum(const uint8_t *data, unsigned n) {
  // CRC-16/CCITT-FALSE，与 LinkHub binascii.crc_hqx(data, 0xffff) 对拍。
  uint16_t crc=0xffff;
  for (unsigned i=0; i<n; ++i) {
    crc ^= uint16_t(data[i]<<8);
    for (unsigned bit=0; bit<8; ++bit) crc=uint16_t((crc<<1)^((crc&0x8000) ? 0x1021 : 0));
  }
  return crc;
}
inline float metres(const uint8_t *p) { return int16_t(read16(p))/100.f; }
inline bool unpack(Route &r, const uint8_t *p, unsigned n) {
  if (n<2 || p[0]>12 || p[1]>4 || n!=2u+8u*p[0]+6u*p[1]) return false;
  r.count=p[0]; r.zones=p[1]; p+=2;
  for (unsigned i=0; i<r.count; ++i,p+=8)
    r.points[i]={{metres(p),metres(p+2),metres(p+4)},p[6]/100.f,uint16_t(100*p[7])};
  for (unsigned i=0; i<r.zones; ++i,p+=6)
    r.avoid[i]={{metres(p),metres(p+2),0},read16(p+4)/100.f};
  return true;
}
inline void packPosition(uint8_t *p, Vec v) {
  const float components[]={v.n,v.e,v.u};
  for (unsigned i=0; i<3; ++i) {
    const float cm=components[i]*100.f;
    put16(p+2*i, (cm>=-32767 && cm<=32767) ? uint16_t(int16_t(std::round(cm))) : 0x8000);
  }
}
inline bool exchange(Executive &ctl, uint32_t now, const uint8_t *p, unsigned n, uint8_t *out) {
  if (n<16 || n>138 || p[0]!=1 || p[1]>Jog || checksum(p,n-2)!=read16(p+n-2)) return false;
  const Command op=Command(p[1]);
  const uint32_t seq=read32(p+6);
  Route plan{};
  if (op==Start ? !unpack(plan,p+14,n-16) : n!=(op==Jog ? 17u : 16u)) return false;
  const Result result=ctl.command(now,op,read32(p+2),seq,read32(p+10),&plan,p[14]);
  out[0]=1; out[1]=op; out[2]=result; out[3]=ctl.phase;
  put32(out+4,seq); put32(out+8,now); put32(out+12,ctl.ticket); put32(out+16,ctl.sequence);
  out[20]=ctl.reason; out[21]=ctl.index; out[22]=ctl.count();
  packPosition(out+23,ctl.measured-ctl.origin);
  packPosition(out+29,ctl.target-ctl.origin);
  put16(out+35,checksum(out,35));
  return true;
}
} // namespace mission
