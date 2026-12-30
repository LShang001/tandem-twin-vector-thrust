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
constexpr uint8_t kRequest=0xF6, kResponse=0xF7, kLegacyReplyBytes=37, kReturnReplyBytes=53, kReplyBytes=55;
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
inline bool unpack(Route &r, const uint8_t *p, unsigned n,bool allowSmooth=false) {
  if (n<2 || p[0]>128) return false;
  const unsigned zones=p[1]&0x3fu;
  const bool guided=(p[1]&0x40u)!=0;
  const bool smooth=(p[1]&0x80u)!=0;
  if (((smooth||guided) && (!allowSmooth || !p[0])) || zones>4 || n!=2u+8u*p[0]+6u*zones) return false;
  r.count=p[0]; r.zones=uint8_t(zones); r.smooth=smooth; r.guided=guided; p+=2;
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
// 大航线以 96 B 为单位分片。仅有完整、同一授权且 CRC 一致的暂存航线才可提交。
// 全部大对象放静态 RAM，通信与 GNC 共用协作调度线程，不在 ISR 访问。
struct Upload {
  uint8_t bytes[2+128*8+4*6];
  uint16_t used=0, length=0, crc=0;
  uint32_t ticket=0, last=0;
  Result ingest(Executive &ctl, uint32_t now, const uint8_t *p, unsigned n) {
    if (n<=22 || n>118) return Malformed;
    const uint16_t total=read16(p+14), off=read16(p+16), sum=read16(p+18);
    const unsigned amount=n-22;
    if (total>sizeof(bytes) || off+amount>total || (off+amount!=total && amount!=96)) return Malformed;
    if (off && (off!=used || length!=total || crc!=sum || ticket!=ctl.ticket || now-last>1500u)) return Stale;
    Result r=ctl.command(now,Piece,read32(p+2),read32(p+6),read32(p+10));
    if (r!=Ok) return r;
    for (unsigned i=0; i<amount; ++i) bytes[off+i]=p[20+i];
    used=uint16_t(off+amount); length=total; crc=sum; ticket=ctl.ticket; last=now;
    return Ok;
  }
};
// 返回实际回执长度，0 表示无效请求。保留 v1/v2 布局和手动地理方向，v3 微调按机身朝向。
inline uint8_t exchange(Executive &ctl, uint32_t now, const uint8_t *p, unsigned n, uint8_t *out) {
  if (n<16 || n>138 || (p[0]<1 || p[0]>3) ||
      p[1]>(p[0]==1 ? Commit : CommitWithReturn) || checksum(p,n-2)!=read16(p+n-2)) return false;
  const Command op=Command(p[1]);
  const uint32_t seq=read32(p+6), key=read32(p+2), stamp=read32(p+10);
  static Route plan{};
  static Upload upload;
  Result result=Malformed;
  if (p[0]==1 && (ctl.returning() || ctl.rtl==AtEnd) && op!=Stop && op!=Query) result=WrongState;
  else if (op==Piece) result=upload.ingest(ctl,now,p,n);
  else if (op==Commit || op==CommitWithReturn) {
    if (n!=18) return false;
    if (upload.ticket!=key || !key || upload.used!=upload.length || !upload.used ||
        now-upload.last>1500u || upload.crc!=read16(p+14) || checksum(upload.bytes,upload.used)!=upload.crc)
      result=Stale;
    else if (unpack(plan,upload.bytes,upload.used,p[0]==3)) {
      result=ctl.command(now,op==Commit ? Start : StartWithReturn,key,seq,stamp,&plan);
      upload.used=0;
    }
  } else if (op==Beat) {
    if (n!=16 && !(p[0]==3 && n==17 && p[14]>=35 && p[14]<=100)) return false;
    result=ctl.command(now,op,key,seq,stamp,nullptr,n==17?p[14]:0);
  } else if (op==VectorJog) {
    if (n!=22) return false;
    const Vec v={int16_t(read16(p+14))*.001f,int16_t(read16(p+16))*.001f,int16_t(read16(p+18))*.001f};
    result=ctl.command(now,op,key,seq,stamp,nullptr,0,v,p[0]==3);
  } else {
    if (op==Start || op==StartWithReturn || op==ReturnNow) {
      if (!unpack(plan,p+14,n-16,p[0]==3) || (op==ReturnNow && plan.count)) return false;
    } else if (n!=(op==Jog ? 17u : 16u)) return false;
    result=ctl.command(now,op,key,seq,stamp,&plan,p[14],{},p[0]==3);
  }
  out[0]=p[0]; out[1]=op; out[2]=result; out[3]=ctl.phase;
  put32(out+4,seq); put32(out+8,now); put32(out+12,ctl.ticket); put32(out+16,ctl.sequence);
  out[20]=ctl.reason; out[21]=ctl.index; out[22]=ctl.count();
  packPosition(out+23,ctl.measured-ctl.origin);
  packPosition(out+29,ctl.target-ctl.origin);
  if (p[0]>=2) {
    out[35]=ctl.homeStatus(); out[36]=ctl.rtl;
    out[37]=ctl.returnStep(); out[38]=ctl.returnCount();
    if (ctl.homeStatus()==Available) packPosition(out+39,ctl.homeOffset());
    else for(unsigned i=39;i<45;i+=2) put16(out+i,0x8000);
    packPosition(out+45,ctl.destination());
  }
  if (p[0]==3) {
    // 航向以百分之一度回报，0xffff 表示未取得航向。只供显示，地面端不进行二次旋转。
    const int angle=ctl.canJogBody() ? int(std::round(ctl.heading*5729.5779513f)) : 0;
    put16(out+51,ctl.canJogBody()?uint16_t((angle+72000)%36000):0xffffu);
  }
  const uint8_t bytes=p[0]==3 ? kReplyBytes : p[0]==2 ? kReturnReplyBytes : kLegacyReplyBytes;
  put16(out+bytes-2,checksum(out,bytes-2));
  return bytes;
}
} // namespace mission
