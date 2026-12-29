/**
 * @file    mission_console.h
 * @module  共轴固件 SIL/交互任务
 * @brief   通过标准输入推进固定的 5 ms 控制拍，按 F6/F7 与真实执行器交互
 * @details 只供 PC 进程。管道首字段是先走的拍数，断续请求按实际间隔补步，超时逻辑仍在固件。
 * @frame  NED 的 D 取反得到   位置北东上，真值相对授权时的物理位置
 * @units   m、ms
 * @ref     PROTOCOL-001 局部任务扩展
 */
#pragma once
#include "MissionWire.h"
#include <cstdio>
#include <cstring>

namespace mission_console {
static bool enabled=false;
inline void step(int k, mission::Vec physical) {
  static int due=0;
  static mission::Vec zero{};
  static char hex[277];
  if (k<4400) return;
  if (k==4400) zero=physical;
  if (!due) {
    char line[320];
    int ticks=0;
    if (!std::fgets(line,sizeof(line),stdin)) std::exit(0);
    if (std::sscanf(line,"%d %276s",&ticks,hex)!=2 || ticks<1 || ticks>200) std::exit(2);
    due=k+ticks-1;
  }
  if (k<due) return;
  due=0;
  uint8_t buf[138], reply[mission::kReplyBytes];
  const unsigned len=unsigned(std::strlen(hex)/2);
  for (unsigned i=0; i<len; ++i) {
    unsigned x;
    if (std::sscanf(hex+2*i,"%2x",&x)!=1) std::exit(2);
    buf[i]=uint8_t(x);
  }
  const auto bytes=mission::exchange(mission::controller(),millis(),buf,len,reply);
  if (!bytes) std::exit(2);
  const auto delta=physical-zero;
  std::printf("MS ");
  for (unsigned i=0;i<bytes;++i) std::printf("%02x",unsigned(reply[i]));
  std::printf(" %.5f %.5f %.5f",delta.n,delta.e,delta.u);
  // 初始地面真值为 (0,0,0)，另报绝对位移，不能用授权时清零的 delta 证明回到起飞点。
  if (buf[0]==2) std::printf(" %.5f %.5f %.5f",physical.n,physical.e,physical.u);
  std::printf("\n");
  std::fflush(stdout);
}
} // namespace mission_console
