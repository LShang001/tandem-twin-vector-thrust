/**
 * @file test_flight_mission.cpp
 * @module 宿主测试/局部飞行任务
 * @brief 同一份板端状态机的授权、轨迹限幅、失败交还和协议边界
 * @frame  NED 的 D 取反得到 北东上
 * @units m、m/s、ms
 * @ref PROTOCOL-001
 */
#include "MissionWire.h"
#include <cassert>
#include <cstdio>
#include <limits>
using namespace mission;
struct Bench {
  uint32_t t=0;
  Executive c;
  Observation in={{0,0,10},{},988,true,true,true,true};
  Route line{};
  void tick(unsigned dt=5) { t+=dt; c.update(t,in); }
  void grant() {
    for (int i=0;i<80;++i) tick();
    in.permission=1900; tick();
    assert(c.phase==Ready && c.ticket);
    line.count=2;
    line.points[0]={{3,0,1},.8f,500};
    line.points[1]={{3,-1,0},.6f,0};
  }
  Result send(Command op,uint8_t dir=0) {
    return c.command(t,op,c.ticket,c.sequence+1,t,&line,dir);
  }
};
int main() {
  Bench off;
  off.in.permission=1900;off.tick();assert(!off.c.granted());
  off.in.permission=999;for (int i=0;i<100;++i) off.tick();
  off.in.permission=1900;off.tick();assert(!off.c.granted());
  for (int risk=0;risk<11;++risk) {
    Bench b; b.grant(); assert(b.send(Start)==Ok);
    const auto old=b.c.ticket;
    if (risk==0) b.in.centered=false;
    if (risk==1) b.in.pilot=false;
    if (risk==2) b.in.positionMode=false;
    if (risk==3) b.in.navigation=false;
    if (risk==4) b.in.permission=1500;
    if (risk==5) b.in.vel.u=std::numeric_limits<float>::infinity();
    if (risk==6) b.in.pos.n=std::numeric_limits<float>::quiet_NaN();
    if (risk==7) b.in.pos.u=1;
    if (risk==8) b.in.pos.n=3;
    if (risk==9) b.tick(60);
    else if (risk==10) {
      for (int i=0;i<150;++i) { assert(b.send(Query)==Ok);b.tick(); }
      assert(b.c.reason==Timeout);
    } else b.tick();
    assert(!b.c.granted() && b.c.relinquish && b.c.phase==Aborted);
    b.in={{0,0,10},{},1900,true,true,true,true}; b.tick();
    assert(!b.c.granted() && !b.c.relinquish && b.c.command(b.t,Start,old,99,b.t,&b.line)==Stale);
  }
  Bench b;b.t=0xfffffe00;b.grant();
  b.line.zones=1;b.line.avoid[0]={{1.5f,0,0},.6f};assert(b.send(Start)==InvalidRoute);
  b.line.avoid[0]={{1.5f,3.f,0},.6f};assert(b.send(Start)==Ok);
  assert(b.c.command(b.t,Beat,b.c.ticket,1,b.t)==Stale);
  assert(b.c.command(b.t,Beat,b.c.ticket,2,b.t-401)==Stale);
  for(int i=0;i<60;++i)b.tick();
  assert(b.send(Pause)==Ok);const Vec paused=b.c.target;
  for(int i=0;i<100;++i)b.tick();
  assert(norm2(b.c.target-paused)==0 && b.send(Resume)==Ok);
  int holds=0;
  for (int i=0;i<4000 && b.c.active();++i) {
    if (i%40==0) assert(b.send(Beat)==Ok);
    b.in.pos=b.c.target;
    if (b.c.phase==Dwelling && !b.c.index) ++holds;
    b.tick();
    assert(norm2(b.c.target-b.in.pos)<.0041f*.0041f);
  }
  assert(holds>=200 && b.c.phase==Complete && b.c.relinquish && b.c.index==1);
  Bench j;j.grant();assert(j.send(Jog,3)==Ok);
  for (int i=0;i<68;++i) j.tick();
  assert(j.c.target.e>.16f && j.send(Beat)==WrongState);
  j.tick();j.tick();assert(j.c.phase==Aborted && j.c.reason==Timeout);
  Bench s;s.grant();assert(s.send(Jog,5)==Ok);s.tick();assert(s.send(Jog,0)==Ok);
  assert(s.send(Stop)==Ok);s.tick();assert(s.c.relinquish && s.c.reason==Cancelled);
  Bench w;w.grant();uint8_t packet[26]={1,Start},out[kReplyBytes];
  put32(packet+2,w.c.ticket);put32(packet+6,1);put32(packet+10,w.t);
  packet[14]=1;put16(packet+16,200);packet[22]=60;put16(packet+24,checksum(packet,24));
  assert(checksum(reinterpret_cast<const uint8_t*>("123456789"),9)==0x29b1);
  for(unsigned i=0;i<26;++i) {
    packet[i]^=2;assert(!exchange(w.c,w.t,packet,26,out));packet[i]^=2;
    assert(!exchange(w.c,w.t,packet,i,out));
  }
  assert(exchange(w.c,w.t,packet,26,out) && out[2]==Ok && out[3]==Running);
  assert(read16(out+35)==checksum(out,35));
  Bench v;v.grant();
  assert(v.send(Piece)==Ok && !v.c.active());
  assert(v.c.command(v.t,VectorJog,v.c.ticket,2,v.t,nullptr,0,{1,1,0})==Malformed);
  assert(v.c.command(v.t,VectorJog,v.c.ticket,2,v.t,nullptr,0,{.6f,.8f,1.f})==Ok);
  v.tick(20);assert(v.c.target.n>0 && v.c.target.e>0 && v.c.target.u>10);
  assert(v.c.command(v.t,VectorJog,v.c.ticket,3,v.t,nullptr,0,{0,0,1})==Ok);
  assert(v.c.target.n==0 && v.c.target.e==0 && v.c.target.u>10);
  Route longPlan{}; longPlan.count=128;
  for(auto &p:longPlan.points)p={{.25f,0,0},.55f,0};
  assert(valid(longPlan,10)); longPlan.count=129; assert(!valid(longPlan,10));
  std::puts("mission: grant, route, tracking, pause, jog, 11 abort paths, wire OK");
}
