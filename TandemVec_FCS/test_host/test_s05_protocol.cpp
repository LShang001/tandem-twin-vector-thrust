/**
 * @file test_s05_protocol.cpp
 * @module 测试/机载链
 * @brief 逐字节核对飞控接口，覆盖低档、请求、确认、超时、周界和不可信输入。
 * @frame FRD、NEU、UEN @units m、s、m/s、m/s²、ms、µs @ref S05-机载制导协议
 */
#include "S05Session.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <limits>
#ifdef NDEBUG
#error "S05 regression requires assertions"
#endif
using namespace s05;

template<class T> T get(const uint8_t *p) { T value; std::memcpy(&value,p,sizeof(value));return value; }

static void wire() {
  State s{true,false,1250,2,3,4,5,6,7,8,9,10,11,12,13,{14,15,16},112.987654321,28.123456789,300.125};
  StateFrame frame;
  assert(encodeState(s,frame));
  const float want[]={1,0,1.25f,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
  assert(frame.size()==98 && frame[0]==0xaa && frame[97]==0x55);
  for (int i=0;i<18;++i) assert(get<float>(&frame[1+4*i])==want[i]);
  assert(get<double>(&frame[73])==s.originLon && get<double>(&frame[81])==s.originLat && get<double>(&frame[89])==s.originAlt);
  Epoch e{0,0,6,28.123456789,112.987654321,51,-3,2,-1,.012f,.024f,.04f};
  NavFrame nav;
  encodeNav(s,e,{.125f,-.25f,.375f},31,nav);
  assert(nav.size()==96 && !std::memcmp(nav.data(),"\xd3\x91\x01\x5a",4));
  assert(get<uint32_t>(&nav[4])==1250 && get<uint32_t>(&nav[8])==0 && nav[12]==6 && nav[13]==31);
  assert(get<double>(&nav[14])==e.lat && get<double>(&nav[22])==e.lon);
  const float n[]={51,-3,2,-1,.012f,.024f,.04f,8,9,10,.01f,0,-.33f,.125f,-.25f,.375f};
  for (int i=0;i<16;++i) assert(get<float>(&nav[30+4*i])==n[i]);
  assert(crc16(reinterpret_cast<const uint8_t*>("123456789"),9)==0x29b1);
  for (int i=0;i<96*8;++i) {
    auto bad=nav;bad[i/8]^=1u<<(i%8);
    assert(get<uint16_t>(&bad[94])!=crc16(bad.data(),94));
  }
  s.north=NAN; assert(!encodeState(s,frame));
  s.north=0;s.originLat=91;assert(!encodeState(s,frame));
  e.lon=INFINITY;assert(!sane(e));
}

static void parsing() {
  Parser p; Accel a;
  uint8_t cmd[]={0xaa,0,0,0,0x3e,0,0,0x80,0xbe,0,0,0xc0,0x3e,0x55};
  for (unsigned boundary=1;boundary<sizeof(cmd);++boundary) {
    for (unsigned i=0;i<sizeof(cmd);++i)
      assert(p.push(cmd[i],i<boundary ? 0xfffffff8u : 2u,a)==(i==13?Result::Command:Result::Pending));
    assert(a.up==.125f && a.east==-.25f && a.north==.375f);
  }
  for (auto b:cmd) (void)p.push(b,1,a);
  for (unsigned i=0;i<13;++i) p.push(cmd[i],1,a);
  assert(p.push(0xab,2,a)==Result::Bad);
  Result last{};
  for (unsigned i=1;i<14;++i) last=p.push(cmd[i],4,a);
  assert(last==Result::Observation && a.up==.125f);
  for (unsigned i=0;i<14;++i) assert(p.push(cmd[i],i<4?10:32,a)==Result::Pending);
  for (int axis=0;axis<3;++axis) for (float x:{-10.f,10.f,INFINITY,-INFINITY,NAN}) {
    std::memcpy(cmd+1+4*axis,&x,4);
    for (auto byte:cmd) last=p.push(byte,3,a);
    assert(last==Result::Bad && a.east==-.25f);
    std::memset(cmd+1+4*axis,0,4);
  }
  cmd[1]=0xaa;cmd[2]=0xab;cmd[3]=0x55;cmd[4]=0x3e;
  for (auto byte:cmd) last=p.push(byte,3,a);
  assert(last==Result::Command && a.up==get<float>(cmd+1));
}

static void clocks() {
  Session s;Epoch g{};g.fix=6;g.tow=kWeekMs-100;g.receiveUs=0xfffffff0u;
  s.capture(g,true,0xffffffecu,g.receiveUs);
  assert(s.fresh(0xffffffecu,g.receiveUs));
  assert(s.fresh(79,g.receiveUs+99999u) && !s.fresh(80,g.receiveUs+100000u));
  s.published(0xffffffecu,true);
  assert(!s.fresh(0xffffffecu,g.receiveUs) && !s.navDue(229) && s.navDue(230));
  assert(s.fixed(329) && !s.fixed(330));
  g.tow=0;g.receiveUs+=100000u;s.capture(g,true,80,g.receiveUs);
  assert(s.fixed(80) && s.fresh(80,g.receiveUs) && s.lagUs==0);
  s.capture(g,true,81,g.receiveUs);assert(!s.fixed(81));
  g.tow=kWeekMs-10;s.capture(g,true,82,g.receiveUs);assert(!s.fixed(82));
  g.tow=100;g.receiveUs+=200001u;s.capture(g,true,280,g.receiveUs);
  assert(!s.fresh(280,g.receiveUs) && !s.fixed(280));
  g.tow=5000;g.receiveUs+=1100000u;s.capture(g,true,1380,g.receiveUs);
  assert(s.fixed(1380));
  g.tow+=100;g.receiveUs+=100000u;s.capture(g,true,1580,g.receiveUs+100000u);
  assert(!s.fixed(1580));
  g.tow+=100;g.receiveUs+=100000u;s.capture(g,false,1680,g.receiveUs);
  assert(!s.fixed(1680));
}

static void gates() {
  Session s;Epoch e{};e.fix=6;s.capture(e,true,0,0);
  assert(!s.control(0,true,true,true,500) && !s.requested());
  assert(!s.control(1,true,false,false,500));
  assert(!s.control(3,true,true,true,500) && s.requested());
  assert(!s.command(5,true,500));
  s.published(6,false);assert(!s.command(7,true,500));
  e.tow=100;e.receiveUs=100000;s.capture(e,true,100,100000);s.published(100,true);
  assert(!s.command(109,false,500));
  assert(s.command(110,true,500));assert(s.control(110,true,true,true,500));
  assert(s.flags(true,true,true,true)==31);
  e.tow=550;e.receiveUs=550000;s.capture(e,true,550,550000);
  assert(s.control(610,true,true,true,500));assert(!s.command(611,true,500));
  assert(!s.control(611,true,true,true,500) && s.timeouts==1 && !s.requested());
  assert(!s.command(612,true,500));assert(!s.control(613,true,true,true,500));
  assert(!s.control(614,true,false,false,500) && !s.control(615,true,true,true,500));
  s.published(615,true);assert(s.command(616,true,500));
  assert(!s.control(617,false,true,true,500) && !s.command(618,true,500));
}

int main() {
  wire();parsing();clocks();gates();
  std::puts("[PASS] S05 wire fields, 768 CRC bit flips, parser, epoch clocks, gates");
}
