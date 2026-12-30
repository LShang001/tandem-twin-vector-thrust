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
#include <array>
#include <cstdio>
#include <limits>
using namespace mission;
struct Bench {
  uint32_t t=0;
  Executive c;
  Observation in={{0,0,10},{},988,true,true,true,true,true,0.f};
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
static void testBodyStick() {
  const Vec expected[]={{1,0,0},{0,1,0},{-1,0,0},{0,-1,0}};
  for (int h=0;h<4;++h) {
    Bench b;b.in.heading=h*1.57079632679f;b.grant();
    uint8_t packet[17]={3,Jog},out[kReplyBytes];packet[14]=1;
    put32(packet+2,b.c.ticket);put32(packet+6,1);put32(packet+10,b.t);
    put16(packet+15,checksum(packet,15));
    assert(exchange(b.c,b.t,packet,17,out)==55 && out[2]==Ok && read16(out+51)==9000*h);
    for(int i=0;i<20;++i)b.tick();
    assert(norm2((b.c.target-b.c.origin)-expected[h]*.05f)<1e-10f);
    assert(b.send(Jog,3)==WrongState); // 同一段微调不可跨版本切换手动坐标系
    // 转头 90°，不再发新杆量，下一拍就应转向，历史目标不绕原点转动。
    const Vec prev=b.c.target;b.in.heading=((h+1)%4)*1.57079632679f;
    for(int i=0;i<20;++i)b.tick();
    assert(norm2((b.c.target-prev)-expected[(h+1)%4]*.05f)<1e-10f);
    b.in.heading=NAN;b.tick();assert(b.c.reason==Navigation && b.c.relinquish);
  }
  Bench m;m.in.heading=1.57079632679f;m.grant();
  auto move=[&](Vec v){return m.c.command(m.t,VectorJog,m.c.ticket,m.c.sequence+1,m.t,nullptr,0,v,true);};
  assert(move({.6f,.8f,1.f})==Ok);
  for(int i=0;i<20;++i)m.tick();
  assert(std::fabs(m.c.target.n+.04f)<1e-5f && std::fabs(m.c.target.e-.03f)<1e-5f);
  const float u=m.c.target.u;assert(move({0,1,1})==Ok);
  assert(std::fabs(m.c.target.n+.04f)<1e-5f && std::fabs(m.c.target.e)<1e-5f && m.c.target.u==u);
  assert(move({0,0,1})==Ok && !xy2(m.c.target) && m.c.target.u==u);
  assert(move({})==Ok && !norm2(m.c.target-m.c.measured));
  Bench bad;bad.in.heading=INFINITY;bad.grant();
  assert(bad.c.command(bad.t,Jog,bad.c.ticket,1,bad.t,nullptr,1,{},true)==WrongState);
  Bench legacy;legacy.in.heading=1.57079632679f;legacy.grant();
  assert(legacy.send(Jog,1)==Ok);legacy.tick();assert(legacy.c.target.n>0 && !legacy.c.target.e);
  std::puts("body stick: four headings, turn while held, individual release, invalid yaw and legacy OK");
}
static void testLaunch() {
  LaunchSite home;
  Reference ref{.5,1.5,100,false};
  assert(!home.observe(ref,true));
  home.capture(ref,false,0,0);assert(!home.observe(ref,true)); // 延迟定位不补设
  home.capture(ref,true,.51f,0);assert(!home.observe(ref,true));
  home.capture(ref,true,0,-.51f);assert(!home.observe(ref,true));
  home.capture(ref,true,NAN,0);assert(!home.observe(ref,true));
  home.capture({NAN,1.5,1,false},true,0,0);assert(!home.observe(ref,true));
  home.capture(ref,true,.1f,.12f);assert(home.observe(ref,true));
  assert(!home.observe({.5,1.5,100.001,false},true) && !home.observe(ref,true));
  home.capture(ref,true,0,0);assert(!home.observe({.5,1.5,100,true},true));
  home.capture(ref,true,0,0);assert(!home.observe(ref,false) && !home.observe(ref,true));
}
static void testReturnCorner() {
  // 实板注入重现：允许到点误差为 0.6 m，但从 (5.47,3.06) 转弯的最短圆心距仅 2.978 m。
  // 应等到飞近参考点再计时转弯，不能切过 3 m 规划边界，也不能刚到到点圈就误退出。
  for(int settle=0;settle<=1;++settle) {
    Bench b;b.grant();b.line.zones=1;b.line.avoid[0]={{5,0,0},1};b.line.count=4;
    b.line.points[0]={{3.39f,2.8f,0},.7f,0}; b.line.points[1]={{5,3.23f,0},.7f,0};
    b.line.points[2]={{6.61f,2.8f,0},.7f,0}; b.line.points[3]={{10,0,0},.7f,0};
    assert(b.send(StartWithReturn)==Ok);
    int wait=0;
    for(int i=0;i<30000 && b.c.active();++i){
      if(i%50==0) assert(b.send(Beat)==Ok);
      b.in.pos=b.c.target;
      if (b.c.rtl==Inbound && b.c.returnStep()==1 && b.c.target.n==5.f) {
        if(!settle || wait<400)b.in.pos={5.47f,3.06f,10};
        ++wait;
      }
      b.tick();
      if(wait>=1 && wait<400)assert(b.c.active() && b.c.returnStep()==1);
    }
    assert(wait>=400);
    if (settle) assert(b.c.rtl==Arrived && b.c.phase==Complete);
    else assert(b.c.reason==ReturnBlocked && b.c.rtl==Interrupted);
  }
}
static void testReturn() {
  Bench a;a.in.pos={8,-6,12};a.grant();a.line.count=0;
  assert(a.c.homeStatus()==Available && a.c.homeOffset().e==6);
  a.line.zones=1;a.line.avoid[0]={{-4,3,0},1};
  assert(a.send(ReturnNow)==NoReturnPath && a.c.phase==Ready && !a.c.sequence);
  a.line.zones=0;
  assert(a.send(ReturnNow)==Ok && a.c.rtl==Braking && a.send(ReturnNow)==WrongState);
  assert(a.send(Pause)==Ok);for(int i=0;i<10;++i)a.tick();assert(a.send(Resume)==Ok);
  for(int i=0;i<120;++i)a.tick();
  assert(a.c.rtl==Inbound && a.c.returnCount()==1 && a.c.destination().n==-8);
  assert(a.send(Pause)==Ok && a.send(Resume)==Ok);
  for(int i=0;i<8000 && a.c.active();++i){
    if(i%50==0) assert(a.send(Beat)==Ok);
    a.in.pos=a.c.target;a.tick();
    assert(a.c.target.u==12 && norm2(a.c.target-a.in.pos)<.0038f*.0038f);
  }
  assert(a.c.phase==Complete && a.c.rtl==Arrived && xy2(a.c.target)==0 && !a.c.ticket);
  Bench b;b.in.pos={31,0,10};b.grant();assert(b.send(StartWithReturn)==HomeOutside);
  b.line.count=0;assert(b.send(ReturnNow)==HomeOutside);
  Bench h;h.in.launchValid=false;h.grant();assert(h.send(StartWithReturn)==NoHome);
  assert(h.send(Start)==Ok);h.line.count=0;assert(h.send(ReturnNow)==NoHome && h.c.phase==Running);
  Bench z;z.in.pos={-8,0,10};z.grant();z.line.zones=1;z.line.avoid[0]={{7,0,0},1};
  assert(z.send(StartWithReturn)==NoReturnPath && z.c.phase==Ready);
  assert(z.send(Start)==Ok);z.line.count=z.line.zones=0;
  assert(z.send(ReturnNow)==NoReturnPath && z.c.rtl==NoReturn); // 空禁区不得抹掉任务禁区
  Bench f;f.in.pos={5,2,10};f.grant();assert(f.send(StartWithReturn)==Ok);
  f.in.launchValid=false;f.tick();assert(f.c.reason==HomeLost && f.c.rtl==Interrupted);
  for(int risk=0;risk<10;++risk){
    Bench r;r.t=0xfffffc00;r.in.pos={7,-5,9};r.grant();r.line.count=0;
    assert(r.send(ReturnNow)==Ok);
    for(unsigned i=0;i<110;++i)r.tick();
    assert(r.c.rtl==Inbound);
    if(risk==0)r.in.pilot=false;
    if(risk==1)r.in.centered=false;
    if(risk==2)r.in.positionMode=false;
    if(risk==3)r.in.permission=988;
    if(risk==4)r.in.navigation=false;
    if(risk==5)r.in.launchValid=false;
    if(risk==6)r.in.pos.e=8;
    if(risk==7)assert(r.send(Stop)==Ok);
    if(risk==8)for(int j=0;j<39;++j)r.tick();
    r.tick(risk==9?51:5);
    assert(r.c.phase==Aborted && !r.c.ticket && r.c.relinquish && r.c.rtl==Interrupted);
    assert(r.c.reason==Reason(std::array<int,10>{{Pilot,Stick,Mode,Switch,Navigation,HomeLost,Tracking,Cancelled,Timeout,Scheduler}}[risk]));
    r.in={{7,-5,9},{},1900,true,true,true,true,true,0.f};r.tick();assert(!r.c.granted());
  }
  // 请求已通过，刹停后实测点落入规划余量，必须交还，不能从旧参考点起飞。
  Bench q;q.in.pos={8,0,10};q.grant();q.line.count=0;q.line.zones=1;
  q.line.avoid[0]={{0,3.1f,0},1};assert(q.send(ReturnNow)==Ok);q.in.pos.e=.4f;
  for(int i=0;i<100;++i)q.tick();
  assert(q.c.phase==Aborted && q.c.reason==ReturnBlocked && q.c.rtl==Interrupted);
  Bench w;w.in.pos={6,2,10};w.grant();uint8_t p[18]={2,ReturnNow},out[kReplyBytes];
  put32(p+2,w.c.ticket);put32(p+6,1);put32(p+10,w.t);put16(p+16,checksum(p,16));
  assert(exchange(w.c,w.t,p,18,out)==53 && out[36]==Braking && out[35]==Available);
  assert(read16(out+51)==checksum(out,51) && metres(out+39)==-6 && metres(out+43)==-10);
  assert(exchange(w.c,w.t,p,18,out)==53 && out[2]==Stale);
  p[0]=1;put16(p+16,checksum(p,16));assert(!exchange(w.c,w.t,p,18,out));
  std::puts("return: launch latch, envelope, brake, dwell, interlocks, zones, v2 and stale tickets OK");
}
static void testContinuous() {
  Bench b;b.grant();b.line.smooth=true;
  b.line.points[0]={{3,0,.5f},.8f,kFlyThrough};
  b.line.points[1]={{3,3,1},.75f,0};
  uint32_t nominal=0;assert(valid(b.line,10,&nominal));
  assert(b.send(Start)==Ok);
  unsigned passed=0;
  for(int j=0;j<8000 && b.c.active();j++) {
    if(j%40==0)assert(b.send(Beat)==Ok);
    Vec old=b.c.target; const unsigned before=b.c.index;
    b.in.pos=old;b.tick();
    const Vec dv=(b.c.target-old)*200.f;
    assert(norm2(dv)<.801f*.801f && std::fabs(dv.u)<.501f);
    if(before==0)assert(b.c.phase!=Dwelling);
    if(b.c.index!=before) {
      assert(norm2(dv)>.01f && dv.n>0 && dv.e>0 && dv.u>0);
      ++passed;
    }
  }
  assert(passed==1 && b.c.phase==Complete);
  Route bad=b.line;bad.smooth=false;assert(!valid(bad,10));
  bad=b.line;bad.points[1].holdMs=kFlyThrough;assert(!valid(bad,10));
  bad=b.line;bad.points[1].offset={0,0,0};assert(!valid(bad,10));
  bad=b.line;bad.points[1].offset=bad.points[0].offset;assert(!valid(bad,10));
  bad=b.line;bad.zones=1;bad.avoid[0]={{0,-3.1f,0},1};
  assert(clear(bad,{},bad.points[0].offset,2.f) && !valid(bad,10));
  Bench a;a.grant();a.line=b.line;assert(a.send(Start)==Ok);
  a.tick();assert(a.send(Pause)==Ok && a.c.phase==Paused);
  assert(a.send(Resume)==Ok);a.in.centered=false;a.tick();assert(a.c.reason==Stick);
  Bench t;t.grant();t.line=b.line;assert(t.send(Start)==Ok);
  for(int i=0;i<151;i++)t.tick();assert(t.c.reason==Timeout);
  uint8_t bytes[]={2,128,44,1,0,0,50,0,80,255,44,1,44,1,100,0,75,0};
  Route r{};assert(!unpack(r,bytes,sizeof(bytes)));assert(unpack(r,bytes,sizeof(bytes),true));
  assert(valid(r,10));bytes[1]=0;assert(unpack(r,bytes,sizeof(bytes),true) && !valid(r,10));
  Bench slow,normal;slow.grant();normal.grant();slow.line=b.line;normal.line=b.line;
  slow.line.guided=true;assert(slow.send(Start)==Ok && normal.send(Start)==Ok);
  assert(slow.send(Beat)==Malformed && slow.send(Beat,1)==Malformed && slow.send(Beat,101)==Malformed);
  assert(normal.send(Beat,50)==Malformed);
  for(int j=0;j<900;j++) {
    if(j%30==0)assert(slow.send(Beat,40)==Ok && normal.send(Beat)==Ok);
    slow.in.pos=slow.c.target;normal.in.pos=normal.c.target;slow.tick();normal.tick();
  }
  assert(slow.c.target.n<normal.c.target.n && slow.c.target.n>0);
  slow.in.permission=988;slow.tick();assert(!slow.c.active());
  printf("continuous: nonzero 3D crossing, dwell, bounds, brake, timeout, v3 marker OK, duration=%u ms\n",nominal);
}

int main() {
  testContinuous();
  testBodyStick();testLaunch();testReturn();testReturnCorner();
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
    b.in={{0,0,10},{},1900,true,true,true,true,true,0.f}; b.tick();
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
