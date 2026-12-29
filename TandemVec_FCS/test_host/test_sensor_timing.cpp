/**
 * @file test_sensor_timing.cpp
 * @module 固件/宿主回归测试
 * @brief 复现异步时钟积压，检查突发裁剪及起飞前地面气压基准。
 * @details 用整数帧事件和独立 ISA 压力真值验证飞控使用的同一套函数。
 * @theory 事件计数、标准大气
 * @ref ISO 2533，ImuDrainPlan.h，PreflightBaroReference.h
 * @frame NED，相对高度向上为正（−D）
 * @units µs、ms、Hz、Pa、m
 */
#include "ImuDrainPlan.h"
#include "PreflightBaroReference.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <limits>

static void clocks(unsigned hz) {
  unsigned received=0, oldBase=0, oldQueue=0, oldDrop=0, processed=0;
  // 200 Hz 导航与控制错开 2.1 ms。用旧公式作为负对照，传感器每帧仍报 625 µs。
  for (unsigned i=1; i<=40000; ++i) {
    const unsigned now=(i/2)*5000+(i%2)*2100;
    const unsigned produced=unsigned(uint64_t(now)*hz/1000000);
    oldQueue += produced-received;
    received=produced;
    const unsigned cap=std::min(20U,2U+unsigned(uint64_t(now-oldBase)*1600/1000000));
    if (oldQueue>16) { oldDrop+=oldQueue-8; oldQueue=8; }
    const unsigned used=std::min(cap,oldQueue);
    oldQueue-=used;
    oldBase=used ? oldBase+625*used : now;
    const auto plan=bfs::planImuDrain(produced-processed);
    assert(plan.discard==0 && plan.consume<=16);
    processed+=plan.consume;
    assert(processed==produced);
  }
  if (hz==1609 || hz==1613) assert(oldDrop>0);
  std::printf("%u Hz 100s old_drop=%u new_drop=0 frames=%u\n",hz,oldDrop,processed);
}

int main() {
  for (unsigned hz : {1600U,1609U,1613U,1685U}) clocks(hz);
  for (size_t n=0; n<=127; ++n) {
    const auto p=bfs::planImuDrain(n);
    assert(p.consume+p.discard==n && p.consume==(n>16 ? 8 : n));
  }
  using Ref=bfs::PreflightBaroReference;
  Ref ref;
  const float base=102130.0f;
  ref.start(base);
  assert(ref.active() && ref.relative(base)==0);
  for (double h : {-10.,0.,10.,100.}) {
    const float pressure=float(base*std::pow(1-0.0065*h/288.15,5.25588));
    assert(std::fabs(ref.relative(pressure)-h)<0.01);
  }
  // 模拟 20 分钟静置，压力缓慢上升 24 Pa。毫秒计时跨回绕。
  const uint32_t start=UINT32_MAX-5000;
  for (unsigned ms=0; ms<=1200000; ms+=8) {
    const float pressure=base+0.00002f*ms;
    ref.update(pressure,start+ms,true);
    assert(std::fabs(ref.relative(pressure))<0.08f);
  }
  const float saved=ref.trim();
  assert(saved < -1.8f);
  ref.update(base+25,start+1205000,true); // 不跨失联补偿
  ref.update(base+65,start+1205008,true); // 真实大幅变化不能吸收到零点
  ref.update(base+25,start+1205016,false);
  ref.update(std::numeric_limits<float>::quiet_NaN(),start+1205024,true);
  assert(ref.trim()==saved);
  ref.finish();
  for (unsigned i=0;i<5000;++i) ref.update(base+25,i*8,true);
  assert(!ref.active() && ref.trim()==saved);
  std::puts("PASS: bounded drain, static reference, drift, jump, dropout, wrap and arm freeze");
}
