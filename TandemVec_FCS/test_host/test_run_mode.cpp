/** @file test_run_mode.cpp
 * @module 固件/启动模式契约测试
 * @brief 校验一次性标记、重启来源、掉电中断、低档回中和命令准入，不接触硬件。
 * @frame N/A @units ms、µs @ref VER-014
 */
#include "RunMode.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using namespace run_mode;
struct Memory {
  uint32_t req=0,inv=0,ret=0;
  int budget=-1;
  uint32_t request() const {return req;}
  uint32_t inverse() const {return inv;}
  uint32_t guard() const {return ret;}
  void put(uint32_t &slot,uint32_t x){if (budget!=0) {slot=x;if(budget>0)--budget;}}
  void request(uint32_t x){put(req,x);} void inverse(uint32_t x){put(inv,x);} void guard(uint32_t x){put(ret,x);}
};
int main() {
  Memory m;
  BootLatch first;
  assert(!first.outputs() && first.latch(m,false) && first.outputs());
  for (auto target : {RunMode::Automatic,RunMode::Pilot}) {
    assert(schedule(m,target));
    BootLatch one;
    assert(one.latch(m,true) && one.current()==target && !one.outputs());
    assert(!m.req && !m.inv && one.cleared());
    one.lowObserved(m,true);
    assert(!one.outputs() && !one.latch(m,true) && one.current()==target);
    BootLatch two;
    assert(two.latch(m,true) && two.current()==RunMode::Flight && !two.outputs());
    two.lowObserved(m,false);assert(!two.outputs());
    two.lowObserved(m,true);assert(two.outputs() && !m.ret);
    // 部分写入、损坏、非软件复位均不能使过期票据在下一次复位生效。
    for (int n=0;n<5;++n){
      Memory incomplete;incomplete.budget=n;
      assert(!schedule(incomplete,target));
      incomplete.budget=-1;
      BootLatch after;assert(after.latch(incomplete,true));
      assert(after.current()==RunMode::Flight && !incomplete.req && !incomplete.inv);
    }
    for (int bit=0;bit<64;++bit) {
      Memory damaged;assert(schedule(damaged,target));
      (bit<32?damaged.req:damaged.inv)^=uint32_t(1)<<(bit%32);
      BootLatch after;assert(after.latch(damaged,true));
      assert(after.current()==RunMode::Flight && !after.outputs());
    }
    assert(schedule(m,target));
    BootLatch power;assert(power.latch(m,false) && power.current()==RunMode::Flight && !power.outputs());
    assert(schedule(m,target));m.budget=0;
    BootLatch stuck;assert(stuck.latch(m,true) && !stuck.cleared() && !stuck.outputs());
    m=Memory{};
  }
  Conditions checks{true,false,false,false,false,true,true};
  assert(!checks.reject());
  for (auto flag:{&checks.usb,&checks.armed,&checks.failsafe,&checks.stream,&checks.transfer,&checks.linked,&checks.low}) {
    *flag=!*flag;assert(checks.reject());*flag=!*flag;
  }
  Conditions absent{true,false,false,false,false,false,false};
  assert(absent.reject() && !absent.reject(true));
  for(auto flag:{&absent.usb,&absent.armed,&absent.failsafe,&absent.stream,&absent.transfer,&absent.linked,&absent.low}){
    *flag=!*flag;assert(absent.reject(true));*flag=!*flag;
  }
  Memory guarded{};assert(schedule(guarded,RunMode::Flight));BootLatch returned;
  assert(returned.latch(guarded,true) && !returned.outputs());
  returned.lowObserved(guarded,false);assert(!returned.outputs());
  returned.lowObserved(guarded,true);assert(returned.outputs());
  Ticket t;t.issue(10,11);assert(!t.consume(10,99) && !t.consume(10,11));
  t.issue(1000,123);assert(t.consume(1010,123) && !t.consume(1011,123));
  t.issue(1100,42);assert(!t.consume(11101,42));
  PhysicalRc rx;uint16_t ch[]={1500,1500,987,1500,987,987,987,987};
  assert(PhysicalRc::complete(ch));
  for (unsigned index:{2,4,5,7}) {
    const auto old=ch[index];
    for (uint16_t partial : {0,999,65535,65534}) {
      ch[index]=partial;
      assert(!PhysicalRc::complete(ch));
    }
    ch[index]=old;
  }
  assert(!rx.ready(0));rx.sample(ch,0);assert(!rx.ready(300));
  for(unsigned i=300;i<=600;i+=10)rx.sample(ch,i);
  assert(rx.ready(600) && !rx.ready(781));
  for (unsigned index:{2,4,5,7}) {
    const auto old=ch[index];ch[index]=1900;rx.sample(ch,610);assert(!rx.ready(610));ch[index]=old;
  }
  rx=PhysicalRc{};
  for (uint32_t n=0;n<=300;n+=50)rx.sample(ch,0xffffff80u+n);
  assert(rx.ready(0xffffff80u+300u));
  std::puts("PASS runmode: one-shot / torn write / 128 corruptions / outputs / return hold / stale RC / ticket / mode gates");
}
