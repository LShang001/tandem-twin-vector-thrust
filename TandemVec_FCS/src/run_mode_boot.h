/**
 * @file run_mode_boot.h
 * @module 固件/启动模式
 * @brief STM32H743 RTC 备份域的一次性模式请求，寄存器 0–7 留给 crash_log。
 * @details 仅由 main.cpp 包含。复位标记、授权和真实接收机回中分属不同状态。
 * @frame N/A @units ms、µs @ref VER-014、PROTOCOL-001
 */
#pragma once
#include "RunMode.h"
#ifdef BFS_UNIFIED_RUN_MODE
namespace run_mode {
#ifdef FW_SIL_REAL_IMU
RunMode hostBootTarget();
#endif
namespace {
#if defined(ARDUINO_ARCH_STM32)
struct Registers {
  Registers() {
    RCC->APB4ENR |= RCC_APB4ENR_RTCAPBEN;
    (void)RCC->APB4ENR;
    PWR->CR1 |= PWR_CR1_DBP;
    __DSB();__ISB();
  }
  uint32_t request() const {return RTC->BKP8R;}
  uint32_t inverse() const {return RTC->BKP9R;}
  uint32_t guard() const {return RTC->BKP10R;}
  void request(uint32_t x) {RTC->BKP8R=x;__DSB();}
  void inverse(uint32_t x) {RTC->BKP9R=x;__DSB();}
  void guard(uint32_t x) {RTC->BKP10R=x;__DSB();}
};
#elif defined(FW_SIL_REAL_IMU)
struct Registers {
  uint32_t word=0,inv=0,hold=0;
  uint32_t request() const {return word;} void request(uint32_t x){word=x;}
  uint32_t inverse() const {return inv;} void inverse(uint32_t x){inv=x;}
  uint32_t guard() const {return hold;} void guard(uint32_t x){hold=x;}
};
Registers simulated;
#else
#error "Unified flight requires the STM32H743 backup register adapter"
#endif
void startup() {
#if defined(ARDUINO_ARCH_STM32)
  Registers registers;
  const uint32_t cause=RCC->RSR;
  const bool software=(cause & RCC_RSR_SFTRSTF) && !(cause & (RCC_RSR_PORRSTF|RCC_RSR_BORRSTF|
       RCC_RSR_IWDG1RSTF|RCC_RSR_WWDG1RSTF|RCC_RSR_LPWRRSTF));
  boot().latch(registers,software);
#else
  schedule(simulated,hostBootTarget());
  boot().latch(simulated,true);
#endif
}
} // namespace
bool requestReset(RunMode target) {
#if defined(ARDUINO_ARCH_STM32)
  Registers registers;
  RCC->RSR |= RCC_RSR_RMVF; // 本次受控复位单独判因，清掉先前上电标志。
  return schedule(registers,target);
#else
  return schedule(simulated,target);
#endif
}
void observeRc(const uint16_t *ch,uint32_t now) {
  physical().sample(ch,now);
  if (!flightHold() || !physical().ready(now)) return;
#if defined(ARDUINO_ARCH_STM32)
  Registers registers;
  boot().lowObserved(registers,true);
#else
  boot().lowObserved(simulated,true);
#endif
}
} // namespace run_mode
#endif
