/**
 * @file    PilotHil.h
 * @module  固件/真实遥控硬件在环
 * @brief   独立于普通 HIL 的接收机帧龄、起始低档和仿真会话门控
 * @details 仅无输出共轴台架编译。Serial1 是唯一遥控源，允许电脑先注入传感器后打开遥控。
 * @frame   N/A（遥控通道编号，无坐标变换）
 * @units   通道 µs，时间 ms，累计帧数
 * @ref     VER-014、PROTOCOL-001
 */
#pragma once
#include <stdint.h>

#if defined(BFS_PILOT_HIL_ONLY) && (!defined(BFS_MISSION_HIL_ONLY) || !defined(BFS_LINKHUB_MISSION) || !defined(BFS_COAXIAL_VTVL) || !defined(BFS_DBG_USB_SERIAL8))
#error "Pilot HIL requires the isolated coaxial HIL build with USB debug"
#endif

namespace pilot_hil {
// 版本独立于自动脚本台架。上位机只在看到完整标识后才允许进入传感器注入。
constexpr char kMarker[]="COAX_PILOT_V2 SERIAL1_ONLY PWM_DISABLED IGNITION_LOW";
constexpr uint8_t kFeedback=0x85;
constexpr uint8_t kPayload=104;
constexpr uint32_t kLowDwellMs=300;
enum Gate : uint8_t { WaitingRx, WaitingNavigation, LowerSwitches, Ready, Flying, LinkLoss };

// 宿主的字节缓冲没有 STM32 HAL 外设。其余构建必须实际配置并验回 FIFO。
inline bool &usbReady() {
#ifdef FW_SIL_REAL_IMU
  static bool ready=true;
#else
  static bool ready=false;
#endif
  return ready;
}

struct Receiver {
  uint32_t frames=0, lastMs=0, lowSince=0, enteredMs=0;
  uint16_t channels[16]{};
  bool seen=false, low=false;
  Gate gate=WaitingRx;

  void reset() { *this=Receiver{}; }
  void enter(uint32_t now) { reset();enteredMs=now; }
  bool expired(uint32_t now, uint32_t imu, uint32_t baro, uint32_t imuLimit, uint32_t baroLimit) const {
    return (imu ? now-imu>imuLimit : now-enteredMs>2000u) ||
           (baro ? now-baro>baroLimit : now-enteredMs>2000u);
  }
  void received(const uint16_t *us, uint32_t now) {
    // 限定连续低档样本，不能靠一帧保持 300 ms 通过。控制周期之间的高档同样中断计时。
    if (low && now-lastMs>150u) { low=false;gate=LowerSwitches; }
    for (unsigned i=0;i<16;++i) channels[i]=us[i];
    if (!switchesLow()) low=false;
    lastMs=now;
    ++frames;
    seen=true;
  }
  // 不能只看 link-up 沿。接收机可能在进入 HIL 之前已建链，首个新通道帧才算数。
  bool fresh(uint32_t now) const { return seen && now-lastMs<=300u; }
  bool switchesLow() const {
    return channels[2]>=900 && channels[2]<=1100 && channels[4]>=900 && channels[4]<1300 &&
      channels[5]>=900 && channels[5]<1300 && channels[7]>=900 && channels[7]<1500;
  }
  // 仅进一步约束虚拟起飞。运行中由原有接收机断链计划和控制器处理，保护不依赖可视化。
  bool permit(uint32_t now, bool active, bool linked, bool failsafe, bool navigation,
              bool armed, bool request) {
    if (!active) { low=false; gate=WaitingRx; return false; }
    if (!linked || !fresh(now) || failsafe) {
      low=false;
      gate=seen ? LinkLoss : WaitingRx;
      return armed && failsafe && request;
    }
    if (armed && gate==Flying && request) return true;
    if (!navigation) { low=false;gate=WaitingNavigation;return false; }
    if (switchesLow()) {
      if (!low) {low=true;lowSince=lastMs;}
      gate=lastMs-lowSince>=kLowDwellMs ? Ready : LowerSwitches;
      return false;
    }
    low=false;
    if (gate==Ready && channels[4]>1500 && channels[4]<=2100 && channels[2]>=900 &&
        channels[2]<=1100 && channels[5]>=900 && channels[5]<1300 && channels[7]>=900 && channels[7]<1500) {
      // 允许等待原解锁开关中值滤波器完成去抖。不能用高油门或预置高档启动。
      if (request) gate=Flying;
      return request;
    }
    gate=LowerSwitches;
    return false;
  }
};
inline Receiver &receiver() { static Receiver state;return state; }
} // namespace pilot_hil
