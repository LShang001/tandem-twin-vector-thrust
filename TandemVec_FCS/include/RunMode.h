/**
 * @file RunMode.h
 * @module 固件/启动模式
 * @brief 共轴飞行、自动 HIL、真遥控 HIL 只在启动时选择，输入会话不拥有物理输出权限。
 * @details 一次性请求与从台架返回后的接收机低档门独立。仅 setup 读取持久标记，控制热路径只读内存。
 * @frame N/A（开关与模式） @units ms、µs @ref VER-014、PROTOCOL-001
 */
#pragma once
#include <stdint.h>
#ifdef BFS_GS_ONLY_MISSION_ARM
#include "GsPilotPlan.h"
extern uint32_t g_gs_tick_ms;      // 由 flight_control 每拍写入的当前 ms（避免本头依赖 Arduino millis）
extern bool g_gs_armed_flag;       // 当前解锁状态缓存，供输出许可判空中保持
#endif

#if defined(BFS_MISSION_HIL_ONLY) || defined(BFS_PILOT_HIL_ONLY)
#error "Retired HIL build switches. Use CoaxialVTVL_ICM45686 and select the next boot mode in LinkHub."
#endif
#if defined(BFS_UNIFIED_RUN_MODE) && (!defined(BFS_LINKHUB_MISSION) || !defined(BFS_COAXIAL_VTVL) || !defined(BFS_DBG_USB_SERIAL8) || defined(BFS_SINGLE_EDF_BENCH_AUTONOMY) || defined(BFS_SINGLE_EDF_4VANE) || defined(BFS_LIQUID_ROCKET) || defined(BFS_ONBOARD_LINK_ON_UART8))
#error "Unified modes require coaxial LinkHub with a dedicated USB UART8 and no actuator bypass"
#endif

namespace run_mode {
enum class RunMode : uint8_t { Flight=0, Automatic=1, Pilot=2 };
constexpr uint32_t kAutoWord=0x554E4101u, kPilotWord=0x554E5002u, kReturn=0x42454E43u;
constexpr uint32_t kFreshMs=180, kDwellMs=300, kTicketMs=10000;
constexpr const char *name(RunMode m) {
  return m==RunMode::Pilot ? "pilot" : m==RunMode::Automatic ? "auto" : "flight";
}
constexpr uint32_t encode(RunMode m) {
  return m==RunMode::Pilot ? kPilotWord : m==RunMode::Automatic ? kAutoWord : 0u;
}
constexpr RunMode decode(uint32_t word,uint32_t inverse,bool software) {
  return !software || inverse!=~word ? RunMode::Flight :
      word==kPilotWord ? RunMode::Pilot : word==kAutoWord ? RunMode::Automatic : RunMode::Flight;
}

// 接收机必须真正更新。自动台架中，注入通道从不续期这组物理开关。
struct PhysicalRc {
  uint32_t since=0,last=0;
  bool seen=false,low=false;
  // MAVLink 的零值或未指定开关只表示保留已有命令。CRSF 未配置通道可能固定为 999 µs。
  // 这些读数都不能作为新的物理低档确认。若油门低位恰为 999，须先检查接收机行程。
  static bool complete(const uint16_t *ch) {
    for (unsigned i=0;i<8;++i) {
      if ((i==2 || i==4 || i==5 || i==7) && (ch[i]<800 || ch[i]>2200 || ch[i]==999)) return false;
    }
    return true;
  }
  void sample(const uint16_t *ch,uint32_t now) {
    const bool safe=complete(ch) && ch[2]>=900 && ch[2]<=1100 && ch[4]>=900 && ch[4]<1300 &&
                    ch[5]>=900 && ch[5]<1300 && ch[7]>=900 && ch[7]<1500;
    if (!seen || !low || !safe || now-last>kFreshMs) since=now;
    last=now;seen=true;low=safe;
  }
  bool ready(uint32_t now) const {
    return seen && low && now-last<=kFreshMs && last-since>=kDwellMs;
  }
};
struct Conditions {
  bool usb,armed,failsafe,stream,transfer,linked,low;
  // 无接收机只允许显式 USB 自动台架往返。开机后曾有真实帧则按断链处理。
  const char *reject(bool isolatedAuto=false) const {
    if (!usb) return "usb_only";
    if (armed || failsafe) return "armed_or_failsafe";
    if (stream) return "injection_active";
    if (transfer) return "logging_or_transfer";
    if (isolatedAuto && !linked && !low) return nullptr;
    if (!linked || !low) return "physical_rc_low_required";
    return nullptr;
  }
};
struct Ticket {
  uint32_t value=0,issued=0;
  bool noReceiver=false;
  uint32_t issue(uint32_t now,uint32_t nonce,bool isolated=false) { noReceiver=isolated; issued=now;value=nonce ? nonce : 1;return value; }
  bool consume(uint32_t now,uint32_t candidate) {
    const bool ok=value && value==candidate && now-issued<=kTicketMs;
    value=0;return ok;
  }
};

// 由 STM32 备份寄存器适配器与宿主替身共同执行。写入先撤销旧请求，最后写有效字。
// 返回保护不保存目标模式。即便发生看门狗重启，也必须见到新的低档序列才能驱动物理引脚。
template<class Store> bool schedule(Store &s,RunMode target) {
  const uint32_t word=encode(target);
  s.request(0);s.inverse(0);
  if (s.request() || s.inverse()) return false;
  // 从台架返回时重新写入输出保护。必须在新启动中再次观测实体低档才可放行。
  if (target==RunMode::Flight) { s.guard(kReturn);return s.guard()==kReturn; }
  if (!word) return false;
  s.guard(kReturn);
  if (s.guard()!=kReturn) return false;
  s.inverse(~word);s.request(word);
  if (s.request()==word && s.inverse()==~word) return true;
  s.request(0);s.inverse(0);return false;
}
class BootLatch {
 private:
  RunMode mode_=RunMode::Flight;
  bool locked_=false,clearOk_=false,hold_=true;
 public:
  template<class Store> bool latch(Store &s,bool software) {
    if (locked_) return false;
    const uint32_t word=s.request(),inverse=s.inverse(),guard=s.guard();
    mode_=decode(word,inverse,software);
    s.request(0);s.inverse(0);
    clearOk_=s.request()==0 && s.inverse()==0;
    hold_=!clearOk_ || guard!=0 || word!=0 || inverse!=0;
    if (!clearOk_ || mode_!=RunMode::Flight) {
      s.guard(kReturn);
      clearOk_=clearOk_ && s.guard()==kReturn;
    }
    locked_=true;
    return true;
  }
  RunMode current() const { return mode_; }
  bool cleared() const { return clearOk_; }
  bool outputs() const { return locked_ && clearOk_ && mode_==RunMode::Flight && !hold_; }
  template<class Store> void lowObserved(Store &s,bool ready) {
    if (locked_ && clearOk_ && mode_==RunMode::Flight && hold_ && ready) {
      s.guard(0);hold_=s.guard()!=0;
    }
  }
};
#ifdef BFS_UNIFIED_RUN_MODE
inline uint32_t &actuatorWrites() {static uint32_t count=0;return count;}
inline uint32_t &ignitionHigh() {static uint32_t count=0;return count;}
inline BootLatch &boot() { static BootLatch state;return state; }
inline PhysicalRc &physical() { static PhysicalRc state;return state; }
inline Ticket &ticket() { static Ticket state;return state; }
inline RunMode current() { return boot().current(); }
inline bool outputs() {
  if (boot().outputs()) return true;
#ifdef BFS_GS_ONLY_MISSION_ARM
  // 纯地面站飞行会话获得输出许可（仅限 Flight 非台架模式）；原 BootLatch 逻辑不改动
  return current()==RunMode::Flight && bfs::gspilot::Session::instance().outputPermit(g_gs_tick_ms,g_gs_armed_flag);
#else
  return false;
#endif
}
inline bool bench() { return current()!=RunMode::Flight; }
inline bool pilot() { return current()==RunMode::Pilot; }
inline bool automatic() { return current()==RunMode::Automatic; }
inline bool flightHold() { return !bench() && !outputs(); }
// 两个写入口只存在于整机主程序。模式本身没有运行中 setter。
bool requestReset(RunMode target);
void observeRc(const uint16_t *ch,uint32_t now);
#else
// 不带台架能力的普通构型，编译器消去所有额外分支。宿主双 UART 历史测试单独模拟注入会话。
constexpr RunMode current() {return RunMode::Flight;}
constexpr bool bench() {return false;}
constexpr bool pilot() {return false;}
constexpr bool automatic() {return false;}
constexpr bool flightHold() {return false;}
constexpr bool outputs() {return true;}
#endif
} // namespace run_mode
