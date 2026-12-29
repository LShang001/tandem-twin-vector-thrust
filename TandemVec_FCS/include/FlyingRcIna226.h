/**
 * @file FlyingRcIna226.h
 * @module 固件/电池监测
 * @brief FlyingRC 300 µΩ 分流器的 INA226 采样、耗电量和遥测换算。
 * @details BattMon 独占更新，发送任务仅取快照。总线接口以两字节大端传输，每次调用不等待转换。
 * @theory 欧姆定律、梯形积分
 * @ref TI INA226 SBOS547C §5.5、§6.5、§7；FlyingRC I2C 外置电流计手册 §三
 * @frame N/A，电池放电为正
 * @units ms、mV、A、W、mAh、Wh
 */
#pragma once

#include <stdint.h>
#include "../lib/UniINA226/src/UniINA226.h"

namespace flyingrc {

// 两条 MAVLink 链共用同一组单位。无符号协议不编码反向电流。
struct BatteryFrame {
  uint16_t mv;
  float discharge_a;
  uint16_t deci_a;
  int16_t centi_a;
  int32_t mah;
  int32_t hectojoules;
  bool valid;
};

/// 供后续控制环/高频日志直接读取的只读快照（不访问 I2C，调用方需判断 age_ms/valid）。
struct CurrentSample {
  float amps;
  float watts;
  float volts;
  uint32_t sequence;
  uint32_t age_ms;
  bool valid;
};
CurrentSample latestCurrentSample();

class Ina226 {
 public:
  static constexpr uint8_t kAddress = 0x40;  // 7 位地址，只有 HAL 适配层左移
  // Normal/Fast/Smooth 为原有诊断档；Control 是 100 Hz 控制采样预备档：
  // N4 平均、母线和分流各 588 µs，完整转换周期 4.704 ms（212.6 Hz 上限）。
  enum class Profile { Normal, Fast, Smooth, Control };
  static constexpr uni226::Config settings(Profile p) {
    return p==Profile::Control
               ? uni226::Config(uni226::Average::N4, uni226::Time::Us588, uni226::Time::Us588)
               : p==Profile::Fast
                     ? uni226::Config(uni226::Average::N4)
                     : uni226::Config(p==Profile::Smooth ? uni226::Average::N128 : uni226::Average::N64,
                                      uni226::Time::Us588,uni226::Time::Us588);
  }
  static constexpr uint16_t kConfig = 0x46DF;
  static constexpr uint32_t kFreshMs = 250;
  enum class State { Idle, IoError, WrongId, ConfigError, Converting, NotReady, Overflow, Range, Online, NoBusVoltage };

  Ina226() = default;
  explicit Ina226(Profile initial) : profile_(initial) {}

  // 临时测试档位只在上锁状态切换。下一次 BattMon 重新验 ID，累计值保留但不跨档积分。
  bool select(Profile p,bool armed) {
    if (armed) return false;
    profile_=p;
    configured_=attempted_=false;
    state_=State::Idle;
    config_=0;
    return true;
  }
  uint32_t periodUs() const { return settings(profile_).periodUs(); }
  uint32_t pending() const { return pending_; }
  Profile profile() const { return profile_; }

  /// 上锁时才探测和写配置。掉线退避，单次读失败立即停用样本，连续失败停止占用总线。
  template<class Bus>
  void poll(Bus &bus, uint32_t now, bool armed) {
    using uni226::Result;
    const uni226::Device device(kAddress);
    const auto desired=settings(profile_);
    if (!configured_) {
      if (armed || (attempted_ && now - attempt_ms_ < 2000U)) return;
      attempted_ = true;
      attempt_ms_ = now;
      config_=0;
      const auto id=device.identify(bus,manufacturer_,die_);
      if (id!=Result::Ok) {
        fail(id==Result::WrongId ? State::WrongId : State::IoError,now);
        return;
      }
      const auto init=device.configure(bus,desired,config_);
      if (init!=Result::Ok) {
        fail(init==Result::Mismatch ? State::ConfigError : State::IoError,now);
        return;
      }
      last_conversion_ms_=now;
      configured_ = true;
      consecutive_ = 0;
      state_ = State::Converting;
      return;
    }

    uni226::Status flags;
    uni226::Sample value;
    const auto r=device.readNew(bus,desired,uni226::Scale(0.0003),value,flags,config_);
    if (r==Result::Pending) {
      ++pending_;
      // 慢档的两次新样本之间可能相隔两个任务周期。保持原时间戳，不重复积分。
      if (now-last_conversion_ms_ > kFreshMs) fail(State::NotReady,now);
      return;
    }
    if (r!=Result::Ok) {
      fail(r==Result::Mismatch ? State::ConfigError : r==Result::Range ? State::Range :
           r==Result::Overflow ? State::Overflow : State::IoError, now);
      return;
    }
    last_conversion_ms_=now;
    raw_bus_=value.rawBus;
    raw_shunt_=value.rawShunt;
    ++conversions_;
    // 仅接逻辑电时仍有新转换。低于 1 V（远低于 2S）不发布、不积分，也不反复重配。
    if (raw_bus_ < 800U) {
      state_ = State::NoBusVoltage;
      consecutive_ = 0;
      return;
    }
    // @formula I = signed(Vshunt_raw) × 2.5 µV / 300 µΩ，P = U·I。
    // @ref SBOS547C §7.1，直接读原始分流电压，不依赖上电为 0 的 CAL 和电流寄存器。
    const float amps = value.amps;
    const float mv = raw_bus_ * 1.25f;
    const float watts = value.watts;
    if (fresh(now)) {
      // @formula ΔQ = (I0⁺+I1⁺)·Δt_ms/7200；ΔE = (P0⁺+P1⁺)·Δt_ms/7200000。
      // @ref BIPM SI Brochure §2.3.4、§4，1 A·h = 3600 C，1 W·h = 3600 J。
      // 只累计放电，断线、过期时不补算缺失区间。
      const double half_ms = (now - sample_ms_) * 0.5;
      mah_ += (positive(amps_) + positive(amps)) * half_ms / 3600.0;
      wh_ += (positive(watts_) + positive(watts)) * half_ms / 3600000.0;
    }
    sample_ms_ = now;
    mv_ = mv;
    amps_ = amps;
    watts_ = watts;
    ++samples_;
    consecutive_ = 0;
    state_ = State::Online;
  }

  bool fresh(uint32_t now) const { return state_ == State::Online && now - sample_ms_ <= kFreshMs; }
  BatteryFrame frame(uint32_t now, float adc_mv) const {
    if (!fresh(now)) {
      const uint16_t fallback = !(adc_mv > 0) ? 0 : adc_mv >= 65535 ? 65535 : uint16_t(adc_mv);
      return {fallback, 0, 0, -1, -1, -1, false};
    }
    const float a = positive(amps_);
    // @ref MAVLink common BATTERY_STATUS，1 Wh = 36 hJ。-1 为未知，回充仅在诊断中显示符号。
    return {uint16_t(mv_ + 0.5f), a, uint16_t(a * 10 + 0.5f), int16_t(a * 100 + 0.5f),
            rounded(mah_), rounded(wh_ * 36.0), true};
  }
  State state() const { return state_; }
  uint16_t manufacturer() const { return manufacturer_; }
  uint16_t die() const { return die_; }
  uint16_t config() const { return config_; }
  uint32_t samples() const { return samples_; }
  uint32_t conversions() const { return conversions_; }
  uint16_t rawBus() const { return raw_bus_; }
  int32_t rawShunt() const { return raw_shunt_; }
  uint32_t errors() const { return errors_; }
  uint32_t age(uint32_t now) const { return now - sample_ms_; }
  float millivolts() const { return mv_; }
  float amps() const { return amps_; }
  float watts() const { return watts_; }
  double mah() const { return mah_; }
  double wh() const { return wh_; }

 private:
  Profile profile_=Profile::Normal;
  uint32_t pending_=0, last_conversion_ms_=0;
  static float positive(float x) { return x > 0 ? x : 0; }
  static int32_t rounded(double x) { return x >= INT32_MAX ? INT32_MAX : int32_t(x + 0.5); }
  void fail(State reason, uint32_t now) {
    state_ = reason;
    ++errors_;
    if (!configured_ || reason == State::ConfigError || ++consecutive_ >= 3) {
      configured_ = false;
      attempt_ms_ = now;
    }
  }
  State state_ = State::Idle;
  bool attempted_ = false, configured_ = false;
  uint8_t consecutive_ = 0;
  uint16_t manufacturer_ = 0, die_ = 0, config_ = 0;
  uint16_t raw_bus_ = 0;
  int32_t raw_shunt_ = 0;
  uint32_t conversions_ = 0;
  uint32_t attempt_ms_ = 0, sample_ms_ = 0, samples_ = 0, errors_ = 0;
  float mv_ = 0, amps_ = 0, watts_ = 0;
  double mah_ = 0, wh_ = 0;
};

/// 仅在调度器前台调用，获取快照不访问 I2C。
BatteryFrame batteryFrame();
}  // namespace flyingrc
