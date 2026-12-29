/**
 * @file UniINA226.h
 * @module 独立库/INA226
 * @brief C++11 无堆分配 INA226 寄存器驱动，支持多实例与非阻塞转换。
 * @details 调用方传入有界的同步两字节总线，控制轮询时间与总线互斥。
 * @theory 欧姆定律，寄存器定标
 * @ref TI INA226 SBOS547C §5.5、§6.5、§7.1
 * @frame N/A，IN+ 到 IN− 为正
 * @units µs、Ω、µV、V、A、W
 */
#pragma once
#include <stdint.h>
#include <math.h>

namespace uni226 {
enum class Result : uint8_t { Ok, Invalid, Io, WrongId, Mismatch, Pending, Overflow, Range, Inactive };
enum class Time : uint8_t { Us140, Us204, Us332, Us588, Us1100, Us2116, Us4156, Us8244 };
enum class Average : uint8_t { N1, N4, N16, N64, N128, N256, N512, N1024 };
enum class Mode : uint8_t { Off=0, ShuntOnce=1, BusOnce=2, BothOnce=3,
                            ShuntContinuous=5, BusContinuous=6, BothContinuous=7 };
enum class Alert : uint16_t { Disabled=0, ShuntHigh=0x8000, ShuntLow=0x4000,
                              BusHigh=0x2000, BusLow=0x1000, PowerHigh=0x0800 };

struct Config {
  Average average;
  Time bus, shunt;
  Mode mode;
  constexpr Config(Average avg=Average::N1, Time v=Time::Us1100, Time s=Time::Us1100,
                   Mode m=Mode::BothContinuous) : average(avg), bus(v), shunt(s), mode(m) {}
  constexpr bool valid() const {
    return uint8_t(average)<8 && uint8_t(bus)<8 && uint8_t(shunt)<8 && uint8_t(mode)<8 && uint8_t(mode)!=4;
  }
  constexpr bool hasShunt() const { return (uint8_t(mode)&1U)!=0; }
  constexpr bool hasBus() const { return (uint8_t(mode)&2U)!=0; }
  constexpr bool triggered() const { return uint8_t(mode)>0 && uint8_t(mode)<4; }
  constexpr uint16_t word() const {
    return uint16_t(0x4000U | (uint16_t(average)<<9) | (uint16_t(bus)<<6) | (uint16_t(shunt)<<3) | uint8_t(mode));
  }
  static uint32_t timeUs(Time t) {
    static const uint16_t times[] = {140,204,332,588,1100,2116,4156,8244};
    return uint8_t(t)<8 ? times[uint8_t(t)] : 0;
  }
  uint16_t count() const {
    static const uint16_t counts[] = {1,4,16,64,128,256,512,1024};
    return valid() ? counts[uint8_t(average)] : 0;
  }
  // @formula T = N × (t_bus + t_shunt)，单通道只计启用项。
  // @ref SBOS547C §6.3、表 7-3 至 7-6。标称值不作为转换就绪标志。
  uint32_t periodUs() const {
    return count()*((hasBus()?timeUs(bus):0U)+(hasShunt()?timeUs(shunt):0U));
  }
  float rateHz() const { const uint32_t us=periodUs(); return us ? 1000000.0f/us : 0; }
};

struct Scale {
  double ohms;
  float offsetUv, gain;
  explicit constexpr Scale(double r, float zero=0, float multiplier=1) : ohms(r), offsetUv(zero), gain(multiplier) {}
  bool valid() const {
    return isfinite(ohms) && ohms>0 && isfinite(offsetUv) && isfinite(gain) && gain>0;
  }
  double stepA() const { return valid() ? 2.5e-6/ohms : NAN; }
  double fullScaleA() const { return valid() ? 0.08192/ohms : NAN; } // 仅 ADC 极限，非模块额定值
};

struct Sample {
  uint16_t rawBus=0;
  int32_t rawShunt=0;
  float volts=0, amps=0, watts=0;
  bool hasVoltage=false, hasCurrent=false;
};

struct Calibration {
  uint16_t reg=0;
  float ampLsb=0;
  float wattLsb() const { return 25.0f*ampLsb; }
  // @formula CAL = floor(0.00512 / (R × I_LSB))；反算整数 CAL 对应的真实步长。
  // @ref SBOS547C §6.5 式 (1)、(2)。用 32767 留出正满度边界。
  static Result calculate(float ohms, float peakA, Calibration &out) {
    if (!isfinite(ohms) || !isfinite(peakA) || ohms<=0 || peakA<=0 || peakA*ohms>0.0819175f)
      return Result::Invalid;
    const double cal=0.00512*32767.0/(double(ohms)*peakA);
    if (!(cal>=1.0)) return Result::Range;
    const uint16_t reg=cal>=32767 ? 32767 : uint16_t(cal);
    const float lsb=float(0.00512/(double(reg)*ohms));
    if (!isfinite(lsb) || !isfinite(lsb*25.0f)) return Result::Range;
    out.reg=reg;
    out.ampLsb=lsb;
    return Result::Ok;
  }
};

struct Status {
  uint16_t bits=0;
  bool ready() const { return (bits&8U)!=0; }
  bool overflow() const { return (bits&4U)!=0; }
  bool alarm() const { return (bits&16U)!=0; }
};

// Bus::read/write(addr7, reg8, bytes) 各传两字节，成功返回 true。库不拥有总线。
class Device {
 public:
  explicit constexpr Device(uint8_t addr=0x40) : address_(addr) {}
  uint8_t address() const { return address_; }
  bool validAddress() const { return address_>=0x40 && address_<=0x4F; }
  static int32_t signedWord(uint16_t u) { return u<32768 ? int32_t(u) : int32_t(u)-65536L; }
  template<class Bus> bool read(Bus &b,uint8_t reg,uint16_t &value) const {
    uint8_t bytes[2];
    if (!validAddress() || !b.read(address_,reg,bytes)) return false;
    value=uint16_t((uint16_t(bytes[0])<<8)|bytes[1]);
    return true;
  }
  template<class Bus> Result identify(Bus &b, uint16_t &maker, uint16_t &die) const {
    maker=die=0;
    if (!validAddress()) return Result::Invalid;
    if (!read(b,0xFE,maker) || !read(b,0xFF,die)) return Result::Io;
    return maker==0x5449 && (die==0x2260 || die==0x2261) ? Result::Ok : Result::WrongId;
  }
  template<class Bus> Result reset(Bus &b) const { return write(b,0,0x8000); }
  template<class Bus> Result configure(Bus &b, const Config &c, uint16_t &actual) const {
    actual=0;
    if (!c.valid()) return Result::Invalid;
    const Result r=write(b,0,c.word());
    if (r!=Result::Ok) return r;
    if (!read(b,0,actual)) return Result::Io;
    return actual==c.word() ? Result::Ok : Result::Mismatch;
  }
  template<class Bus> Result trigger(Bus &b, const Config &c) const {
    return c.valid() && c.triggered() ? write(b,0,c.word()) : Result::Invalid;
  }
  // 读取 06h 会清 CVRF 和锁存告警。不要让多个消费者分别读它。
  template<class Bus> Result status(Bus &b,Status &s) const {
    s.bits=0;
    return read(b,6,s.bits) ? Result::Ok : Result::Io;
  }
  template<class Bus> Result setCalibration(Bus &b,const Calibration &cal) const {
    if (!cal.reg || cal.reg>0x7fff || !isfinite(cal.ampLsb) || cal.ampLsb<=0) return Result::Invalid;
    return checked(b,5,cal.reg,0xffff);
  }
  // 仅在双通道转换完成后调用。功率寄存器为无符号码，双向功率用 Sample::watts。
  template<class Bus> Result chipPower(Bus &b,const Calibration &cal,float &amps,float &watts) const {
    if (!cal.reg || cal.reg>0x7fff || !isfinite(cal.ampLsb) || cal.ampLsb<=0) return Result::Invalid;
    uint16_t i,p,k;
    Status s;
    if (status(b,s)!=Result::Ok || !read(b,4,i) || !read(b,3,p) || !read(b,5,k)) return Result::Io;
    if (k!=cal.reg) return Result::Mismatch;
    if (s.overflow()) return Result::Overflow;
    const float a=signedWord(i)*cal.ampLsb, w=p*cal.wattLsb();
    if (!isfinite(a) || !isfinite(w)) return Result::Range;
    amps=a; watts=w;
    return Result::Ok;
  }
  // 单个阈值源可与转换就绪共用。先关闭旧告警，避免新阈值短暂套用到旧通道。
  template<class Bus> Result setAlert(Bus &b,Alert source,uint16_t rawLimit,
                                      bool ready=false,bool activeHigh=false,bool latch=false) const {
    const uint16_t bit=uint16_t(source);
    if ((bit&0x07ff) || (bit&(bit-1U))) return Result::Invalid;
    Result r=write(b,6,0);
    if (r!=Result::Ok) return r;
    if (bit) {
      r=checked(b,7,rawLimit,0xffff);
      if (r!=Result::Ok) return r;
    }
    return checked(b,6,uint16_t(bit|(ready?0x400:0)|(activeHigh?2:0)|(latch?1:0)),0xfc03);
  }
  // 只有完整新样本更新 out。连续高速转换可能跨寄存器更新；严格配对使用 BothOnce。
  template<class Bus> Result readNew(Bus &b,const Config &c,const Scale &scale,
                                     Sample &out,Status &flags,uint16_t &actual) const {
    flags.bits=0;
    if (!validAddress() || !c.valid() || (c.hasShunt() && !scale.valid())) return Result::Invalid;
    if (c.mode==Mode::Off) return Result::Inactive;
    if (status(b,flags)!=Result::Ok) return Result::Io;
    if (flags.overflow()) return Result::Overflow;
    if (!flags.ready()) return Result::Pending;
    uint16_t shunt=0,bus=0;
    if ((c.hasShunt() && !read(b,1,shunt)) || (c.hasBus() && !read(b,2,bus)) || !read(b,0,actual))
      return Result::Io;
    if (actual!=c.word()) return Result::Mismatch;
    if (bus>28800 || shunt==0x8000 || shunt==0x7fff) return Result::Range;
    Sample next;
    next.rawShunt=signedWord(shunt); next.rawBus=bus;
    next.hasVoltage=c.hasBus(); next.hasCurrent=c.hasShunt();
    // @formula I=(code × 2.5 µV − offset) × gain / R，P=UI。
    // @ref SBOS547C §5.5，分流有符号，VBUS 每码 1.25 mV。
    next.volts=bus/800.0f;
    if (c.hasShunt()) next.amps=float((next.rawShunt*2.5-scale.offsetUv)*1e-6*scale.gain/scale.ohms);
    next.watts=next.amps*next.volts;
    if (!isfinite(next.amps) || !isfinite(next.watts)) return Result::Range;
    out=next;
    return Result::Ok;
  }
 private:
  uint8_t address_;
  template<class Bus> Result write(Bus &b,uint8_t reg,uint16_t v) const {
    if (!validAddress()) return Result::Invalid;
    const uint8_t bytes[2]={uint8_t(v>>8),uint8_t(v)};
    return b.write(address_,reg,bytes) ? Result::Ok : Result::Io;
  }
  template<class Bus> Result checked(Bus &b,uint8_t reg,uint16_t v,uint16_t mask) const {
    const Result r=write(b,reg,v);
    if (r!=Result::Ok) return r;
    uint16_t actual;
    if (!read(b,reg,actual)) return Result::Io;
    return (actual&mask)==v ? Result::Ok : Result::Mismatch;
  }
};
} // namespace uni226
