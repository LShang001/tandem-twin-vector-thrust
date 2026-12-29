/**
 * @file test_flyingrc_ina226.cpp
 * @module 固件/宿主回归测试
 * @brief 用大端寄存器桩验证传感器身份、复位、失联、耗电积分和遥测单位。
 * @details 直接调用飞控驱动，注入寄存器读写失败和毫秒计数回绕，验证真实协议编码器输出。
 * @theory 欧姆定律与恒流放电积分
 * @ref TI INA226 SBOS547C §7、FlyingRC 手册 §三、MAVLink common BATTERY_STATUS
 * @frame N/A
 * @units ms、mV、A、W、mAh、Wh
 */
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>
#include "FlyingRcIna226.h"
#include "CrsfTelemetryPayload.h"
#include "MAVLink.h"
#include "AnoComProtocol.h"

using flyingrc::Ina226;
using State = Ina226::State;

struct Bus {
  uint16_t regs[256]{};
  int reads = 0, writes = 0, bad = -1;
  bool reject_write = false, ignore_write = false;
  Bus() {
    regs[0xFE] = 0x5449;
    regs[0xFF] = 0x2260;
    regs[0] = 0x4127;
    regs[1] = 1200; // 3 mV，10 A
    regs[2] = 9600; // 12 V
  }
  bool read(uint8_t addr, uint8_t reg, uint8_t *b) {
    assert(addr == 0x40);
    ++reads;
    if (bad == reg) return false;
    b[0] = uint8_t(regs[reg] >> 8);
    b[1] = uint8_t(regs[reg]);
    if (reg == 6) regs[reg] &= ~8U;
    return true;
  }
  bool write(uint8_t addr, uint8_t reg, const uint8_t *b) {
    assert(addr == 0x40 && reg == 0);
    ++writes;
    if (reject_write) return false;
    if (!ignore_write) regs[0] = (b[0]<<8)|b[1];
    return true;
  }
  void sample(Ina226 &meter, uint32_t ms, bool armed = false) {
    regs[6] = 8;
    meter.poll(*this, ms, armed);
  }
};

struct SerialCapture : Stream {
  std::vector<uint8_t> out;
  int available() override { return 0; }
  int read() override { return -1; }
  size_t write(const uint8_t *p, size_t n) override {
    out.insert(out.end(), p, p + n);
    return n;
  }
};

static void checkIdentity() {
  for (int r : {0xFE, 0xFF}) {
    Ina226 meter;
    Bus bus;
    meter.poll(bus, 0, true);
    assert(bus.reads == 0);
    bus.regs[r] ^= 2;
    meter.poll(bus, 10, false);
    assert(meter.state() == State::WrongId && bus.writes == 0);
    bus.regs[r] ^= 2;
    bus.regs[0xFF] = 0x2261;
    meter.poll(bus, 2009, false);
    assert(bus.reads == 2);
    meter.poll(bus, 2010, false);
    assert(meter.state() == State::Converting && bus.writes == 1 && meter.die() == 0x2261 && bus.regs[0]==0x46DF);
  }
  for (int r : {0xFE, 0xFF, 0x00}) {
    Ina226 meter;
    Bus bus;
    bus.bad = r;
    meter.poll(bus, 0, false);
    assert(meter.state() == State::IoError && bus.writes == (r == 0));
  }
  Bus bus;
  Ina226 meter;
  bus.reject_write = true;
  meter.poll(bus, 0, false);
  assert(meter.state() == State::IoError);
  bus.reject_write = false;
  bus.ignore_write = true;
  meter.poll(bus, 2000, false);
  assert(meter.state() == State::ConfigError && !meter.fresh(2000));
}

static void checkFailure() {
  for (int r : {0, 1, 2, 6}) {
    Bus bus;
    Ina226 meter;
    meter.poll(bus, 0, false);
    bus.sample(meter, 100);
    bus.bad = r;
    for (int i = 2; i <= 4; ++i) bus.sample(meter, i * 100, true);
    const auto f = meter.frame(400, 11888);
    assert(!f.valid && f.mv == 11888 && f.centi_a == -1 && f.mah == -1 && f.hectojoules == -1);
    assert(f.deci_a == 0 && f.discharge_a == 0 && meter.errors() == 3);
    const int before = bus.reads;
    bus.bad = -1;
    meter.poll(bus, 2800, true);
    assert(bus.reads == before);
    meter.poll(bus, 2900, false);
    bus.sample(meter, 3000);
    assert(meter.fresh(3000) && meter.mah() == 0 && bus.writes == 2);
  }
  Bus bus;
  Ina226 meter;
  meter.poll(bus, 0, false);
  bus.sample(meter, 100);
  meter.poll(bus, 200, false);
  assert(meter.state()==State::Online && meter.fresh(200) && meter.pending()==1 && meter.samples()==1);
  meter.poll(bus,351,false);
  assert(meter.state()==State::NotReady && !meter.fresh(351));
  bus.regs[6] = 12;
  meter.poll(bus, 370, false);
  assert(meter.state() == State::Overflow);
  bus.sample(meter, 400);
  assert(meter.mah() == 0 && meter.samples() == 2);
  bus.regs[0] = 0x4127;
  bus.sample(meter, 500, true);
  assert(meter.state() == State::ConfigError && !meter.fresh(500));
  meter.poll(bus, 3000, true);
  assert(bus.writes == 1);
  meter.poll(bus, 3100, false);
  assert(bus.writes == 2);
}

static void checkUnits() {
  Bus bus;
  Ina226 meter;
  const uint32_t start = UINT32_MAX - 145;
  meter.poll(bus, start, false);
  for (uint32_t i = 1; i <= 361; ++i) bus.sample(meter, start + i * 100, true);
  // 10 A、12 V 放电 36 s，100 mAh、1.2 Wh。中途 millis() 回绕。
  const uint32_t now = start + 36100;
  assert(meter.amps() == 10 && std::abs(meter.watts() - 120) < 0.00002f && meter.samples() == 361);
  assert(std::abs(meter.mah() - 100) < 1e-6 && std::abs(meter.wh() - 1.2) < 1e-6);
  auto f = meter.frame(now, 11500);
  assert(f.valid && f.mv == 12000 && f.centi_a == 1000 && f.deci_a == 100);
  assert(f.mah == 100 && f.hectojoules == 43);
  const auto crsf = bfs::crsf::batteryPayload(f.mv, f.deci_a, f.mah, 0);
  assert((crsf == std::array<uint8_t, 8>{0,120,0,100,0,0,100,0}));
  SerialCapture serial;
  AnoComProtocol ano(&serial);
  ano.sendVoltCurr(f.mv / 1000.f, f.discharge_a, 1, 2, 0);
  assert(serial.out.size() == 18 && serial.out[3] == 0x0D);
  assert(serial.out[6] == 0xB0 && serial.out[7] == 4 && serial.out[8] == 0xE8 && serial.out[9] == 3);
  mavlink_message_t msg{};
  uint16_t volts[10] = {f.mv}, ext[4]{};
  mavlink_msg_battery_status_pack(1, 1, &msg, 0, 1, 3, INT16_MAX, volts, f.centi_a,
                                  f.mah, f.hectojoules, -1, 0, 0, ext, 0, 0);
  mavlink_battery_status_t decoded{};
  mavlink_msg_battery_status_decode(&msg, &decoded);
  assert(decoded.voltages[0] == 12000 && decoded.current_battery == 1000);
  assert(decoded.current_consumed == 100 && decoded.energy_consumed == 43);
  assert(meter.fresh(now + 250) && meter.frame(now + 251, 11000).mv == 11000);
  bus.regs[1] = uint16_t(-1200);
  bus.sample(meter, now + 500);
  f = meter.frame(now + 500, 11000);
  assert(meter.amps() == -10 && std::abs(meter.watts() + 120) < 0.00002f && f.deci_a == 0 && f.centi_a == 0);
  assert(std::abs(meter.mah() - 100) < 1e-6);
  bus.regs[1] = 14400;
  bus.regs[2] = 26880;
  bus.sample(meter, now + 600);
  assert(meter.amps() == 120 && meter.millivolts() == 33600);
  bus.regs[2] = 28801;
  bus.sample(meter, now + 700);
  assert(meter.state() == State::Range);
  bus.regs[2] = 0;
  bus.sample(meter, now + 800);
  assert(!meter.fresh(now + 800) && meter.state() == State::NoBusVoltage);
  const auto prior = meter.mah();
  const auto conversions = meter.conversions();
  const auto errors = meter.errors();
  bus.regs[1] = 0xffff;
  bus.regs[2] = 1;
  for (uint32_t i = 9; i <= 18; ++i) bus.sample(meter, now + i * 100);
  assert(meter.conversions() == conversions + 10 && meter.errors() == errors);
  assert(meter.rawShunt() == -1 && meter.rawBus() == 1 && meter.frame(now + 1800, 12345).mv == 12345);
  bus.regs[2] = 9600;
  bus.sample(meter, now + 1900);
  assert(meter.fresh(now + 1900) && bus.writes == 1 && meter.mah() == prior);
  bus.regs[1] = 0x8000;
  bus.sample(meter, now + 2000);
  assert(meter.state() == State::Range);
}

static void checkProfiles() {
  Bus bus;
  Ina226 meter;
  using P=Ina226::Profile;
  assert(!meter.select(P::Smooth,true));
  assert(meter.periodUs()==75264 && meter.select(P::Smooth,false));
  meter.poll(bus,0,false);
  assert(bus.regs[0]==0x48DF && meter.periodUs()==150528);
  meter.poll(bus,100,false);
  bus.sample(meter,200);
  meter.poll(bus,300,false);
  assert(meter.pending()==2 && meter.fresh(300) && meter.age(300)==100 && meter.mah()==0);
  bus.sample(meter,400);
  const double before=meter.mah();
  assert(std::abs(before-10.0/18.0)<1e-6 && meter.errors()==0);
  assert(meter.select(P::Fast,false) && !meter.fresh(401));
  meter.poll(bus,500,false);
  assert(bus.regs[0]==0x4327 && meter.periodUs()==8800);
  bus.sample(meter,600);
  assert(meter.fresh(600) && meter.mah()==before);
  for (unsigned t=900;t<=1100;t+=100) meter.poll(bus,t,false);
  assert(meter.state()==State::NotReady && meter.errors()==3);
  meter.poll(bus,3100,false);
  assert(meter.state()==State::Converting && bus.regs[0]==0x4327);

  // Control 档：N4 × (588+588) µs = 4.704 ms（212.6 Hz 转换上限），给 200 Hz 任务用。
  Ina226 control(P::Control);
  Bus control_bus;
  assert(control.profile()==P::Control && control.periodUs()==4704);
  control.poll(control_bus,0,false);
  assert(control_bus.regs[0]==0x42DF && control.state()==State::Converting);
  control_bus.sample(control,5);
  assert(control.state()==State::Online && control.samples()==1);
  control_bus.sample(control,10);
  assert(control.samples()==2 && control.state()==State::Online);
  assert(control.select(P::Normal,false) && control.periodUs()==75264);
}

int main() {
  checkProfiles();
  checkIdentity();
  checkFailure();
  checkUnits();
  std::puts("FlyingRC INA226: identity, recovery, timing, scaling, integration and telemetry PASS");
}
