/**
 * @file test_portable.cpp
 * @module INA226 独立库/宿主测试
 * @brief 核对时序表、单次和连续转换、量程、标定以及告警位。
 * @details 独立 C++11 大端寄存器模型，模拟短读、复位与溢出。
 * @theory 欧姆定律
 * @ref TI INA226 SBOS547C §7
 * @frame N/A
 * @units µs、V、A、W
 */
#include <UniINA226.h>
#include <UniINA226Wire.h>
#include <cassert>
#include <cstdio>
using namespace uni226;

struct Registers {
  uint16_t r[256] = {};
  unsigned n=0;
  bool read(uint8_t addr,uint8_t reg,uint8_t *p) {
    assert(addr==0x4f); ++n;
    p[0]=uint8_t(r[reg]>>8); p[1]=uint8_t(r[reg]);
    if (reg==6) r[reg]&=0xffe7;
    return true;
  }
  bool write(uint8_t addr,uint8_t reg,const uint8_t *p) {
    assert(addr==0x4f); ++n;
    r[reg]=uint16_t((uint16_t(p[0])<<8)|p[1]);
    return true;
  }
};

struct FakeWire {
  uint8_t len=2;
  bool stop=false;
  int counter=0;
  void beginTransmission(uint8_t address) { assert(address==0x40); }
  int endTransmission(bool s=true) { stop=s; return 0; }
  size_t write(uint8_t reg) { assert(reg==1); return 1; }
  size_t write(const uint8_t *v,size_t n) { assert(v[0]==0xab && v[1]==0xcd); return n; }
  int requestFrom(uint8_t,uint8_t n) { assert(!stop && n==2); return len; }
  int read() { return counter++ ? 0xcd : 0xab; }
};

int main() {
  const unsigned times[]={140,204,332,588,1100,2116,4156,8244};
  const unsigned count[]={1,4,16,64,128,256,512,1024};
  unsigned checked=0;
  for (unsigned a=0;a<8;++a) for (unsigned v=0;v<8;++v)
    for (unsigned s=0;s<8;++s) for (unsigned m=0;m<8;++m) {
      Config c{Average(a),Time(v),Time(s),Mode(m)};
      if (m==4) { assert(!c.valid()); continue; }
      assert(c.valid() && c.word()==0x4000+a*512+v*64+s*8+m);
      assert(c.periodUs()==count[a]*((m&1?times[s]:0)+(m&2?times[v]:0)));
      ++checked;
    }
  assert(Config().word()==0x4127 && checked==3584);
  Registers b;
  const Device dev(0x4f);
  uint16_t cfg,mid,did;
  assert(Device(0x50).identify(b,mid,did)==Result::Invalid && b.n==0);
  b.r[0xfe]=0x5449; b.r[0xff]=0x2261;
  assert(dev.identify(b,mid,did)==Result::Ok);
  Config c;
  c.mode=Mode::BothOnce;
  assert(dev.trigger(b,c)==Result::Ok && b.r[0]==0x4123);
  assert(dev.trigger(b,Config())==Result::Invalid);
  Sample x;
  Status status;
  const Scale scale(0.001,2.5,2);
  b.r[6]=24; b.r[1]=uint16_t(-399); b.r[2]=28800;
  assert(dev.readNew(b,c,scale,x,status,cfg)==Result::Ok && status.alarm());
  assert(fabs(x.amps+2)<1e-5 && x.volts==36 && fabs(x.watts+72)<1e-4);
  assert(dev.readNew(b,c,scale,x,status,cfg)==Result::Pending && x.volts==36);
  c.mode=Mode::BusContinuous;
  assert(dev.configure(b,c,cfg)==Result::Ok);
  b.r[6]=8;
  assert(dev.readNew(b,c,Scale(0),x,status,cfg)==Result::Ok && !x.hasCurrent && x.hasVoltage);
  c.mode=Mode::ShuntContinuous;
  assert(dev.configure(b,c,cfg)==Result::Ok);
  b.r[6]=8;
  assert(dev.readNew(b,c,Scale(NAN),x,status,cfg)==Result::Invalid);
  assert(dev.readNew(b,c,scale,x,status,cfg)==Result::Ok && x.hasCurrent && !x.hasVoltage);
  b.r[1]=0x7fff; b.r[6]=8;
  assert(dev.readNew(b,c,scale,x,status,cfg)==Result::Range && x.rawShunt==-399);
  c.mode=Mode::Off;
  assert(dev.configure(b,c,cfg)==Result::Ok && dev.readNew(b,c,scale,x,status,cfg)==Result::Inactive);
  Calibration k;
  assert(Calibration::calculate(0.0003f,120,k)==Result::Ok && k.reg==4660);
  assert(Calibration::calculate(0.0003f,300,k)==Result::Invalid);
  assert(Calibration::calculate(0.01f,1,k)==Result::Ok);
  assert(dev.setCalibration(b,k)==Result::Ok && b.r[5]==k.reg);
  float amps=0,watts=0;
  b.r[4]=uint16_t(-10); b.r[3]=4;
  assert(dev.chipPower(b,k,amps,watts)==Result::Ok && amps==-10*k.ampLsb && watts==4*k.wattLsb());
  b.r[6]=4; assert(dev.chipPower(b,k,amps,watts)==Result::Overflow);
  b.r[6]=0; b.r[5]=0; assert(dev.chipPower(b,k,amps,watts)==Result::Mismatch);
  assert(dev.setAlert(b,Alert::BusHigh,10000,true,true,true)==Result::Ok && b.r[6]==0x2403 && b.r[7]==10000);
  assert(dev.setAlert(b,Alert(0xc000),1)==Result::Invalid && b.r[6]==0x2403);
  assert(dev.setAlert(b,Alert::Disabled,0)==Result::Ok && b.r[6]==0);
  assert(dev.reset(b)==Result::Ok && b.r[0]==0x8000);
  FakeWire w; WireBus<FakeWire> wire(w);
  uint8_t data[2]={};
  assert(wire.read(0x40,1,data) && data[0]==0xab && data[1]==0xcd);
  assert(wire.write(0x40,1,data) && w.stop);
  w.len=1; assert(!wire.read(0x40,1,data));
  std::printf("UniINA226 PASS: %u timing combinations, registers, alerts, scaling, Wire\n",checked);
}
