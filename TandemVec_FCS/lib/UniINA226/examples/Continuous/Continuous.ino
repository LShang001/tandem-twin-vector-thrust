// FlyingRC 0m30，连续双通道。按实际模块修改阻值及地址，电平确认后再接线。
#include <Wire.h>
#include <UniINA226.h>
#include <UniINA226Wire.h>
using namespace uni226;
WireBus<TwoWire> bus(Wire);
Device meter(0x40);
Config cfg(Average::N64,Time::Us588,Time::Us588);
Scale scale(0.0003);
uint32_t lastPoll=0, lastGood=0;
bool online=false;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
}

void loop() {
  const uint32_t now=millis();
  if (now-lastPoll < (online ? 100U : 1000U)) return;
  lastPoll=now;
  uint16_t maker,die,actual;
  if (!online) {
    online=meter.identify(bus,maker,die)==Result::Ok && meter.configure(bus,cfg,actual)==Result::Ok;
    if (!online) Serial.println("Check power, address and chip ID");
    lastGood=now;
    return;
  }
  Sample sample;
  Status flags;
  const auto result=meter.readNew(bus,cfg,scale,sample,flags,actual);
  if (result==Result::Pending && now-lastGood<300U) return;
  if (result!=Result::Ok) { online=false; Serial.println("Sample unavailable"); return; }
  lastGood=now;
  Serial.print(sample.volts,4); Serial.print(" V  ");
  Serial.print(sample.amps,4); Serial.print(" A  ");
  Serial.print(sample.watts,4); Serial.println(" W");
}
