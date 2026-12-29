// 双通道单次触发，配置写入启动第一轮。读取完成以后再触发下一轮。
#include <Wire.h>
#include <UniINA226.h>
#include <UniINA226Wire.h>
using namespace uni226;
Device meter;
WireBus<TwoWire> bus(Wire);
Config cfg(Average::N4,Time::Us1100,Time::Us1100,Mode::BothOnce);
bool waiting=false;
uint32_t started=0,lastCheck=0;
void setup() {
  Serial.begin(115200);
  Wire.begin(); Wire.setClock(400000);
}
void loop() {
  const uint32_t now=micros();
  uint16_t maker,die,actual;
  if (!waiting) {
    if (now-started<1000000UL) return;
    started=now;
    waiting=meter.identify(bus,maker,die)==Result::Ok && meter.configure(bus,cfg,actual)==Result::Ok;
    if (!waiting) Serial.println("Device unavailable");
    return;
  }
  if (now-started<cfg.periodUs() || now-lastCheck<500U) return;
  lastCheck=now;
  Sample sample;
  Status status;
  Result r=meter.readNew(bus,cfg,Scale(0.0003),sample,status,actual);
  if (r==Result::Pending && now-started<30000U) return;
  if (r!=Result::Ok) { waiting=false; Serial.println("Timeout or invalid sample"); return; }
  Serial.println(sample.amps,4);
  waiting=meter.trigger(bus,cfg)==Result::Ok;
  started=micros();
}
