/**
 * @file UniINA226Wire.h
 * @module 独立库/Arduino Wire 适配器
 * @brief 对外部初始化的 Wire 实例进行两字节寄存器访问。
 * @details 总线频率和超时由调用方配置。短读与发送失败均返回 false。
 * @theory N/A
 * @frame N/A
 * @units 地址为 7 位，数据为高字节在前
 */
#pragma once
#include <stddef.h>
#include <stdint.h>
namespace uni226 {
template<class WireType> class WireBus {
 public:
  explicit WireBus(WireType &wire) : wire_(wire) {}
  bool read(uint8_t address,uint8_t reg,uint8_t *bytes) {
    wire_.beginTransmission(address);
    if (wire_.write(reg)!=1) { wire_.endTransmission(); return false; }
    if (wire_.endTransmission(false)!=0 || wire_.requestFrom(address,uint8_t(2))!=2) return false;
    const int high=wire_.read(),low=wire_.read();
    if (high<0 || low<0) return false;
    bytes[0]=uint8_t(high); bytes[1]=uint8_t(low);
    return true;
  }
  bool write(uint8_t address,uint8_t reg,const uint8_t *bytes) {
    wire_.beginTransmission(address);
    const bool ok=wire_.write(reg)==1 && wire_.write(bytes,2)==2;
    return wire_.endTransmission()==0 && ok;
  }
 private:
  WireType &wire_;
};
} // namespace uni226
