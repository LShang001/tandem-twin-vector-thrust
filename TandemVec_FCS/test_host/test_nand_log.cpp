/**
 * @file test_nand_log.cpp
 * @module 宿主/机载日志
 * @brief 运行生产日志层，模拟 SPI 异步完成、坏块、编程失败和跨圈重启。
 * @details 每次服务只允许发起或检查一个事务。检查前不释放 RAM 数据。
 * @frame N/A
 * @units 时间 us、页 2048 B
 */
#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <map>
#include "W25N01GV_log.h"

uint32_t g_sil_time_us;
using Page = std::array<uint8_t, W25N01GV_PAGE_SIZE>;
static std::map<unsigned, Page> nand;
static Page cache;
static bool latched, stuck, failErase, failWrite, armedTransfer;
static unsigned status, waitTicks, transfers, eraseCount;
static SPIClass spi;
W25N01GV::W25N01GV(SPIClass &s, uint8_t cs) : _bus(s), _cs(cs), _present(true) {}
bool W25N01GV::readSpare(uint32_t page, uint8_t *buf, uint16_t len) {
  memset(buf, page == 64 ? 0 : 0xff, len); return true;
}
bool W25N01GV::pageRead(uint32_t page, uint8_t *buf, uint16_t len) {
  assert(!armedTransfer && page < W25N01GV_TOTAL_PAGES);
  if (nand.count(page)) memcpy(buf, nand[page].data(), len);
  else memset(buf, 0xff, len);
  return true;
}
bool W25N01GV::eraseBlock(uint32_t page) {
  assert(page % 64 == 0 && page != 64 && page < W25N01GV_TOTAL_PAGES);
  ++eraseCount;
  nand.erase(nand.lower_bound(page), nand.lower_bound(page + 64));
  return true;
}
bool W25N01GV::startTransfer(const uint8_t *data, uint16_t len) {
  assert(!armedTransfer); armedTransfer = true; ++transfers;
  const unsigned addr = len == 4 ? data[2] * 256U + data[3] : 0;
  switch (data[0]) {
    case 6: assert(len == 1); latched = true; break;
    case 0xd8:
      assert(latched && len == 4); latched = false;
      if (!failErase) eraseBlock(addr);
      status = failErase ? 4 : 0; failErase = false; waitTicks = 3; break;
    case 2:
      assert(latched && len == 2051); memcpy(cache.data(), data + 3, 2048); break;
    case 0x10:
      assert(latched && len == 4 && !nand.count(addr)); latched = false;
      if (!failWrite) nand[addr] = cache;
      status = failWrite ? 8 : 0; failWrite = false; waitTicks = 2; break;
    case 5: assert(len == 3 && data[1] == 0xc0); break;
    default: assert(false);
  }
  return true;
}
void W25N01GV::abortTransfer() { armedTransfer = false; }
W25N01GV::Transfer W25N01GV::pollTransfer(uint8_t &value) {
  assert(armedTransfer); ++transfers;
  if (stuck) return Transfer::Pending;
  armedTransfer = false;
  value = latched ? 2 : (waitTicks ? 1 : status);
  if (waitTicks) --waitTicks;
  return Transfer::Done;
}
static const char *names() { return "t_ms,roll_deg,pitch_deg,heading_deg,gyro_x_dps,gyro_y_dps,gyro_z_dps,tvc1_deg,tvc2_deg,dw,rc_throttle,target_roll_deg,target_pitch_deg,alt_fu_m,vel_n_ms,vel_e_ms,vel_up_ms,flight_mode,bat_voltage_v,imu_flags,armed"; }
static void step(W25N01GVLog &log) {
  transfers = 0; g_sil_time_us += 50;
  log.logService(); assert(transfers <= 1);
}
static void drain(W25N01GVLog &log) {
  unsigned limit = 15000;
  while (log.pending()) { assert(limit--); step(log); }
  assert(!armedTransfer);
}
static void samples(W25N01GVLog &log, int n) {
  float values[W25N01GV_LOG_CHANNELS] = {};
  for (int i = 0; i < n; ++i) {
    g_sil_time_us += 5000; values[0] = millis(); values[12] = float(i);
    assert(log.logPush(values)); drain(log);
  }
}
int main(int argc, char **argv) {
  W25N01GV chip(spi, 0);
  nand[0][0] = 0xaa; nand[0][1] = 0x55; // v2 旧块不得被回收
  W25N01GVLog log(chip); log.setSegmentNameProvider(names);
  assert(log.begin() && log.badBlocks() == 1 && !eraseCount);
  assert(log.startFlight()); samples(log, 64); log.endFlight(); drain(log);
  assert(log.written() == 64 && !log.dropped() && !log.busy() && log.lastBlock() == 2);
  if (argc == 2) {
    FILE *fp = fopen(argv[1], "wb"); assert(fp);
    for (unsigned i = 128; i < 132; ++i) assert(fwrite(nand.at(i).data(), 1, 2048, fp) == 2048);
    fclose(fp);
  }
  // 连续写跨过 64 页边界，两次使用同一物理块前必须有擦除。
  assert(log.startFlight()); samples(log, 1200); log.endFlight(); drain(log);
  assert(log.written() == 1264 && log.generation() == 3);
  for (int i = 0; i < 1020; ++i) {
    assert(log.startFlight()); samples(log, 1); log.endFlight(); drain(log);
  }
  assert(log.lastBlock() == 2 && log.generation() == 1023 && nand.at(0)[0] == 0xaa);
  W25N01GVLog restored(chip); restored.setSegmentNameProvider(names);
  assert(restored.begin() && restored.lastBlock() == 2 && restored.segment() == 1022);
  assert(restored.startFlight()); samples(restored, 8); restored.endFlight();
  failErase = failWrite = true;
  while (restored.errors() < 2) {
    assert(restored.pending() && !restored.written() && restored.buffered() == 9); step(restored);
  }
  drain(restored);
  assert(restored.written() == 8 && restored.dropped() == 0 && restored.pagesWritten() == 1);
  assert(restored.startFlight()); samples(restored, 25); // 不写 E 帧，模拟断电
  W25N01GVLog restart(chip); restart.setSegmentNameProvider(names);
  assert(restart.begin() && restart.segment() == restored.segment());
  assert(restart.startFlight()); samples(restart, 2); restart.endFlight();
  assert(restart.startFlight()); samples(restart, 3); restart.endFlight(); drain(restart);
  assert(restart.written() == 5 && restart.pagesWritten() == 2);
  // 持续忙只能丢日志，不能在一次调用中等待，也不把未写入的帧计为已写。
  assert(restart.startFlight()); stuck = true;
  float vals[W25N01GV_LOG_CHANNELS] = {};
  for (int i = 0; i < 100; ++i) restart.logPush(vals);
  assert(restart.dropped() == 5); restart.endFlight(); drain(restart);
  assert(!restart.ready() && restart.errors() == 1 && restart.dropped() == 100 && restart.written() == 5);
  puts("NAND log: wrap, restart, bad blocks, erase/program retry, timeout and drop accounting PASS");
}
