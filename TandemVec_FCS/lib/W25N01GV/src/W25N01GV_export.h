/**
 * @file W25N01GV_export.h
 * @module 飞控/板载日志导出
 * @brief 在主循环空闲窗口分步读页，串口背压时立即让出。
 * @details 调用方每次检查上锁、DBG 所有权和日志写入状态。读错或超时中止，
 *          不补零、不跳页，接收端用批次长度和逐帧 CRC 判失败。
 * @ref W25N01GV 数据手册 Page Data Read / Read Data / Status Register-3
 * @frame N/A
 * @units 时间 ms、列偏移 B
 */
#pragma once
#include "W25N01GV.h"

class W25N01GVExport {
public:
  bool pending() const { return _state != State::Idle; }
  void cancel() { _state = State::Idle; }
  bool begin(uint32_t page, uint32_t count) {
    if (pending() || !count || page >= W25N01GV_TOTAL_PAGES || count > W25N01GV_TOTAL_PAGES - page)
      return false;
    _page = page; _stop = page + count; _last = millis(); _state = State::Check;
    return true;
  }

  template<class Port>
  void step(W25N01GV &chip, Port &port) {
    if (!pending()) return;
    if (millis() - _last > 100U) { cancel(); return; }
    switch (_state) {
      case State::Check:
        if (!(chip.readStatus() & W25N_SR3_BUSY)) _state = State::Load;
        break;
      case State::Load:
        if (!chip.requestPage(_page)) { cancel(); return; }
        _state = State::Poll;
        break;
      case State::Poll: {
        const uint8_t sr = chip.readStatus();
        if (sr & W25N_SR3_BUSY) return;
        if (((sr & W25N_SR3_ECC_MASK) >> W25N_SR3_ECC_SHIFT) >= W25N_SR3_ECC_UNCORRECTABLE) {
          cancel(); return;
        }
        _column = 0; _state = State::Send;
        break;
      }
      case State::Send: {
        constexpr uint16_t chunk = 32;
        static_assert(W25N01GV_PAGE_SIZE % chunk == 0, "NAND slice must divide one page");
        if (port.availableForWrite() < chunk + 2) return;
        uint8_t data[chunk];
        if (!chip.readCacheSlice(_column, data, chunk) || port.write(data, chunk) != chunk) {
          cancel(); return;
        }
        _last = millis(); _column += chunk;
        if (_column == W25N01GV_PAGE_SIZE) {
          if (++_page < _stop) _state = State::Load;
          else { cancel(); port.println(); }
        }
        break;
      }
      case State::Idle: break;
    }
  }

private:
  enum class State : uint8_t { Idle, Check, Load, Poll, Send };
  State _state = State::Idle;
  uint32_t _page = 0, _stop = 0, _last = 0;
  uint16_t _column = 0;
};
