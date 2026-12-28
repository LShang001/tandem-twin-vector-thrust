/**
 * @file W25N01GV_log.h
 * @module 飞控/板载飞行记录
 * @brief 记录任务写 RAM，主循环分步提交 SPI NAND。
 * @details 每个擦除块只属于一个架次。页头含 32 位代次和架次号，块首保留
 *          兼容 GCS 的 S 帧，每个采样独立使用 I 帧。重启总是另开新块。
 * @frame N/A（按通道名原样存储）
 * @units 时间 ms，页号为芯片绝对页号
 */
#pragma once
#include "W25N01GV.h"

#define W25N01GV_LOG_CHNAME_MAX 224
#define W25N01GV_LOG_CHANNELS 22
#define W25N01GV_LOG_PAYLOAD (4 * W25N01GV_LOG_CHANNELS)
#define W25N01GV_LOG_SFRAME_MAX 236
#define W25N01GV_LOG_IFRAME_SIZE (11 + W25N01GV_LOG_PAYLOAD)
#define W25N01GV_LOG_EFRAME_SIZE 15
#define W25N01GV_LOG_MAX_FRAMES 96

class W25N01GVLog {
public:
  explicit W25N01GVLog(W25N01GV &flash) : _flash(flash) {}
  bool begin();
  bool format();
  bool debugReadPage(uint32_t page, uint8_t *buf, uint16_t len);
  using SegmentNameProvider = const char *(*)();
  void setSegmentNameProvider(SegmentNameProvider p) { _names = p; }
  bool startFlight();
  bool logPush(const float *values);
  void endFlight();
  void logService();
  bool pending() const { return _state != State::Idle || _queuedEnd || _count >= Rows; }
  bool busy() const { return _active || _count || _state != State::Idle; }
  bool ready() const { return _ready; }
  bool enabled() const { return _enabled; }
  void enable(bool enable) { if (!busy()) _enabled = enable; }
  uint16_t buffered() const { return _count; }
  uint32_t written() const { return _written; }
  uint32_t dropped() const { return _dropped; }
  uint32_t pagesWritten() const { return _pages; }
  uint32_t errors() const { return _errors; }
  uint16_t badBlocks() const { return _bad; }
  uint32_t cursorPage() const { return _page; }
  uint32_t segment() const { return _flight; }
  uint32_t generation() const { return _generation; }
  struct Block { uint32_t generation, flight, startMs; };
  const Block &block(uint16_t index) const { return _blocks[index]; }
  uint16_t lastBlock() const { return _last; }
  static constexpr uint16_t NoBlock = W25N01GV_BLOCK_COUNT;
  static constexpr uint32_t Reserved = 0xffffffffU;

private:
  static constexpr uint16_t Rows = 18, Header = 24;
  // prepare() 的 Rows 包括结束帧。满页时 E 帧单独占下一页。
  static_assert(W25N01GV_LOG_EFRAME_SIZE <= W25N01GV_LOG_IFRAME_SIZE, "end frame exceeds slot");
  static_assert(Header + W25N01GV_LOG_SFRAME_MAX + Rows * W25N01GV_LOG_IFRAME_SIZE
                <= W25N01GV_PAGE_SIZE, "NAND page overflow");
  enum class State : uint8_t { Idle, Choose, Prepare, WriteEnable, CheckLatch, Erase, ErasePoll,
                               Load, Program, ProgramPoll };
  struct Row {
    uint32_t flight, startMs;
    uint8_t size;
    uint8_t bytes[W25N01GV_LOG_IFRAME_SIZE];
  };
  W25N01GV &_flash;
  SegmentNameProvider _names = nullptr;
  Block _blocks[W25N01GV_BLOCK_COUNT] = {};
  uint8_t _retired[W25N01GV_BLOCK_COUNT / 8] = {};
  Row _ring[W25N01GV_LOG_MAX_FRAMES] = {};
  // DMA 缓冲独占完整 32 字节缓存行，前 3 字节是 02 00 00。
  alignas(32) uint8_t _tx[W25N01GV_PAGE_SIZE + 32];
  uint32_t _generation = 0, _flight = 0, _start = 0, _samples = 0, _page = 0;
  uint32_t _written = 0, _dropped = 0, _pages = 0, _errors = 0, _deadlineStart = 0;
  uint16_t _tail = 0, _count = 0, _queuedEnd = 0, _bad = 0;
  uint16_t _last = NoBlock, _candidate = NoBlock, _scan = 0, _staged = 0;
  uint8_t _retries = 0;
  State _state = State::Idle;
  bool _enabled = true, _ready = false, _active = false, _inFlight = false;
  bool _first = false, _ending = false, _eraseNeeded = false;
  Row &at(uint16_t offset) { return _ring[(_tail + offset) % W25N01GV_LOG_MAX_FRAMES]; }
  void prepare();
  void commit();
  void fail();
  void retryBlock();
};
