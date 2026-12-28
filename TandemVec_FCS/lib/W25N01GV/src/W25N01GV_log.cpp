/**
 * @file W25N01GV_log.cpp
 * @module 飞控/板载飞行记录
 * @brief 按代次回收 NAND 擦除块，异步提交独立可解码的数据页。
 * @details 启动只读块首。飞行时每次服务至多处理一笔 SPI 完成事件、一页组装
 *          或 16 个候选块。写成功再出队，故障保留重试或显式计丢失。
 * @frame N/A
 * @units 页 2048 B，时间 ms
 */
#include "W25N01GV_log.h"
#include <cstring>
#ifndef BFS_DISABLE_IWDG
void kickIwdg();
#endif

namespace {
constexpr uint32_t BlockPages = W25N01GV_PAGES_PER_BLOCK;
constexpr uint32_t Tag = 0x334c4755; // 小端 UGL3
// @brief 兼容 GCS 的 CRC16-CCITT-FALSE，初值 FFFF，多项式 1021。
uint16_t crc16(const uint8_t *src, uint16_t len) {
  uint16_t crc = 0xffff;
  for (uint16_t i = 0; i < len; ++i) {
    uint8_t x = (crc >> 8) ^ src[i];
    x ^= x >> 4;
    crc = (crc << 8) ^ (uint16_t(x) << 12) ^ (uint16_t(x) << 5) ^ x;
  }
  return crc;
}
// 按小端原样拷贝，避免在非对齐地址解引用整数、浮点指针。
void put32(uint8_t *dst, uint32_t value) { memcpy(dst, &value, 4); }
void put16(uint8_t *dst, uint16_t value) { memcpy(dst, &value, 2); }
uint32_t get32(const uint8_t *src) { uint32_t n; memcpy(&n, src, 4); return n; }
uint16_t get16(const uint8_t *src) { uint16_t n; memcpy(&n, src, 2); return n; }
void prefix(uint8_t *p, uint8_t type, uint16_t id, uint32_t time) {
  p[0] = 0xaa; p[1] = 0x55; p[2] = type;
  put16(p + 3, id); put32(p + 5, time);
}
void seal(uint8_t *p, uint16_t n) { put16(p + n - 2, crc16(p, n - 2)); }
}

// @brief 启动扫描不擦写。跳过厂坏块、非本格式和断电损坏的块，保护 v2 历史记录。
bool W25N01GVLog::begin() {
  if (busy() || !_flash.isPresent()) return false;
  _ready = false;
  _last = NoBlock; _generation = _flight = _bad = _page = 0;
  _retries = 0;
  memset(_retired, 0, sizeof _retired);
  const uint32_t since = millis();
  uint16_t usable = 0;
  for (uint16_t b = 0; b < NoBlock; ++b) {
    if (millis() - since > 2000U) return false;
    const uint32_t page = b * BlockPages;
    auto &block = _blocks[b];
    block = {0, Reserved, 0};
    uint8_t spare[2], h[Header];
    if (!_flash.readSpare(page, spare, sizeof spare) || spare[0] != 0xff ||
        !_flash.pageRead(page, h, sizeof h)) { ++_bad; continue; }
    bool blank = true;
    for (uint8_t value : h) blank &= value == 0xff;
    if (blank) {
      block = {};
    } else {
      if (get32(h) != Tag || crc16(h, 22) != get16(h + 22) || get16(h + 16) != page ||
          !get32(h + 4) || !get32(h + 8) || get32(h + 8) == Reserved) continue;
      block = {get32(h + 4), get32(h + 8), get32(h + 12)};
      if (_last == NoBlock || block.generation > _generation) {
        _last = b; _generation = block.generation; _flight = block.flight;
      }
    }
    ++usable;
  }
  if (_last != NoBlock) _page = ((_last + 1) % NoBlock) * BlockPages;
  _ready = usable >= 2;
  return _ready;
}

// @brief 与物理块号分开编号，同一次飞行可以跨块、跨环尾。
bool W25N01GVLog::startFlight() {
  if (!_ready || !_enabled || _active || !_names || _flight >= Reserved - 1) return false;
  ++_flight; _start = millis(); _samples = 0; _active = true;
  return true;
}

// @brief 固定开销入队，预留一个槽给 E 帧。序号在丢帧时仍增加，便于判读间断。
bool W25N01GVLog::logPush(const float *values) {
  if (!_active) return false;
  const uint32_t seq = _samples++;
  if (_count >= W25N01GV_LOG_MAX_FRAMES - 1) { ++_dropped; return false; }
  Row &r = at(_count++);
  r.flight = _flight; r.startMs = _start; r.size = W25N01GV_LOG_IFRAME_SIZE;
  prefix(r.bytes, 'I', uint16_t(seq), millis());
  memcpy(r.bytes + 9, values, W25N01GV_LOG_PAYLOAD);
  seal(r.bytes, r.size);
  return true;
}

// @brief 结束标记跟随同一队列，促使不足一页的尾部立即刷出。
void W25N01GVLog::endFlight() {
  if (!_active) return;
  _active = false;
  if (_count == W25N01GV_LOG_MAX_FRAMES) { ++_errors; return; }
  Row &r = at(_count++);
  r.flight = _flight; r.startMs = _start; r.size = W25N01GV_LOG_EFRAME_SIZE;
  prefix(r.bytes, 'E', uint16_t(_flight), millis() - _start);
  put32(r.bytes + 9, _samples);
  seal(r.bytes, r.size);
  ++_queuedEnd;
}

// @brief 仅构造快照，不移动队尾。每块第一页可独立导出，损坏一帧不污染相邻帧。
void W25N01GVLog::prepare() {
  const auto &head = at(0);
  _tx[0] = W25N_CMD_PROG_DATA_LOAD; _tx[1] = _tx[2] = 0;
  auto *page = _tx + 3;
  memset(page, 0xff, W25N01GV_PAGE_SIZE);
  put32(page, Tag); put32(page + 4, _generation + (_first ? 1 : 0));
  put32(page + 8, head.flight); put32(page + 12, head.startMs);
  put16(page + 16, uint16_t(_page));
  uint16_t used = Header;
  if (_first) {
    uint8_t *s = page + used;
    memset(s, 0, W25N01GV_LOG_SFRAME_MAX);
    prefix(s, 'S', uint16_t(head.flight), head.startMs);
    const char *names = _names();
    if (!names || strlen(names) > W25N01GV_LOG_CHNAME_MAX) { fail(); return; }
    memcpy(s + 9, names, strlen(names));
    seal(s, W25N01GV_LOG_SFRAME_MAX); used += W25N01GV_LOG_SFRAME_MAX;
  }
  _ending = false; _staged = 0;
  while (_staged < _count && _staged < Rows) {
    const Row &r = at(_staged);
    if (r.flight != head.flight) break;
    memcpy(page + used, r.bytes, r.size); used += r.size; ++_staged;
    if (r.bytes[2] == 'E') { _ending = true; break; }
  }
  put16(page + 18, used); page[20] = _ending; page[21] = W25N01GV_LOG_CHANNELS;
  seal(page, Header);
  _state = State::WriteEnable;
}

// @brief 只在 BUSY 清零且 P-FAIL 为零时提交。新块代次以实际落盘为准。
void W25N01GVLog::commit() {
  _retries = 0;
  if (_first) {
    _last = _candidate;
    _blocks[_last] = {++_generation, at(0).flight, at(0).startMs};
  }
  ++_pages; ++_page;
  _written += _staged - (_ending ? 1 : 0);
  if (_ending) --_queuedEnd;
  _count -= _staged; _tail = (_tail + _staged) % W25N01GV_LOG_MAX_FRAMES;
  _state = State::Idle;
}

// @brief 总线故障或可用空间耗尽时锁止记录。禁止在调度路径里复位外设或无限重试。
void W25N01GVLog::fail() {
  if (_inFlight) _flash.abortTransfer();
  _inFlight = _ready = _active = false;
  ++_errors; _dropped += _count - _queuedEnd;
  _count = _queuedEnd = 0; _state = State::Idle;
}

// @brief 擦写失败放弃当前块，保留未确认的数据，下一次只在另一块重试。
void W25N01GVLog::retryBlock() {
  ++_bad; ++_errors;
  const uint16_t b = _page / BlockPages;
  // 保留块首索引，已成功写入的前缀仍能下载。连续异常时避免扫坏整圈。
  _retired[b / 8] |= 1U << (b % 8);
  if (++_retries >= 3) { fail(); return; }
  _candidate = NoBlock; _scan = 0; _state = State::Choose;
}

// @brief 每轮最多推进一个状态。短 SPI 事务与整页 DMA 都分发起、查询两步。
void W25N01GVLog::logService() {
  if (!pending() || !_ready) return;
  if (_state == State::Idle) {
    _first = _last == NoBlock || _page % BlockPages == 0 ||
             _blocks[_last].flight != at(0).flight;
    _scan = 0; _candidate = NoBlock;
    _state = _first ? State::Choose : State::Prepare;
    return;
  }
  if (_state == State::Choose) {
    // 优先空块，再取最老代次。禁止覆盖当前架次和最后一个有效块。
    for (int n = 0; n < 16 && _scan < NoBlock; ++n, ++_scan) {
      const uint16_t b = ((_last == NoBlock ? 0 : _last + 1) + _scan) % NoBlock;
      const auto &block = _blocks[b];
      if (_retired[b / 8] & (1U << (b % 8))) continue;
      if (b == _last || block.flight == Reserved || block.flight == at(0).flight) continue;
      if (_candidate == NoBlock || block.generation < _blocks[_candidate].generation) _candidate = b;
      if (!block.generation) { _scan = NoBlock; break; }
    }
    if (_scan < NoBlock) return;
    if (_candidate == NoBlock || _generation == Reserved) { fail(); return; }
    _page = _candidate * BlockPages;
    _first = _eraseNeeded = true; _state = State::Prepare;
    return;
  }
  if (_state == State::Prepare) {
    prepare(); _deadlineStart = millis(); return;
  }
  if (millis() - _deadlineStart > 100U) { fail(); return; }
  if (!_inFlight) {
    uint8_t cmd[4] = {0, 0, uint8_t(_page >> 8), uint8_t(_page)};
    const uint8_t *bytes = cmd;
    uint16_t length = 4;
    switch (_state) {
      case State::WriteEnable: cmd[0] = W25N_CMD_WRITE_ENABLE; length = 1; break;
      case State::Erase: cmd[0] = W25N_CMD_BLOCK_ERASE; break;
      case State::Load: bytes = _tx; length = W25N01GV_PAGE_SIZE + 3; break;
      case State::Program: cmd[0] = W25N_CMD_PROG_EXECUTE; break;
      default: cmd[0] = W25N_CMD_READ_STATUS; cmd[1] = W25N_REG_STATUS; length = 3; break;
    }
    _inFlight = _flash.startTransfer(bytes, length);
    if (!_inFlight) fail();
    return;
  }
  uint8_t status = 0;
  const auto result = _flash.pollTransfer(status);
  if (result == W25N01GV::Transfer::Pending) return;
  if (result == W25N01GV::Transfer::Error) { fail(); return; }
  _inFlight = false;
  switch (_state) {
    case State::WriteEnable: _state = State::CheckLatch; break;
    case State::CheckLatch:
      // 芯片掉线或写保护时不可把全零状态误判为编程成功。
      if ((status & (W25N_SR3_BUSY | W25N_SR3_WEL)) != W25N_SR3_WEL) { fail(); return; }
      _state = _eraseNeeded ? State::Erase : State::Load;
      break;
    case State::Erase: _state = State::ErasePoll; break;
    case State::ErasePoll:
      if (status & W25N_SR3_BUSY) return;
      if (status & W25N_SR3_EFAIL) { retryBlock(); return; }
      _blocks[_candidate] = {}; _eraseNeeded = false; _state = State::WriteEnable; break;
    case State::Load: _state = State::Program; break;
    case State::Program: _state = State::ProgramPoll; break;
    case State::ProgramPoll:
      if (status & W25N_SR3_BUSY) return;
      if (status & W25N_SR3_PFAIL) retryBlock();
      else commit();
      break;
    default: fail(); break;
  }
}

// @brief 兼容原有的显式地面格式化命令。自动记录从不调用整片擦除。
bool W25N01GVLog::format() {
  if (busy() || !_flash.isPresent()) return false;
  bool ok = true;
  for (uint32_t page = 0; page < W25N01GV_TOTAL_PAGES; page += BlockPages) {
#ifndef BFS_DISABLE_IWDG
    kickIwdg();
#endif
    uint8_t spare[2];
    if (!_flash.readSpare(page, spare, 2)) { ok = false; continue; }
    if (spare[0] == 0xff && !_flash.eraseBlock(page)) ok = false;
  }
  return begin() && ok;
}

bool W25N01GVLog::debugReadPage(uint32_t page, uint8_t *buf, uint16_t len) {
  return !busy() && _flash.pageRead(page, buf, len);
}
