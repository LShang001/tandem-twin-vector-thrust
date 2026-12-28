/*
 * W25N01GV.cpp - command-layer implementation
 *
 * License: MIT
 */

#include "W25N01GV.h"

W25N01GV::W25N01GV(SPIClass &bus, uint8_t csPin)
  : _bus(bus), _cs(csPin),
    _manId(0), _devId(0), _devId2(0), _present(false), _lastEcc(0), _lastProgErr(0)
{
}

bool W25N01GV::begin()
{
  pinMode(_cs, OUTPUT);
  digitalWrite(_cs, HIGH);

  _bus.begin();
  _bus.beginTransaction(SPISettings(W25N01GV_SPI_SPEED, MSBFIRST, SPI_MODE0));

  // ---- reset + read JEDEC ID ----
  reset();
  {
    uint8_t buf[6] = {W25N_CMD_JEDEC_ID, 0x00, 0x00, 0x00, 0x00, 0x00};
    noInterrupts();
    select();
    _bus.transfer(buf, sizeof(buf));   // tx buffer is overwritten with rx
    deselect();
    interrupts();
    _manId = buf[2];
    _devId = buf[3];
    _devId2 = buf[4];
  }

  if (_manId == W25N01GV_MANUFACTURER &&
      _devId == W25N01GV_DEVICE_ID &&
      _devId2 == W25N01GV_DEVICE_ID2) {
    _present = true;
  } else {
    return false;
  }

  // ---- clear block write protection (SR1 BP0-3) ----
  // W25N01GV powers up with all blocks write-protected; page program
  // fails (P-FAIL) until BP bits are cleared. Also leave ECC_E as-is
  // (default 1 = enabled).
  writeEnable();
  writeReg(W25N_REG_PROTECT, 0x00);

  return true;
}

void W25N01GV::reset()
{
  uint8_t cmd = W25N_CMD_RESET;
  noInterrupts();
  select();
  _bus.transfer(&cmd, 1);
  deselect();
  interrupts();
  delayMicroseconds(600);   // tRST max 500us
}

uint8_t W25N01GV::readReg(uint8_t regAddr)
{
  uint8_t buf[3] = {W25N_CMD_READ_STATUS, regAddr, 0x00};
  noInterrupts();
  select();
  _bus.transfer(buf, sizeof(buf));
  deselect();
  interrupts();
  return buf[2];
}

void W25N01GV::writeReg(uint8_t regAddr, uint8_t val)
{
  uint8_t buf[3] = {W25N_CMD_WRITE_STATUS, regAddr, val};
  noInterrupts();
  select();
  _bus.transfer(buf, sizeof(buf));
  deselect();
  interrupts();
}

void W25N01GV::writeEnable()
{
  uint8_t cmd = W25N_CMD_WRITE_ENABLE;
  noInterrupts();
  select();
  _bus.transfer(&cmd, 1);
  deselect();
  interrupts();
}

uint8_t W25N01GV::readStatus()
{
  return readReg(W25N_REG_STATUS);
}

bool W25N01GV::waitReady(uint32_t timeout_ms)
{
  uint32_t start = millis();
  do {
    uint8_t st = readStatus();
    if (!(st & W25N_SR3_BUSY)) {
      return true;
    }
  } while ((millis() - start) < timeout_ms);
  return false;
}

bool W25N01GV::eraseBlock(uint32_t pageAddr)
{
  if (pageAddr >= W25N01GV_TOTAL_PAGES) return false;
  if (!waitReady(100)) return false;

  uint8_t buf[4] = {
    W25N_CMD_BLOCK_ERASE,
    0x00,
    (uint8_t)((pageAddr >> 8) & 0xFF),
    (uint8_t)(pageAddr & 0xFF)
  };
  writeEnable();
  noInterrupts();
  select();
  _bus.transfer(buf, sizeof(buf));
  deselect();
  interrupts();

  if (!waitReady(100)) return false;   // block erase ~2ms

  uint8_t st = readStatus();
  return !(st & W25N_SR3_EFAIL);
}

bool W25N01GV::pageProgram(uint32_t pageAddr, const uint8_t *data, uint16_t len)
{
  _lastProgErr = 0;
  if (pageAddr >= W25N01GV_TOTAL_PAGES) { _lastProgErr = 3; return false; }
  if (len == 0 || len > W25N01GV_PAGE_SIZE) { _lastProgErr = 3; return false; }
  if (!waitReady(100)) { _lastProgErr = 1; return false; }

  // ---- 1. program data load (0x02, column 0) into cache ----
  // 全程 noInterrupts（HAL SPI 阻塞传输，655µs @25MHz 对 2kHz 调度可接受）
  {
    uint8_t cmdbuf[3] = {W25N_CMD_PROG_DATA_LOAD, 0x00, 0x00};
    writeEnable();
    noInterrupts();
    select();
    _bus.transfer(cmdbuf, sizeof(cmdbuf));
    _bus.transfer((void*)data, nullptr, len);   // tx only
    deselect();
    interrupts();
  }

  // ---- 2. program execute (0x10, page addr) ----
  {
    uint8_t buf[4] = {
      W25N_CMD_PROG_EXECUTE,
      0x00,
      (uint8_t)((pageAddr >> 8) & 0xFF),
      (uint8_t)(pageAddr & 0xFF)
    };
    writeEnable();
    noInterrupts();
    select();
    _bus.transfer(buf, sizeof(buf));
    deselect();
    interrupts();
  }

  if (!waitReady(100)) { _lastProgErr = 1; return false; }   // page program ~0.7ms

  uint8_t st = readStatus();
  if (st & W25N_SR3_PFAIL) { _lastProgErr = 2; return false; }
  return true;
}

bool W25N01GV::readSpare(uint32_t pageAddr, uint8_t *data, uint16_t len)
{
  if (pageAddr >= W25N01GV_TOTAL_PAGES) return false;
  if (len == 0 || len > W25N01GV_SPARE_SIZE) return false;
  if (!waitReady(100)) return false;

  // 1. page data read (0x13): flash page -> internal cache
  {
    uint8_t buf[4] = {
      W25N_CMD_PAGE_DATA_READ,
      0x00,
      (uint8_t)((pageAddr >> 8) & 0xFF),
      (uint8_t)(pageAddr & 0xFF)
    };
    noInterrupts();
    select();
    _bus.transfer(buf, sizeof(buf));
    deselect();
    interrupts();
  }
  if (!waitReady(100)) return false;

  // 2. read from cache at column 2048 (spare area)
  {
    uint8_t cmdbuf[4] = {
      W25N_CMD_READ,
      (uint8_t)((W25N01GV_PAGE_SIZE >> 8) & 0xFF),   // 0x08
      (uint8_t)(W25N01GV_PAGE_SIZE & 0xFF),          // 0x00
      0x00   // dummy
    };
    noInterrupts();
    select();
    _bus.transfer(cmdbuf, sizeof(cmdbuf));
    _bus.transfer(nullptr, data, len);
    deselect();
    interrupts();
  }
  return true;
}

// 地面页读取独占 SPI3。IMU 在另一总线上，短读过程中保留中断。
bool W25N01GV::requestPage(uint32_t pageAddr)
{
  if (!_present || _transferLen || pageAddr >= W25N01GV_TOTAL_PAGES) return false;
  uint8_t cmd[] = {W25N_CMD_PAGE_DATA_READ, 0, uint8_t(pageAddr >> 8), uint8_t(pageAddr)};
  select();
  _bus.transfer(cmd, sizeof(cmd));
  deselect();
  return true;
}

bool W25N01GV::readCacheSlice(uint16_t column, uint8_t *data, uint16_t len)
{
  if (!_present || _transferLen || !len || uint32_t(column) + len > W25N01GV_PAGE_SIZE) return false;
  uint8_t cmd[] = {W25N_CMD_READ, uint8_t(column >> 8), uint8_t(column), 0};
  select();
  _bus.transfer(cmd, sizeof(cmd));
  _bus.transfer(nullptr, data, len);
  deselect();
  return true;
}

bool W25N01GV::pageRead(uint32_t pageAddr, uint8_t *data, uint16_t len)
{
  if (pageAddr >= W25N01GV_TOTAL_PAGES) return false;
  if (len == 0 || len > W25N01GV_PAGE_SIZE) return false;
  if (!waitReady(100)) return false;

  // ---- 1. page data read (0x13): flash page -> internal cache ----
  {
    uint8_t buf[4] = {
      W25N_CMD_PAGE_DATA_READ,
      0x00,
      (uint8_t)((pageAddr >> 8) & 0xFF),
      (uint8_t)(pageAddr & 0xFF)
    };
    noInterrupts();
    select();
    _bus.transfer(buf, sizeof(buf));
    deselect();
    interrupts();
  }

  if (!waitReady(100)) return false;

  // ---- 2. read from cache (0x03, column 0, dummy byte) ----
  {
    uint8_t cmdbuf[4] = {W25N_CMD_READ, 0x00, 0x00, 0x00};
    noInterrupts();
    select();
    _bus.transfer(cmdbuf, sizeof(cmdbuf));
    _bus.transfer(nullptr, data, len);
    deselect();
    interrupts();
  }

  _lastEcc = (readStatus() & W25N_SR3_ECC_MASK) >> W25N_SR3_ECC_SHIFT;
  return (_lastEcc != W25N_SR3_ECC_UNCORRECTABLE);
}

// @brief 飞行期独占 SPI3。短事务使用硬件 FIFO，页载荷走 DMA1 Stream0。
// 该流按低优先级使用，不装中断、不屏蔽 IMU 中断；WS2812 使用 Stream6。
// 复用 beginTransaction 配好的 SPI 分频、软件 NSS 与 8 bit 帧宽。
bool W25N01GV::startTransfer(const uint8_t *bytes, uint16_t length) {
#if defined(STM32H743xx) && defined(ARDUINO)
  if (!_present || _transferLen || !length || (SPI3->CR1 & SPI_CR1_SPE)) return false;
  const bool dma = length > 4;
  if (dma) {
    const uintptr_t addr = reinterpret_cast<uintptr_t>(bytes);
    if (length != W25N01GV_PAGE_SIZE + 3 || (addr & 31U) || addr < 0x24000000U ||
        addr + length > 0x24080000U) return false;
    __HAL_RCC_DMA1_CLK_ENABLE();
    if (DMA1_Stream0->CR & DMA_SxCR_EN) return false;
    SCB_CleanDCache_by_Addr(reinterpret_cast<uint32_t *>(addr), W25N01GV_PAGE_SIZE + 32);
    DMA1->LIFCR = DMA_LIFCR_CFEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CTEIF0 |
                  DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTCIF0;
    DMAMUX1_Channel0->CCR = DMA_REQUEST_SPI3_TX;
    DMA1_Stream0->PAR = reinterpret_cast<uintptr_t>(&SPI3->TXDR);
    DMA1_Stream0->M0AR = addr;
    DMA1_Stream0->NDTR = length;
    DMA1_Stream0->FCR = 0;
    DMA1_Stream0->CR = DMA_SxCR_MINC | DMA_SxCR_DIR_0;
  }
  _transferLen = length;
  _savedCfg2 = SPI3->CFG2;
  SPI3->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC | SPI_IFCR_UDRC |
               SPI_IFCR_MODFC | SPI_IFCR_TIFREC | SPI_IFCR_SUSPC;
  MODIFY_REG(SPI3->CFG2, SPI_CFG2_COMM, dma ? SPI_CFG2_COMM_0 : 0U);
  MODIFY_REG(SPI3->CR2, SPI_CR2_TSIZE, length);
  if (dma) {
    SET_BIT(DMA1_Stream0->CR, DMA_SxCR_EN);
    SET_BIT(SPI3->CFG1, SPI_CFG1_TXDMAEN);
  }
  select();
  SET_BIT(SPI3->CR1, SPI_CR1_SPE);
  if (!dma) {
    for (uint16_t i = 0; i < length; ++i)
      *reinterpret_cast<volatile uint8_t *>(&SPI3->TXDR) = bytes[i];
  }
  SET_BIT(SPI3->CR1, SPI_CR1_CSTART);
  return true;
#else
  (void)bytes; (void)length;
  return false;
#endif
}

// @brief 只读一次硬件状态。DMA 计数清零并不意味着 SPI 最后一位已经发完。
W25N01GV::Transfer W25N01GV::pollTransfer(uint8_t &lastByte) {
#if defined(STM32H743xx) && defined(ARDUINO)
  const uint32_t sr = SPI3->SR;
  if (!_transferLen || (sr & (SPI_SR_OVR | SPI_SR_UDR | SPI_SR_MODF | SPI_SR_TIFRE)))
    return Transfer::Error;
  if (_transferLen > 4) {
    const uint32_t dma = DMA1->LISR;
    if (dma & (DMA_LISR_TEIF0 | DMA_LISR_DMEIF0)) return Transfer::Error;
    if (!(dma & DMA_LISR_TCIF0) || (DMA1_Stream0->CR & DMA_SxCR_EN)) return Transfer::Pending;
  }
  if (!(sr & SPI_SR_EOT)) return Transfer::Pending;
  if (_transferLen <= 4) {
    for (uint16_t i = 0; i < _transferLen; ++i)
      lastByte = *reinterpret_cast<volatile uint8_t *>(&SPI3->RXDR);
  }
  abortTransfer();
  return Transfer::Done;
#else
  (void)lastByte;
  return Transfer::Error;
#endif
}

// @brief 正常完成与故障退出共用。只撤销日志器启动的传输，恢复同步读所需的配置。
void W25N01GV::abortTransfer() {
#if defined(STM32H743xx) && defined(ARDUINO)
  if (!_transferLen) return;
  deselect();
  CLEAR_BIT(SPI3->CR1, SPI_CR1_SPE);
  if (_transferLen > 4) {
    CLEAR_BIT(SPI3->CFG1, SPI_CFG1_TXDMAEN);
    CLEAR_BIT(DMA1_Stream0->CR, DMA_SxCR_EN);
  }
  SPI3->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC | SPI_IFCR_UDRC |
               SPI_IFCR_MODFC | SPI_IFCR_TIFREC | SPI_IFCR_SUSPC;
  SPI3->CFG2 = _savedCfg2;
  _transferLen = 0;
#endif
}
