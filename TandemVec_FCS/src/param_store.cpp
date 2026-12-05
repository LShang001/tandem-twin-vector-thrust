/**
 * @file param_store.cpp
 * @brief 飞控参数内部 Flash 持久化实现（H7 寄存器级，双 Bank 安全）
 * @module  固件/存储/param-store
 *
 * 实现范式与 lib/MagCal/MagCalStore.cpp 一致，差异：
 *   - 目标 = bank2 **扇区 0**（0x08100000），磁标定在 bank2 扇区 7（0x081E0000），互不覆盖；
 *   - 编程长度可变（按参数条数向上取整到 256-bit FlashWord），不是固定 3 个。
 *
 * 关键实现要点（同源磁标定模块实测结论，勿改）：
 *   - H743 双 Bank：bank1/bank2 有独立 KEYR/CR/SR 寄存器组（CR2/SR2/KEYR2 控制 bank2），
 *     bank1 执行代码同时擦写 bank2 是官方支持用法（RM0433）。
 *   - 扇区擦除用寄存器级流程而非 HAL：HAL 阻塞轮询不喂狗，128KB 擦除最坏 4s 会撞 2.99s IWDG。
 *   - 编程用 256-bit FlashWord：置 CR2.PG 后向目标地址连写 8 个 32 位字，硬件自动打包。
 *   - H7 的 SR2 错误位粘滞：擦/写前必须清标志，否则一次失败后所有操作都被误判失败。
 *   - 擦写后必须 SCB_InvalidateDCache_by_Addr：否则读回校验/上电加载会读到缓存脏数据。
 */

#include "param_store.h"

#include <Arduino.h>
#include <string.h>

// IWDG 喂狗（main.cpp 暴露；测试环境 BFS_DISABLE_IWDG 时为 no-op）
#ifdef BFS_DISABLE_IWDG
static inline void psKickIwdg(void) {}
#else
void kickIwdg(void);
#define psKickIwdg() kickIwdg()
#endif

#define PS_KEY1 0x45670123UL
#define PS_KEY2 0xCDEF89ABUL

namespace paramstore {

namespace {

constexpr char kMagic[4] = {'P', 'R', 'M', '1'};
constexpr uint16_t kVersion = 1;

// 记录头 12B（magic 4 + version 2 + count 2 + crc32 4），后接 values[]
constexpr uint32_t kHeaderBytes = 12U;

struct FlashRecord
{
    char magic[4];
    uint16_t version;
    uint16_t count;
    uint32_t crc32; // 覆盖 magic+version+count + values[0..count)
    float values[kMaxParams];
};

static_assert(sizeof(FlashRecord) <= kWords * 32U,
              "record must fit programming window");

/** 标准 CRC-32（多项式 0xEDB88320，反射算法） */
uint32_t crc32Update(uint32_t crc, const uint8_t *p, size_t n)
{
    while (n-- > 0U)
    {
        crc ^= *p++;
        for (int k = 0; k < 8; ++k)
        {
            crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1UL)));
        }
    }
    return crc;
}

void invalidateRegion()
{
    SCB_InvalidateDCache_by_Addr((uint32_t *)kFlashAddr, 128);
    __DSB();
    __ISB();
}

bool unlockBank2()
{
    FLASH->KEYR2 = PS_KEY1;
    FLASH->KEYR2 = PS_KEY2;
    __ISB();
    __DSB();
    return (FLASH->CR2 & FLASH_CR_LOCK) == 0U;
}

void lockBank2()
{
    FLASH->CR2 |= FLASH_CR_LOCK;
}

/** 清除 bank2 粘滞错误标志（写 1 清零；含烧录器遗留的 WRPERR/PGSERR） */
void clearBank2Status()
{
    FLASH->CCR2 = FLASH_CCR_CLR_EOP | FLASH_CCR_CLR_WRPERR | FLASH_CCR_CLR_PGSERR |
                  FLASH_CCR_CLR_STRBERR | FLASH_CCR_CLR_INCERR | FLASH_CCR_CLR_OPERR |
                  FLASH_CCR_CLR_RDPERR | FLASH_CCR_CLR_RDSERR |
                  FLASH_CCR_CLR_SNECCERR | FLASH_CCR_CLR_DBECCERR;
    __DSB();
    __ISB();
}

/** 寄存器级 bank2 扇区擦除（喂狗轮询，超时 8s 兜底） */
bool eraseSectorWithKick()
{
    clearBank2Status();

    FLASH->CR2 &= ~(FLASH_CR_PG);
    FLASH->CR2 = (FLASH->CR2 & ~(FLASH_CR_SER | FLASH_CR_SNB)) |
                 FLASH_CR_SER |
                 (kSectorInBank << FLASH_CR_SNB_Pos);
    FLASH->CR2 |= FLASH_CR_START;
    __ISB();
    __DSB();

    const uint32_t t0 = millis();
    while (FLASH->SR2 & FLASH_SR_BSY)
    {
        psKickIwdg();
        delay(1);
        if ((uint32_t)(millis() - t0) > 8000UL)
        {
            FLASH->CR2 &= ~FLASH_CR_SER;
            return false;
        }
    }

    const bool err = (FLASH->SR2 & (FLASH_SR_WRPERR | FLASH_SR_PGSERR)) != 0U;
    FLASH->CR2 &= ~FLASH_CR_SER;
    return !err;
}

/** 编程 words 个 256-bit FlashWord（喂狗轮询；buf 须 32B 对齐） */
bool programWordsWithKick(const uint8_t *buf, uint32_t words)
{
    clearBank2Status();

    FLASH->CR2 |= FLASH_CR_PG;
    __ISB();
    __DSB();

    volatile uint32_t *dst = (volatile uint32_t *)kFlashAddr;
    const uint32_t *src = (const uint32_t *)buf;
    bool ok = true;

    for (uint32_t w = 0; w < words && ok; ++w)
    {
        for (uint32_t k = 0; k < 8; ++k)
        {
            dst[w * 8U + k] = src[w * 8U + k];
        }
        __ISB();
        __DSB();

        const uint32_t t0 = millis();
        while (FLASH->SR2 & FLASH_SR_BSY)
        {
            psKickIwdg();
            if ((uint32_t)(millis() - t0) > 1000UL)
            {
                ok = false;
                break;
            }
        }
        if (FLASH->SR2 & (FLASH_SR_WRPERR | FLASH_SR_PGSERR))
        {
            ok = false;
        }
    }

    FLASH->CR2 &= ~FLASH_CR_PG;
    return ok;
}

} // namespace

bool storeSave(const float *values, uint16_t count)
{
    if (values == nullptr || count == 0U || count > kMaxParams)
    {
        return false;
    }

    // 擦除前保护：目标扇区必须是空白（0xFF）或已存有本模块的 PRM1 记录，
    // 防止未来固件增长/地址布局变化时误擦仍在使用的 Flash 内容。
    invalidateRegion();
    const uint8_t *probe = reinterpret_cast<const uint8_t *>(kFlashAddr);
    bool blank = true;
    for (int i = 0; i < 16; ++i)
    {
        if (probe[i] != 0xFFu)
        {
            blank = false;
            break;
        }
    }
    const bool magicOk = (probe[0] == 'P' && probe[1] == 'R' &&
                          probe[2] == 'M' && probe[3] == '1');
    if (!blank && !magicOk)
    {
        return false;
    }

    // 组装记录（buf 填 0xFF 后拷贝，保证 FlashWord 尾部字节为擦除态）
    static FlashRecord rec;
    memset(&rec, 0xFF, sizeof(rec));
    memcpy(rec.magic, kMagic, 4);
    rec.version = kVersion;
    rec.count = count;
    memcpy(rec.values, values, count * sizeof(float));

    // CRC 覆盖 header(前 8B) + values；crc32 字段自身不参与
    uint32_t crc = 0xFFFFFFFFUL;
    crc = crc32Update(crc, reinterpret_cast<const uint8_t *>(&rec), 8U);
    crc = crc32Update(crc, reinterpret_cast<const uint8_t *>(rec.values), count * sizeof(float));
    rec.crc32 = ~crc;

    // 编程缓冲：向上取整到 32B（1 个 FlashWord = 32B）
    const uint32_t payloadBytes = kHeaderBytes + count * sizeof(float);
    const uint32_t words = (payloadBytes + 31U) / 32U;
    if (words == 0U || words > kWords)
    {
        return false;
    }

    alignas(32) static uint8_t buf[kWords * 32U];
    memset(buf, 0xFF, sizeof(buf));
    memcpy(buf, &rec, payloadBytes);

    clearBank2Status();
    if (!unlockBank2())
    {
        return false;
    }
    if (!eraseSectorWithKick())
    {
        lockBank2();
        return false;
    }
    if (!programWordsWithKick(buf, words))
    {
        lockBank2();
        return false;
    }
    lockBank2();

    // 读回校验（DCache 失效后比对 magic/version/count/CRC/数值）
    invalidateRegion();
    const FlashRecord *chk = reinterpret_cast<const FlashRecord *>(kFlashAddr);
    if (memcmp(chk->magic, kMagic, 4) != 0 || chk->version != kVersion || chk->count != count)
    {
        return false;
    }
    uint32_t crcChk = 0xFFFFFFFFUL;
    crcChk = crc32Update(crcChk, reinterpret_cast<const uint8_t *>(chk), 8U);
    crcChk = crc32Update(crcChk, reinterpret_cast<const uint8_t *>(chk->values), count * sizeof(float));
    if (chk->crc32 != ~crcChk)
    {
        return false;
    }
    return memcmp(chk->values, values, count * sizeof(float)) == 0;
}

bool storeLoad(float *values, uint16_t *count)
{
    if (values == nullptr || count == nullptr)
    {
        return false;
    }
    invalidateRegion();
    const FlashRecord *chk = reinterpret_cast<const FlashRecord *>(kFlashAddr);

    if (memcmp(chk->magic, kMagic, 4) != 0)
    {
        return false;
    }
    if (chk->version != kVersion)
    {
        return false;
    }
    if (chk->count == 0U || chk->count > kMaxParams)
    {
        return false;
    }
    uint32_t crcChk = 0xFFFFFFFFUL;
    crcChk = crc32Update(crcChk, reinterpret_cast<const uint8_t *>(chk), 8U);
    crcChk = crc32Update(crcChk, reinterpret_cast<const uint8_t *>(chk->values),
                         chk->count * sizeof(float));
    if (chk->crc32 != ~crcChk)
    {
        return false;
    }

    // 只拷贝前 count 个，避免把保留区的 0xFF（解释成 NaN）带出去
    memcpy(values, chk->values, chk->count * sizeof(float));
    *count = chk->count;
    return true;
}

bool storeErase()
{
    invalidateRegion();
    const uint8_t *probe = reinterpret_cast<const uint8_t *>(kFlashAddr);
    bool blank = true;
    for (int i = 0; i < 16; ++i)
    {
        if (probe[i] != 0xFFu)
        {
            blank = false;
            break;
        }
    }
    const bool magicOk = (probe[0] == 'P' && probe[1] == 'R' &&
                          probe[2] == 'M' && probe[3] == '1');
    if (blank)
    {
        return true; // 已经是空的，无需擦
    }
    if (!magicOk)
    {
        return false; // 不是本模块的记录，拒绝擦除
    }

    clearBank2Status();
    if (!unlockBank2())
    {
        return false;
    }
    const bool ok = eraseSectorWithKick();
    lockBank2();
    invalidateRegion();
    return ok;
}

} // namespace paramstore