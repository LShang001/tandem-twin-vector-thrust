/**
 * @file param_store.h
 * @brief 飞控参数内部 Flash 持久化（STM32H743 bank2 扇区 0）
 * @module  固件/存储/param-store
 *
 * 存储位置：0x08100000-0x0811FFFF（bank2 首个 128KB 扇区，扇区号 0）。
 * 与磁标定持久化（bank2 扇区 7，0x081E0000，见 lib/MagCal/MagCalStore.h）分离，
 * 互不覆盖：两者都在 bank2，但扇区不同，且固件全部落在 bank1，
 * 双 Bank 架构下可在 bank1 跑代码的同时擦写 bank2（RM0433）。
 *
 * 记录格式（<=1KB，按 256-bit FlashWord 编程）：
 *   [0..3]     magic   "PRM1"
 *   [4..5]     version (1)
 *   [6..7]     count   参数条数（<= kMaxParams）
 *   [8..11]    crc32   覆盖 magic+version+count + values[0..count)
 *   [12..]     values[] 各参数 float 值，顺序 = 参数注册表 ID
 *
 * 设计边界：
 *   - 参数顺序 = 注册表下标，**顺序变更即存储格式变更**：升级固件增删参数后
 *     旧记录会因 count 不符而拒绝加载，回退默认值，不会把值写到错位置。
 *   - 保存频率极低（人工触发），扇区擦写寿命 ~1 万次远够用。
 *   - 写入期间逐毫秒喂 IWDG，避免 128KB 擦除（最坏数秒）撞 2.99s 硬件看门狗。
 */

#ifndef PARAM_STORE_H
#define PARAM_STORE_H

#include <stdint.h>

namespace paramstore {

// bank2 首扇区起始地址（2MB 器件：bank2 = 0x08100000，8×128KB，扇区 0 = +0）
constexpr uint32_t kFlashAddr = 0x08100000UL;
constexpr uint32_t kSectorInBank = 0U;
// 240 * 4B + 12B header + 4B CRC = 976B (31 FlashWords)
constexpr uint16_t kMaxParams = 240;
// 31 * 32B = 992B programming window
constexpr uint32_t kWords = 31U;

/**
 * @brief 把当前全部参数值保存到 Flash（阻塞 ~1-2s，含扇区擦除；仅地面 DBG 命令调用）
 * @param values 参数值数组（按注册表顺序，长度须等于 count）
 * @param count  参数条数（超出 kMaxParams 或为 0 时拒绝）
 * @return true 写入并读回校验通过
 */
bool storeSave(const float *values, uint16_t count);

/**
 * @brief 从 Flash 加载参数值（上电 / `param load` 调用，~µs 级）
 * @param values 输出数组（容量须 >= kMaxParams）
 * @param count  输出：Flash 中记录的条数
 * @return true 记录完整（magic/version/count/CRC 全部通过）
 */
bool storeLoad(float *values, uint16_t *count);

/**
 * @brief 擦除参数存储扇区（`param erase`：清空持久化参数，下次上电用编译默认值）
 * @return true 擦除成功
 */
bool storeErase();

} // namespace paramstore

#endif // PARAM_STORE_H