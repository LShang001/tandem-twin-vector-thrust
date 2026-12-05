/**
 * @file crash_log.h
 * @brief HardFault 崩溃现场记录（RTC 备份寄存器，复位后保留）
 * @module  固件/安全/crash-log
 *
 * 为什么用 RTC 备份寄存器：
 *   - `.dtcmram` 虽为 NOLOAD 段，但本工程在构造函数之前主动清零（state_data.cpp），
 *     不能用于跨复位保留数据；
 *   - RTC BKP0R..BKP7R 在 VDD 不断电时复位后内容保留，正好符合「记录上次崩溃现场、
 *     下次上电读出来」的语义，且不占 RAM、不需要改链接脚本；
 *   - 访问备份域前必须置 PWR->CR1 的 DBP 位，否则寄存器读回 0。
 *
 * 记录布局（BKP0R..BKP7R）：
 *   BKP0R  magic  0xC0FFEE01（最后写，作为「记录完整」标志）
 *   BKP1R  CFSR   可配置故障状态（MemManage/BusFault/UsageFault 位）
 *   BKP2R  HFSR   HardFault 状态（FORCED 位说明是升级上来的）
 *   BKP3R  MMFAR  存储管理故障地址
 *   BKP4R  BFAR   总线故障地址
 *   BKP5R  PC     出错指令地址（从异常栈帧取）
 *   BKP6R  LR     出错时链接寄存器
 *   BKP7R  xPSR   栈帧状态（低位说明当时是否在中断里）
 *
 * 判读要点：
 *   - CFSR 非 0 且 HFSR 的 FORCED 置位：由其它故障升级而来，看 CFSR 具体位定位；
 *   - PC 落在 Flash 区间（0x08xxxxxx）说明是代码执行出错，配合 addr2line 能定位函数；
 *   - BFAR/MMFAR 有效时给的是出问题的地址，常见是空指针或未对齐访问。
 */

#ifndef CRASH_LOG_H
#define CRASH_LOG_H

#include <stdint.h>

namespace crashlog {

/** 崩溃现场（字段含义见文件头） */
struct CrashRecord
{
    uint32_t magic;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t mfar;
    uint32_t bfar;
    uint32_t pc;
    uint32_t lr;
    uint32_t psr;
};

/**
 * @brief 读取上次崩溃记录
 * @param r 输出记录
 * @return true 存在完整记录（magic 匹配）
 */
bool load(CrashRecord &r);

/** @brief 清除崩溃记录（`crash clear`） */
void clear();

/** @brief 是否存在崩溃记录 */
bool hasRecord();

/**
 * @brief 崩溃时保存现场（仅供 HardFault_Handler 调用，勿在普通路径使用）
 * @note 内部先写数据再写 magic，保证 magic 匹配时其余字段已落盘
 */
void saveFromFault(uint32_t cfsr, uint32_t hfsr, uint32_t mfar, uint32_t bfar,
                   uint32_t pc, uint32_t lr, uint32_t psr);

} // namespace crashlog

#endif // CRASH_LOG_H