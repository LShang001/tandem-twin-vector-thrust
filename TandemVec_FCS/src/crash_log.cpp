/**
 * @file crash_log.cpp
 * @brief HardFault 崩溃现场记录实现（RTC 备份寄存器 + 覆盖 weak HardFault_Handler）
 * @module  固件/安全/crash-log
 *
 * 覆盖方式：startup_stm32h7*.s 里 HardFault_Handler 声明为 .weak，
 * 本文件的强定义会替换它，不需要改启动文件，也不会重复定义。
 *
 * 为什么用 naked + 汇编取栈指针：
 *   进入异常后 LR 是 EXC_RETURN，bit2 说明异常发生前用的是 MSP 还是 PSP；
 *   出错时的 PC/LR/xPSR 在异常栈帧里（栈帧布局：R0,R1,R2,R3,R12,LR,PC,xPSR）。
 *   如果按普通函数写，编译器会在函数序言里压栈、破坏 LR，取不到真实栈指针，
 *   所以必须 naked 汇编取栈指针后跳转到 C 处理函数。
 */

#include "crash_log.h"

#include <Arduino.h>

namespace crashlog {

namespace {

// 记录魔数：只有 8 个字段全部写完才写它，读时以它作为「记录完整」判据
constexpr uint32_t kMagic = 0xC0FFEE01UL;

// 备份域写保护：STM32H7 上 DBP 在 PWR->CR1，具体位置随系列不同，两种宏都试
static inline void enableBackupAccess()
{
    PWR->CR1 |= PWR_CR1_DBP;
    __DSB();
    __ISB();
}

} // namespace

bool load(CrashRecord &r)
{
    enableBackupAccess();
    r.magic = RTC->BKP0R;
    if (r.magic != kMagic)
    {
        return false;
    }
    r.cfsr = RTC->BKP1R;
    r.hfsr = RTC->BKP2R;
    r.mfar = RTC->BKP3R;
    r.bfar = RTC->BKP4R;
    r.pc = RTC->BKP5R;
    r.lr = RTC->BKP6R;
    r.psr = RTC->BKP7R;
    return true;
}

void clear()
{
    enableBackupAccess();
    RTC->BKP0R = 0; // 清 magic 即视为无记录，其余字段不必清
    __DSB();
}

bool hasRecord()
{
    enableBackupAccess();
    return RTC->BKP0R == kMagic;
}

void saveFromFault(uint32_t cfsr, uint32_t hfsr, uint32_t mfar, uint32_t bfar,
                   uint32_t pc, uint32_t lr, uint32_t psr)
{
    enableBackupAccess();
    // 先写数据后写 magic：中途掉电/二次异常时不会出现「magic 在、数据不全」
    RTC->BKP1R = cfsr;
    RTC->BKP2R = hfsr;
    RTC->BKP3R = mfar;
    RTC->BKP4R = bfar;
    RTC->BKP5R = pc;
    RTC->BKP6R = lr;
    RTC->BKP7R = psr;
    __DSB();
    RTC->BKP0R = kMagic;
    __DSB();
}

} // namespace crashlog

extern "C" {

/**
 * @brief HardFault 的 C 处理体：保存现场后软复位
 * @param stack 指向异常栈帧（由下面的 naked 汇编按 EXC_RETURN 选 MSP/PSP 后传入）
 * @note 不调用任何可能再次出错的函数；保存完立刻 NVIC_SystemReset
 */
void hardFaultHandler_C(uint32_t *stack)
{
    // 栈帧：R0,R1,R2,R3,R12,LR,PC,xPSR（ARMv7-M 异常入栈顺序）
    const uint32_t pc = stack[6];
    const uint32_t lr = stack[5];
    const uint32_t psr = stack[7];
    crashlog::saveFromFault(SCB->CFSR, SCB->HFSR, SCB->MMFAR, SCB->BFAR, pc, lr, psr);
    // 清 CFSR/HFSR 粘滞位，避免复位后重复进入
    SCB->CFSR = SCB->CFSR;
    SCB->HFSR = SCB->HFSR;
    NVIC_SystemReset();
    // 理论不会返回；兜底死循环防跑飞
    for (;;)
    {
    }
}

/**
 * @brief HardFault 入口（覆盖 startup 的 weak 定义）
 * @note bit2 of LR(EXC_RETURN) = 0 表示用的是 MSP，= 1 表示 PSP
 */
__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile(
        "tst lr, #4         \n"
        "ite eq             \n"
        "mrseq r0, msp      \n"
        "mrsne r0, psp      \n"
        "ldr r1, =hardFaultHandler_C \n"
        "bx r1              \n");
}

} // extern "C"