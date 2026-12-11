/**
 * @file    fs_peripheral_stubs.cpp
 * @module  固件/全链路数字孪生（fs：外设与持久化替身）
 * @brief   为全链路宿主目标提供看门狗、Flash 和 RTC 备份区的替身
 * @details 宿主没有真实的持久化记录；复用固件的初始化、状态切换与协议实现。
 * @theory  N/A（外设替身）
 * @frame   N/A
 * @units  N/A
 * @see     src/param_store.h、src/crash_log.h、test_host/fw_sil/fullstack/README.md
 */
#include "Arduino.h"
#include "crash_log.h"
#include "MagCalStore.h"
#include "mag_reference.h"
#include "param_store.h"

// 看门狗喂狗：宿主无 IWDG（固件主程序里由 BFS_DISABLE_IWDG 绕开）。
void kickIwdg() {}

// 参数 Flash 与 RTC 备份区不参与这些回放。读取时返回无记录。
namespace paramstore
{
bool storeLoad(float *, uint16_t *) { return false; }
bool storeSave(const float *, uint16_t) { return false; }
bool storeErase() { return false; }
}  // namespace paramstore

namespace crashlog
{
bool load(CrashRecord &) { return false; }
void clear() {}
}  // namespace crashlog

// 磁标定 Flash 持久化：宿主无 Flash 控制器，读恒失败、写恒"成功"。
namespace magcal
{
bool storeSave(const MagCalParams & /*p*/, uint16_t /*sampleCount*/, float /*residualRms*/)
{
  return true;
}
bool storeLoad(MagCalParams & /*p*/) { return false; }
bool storeErase() { return true; }
}  // namespace magcal
// 磁参考场与 GNSS 新鲜度查询：链接真实 navigation_task.cpp 时由其提供
// （g_mag_reference 在 navigation_task.cpp:1019 = kDefaultMagReference，
//  isGnssDataFreshForNav 在 navigation_task.cpp:618）。保留本桩会重复定义。
#ifndef FW_SIL_REAL_IMU
namespace bfs
{
MagReferenceNed g_mag_reference = kDefaultMagReference;
}  // namespace bfs

// GNSS 数据是否新鲜：宿主没有真实 GNSS 接收，按契约返回 false，
// 上层因此走"GNSS 不可用"分支，不会伪造出假的新鲜定位。
bool isGnssDataFreshForNav() { return false; }
#endif
