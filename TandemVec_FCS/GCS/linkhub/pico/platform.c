/** @file platform.c @module LinkHub/头显无线入口
 * @brief 让 Android 安装器按 PICO 空间运行库的 ARM64 架构选择进程。
 * @details 无原生入口的 APK 在双架构模拟器中会被分配到 x86 进程，无法载入系统空间组件。
 * @frame N/A @units N/A */
const char linkhub_platform[] = "PICO ARM64";
