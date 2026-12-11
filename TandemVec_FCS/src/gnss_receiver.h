/**
 * @file    gnss_receiver.h
 * @module  固件/输入适配
 * @brief   声明 UART4 内置 GNSS 接收机生命周期入口
 * @details 主程序保持各入口的上电顺序，并单独负责 DETA100 选择。
 * @theory  N/A（现有器件及协议入口的装配）
 * @frame   N/A（不解释历元物理字段）
 * @units   波特率 bit/s，接收时间 ms 或 µs
 */
#pragma once

/// @brief 打开共享 UART4，供后续探测 DETA100 与 GNSS。
void beginGnssReceiverPort();
/// @brief 绑定 UART4 并启用 UBX 优先与 NMEA 兜底。
void initGnssReceiverParser();
/// @brief 仅在内置数据源已选定时自动配置接收机。
void configureInternalGnssReceiver();
/// @brief 内置数据源进入主循环前丢弃初始化期间积压的数据。
void prepareGnssReceiverForLoop();
/// @brief 消费一轮 GNSS 字节。调用方在探测期间或确认 UART4 归 GNSS 时调用。
void pumpGnssReceiver();
