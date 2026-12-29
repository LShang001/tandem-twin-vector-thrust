/**
 * @file    elrs_telemetry.h
 * @module  固件/通信/ELRS 遥测
 * @brief   声明送往 ELRS 接收机的 CRSF 传感器回传任务
 * @details 输入：飞控状态、电池采样与 GNSS 快照；处理：按 CRSF 传感器类型编码并限流发送；
 *          输出：电池、姿态、高度/垂速、模式、GNSS 与温度帧。
 *          串口所有权与协议互斥由 RC 输入模块提供，本模块只在 CRSF 遥测获准时发送。
 * @theory  N/A（协议编码与遥测映射）
 * @ref     TandemVec_FCS/AGENTS.md ELRS 回传降载与模式帧纠错；CRSF 协议定义
 * @frame   姿态与速度输入使用飞控 FRD/NED 既有状态，CRSF 帧不携带坐标系标识
 * @units   字段缩放见各回传任务；串口可用空间为字节
 */
#pragma once

#include <stdint.h>

void sendElrsBatteryData();
void sendElrsAttitudeData();
void sendElrsBaroAltitudeData();
void sendElrsFlightModeData();
void sendElrsGpsData();
void sendElrsTempData();

/** @brief ELRS 遥测因 Serial1 TX 空间不足而跳过的帧数 */
uint32_t elrsTelemetryTxSkipCount();

// 记录本机实际提交的 6 类帧与字节数，不能作为遥控器已接收的证明。
struct ElrsTxStats {
  uint32_t battery=0, attitude=0, baro=0, mode=0, gps=0, temp=0, bytes=0;
};
const ElrsTxStats &elrsTxStats();
