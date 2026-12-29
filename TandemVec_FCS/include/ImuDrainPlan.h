/**
 * @file ImuDrainPlan.h
 * @module 固件/IMU 采集
 * @brief 按队列快照计算本轮消费量。
 * @details 不依赖芯片与主机时钟同步，保留超过 16 帧时只留最近 8 帧的延迟保护。
 * @theory N/A
 * @frame N/A
 * @units 帧
 */
#pragma once
#include <stddef.h>
namespace bfs {
struct ImuDrainPlan { size_t discard, consume; };
inline ImuDrainPlan planImuDrain(size_t queued) {
  return queued > 16U ? ImuDrainPlan{queued - 8U, 8U} : ImuDrainPlan{0U, queued};
}
} // namespace bfs
