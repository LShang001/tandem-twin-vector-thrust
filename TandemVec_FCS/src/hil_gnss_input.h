/**
 * @file    hil_gnss_input.h
 * @module  固件/输入适配
 * @brief   存放可消费一次的 HIL GNSS 样本
 * @details 履行最新样本优先语义，在收帧处记时。消费后保留新鲜度和定位等级，
 *          供导航在下一次收帧前判断链路状态。会话切换或超时清除样本。
 * @theory  N/A（观测数据搬运和生命周期）
 * @frame   WGS84 LLA；速度 NED（北东地）
 * @units   rad、deg、m、m/s、ms、µs
 * @see     hil_link.h、gnss_receiver.cpp、navigation_task.cpp
 */
#pragma once

#include "hil_link.h"

class HilGnssInput
{
public:
  struct Sample
  {
    hil_link::GnssFrame frame;
    uint32_t received_ms;
    uint32_t received_us;
  };

  void publish(const hil_link::GnssFrame &frame, uint32_t now_ms, uint32_t now_us)
  {
    sample_ = {frame, now_ms, now_us};
    pending_ = true;
  }

  bool fresh(uint32_t now_ms) const
  {
    return sample_.frame.valid && (now_ms - sample_.received_ms) <= hil_link::kGnssTimeoutMs;
  }

  int8_t fix() const { return sample_.frame.fix; }

  void expire(uint32_t now_ms)
  {
    if (!fresh(now_ms))
    {
      sample_.frame.valid = false;
      pending_ = false;
    }
  }

  // 只读遥测不取走导航的待消费历元，已经消费过的样本在新鲜窗口内仍可显示。
  const Sample *peek(uint32_t now_ms) const { return fresh(now_ms) ? &sample_ : nullptr; }

  const Sample *take(uint32_t now_ms)
  {
    if (!pending_ || !fresh(now_ms))
    {
      return nullptr;
    }
    pending_ = false;
    return &sample_;
  }

private:
  Sample sample_{};
  bool pending_ = false;
};
