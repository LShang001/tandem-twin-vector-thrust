/**
 * @file    rc_receiver.h
 * @module  固件/遥控接收机
 * @brief   声明遥控接收机轮询、链路回调和诊断接口
 * @details 主循环按调度顺序轮询 Serial1；调试命令和灯效读取同一接收机状态。
 * @theory  N/A（协议与链路入口）
 * @frame   N/A（通道编号）
 * @units   PWM 等效值 µs，链路计数无量纲，时间 ms
 */
#pragma once

#include <Arduino.h>
#include <cstdint>

struct RcLinkDiagnostics
{
  bool ever_linked;
  bool crsf_stats_seen;
  float link_quality;
  std::uint32_t stats_frames;
  std::uint32_t last_stats_ms;
};

/// @brief 按构建配置打开接收机串口并安装回调。
void rcInputBegin();
/// @brief 按当前协议轮询接收机。注入遥控的 HIL 跳过，真遥控专用 HIL 保持轮询。
void rcInputPoll();
/// @brief 当前输入协议编号（0=CRSF，1=MAVLink）。
uint8_t rcInputProto();
/// @brief 切换输入协议和波特率，重新等待首帧。
void rcInputSetProto(uint8_t proto);
/// @brief 当前串口协议是否允许 CRSF 回传。
bool crsfTelemetryAllowed();
/// @brief 取链路诊断快照。
RcLinkDiagnostics rcLinkDiagnostics();
/// @brief 分发接收机调试命令；处理后返回 true。
bool handleRcDebugCommand(Uart &serial, const char *line);

/// @brief 建链时发布链接正常并清除失控状态。
void linkUpCallback();
/// @brief 断链时应用现有的地面或空中通道计划。
void linkDownCallback();
/// @brief 以当前配置打开接收机串口，保留旧启动入口。
void setup_crsf_uart();
