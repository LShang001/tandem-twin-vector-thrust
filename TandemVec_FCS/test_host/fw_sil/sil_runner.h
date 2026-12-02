/**
 * @file    sil_runner.h
 * @module  固件/宿主 SIL（五模块公共运行器）
 * @brief   把指令输入、传感注入、固件、执行器、被控对象五块的调用顺序固定下来，
 *          各入口只填自己那五块的实现，不再手抄循环骨架。
 * @details 每拍顺序：指令输入 → 传感注入 → runGNCExecutive() → 执行器响应 → 被控对象积分。
 *          固件（模块 2）由运行器统一调用，入口不提供 hook，保证所有入口跑同一份
 *          runGNCExecutive()，不会因手抄漏调或调错顺序。
 *          数值失效检测在 plant 之后、post 之前；返回 true 即中止并返回 1。
 * @note    本头文件不引入平台相关代码；UDP/实时节流等入口特有逻辑放在 post hook。
 * @see     sil_flight_state.h（飞行状态前置条件）、fw_sil_guidance_main.cpp
 */
#pragma once
#include "flight_control.h" // runGNCExecutive()
#include <functional>

namespace bfs::sil {

/** @brief 五模块 hook 集合。未填的 hook 跳过（固件除外，固件必调）。 */
struct SilModules
{
  /// 模块 1：指令输入（RC 通道 + 制导指令），在固件之前
  std::function<void(float t_s, int tick)> command;
  /// 模块 3：传感注入（plant 真值 → 传感器读数），在固件之前
  std::function<void(float t_s, int tick)> sensor;
  /// 模块 4：执行器响应（固件输出 → 物理执行器状态），在固件之后
  std::function<void(float t_s, int tick, float dt_s)> actuator;
  /// 模块 5：被控对象积分（执行器力/力矩 → 下一步物理状态）
  std::function<void(float t_s, int tick, float dt_s)> plant;
  /// 每拍末尾：日志 / 状态回传 / 实时节流（可选）
  std::function<void(float t_s, int tick)> post;
  /// 数值失效检测：返回 true 表示应中止（在 plant 之后调用）
  std::function<bool(float t_s, int tick)> abort_check;
};

/**
 * @brief 运行五模块闭环。
 * @param dt_s  仿真步长（秒）
 * @param steps 总步数
 * @param m     五模块 hook
 * @return 0 正常跑完；1 数值失效中止
 */
inline int runSilLoop(float dt_s, int steps, const SilModules &m)
{
  for (int k = 0; k < steps; ++k)
  {
    const float t = k * dt_s;
    if (m.command) m.command(t, k);
    if (m.sensor) m.sensor(t, k);
    runGNCExecutive(); // 模块 2：固件，所有入口共用
    if (m.actuator) m.actuator(t, k, dt_s);
    if (m.plant) m.plant(t, k, dt_s);
    if (m.abort_check && m.abort_check(t, k)) return 1;
    if (m.post) m.post(t, k);
  }
  return 0;
}

} // namespace bfs::sil
