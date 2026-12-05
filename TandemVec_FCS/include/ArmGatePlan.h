/**
 * @file    ArmGatePlan.h
 * @module  固件/控制（解锁门：地面检查、空中放行）
 * @brief   判定一次「锁定→解锁」请求是否需要先校验导航就绪
 * @details 固件有两类解锁需求互相冲突：
 *          ① 地面解锁必须拦——EKF 未收敛/导航未初始化时起飞，姿态不可信；
 *          ② 空中误上锁后必须能立刻解锁——否则电机停转、直接坠落。
 *          冲突点在于 g_ekf_converged 的判据含 `speed < 0.5 m/s`
 *          （见 navigation_task.cpp updateEkfConvergence），**飞行中恒为 false**，
 *          所以「每次都检查」会让空中永久锁死。
 *          本模块把判据收敛成单一事实源：只在「地面 + 锁定→解锁沿」要求检查。
 * @frame  N/A（纯标量判据，不涉坐标系）
 * @units   m（相对起飞点高度，向上为正）、m/s（NED 垂速，向下为正）
 * @note   空中判据刻意取宽松（宁可判成空中）：空中分支只放行不拦截，
 *         误判成空中只是少查一次；误判成地面却会把空中解锁拦掉，后果是坠机。
 *         地面静止时高度与垂速都在零附近，0.5 m / 0.5 m/s 足以区分。
 * @test   test_host/test_arm_gate.cpp
 * @see    flight_control.cpp 步骤 2 解锁开关段
 */
#ifndef TANDEMVEC_ARM_GATE_PLAN_H
#define TANDEMVEC_ARM_GATE_PLAN_H

#include <cmath>

namespace bfs {
namespace arming {

/** 相对起飞点高度超此值即判在空中 [m] */
constexpr float kInAirHeightM = 0.5f;
/** 垂速绝对值超此值即判在空中 [m/s]（NED 向下为正，取绝对值） */
constexpr float kInAirSpeedMps = 0.5f;

/**
 * @brief 按高度与垂速判定当前是否在空中
 * @param[in] height_up_m  相对起飞点高度，向上为正 [m]
 * @param[in] vel_down_mps NED 垂速，向下为正 [m/s]
 * @return true = 在空中（解锁请求一律放行）
 * @note 非有限输入判为**在空中**：解算异常时优先保证能解锁，
 *       而不是把一个可能正在飞行的状态锁死。
 */
inline bool isAirborneAtArmRequest(float height_up_m, float vel_down_mps)
{
    if (!std::isfinite(height_up_m) || !std::isfinite(vel_down_mps))
    {
        return true;
    }
    return std::fabs(height_up_m) > kInAirHeightM ||
           std::fabs(vel_down_mps) > kInAirSpeedMps;
}

/**
 * @brief 本次解锁请求是否需要校验导航就绪
 *
 * 只有同时满足三条才检查：当前处于锁定、请求解锁、且在地面。
 * 其余情况（已解锁、请求仍是锁、在空中）一律不检查。
 *
 * @param[in] currently_unlocked 固件当前解锁状态
 * @param[in] requested_unlocked 本次从通道解析出的解锁请求
 * @param[in] height_up_m        相对起飞点高度 [m]
 * @param[in] vel_down_mps       NED 垂速 [m/s]
 * @return true = 需要检查 g_ekf_converged 与 nav_system_initialized
 */
inline bool armGateRequiresNavReady(bool currently_unlocked,
                                    bool requested_unlocked,
                                    float height_up_m,
                                    float vel_down_mps)
{
    if (currently_unlocked || !requested_unlocked)
    {
        return false;
    }
    return !isAirborneAtArmRequest(height_up_m, vel_down_mps);
}

}  // namespace arming
}  // namespace bfs

#endif  // TANDEMVEC_ARM_GATE_PLAN_H