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
 * @note   高度漂移不能证明本次启动曾经飞行。仅已经实际解锁的航段保留原空中恢复特例。
 * @test   test_host/test_arm_gate.cpp
 * @see    flight_control.cpp 步骤 2 解锁开关段
 */
#ifndef TANDEMVEC_ARM_GATE_PLAN_H
#define TANDEMVEC_ARM_GATE_PLAN_H

#include <cmath>
#include <stdint.h>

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
 * @return true = 存在空中风险，禁止将此结果单独作为解锁放行依据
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

/** 只记录已通过所有解锁门的上一拍。冷启动、台架结束均无空中恢复资格。
 *  上锁后连续静止且低垂速满 3 s 清除资格；短时误锁不等待静止确认。 */
struct RecoveryHistory {
    bool admitted = false;
    bool settling = false;
    uint32_t since = 0;
    void observe(bool armed, bool stationary, float down, uint32_t now) {
        if (armed) admitted = true;
        if (armed || !admitted || !stationary || !std::isfinite(down) || std::fabs(down) > kInAirSpeedMps) {
            settling = false;
            return;
        }
        if (!settling) { settling = true; since = now; }
        if (now - since >= 3000U) { admitted = false; settling = false; }
    }
};

/**
 * @brief 本次解锁请求是否需要校验导航就绪
 *
 * 首次解锁和已静置上锁后的新请求必查。只有有历史且存在空中风险的恢复请求可免查。
 * @param[in] recoveryEligible 当前航段曾实际解锁且未确认静置上锁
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
                                    float vel_down_mps,
                                    bool recoveryEligible)
{
    if (currently_unlocked || !requested_unlocked)
    {
        return false;
    }
    return !recoveryEligible || !isAirborneAtArmRequest(height_up_m, vel_down_mps);
}

/**
 * @brief 地面「锁定→解锁」被判定需要检查导航就绪后，计算本次是否放行
 * @param[in] ekf_converged 通用 g_ekf_converged（含三维位置 σ<10 m 连续 3 s）
 * @param[in] indoor_baro_arm_ready 假原点气压相对高度专用收敛（垂向/姿态/速度/3s 满足且气压新鲜）
 * @param[in] nav_initialized 导航系统是否已初始化
 * @return true = 导航就绪可放行；false = 拒绝地面解锁
 * @note 两条就绪路径是「或」关系且都必须 nav_initialized=true：通用 GNSS/真原点路径零变化；
 *       仅当室内假原点下水平位置 σ 不可观时，允许使用独立的垂向气压收敛判据作为替代。
 * @test test_host/test_arm_gate.cpp
 */
inline bool navReadyForGroundArm(bool ekf_converged,
                                 bool indoor_baro_arm_ready,
                                 bool nav_initialized)
{
    if (!nav_initialized)
    {
        return false;
    }
    return ekf_converged || indoor_baro_arm_ready;
}

}  // namespace arming
}  // namespace bfs

#endif  // TANDEMVEC_ARM_GATE_PLAN_H
