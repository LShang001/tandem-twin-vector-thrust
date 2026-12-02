/**
 * @file    sil_flight_state.h
 * @module  测试/宿主 SIL（飞行状态前置条件集中声明）
 * @brief   所有 SIL 入口共用的「飞控可解锁飞行」前置条件，一处声明
 * @details 为什么要有这个文件：
 *          固件首次解锁门要求 nav_ready = g_ekf_converged && nav_system_initialized，
 *          定点/制导还要求航向可观（g_pos_hold_degraded=false）、原点已设。
 *          这些前置条件此前在 6 个 SIL 入口里各手抄一遍，2026-12-03 实测抄漏两处
 *          （guidance 入口、mode_main 场景 A 漏 g_ekf_converged → arm 恒 0 →
 *          电机不转 → 自由落体到 -16 km，但 mode/sf_up 全对，极难看出）。
 *          现在所有入口只允许调本函数，tools/check-sil-prereq.py 守卫禁止手抄。
 * @theory  首次解锁门见 src/flight_control.cpp updateControlInputs 步骤 2；
 *          航向可观门控见 navigation_task.cpp 与 HeadingAidingGate.h
 * @frame   N/A（只设标志与原点，不改坐标系）
 * @units   原点经纬度 deg、高度 m
 * @note    ★ 不走真实导航任务的入口（直接注入理想姿态/位置）必须调用本函数。
 *          走真实 handleNavigationSystem() 的路径（--real-nav）**不要调**——
 *          那条路径要让 g_ekf_converged 由真实收敛逻辑更新，预设就等于绕过门。
 *          判据：入口里若没有调用 handleNavigationSystem()，就必须调本函数。
 * @see     tools/check-sil-prereq.py、test_host/fw_sil/README.md §13
 */
#pragma once
#include "state_data.h"

namespace bfs::sil
{

/**
 * @brief 声明飞控处于「可解锁飞行」状态（解锁门 + 位置闭环的全部前置条件）
 * @param[in] lat_deg 原点纬度（默认站点 28.2°N，与 mag_reference.h 一致）
 * @param[in] lon_deg 原点经度（默认站点 112.9°E）
 * @param[in] alt_m   原点高度（默认 50 m）
 * @note 五项一个不能少：isLinkUp（RC 链路）、failsafe_in_flight=false（非失控）、
 *       nav_system_initialized + g_ekf_converged（首次解锁门两项）、
 *       is_origin_lla_set（相对位置基准）、g_pos_hold_degraded=false（航向可观，
 *       否则 AUTO_POSITION/GUIDED 被降级成 AUTO_ALTITUDE）。
 */
inline void declareFlightReady(double lat_deg = 28.2, double lon_deg = 112.9,
                               double alt_m = 50.0)
{
  isLinkUp = true;
  failsafe_in_flight = false;
  nav_system_initialized = true;   // 首次解锁门第二项
  g_ekf_converged = true;          // 首次解锁门第一项（历史上最容易漏的一项）
  g_ekf_converged_s = 10.0f;       // 收敛持续秒数（门不用，遥测/其他门控用）
  g_nav_tilt_sigma_deg = 1.0f;     // 倾角 σ（旧四项门残留，保持 failsafe 入口原行为）
  is_origin_lla_set = true;        // 相对位置基准
  g_pos_hold_degraded = false;     // 航向可观：允许 AUTO_POSITION/GUIDED 水平闭环
  origin_lat_deg = lat_deg;
  origin_lon_deg = lon_deg;
  origin_alt_m = alt_m;
}

} // namespace bfs::sil
