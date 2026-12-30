/**
 * @file s05_link.h
 * @module 飞控/共轴机载制导/运行期绑定
 * @brief UART5 默认 S05。仅共轴统一镜像正常飞行可授权接管。
 * @details 导航仅向会话复制本拍数据。切换协议只在地面执行，仿真与地面站任务不接受此链路控制。
 * @frame 天线相对 IMU 为 FRD 前右下。位置、速度为 NEU 北东上，指令为 UEN 上东北。
 * @units rad、deg、m、m/s、m/s²、ms @ref MOD-002 §0、S05-机载制导协议
 */
#pragma once
#include "RunMode.h"
#include "state_data.h"
#include "S05Session.h"

namespace s05 {
inline Session &session() { static Session s;return s; }
inline bool selected() {return !run_mode::bench() && g_onboard_link_proto==kProtocol;}

/// 点火许可和外部任务许可在制导模式中保持关闭。CH6 只作为制导请求。
inline bool physicalReady() {
#ifndef BFS_UNIFIED_RUN_MODE
  // 没有独立物理接收机新鲜度的构型只发布遥测，不能接管控制。
  return false;
#else
  const auto &radio=run_mode::physical();
  return selected() && run_mode::outputs() && !g_hil_mode && isLinkUp && !failsafe_in_flight &&
      radio.seen && uint32_t(millis()-radio.last)<=run_mode::kFreshMs &&
      raw_rc_values[4]>1500 && raw_rc_values[4]<2100 &&
      raw_rc_values[5]>=900 && raw_rc_values[5]<2100 &&
      raw_rc_values[6]>1750 && raw_rc_values[6]<2100 &&
      raw_rc_values[7]>=900 && raw_rc_values[7]<=1750 &&
      raw_rc_values[8]>=900 && raw_rc_values[8]<1500 && raw_rc_values[9]<1750;
#endif
}
inline bool realOrigin() {
  return nav_data_source==NavDataSource::INTERNAL && nav_system_initialized &&
      is_origin_lla_set && nav_has_real_gnss_anchor && !nav_initialized_with_fake_origin &&
      std::abs(origin_lat_deg)>0 && std::abs(origin_lat_deg)<=90 &&
      std::abs(origin_lon_deg)>0 && std::abs(origin_lon_deg)<=180 && std::abs(origin_alt_m)<10000;
}
inline bool navigationReady() {
  return realOrigin() && g_imu_health_state<2 && g_heading_hold_allowed && !g_pos_hold_degraded && !g_pos_hold_reanchor &&
      !g_nav_tilt_hard && g_gnss_outage_age_s>=0.f && g_gnss_outage_age_s<.5f;
}
#ifdef BFS_UNIFIED_RUN_MODE
inline void setLever() {
  // 安装几何属于机体。切换串口协议保持相同的导航参考点，台架真值已经在 IMU 处。
  Eigen::Vector3f arm(kLeverX,kLeverY,kLeverZ);
  if (run_mode::bench()) arm.setZero();
  nav_ekf.gnss_lever_arm_body_m(arm);
}
#endif
inline bool leverApplied() {
  const auto actual=nav_ekf.gnss_lever_arm_body_m();
  return actual[0]==kLeverX && actual[1]==kLeverY && actual[2]==kLeverZ;
}
inline void observe(const bfs::UbxEpoch &e,bool accepted) {
  if (!selected() || g_hil_mode || nav_data_source!=NavDataSource::INTERNAL) return;
  Session &s=session();
  if (!e.has_pvt_eoe || e.pvt_tow_ms!=e.eoe_tow_ms) {
    // NMEA 兜底时标是 UTC 日内毫秒，不能拿它和动平台 GPS 周内时刻配对。
    s.usable=false; s.pending=false; ++s.badEpochs;
    return;
  }
  s.capture({e.pvt_tow_ms,e.receive_time_us,uint8_t(e.fix),e.lat_deg,e.lon_deg,e.alt_wgs84_m,
             e.east_vel_mps,e.north_vel_mps,-e.down_vel_mps,e.horz_acc_m,e.vert_acc_m,e.spd_acc_mps},
             accepted,millis(),micros());
}
} // namespace s05
