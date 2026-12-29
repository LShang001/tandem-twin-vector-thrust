/**
 * @file    rc_position.h
 * @module  固件/遥控回传
 * @brief   CRSF 与 MAVLink 共用的只读位置源，注入期间绝不读取旧 UBX 位置
 * @details 只有明确标为 SIM 的飞手专用镜像允许回传仿真定位。读取不消费导航历元。
 * @frame   WGS-84 经纬度、NED 速度。@units deg、m、m/s
 * @ref     MOD-002、VER-014、PROTOCOL-001
 */
#pragma once
#include "state_data.h"
#include "navigation_task.h"
#include "hil_gnss_input.h"
#include <cmath>

namespace rc_position {
struct Fix {
  double lat=0, lon=0;
  float alt=0, vn=0, ve=0, vd=0;
  uint8_t quality=0, sv=0;
  bool valid() const { return quality>=3; }
  float speed() const { return std::sqrt(vn*vn+ve*ve); }
  float course() const {
    // @formula χ = atan2(vE,vN)，转为从北顺时针 [0,360) 的地面航迹角。@ref MOD-002 `0
    if (speed()<.05f) return 0.f;
    float deg=std::atan2(ve,vn)*57.2957795f;
    if (deg<0) deg+=360.f;
    return deg>=360.f ? 0.f : deg;
  }
};

inline Fix latest() {
  Fix out;
  if (g_hil_mode) {
#ifdef BFS_PILOT_HIL_ONLY
    const auto *sample=g_hil_gnss.peek(millis());
    if (!sample || sample->frame.fix<3) return {};
    const auto &f=sample->frame;
    // @formula deg=rad·180/π。仿真站点海拔约定与 popNavigationGnssEpoch 相同。@ref MOD-002、VER-014
    out={f.lat_rad*57.29577951308232,f.lon_rad*57.29577951308232,f.alt_wgs84_m,
         f.vn,f.ve,f.vd,uint8_t(f.fix),uint8_t(f.num_sv)};
#else
    return {};
#endif
  } else {
    if (!isGnssDataFreshForNav() || ubx.fix()<bfs::Ubx::FIX_3D) return {};
    out={ubx.lat_deg(),ubx.lon_deg(),float(ubx.alt_msl_m()),ubx.north_vel_mps(),ubx.east_vel_mps(),
         ubx.down_vel_mps(),uint8_t(ubx.fix()),uint8_t(ubx.num_sv())};
  }
  if (!(std::abs(out.lat)<=90. && std::abs(out.lon)<=180. && out.alt>=-1000 && out.alt<=64000 &&
        std::abs(out.vn)<1000 && std::abs(out.ve)<1000 && std::abs(out.vd)<1000 && out.sv<=127)) return {};
  return out;
}
} // namespace rc_position
