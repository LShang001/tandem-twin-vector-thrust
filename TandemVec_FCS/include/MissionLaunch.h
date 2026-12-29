/**
 * @file    MissionLaunch.h
 * @module  固件/局部任务返航
 * @brief   只在地面解锁沿封存可信的导航原点，空中禁止补设或移动返航点
 * @details 不参与解锁判定。导航原点或定位源变更后本架次不再允许返航。
 * @frame   WGS84 大地坐标，局部 NED 以此为原点
 * @units   rad、m、m/s
 * @ref     MOD-002、CTL-005、PROTOCOL-001
 * @test    test_host/test_flight_mission.cpp
 */
#pragma once
#include "ArmGatePlan.h"

namespace mission {
struct Reference {
  double lat, lon, alt;
  bool external;
};
class LaunchSite {
 public:
  // 与解锁门复用同一地面判据，空中重解锁仍可恢复人工控制，但不能把空中点当 HOME。
  void capture(Reference ref, bool trustedFix, float height, float downSpeed) {
    point_=ref;
    valid_=trustedFix && !bfs::arming::isAirborneAtArmRequest(height,downSpeed) &&
           std::isfinite(ref.alt) && std::fabs(ref.lat)<=1.5707963267948966 &&
           std::fabs(ref.lon)<=3.141592653589793;
  }
  bool observe(Reference ref, bool sameFlight) {
    // 比较保存的原始 double，不是两次 GNSS 测量。原点平移后即使后来移回也不恢复。
    valid_=valid_ && sameFlight && ref.external==point_.external &&
           ref.lat==point_.lat && ref.lon==point_.lon && ref.alt==point_.alt;
    return valid_;
  }
 private:
  Reference point_{};
  bool valid_=false;
};
inline LaunchSite &launchSite() { static LaunchSite site; return site; }
} // namespace mission
