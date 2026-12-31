/**
 * @file test_gs_pilot_plan.cpp
 * @module 固件/地面站会话宿主回归
 * @brief GsPilotPlan.h 纯地面站控制计划宿主单测：租约超时、CH10 合成边沿、目标给定映射往返精度与保护门。
 */
#include "GsPilotPlan.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace bfs::gspilot;

static void makeReq(uint8_t *buf, uint8_t cmd, uint16_t seq, float a, float b, float c, float d) {
    buf[0] = kVersion;
    buf[1] = cmd;
    wrLe16(buf + 2, seq);
    wrF32(buf + 4, a); wrF32(buf + 8, b); wrF32(buf + 12, c); wrF32(buf + 16, d);
}

static bool send(Session &s, uint32_t now, const Env &env, uint8_t cmd, float a, float b = 0, float c = 0, float d = 0, uint16_t seq = 1) {
    uint8_t req[20], rep[32];
    makeReq(req, cmd, seq, a, b, c, d);
    bool ok = s.handle(now, req, sizeof(req), env, rep);
    assert(ok);
    assert(rep[0] == kVersion && rep[1] == cmd && rdLe16(rep + 2) == seq);
    return rep[4] == kOk;
}

static void testLeaseAndArmGates() {
    Session s;
    Env env{true, true, false, 0, 0, 0, 0};  // 地面、导航就绪、未解锁
    uint8_t req[20], rep[32];

    // 错误长度 / NaN 不刷新时间戳
    assert(!s.handle(100, req, 10, env, rep));
    makeReq(req, kCmdHeartbeat, 1, NAN, 0, 0, 0);
    assert(!s.handle(100, req, 20, env, rep));
    assert(!s.seen);

    // 未开会话不能解锁
    assert(!send(s, 100, env, kCmdArm, 1.0f));
    // 开会话 + 无效导航门拒绝解锁
    assert(send(s, 110, env, kCmdSession, 1.0f));
    Env no_nav = env; no_nav.nav_ready_arm = false;
    assert(!send(s, 120, no_nav, kCmdArm, 1.0f));
    no_nav.on_ground = false;
    assert(!send(s, 121, no_nav, kCmdArm, 1.0f));
    assert(!s.arm_req);

    // 正常软件解锁 -> 推进使能；合成 CH10 先低（避开 990-1010）后高
    assert(send(s, 130, env, kCmdArm, 1.0f));
    assert(s.arm_req && s.armWanted(130, true));
    uint16_t p0 = s.ch10Permission(130);
    assert(p0 >= 950 && p0 <= 1250 && !(p0 >= 990 && p0 <= 1010));
    // 模拟手机以 100 ms 周期心跳维持链路租约跨过 400 ms 低电平驻留窗口
    assert(send(s, 200, env, kCmdHeartbeat, 0));
    assert(send(s, 300, env, kCmdHeartbeat, 0));
    assert(send(s, 400, env, kCmdHeartbeat, 0));
    assert(send(s, 505, env, kCmdHeartbeat, 0));
    assert(s.ch10Permission(509) == p0);
    assert(s.ch10Permission(510) == (uint16_t)kSwitchHighUs);

    // 未解锁前不允许开推进
    assert(!send(s, 140, env, kCmdIgnite, 1.0f));
    Env armed_env = env; armed_env.armed = true;
    assert(send(s, 150, armed_env, kCmdIgnite, 1.0f));
    assert(s.igniteWanted(200));

    // 350 ms 链路超时：地面自动撤 arm_req 和 ignite_req、关会话
    s.updateLease(150 + kLinkTimeoutMs + 1, true);
    assert(!s.sessionActive(150 + kLinkTimeoutMs + 1));
    assert(!s.igniteWanted(150 + kLinkTimeoutMs + 1));
    assert(!s.arm_req);
    assert(s.ch10Permission(600) == 1500);

    // 空中断链绝不撤 arm_req（防空中停电机坠落）
    Session air_s;
    Env air_env{false, true, true, 0, 0, 5, 0};  // 空中
    assert(send(air_s, 1000, air_env, kCmdSession, 1.0f));
    assert(send(air_s, 1010, air_env, kCmdArm, 1.0f));
    assert(send(air_s, 1020, air_env, kCmdIgnite, 1.0f));
    air_s.updateLease(1020 + kLinkTimeoutMs + 100, false);
    assert(air_s.armWanted(9999, false));       // 空中保留解锁请求
    assert(!air_s.igniteWanted(9999));          // 推进授权随断链撤销
    // 空中主动 disarm 被拒绝
    assert(send(air_s, 2000, air_env, kCmdSession, 1.0f));
    assert(send(air_s, 2010, air_env, kCmdArm, 1.0f));
    assert(!send(air_s, 2020, air_env, kCmdArm, 0.0f));
}

static void testSetpointMappingsRoundTrip() {
    Session s;
    Env env{true, true, true, 0, 0, 2.5f, 0};
    assert(send(s, 10, env, kCmdSession, 1.0f));

    // 目标姿态：roll/pitch 经 FC mapFloat 还原完全一致
    const float roll_in = 12.5f, pitch_in = -8.0f;
    assert(send(s, 20, env, kCmdAttitude, roll_in, pitch_in, 0.0f));
    assert(s.ctrl_mode == kModeAttitude);
    assert(s.modeChannelUs() == 1500.0f);  // AUTO_ALTITUDE
    Sticks st = s.sticks(20, 0.0f);
    const float roll_t = mapLinear(st.roll_us, 988.0f, 2012.0f, -kMaxAngleDeg, kMaxAngleDeg);
    const float pitch_t = mapLinear(st.pitch_us, 988.0f, 2012.0f, kMaxAngleDeg, -kMaxAngleDeg);
    assert(std::fabs(roll_t - roll_in) < 1e-3f);
    assert(std::fabs(pitch_t - pitch_in) < 1e-3f);
    assert(s.sticks(20, 0).throttle_us == 1500.0f);

    // 目标速度：非零航向下 NED 速度 -> 机体杆 -> bodyToNed 还原 N/E 速度一致
    int idx = 0;
    for (float yaw : {0.0f, 0.7f, -1.3f, 2.4f}) {
        const uint32_t base = 1000u + static_cast<uint32_t>(idx++) * 1000u;
        const float vn_in = 0.6f, ve_in = -0.4f, vz_in = 0.4f;
        assert(send(s, base, env, kCmdVelocity, vn_in, ve_in, vz_in, 0.0f));
        assert(s.ctrl_mode == kModeVelocity && s.modeChannelUs() == 1650.0f);
        Sticks sv = s.sticks(base, yaw);
        // 与 flight_control.cpp 1423–1446 完全相同的映射算回 body_vel
        const float body_x = sv.pitch_us > 1525.0f
            ? mapLinear(sv.pitch_us, 1525.0f, 2012.0f, 0.f, kMaxHorizVelMs)
            : mapLinear(sv.pitch_us, 988.0f, 1475.0f, -kMaxHorizVelMs, 0.f);
        const float body_y = sv.roll_us > 1525.0f
            ? mapLinear(sv.roll_us, 1525.0f, 2012.0f, 0.f, kMaxHorizVelMs)
            : mapLinear(sv.roll_us, 988.0f, 1475.0f, -kMaxHorizVelMs, 0.f);
        const float cy = std::cos(yaw), sy = std::sin(yaw);
        const float vn_back = body_x * cy - body_y * sy;
        const float ve_back = body_x * sy + body_y * cy;
        assert(std::fabs(vn_back - vn_in) < 1e-3f);
        assert(std::fabs(ve_back - ve_in) < 1e-3f);
        // 垂速还原：throttle_mapped_percent -> 60..100 mapFloat 到 m/s
        const float pct = mapLinear(sv.throttle_us, 988.0f, 2012.0f, 0.f, 100.f);
        const float vz_back = mapLinear(pct, 60.f, 100.f, 0.f, kMaxVertVelMs);
        assert(std::fabs(vz_back - vz_in) < 1e-2f);

        // 设定值超过 500 ms 未更新但会话仍心跳在线 -> 杆回中悬停
        // 在 400 ms 处仅发心跳续链路租约（不刷新设定值），验证设定值保鲜独立生效
        assert(send(s, base + 400, env, kCmdHeartbeat, 0));
        assert(s.spFresh(base + 500));
        assert(!s.spFresh(base + 501));
        Sticks held = s.sticks(base + 501, yaw);
        assert(held.roll_us == 1500.0f && held.pitch_us == 1500.0f && held.throttle_us == 1500.0f);
    }

    // 目标位置与高度给定字段与开关
    assert(send(s, 6000, env, kCmdPosition, 4.5f, -3.0f, 5.5f, 0.0f));
    assert(s.overridePos(6000) && s.posNorth() == 4.5f && s.posEast() == -3.0f);
    assert(s.overrideAlt(6000) && s.targetAlt() == 5.5f);
    assert(send(s, 6100, env, kCmdAltitude, 6.0f, 0.0f));
    assert(!s.overridePos(6100) && s.overrideAlt(6100) && s.targetAlt() == 6.0f);

    // 50 次连续通信模拟高频率无拒绝
    for (uint16_t i = 0; i < 50; ++i) {
        assert(send(s, 2000 + i * 50, env, kCmdHeartbeat, 0, 0, 0, 0, i + 10));
    }
}

int main() {
    testLeaseAndArmGates();
    testSetpointMappingsRoundTrip();
    std::printf("test_gs_pilot_plan: ALL PASSED\n");
    return 0;
}
