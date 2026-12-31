/**
 * @file GsPilotPlan.h
 * @module 固件/地面站全双工控制计划
 * @brief 纯地面站（手机经 LinkHub 网关，无实体 RC）会话授权、软件解锁与多目标给定的纯判据层。
 * @details 仅在编译宏 BFS_GS_ONLY_MISSION_ARM 打开时由 flight_control.cpp / communication.cpp 接入；
 *          默认不编译，原 RC/CH10 授权与失联保护行为逐位不变。本文件不依赖 Arduino，可直接宿主单测。
 * @frame 位置/水平速度取局部 NED（北 n、东 e），高度与垂直速度向上为正 u；目标 roll/pitch 角度单位 deg，
 *        符号与遥测 0x03（AHRS roll/pitch）一致；航向 yaw_rad 为 rad（北零顺时针，同 AHRS_Packet.Heading）。
 * @units ms、s、us（PWM 微秒）、m、m/s、deg、deg/s
 * @ref PROTOCOL-001、MOD-002 §0、ArmGatePlan.h、FlightMission.h、HeadingRotation.h
 * @test test_host/test_gs_pilot_plan.cpp
 */
#ifndef TANDEMVEC_GS_PILOT_PLAN_H
#define TANDEMVEC_GS_PILOT_PLAN_H

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace bfs {
namespace gspilot {

constexpr uint8_t kFuncReq = 0xC4;     // AnoCom 上行：地面站控制请求（全仓未占用的功能码）
constexpr uint8_t kFuncResp = 0xC5;    // AnoCom 下行：地面站状态回执
constexpr uint8_t kVersion = 1;
constexpr uint16_t kReqBytes = 20;     // 1 ver + 1 cmd + 2 seq + 4×float32
constexpr uint16_t kRespBytes = 32;    // 8 字节头 + 6×float32（height,sa,sb,sc,sd,setpoint_age_ms）

// 链路租约：手机前台循环以 10–20 Hz 发指令；超过 350 ms 无任何有效 GCS 帧判会话断链
constexpr uint32_t kLinkTimeoutMs = 350;
// 设定值保鲜：超过 500 ms 未收到新的目标给定（纯心跳不算），回退到安全悬停/水平保持
constexpr uint32_t kSetpointTimeoutMs = 500;
// 合成 CH10 授权低电平驻留：须满足 FlightMission 的 >=300 ms 要求，取 400 ms
constexpr uint32_t kLowDwellMs = 400;
// 避开 FlightMission 排除的 990–1010 µs 区间，取干净低/高位 PWM
constexpr float kSwitchLowUs = 1100.0f;
constexpr float kSwitchHighUs = 1900.0f;

// 与 state_data.cpp 控制常量保持一致（包线内插值反算杆量）
constexpr float kMaxAngleDeg = 30.0f;      // MAX_ANGLE_COMMAND
constexpr float kMaxHorizVelMs = 1.5f;     // MAX_LOITER_SPEED_CMD
constexpr float kMaxVertVelMs = 1.0f;      // MAX_TARGET_ALTITUDE_RATE
constexpr float kLoiterDzUs = 25.0f;       // RC_LOITER_DEADZONE
constexpr float kLoiterMaxDevUs = 512.0f;  // 2012-1500 / 1500-988
constexpr float kYawCmdMaxDps = 120.0f;    // 手机偏航给定缩放上限（经固件 RC 曲线与限幅）

enum CtrlMode : uint8_t {
    kModeHold = 0,      // 释放直接给定：AUTO_POSITION 悬停保持当前位置（也供任务接管）
    kModeAttitude = 1,  // 目标姿态：AUTO_ALTITUDE 定高 + roll/pitch 目标角 + yaw 速率
    kModeVelocity = 2,  // 目标速度：AUTO_POSITION 水平杆映射 N/E 速度 + 油门杆映射垂速
    kModePosition = 3,  // 目标位置：AUTO_POSITION 死区分支注入 targetNorth/East 与 target_altitude
    kModeAltitude = 4,  // 目标高度：AUTO_POSITION 水平保持 + 注入 target_altitude
};

enum Result : uint8_t {
    kOk = 0,
    kBadArgs = 1,
    kNoSession = 2,
    kRefused = 3,
};

enum Command : uint8_t {
    kCmdSession = 1,     // a: 1 开启 GCS 会话（重启 CH10 低→高序列）/ 0 关闭会话
    kCmdArm = 2,         // a: 1 地面/空中请求解锁 / 0 地面解锁撤销（空中拒绝上锁）
    kCmdIgnite = 3,      // a: 1 推进使能（须已解锁且会话在线）/ 0 关推进使能
    kCmdMode = 4,        // a: CtrlMode 0..4（选择当前给定模态）
    kCmdAttitude = 10,   // a roll_deg, b pitch_deg, c yaw_dps（并切到 kModeAttitude）
    kCmdVelocity = 11,   // a vn(m/s北), b ve(m/s东), c vz(m/s向上), d yaw_dps（并切到 kModeVelocity）
    kCmdPosition = 12,   // a 目标北 m, b 目标东 m, c 目标高度 m, d yaw_dps（并切到 kModePosition）
    kCmdAltitude = 13,   // a 目标高度 m, b yaw_dps（并切到 kModeAltitude）
    kCmdHold = 14,       // 释放直接给定回位置悬停（kModeHold）
    kCmdProtoSwitch = 200, // 由传输层处理：UART8 AnoCom↔MAVLink 运行时切换（回执后延时切换）
    kCmdHeartbeat = 99,  // 仅续租会话心跳（不刷新设定值保鲜时间）
};

// 由调用方传入的纯环境快照（避免本头依赖固件全局变量，便于宿主测试）
struct Env {
    bool on_ground;        // !isAirborneAtArmRequest(height, vel_down)：非有限输入保守判空中
    bool nav_ready_arm;    // 与 ArmGatePlan::navReadyForGroundArm 相同（EKF/室内气压相对收敛且 nav 初始化）
    bool armed;            // 当前 g_is_unlocked
    float cur_n, cur_e, cur_u;  // 当前相对位置 m（仅诊断回传高度用）
    uint8_t fc_mode;       // 当前 ControlMode 枚举值（诊断回传）
};

inline uint16_t rdLe16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}
inline void wrLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}
inline float rdF32(const uint8_t *p) {
    uint32_t u = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
                 (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
    float f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
}
inline void wrF32(uint8_t *p, float f) {
    uint32_t u = 0;
    std::memcpy(&u, &f, sizeof(f));
    p[0] = static_cast<uint8_t>(u & 0xFF);
    p[1] = static_cast<uint8_t>((u >> 8) & 0xFF);
    p[2] = static_cast<uint8_t>((u >> 16) & 0xFF);
    p[3] = static_cast<uint8_t>((u >> 24) & 0xFF);
}

inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

// 与 flight_control.cpp 使用的 mapFloat 完全一致的线性映射（含限幅）
inline float mapLinear(float x, float in_min, float in_max, float out_min, float out_max) {
    if (in_max == in_min) return out_min;
    float y = (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
    return out_min < out_max ? clampf(y, out_min, out_max) : clampf(y, out_max, out_min);
}

// 机身水平速度反解为杆位：严格逆映射 flight_control.cpp 1426–1431 的分段 mapFloat
// @formula v>0: stick = 1525 + (v/vmax)*(2012-1525)；v<0: stick = 1475 - (|v|/vmax)*(1475-988)；死区中心 1500
inline float velToStick(float v, float vmax) {
    if (std::fabs(v) < 0.02f) return 1500.0f;
    if (v > 0.f) return 1525.0f + clampf(v / vmax, 0.f, 1.f) * (2012.0f - 1525.0f);
    return 1475.0f - clampf(-v / vmax, 0.f, 1.f) * (1475.0f - 988.0f);
}

// 目标垂速（向上正 m/s）反解为油门杆：逆映射 throttle_mapped_percent 及 60/40% 死区
// @formula v>0: pct = 60 + (v/vmax)*40；v<0: pct = 40 + (v/vmax)*40（v<0 为负）；thr_us = 988 + pct*10.24
inline float vzToThrottle(float vz, float vmax) {
    if (std::fabs(vz) < 0.03f) return 1500.0f;
    const float vv = clampf(vz / vmax, -1.f, 1.f);
    // 正半支从 60% 向上延伸、负半支从 40% 向下延伸，均与 FC 的 40–60% 死区边界连续相接
    const float pct = vv > 0.f ? (60.0f + vv * 40.0f) : (40.0f + vv * 40.0f);
    return 988.0f + clampf(pct, 0.0f, 100.0f) * 10.24f;
}

struct Sticks {
    float roll_us, pitch_us, throttle_us, yaw_us;
};

struct Session {
    uint32_t last_rx_ms = 0;
    bool seen = false;
    bool session_on = false;
    uint32_t session_since_ms = 0;
    bool arm_req = false;
    bool ignite_req = false;
    uint8_t ctrl_mode = kModeHold;
    int8_t fc_mode_req = -1;  // -1 按 ctrl_mode 自动选模态；0 MANUAL / 1 AUTO_ALTITUDE / 2 AUTO_POSITION（DO_SET_MODE）
    bool sp_valid = false;
    uint32_t sp_ms = 0;
    float sa = 0.f, sb = 0.f, sc = 0.f, sd = 0.f;

    bool linkFresh(uint32_t now) const {
        return seen && (uint32_t)(now - last_rx_ms) <= kLinkTimeoutMs;
    }
    void refreshLink(uint32_t now) {
        last_rx_ms = now;
        seen = true;
    }
    bool sessionActive(uint32_t now) const {
        return session_on && linkFresh(now);
    }
    bool armWanted(uint32_t now, bool on_ground) const {
        // 空中绝不因地面站断链自动上锁（与 ArmGatePlan 空中放行哲学一致）；地面断链撤销软件解锁请求
        return arm_req && (on_ground ? linkFresh(now) : true);
    }
    bool igniteWanted(uint32_t now) const {
        return ignite_req && sessionActive(now) && linkFresh(now);
    }
    bool outputPermit(uint32_t now, bool armed) const {
        // Unified 模式下 run_mode::outputs() 的补充许可：会话在线，或空中已解锁保持中
        return sessionActive(now) || (arm_req && armed);
    }
    bool spFresh(uint32_t now) const {
        return sp_valid && linkFresh(now) && (uint32_t)(now - sp_ms) <= kSetpointTimeoutMs;
    }

    // 控制环每拍调用：超时清理会话状态（不触碰 RC 物理量与 isLinkUp）
    void updateLease(uint32_t now, bool on_ground) {
        if (!linkFresh(now)) {
            session_on = false;
            ignite_req = false;
            ctrl_mode = kModeHold;
            fc_mode_req = -1;
            sp_valid = false;
            if (on_ground) arm_req = false;
        }
    }

    // 合成 CH10 权限通道值（喂给 FlightMission::Observation.permission，复用原状态机边沿与租约）
    uint16_t ch10Permission(uint32_t now) const {
        if (!sessionActive(now)) return 1500;  // 中位非高非低：已授权会话由 FlightMission 原 Switch 检查交还
        return (now - session_since_ms) < kLowDwellMs ? kSwitchLowUs : kSwitchHighUs;
    }

    // 开启会话（供 AnoCom 与 MAVLink 会话帧共用）
    void startSession(uint32_t now) {
        session_on = true;
        session_since_ms = now;
    }

    // 软件解锁/上锁请求（0xC4 ARM、MAVLink ARM_DISARM 共用同一安全门）
    uint8_t armRequest(uint32_t now, bool want, const Env &env) {
        if (!sessionActive(now)) return kNoSession;
        if (want) {
            // 首次软件解锁不能仅凭高度或垂速超限跳过导航检查。
            if (!env.armed && (!env.on_ground || !env.nav_ready_arm)) return kRefused;
            arm_req = true;
            return kOk;
        }
        if (!env.on_ground) return kRefused;
        arm_req = false;
        ignite_req = false;
        ctrl_mode = kModeHold;
        fc_mode_req = -1;
        sp_valid = false;
        return kOk;
    }

    // 推进使能（须已解锁且会话在线）
    uint8_t igniteRequest(uint32_t now, bool want, const Env &env) {
        if (!want) {
            ignite_req = false;
            return kOk;
        }
        if (!sessionActive(now)) return kNoSession;
        if (!env.armed) return kRefused;
        ignite_req = true;
        return kOk;
    }

    void applyAttitude(uint32_t now, float roll, float pitch, float yaw_dps) {
        sa = clampf(roll, -kMaxAngleDeg, kMaxAngleDeg);
        sb = clampf(pitch, -kMaxAngleDeg, kMaxAngleDeg);
        sc = clampf(yaw_dps, -kYawCmdMaxDps, kYawCmdMaxDps);
        sd = 0.f;
        ctrl_mode = kModeAttitude;
        fc_mode_req = -1;
        sp_valid = true;
        sp_ms = now;
    }
    void applyVelocity(uint32_t now, float vn, float ve, float vz, float yaw_dps) {
        sa = clampf(vn, -kMaxHorizVelMs, kMaxHorizVelMs);
        sb = clampf(ve, -kMaxHorizVelMs, kMaxHorizVelMs);
        sc = clampf(vz, -kMaxVertVelMs, kMaxVertVelMs);
        sd = clampf(yaw_dps, -kYawCmdMaxDps, kYawCmdMaxDps);
        ctrl_mode = kModeVelocity;
        fc_mode_req = -1;
        sp_valid = true;
        sp_ms = now;
    }
    void applyPosition(uint32_t now, float north, float east, float alt, float yaw_dps) {
        sa = clampf(north, -25.0f, 25.0f);
        sb = clampf(east, -25.0f, 25.0f);
        sc = clampf(alt, -1.0f, 30.0f);
        sd = clampf(yaw_dps, -kYawCmdMaxDps, kYawCmdMaxDps);
        ctrl_mode = kModePosition;
        fc_mode_req = -1;
        sp_valid = true;
        sp_ms = now;
    }
    void applyAltitude(uint32_t now, float alt, float yaw_dps) {
        sa = clampf(alt, -1.0f, 30.0f);
        sb = clampf(yaw_dps, -kYawCmdMaxDps, kYawCmdMaxDps);
        sc = 0.f;
        sd = 0.f;
        ctrl_mode = kModeAltitude;
        fc_mode_req = -1;
        sp_valid = true;
        sp_ms = now;
    }

    // MAVLink SET_POSITION_TARGET_LOCAL_NED 标准 type_mask 适配（位置/速度组合 + 偏航/偏航率）。
    // type_mask 位定义（MAVLink 标准）：bit0-2 忽略位置 x/y/z，bit3-5 忽略速度 vx/vy/vz，
    // bit6-8 忽略加速度，bit10(0x400) 忽略 yaw，bit11(0x800) 忽略 yaw rate；z/vz 输入为 NED 向下正。
    uint8_t applyMavLocalPosVel(uint32_t now, uint16_t mask,
                                float x, float y, float z_down,
                                float vx, float vy, float vz_down,
                                float yaw_rad, float yaw_rate_rads,
                                const Env &env, float cur_heading_rad) {
        const bool pos_en = (mask & 0x07u) != 0x07u;
        const bool vel_en = (mask & 0x38u) != 0x38u;
        float yaw_dps = 0.f;
        if (!(mask & 0x0800u)) {
            if (std::isfinite(yaw_rate_rads)) yaw_dps = yaw_rate_rads * 57.2957795f;
        } else if (!(mask & 0x0400u)) {
            if (std::isfinite(yaw_rad)) {
                if (!std::isfinite(cur_heading_rad)) return kBadArgs;
                float err = std::remainder(yaw_rad - cur_heading_rad, 6.28318531f);
                yaw_dps = clampf(err * 85.0f, -60.0f, 60.0f);
            }
        }
        if (pos_en) {
            const float pn = (mask & 0x01u) ? env.cur_n : x;
            const float pe = (mask & 0x02u) ? env.cur_e : y;
            const float pa = (mask & 0x04u) ? env.cur_u : (-z_down);
            if (!(mask & 0x01u) && !std::isfinite(pn)) return kBadArgs;
            if (!(mask & 0x02u) && !std::isfinite(pe)) return kBadArgs;
            if (!(mask & 0x04u) && !std::isfinite(pa)) return kBadArgs;
            applyPosition(now, pn, pe, pa, yaw_dps);
            return kOk;
        }
        if (vel_en) {
            const float pvn = (mask & 0x08u) ? 0.f : vx;
            const float pve = (mask & 0x10u) ? 0.f : vy;
            const float pvz = (mask & 0x20u) ? 0.f : (-vz_down);
            if (!(mask & 0x08u) && !std::isfinite(pvn)) return kBadArgs;
            if (!(mask & 0x10u) && !std::isfinite(pve)) return kBadArgs;
            if (!(mask & 0x20u) && !std::isfinite(pvz)) return kBadArgs;
            applyVelocity(now, pvn, pve, pvz, yaw_dps);
            return kOk;
        }
        (void)vel_en;
        return kBadArgs;  // 纯加速度掩码不走直接给定通道（机载 GUIDED 通道保留）
    }

    // 解析并处理 0xC4 帧；返回 true 时填充 32B 0xC5 回执。非法帧不刷新链路时间戳。
    bool handle(uint32_t now, const uint8_t *buf, uint16_t len, const Env &env, uint8_t out[32]) {
        if (!buf || len != kReqBytes || buf[0] != kVersion) return false;
        const uint8_t cmd = buf[1];
        const uint16_t seq = rdLe16(buf + 2);
        const float a = rdF32(buf + 4), b = rdF32(buf + 8), c = rdF32(buf + 12), d = rdF32(buf + 16);
        if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c) || !std::isfinite(d)) return false;

        // 帧格式合法：链路存活，刷新租约时间戳
        refreshLink(now);

        uint8_t result = kOk;
        switch (cmd) {
            case kCmdSession:
                if (a > 0.5f) {
                    session_on = true;
                    session_since_ms = now;  // 每次开启重新给足低电平驻留再切高位
                } else {
                    session_on = false;
                    ignite_req = false;
                    ctrl_mode = kModeHold;
                    sp_valid = false;
                    if (env.on_ground) arm_req = false;
                }
                break;
            case kCmdArm:
                result = armRequest(now, a > 0.5f, env);
                break;
            case kCmdIgnite:
                result = igniteRequest(now, a > 0.5f, env);
                break;
            case kCmdMode: {
                const int m = static_cast<int>(a + 0.5f);
                if (m < 0 || m > 4) result = kBadArgs;
                else {
                    if (!sessionActive(now) && m != kModeHold) result = kNoSession;
                    else {
                        ctrl_mode = static_cast<uint8_t>(m);
                        sp_valid = false;
                    }
                }
                break;
            }
            case kCmdAttitude:
                if (!sessionActive(now)) result = kNoSession;
                else applyAttitude(now, a, b, c);
                break;
            case kCmdVelocity:
                if (!sessionActive(now)) result = kNoSession;
                else applyVelocity(now, a, b, c, d);
                break;
            case kCmdPosition:
                if (!sessionActive(now)) result = kNoSession;
                else applyPosition(now, a, b, c, d);
                break;
            case kCmdAltitude:
                if (!sessionActive(now)) result = kNoSession;
                else applyAltitude(now, a, b);
                break;
            case kCmdHold:
                ctrl_mode = kModeHold;
                fc_mode_req = -1;
                sp_valid = false;
                break;
            case kCmdHeartbeat:
                break;
            default:
                result = kBadArgs;
                break;
        }

        // 填充 32 字节 0xC5 状态回执
        std::memset(out, 0, 32);
        out[0] = kVersion;
        out[1] = cmd;
        wrLe16(out + 2, seq);
        out[4] = result;
        uint8_t flags = 0;
        if (sessionActive(now)) flags |= 0x01;
        if (env.armed) flags |= 0x02;
        if (igniteWanted(now)) flags |= 0x04;
        if (!env.on_ground) flags |= 0x08;
        if (arm_req) flags |= 0x10;
        if (spFresh(now)) flags |= 0x20;
        out[5] = flags;
        out[6] = ctrl_mode;
        out[7] = env.fc_mode;
        wrF32(out + 8, env.cur_u);
        wrF32(out + 12, sa);
        wrF32(out + 16, sb);
        wrF32(out + 20, sc);
        wrF32(out + 24, sd);
        wrF32(out + 28, sp_valid ? static_cast<float>(now - sp_ms) : -1.0f);
        return true;
    }

    // 偏航速率（deg/s）到偏航杆 µs：0 回死区中位（原航向保持/零速率），>0 死区外单调映射
    static float yawStickFor(float dps) {
        const float v = clampf(dps, -kYawCmdMaxDps, kYawCmdMaxDps);
        if (std::fabs(v) < 0.5f) return 1500.0f;
        const float mag = 60.0f + (std::fabs(v) / kYawCmdMaxDps) * (450.0f - 60.0f);
        return v > 0.f ? (1500.0f + mag) : (1500.0f - mag);
    }

    // 计算虚拟杆量（仅在会话有效且解锁时由调用方应用到控制器输入）
    Sticks sticks(uint32_t now, float yaw_rad) const {
        Sticks s{1500.0f, 1500.0f, 1500.0f, 1500.0f};
        const bool fresh = spFresh(now);
        switch (ctrl_mode) {
            case kModeAttitude: {
                // 目标姿态角用精确反映射使 generate_attitude_target 还原 roll/sb 角度
                const float r = fresh ? sa : 0.f;   // sa = 目标 roll（deg，同遥测）
                const float p = fresh ? sb : 0.f;   // sb = 目标 pitch（deg，同遥测）
                // rollTarget = mapFloat(x,988,2012,-30,+30) → x = 1500 + r*(512/30)
                s.roll_us = clampf(1500.0f + r * (512.0f / 30.0f), 988.0f, 2012.0f);
                // pitchTarget = mapFloat(x,988,2012,+30,-30) → x = 1500 - p*(512/30)
                s.pitch_us = clampf(1500.0f - p * (512.0f / 30.0f), 988.0f, 2012.0f);
                s.throttle_us = 1500.0f;  // AUTO_ALTITUDE 死区：锁定高度
                s.yaw_us = yawStickFor(fresh ? sc : 0.f);
                break;
            }
            case kModeVelocity: {
                // 北东 NED 速度逆旋转回机体前/右（bodyToNed 的正交反变换）
                const float vn = fresh ? sa : 0.f, ve = fresh ? sb : 0.f;
                const float cy = std::cos(yaw_rad), sy = std::sin(yaw_rad);
                const float fwd = vn * cy + ve * sy;
                const float right = -vn * sy + ve * cy;
                // pitch_rc_raw 管 body_vel_x（前），roll_rc_raw 管 body_vel_y（右）
                s.pitch_us = velToStick(fwd, kMaxHorizVelMs);
                s.roll_us = velToStick(right, kMaxHorizVelMs);
                s.throttle_us = vzToThrottle(fresh ? sc : 0.f, kMaxVertVelMs);
                s.yaw_us = yawStickFor(fresh ? sd : 0.f);
                break;
            }
            default:
                // kModeHold / kModePosition / kModeAltitude：杆全部死区中心，目标由死区分支注入
                s.yaw_us = (fresh && ctrl_mode == kModePosition) ? yawStickFor(sd)
                           : (fresh && ctrl_mode == kModeAltitude) ? yawStickFor(sb) : 1500.0f;
                break;
        }
        return s;
    }

    // 期望模式通道值：1 姿态→AUTO_ALTITUDE(1500)，其余→AUTO_POSITION(1650，确保 trajectoryPlanningStarted 为 false)
    float modeChannelUs() const {
        if (fc_mode_req >= 0) {
            if (fc_mode_req == 0) return 1100.0f;
            if (fc_mode_req == 1) return 1500.0f;
            if (fc_mode_req == 2) return 1650.0f;
        }
        return ctrl_mode == kModeAttitude ? 1500.0f : 1650.0f;
    }

    bool overridePos(uint32_t now) const {
        return sessionActive(now) && ctrl_mode == kModePosition && spFresh(now);
    }
    bool overrideAlt(uint32_t now) const {
        return sessionActive(now) &&
               (ctrl_mode == kModePosition || ctrl_mode == kModeAltitude) && spFresh(now);
    }
    float posNorth() const { return sa; }
    float posEast() const { return sb; }
    float targetAlt() const { return ctrl_mode == kModePosition ? sc : sa; }

    // 固件单例（头内联函数静态局部变量，跨 translation unit 唯一）
    static Session &instance() {
        static Session inst;
        return inst;
    }
};

}  // namespace gspilot
}  // namespace bfs

#endif  // TANDEMVEC_GS_PILOT_PLAN_H
