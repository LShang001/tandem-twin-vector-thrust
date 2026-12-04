/**
 * @file    OnboardMavProtocol.h
 * @module  固件/通信（机载链 MAVLink 帧语义，纯函数层）
 * @brief   把机载链的「上行帧判定」与「下行目标打包」抽成不依赖 UART/全局的纯函数
 * @details 抽出的动机：这段判定是安全相关逻辑（决定一条加速度指令能不能进控制环），
 *          但原实现埋在 communication.cpp 里，依赖 Serial5、millis、AHRS 等全局量，
 *          宿主测试无法单独编译。抽成纯函数后由 test_host/test_onboard_mavlink.cpp
 *          逐条验收，固件侧只负责喂参数和发帧。
 *          本文件不包含 MAVLink 库，也不认识串口——坐标系检查、掩码检查、限幅
 *          判定全在这里，是唯一的判定正本。
 * @theory  MAVLink 坐标系与 type_mask 位定义见 docs/mavlink-ref/ 与
 *          lib/MAVLink/mavlink/common/mavlink_msg_set_position_target_local_ned.h
 * @ref     docs/MAVLink-机载链接口.md（对端可见的三条硬约定）
 * @frame   输入是 MAVLink 的 LOCAL_NED（x 北 / y 东 / z 下）；输出 accel.u 向上为正，
 *          与固件 guidance_accel_U_cmd 同号。打包方向做一次 z 取负，别处不再变号。
 * @units   加速度 m/s²；限幅阈值由调用方传入（本层不写死机型能力）
 * @note    判定顺序固定：坐标系 → 掩码 → 数值。顺序变了报错理由就变，测试锁死这一点。
 */
#pragma once
#include <cstdint>
#include <cmath>

namespace bfs::onboard_mav
{

/** @brief 上行帧判定结果（对应不同拒收理由，便于分类计数与上报） */
enum class UplinkVerdict : uint8_t
{
    kAccept = 0,    /**< 合法，指令已写入 out */
    kRejectFrame,   /**< 坐标系不是 LOCAL_NED */
    kRejectMask,    /**< type_mask 不是纯加速度 */
    kRejectValue    /**< NaN/Inf 或超出限幅 */
};

/** @brief 解出的加速度指令（U 向上为正，与固件全局量同号） */
struct AccelCommand
{
    float n = 0.0f;
    float e = 0.0f;
    float u = 0.0f;
};

/**
 * @brief 纯加速度帧要求**必须置位**的 type_mask 位
 *
 * 位定义（lib/MAVLink common.h `POSITION_TARGET_TYPEMASK_*`）：
 *   bit0 X_IGNORE / bit1 Y_IGNORE / bit2 Z_IGNORE
 *   bit3 VX_IGNORE / bit4 VY_IGNORE / bit5 VZ_IGNORE
 * 位置与速度共六位全忽略才是 0x3F。本常量只取其中四位（X/Y 位置 + Y/Z 速度），
 * 是历史兼容口径：本机不读位置与速度字段，缺 Z_IGNORE/VX_IGNORE 不影响语义。
 * 保持子集判定是为了不打断已经在用 0x33 的对端。
 *
 * ★ 2026-12-05：原注释写"位置/速度/偏航/偏航率全忽略"，与这四位实际覆盖不符，
 *   已改正。真正的漏洞不在缺位，而在下面两条新增的排除校验。
 */
inline constexpr uint16_t kAccelOnlyMask =
    (1u << 0) | (1u << 1) | (1u << 4) | (1u << 5);

/**
 * @brief 加速度忽略位：置了任何一位就说明对端**没有**提供加速度
 *
 * bit6 AX_IGNORE / bit7 AY_IGNORE / bit8 AZ_IGNORE。
 * 旧实现只做「必须含 kAccelOnlyMask」的子集判定，多余位一律放行，于是
 * type_mask=0xFFF（"位置/速度/加速度/推力/yaw 全忽略"）这种标准写法也能通过，
 * 固件反过来把 afx/afy/afz 当有效指令采纳——对端本意是"这帧没有加速度指令"，
 * 常见填 0，等于给了一条零加速度指令。这里明确拒收。
 */
inline constexpr uint16_t kAccelIgnoreMask =
    (1u << 6) | (1u << 7) | (1u << 8);

/**
 * @brief 推力语义位：FORCE_SET 表示"用推力代替加速度"
 *
 * bit9。本机只接受加速度指令，置了该位说明对端发的是推力，按加速度解释是错的。
 */
inline constexpr uint16_t kForceSetBit = (1u << 9);

/** @brief 本机唯一接受的坐标系（MAV_FRAME_LOCAL_NED = 1） */
inline constexpr uint8_t kAcceptedFrame = 1u;

/** @brief 下行目标回传使用的 type_mask（与上行同语义：只给加速度） */
inline constexpr uint16_t kTargetTypeMask = kAccelOnlyMask;

/**
 * @brief 判定并解码一条 SET_POSITION_TARGET_LOCAL_NED
 * @param[in]  coordinate_frame 帧里的坐标系（MAV_FRAME_*）
 * @param[in]  type_mask        帧里的忽略位掩码
 * @param[in]  afx,afy,afz      MAVLink 侧加速度（x 北 / y 东 / z 下），m/s²
 * @param[in]  max_xy           水平限幅（m/s²，取绝对值比较）
 * @param[in]  max_u            天向限幅（m/s²，取绝对值比较）
 * @param[out] out              合法时写入；被判拒收时不修改
 * @return 判定结果
 * @note 判定顺序：坐标系 → 掩码 → 数值。先查坐标系，因为 body 系被当成
 *       local 用会静默产生方向全错的指令，比数值越界更难发现。
 */
inline UplinkVerdict decodeAccelCommand(uint8_t coordinate_frame,
                                        uint16_t type_mask,
                                        float afx, float afy, float afz,
                                        float max_xy, float max_u,
                                        AccelCommand *out)
{
    if (coordinate_frame != kAcceptedFrame)
    {
        return UplinkVerdict::kRejectFrame;
    }
    if ((type_mask & kAccelOnlyMask) != kAccelOnlyMask)
    {
        return UplinkVerdict::kRejectMask;
    }
    // ★ 2026-12-05 补：必须真的"只给加速度"。
    //   ① 置了加速度忽略位 → 对端没提供加速度，绝不能拿 afx/afy/afz 当指令；
    //   ② 置了 FORCE_SET → 对端发的是推力，按加速度解释方向/量纲都不对。
    //   子集判定只保证"该忽略的忽略了"，不保证"该给的给了"，这两条补上另一半。
    if ((type_mask & kAccelIgnoreMask) != 0U ||
        (type_mask & kForceSetBit) != 0U)
    {
        return UplinkVerdict::kRejectMask;
    }
    // MAVLink z 向下，固件上为正
    const float u = -afz;
    if (!std::isfinite(u) || !std::isfinite(afy) || !std::isfinite(afx))
    {
        return UplinkVerdict::kRejectValue;
    }
    if (std::fabs(afy) >= max_xy || std::fabs(afx) >= max_xy ||
        std::fabs(u) >= max_u)
    {
        return UplinkVerdict::kRejectValue;
    }
    if (out != nullptr)
    {
        out->n = afx;
        out->e = afy;
        out->u = u;
    }
    return UplinkVerdict::kAccept;
}

/**
 * @brief 把本机加速度目标打成 MAVLink 侧的 (afx,afy,afz)
 * @param[in]  guided_active 是否处于制导模式；否则一律给 0
 * @param[in]  a_n,a_e,a_u   本机加速度目标（U 向上为正），m/s²
 * @param[out] afx,afy,afz   MAVLink 侧字段（z 已取负）
 * @note 非制导模式必须给 0：切出制导后固件全局量保留最后一条指令（只在进入
 *       制导首拍清零），原样回传会让上位机以为还在追一个作废的目标。
 */
inline void packAccelTarget(bool guided_active,
                            float a_n, float a_e, float a_u,
                            float *afx, float *afy, float *afz)
{
    const float n = guided_active ? a_n : 0.0f;
    const float e = guided_active ? a_e : 0.0f;
    const float u = guided_active ? a_u : 0.0f;
    if (afx != nullptr) { *afx = n; }
    if (afy != nullptr) { *afy = e; }
    if (afz != nullptr) { *afz = -u; }
}

/**
 * @brief 飞行模式 → MAVLink custom_mode（ArduPilot Copter 编号）
 * @param[in] mode_code 固件 ControlMode 数值：0=MANUAL / 1=AUTO_POSITION /
 *                      2=AUTO_ALTITUDE / 3=GUIDED（以 state_data.h 枚举顺序为准）
 * @return STABILIZE=0 / LOITER=5 / ALT_HOLD=2 / GUIDED=4；未知按 0
 * @note ① 编号沿用 ArduPilot 是为了让 QGC 直接显示模式名，不必自己维护映射表。
 *       ② 固件枚举里 AUTO_POSITION 在 AUTO_ALTITUDE 之前，与"直觉顺序"相反，
 *          这里按实际枚举值写，别按模式名的字面顺序对。
 */
inline uint32_t customModeOf(uint8_t mode_code)
{
    switch (mode_code)
    {
    case 1: return 5u;   // AUTO_POSITION → LOITER
    case 2: return 2u;   // AUTO_ALTITUDE → ALT_HOLD
    case 3: return 4u;   // GUIDED
    default: return 0u;  // MANUAL → STABILIZE
    }
}

} // namespace bfs::onboard_mav