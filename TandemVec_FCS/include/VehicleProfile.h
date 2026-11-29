/**
 * @file    VehicleProfile.h
 * @module  固件/控制（机型与执行器输出描述，通用层）
 * @brief   用一张机型输出表描述“执行器类型/硬件槽位/量程”，支持纵列双发、
 *          多旋翼 VTVL、液体火箭等机型扩展；本层不依赖 Arduino/Eigen
 * @details 输入：编译期 `VehicleProfile`（机型名、类型、能力位、输出通道表）；
 *          处理：`validateVehicleProfile()` 检查数量/槽位/量程；
 *          输出：供分配器输出映射、遥测和地面站读取的机型描述。
 *          当前固件仍使用 `kTandemVecProfile`；其他 profile 是后续机型扩展的
 *          数据骨架，未接入控制链前不得声称已支持对应飞行器。
 * @theory  机型 = 执行器拓扑 + 输出量纲；控制律与分配器不应知道电机/舵机数量。
 *          @ref THY-003 §2–§3（执行器映射/控制分配）、CTL-001 §2（分配策略边界）
 * @frame   N/A（输出表不含坐标系；物理几何仍由 AirframeModel 的 ActuatorDef 描述）
 * @units   输出百分比 %、布尔点火 0/1；量程/零点按通道类型解释
 * @note    输出槽位是逻辑硬件槽位，不是 GPIO；GPIO 映射留在固件输出驱动层。
 *          能力位只声明“具备该能力”，不表示当前固件已实现对应模式/制导。
 * @test    test_host/test_vehicle_profile.cpp
 * @see     include/ActuatorOutputMap.h、include/AirframeModel.h、src/flight_control.cpp
 */

#ifndef TANDEMVEC_VEHICLE_PROFILE_H
#define TANDEMVEC_VEHICLE_PROFILE_H

#include <cstdint>

namespace bfs
{

constexpr uint8_t kMaxVehicleOutputs = 16;

enum class VehicleKind : uint8_t
{
    TandemVec = 0,   // 纵列双发矢量推力（当前实机）
    CoaxialVTVL,     // 共轴双桨 VTVL（两个对转电机 + 两轴 TVC 舵机）
    MultirotorVTVL,  // 多旋翼 VTVL
    LiquidRocket,    // 液体火箭（发动机+摆座/阀门/RCS）
    SingleEdf4Vane,  // 单涵道推进器 + X 型四燃气舵（2026-11-05 新增）
    Count
};

// 控制架构：决定 L2 分配器和 L3 mix 走哪条路径，而不是只看执行器数量。
enum class ControlArchitecture : uint8_t
{
    Unspecified = 0,   // 仅有输出表骨架，控制链未接入
    MomentAllocation,  // 力矩指令 → BTRUE/N 输入分配（纵列双发）
    DirectTvcRate,     // 角速率环直接输出 TVC 摆角/差速 PWM（共轴 VTVL）
    FourVaneMatrix,    // 三轴力矩 → 固定 3×4 矩阵分配（单涵道四燃气舵）
    VtvRocketAllocation, // α → I·α → 两摆座 + 两偏航差动舵 + 主阀（液体火箭 2026-11-29）
};

enum class YawMixStrategy : uint8_t
{
    None = 0,
    DifferentialOmega, // Δω → w0√(1±Δω)
    DifferentialPwmUs, // 偏航 PID → 电机 PWM 微秒差
    VaneMatrix,        // 偏航力矩 → 四舵偏航分量（单涵道）
    DifferentialVane,  // 偏航力矩 → 两路差动舵单侧出力（液体火箭）
};

enum class TvcKinematics : uint8_t
{
    None = 0,          // 无 TVC 舵机
    LinearServo,       // 角度 → 舵机百分比线性映射（共轴 VTVL 当前实现）
    NozzleGeometric,   // 喷管几何/推杆长度映射（可选）
    GasVaneLinear,     // 燃气舵：舵偏角 → 占空比线性映射（单涵道四舵）
};

enum class CapabilityFlag : uint16_t
{
    None = 0,
    DifferentialYaw = 1U << 0, // 差速偏航
    GimbalServo = 1U << 1,     // 机械摆座舵机
    EscThrottle = 1U << 2,     // 电调油门
    ThrustValve = 1U << 3,     // 推进剂/发动机阀门
    Ignition = 1U << 4,        // 点火
    Rcs = 1U << 5,             // RCS/燃气舵
    StageSeparation = 1U << 6, // 级间分离
    VariableMass = 1U << 7,    // 变质量/变惯量
};

/** @brief 能力标志枚举 → 位掩码 */
inline uint16_t capabilityBit(const CapabilityFlag flag)
{
    return static_cast<uint16_t>(flag);
}

enum class OutputKind : uint8_t
{
    ServoPwmPct = 0, // 舵机 PWM 百分比 0–100
    EscPwmPct,       // 电调 PWM 百分比 0–100
    ValvePwmPct,     // 阀门 0–100
    IgnitionBool,    // 点火 0/1
    RcsPwmPct,       // RCS 0–100
    Count
};

struct OutputChannelSpec
{
    OutputKind kind = OutputKind::EscPwmPct;
    uint8_t hardware_slot = 0; // 逻辑硬件槽位（GPIO 映射在驱动层）
    float min_value = 0.0f;
    float max_value = 100.0f;
    float zero_value = 0.0f;   // 归一化输入为 0 时的输出
    float span = 100.0f;       // 归一化输入 1 对应的增量
};

struct VehicleProfile
{
    const char *name = "";
    VehicleKind kind = VehicleKind::TandemVec;
    uint16_t capabilities = 0;
    const OutputChannelSpec *outputs = nullptr;
    uint8_t output_count = 0;
    ControlArchitecture control_architecture = ControlArchitecture::Unspecified;
    YawMixStrategy yaw_strategy = YawMixStrategy::None;
    TvcKinematics tvc_kinematics = TvcKinematics::None;
};

enum class VehicleProfileError : uint8_t
{
    Ok = 0,
    NullName,
    NoOutputs,
    TooManyOutputs,
    DuplicateSlot,
    InvalidKind,
    InvalidRange,
};

inline const char *vehicleProfileErrorName(const VehicleProfileError error)
{
    switch (error)
    {
    case VehicleProfileError::Ok:
        return "ok";
    case VehicleProfileError::NullName:
        return "null_name";
    case VehicleProfileError::NoOutputs:
        return "no_outputs";
    case VehicleProfileError::TooManyOutputs:
        return "too_many_outputs";
    case VehicleProfileError::DuplicateSlot:
        return "duplicate_slot";
    case VehicleProfileError::InvalidKind:
        return "invalid_kind";
    case VehicleProfileError::InvalidRange:
        return "invalid_range";
    default:
        return "unknown";
    }
}

/**
 * @brief 校验机型输出表：名称、数量、槽位唯一、类型和量程
 * @param[in] profile 机型描述
 * @return 错误码；Ok 才能用于输出映射
 * @note 纯函数、无堆分配；输出槽位必须唯一，避免两路执行器写同一硬件槽。
 */
inline VehicleProfileError validateVehicleProfile(const VehicleProfile &profile)
{
    if (profile.name == nullptr || profile.name[0] == '\0')
    {
        return VehicleProfileError::NullName;
    }
    if (profile.outputs == nullptr || profile.output_count == 0U)
    {
        return VehicleProfileError::NoOutputs;
    }
    if (profile.output_count > kMaxVehicleOutputs)
    {
        return VehicleProfileError::TooManyOutputs;
    }
    bool used[kMaxVehicleOutputs] = {};
    for (uint8_t i = 0; i < profile.output_count; ++i)
    {
        const OutputChannelSpec &channel = profile.outputs[i];
        if (channel.kind >= OutputKind::Count)
        {
            return VehicleProfileError::InvalidKind;
        }
        if (channel.hardware_slot >= kMaxVehicleOutputs ||
            used[channel.hardware_slot])
        {
            return VehicleProfileError::DuplicateSlot;
        }
        used[channel.hardware_slot] = true;
        if (!(channel.min_value <= channel.zero_value &&
              channel.zero_value <= channel.max_value) ||
            channel.span < 0.0f)
        {
            return VehicleProfileError::InvalidRange;
        }
    }
    return VehicleProfileError::Ok;
}

// ---- 当前纵列双发实机：2 舵机 + 2 电调 ----
static constexpr OutputChannelSpec kTandemVecOutputs[] = {
    {OutputKind::ServoPwmPct, 0U, 0.0f, 100.0f, 50.0f, 50.0f}, // 上摆/滚转
    {OutputKind::ServoPwmPct, 1U, 0.0f, 100.0f, 50.0f, 50.0f}, // 下摆/俯仰
    {OutputKind::EscPwmPct, 2U, 0.0f, 100.0f, 0.0f, 100.0f},   // 前电机
    {OutputKind::EscPwmPct, 3U, 0.0f, 100.0f, 0.0f, 100.0f},   // 尾电机
};

static constexpr VehicleProfile kTandemVecProfile = {
    "TandemVec",
    VehicleKind::TandemVec,
    static_cast<uint16_t>(CapabilityFlag::DifferentialYaw) |
        static_cast<uint16_t>(CapabilityFlag::GimbalServo) |
        static_cast<uint16_t>(CapabilityFlag::EscThrottle),
    kTandemVecOutputs,
    static_cast<uint8_t>(sizeof(kTandemVecOutputs) / sizeof(kTandemVecOutputs[0])),
    ControlArchitecture::MomentAllocation,
    YawMixStrategy::DifferentialOmega,
    TvcKinematics::LinearServo,
};

// ---- 共轴双桨 VTVL：两个对转电机 + 两轴 TVC 舵机；输出表按外部工程标定 ----
static constexpr OutputChannelSpec kCoaxialVtvOutputs[] = {
    {OutputKind::ServoPwmPct, 0U, 0.0f, 100.0f, 50.0f, 16.667f}, // TVC roll
    {OutputKind::ServoPwmPct, 1U, 0.0f, 100.0f, 50.0f, 16.667f}, // TVC pitch
    {OutputKind::EscPwmPct, 2U, 0.0f, 100.0f, 0.0f, 100.0f},    // 主电机 1
    {OutputKind::EscPwmPct, 3U, 0.0f, 100.0f, 0.0f, 100.0f},    // 主电机 2
};

static constexpr VehicleProfile kCoaxialVtvProfile = {
    "CoaxialVTVL",
    VehicleKind::CoaxialVTVL,
    static_cast<uint16_t>(CapabilityFlag::DifferentialYaw) |
        static_cast<uint16_t>(CapabilityFlag::GimbalServo) |
        static_cast<uint16_t>(CapabilityFlag::EscThrottle),
    kCoaxialVtvOutputs,
    static_cast<uint8_t>(sizeof(kCoaxialVtvOutputs) /
                         sizeof(kCoaxialVtvOutputs[0])),
    ControlArchitecture::DirectTvcRate,
    YawMixStrategy::DifferentialPwmUs,
    TvcKinematics::LinearServo,
};

// ---- 单涵道推进器 + X 型四燃气舵：4 片舵机（PA0–PA3）+ 1 路推进器油门（PC8）----
// 舵编号沿用源机型 Universal-EDF 的物理编号；方位按本固件**存档系**
// （x_b=滚转、y_b=俯仰、z_b=推力轴）表述——飞控与传感器安装与共轴 VTVL 完全一致
// （用户 2026-11-05 确认）：舵1 (+x_b,+y_b)、舵2 (−x_b,+y_b)、舵3 (−x_b,−y_b)、
// 舵4 (+x_b,−y_b)；中位 50%（1500µs）、满舵 ±16.67% 占空比。
static constexpr OutputChannelSpec kSingleEdf4VaneOutputs[] = {
    {OutputKind::ServoPwmPct, 0U, 33.33f, 66.66f, 50.0f, 16.67f}, // 舵1（+x_b,+y_b）
    {OutputKind::ServoPwmPct, 1U, 33.33f, 66.66f, 50.0f, 16.67f}, // 舵2（−x_b,+y_b）
    {OutputKind::ServoPwmPct, 2U, 33.33f, 66.66f, 50.0f, 16.67f}, // 舵3（−x_b,−y_b）
    {OutputKind::ServoPwmPct, 3U, 33.33f, 66.66f, 50.0f, 16.67f}, // 舵4（+x_b,−y_b）
    {OutputKind::EscPwmPct, 4U, 0.0f, 100.0f, 0.0f, 100.0f},      // 推进器油门
};

static constexpr VehicleProfile kSingleEdf4VaneProfile = {
    "SingleEdf4Vane",
    VehicleKind::SingleEdf4Vane,
    static_cast<uint16_t>(CapabilityFlag::EscThrottle) |
        static_cast<uint16_t>(CapabilityFlag::Rcs),
    kSingleEdf4VaneOutputs,
    static_cast<uint8_t>(sizeof(kSingleEdf4VaneOutputs) /
                         sizeof(kSingleEdf4VaneOutputs[0])),
    ControlArchitecture::FourVaneMatrix,
    YawMixStrategy::VaneMatrix,
    TvcKinematics::GasVaneLinear,
};

// ---- 多旋翼 VTVL 示例：4 电调、无舵机；仅用于扩展表/测试，当前固件未接 ----
static constexpr OutputChannelSpec kQuadVtvOutputs[] = {
    {OutputKind::EscPwmPct, 0U, 0.0f, 100.0f, 0.0f, 100.0f},
    {OutputKind::EscPwmPct, 1U, 0.0f, 100.0f, 0.0f, 100.0f},
    {OutputKind::EscPwmPct, 2U, 0.0f, 100.0f, 0.0f, 100.0f},
    {OutputKind::EscPwmPct, 3U, 0.0f, 100.0f, 0.0f, 100.0f},
};

static constexpr VehicleProfile kQuadVtvProfile = {
    "QuadVTVL",
    VehicleKind::MultirotorVTVL,
    static_cast<uint16_t>(CapabilityFlag::EscThrottle),
    kQuadVtvOutputs,
    static_cast<uint8_t>(sizeof(kQuadVtvOutputs) / sizeof(kQuadVtvOutputs[0])),
    ControlArchitecture::Unspecified,
    YawMixStrategy::None,
    TvcKinematics::None,
};

// ---- 液体火箭 VTVL 实飞构型（2026-11-29 接入）----
// 执行器拓扑来自源工程 VTVL_LiquidRocket_FC：两路 TVC 摆座（正交 45° 推杆，
// 合力矩同时产生 roll 与 pitch）+ 两路偏航差动舵（单侧出力）+ 主阀/发动机油门。
// 点火使能走独立 GPIO（PE6），不在 PWM 输出表内；槽位按本固件引脚：
//   PA0/PA1 = 摆座 1/2、PA2/PA3 = 偏航舵 1/2、PC8 = 主阀。
static constexpr OutputChannelSpec kLiquidRocketOutputs[] = {
    {OutputKind::ServoPwmPct, 0U, 33.33f, 66.66f, 50.0f, 16.67f}, // 摆座 1
    {OutputKind::ServoPwmPct, 1U, 33.33f, 66.66f, 50.0f, 16.67f}, // 摆座 2
    {OutputKind::RcsPwmPct, 2U, 0.0f, 100.0f, 0.0f, 100.0f},      // 偏航舵 1
    {OutputKind::RcsPwmPct, 3U, 0.0f, 100.0f, 0.0f, 100.0f},      // 偏航舵 2
    {OutputKind::ValvePwmPct, 4U, 0.0f, 100.0f, 0.0f, 100.0f},    // 主阀/发动机油门
};

static constexpr VehicleProfile kLiquidRocketProfile = {
    "LiquidRocket",
    VehicleKind::LiquidRocket,
    static_cast<uint16_t>(CapabilityFlag::ThrustValve) |
        static_cast<uint16_t>(CapabilityFlag::Ignition) |
        static_cast<uint16_t>(CapabilityFlag::GimbalServo) |
        static_cast<uint16_t>(CapabilityFlag::Rcs) |
        static_cast<uint16_t>(CapabilityFlag::VariableMass),
    kLiquidRocketOutputs,
    static_cast<uint8_t>(sizeof(kLiquidRocketOutputs) /
                         sizeof(kLiquidRocketOutputs[0])),
    ControlArchitecture::VtvRocketAllocation,
    YawMixStrategy::DifferentialVane,
    TvcKinematics::NozzleGeometric,
};

} // namespace bfs

#endif // TANDEMVEC_VEHICLE_PROFILE_H
