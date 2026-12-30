/**
 * @file    ano_params.cpp
 * @module  固件/通信（AnoCom 参数在线读写 + MAVLink 参数桥）
 * @brief   参数注册表（kFlightCtrlParams 字段镜像）与 0xE0/0xE1 帧处理
 *
 * @details 参数表 = kFlightCtrlParams 全部字段，宏展开逐项生成（名称/类型/字段地址）：
 *          `PID_FLOAT(loop, field)`   → 名称 "loop.field"、ANO_FLOAT、字段地址
 *          `PID_ALPHA(loop)`          → 名称 "loop.falpha"、ANO_FLOAT（≤20B 短名）
 *          `PID_ENABLED(loop)`        → 名称 "loop.enabled"、ANO_UINT8、bool 指针
 *          `ALPHA_ENTRY(name, arr,i)` → 名称 "name[i]"、ANO_FLOAT、数组元素地址
 *          `PID_U8(name, var)`        → 名称 name、ANO_UINT8、u8 指针（0-255 语义）
 *          名称/类型单一事实源：上位机经 0xE0 CMD 0x03 拉取 E2 信息帧获取。
 *          处理流程：0xE0 命令分派（00 设备信息由上层应答 / 01 个数 / 02 读值 /
 *          03 读信息 / 10 恢复默认或保存）与 0xE1 写入（类型+长度严格校验 → 写注册表
 *          → `applyFlightCtrlParams()`）。
 *          不变量：**参数 ID = 注册表下标**，顺序与 GCS/server/params.py::expected_names()
 *          逐项一致（跨区域只读核对，见核查记录 FW-INFRA 矩阵 A-xx）；越界 ID 一律返回
 *          nullptr/false，不写内存。
 * @theory  N/A（协议实现，非理论模型）
 * @ref     PROTOCOL-001 §四.1/§四.2（0xE0 参数命令表、0xE1 PAR_ID+PAR_VAL）、
 *          §四.3（0xE2 PAR_NAME 定长 20B）；GCS-001 §2（在线读写方案）；
 *          AGENTS.md 关键路径（注册表 ID 顺序须同步 params.py）
 * @frame   N/A
 * @units   PAR_VAL 为原值二进制（float32/uint8），缩放由上位机按 E2 的 PAR_TYPE 决定；
 *          各参数物理单位见 include/FlightCtrlParams.h
 * @note    ① 浮点写入拒绝 NaN/Inf（否则会经 apply 传播进控制输出）；
 *          ② `inertia_comp_mask` 是 0-255 掩码而非 bool，故用 u8 指针（2026-08-10 修复）；
 *          ③ 0xAB 保存只回校验帧、不写 Flash；持久化走 DBG `param save`
 *             （param_store，bank2 扇区 0，上电自动加载）。
 * @see     src/ano_params.h、include/FlightCtrlParams.h、src/mavlink_bridge.cpp
 */
#include "ano_params.h"
#include "FlightCtrlParams.h"
#include "CoaxialOutputConstants.h"
#include "state_data.h"   // applyFlightCtrlParams()

// 设备地址常量（协议固定）
static const uint8_t ANO_GND_ADDR = ANO_GND_STATION_ADDR; // 0xFF

// ---- 参数表项 ----
struct AnoParamEntry
{
    const char *name;   // 参数名（≤20 字符，E2 帧按 20B 定长填充）
    uint8_t type;       // AnoDataType（ANO_FLOAT=8 / ANO_UINT8=0）
    float *fptr;        // float 字段指针（type==ANO_FLOAT）
    uint8_t *bptr;      // bool 字段指针（type==ANO_UINT8，存 0/1）
    uint8_t *u8ptr;     // ★ 2026-08-10 全面审查修复：uint8 值字段指针（0-255 语义，
                        //   区别于 bptr 的 bool 语义）——inertia_comp_mask 双位掩码
                        //   此前被 bool 化（0xE1 写 2/3 被拒、MAVLink 钳 0/1），
                        //   A/B 测试无法恢复默认 0x03
};

#define PID_FLOAT(loop, field) \
    { #loop "." #field, ANO_FLOAT, &kFlightCtrlParams.loop.field, nullptr, nullptr }
#define PID_ENABLED(loop) \
    { #loop ".enabled", ANO_UINT8, nullptr, (uint8_t *)&kFlightCtrlParams.loop.enabled, nullptr }
// ★ 参数名 ≤20B（协议 PAR_NAME 定长 20B，超限被截断导致上位机按名匹配失败）：
//   filter_alpha → falpha；滤波数组用短名
#define PID_ALPHA(loop) \
    { #loop ".falpha", ANO_FLOAT, &kFlightCtrlParams.loop.filter_alpha, nullptr, nullptr }
#define ALPHA_ENTRY(name, field, idx) \
    { name "[" #idx "]", ANO_FLOAT, &kFlightCtrlParams.field[idx], nullptr, nullptr }
#define PID_U8(name, var) \
    { name, ANO_UINT8, nullptr, nullptr, &(var) }

// 参数注册表（顺序即参数 ID，0..ANO_PARAMS_COUNT-1）
// ★ 与上位机 GCS/server/params.py 的分组/单位元数据按名称匹配，勿改命名
// ★★ 顺序 = 协议：ID 由下标决定，追加新参数只能加在表尾（保持既有 ID 不变）；
//    末尾 rc_rate/rc_expo[3]/rc_super[3] 即为 2026-08-11 追加且未移动任何旧 ID。
static const AnoParamEntry kAnoParams[ANO_PARAMS_COUNT] = {
    // ---- 姿态外环 ----
    PID_FLOAT(att_roll, kp), PID_FLOAT(att_roll, ki), PID_FLOAT(att_roll, kd),
    PID_FLOAT(att_roll, out_min), PID_FLOAT(att_roll, out_max),
    PID_FLOAT(att_roll, int_limit), PID_FLOAT(att_roll, threshold),
    PID_ALPHA(att_roll), PID_ENABLED(att_roll),
    PID_FLOAT(att_pitch, kp), PID_FLOAT(att_pitch, ki), PID_FLOAT(att_pitch, kd),
    PID_FLOAT(att_pitch, out_min), PID_FLOAT(att_pitch, out_max),
    PID_FLOAT(att_pitch, int_limit), PID_FLOAT(att_pitch, threshold),
    PID_ALPHA(att_pitch), PID_ENABLED(att_pitch),
    PID_FLOAT(att_yaw, kp), PID_FLOAT(att_yaw, ki), PID_FLOAT(att_yaw, kd),
    PID_FLOAT(att_yaw, out_min), PID_FLOAT(att_yaw, out_max),
    PID_FLOAT(att_yaw, int_limit), PID_FLOAT(att_yaw, threshold),
    PID_ALPHA(att_yaw), PID_ENABLED(att_yaw),
    // ---- 角速率内环 ----
    PID_FLOAT(rate_roll, kp), PID_FLOAT(rate_roll, ki), PID_FLOAT(rate_roll, kd),
    PID_FLOAT(rate_roll, out_min), PID_FLOAT(rate_roll, out_max),
    PID_FLOAT(rate_roll, int_limit), PID_FLOAT(rate_roll, threshold),
    PID_ALPHA(rate_roll), PID_ENABLED(rate_roll),
    PID_FLOAT(rate_pitch, kp), PID_FLOAT(rate_pitch, ki), PID_FLOAT(rate_pitch, kd),
    PID_FLOAT(rate_pitch, out_min), PID_FLOAT(rate_pitch, out_max),
    PID_FLOAT(rate_pitch, int_limit), PID_FLOAT(rate_pitch, threshold),
    PID_ALPHA(rate_pitch), PID_ENABLED(rate_pitch),
    PID_FLOAT(rate_yaw, kp), PID_FLOAT(rate_yaw, ki), PID_FLOAT(rate_yaw, kd),
    PID_FLOAT(rate_yaw, out_min), PID_FLOAT(rate_yaw, out_max),
    PID_FLOAT(rate_yaw, int_limit), PID_FLOAT(rate_yaw, threshold),
    PID_ALPHA(rate_yaw), PID_ENABLED(rate_yaw),
    // ---- 垂直串级 ----
    PID_FLOAT(alt_pos, kp), PID_FLOAT(alt_pos, ki), PID_FLOAT(alt_pos, kd),
    PID_FLOAT(alt_pos, out_min), PID_FLOAT(alt_pos, out_max),
    PID_FLOAT(alt_pos, int_limit), PID_FLOAT(alt_pos, threshold),
    PID_ALPHA(alt_pos), PID_ENABLED(alt_pos),
    PID_FLOAT(alt_vel, kp), PID_FLOAT(alt_vel, ki), PID_FLOAT(alt_vel, kd),
    PID_FLOAT(alt_vel, out_min), PID_FLOAT(alt_vel, out_max),
    PID_FLOAT(alt_vel, int_limit), PID_FLOAT(alt_vel, threshold),
    PID_ALPHA(alt_vel), PID_ENABLED(alt_vel),
    // ---- 水平位置/速度串级 ----
    PID_FLOAT(pos_n, kp), PID_FLOAT(pos_n, ki), PID_FLOAT(pos_n, kd),
    PID_FLOAT(pos_n, out_min), PID_FLOAT(pos_n, out_max),
    PID_FLOAT(pos_n, int_limit), PID_FLOAT(pos_n, threshold),
    PID_ALPHA(pos_n), PID_ENABLED(pos_n),
    PID_FLOAT(pos_e, kp), PID_FLOAT(pos_e, ki), PID_FLOAT(pos_e, kd),
    PID_FLOAT(pos_e, out_min), PID_FLOAT(pos_e, out_max),
    PID_FLOAT(pos_e, int_limit), PID_FLOAT(pos_e, threshold),
    PID_ALPHA(pos_e), PID_ENABLED(pos_e),
    PID_FLOAT(vel_n, kp), PID_FLOAT(vel_n, ki), PID_FLOAT(vel_n, kd),
    PID_FLOAT(vel_n, out_min), PID_FLOAT(vel_n, out_max),
    PID_FLOAT(vel_n, int_limit), PID_FLOAT(vel_n, threshold),
    PID_ALPHA(vel_n), PID_ENABLED(vel_n),
    PID_FLOAT(vel_e, kp), PID_FLOAT(vel_e, ki), PID_FLOAT(vel_e, kd),
    PID_FLOAT(vel_e, out_min), PID_FLOAT(vel_e, out_max),
    PID_FLOAT(vel_e, int_limit), PID_FLOAT(vel_e, threshold),
    PID_ALPHA(vel_e), PID_ENABLED(vel_e),
    // ---- 控制滤波器 alpha ----
    ALPHA_ENTRY("spd_alpha", speed_filter_alpha, 0), ALPHA_ENTRY("spd_alpha", speed_filter_alpha, 1),
    ALPHA_ENTRY("spd_alpha", speed_filter_alpha, 2),
    ALPHA_ENTRY("ang_alpha", angle_out_filter_alpha, 0), ALPHA_ENTRY("ang_alpha", angle_out_filter_alpha, 1),
    ALPHA_ENTRY("ang_alpha", angle_out_filter_alpha, 2),
    ALPHA_ENTRY("out_alpha", output_filter_alpha, 0), ALPHA_ENTRY("out_alpha", output_filter_alpha, 1),
    ALPHA_ENTRY("out_alpha", output_filter_alpha, 2),
    // ★ 2026-08-10 惯量逆解交叉耦合前馈使能掩码（bit0 陀螺耦合 / bit1 转子陀螺；0=全关，在线 A/B）
    // 2026-08-10 全面审查修复：bptr(bool) → u8ptr(0-255)——双位掩码此前无法写 2/3、无法恢复 0x03
    PID_U8("inertia_comp_mask", kFlightCtrlParams.inertia_comp_mask),
    ALPHA_ENTRY("spd2_alpha", speed_filter_alpha2, 0), ALPHA_ENTRY("spd2_alpha", speed_filter_alpha2, 1),
    ALPHA_ENTRY("spd2_alpha", speed_filter_alpha2, 2),   // ★ 2026-08-09 二级滤波（级联二阶，抑 30-60Hz 桨振动）
    // ---- FPV 摇杆曲线（★2026-08-11 RATE_MODE 接入，Betaflight 三参数模型）----
    //   尾部追加保持既有 ID 不变；参数名 rc_rate / rc_expo[0..2] / rc_super[0..2]
    { "rc_rate", ANO_FLOAT, &kFlightCtrlParams.rc_rate, nullptr, nullptr },
    ALPHA_ENTRY("rc_expo", rc_expo, 0), ALPHA_ENTRY("rc_expo", rc_expo, 1), ALPHA_ENTRY("rc_expo", rc_expo, 2),
    ALPHA_ENTRY("rc_super", rc_super, 0), ALPHA_ENTRY("rc_super", rc_super, 1), ALPHA_ENTRY("rc_super", rc_super, 2),
    // 2026-10-25 航向源：0=磁连续 1=磁仅初始 2=无磁手动；对准角 [deg]
    { "hdg_mode", ANO_FLOAT, &kFlightCtrlParams.heading_aid_mode, nullptr, nullptr },
    { "hdg_align", ANO_FLOAT, &kFlightCtrlParams.heading_align_deg, nullptr, nullptr },
    // 2026-10-26 GNSS 天线杆臂（相对 IMU，机体系 [m]）
    { "gnss_lever_x", ANO_FLOAT, &kFlightCtrlParams.gnss_lever_x_m, nullptr, nullptr },
    { "gnss_lever_y", ANO_FLOAT, &kFlightCtrlParams.gnss_lever_y_m, nullptr, nullptr },
    { "gnss_lever_z", ANO_FLOAT, &kFlightCtrlParams.gnss_lever_z_m, nullptr, nullptr },
    // ---- 共轴双桨 VTVL 机型参数（★2026-10-30 可标定化，共轴 15 项 ID 133-147；★task-10 分配器 6 项 142-147）----
    // 顺序/名称单一事实源 = FlightCtrlParams.h 的 BFS_COAX_PARAM_LIST（GCS 侧同序镜像）；
    // 默认值逐位 = 原 flight_control.cpp 共轴分支硬编码，写入后由 apply flight 钩子推给控制器。
#define COAX_PARAM_ENTRY(name, member) { #name, ANO_FLOAT, &kFlightCtrlParams.coax.member, nullptr, nullptr },
    BFS_COAX_PARAM_LIST(COAX_PARAM_ENTRY)
#undef COAX_PARAM_ENTRY
    // ---- 单涵道 + X 型四燃气舵机型参数（2026-11-05 新增，21 项 ID 148-168）----
    // 顺序/名称单一事实源 = FlightCtrlParams.h 的 BFS_SINGLE_EDF_PARAM_LIST（GCS 侧同序镜像）。
    // ★ 这 21 项在任何 env 下都注册（与共轴参数同一策略：ID 表跨构型统一，GCS 不需要分支）。
    //   纵列/共轴构建下写这些值不会影响控制（混控器不读），但会占用 Flash ~1KB 参数表。
    // ★ 写入后下一个 200Hz 控制拍即生效（混控器每拍读 kFlightCtrlParams.single_edf）。
#define SINGLE_EDF_PARAM_ENTRY(name, member) { #name, ANO_FLOAT, &kFlightCtrlParams.single_edf.member, nullptr, nullptr },
    BFS_SINGLE_EDF_PARAM_LIST(SINGLE_EDF_PARAM_ENTRY)
#undef SINGLE_EDF_PARAM_ENTRY
    // ---- 液体火箭 VTVL 机型参数（2026-11-29 新增，20 项 ID 169-188）----
    // 顺序/名称单一事实源 = FlightCtrlParams.h 的 BFS_LIQUID_ROCKET_PARAM_LIST（GCS 侧同序镜像）。
    // ★ 与共轴/单涵道同策略：任何 env 下都注册，非液体火箭构建写这些值不影响控制。
    // ★ 写入后下一个 200Hz 控制拍即生效（混控器每拍读 kFlightCtrlParams.liquid_rocket）。
    // ★ anno_param 层只拒绝非有限值；范围校验由 GCS 按 params.py 的 min/max 拦截
    //   （lever_m/惯量/摆角直接改变控制权限，标定写入前必须核对依据）。
#define LIQUID_ROCKET_PARAM_ENTRY(name, member) { #name, ANO_FLOAT, &kFlightCtrlParams.liquid_rocket.member, nullptr, nullptr },
    BFS_LIQUID_ROCKET_PARAM_LIST(LIQUID_ROCKET_PARAM_ENTRY)
#undef LIQUID_ROCKET_PARAM_ENTRY
    // ---- 液体火箭自适应参数（2026-11-29 新增，4 项 ID 189-192）----
    // 质量估计器调参 + 权限告警阈值；成员在 liquid_adaptive 结构体，故用独立宏。
#define LIQUID_ADAPT_PARAM_ENTRY(name, member) { #name, ANO_FLOAT, &kFlightCtrlParams.liquid_adaptive.member, nullptr, nullptr },
    BFS_LIQUID_ADAPT_PARAM_LIST(LIQUID_ADAPT_PARAM_ENTRY)
#undef LIQUID_ADAPT_PARAM_ENTRY
};
static_assert(ANO_PARAMS_COUNT == 133 + BFS_COAX_PARAM_COUNT +
                                       BFS_SINGLE_EDF_PARAM_COUNT +
                                       BFS_LIQUID_ROCKET_PARAM_COUNT +
                                       BFS_LIQUID_ADAPT_PARAM_COUNT,
              "ano_params: 液体火箭参数追加后 ANO_PARAMS_COUNT 未同步（应为 133+15+21+20+4 = 193）");
static_assert(sizeof(kAnoParams) / sizeof(kAnoParams[0]) == ANO_PARAMS_COUNT,
              "ano_params: 注册表数量与 ANO_PARAMS_COUNT 不一致");

/**
 * @brief 参数 ID → 注册表项（越界返回 nullptr，调用方必须判空）
 * @param[in] id 参数 ID（= 注册表下标，u16 但有效范围 0..ANO_PARAMS_COUNT-1）
 */
static const AnoParamEntry *anoParamAt(uint16_t id)
{
    if (id >= ANO_PARAMS_COUNT)
        return nullptr;
    return &kAnoParams[id];
}

/**
 * @brief 序列化一个参数的 PAR_VAL 字节（0xE1 应答体）
 * @param[in]  id    参数 ID
 * @param[out] out   目标缓冲
 * @param[in]  maxLen 目标缓冲剩余字节
 * @return 写入字节数（float=4 / uint8=1；无效 ID 或缓冲不足返回 0）
 * @note 直接 memcpy 内存字节 = 小端，与上位机 `struct.unpack('<f')` 对齐；
 *       u8 字段优先取 u8ptr（0-255），否则按 bool 归一到 0/1。
 */
static uint16_t anoParamSerialize(uint16_t id, uint8_t *out, uint16_t maxLen)
{
    const AnoParamEntry *e = anoParamAt(id);
    if (!e)
        return 0;
    if (e->type == ANO_FLOAT)
    {
        if (maxLen < 4)
            return 0;
        memcpy(out, e->fptr, 4);
        return 4;
    }
    if (maxLen < 1)
        return 0;
    out[0] = e->u8ptr ? *e->u8ptr : ((*e->bptr) ? 1 : 0);  // u8ptr 优先（0-255 值）
    return 1;
}

// 电调行程是安全关键项。两个写入口都按同一组互不重叠的范围判断，避免单项写入反转量程。
static bool validCoaxEndpoint(const float *field, float value)
{
    const auto &coax = kFlightCtrlParams.coax;
    if (field == &coax.motor_min_us) return bfs::coaxStopValid(value);
    if (field == &coax.motor_max_us) return bfs::coaxMaxValid(value);
    return true;
}

bool anoMigrateCoaxEscRange(float *values, uint16_t count)
{
    if (!values || count != anoParamCount()) return false;
    const int16_t lo = anoParamIdByName("coax.motor_min_us");
    const int16_t hi = anoParamIdByName("coax.motor_max_us");
    if (lo < 0 || hi < 0) return false;
    // 旧版保存整张参数表，即使未调过行程，也会把旧端点覆盖回去。
    // 只迁移旧默认组合和无效组合，保留其余合法标定及全部其他参数。
    if (!(values[lo] == 1000.f && values[hi] == 2000.f) &&
        validCoaxEndpoint(&kFlightCtrlParams.coax.motor_min_us, values[lo]) &&
        validCoaxEndpoint(&kFlightCtrlParams.coax.motor_max_us, values[hi])) return false;
    values[lo] = kFlightCtrlParamsDefaults.coax.motor_min_us;
    values[hi] = kFlightCtrlParamsDefaults.coax.motor_max_us;
    return true;
}

/**
 * @brief 反序列化 0xE1 的 PAR_VAL 并写入注册表（*不*负责 apply）
 * @param[in] id  参数 ID
 * @param[in] val PAR_VAL 字节
 * @param[in] len PAR_VAL 长度（float 必须 4、uint8 必须 1，否则整帧拒绝）
 * @return true = 已写入控制参数实例；false = 无效 ID/长度/非有限值
 * @note 拒绝 NaN/Inf：异常增益会经 applyFlightCtrlParams() 直接传播到控制输出；
 *       调用方在 true 之后必须调 `applyFlightCtrlParams()` 才能影响 PID/滤波器。
 */
static bool anoParamDeserialize(uint16_t id, const uint8_t *val, uint16_t len)
{
    const AnoParamEntry *e = anoParamAt(id);
    if (!e)
        return false;
    if (e->type == ANO_FLOAT)
    {
        if (len != 4)
            return false;
        float v;
        memcpy(&v, val, 4);
        if (!isfinite(v) || !validCoaxEndpoint(e->fptr, v)) return false;
        *e->fptr = v;
        return true;
    }
    // ANO_UINT8：u8ptr（0-255 值，如 inertia_comp_mask）/ bptr（bool，enabled）
    if (len != 1)
        return false;
    if (e->u8ptr)
    {
        *e->u8ptr = val[0];   // ★ 2026-08-10 修复：掩码可写 0-255（此前 bool 化拒绝 2/3）
        return true;
    }
    if (val[0] > 1)
        return false;
    *e->bptr = val[0] ? true : false;
    return true;
}

// ==================================================================
//  MAVLink 参数桥统一 float 接口（2026-08-10，mavlink_bridge.cpp 复用）
// ==================================================================
uint16_t anoParamCount()
{
    return ANO_PARAMS_COUNT;
}

const char *anoParamNameAt(uint16_t id)
{
    const AnoParamEntry *e = anoParamAt(id);
    return e ? e->name : nullptr;
}

/**
 * @brief 按名称查参数 ID（AnoCom 与 MAVLink 的参数名寻址共用）
 * @param[in] name 参数名（如 "hdg_mode"），区分大小写、必须精确匹配
 * @return 参数表下标（>=0）；未知名称或空串返回 -1
 * @note 线性查表，ANO_PARAMS_COUNT 约百条；调用来自地面站交互，频率低，
 *       不引入哈希表。
 */
int16_t anoParamIdByName(const char *name)
{
    if (!name || !name[0])
        return -1;
    for (uint16_t i = 0; i < ANO_PARAMS_COUNT; ++i)
    {
        const char *n = kAnoParams[i].name;
        if (n && strcmp(n, name) == 0)
            return (int16_t)i;
    }
    return -1;
}

/**
 * @brief 按 ID 读参数并统一转成 float（遥测上行与参数回读共用）
 * @param[in]  id  参数表下标
 * @param[out] out 读出的值；ANO_UINT8 按数值直转，ANO_BOOL 转 0/1
 * @return true=成功；false=ID 越界或 out 为空
 */
bool anoParamReadFloat(uint16_t id, float *out)
{
    const AnoParamEntry *e = anoParamAt(id);
    if (!e || !out)
        return false;
    if (e->type == ANO_FLOAT)
    {
        *out = *e->fptr;
        return true;
    }
    *out = e->u8ptr ? (float)(*e->u8ptr) : ((*e->bptr) ? 1.0f : 0.0f);  // ANO_UINT8 → float
    return true;
}

/**
 * @brief 按 ID 写参数（AnoCom 0xE1 与 MAVLink PARAM_SET 的唯一写入口）
 * @param[in] id    参数表下标
 * @param[in] value 目标值；BOOLEAN 转 1/0，UINT8 钳到 0–255
 * @return true=已写入；false=ID 越界或 value 为 NaN/Inf
 * @note ① 拒绝 NaN/Inf——PARAM_SET 路径曾把 NaN 写进增益，控制输出直接发散。
 *       ② UINT8 按 0–255 数值写入而非钳 0/1，否则掩码类参数（如 0x03）一旦被
 *         写成 1 就再也恢复不了原掩码。
 *       ③ 写完由调用方触发 applyFlightCtrlParams()，本函数不改运行态参数实例。
 */
bool anoParamWriteFloat(uint16_t id, float value)
{
    const AnoParamEntry *e = anoParamAt(id);
    if (!e)
        return false;
    if (!isfinite(value))
        return false;  // ★ 2026-09-01 修复：拒绝 NaN/Inf（MAVLink PARAM_SET 路径）
    if (e->type == ANO_FLOAT)
    {
        if (!validCoaxEndpoint(e->fptr, value)) return false;
        *e->fptr = value;
    }
    else
    {
        if (e->u8ptr)
        {
            // ★ 2026-08-10 修复：掩码按 0-255 值写入（此前钳 0/1 无法恢复 0x03）
            *e->u8ptr = (uint8_t)constrain(value, 0.0f, 255.0f);
        }
        else
        {
            // ANO_UINT8：0.0→false，其余→true（钳制语义，MAV_PARAM_TYPE_REAL32 来源）
            *e->bptr = (value != 0.0f);
        }
    }
    applyFlightCtrlParams();  // 无扰同步到全部 PID/滤波器实例
    return true;
}

bool anoParamsHandleRx(AnoComProtocol &ano, uint8_t funcCode,
                       const uint8_t *data, uint16_t len)
{
    uint8_t tx[32];
    uint16_t id;
    const AnoParamEntry *e;

    if (funcCode == ANO_FUNC_PARAM_CMD) // 0xE0 参数命令
    {
        if (len < 1)
            return true; // 空帧视为已消费（避免重复处理）
        const uint8_t cmd = data[0];
        // ★ 2026-11-05 协议版本自适应：匿名助手 1.x（如 1.1.5）用 **1 字节**参数 ID、
        //   NAME 定长 16；新版（V7+）用 2 字节 ID、NAME 定长 20。
        //   用请求帧 DATA 长度区分：老版 = CMD + 1 字节 VAL（len==2），
        //   新版 = CMD + 2 字节 VAL（len>=3）。应答格式跟随请求，
        //   同一份注册表可同时服务两代上位机，不需要两套固件。
        const bool legacy = (len == 2);
        switch (cmd)
        {
        case 0x01: // 读参数个数 → 官方协议：DATA = CMD(1) + VAL(u16) = 3 字节
                   // ★ 2026-11-05：原实现回 5 字节（CMD + u32），多出的 2 个 0 会被
                   //   匿名助手 2.x 当成下一帧的帧头/垃圾字节，造成帧错位、参数列表读不出。
            tx[0] = 0x01;
            tx[1] = ANO_PARAMS_COUNT & 0xFF;
            tx[2] = (ANO_PARAMS_COUNT >> 8) & 0xFF;
            ano.sendData(ANO_GND_ADDR, ANO_FUNC_PARAM_CMD, tx, 3);
            return true;

        case 0x02: // 读参数值（VAL=ID）→ 老版回 [ID u8, 值] / 新版回 [ID u16, 值]
        {
            if (legacy)
            {
                id = data[1];
            }
            else
            {
                if (len < 3)
                    return true;
                id = (uint16_t)(data[1] | (data[2] << 8));
            }
            if (!anoParamAt(id))
                return true;
            uint16_t n;
            if (legacy)
            {
                // ★ 2026-11-06 审计修复：这里必须补写 ID 首字节。
                //   原实现只序列化到 &tx[1]，tx[0] 从未赋值（tx 是未初始化数组），
                //   老版上位机按 [ID u8, 值] 解析会把值挂到栈垃圾 ID 上。
                tx[0] = (uint8_t)(id & 0xFF);
                n = anoParamSerialize(id, &tx[1], sizeof(tx) - 1);
                if (n > 0)
                    ano.sendData(ANO_GND_ADDR, ANO_FUNC_PARAM_WRITE_READ, tx, 1 + n);
            }
            else
            {
                tx[0] = id & 0xFF;
                tx[1] = (id >> 8) & 0xFF;
                n = anoParamSerialize(id, &tx[2], sizeof(tx) - 2);
                if (n > 0)
                    ano.sendData(ANO_GND_ADDR, ANO_FUNC_PARAM_WRITE_READ, tx, 2 + n);
            }
            return true;
        }

        case 0x03: // 读参数信息 → 老版 [ID u8, TYPE u8, NAME 16B] / 新版 [ID u16, TYPE, NAME 20B]
        {
            if (legacy)
            {
                id = data[1];
            }
            else
            {
                if (len < 3)
                    return true;
                id = (uint16_t)(data[1] | (data[2] << 8));
            }
            e = anoParamAt(id);
            if (!e)
                return true;
            // ★ 2026-11-05 定棺（实机 2.0.11 验证）：**参数名是定长**——
            //   官方参数信息帧 = ID + TYPE + NAME（定长 20，新版 / 16，1.x 老版），
            //   不足补 0；只有设备信息帧的 DEV_NAME 才是变长。
            //   实测证据：改成变长后匿名助手 2.0.11 只认得名称恰好 20 字符的两项
            //   （rate_pitch.int_limit / rate_pitch.threshold），其余全部无名称；
            //   改回定长 20 后整表才能读出。
            const size_t nameCap = legacy ? 16U : 20U;
            size_t nameLen = strlen(e->name);
            if (nameLen > nameCap)
            {
                nameLen = nameCap;
            }
            if (legacy)
            {
                tx[0] = id & 0xFF;
                tx[1] = e->type;
                memset(&tx[2], 0, 16);
                memcpy(&tx[2], e->name, nameLen);
                ano.sendData(ANO_GND_ADDR, ANO_FUNC_PARAM_INFO, tx, 18);
            }
            else
            {
                tx[0] = id & 0xFF;
                tx[1] = (id >> 8) & 0xFF;
                tx[2] = e->type;
                memset(&tx[3], 0, 20);
                memcpy(&tx[3], e->name, nameLen);
                ano.sendData(ANO_GND_ADDR, ANO_FUNC_PARAM_INFO, tx, 23);
            }
            return true;
        }

        case 0x10: // 命令类：VAL=0xAA 恢复默认 / 0xAB 保存
            // ★ 2026-12-29 安全门禁：恢复默认会直接改写全部控制增益并立即 apply，
            // 解锁或失控保护空中保持解锁时执行等同于飞行中改控制律，必须拒绝。
            // 0xAB 本身不写 Flash（持久化走 DBG `param save`），同样只允许上锁态触发。
            if (g_is_unlocked || failsafe_in_flight || run_mode::bench())
                return true;
            if (len >= 2 && data[1] == 0xAA)
            {
                // 恢复出厂默认（kFlightCtrlParamsDefaults 为唯一默认值源）
                kFlightCtrlParams = kFlightCtrlParamsDefaults;
                applyFlightCtrlParams();
            }
            // 0xAB 保存：协议语义是"保存参数"，本工程未把该命令接到持久化——
            // 只回校验帧，不写 Flash。持久化入口是 DBG `param save`
            // （param_store，bank2 扇区 0，上电自动加载），见 main.cpp 启动段。
            return true;

        default:
            return true; // 未实现命令：已消费（校验帧已回传，不做额外响应）
        }
    }

    if (funcCode == ANO_FUNC_PARAM_WRITE_READ) // 0xE1 参数写入
    {
        // ★ 2026-12-29 安全门禁：与 DBG `param set` 同口径。AnoCom 帧可通过数传或
        // LinkHub UDP 回程到达，若不在固件入口拦截，解锁后仍可改写增益并在下一拍生效。
        // 注意：不放进底层 anoParamWriteFloat，因为 main.cpp 上电从 Flash 恢复参数
        // 以及宿主直调库 fw_param_set 需要在模拟运行态直接写参数表。
        if (g_is_unlocked || failsafe_in_flight || run_mode::bench())
            return true;
        // 长度 → 格式（无歧义）：6=新 float / 5=老 float / 3=新 u8 / 2=老 u8
        const bool legacy = (len == 5 || len == 2);
        if (len < 2)
            return true;
        id = legacy ? data[0] : (uint16_t)(data[0] | (data[1] << 8));
        const uint8_t *val = legacy ? &data[1] : &data[2];
        const uint16_t vlen = (uint16_t)(len - (legacy ? 1 : 2));
        if (vlen == 0)
            return true;
        if (anoParamDeserialize(id, val, vlen))
            applyFlightCtrlParams(); // 无扰同步到全部 PID/滤波器实例
        return true;
    }

    return false; // 非参数帧，未消费
}
