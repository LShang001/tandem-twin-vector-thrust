/**
 * @file    ano_vars.cpp
 * @module  固件/通信（AnoVars 通用变量上报，固件侧注册表与发送）
 * @brief   定义 kAnoVars 注册表，实现 0xF2 值帧节流轮发、0xF3 清单应答、DBG 命令
 * @details 预注册变量 = 控制/状态链路高价值中间量。加变量 = kAnoVars 加一行宏
 *          （宏展开表顺序即变量 ID，与 ano_params 同模式）。
 *          上报链路：
 *            0xF2 值帧（AnoCom 灵活帧）：`[id u16 LE] + [float LE]` = 6B DATA，watch 轮转
 *            0xF3 清单帧：GCS 发 `[0x01]`→回 count；`[0x02,id]`→回 `[0x02,id,type,name16]`
 *            DBG vars 命令：list/add/remove/clear/rate/status
 *            MAVLink NAMED_VALUE_FLOAT/DEBUG_VECT：见 communication.cpp mavlinkSendTelemetry
 *          不变量：名称 ≤16B（0xF3 PAR_NAME 定长 16B）；变量 ID = 表下标；
 *          每 `200/rate` tick 发一帧、watch 内变量轮转（N 个变量各 rate/N Hz）。
 * @theory  N/A（诊断遥测，非理论模型）
 * @ref     PROTOCOL-001 §六（灵活格式帧语义）、AGENTS.md 踩坑记录（AnoVars 三坑）
 * @frame   透传变量原始坐标系（gnc_tel 为机体系/模型系，EKF 速度为 NED，见各项命名）
 * @units   统一 float32 无缩放；角度/角加速度单位见变量名（_deg / adps2 / alpha_ref）
 * @note    ★ 三坑（host segfault 三层定位，改本文件前必读）：
 *          ① 注册表定义必须 `extern` 且**不带数组大小**——带 ANO_VARS_MAX_COUNT 会让
 *             sizeof 按 64 计、ANO_VARS_COUNT 虚高，遍历到空项 name=nullptr 直接崩；
 *          ② volatile 变量（bat_voltage_mv）取址需 `const volatile float *`（见 AnoVars.h）；
 *          ③ 0xF3 变量信息应答固定 20B = CMD(1)+ID(2)+TYPE(1)+NAME(16)，缓冲少 1B 会越界。
 * @see     src/ano_vars.h、include/AnoVars.h、test_host/test_ano_vars.cpp
 */
#include "ano_vars.h"
#include "s05_link.h"
#include "AnoComProtocol.h"
#include "state_data.h"
#include "accel_observer.h"      // 三轴加速度观测量
#include "guided_thrust_kf.h"    // 垂直推力增益 k̂

// 注册表（宏展开，顺序即变量 ID）
// ★ 名称 ≤16 字符（0xF3 帧 PAR_NAME 定长 16B，超长截断导致 GCS 按名匹配失败）
// extern：const 定义默认 internal linkage，须显式 extern 与头声明一致；
// ★ 数组不带大小（[] 由初始化列表定长）——带 ANO_VARS_MAX_COUNT 会让 sizeof
//   按 64 计、ANO_VARS_COUNT 虚高，遍历到空项 name=nullptr 崩溃（host 实测 segfault）
extern const AnoVarEntry kAnoVars[] = {
    // ---- 控制链路中间量（gnc_tel，flight_control.cpp 层2 写入）----
    ANO_VAR_FLOAT("error_roll_deg",  gnc_tel.error_deg[0]),
    ANO_VAR_FLOAT("error_pitch_deg", gnc_tel.error_deg[1]),
    ANO_VAR_FLOAT("error_yaw_deg",   gnc_tel.error_deg[2]),
    ANO_VAR_FLOAT("omega_ref_roll",  gnc_tel.omega_ref_dps[0]),
    ANO_VAR_FLOAT("omega_ref_pitch", gnc_tel.omega_ref_dps[1]),
    ANO_VAR_FLOAT("omega_ref_yaw",   gnc_tel.omega_ref_dps[2]),
    // 兼容既有变量名：alpha_ref_* 始终为物理域 rad/s²。
    ANO_VAR_FLOAT("alpha_ref_x",     gnc_tel.alpha_ref_radps2[0]),
    ANO_VAR_FLOAT("alpha_ref_y",     gnc_tel.alpha_ref_radps2[1]),
    ANO_VAR_FLOAT("alpha_ref_z",     gnc_tel.alpha_ref_radps2[2]),
    ANO_VAR_FLOAT("m_cmd_x",         gnc_tel.M_cmd[0]),
    ANO_VAR_FLOAT("m_cmd_y",         gnc_tel.M_cmd[1]),
    ANO_VAR_FLOAT("m_cmd_z",         gnc_tel.M_cmd[2]),
    ANO_VAR_FLOAT("m_ff_x",          gnc_tel.M_ff[0]),
    ANO_VAR_FLOAT("m_ff_y",          gnc_tel.M_ff[1]),
    ANO_VAR_FLOAT("m_ff_z",          gnc_tel.M_ff[2]),
    ANO_VAR_FLOAT("w0_eff",          gnc_tel.w0_eff),
    ANO_VAR_FLOAT("vib_acc_g",       gnc_tel.vib_accel_rms_g),
    ANO_VAR_FLOAT("vib_gyro_dps",    gnc_tel.vib_gyro_rms_dps),
    ANO_VAR_FLOAT("vib_std",         gnc_tel.vib_accel_std_suggest),
    ANO_VAR_FLOAT("imu_temp",        imu_die_temp_c),
    ANO_VAR_FLOAT("btemp",           gnc_tel.bias_temp_slope_dps_c),
    ANO_VAR_FLOAT("bj_acc",          gnc_tel.bias_jump_accel_delta),
    ANO_VAR_FLOAT("bj_gyro",         gnc_tel.bias_jump_gyro_delta),
    ANO_VAR_FLOAT("bdrift_a",        gnc_tel.bias_drift_accel_rate),
    ANO_VAR_FLOAT("bdrift_g",        gnc_tel.bias_drift_gyro_rate),
    ANO_VAR_FLOAT("gnss_dly_tau",    gnss_status.auto_delay_tau_s),
    ANO_VAR_FLOAT("gnss_dly_res",    gnss_status.auto_delay_residual_mps),
    ANO_VAR_FLOAT("gnss_dly_sharp",  gnss_status.auto_delay_sharpness),
    // 词根另起（不与 gnss_dly_* 撞 MAVLink 9 字符截断）：延时估计失败病因
    ANO_VAR_U8("dly_rej",           gnss_status.auto_delay_reject),
    ANO_VAR_U16("dly_er",           gnss_status.auto_delay_n_erased),
    ANO_VAR_U16("dly_ng",           gnss_status.auto_delay_n_gnss),
    // 应用侧：valid 是锁存标志，这两个才回答"估计值到底有没有在用/被谁挡"
    ANO_VAR_U32("dly_app",          gnss_status.auto_delay_applied_count),
    ANO_VAR_U8("dly_blk",           gnss_status.auto_delay_apply_block),
    ANO_VAR_FLOAT("yaw_gain_sched",  gnc_tel.yaw_gain_sched),
    ANO_VAR_FLOAT("delta_f_deg",     gnc_tel.delta_f_deg),
    ANO_VAR_FLOAT("delta_t_deg",     gnc_tel.delta_t_deg),
    ANO_VAR_FLOAT("dw",              gnc_tel.dw),
    ANO_VAR_BOOL("alloc_sat_df",     gnc_tel.alloc_sat[0]),
    ANO_VAR_BOOL("alloc_sat_dt",     gnc_tel.alloc_sat[1]),
    ANO_VAR_BOOL("alloc_sat_dw",     gnc_tel.alloc_sat[2]),
    // ---- 执行器故障检测（2026-10，只读诊断；ActuatorFaultMonitor）----
    // 名称 ≤9 字符，避免 MAVLink 截断冲突。
    ANO_VAR_BOOL("afm_sjam",         g_actuator_servo_jam),
    ANO_VAR_BOOL("afm_tloss",        g_actuator_thrust_loss),
    ANO_VAR_BOOL("afm_desc",         g_actuator_controlled_descent_request),
    // ---- τm 观测器（flight_control.cpp 暴露为全局，用户点名观测量）----
    ANO_VAR_FLOAT("wf_est",          g_wf_est),
    ANO_VAR_FLOAT("wt_est",          g_wt_est),
    // ---- 状态/高度/电压 ----
    ANO_VAR_FLOAT("est_height",      estimated_height),
    ANO_VAR_FLOAT("est_vel",         estimated_velocity),
    ANO_VAR_FLOAT("vfk_height",      vfk_height),
    ANO_VAR_FLOAT("baro_alt",        baro_altitude),
    ANO_VAR_FLOAT("bat_mv",          bat_voltage_mv),
    ANO_VAR_FLOAT("throttle_pct",    throttlePercent),
    ANO_VAR_FLOAT("ch3_out_pct",     ch3_output),
    ANO_VAR_FLOAT("ch4_out_pct",     ch4_output),
    ANO_VAR_FLOAT("tvc_upper_deg",   g_tvc_upper_deg),
    ANO_VAR_FLOAT("tvc_lower_deg",   g_tvc_lower_deg),
    ANO_VAR_BOOL("unlocked",         g_is_unlocked),
    // ---- 在线辨识（角速度模式 DBG id 激励后更新）----
    ANO_VAR_FLOAT("id_b_roll",       id_b_est[0]),
    ANO_VAR_FLOAT("id_b_pitch",      id_b_est[1]),
    ANO_VAR_FLOAT("id_b_yaw",        id_b_est[2]),
    ANO_VAR_FLOAT("id_d_yaw",        id_d_est[2]),
    ANO_VAR_FLOAT("id_kp_roll",      id_kp_suggest[0]),
    ANO_VAR_FLOAT("id_kp_pitch",     id_kp_suggest[1]),
    ANO_VAR_FLOAT("id_kp_yaw",       id_kp_suggest[2]),
    // ---- EKF 速度（NED，m/s）----
    ANO_VAR_FLOAT("ekf_vel_n",       INS_GNSS_Packet.velocity_north),
    ANO_VAR_FLOAT("ekf_vel_e",       INS_GNSS_Packet.velocity_east),
    ANO_VAR_FLOAT("ekf_vel_d",       INS_GNSS_Packet.velocity_down),
    // 角度域调参观测量追加在表尾，保持既有变量 ID 不变。
    // 名称同时满足 AnoCom 16B 与 MAVLink NAMED_VALUE_FLOAT 9 字符上限；
    // 三轴在 MAVLink 中必须保持唯一，不能用会同截断为 alpha_dps 的长前缀。
    ANO_VAR_FLOAT("adps2_x",          gnc_tel.alpha_ref_dps2[0]),
    ANO_VAR_FLOAT("adps2_y",          gnc_tel.alpha_ref_dps2[1]),
    ANO_VAR_FLOAT("adps2_z",          gnc_tel.alpha_ref_dps2[2]),

    // ---- 磁测量生产链（2026-10，MagRuntimeStatus；名称满足 MAVLink ≤9 字符）----
    ANO_VAR_BOOL("mag_on",            mag_status.present),
    ANO_VAR_BOOL("mag_cal",           mag_status.cal_valid),
    ANO_VAR_BOOL("mag_refok",         mag_status.ref_valid),
    ANO_VAR_U32("mag_seq",            mag_status.seq),
    ANO_VAR_U32("mag_age",            mag_status.age_ms),
    ANO_VAR_U32("mag_fused",          mag_status.fused),
    ANO_VAR_U32("mag_rej",            mag_status.gate_rejected),
    ANO_VAR_U32("mag_erej",           mag_status.ekf_rejected),
    ANO_VAR_U8("mag_gate",            mag_status.last_gate_reason),
    ANO_VAR_FLOAT("mag_norm",         mag_status.norm_ut),
    ANO_VAR_FLOAT("mag_ndev",         mag_status.norm_dev_ut),
    ANO_VAR_FLOAT("mag_hdg",          mag_status.heading_error_deg),
    ANO_VAR_FLOAT("mag_kick",         mag_status.last_kick_deg),
    ANO_VAR_FLOAT("mag_krp",          mag_status.last_kick_rp_deg),
    ANO_VAR_FLOAT("mag_dip",          mag_status.dip_deg),
    ANO_VAR_U8("mag_init",            mag_status.init_source),

    // ---- 绝对航向/位置保持门控（2026-10，HeadingAidingGate.h；只读）----
    // hdg_abs = 当前有新鲜磁/YawGsf 绝对航向源；pos_deg = 本拍实际发生
    // AUTO_POSITION/GUIDED → AUTO_ALTITUDE 的航向不可观降级。
    ANO_VAR_BOOL("hdg_abs",           g_heading_aiding_valid),
    ANO_VAR_FLOAT("hdg_abs_age",      g_heading_aiding_age_s),
    ANO_VAR_BOOL("pos_deg",           g_mode_degraded_heading),
    ANO_VAR_BOOL("hdg_hold",          g_heading_hold_allowed),
    ANO_VAR_FLOAT("hdg_win",          g_nomag_hold_left_s),
    ANO_VAR_U8("hdg_mode",            g_heading_aid_mode),
    // 运动段姿态辅助模式（0=AHRS/1=重力直连/2=重力优先+AHRS 回退）
    ANO_VAR_U8("att_mode",            g_att_aid_mode),
    // 姿态健康：倾斜 1σ（deg）与陀螺零偏模长（deg/s）；无外部参考时的漂移预算
    ANO_VAR_FLOAT("tilt_sig",        g_nav_tilt_sigma_deg),
    ANO_VAR_FLOAT("bg_norm",         g_nav_gyro_bias_norm_dps),
    ANO_VAR_FLOAT("tilt_drift",      g_nav_tilt_drift_deg),
    ANO_VAR_BOOL("tilt_dg",          g_nav_tilt_degraded),
    ANO_VAR_BOOL("tilt_hard",        g_nav_tilt_hard),
    ANO_VAR_BOOL("tilt_fb",          g_nav_tilt_fb_active),
    ANO_VAR_BOOL("static_cal",        g_imu_static_calibrated),
    ANO_VAR_FLOAT("static_cal_s",     g_static_calib_s),

    // ---- IMU 健康（2026-10，ins_imu_health.h；只读）----
    ANO_VAR_U8("imu_state",           g_imu_health_state),
    ANO_VAR_U16("imu_fault",          g_imu_health_flags),
    ANO_VAR_FLOAT("imu_frz",          g_imu_health_frozen_s),
    ANO_VAR_FLOAT("imu_drop",         g_imu_health_no_sample_s),
    ANO_VAR_FLOAT("imu_rate",         g_imu_health_sample_rate_hz),

    // ---- 导航 IMU 增量源诊断（NavImuIncrementSelect.h；宏关闭时恒 0）----
    ANO_VAR_U32("navi_raw",           g_nav_increment_raw_ticks),
    ANO_VAR_U32("navi_fb",            g_nav_increment_fallback_ticks),

    // ---- GNSS 慢漂移/欺骗一致性（2026-10，只读）----
    ANO_VAR_BOOL("gnss_susp",         gnss_status.consistency_suspect),
    ANO_VAR_U32("gnss_crej",          gnss_status.consistency_reject_count),
    ANO_VAR_FLOAT("gnss_cres",        gnss_status.consistency_accel_res),
    ANO_VAR_FLOAT("gnss_cpos",        gnss_status.consistency_pos_res),
    ANO_VAR_FLOAT("gnss_cflw",        gnss_status.consistency_flow_res),
    ANO_VAR_FLOAT("gnss_cbar",        gnss_status.consistency_baro_span),
    ANO_VAR_U8("gnss_creas",          gnss_status.consistency_reason),
    // ---- 共轴双桨 VTVL 诊断（★2026-10-30；非共轴构型字段恒 0）----
    // 名称 ≤16B；MAVLink 9 字符可见名截断后 "coax_sat"/"coax_flt" 均唯一。
    ANO_VAR_U8("coax_sat",            gnc_tel.coax_saturated),
    ANO_VAR_U8("coax_flt",            gnc_tel.coax_fault_flags),

    // ---- IMU 原始值 + 分配饱和次数（2026-11-07）----
    // 原始值：readIMUData 步骤 2 的未校准/未滤波六轴，传感器原始轴序 RUB
    // （acc=g、gyr=dps）。与上面的 gyro_* 处理值并排即可判断"信号差异来自
    // 传感器本身还是来自校准/滤波"；不参与任何解算。
    ANO_VAR_FLOAT("imu_raw_ax",       g_imu_raw_acc_g[0]),
    ANO_VAR_FLOAT("imu_raw_ay",       g_imu_raw_acc_g[1]),
    ANO_VAR_FLOAT("imu_raw_az",       g_imu_raw_acc_g[2]),
    ANO_VAR_FLOAT("imu_raw_gx",       g_imu_raw_gyr_dps[0]),
    ANO_VAR_FLOAT("imu_raw_gy",       g_imu_raw_gyr_dps[1]),
    ANO_VAR_FLOAT("imu_raw_gz",       g_imu_raw_gyr_dps[2]),
    // 分配层饱和**次数**（原 sat_* 只是 bool）：回答"真机饱和有多频繁"。
    // 下标 0=δf 上摆(滚转) 1=δt 下摆(俯仰) 2=Δω 差速(偏航)。
    ANO_VAR_U32("sat_cnt_f",          g_alloc_sat_count[0]),
    ANO_VAR_U32("sat_cnt_t",          g_alloc_sat_count[1]),
    ANO_VAR_U32("sat_cnt_w",          g_alloc_sat_count[2]),
    // [3] = 任一通道饱和次数：三个机型分支都累加，是对比不同机型/不同
    // 调参下"执行器够不够用"的唯一可比指标。
    ANO_VAR_U32("sat_cnt_any",        g_alloc_sat_count[3]),

    // ---- 三轴运动加速度观测量（2026-12-03，供上位机制导算法）----
    // 由 include/accel_observer.h 的 [位置,速度,加速度] KF 融合比力与 EKF
    // 位置/速度得到：低噪声、无低通滞后。**只是观测量，不参与控制**。
    // 口径与上位机制导指令一致：N/E 为 NED 水平轴，up 向上为正、已扣重力。
    // acc_valid=0 表示导航未就绪或原点未设，此时三个加速度恒 0，不可用。
    ANO_VAR_FLOAT("acc_n",            bfs::g_accel_est_north_mps2),
    ANO_VAR_FLOAT("acc_e",            bfs::g_accel_est_east_mps2),
    ANO_VAR_FLOAT("acc_up",           bfs::g_accel_est_up_mps2),
    ANO_VAR_FLOAT("acc_valid",        bfs::g_accel_est_valid),
    // 各轴观测噪声水平（比力新息 RMS）：上位机据此判断该轴估计能否使用。
    // 噪声远大于该轴真实加速度幅度时不可用（典型：定高垂直轴遇强振动）。
    // ★ 名称用 sd 而非 noise：MAVLink NAMED_VALUE_FLOAT 名限 9 字符，
    //   acc_noise_n/e/up 会被截成同一个 acc_noise 而冲突。
    ANO_VAR_FLOAT("acc_sd_n",         bfs::g_accel_noise_north_mps2),
    ANO_VAR_FLOAT("acc_sd_e",         bfs::g_accel_noise_east_mps2),
    ANO_VAR_FLOAT("acc_sd_up",        bfs::g_accel_noise_up_mps2),
    // 垂直推力增益估计（GUIDED 垂直补偿用的 k̂）：上位机可据此判断当前
    // 质量/推力偏差，未来做水平前馈时也需要它。未启用估计或导航未就绪时为 1。
    ANO_VAR_FLOAT("thrust_k",         bfs::g_guided_thrust_gain),
#ifdef BFS_UNIFIED_RUN_MODE
    // 仅按需观察，沿用现有 0xF2 变量帧。0xAB 是上位机误差，不能加到控制量。
    ANO_VAR_FLOAT("s05_err_u", s05::session().echo.up),
    ANO_VAR_FLOAT("s05_err_e", s05::session().echo.east),
    ANO_VAR_FLOAT("s05_err_n", s05::session().echo.north),
    ANO_VAR_U32("s05_obs",    s05::session().observations),
    ANO_VAR_U32("s05_deny",   s05::session().denied),
    ANO_VAR_U32("s05_lost",   s05::session().timeouts),
    ANO_VAR_U32("s05_txs",    s05::session().txStates),
    ANO_VAR_U32("s05_txg",    s05::session().txNav),
    ANO_VAR_U32("s05_skip",   s05::session().txSkipped),
#endif
};
static_assert(sizeof(kAnoVars) / sizeof(kAnoVars[0]) <= ANO_VARS_MAX_COUNT,
              "ano_vars: 注册表超上限");

// extern：const 定义默认 internal linkage，须显式 extern 与头声明一致
extern const uint16_t ANO_VARS_COUNT = sizeof(kAnoVars) / sizeof(kAnoVars[0]);

// 上报集合状态（默认 50Hz）
AnoVarWatchState g_ano_var_watch = { {0}, 0, 50 };

// 变量 ID → 表项（越界返回 nullptr；MAVLink 调试通道共用）
const AnoVarEntry *anoVarAt(uint16_t id)
{
    if (id >= ANO_VARS_COUNT)
        return nullptr;
    return &kAnoVars[id];
}

// ------------------------------------------------------------------
//  0xF3 清单请求应答（仿 0xE0/0xE2 模式，只读不回 0x00 校验帧）
// ------------------------------------------------------------------
static void anoVarsHandleList(AnoComProtocol &ano, const uint8_t *data, uint16_t len)
{
    if (len < 1)
        return;
    // ★ 2026-08-10 越界修复：变量信息帧 = CMD(1) + ID(2) + TYPE(1) + NAME(16) = 20B，
    //   原数组 1+2+16=19B 致 memset(&tx[4],0,16) 越界写 1 字节（编译 -Warray-bounds 坐实）
    uint8_t tx[1 + 2 + 1 + 16];
    if (data[0] == 0x01) // 读变量个数
    {
        tx[0] = 0x01;
        tx[1] = ANO_VARS_COUNT & 0xFF;
        tx[2] = (ANO_VARS_COUNT >> 8) & 0xFF;
        ano.sendData(ANO_GND_STATION_ADDR, 0xF3, tx, 3);
        return;
    }
    if (data[0] == 0x02 && len >= 3) // 读变量信息 [id u16]
    {
        uint16_t id = (uint16_t)(data[1] | (data[2] << 8));
        const AnoVarEntry *e = anoVarAt(id);
        if (!e)
            return;
        tx[0] = 0x02;
        tx[1] = id & 0xFF;
        tx[2] = (id >> 8) & 0xFF;
        tx[3] = e->type;
        memset(&tx[4], 0, 16); // PAR_NAME 定长 16B
        uint16_t n = 0;
        while (e->name[n] && n < 15)
            n++;
        memcpy(&tx[4], e->name, n);
        ano.sendData(ANO_GND_STATION_ADDR, 0xF3, tx, 4 + 16);
        return;
    }
    // 未实现命令：静默（仿 0xE2 无校验回执）
}

// ------------------------------------------------------------------
//  0xF2 值帧发送（handleAnoCom 200Hz 调用，内部节流 + watch 轮转）
//  每 (200/rate) tick 发一帧（当前轮转变量）——watch 1 个变量即达
//  rate Hz；N 个变量时每个 = rate/N Hz。live-read，不走组缓存。
// ------------------------------------------------------------------
static uint32_t s_vars_tick = 0;
static uint8_t s_vars_idx = 0;

void anoVarsSendTick(AnoComProtocol &ano)
{
    if (anoVarWatchEmpty())
        return;
    const uint32_t period = 200u / (uint32_t)g_ano_var_watch.rate_hz; // 1-200Hz
    if (s_vars_tick++ % period != 0)
        return;

    uint8_t tx[6];
    uint16_t id = g_ano_var_watch.ids[s_vars_idx];
    const AnoVarEntry *e = anoVarAt(id);
    if (!e)
    {
        s_vars_idx = 0;
        return;
    }
    float v = anoVarGetValue(*e);
    tx[0] = id & 0xFF;
    tx[1] = (id >> 8) & 0xFF;
    memcpy(&tx[2], &v, 4);
    ano.sendData(ANO_GND_STATION_ADDR, 0xF2, tx, 6);

    s_vars_idx = (s_vars_idx + 1) % g_ano_var_watch.count;
}

// ------------------------------------------------------------------
//  上行分派（communication.cpp onAnoRxFrame 调用）
// ------------------------------------------------------------------
void anoVarsHandleRx(AnoComProtocol &ano, uint8_t funcCode,
                     const uint8_t *data, uint16_t len)
{
    if (funcCode == 0xF3)
        anoVarsHandleList(ano, data, len);
    // 0xF2 是下行值帧，无上行
}

// ------------------------------------------------------------------
//  DBG vars 命令（handleDebugConsole 分派）
// ------------------------------------------------------------------
namespace {
// DBG `vars list` 分片游标（2026-12-05）：一次任务调用只输出若干行，
// 由 handleDebugTask 每拍推进，避免 134 行同步格式化占满 5ms 调度周期。
uint16_t s_vars_list_cursor = 0;
bool s_vars_list_active = false;
// 2026-12-05：dump 模式——同一套分片机制输出「名称=当前值」，
// 一次拿全 134 个变量的值，不必逐条 vars get。
bool s_vars_list_dump = false;
} // namespace

void anoVarsListStart(bool dump)
{
    s_vars_list_cursor = 0;
    s_vars_list_active = true;
    s_vars_list_dump = dump;
}

bool anoVarsListActive()
{
    return s_vars_list_active;
}

void anoVarsListCancel()
{
    s_vars_list_active = false;
}

/**
 * @brief 分片输出变量清单（每拍最多 lines 行）
 * @return true 表示还有剩余行，需要下一拍继续
 */
bool anoVarsListStep(Uart &serial, uint8_t lines)
{
    if (!s_vars_list_active)
    {
        return false;
    }
    if (s_vars_list_cursor == 0)
    {
        if (s_vars_list_dump)
        {
            serial.print(F("[DBG] vars dump: "));
            serial.print(ANO_VARS_COUNT);
            serial.println(F(" values"));
        }
        else
        {
            serial.print(F("[DBG] vars list: "));
            serial.print(ANO_VARS_COUNT);
            serial.println(F(" registered"));
        }
    }
    // dump 模式每行更长（名称=值），每拍限制 32 行，避免单拍输出超 1KB
    if (s_vars_list_dump && lines > 32)
    {
        lines = 32;
    }
    for (uint8_t n = 0; n < lines && s_vars_list_cursor < ANO_VARS_COUNT;
         ++n, ++s_vars_list_cursor)
    {
        serial.print(F("  "));
        serial.print(s_vars_list_cursor);
        serial.print(' ');
        serial.print(kAnoVars[s_vars_list_cursor].name);
        if (s_vars_list_dump)
        {
            serial.print('=');
            serial.println(anoVarGetValue(kAnoVars[s_vars_list_cursor]), 4);
        }
        else
        {
            serial.print(F(" type="));
            serial.println((int)kAnoVars[s_vars_list_cursor].type);
        }
    }
    if (s_vars_list_cursor >= ANO_VARS_COUNT)
    {
        serial.println(s_vars_list_dump ? F("[DBG] vars dump end")
                                        : F("[DBG] vars list end"));
        s_vars_list_active = false;
        return false;
    }
    return true;
}

void anoVarsDebugCommand(Uart &serial, char *args)
{
    // 跳前导空格（分派传入 line+4，命令与参数间有空格）
    while (args && *args == ' ')
        args++;
    // 无参数：状态
    if (!args || args[0] == '\0')
    {
        serial.print(F("[DBG] vars: watch "));
        serial.print(g_ano_var_watch.count);
        serial.print(F("/"));
        serial.print(ANO_VARS_MAX_WATCH);
        serial.print(F(" @"));
        serial.print(g_ano_var_watch.rate_hz);
        serial.println(F("Hz  (list/add <name>/remove <name>/clear/rate <hz>)"));
        for (uint8_t i = 0; i < g_ano_var_watch.count; i++)
        {
            const AnoVarEntry *e = anoVarAt(g_ano_var_watch.ids[i]);
            serial.print(F("  ["));
            serial.print(i);
            serial.print(F("] "));
            serial.println(e ? e->name : "?");
        }
        return;
    }
    if (strncmp(args, "list", 4) == 0 && (args[4] == '\0' || args[4] == ' '))
    {
        // 2026-12-05：改为分片输出（每拍 8 行，约 200B），命令本身立即返回，
        // 由 handleDebugTask 逐拍推进，避免单拍格式化 134 行扰动飞控时序。
        anoVarsListStart(false);
        serial.println(F("[DBG] vars list 分片输出中"));
        return;
    }
    if (strncmp(args, "dump", 4) == 0 && (args[4] == '\0' || args[4] == ' '))
    {
        // 2026-12-05：一次输出全部变量的当前值（名称=值），比逐条 vars get 快一个数量级。
        // 与 list 共用分片机制，dump 模式每拍 32 行。
        anoVarsListStart(true);
        serial.println(F("[DBG] vars dump 分片输出中（每拍 32 行）"));
        return;
    }
    if (strncmp(args, "add ", 4) == 0)
    {
        char *name = args + 4;
        // 去尾空白
        char *end = name + strlen(name);
        while (end > name && (end[-1] == ' ' || end[-1] == '\r' || end[-1] == '\n'))
            *--end = '\0';
        if (anoVarWatchAddName(name))
        {
            serial.print(F("[DBG] vars: added '"));
            serial.print(name);
            serial.print(F("' ("));
            serial.print(g_ano_var_watch.count);
            serial.println(F("/16)"));
        }
        else
        {
            serial.print(F("[DBG] vars: add failed — 未找到 '"));
            serial.print(name);
            serial.println(F("' 或已存在/满 16"));
        }
        return;
    }
    if (strncmp(args, "remove ", 7) == 0)
    {
        if (anoVarWatchRemoveName(args + 7))
        {
            serial.print(F("[DBG] vars: removed '"));
            serial.print(args + 7);
            serial.println(F("'"));
        }
        else
        {
            serial.print(F("[DBG] vars: remove failed — 未找到 '"));
            serial.print(args + 7);
            serial.println(F("'"));
        }
        return;
    }
    if (strncmp(args, "clear", 5) == 0)
    {
        anoVarWatchClear();
        serial.println(F("[DBG] vars: watch cleared"));
        return;
    }
    if (strncmp(args, "rate ", 5) == 0)
    {
        int hz = atoi(args + 5);
        if (hz < 1 || hz > 200)
        {
            serial.println(F("[DBG] vars: rate 范围 1-200Hz"));
            return;
        }
        anoVarWatchSetRate((uint8_t)hz);
        serial.print(F("[DBG] vars: rate="));
        serial.print(g_ano_var_watch.rate_hz);
        serial.println(F("Hz"));
        return;
    }
    serial.println(F("[DBG] vars: 用法 list / add <name> / remove <name> / clear / rate <hz>"));
}
