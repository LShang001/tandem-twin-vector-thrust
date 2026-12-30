/**
 * @file    fw_sil_guidance_main.cpp
 * @module  固件/宿主 SIL（fw-tests：制导算法联合仿真入口）
 * @brief   UDP 双向桥接的真实固件 SIL：外部制导算法 ↔ 真实 runGNCExecutive() 闭环
 * @details 被测：真实固件 `runGNCExecutive()` 及其控制链（不复制控制律）。
 *          输入：UDP 端口（默认 7001）收 14 B 指令帧 `0xAA + 3×float(U,E,N) + 0x55`；
 *          处理：本文件提供 6DOF 单刚体 plant（平动用四元数把推力旋到 NED）、
 *          电机一阶滞后、传感器直注与执行器解算；固件代码照常跑 200 Hz；
 *          飞控在每拍把状态打包为 98 B S05 状态帧
 *          `0xAA + 18×float(auto,fire,t,pn,pe,pu,vn,ve,vu,roll,pitch,yaw,gx,gy,gz,au,ae,an) + 3×double(局部仿真留零) + 0x55`
 *          发往 UDP 端口（默认 7002）。
 *          运行：BIN_DIR=T:/fw_sil bash test_host/fw_sil/build_and_run_guidance.sh [rx_port] [tx_port]
 * @theory  plant 侧为牛顿-欧拉刚性体；GUIDED 模式进入条件见
 *          `math_utils.h::getControlMode()`（CH7>1650 且 trajectoryPlanningStarted）
 * @frame   plant NED（n/e/d），姿态用机体 FRD 四元数；状态帧天向取 -pos_d（Up+）
 * @units   位置 m，速度 m/s，姿态 rad，角速度 rad/s，加速度 m/s²，时间 s
 * @note    与实机差异：无气动、无风、无振动、传感器直注无噪声；
 *          本入口**只用于算法联调**，不构成飞行品质证据。
 * @test    G1 制导算法给零指令时 plant 保持悬停；G2 收到加速度指令后按指令机动
 * @see     fw_sil_main.cpp（定高/手动入口）、test_host/fw_sil/README.md
 */
#include "state_data.h"
#include "sil_flight_state.h" // 飞行状态前置条件集中声明（禁止手抄）
#include "sil_runner.h"       // 五模块公共运行器（指令/传感/固件/执行器/被控对象）
#include "flight_control.h"
#include "TandemVec_Propulsion.h"
#include "TandemVec_Config.h"
#include "Quat4f.h"
#include "QuaternionMath.h"
#include "fw_sil_plant_6dof.h"

#include <cmath>
#include <random>
#include <cstdio>
#include <cstring>
#include <cstdlib>

#ifdef _WIN32
// 注意：stub/Arduino.h 把 INPUT 定义成宏（#define INPUT 0），与 winuser.h 的
// INPUT 结构体名冲突；此处先撤销宏再引入 winsock2，避免构建被平台头阻断。
#undef INPUT
#include <winsock2.h>
#include <ws2tcpip.h>
#include <mmsystem.h>
typedef int socklen_t;
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fcntl.h>   // fcntl / F_SETFL / O_NONBLOCK：UDP 非阻塞（Windows 走 ioctlsocket）
#endif

// 仅诊断：读 KF 的 k̂（未启用 KF 的变体里该符号不存在，落 CSV 时写 1.0）
#ifdef BFS_GUIDED_THRUST_KF
#include "guided_thrust_kf.h"
#endif

#include "accel_observer.h"   // 三轴加速度观测器（精度评估用，不参与控制）

static const TandemVecParams &P = kDefaultTandemVecParams;
// 模型不确定性注入（默认 1.0 = 名义模型）：
//   g_plant_mass   质量缩放（电池/载荷变化）
//   g_thrust_scale 推力缩放（电压下降 / ESC 个体差异）
static float g_plant_mass_scale = 1.0f;
static float g_thrust_scale = 1.0f;
static float g_plant_mass = 1.0f;
static float g_last_specific_force_up = 0.0f; // 上一拍机体比力（FRD z，向上为负）
// IMU 加速度噪声注入（真实振动/量化噪声），用于验证加速度闭环会不会被噪声带坏
static float g_accel_noise_rms = 0.0f;
// 窄带振动频率（Hz）：>0 用转频+2次谐波，=0 用宽带白噪声（保守上界）
static float g_vib_narrow_hz = 0.0f;
// 当前 SIL 时刻（供窄带振动相位用），每拍由 command 模块推进
static float g_sil_t_now = 0.0f;
// 垂速观测噪声相对位置噪声的比例：0.3=保守（σ_v=0.09 @σ_p=0.3）；
// RTK 固定解下真实垂速可达 0.02~0.05 m/s，对应比例 0.07~0.17
static float g_obs_vscale = 0.3f;
static std::mt19937 g_rng(20261103u);
static std::normal_distribution<float> g_gauss(0.0f, 1.0f);
// 传感器延迟注入（ms）与陀螺零偏（rad/s），模拟真实 IMU 链路
static float g_accel_delay_s = 0.0f;
static float g_gyro_bias = 0.0f;
static const int kDelayBuf = 64;
static float g_accel_hist[kDelayBuf] = {0};
static int g_accel_hist_idx = 0;
static int g_delay_steps = 0;
// 导航观测（高度/垂速）噪声与延迟：真实飞行里这两路来自 EKF（气压+GNSS+IMU 融合），
// 本身带噪声与几十毫秒滞后。若 SIL 直接喂真值，加速度补偿会因"观测过于理想"而虚高，
// 估不出真实可用性。默认 0 = 保持原行为（真值直通），仅在对比实验里打开。
static float g_obs_noise_rms = 0.0f;   // 高度观测噪声 σ（m）；垂速按 0.3 倍折算
static float g_obs_delay_s = 0.0f;
static int g_obs_delay_steps = 0;
static const int kObsDelayBuf = 128;   // 0.64 s @200 Hz，足够覆盖导航滞后
static float g_obs_h_hist[kObsDelayBuf] = {0};
static float g_obs_v_hist[kObsDelayBuf] = {0};
static int g_obs_hist_idx = 0;
// 水平位置/速度观测的噪声+滞后缓冲（与垂直同参数，独立索引）
static float g_obs_pn_hist[kObsDelayBuf] = {0};
static float g_obs_pe_hist[kObsDelayBuf] = {0};
static float g_obs_vn_hist[kObsDelayBuf] = {0};
static float g_obs_ve_hist[kObsDelayBuf] = {0};
static int g_obs_hist_idx_h = 0;
// k̂ 对真值时间序列（仅诊断；nullptr = 不记录）
static FILE *g_klog = nullptr;
// 三轴加速度估计对真值时间序列（仅诊断；nullptr = 不记录）
static FILE *g_alog = nullptr;
// 垂直轴加速度过程噪声覆盖（扫参用；<=0 表示用头文件默认）
static float g_obs_vert_qa = 0.0f;
// 比力观测预处理截止频率覆盖（Hz；<0 表示用头文件默认，0=旁路）
static float g_obs_prefc = -1.0f;
static const ServoConfig &SC = kDefaultServoConfig;

struct Motor
{
  float w, target, tau;
  Motor(float w0 = 0.0f, float t = 0.28f) : w(w0), target(w0), tau(t) {}
  void set(float wt) { target = wt; }
  float step(float dt) { w += (target - w) * fminf(dt / tau, 1.0f); return w; }
};

/** @brief 高精度 6DOF 刚体：完整欧拉方程 + RK4 四元数 + 二次气动阻力 + 质量可时变
 *
 *  状态 y = [pn, pe, pd, vn, ve, vd, qw, qx, qy, qz, wx, wy, wz]
 *  平动：a = (T·(-z_b) + F_aero)/m + g_ned，F_aero = -½ρ·CdA·|v|·v
 *  转动：I·ω̇ = M_b - ω×(I·ω)（对角惯量下退化为欧拉方程三分量）
 *  积分：四阶 Runge–Kutta（与项目红线「四元数 RK4 + 每阶段保范」一致）
 */
// 高精度 6DOF plant：RK4 + 完整欧拉方程，见 fw_sil_plant_6dof.h
using Body = SilBody6Dof;

static void set_rc(uint16_t throttle, uint16_t mode, bool unlock,
                   uint16_t roll = 1500, uint16_t pitch = 1500,
                   uint16_t ignition = 1800)
{
  for (int i = 0; i < 9; ++i) raw_rc_values[i] = 1500;
  raw_rc_values[0] = roll;
  raw_rc_values[1] = pitch;
  raw_rc_values[2] = throttle;
  raw_rc_values[3] = 1500;
  raw_rc_values[4] = unlock ? 1800 : 1000;
  raw_rc_values[5] = ignition;
  raw_rc_values[6] = mode;
  raw_rc_values[7] = 1000;
  raw_rc_values[8] = 1000;
}

static void feed_sensors(const Body &b)
{
  float roll, pitch, yaw;
  b.euler(roll, pitch, yaw);
  AHRS_Packet.Roll = roll;
  AHRS_Packet.Pitch = pitch;
  AHRS_Packet.Heading = yaw;
  AHRS_Packet.Qw = b.q.w; AHRS_Packet.Qx = b.q.x;
  AHRS_Packet.Qy = b.q.y; AHRS_Packet.Qz = b.q.z;

  icm_gyro_x = b.omega[0];
  icm_gyro_y = b.omega[1];
  icm_gyro_z = b.omega[2];
  current_omega_dps_body_filtered = Vector3(b.omega[0] * 57.29578f,
                                            b.omega[1] * 57.29578f,
                                            b.omega[2] * 57.29578f);

  estimated_height = -b.pos_d;
  relative_north = b.pos_n;
  relative_east = b.pos_e;
  relative_down = b.pos_d;
  fused_north_pos = b.pos_n;
  fused_east_pos = b.pos_e;
  fused_north_vel = b.vel_n;
  fused_east_vel = b.vel_e;

  INS_GNSS_Packet.location_north = b.pos_n;
  INS_GNSS_Packet.location_east = b.pos_e;
  INS_GNSS_Packet.location_down = b.pos_d;
  INS_GNSS_Packet.velocity_north = b.vel_n;
  INS_GNSS_Packet.velocity_east = b.vel_e;
  INS_GNSS_Packet.velocity_down = b.vel_d;
  // EKF 天向速度估计注入（Up+）：速度差分闭环的输入；噪声按加速度噪声的
  // 1/20 折算（真实 EKF 输出比原始 IMU 干净），无噪声时为真值。
  estimated_velocity = -b.vel_d;
  if (g_accel_noise_rms > 0.0f)
  {
    estimated_velocity += (g_accel_noise_rms * 0.05f) * g_gauss(g_rng);
  }

  // 导航观测通道：高度/垂速按 EKF 输出建模（噪声 + 滞后）。
  // 真实飞行中这两路由气压计/GNSS/IMU 融合得到，带可观噪声与几十毫秒滞后；
  // 直接喂真值会让加速度估计器"白拿"理想观测，结论偏乐观。
  if (g_obs_noise_rms > 0.0f || g_obs_delay_steps > 0)
  {
    float h_obs = estimated_height;
    float v_obs = estimated_velocity;
    if (g_obs_noise_rms > 0.0f)
    {
      h_obs += g_obs_noise_rms * g_gauss(g_rng);
      v_obs += (g_obs_noise_rms * g_obs_vscale) * g_gauss(g_rng);
    }
    g_obs_h_hist[g_obs_hist_idx] = h_obs;
    g_obs_v_hist[g_obs_hist_idx] = v_obs;
    g_obs_hist_idx = (g_obs_hist_idx + 1) % kObsDelayBuf;
    if (g_obs_delay_steps > 0)
    {
      int ri = (g_obs_hist_idx - 1 - g_obs_delay_steps + kObsDelayBuf * 2) % kObsDelayBuf;
      h_obs = g_obs_h_hist[ri];
      v_obs = g_obs_v_hist[ri];
    }
    estimated_height = h_obs;
    estimated_velocity = v_obs;

    // 水平位置/速度同样按 EKF 输出建模（噪声 + 滞后），否则水平加速度
    // 估计会"白拿"理想水平观测，结论偏乐观。位置噪声同 σ，速度取 0.3σ。
    float pn_obs = INS_GNSS_Packet.location_north;
    float pe_obs = INS_GNSS_Packet.location_east;
    float vn_obs = INS_GNSS_Packet.velocity_north;
    float ve_obs = INS_GNSS_Packet.velocity_east;
    if (g_obs_noise_rms > 0.0f)
    {
      pn_obs += g_obs_noise_rms * g_gauss(g_rng);
      pe_obs += g_obs_noise_rms * g_gauss(g_rng);
      vn_obs += (g_obs_noise_rms * 0.3f) * g_gauss(g_rng);
      ve_obs += (g_obs_noise_rms * 0.3f) * g_gauss(g_rng);
    }
    g_obs_pn_hist[g_obs_hist_idx_h] = pn_obs;
    g_obs_pe_hist[g_obs_hist_idx_h] = pe_obs;
    g_obs_vn_hist[g_obs_hist_idx_h] = vn_obs;
    g_obs_ve_hist[g_obs_hist_idx_h] = ve_obs;
    g_obs_hist_idx_h = (g_obs_hist_idx_h + 1) % kObsDelayBuf;
    if (g_obs_delay_steps > 0)
    {
      const int ri = (g_obs_hist_idx_h - 1 - g_obs_delay_steps + kObsDelayBuf * 2)
                     % kObsDelayBuf;
      pn_obs = g_obs_pn_hist[ri];
      pe_obs = g_obs_pe_hist[ri];
      vn_obs = g_obs_vn_hist[ri];
      ve_obs = g_obs_ve_hist[ri];
    }
    INS_GNSS_Packet.location_north = pn_obs;
    INS_GNSS_Packet.location_east = pe_obs;
    INS_GNSS_Packet.velocity_north = vn_obs;
    INS_GNSS_Packet.velocity_east = ve_obs;
  }

  // IMU 比力注入（机体 FRD）：本 plant 只有推力，推力沿机体 -z，
  // 故比力 = -F/m（z 分量为负、向上）。加速度闭环修正用得到。
  //
  // ★ 必须复现固件的真实采样链，否则噪声模型失真：
  //   固件 IMU 任务 2 kHz 采样 → ComplementaryFilter(0.02/0.02/0.05) 低通
  //   （state_data.cpp，fc≈6.4/6.4/16.3 Hz）→ 控制环 200 Hz 取用 icm_accel_*。
  //   本入口按 200 Hz 运行，故每拍内跑 10 个 2 kHz 子步：振动在子步上按真实
  //   相位生成、逐子步低通，取末子步输出作为本拍值。
  //   ★ 不能直接在 200 Hz 上生成 100 Hz 振动：100 Hz 正好是 Nyquist、
  //     2 次谐波 200 Hz 会混叠成**直流**，实测把 k̂ 从 1.0 带偏到 0.746、
  //     末高度顶到 10.62 m。白噪声因混叠后统计性质不变而掩盖了该问题。
  icm_accel_x = 0.0f;
  icm_accel_y = 0.0f;
  const float acc_z_base = g_last_specific_force_up;
  static float s_acc_lpf_x = 0.0f, s_acc_lpf_y = 0.0f, s_acc_lpf_z = 0.0f;
  static bool s_acc_lpf_init = false;
  if (!s_acc_lpf_init)
  {
    s_acc_lpf_z = acc_z_base;
    s_acc_lpf_init = true;
  }
  constexpr int kImuSub = 10;              // 2 kHz / 200 Hz
  constexpr float kSubDt = 1.0f / 2000.0f;
  float acc_z = s_acc_lpf_z;
  for (int j = 0; j < kImuSub; ++j)
  {
    float raw_z = acc_z_base;
    if (g_accel_noise_rms > 0.0f)
    {
      if (g_vib_narrow_hz > 0.0f)
      {
        // 窄带振动：转频 + 2 次谐波（真实螺旋桨/电机谱）。
        // 两个等幅正弦叠加 RMS = 幅值，故各取 rms/√2 使总 RMS = 设定值。
        const float tj = g_sil_t_now + (float)j * kSubDt;
        const float w = 2.0f * 3.14159265f * g_vib_narrow_hz;
        const float amp = g_accel_noise_rms * 0.7071f;
        raw_z += amp * std::sin(w * tj) + amp * std::sin(2.0f * w * tj + 1.1f);
      }
      else
      {
        raw_z += g_accel_noise_rms * g_gauss(g_rng);   // 宽带白噪声（保守上界）
      }
    }
    // 与固件逐位同系数（2 kHz 下的 α）
    s_acc_lpf_z += 0.05f * (raw_z - s_acc_lpf_z);
    acc_z = s_acc_lpf_z;
  }
  // 延迟：最近 N 步的环形缓冲
  g_accel_hist[g_accel_hist_idx] = acc_z;
  g_accel_hist_idx = (g_accel_hist_idx + 1) % kDelayBuf;
  if (g_delay_steps > 0)
  {
    int read_idx = (g_accel_hist_idx - 1 - g_delay_steps + kDelayBuf * 2) % kDelayBuf;
    acc_z = g_accel_hist[read_idx];
  }
  icm_accel_z = acc_z;
  icm_gyro_x += g_gyro_bias;
}

/** @brief 从一个 UDP 套接字非阻塞取一帧 14 B 制导指令，成功返回 true */
static bool try_recv_command(int sock, float &au, float &ae, float &an)
{
  uint8_t buf[64];
  const int n = (int)recv(sock, (char *)buf, sizeof(buf), 0);
  if (n != 14)
  {
    return false;
  }
  if (buf[0] != 0xAA || buf[13] != 0x55)
  {
    return false;
  }
  std::memcpy(&au, &buf[1], sizeof(float));
  std::memcpy(&ae, &buf[5], sizeof(float));
  std::memcpy(&an, &buf[9], sizeof(float));
  return std::abs(au)<10.f && std::abs(ae)<10.f && std::abs(an)<10.f;
}

/** @brief 把本拍状态打包成 98 B S05 状态帧发往制导侧 */
static void send_state(int sock, const sockaddr_in &dst, float t, const Body &b,
                       float acc_u, float acc_e, float acc_n)
{
  float roll, pitch, yaw;
  b.euler(roll, pitch, yaw);
  float f[18] = {
      1.0f, 1.0f, t,
      b.pos_n, b.pos_e, -b.pos_d,
      b.vel_n, b.vel_e, -b.vel_d,
      roll, pitch, yaw,
      b.omega[0], b.omega[1], b.omega[2],
      acc_u, acc_e, acc_n};
  // 此 UDP 夹具仅模拟局部运动，原点留零。真实 GNSS 双帧与校验由 check_s05.py 走固件验证。
  uint8_t frame[98]{};
  frame[0] = 0xAA;
  std::memcpy(&frame[1], f, sizeof(f));
  frame[97] = 0x55;
  sendto(sock, (const char *)frame, sizeof(frame), 0,
         (const sockaddr *)&dst, sizeof(dst));
}

int main(int argc, char **argv)
{
#ifdef _WIN32
  WSADATA wsa;
  WSAStartup(MAKEWORD(2, 2), &wsa);
  // 1 ms 定时器分辨率：否则 Sleep(4) 实际约 15.6 ms，仿真会比实时慢 3~4 倍，
  // 制导侧按墙钟发指令会被当成"超时"。
  timeBeginPeriod(1);
#endif
  const int rx_port = (argc > 1) ? std::atoi(argv[1]) : 7001;
  const int tx_port = (argc > 2) ? std::atoi(argv[2]) : 7002;
  g_plant_mass_scale = (argc > 3) ? (float)std::atof(argv[3]) : 1.0f;
  g_thrust_scale = (argc > 4) ? (float)std::atof(argv[4]) : 1.0f;
  if (g_plant_mass_scale <= 0.0f) g_plant_mass_scale = 1.0f;
  if (g_thrust_scale <= 0.0f) g_thrust_scale = 1.0f;
  g_accel_noise_rms = (argc > 5) ? (float)std::atof(argv[5]) : 0.0f;
  g_accel_delay_s = (argc > 6) ? (float)std::atof(argv[6]) : 0.0f;
  g_gyro_bias = (argc > 7) ? (float)std::atof(argv[7]) : 0.0f;
  const float pos_step_n = (argc > 8) ? (float)std::atof(argv[8]) : 0.0f;
  const char *test_mode = (argc > 9) ? argv[9] : "auto";
  // 时长可传（默认 60 s）：调闭环时用 10 s 快速迭代，不必每次等满一分钟
  const float sim_seconds = (argc > 10) ? (float)std::atof(argv[10]) : 60.0f;
  // 导航观测噪声/滞后（默认 0 = 真值直通，保持既有行为）
  g_obs_noise_rms = (argc > 11) ? (float)std::atof(argv[11]) : 0.0f;
  g_obs_delay_s = (argc > 12) ? (float)std::atof(argv[12]) : 0.0f;
  if (g_obs_noise_rms < 0.0f) g_obs_noise_rms = 0.0f;
  if (g_obs_delay_s < 0.0f) g_obs_delay_s = 0.0f;
  // argv[13]：k̂ 对真值日志路径（可选，便于验证估计器收敛精度）
  if (argc > 13 && argv[13] != nullptr && argv[13][0] != '\0')
  {
    g_klog = std::fopen(argv[13], "w");
    if (g_klog == nullptr)
    {
      std::printf("[guidance-sil] 无法写 klog: %s\n", argv[13]);
    }
    else
    {
      std::fprintf(g_klog, "t,k_est,k_true\n");
    }
  }
  // argv[14]：三轴加速度估计对真值日志路径（可选，评估观测器精度）
  if (argc > 14 && argv[14] != nullptr && argv[14][0] != '\0')
  {
    g_alog = std::fopen(argv[14], "w");
    if (g_alog == nullptr)
    {
      std::printf("[guidance-sil] 无法写 alog: %s\n", argv[14]);
    }
    else
    {
      std::fprintf(g_alog, "t,an_est,an_true,ae_est,ae_true,aup_est,aup_true\n");
    }
  }
  // argv[15]：垂直轴加速度过程噪声 q_a（扫参用，缺省用头文件默认）
  if (argc > 15 && argv[15] != nullptr)
  {
    g_obs_vert_qa = (float)std::atof(argv[15]);
  }
  // argv[16]：窄带振动基频 Hz（>0 用转频+谐波；0=宽带白噪声）
  if (argc > 16 && argv[16] != nullptr)
  {
    g_vib_narrow_hz = (float)std::atof(argv[16]);
  }
  // argv[18]：比力观测预处理截止频率 Hz（<0=用默认 3Hz，0=旁路）
  if (argc > 18 && argv[18] != nullptr)
  {
    g_obs_prefc = (float)std::atof(argv[18]);
  }
  // argv[17]：垂速观测噪声相对位置噪声的比例（默认 0.3；RTK 下可 0.1）
  if (argc > 17 && argv[17] != nullptr && std::atof(argv[17]) > 0.0)
  {
    g_obs_vscale = (float)std::atof(argv[17]);
  }
  std::printf("[guidance-sil] vib=%s%.1fHz accel_lpf=6.4/6.4/16.3Hz(固件等效)\n",
              g_vib_narrow_hz > 0.0f ? "narrow " : "white ",
              (double)g_vib_narrow_hz);
  const bool mode_fwd = (std::strcmp(test_mode, "fwd") == 0);
  const bool mode_stick_roll = (std::strcmp(test_mode, "stick_roll") == 0);
  const bool mode_stick_rate = (std::strcmp(test_mode, "stick_rate") == 0);
  std::printf("[guidance-sil] test_mode=%s pos_step=%.2f\n", test_mode, pos_step_n);
  g_delay_steps = (int)(g_accel_delay_s / 0.005f);
  if (g_delay_steps < 0) g_delay_steps = 0;
  if (g_delay_steps > kDelayBuf - 1) g_delay_steps = kDelayBuf - 1;
  g_obs_delay_steps = (int)(g_obs_delay_s / 0.005f);
  if (g_obs_delay_steps < 0) g_obs_delay_steps = 0;
  if (g_obs_delay_steps > kObsDelayBuf - 1) g_obs_delay_steps = kObsDelayBuf - 1;
  std::printf("[guidance-sil] obs_noise=%.3f m obs_delay=%.3f s\n",
              g_obs_noise_rms, g_obs_delay_s);
  g_plant_mass = P.m * g_plant_mass_scale;
  std::printf("[guidance-sil] mass_scale=%.3f thrust_scale=%.3f (m=%.3f kg)\n",
              g_plant_mass_scale, g_thrust_scale, g_plant_mass);

  int rx = (int)socket(AF_INET, SOCK_DGRAM, 0);
  int tx = (int)socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons((unsigned short)rx_port);
  if (bind(rx, (sockaddr *)&addr, sizeof(addr)) != 0)
  {
    std::printf("bind rx :%d failed\n", rx_port);
    return 1;
  }
  // 接收套接字必须非阻塞：每拍只取当前已有指令，没有指令时立刻返回
#ifdef _WIN32
  u_long nonblock = 1;
  ioctlsocket(rx, FIONBIO, &nonblock);
#else
  fcntl(rx, F_SETFL, fcntl(rx, F_GETFL, 0) | O_NONBLOCK);
#endif
  sockaddr_in dst{};
  dst.sin_family = AF_INET;
  dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  dst.sin_port = htons((unsigned short)tx_port);
  std::printf("[guidance-sil] rx=%d tx=%d\n", rx_port, tx_port);

  Body body;
  // 初始离地 10 m：制导侧轨迹规划器（vtvl_sim PLAN_R_X_MIN=-0.5）不允许初始
  // 高度低于 -0.5 m，而 plant 从 0 高度起跳会在解锁瞬间下沉重到 −10 m 以上，
  // 直接触发规划不可行。这里等价于"已起飞到 3 m 再交接制导"。
  body.pos_d = -10.0f;
  body.mass_now = g_plant_mass; // 质量偏差注入（含电池/载荷变化）
  const float w_hover = P.wMax * 0.5f;
  Motor mf(w_hover), mt(w_hover);

  // 首次解锁门前置条件集中声明（见 sil_flight_state.h）。
  // ★ 2026-12-03 前此处手抄前置条件漏了 g_ekf_converged：mode=GUIDED、sf_up=15.79
  //   全对，唯独 arm=0、电机恒 0，plant 自由落体到 -16 km。
  bfs::sil::declareFlightReady();

  const float dt = 0.005f;
  const int steps = int(sim_seconds / dt);
  bool got_command = false;
  float acc_u = 0.0f, acc_e = 0.0f, acc_n = 0.0f;
  int cmd_count = 0;
  // 模式切换与指令断流统计（末行汇总输出，供验收脚本判定）
  ControlMode s_prev_mode = MANUAL;
  uint32_t g_mode_drops = 0;
  uint32_t g_mode_regains = 0;
  uint32_t g_max_cmd_gap_ms = 0;
  bool any_nan = false;

  // 五模块闭环：指令输入 → 传感注入 → 固件 → 执行器 → 被控对象。
  // 各 hook 捕获上方状态变量，行为与手抄循环逐位一致；固件由运行器统一调用。
  SixDOFWrench wr{};
  bfs::sil::SilModules modules;

  // 模块 1：指令输入（UDP 收制导指令 + RC 通道 + 制导状态）
  modules.command = [&](float t, int k)
  {
    // 推进虚拟时钟：millis() 由 g_sil_time_us 给值，不推进则恒 0，
    // GUIDED 500 ms 指令超时保护永不触发，断流注入无法验证。
    g_sil_time_us = static_cast<uint32_t>(t * 1.0e6f);
    g_sil_t_now = t;   // 供窄带振动相位
    // k̂ 对真值记录：k_true = 推力缩放 / 质量缩放（垂直通道合并后的乘性增益）。
    // 只写文件、不影响控制；未启用 KF 时 g_guided_k_debug 恒 1.0。
    if (g_klog != nullptr && k % 20 == 0)
    {
#ifdef BFS_GUIDED_THRUST_KF
      const float k_est_dbg = bfs::g_guided_thrust_gain;
#else
      const float k_est_dbg = 1.0f;   // 未启用估计器：落 1.0 表示"未估计"
#endif
      std::fprintf(g_klog, "%.4f,%.5f,%.5f\n", t, (double)k_est_dbg,
                   (double)(g_thrust_scale / g_plant_mass_scale));
    }
    float au, ae, an;
    if (try_recv_command(rx, au, ae, an))
    {
      acc_u = au; acc_e = ae; acc_n = an;
      guidance_accel_U_cmd = au;
      guidance_accel_E_cmd = ae;
      guidance_accel_N_cmd = an;
      last_guidance_command_millis = millis();
      new_guidance_command_received = true;
      got_command = true;
      cmd_count++;
    }
    // 起飞段 AUTO_ALTITUDE 稳定 10 m；收到首帧制导指令才切 GUIDED。
    const bool pos_mode = (pos_step_n != 0.0f);
    const uint16_t ch7 = (pos_mode || got_command) ? 1800 : 1300;
    if (mode_stick_roll || mode_stick_rate)
    {
      const uint16_t roll_cmd = (t > 5.0f && t < 10.0f) ? 1600 : 1500;
      set_rc(1500, 1300, t >= 0.5f, roll_cmd, 1500, 1800);
      if (mode_stick_rate) raw_rc_values[8] = 1800; // CH9 → 角速率模式
    }
    else if (mode_fwd)
    {
      const uint16_t pitch_cmd = (t > 3.0f) ? 1600 : 1500;
      set_rc(1500, 1800, t >= 0.5f, 1500, pitch_cmd, 1000);
    }
    else
    {
      set_rc(1500, ch7, t >= 0.5f, 1500, 1500,
             (pos_mode ? 1000 : (got_command ? 1800 : 1000)));
    }
    static bool pos_step_applied = false;
    if (pos_mode && !pos_step_applied && t >= 3.0f)
    {
      targetNorth += pos_step_n;
      pos_step_applied = true;
    }
    static bool alt_cmd_sent = false;
    if (!got_command && !alt_cmd_sent && t >= 1.0f)
    {
      target_altitude = 10.0f;
      alt_cmd_sent = true;
    }
    trajectoryPlanningStarted = got_command;
  };

  // 模块 3：传感注入（航向可用声明 + plant 真值 → 传感器读数）
  modules.sensor = [&](float t, int k)
  {
    // 本入口不链接 navigation_task.cpp，g_pos_hold_degraded 默认 true 会把
    // AUTO_POSITION/GUIDED 降级成 AUTO_ALTITUDE。此处声明航向可用，仅用于算法联调。
    g_pos_hold_degraded = false;
    feed_sensors(body);
  };

  // 模块 4：执行器响应（模式统计 + 舵机/电机解算 → 力/力矩）
  modules.actuator = [&](float t, int k, float dt)
  {
    // ── 三轴加速度观测器精度评估（只读，不参与控制）──────────────────
    // 时序：此处固件已跑完，icm_accel 与导航状态都是本拍值；plant 尚未推进，
    // 故 body.acc_*_true 正是本拍观测所对应的真值，两者对齐。
    // 输入与固件 navigation_task.cpp 完全同源：机体比力投影到 NED + 权威重力。
    if (g_alog != nullptr)
    {
      static bfs::AccelObserver3 s_obs_eval;
      static bool s_obs_qa_set = false;
      if (!s_obs_qa_set)
      {
        if (g_obs_vert_qa > 0.0f) s_obs_eval.set_vertical_qa(g_obs_vert_qa);
        if (g_obs_prefc >= 0.0f) s_obs_eval.set_prefilter_fc(g_obs_prefc);
        s_obs_qa_set = true;
      }
      const float qw_ = body.q.w, qx_ = body.q.x, qy_ = body.q.y, qz_ = body.q.z;
      // body→NED（与 plant deriv、flight_control 同一套约定）
      const float r11 = 1.0f - 2.0f * (qy_ * qy_ + qz_ * qz_);
      const float r12 = 2.0f * (qx_ * qy_ - qw_ * qz_);
      const float r13 = 2.0f * (qx_ * qz_ + qw_ * qy_);
      const float r21 = 2.0f * (qx_ * qy_ + qw_ * qz_);
      const float r22 = 1.0f - 2.0f * (qx_ * qx_ + qz_ * qz_);
      const float r23 = 2.0f * (qy_ * qz_ - qw_ * qx_);
      const float r31 = 2.0f * (qx_ * qz_ - qw_ * qy_);
      const float r32 = 2.0f * (qy_ * qz_ + qw_ * qx_);
      const float r33 = 1.0f - 2.0f * (qx_ * qx_ + qy_ * qy_);
      const float fn = r11 * icm_accel_x + r12 * icm_accel_y + r13 * icm_accel_z;
      const float fe = r21 * icm_accel_x + r22 * icm_accel_y + r23 * icm_accel_z;
      const float fd = r31 * icm_accel_x + r32 * icm_accel_y + r33 * icm_accel_z;
      s_obs_eval.step(dt,
                      INS_GNSS_Packet.location_north, INS_GNSS_Packet.location_east,
                      -estimated_height,
                      INS_GNSS_Packet.velocity_north, INS_GNSS_Packet.velocity_east,
                      -estimated_velocity,
                      fn, fe, fd, P.g, true, true, true);
      if (k % 10 == 0)
      {
        std::fprintf(g_alog, "%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n", t,
                     (double)s_obs_eval.accel_north(), (double)body.acc_n_true,
                     (double)s_obs_eval.accel_east(), (double)body.acc_e_true,
                     (double)s_obs_eval.accel_up(), (double)(-body.acc_d_true));
      }
    }
    if (g_current_flight_mode != s_prev_mode)
    {
      if (s_prev_mode == GUIDED && g_current_flight_mode == MANUAL) g_mode_drops++;
      else if (s_prev_mode == MANUAL && g_current_flight_mode == GUIDED) g_mode_regains++;
      s_prev_mode = g_current_flight_mode;
    }
    g_max_cmd_gap_ms = std::max(g_max_cmd_gap_ms,
                                (uint32_t)(millis() - last_guidance_command_millis));
    const float upper = (ch1_output - (50.0f + SC.zero_roll_pct)) *
                        SC.half_travel_deg /
                        (50.0f * (SC.teeth_gimbal / SC.teeth_servo) * SC.dir_roll) *
                        0.017453292f;
    const float lower = (ch2_output - (50.0f + SC.zero_pitch_pct)) *
                        SC.half_travel_deg /
                        (50.0f * (SC.teeth_gimbal / SC.teeth_servo) * SC.dir_pitch) *
                        0.017453292f;
    // 实机标定口径：油门 → 推力近似线性，plant 推力 kT·ω² 故转速取 √(油门)。
    // 注意：fw_sil_main.cpp（历史定高基线）仍用平方口径，不要改它。
    const float pct1 = ch3_output / 100.0f;
    const float pct2 = ch4_output / 100.0f;
    mf.set(sqrtf(pct1 > 0.0f ? pct1 : 0.0f) * P.wMax);
    mt.set(sqrtf(pct2 > 0.0f ? pct2 : 0.0f) * P.wMax);
    PropulsionState ps{mf.step(dt), mt.step(dt), upper, lower};
    wr = computeWrench(ps, P);
    wr.Fx *= g_thrust_scale;
    wr.My *= g_thrust_scale;
    wr.Mz *= g_thrust_scale;
    g_last_specific_force_up = -wr.Fx / g_plant_mass;
  };

  // 模块 5：被控对象积分
  modules.plant = [&](float t, int k, float dt)
  {
    body.step(wr, dt);
  };

  // 数值失效检测（plant 之后）
  modules.abort_check = [&](float t, int k)
  {
    if (!std::isfinite(body.pos_d) || !std::isfinite(body.vel_d) ||
        !std::isfinite(body.pos_e) || !std::isfinite(body.q.w))
    {
      any_nan = true;
      std::printf("[guidance-sil] NaN at t=%.2f, abort\n", t);
      return true;
    }
    return false;
  };

  // 每拍末尾：状态回传 + 实时节流 + 周期日志
  modules.post = [&](float t, int k)
  {
    send_state(tx, dst, t, body, acc_u, acc_e, acc_n);
    // 实时节流：SIL 纯计算远快于墙钟，不限速会让 500 ms 制导超时以虚拟时间瞬间触发。
#ifdef _WIN32
    Sleep(4);
#else
    usleep(4000);
#endif
    if ((k % 400) == 0)
    {
      float r, p, y;
      body.euler(r, p, y);
      std::printf("t=%5.1f alt=%7.2f vz=%6.2f n=%7.3f e=%7.3f roll=%6.2f pitch=%6.2f "
                  "rate_r=%6.1f mode=%d m1=%5.1f gU=%7.3f cmd=%d "
                  "arm=%d sf_up=%7.3f\n",
                  t, -body.pos_d, -body.vel_d, body.pos_n, body.pos_e,
                  r * 57.29578f, p * 57.29578f, body.omega[0] * 57.29578f,
                  (int)g_current_flight_mode, ch3_output, guidance_accel_U_cmd,
                  cmd_count,
                  (int)g_is_unlocked, gnc_tel.specific_force_up_mps2);
      std::fflush(stdout);
    }
  };

  if (bfs::sil::runSilLoop(dt, steps, modules) != 0) any_nan = true;

  if (g_klog != nullptr)
  {
    std::fclose(g_klog);
    g_klog = nullptr;
  }
  if (g_alog != nullptr)
  {
    std::fclose(g_alog);
    g_alog = nullptr;
  }

#ifdef _WIN32
  closesocket(rx);
  closesocket(tx);
  timeEndPeriod(1);
  WSACleanup();
#else
  close(rx);
  close(tx);
#endif
  std::printf("[guidance-sil] done, commands received: %d (got_command=%d)\n",
              cmd_count, (int)got_command);
  // 机器可读末行汇总：run_guidance_acceptance.sh 用 grep 解析，不依赖中间行格式。
  // all=1 表示全程 arm=1 且无数值失效；alt/e/n 是 plant 真值（向上为正）。
  std::printf("[guidance-summary] all=%d alt=%.3f e=%.3f n=%.3f vz=%.3f "
              "drops=%u regains=%u max_gap_ms=%u cmds=%d\n",
              (int)(!any_nan), -body.pos_d, body.pos_e, body.pos_n,
              -body.vel_d, g_mode_drops, g_mode_regains, g_max_cmd_gap_ms,
              cmd_count);
  return any_nan ? 1 : 0;
}
