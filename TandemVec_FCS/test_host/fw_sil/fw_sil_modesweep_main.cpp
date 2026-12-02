/**
 * @file    fw_sil_modesweep_main.cpp
 * @module  固件/宿主 SIL（fw-tests：飞行模式 × 控制指令 × 轨迹扫描入口）
 * @brief   基于五模块公共运行器 sil_runner.h 的快速模式包线扫描：脚本化指令序列驱动
 *          真实 runGNCExecutive()，逐拍把 plant 轨迹写入 CSV，供绘图与验收。
 * @details 与制导入口的区别：无 UDP、无实时节流（纯计算全速跑），指令由内置场景
 *          时间表给出，不依赖外部桥接。覆盖 手动姿态 / 手动角速率 / 定高阶梯 /
 *          定点阶跃 / 定点方形航路。GUIDED 轨迹仍走 fw_sil_guidance_main + bridge。
 *          用法：fw_sil_modesweep <scenario> [duration_s] [trace_csv]
 *          scenario ∈ hover / alt_ladder / manual_att / manual_rate / pos_step / pos_square
 * @theory  闭环即真实固件姿态环/定高环/定点环；plant 用 computeWrench()（T=kT·ω²）。
 * @frame   plant NED（n/e/d），姿态机体 FRD 四元数；CSV 高度取 -pos_d（Up+）。
 * @units   位置 m，速度 m/s，姿态 deg，油门 %，时间 s。
 * @note    传感器直注无噪声、执行器一阶电机滞后 + 理想舵机；是模式包线能否收敛的
 *          最小闭环证据，参数为未标定仿真值，不外推实飞性能。
 * @see     sil_runner.h、fw_sil_guidance_main.cpp、test_host/fw_sil/README.md
 */
#include "state_data.h"
#include "sil_flight_state.h" // 飞行状态前置条件集中声明（禁止手抄）
#include "sil_runner.h"       // 五模块公共运行器
#include "flight_control.h"
#include "TandemVec_Propulsion.h"
#include "TandemVec_Config.h"
#include "Quat4f.h"
#include "QuaternionMath.h"
#include "fw_sil_plant_6dof.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>

static const TandemVecParams &P = kDefaultTandemVecParams;
static const ServoConfig &SC = kDefaultServoConfig;
static float g_plant_mass = 1.0f;
static float g_last_specific_force_up = 0.0f; // 上一拍机体比力（FRD z，向上为负）

struct Motor
{
  float w, target, tau;
  Motor(float w0 = 0.0f, float t = 0.28f) : w(w0), target(w0), tau(t) {}
  void set(float wt) { target = wt; }
  float step(float dt) { w += (target - w) * fminf(dt / tau, 1.0f); return w; }
};

using Body = SilBody6Dof;

// RC 通道语义与固件 getControlMode 对齐：CH5 解锁、CH7 模式、CH9 姿态/角速率。
static void set_rc(uint16_t throttle, uint16_t mode_ch7, bool unlock,
                   uint16_t roll = 1500, uint16_t pitch = 1500,
                   uint16_t yaw = 1500, uint16_t att_mode = 1000)
{
  for (int i = 0; i < 9; ++i) raw_rc_values[i] = 1500;
  raw_rc_values[0] = roll;
  raw_rc_values[1] = pitch;
  raw_rc_values[2] = throttle;
  raw_rc_values[3] = yaw;
  raw_rc_values[4] = unlock ? 1800 : 1000;
  raw_rc_values[5] = 1800; // CH6 推进使能
  raw_rc_values[6] = mode_ch7;
  raw_rc_values[7] = 1000;
  raw_rc_values[8] = att_mode; // CH9 高位 → 角速率模式
}

// 传感器直注（无噪声）：把 plant 真值灌进固件读取的全局量。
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
  estimated_velocity = -b.vel_d;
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
  icm_accel_x = 0.0f;
  icm_accel_y = 0.0f;
  icm_accel_z = g_last_specific_force_up;
}

// 场景指令时间表：按仿真时刻 t 给出 RC 通道与目标量。
// 模式通道：1000=手动、1500=定高、1800=定点（trajectoryPlanningStarted=false）。
static void applyScenario(const std::string &sc, float t)
{
  const bool armed = (t >= 0.5f);
  // 注意：trajectoryPlanningStarted 由固件按 CH7>1750 && 点火 自行置位（flight_control
  // 步骤 1），入口不要手设。定点须用 CH7∈[1650,1750]，否则被判 GUIDED、无指令超时回手动。
  g_pos_hold_degraded = false;       // 声明航向可用，定点/制导不被降级

  if (sc == "hover")
  {
    set_rc(1500, 1500, armed);
    if (armed) target_altitude = 10.0f;
  }
  else if (sc == "alt_ladder")
  {
    set_rc(1500, 1500, armed);
    if (armed)
    {
      // 5 → 10 → 15 → 10 m，每段 8 s
      target_altitude = (t < 8.0f) ? 5.0f : (t < 16.0f) ? 10.0f
                        : (t < 24.0f) ? 15.0f : 10.0f;
    }
  }
  else if (sc == "manual_att")
  {
    // 手动姿态：roll 10–15 s、pitch 20–25 s、yaw 30–35 s 各打 1600
    const uint16_t roll = (t > 10 && t < 15) ? 1600 : 1500;
    const uint16_t pitch = (t > 20 && t < 25) ? 1600 : 1500;
    const uint16_t yaw = (t > 30 && t < 35) ? 1600 : 1500;
    // 油门 1250≈25% 电机≈悬停推力（手动油门直通不控高，置悬停值让姿态演示不飞走）
    set_rc(1250, 1000, armed, roll, pitch, yaw, 1000);
  }
  else if (sc == "manual_rate")
  {
    // 手动角速率（CH9 高位）：roll 10–15 s 打 1600
    const uint16_t roll = (t > 10 && t < 15) ? 1600 : 1500;
    set_rc(1250, 1000, armed, roll, 1500, 1500, 1800);
  }
  else if (sc == "pos_step")
  {
    // 定点：先悬停锁点，t>=6 s 北向阶跃 +5 m
    set_rc(1500, 1700, armed);
    if (armed)
    {
      target_altitude = 10.0f;
      if (t >= 6.0f) { targetNorth = 5.0f; targetEast = 0.0f; }
    }
  }
  else if (sc == "pos_square")
  {
    // 定点方形航路：(0,0)→(5,0)→(5,5)→(0,5)→(0,0)，每边 8 s，t>=4 s 开始
    set_rc(1500, 1700, armed);
    if (armed)
    {
      target_altitude = 10.0f;
      float n = 0.0f, e = 0.0f;
      if (t >= 4.0f && t < 12.0f)       { n = 5.0f; e = 0.0f; }
      else if (t >= 12.0f && t < 20.0f) { n = 5.0f; e = 5.0f; }
      else if (t >= 20.0f && t < 28.0f) { n = 0.0f; e = 5.0f; }
      else if (t >= 28.0f)              { n = 0.0f; e = 0.0f; }
      targetNorth = n;
      targetEast = e;
    }
  }
  else
  {
    // 未知场景回落到悬停，避免静默跑飞
    set_rc(1500, 1500, armed);
    if (armed) target_altitude = 10.0f;
  }
}

int main(int argc, char **argv)
{
  const std::string scenario = (argc > 1) ? argv[1] : "hover";
  const float sim_seconds = (argc > 2) ? (float)std::atof(argv[2]) : 40.0f;
  const char *trace_path = (argc > 3) ? argv[3] : nullptr;

  Body body;
  body.pos_d = -10.0f; // 初始离地 10 m，等价已起飞交接
  g_plant_mass = P.m;
  body.mass_now = g_plant_mass;
  const float w_hover = P.wMax * 0.5f;
  Motor mf(w_hover), mt(w_hover);

  bfs::sil::declareFlightReady();

  FILE *trace = nullptr;
  if (trace_path)
  {
    trace = std::fopen(trace_path, "w");
    if (!trace)
    {
      std::fprintf(stderr, "[modesweep] 无法写轨迹文件: %s\n", trace_path);
      return 1;
    }
    std::fprintf(trace, "t,mode,arm,alt,north,east,vn,ve,vz,roll_deg,pitch_deg,yaw_deg,"
                        "thr_pct,target_alt,target_n,target_e\n");
  }

  const float dt = 0.005f;
  const int steps = int(sim_seconds / dt);
  SixDOFWrench wr{};
  bfs::sil::SilModules modules;

  // 模块 1：指令输入（场景时间表）
  modules.command = [&](float t, int k)
  {
    g_sil_time_us = static_cast<uint32_t>(t * 1.0e6f); // 推进虚拟时钟
    applyScenario(scenario, t);
  };

  // 模块 3：传感注入
  modules.sensor = [&](float t, int k)
  {
    feed_sensors(body);
  };

  // 模块 4：执行器响应（舵机逆解 + 电机一阶滞后，油门 √ 口径与制导入口一致）
  modules.actuator = [&](float t, int k, float dt)
  {
    const float upper = (ch1_output - (50.0f + SC.zero_roll_pct)) *
                        SC.half_travel_deg /
                        (50.0f * (SC.teeth_gimbal / SC.teeth_servo) * SC.dir_roll) *
                        0.017453292f;
    const float lower = (ch2_output - (50.0f + SC.zero_pitch_pct)) *
                        SC.half_travel_deg /
                        (50.0f * (SC.teeth_gimbal / SC.teeth_servo) * SC.dir_pitch) *
                        0.017453292f;
    const float pct1 = ch3_output / 100.0f;
    const float pct2 = ch4_output / 100.0f;
    mf.set(sqrtf(pct1 > 0.0f ? pct1 : 0.0f) * P.wMax);
    mt.set(sqrtf(pct2 > 0.0f ? pct2 : 0.0f) * P.wMax);
    PropulsionState ps{mf.step(dt), mt.step(dt), upper, lower};
    wr = computeWrench(ps, P);
    g_last_specific_force_up = -wr.Fx / g_plant_mass;
  };

  // 模块 5：被控对象积分
  modules.plant = [&](float t, int k, float dt)
  {
    body.step(wr, dt);
  };

  // 数值失效检测
  modules.abort_check = [&](float t, int k)
  {
    if (!std::isfinite(body.pos_d) || !std::isfinite(body.pos_n) ||
        !std::isfinite(body.pos_e) || !std::isfinite(body.q.w))
    {
      std::printf("[modesweep] NaN at t=%.2f, abort\n", t);
      return true;
    }
    return false;
  };

  // 每拍末尾：轨迹落盘（50 Hz 抽稀）+ 周期日志
  modules.post = [&](float t, int k)
  {
    if (trace && (k % 4) == 0)
    {
      float r, p, y;
      body.euler(r, p, y);
      std::fprintf(trace, "%.3f,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
                          "%.4f,%.4f,%.4f,%.2f,%.3f,%.3f,%.3f\n",
                   t, (int)g_current_flight_mode, (int)g_is_unlocked,
                   -body.pos_d, body.pos_n, body.pos_e,
                   body.vel_n, body.vel_e, -body.vel_d,
                   r * 57.29578f, p * 57.29578f, y * 57.29578f,
                   ch3_output, target_altitude, targetNorth, targetEast);
    }
    if ((k % 400) == 0)
    {
      std::printf("t=%5.1f alt=%7.2f n=%6.2f e=%6.2f mode=%d arm=%d thr=%5.1f\n",
                  t, -body.pos_d, body.pos_n, body.pos_e,
                  (int)g_current_flight_mode, (int)g_is_unlocked, ch3_output);
      std::fflush(stdout);
    }
  };

  const int rc = bfs::sil::runSilLoop(dt, steps, modules);
  if (trace) std::fclose(trace);

  float r_end, p_end, y_end;
  body.euler(r_end, p_end, y_end);
  std::printf("[modesweep-summary] scenario=%s all=%d alt=%.3f n=%.3f e=%.3f "
              "roll=%.2f pitch=%.2f mode=%d arm=%d\n",
              scenario.c_str(), (int)(rc == 0), -body.pos_d, body.pos_n, body.pos_e,
              r_end * 57.29578f, p_end * 57.29578f,
              (int)g_current_flight_mode, (int)g_is_unlocked);
  return rc;
}
