/**
 * @file    plant_dll.cpp
 * @brief   HIL plant：把固件 SIL 的 SilBody6Dof 与 computeWrench 编成 C ABI 动态库
 * @module  tools/hil/plant-dll
 *
 * 为什么不用 Python 重写：plant 与 wrench 的符号链有历史坑（见 fw_sil_plant_6dof.h
 * L80-86 的 Mb = {-w.Mz, w.My, -w.Mx} 注释：改成纯几何后纵列 SIL 手动阶跃会发散）。
 * 直接编译同一份头文件，Python 侧只是调用方，不可能与 SIL 分叉。
 *
 * @units   输入摆角 deg、电机 %；输出欧拉角 rad、角速度 rad/s、比力 m/s²、位置 m
 * @note    产物 plant_dll.dll 是二进制，不入库，用 build_plant_dll.py 重编。
 */
#ifndef HIL_PLANT_DLL_EXPORTS
#define HIL_PLANT_DLL_EXPORTS 1
#endif

#include <cmath>
#include <cstring>

#include "TandemVec_Config.h"
#include "TandemVec_Propulsion.h"
#include "../test_host/fw_sil/fw_sil_plant_6dof.h"

#if defined(_WIN32)
#define HIL_EXPORT extern "C" __declspec(dllexport)
#else
#define HIL_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace
{
SilBody6Dof g_body;

// 电机百分比 -> 转速（rad/s）。推力 T = kT·ω²，所以 ω = wMax·sqrt(pct/100)。
float pctToOmega(float pct, float wMax)
{
  if (pct <= 0.0f) return 0.0f;
  if (pct > 100.0f) pct = 100.0f;
  return wMax * sqrtf(pct / 100.0f);
}
}  // namespace

HIL_EXPORT void hil_plant_reset(void)
{
  g_body = SilBody6Dof();
}

HIL_EXPORT void hil_plant_step(float vane_f_deg, float vane_t_deg,
                               float mot_f_pct, float mot_t_pct, float dt)
{
  const TandemVecParams &p = kDefaultTandemVecParams;
  PropulsionState s;
  s.wf = pctToOmega(mot_f_pct, p.wMax);
  s.wt = pctToOmega(mot_t_pct, p.wMax);
  s.delta_f = vane_f_deg * 0.017453292519943295f;  // deg -> rad
  s.delta_t = vane_t_deg * 0.017453292519943295f;
  const SixDOFWrench w = computeWrench(s, p);
  g_body.step(w, dt);
}

// 输出 12 个 float：
//   [0..2]  roll/pitch/yaw (rad)
//   [3..5]  机体系角速度 (rad/s)，HIL 注入 IMU 陀螺要用
//   [6..8]  机体系比力 (m/s²)（静止悬停约 (0,0,-g)）
//   [9..11] NED 位置 (m，D 向下)
HIL_EXPORT void hil_plant_read(float *out12)
{
  float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
  g_body.euler(roll, pitch, yaw);
  out12[0] = roll;
  out12[1] = pitch;
  out12[2] = yaw;

  out12[3] = g_body.omega[0];
  out12[4] = g_body.omega[1];
  out12[5] = g_body.omega[2];

  // 真值 NED 加速度反投影到机体系，得到比力读数
  const Quat4f &q = g_body.q;
  const float w = q.w, x = q.x, y = q.y, z = q.z;
  const float r00 = 1 - 2 * (y * y + z * z), r01 = 2 * (x * y - w * z), r02 = 2 * (x * z + w * y);
  const float r10 = 2 * (x * y + w * z), r11 = 1 - 2 * (x * x + z * z), r12 = 2 * (y * z - w * x);
  const float r20 = 2 * (x * z - w * y), r21 = 2 * (y * z + w * x), r22 = 1 - 2 * (x * x + y * y);
  const float an = g_body.acc_n_true, ae = g_body.acc_e_true, ad = g_body.acc_d_true;
  // 比力 = R^T · (a_NED − g_NED)：重力必须在 NED 里先减掉，再转到机体系。
  // ★ 2026-12-05 修正：原实现把 −g 直接减在机体系 z 分量上
  //   （out12[8] = r02·an + r12·ae + r22·ad − g，out12[6]/[7] 干脆不扣重力）。
  //   悬停时 R=I、a_NED=0，恰好得 (0,0,−g) 所以看着对；倾斜就错：
  //   实测 roll=−33°、a_NED=(−0.41,−5.37,1.67) 时，
  //   原式给 f_b_y=−5.4，物理上机体系 y 方向没有净力应≈0；
  //   修正后 f_b_y = 0.834·(−5.37) + (−0.551)·(−8.12) = −0.006，吻合。
  const float ad_g = ad - kDefaultTandemVecParams.g;   // NED 里先减重力
  out12[6] = r00 * an + r10 * ae + r20 * ad_g;
  out12[7] = r01 * an + r11 * ae + r21 * ad_g;
  out12[8] = r02 * an + r12 * ae + r22 * ad_g;

  out12[9] = g_body.pos_n;
  out12[10] = g_body.pos_e;
  out12[11] = g_body.pos_d;
}

// 参数查询，供上位机与该机型配置对账
HIL_EXPORT void hil_plant_params(float *out8)
{
  const TandemVecParams &p = kDefaultTandemVecParams;
  out8[0] = p.m;
  out8[1] = p.wMax;
  out8[2] = p.kT;
  out8[3] = p.kQ;
  out8[4] = p.a;
  out8[5] = p.b;
  out8[6] = p.Ix;
  out8[7] = p.g;
}
