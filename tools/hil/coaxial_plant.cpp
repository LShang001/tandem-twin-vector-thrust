/**
 * @file    coaxial_plant.cpp
 * @module  HIL/共轴六自由度台架
 * @brief   以实板四路虚拟执行器指令推进 SIL 的共轴动力学，给出 IMU、磁矢量及位置速度真值
 * @details 调用同一份 RK4 导数、旋翼惯量、执行器滞后和限速实现。与实物标定分开。
 * @frame   MOD-002 存档机体 FRD 到 NED，向下为正
 * @units   输入通道百分比、秒，输出 rad/s、m/s²、µT、m、m/s、rad
 * @ref     MOD-002、VER-014
 * @see     TandemVec_FCS/test_host/fw_sil/coaxial_dynamics_model.h
 */
#include "coaxial_dynamics_model.h"
#include "mag_reference.h"
#include "TandemVec_Config.h"
#ifdef _WIN32
#define COAX_API extern "C" __declspec(dllexport)
#else
#define COAX_API extern "C"
#endif
namespace {
using namespace bfs::coax;
State vehicle;
Params params;
bool pilotPad=false;
Vec3 toBody(const Quat &q, Vec3 v) {
  return bodyToNed({q.w,-q.x,-q.y,-q.z},v);
}
}

COAX_API void coax_reset(float heading_rad) {
  vehicle=State{};
  pilotPad=false;
  // @formula q_nb=[cos(ψ/2),0,0,sin(ψ/2)]，初始姿态仅用于模型，不直接写飞控。
  // @ref MOD-002 §0
  vehicle.q.w=std::cos(.5f*heading_rad);
  vehicle.q.z=std::sin(.5f*heading_rad);
  params=makeParams(14.f,kDefaultTandemVecParams.wMax);
  // @formula Somigliana 正常重力 + 一阶高度修正，站点高度为 50 m。@ref REF-120
  const double sn=std::sin(bfs::kDefaultMagReference.site_lat_deg*0.017453292519943295);
  params.gravity_mps2=float(9.7803253359*(1.+.00193185265241*sn*sn)/
                        std::sqrt(1.-.00669437999014*sn*sn)-.000003086*50.);
  // 使用与共轴 SIL 相同的单边地面投影，避免在接触点重复计入支撑力。
  params.enable_ground=false;
}

// 飞手模式附加地面静止约束和实际执行器观测。旧返航台架的 18 浮点输出 ABI 不变。
COAX_API void coax_pilot_pad() { pilotPad=true; }
COAX_API void coax_actuators(float *out) {
  // @formula n[%]=100ω/ωmax，δ[°]=δ[rad]·180/π。@ref MOD-002、VER-014
  out[0]=vehicle.wf*100.f/params.w_max_radps;
  out[1]=vehicle.wt*100.f/params.w_max_radps;
  out[2]=vehicle.servo_f*57.2957795f;
  out[3]=vehicle.servo_t*57.2957795f;
}

COAX_API int coax_step(const float *control, float dt, float *out) {
  if (!control || !out || !(dt>0 && dt<=.01f)) return 0;
  for (unsigned i=0;i<4;++i) if (!(control[i]>=0 && control[i]<=100)) return 0;
  // @formula 旋翼转速 = 指令百分比 × 最大转速；舵角映射与共轴 SIL 入口相同。
  // @ref MOD-002。仅适用共轴台架，通用遥测仍记录原始通道。
  const float rad=.01745329252f;
  const auto angle=[&](float pct){return std::round((pct-50.f)*15.f/16.6667f/.03f)*.03f*rad;};
  const Command cmd{control[2]*params.w_max_radps*.01f,control[3]*params.w_max_radps*.01f,
                    angle(control[0]),-angle(control[1])};
  const int n=int(std::ceil(dt/.0005f));
  for (int k=0;k<n;++k) {
    const bool supported=pilotPad && vehicle.pos_ned.z==0 && vehicle.vel_ned.z==0;
    const auto initial=vehicle;
    step(params,vehicle,cmd,dt/n,1);
    if (vehicle.pos_ned.z>=0) {
      vehicle.pos_ned.z=0;vehicle.vel_ned.z=std::fmin(0.f,vehicle.vel_ned.z);
      // 刚性停机坪，不模拟起落架弹跳。接触且尚未离地时仍积分旋翼和舵机，约束刚体滑移。
      if (supported && vehicle.vel_ned.z==0) {
        vehicle.pos_ned=initial.pos_ned;
        vehicle.vel_ned=Vec3{};
        vehicle.omega=Vec3{};
        vehicle.q=initial.q;
      }
    }
  }
  const Deriv d=derivative(params,vehicle,cmd);
  if (!d.valid) return 0;
  const auto &v=vehicle;
  // @formula f_b = R_nb^T (a_n - g_n)，在地面静止时来自地面支撑的垂向加速度为零。
  // @ref MOD-002，REF-120。磁场同样由机体系旋转的逆变换产生。
  const float az=v.pos_ned.z>=0 ? std::fmin(d.veldot[2],0.f) : d.veldot[2];
  const bool onPad=pilotPad && v.pos_ned.z==0 && v.vel_ned.z==0 && az==0;
  const Vec3 acc=toBody(v.q,{onPad ? 0.f : d.veldot[0],onPad ? 0.f : d.veldot[1],az-params.gravity_mps2});
  const auto &field=bfs::kDefaultMagReference.field_ut;
  const Vec3 mag=toBody(v.q,{field[0],field[1],field[2]});
  const float values[]={v.omega.x,v.omega.y,v.omega.z,acc.x,acc.y,acc.z,mag.x,mag.y,mag.z,
      v.pos_ned.x,v.pos_ned.y,v.pos_ned.z,v.vel_ned.x,v.vel_ned.y,v.vel_ned.z,
      std::atan2(2.f*(v.q.w*v.q.x+v.q.y*v.q.z),1.f-2.f*(v.q.x*v.q.x+v.q.y*v.q.y)),
      std::asin(clampf(2.f*(v.q.w*v.q.y-v.q.x*v.q.z),-1.f,1.f)),
      std::atan2(2.f*(v.q.w*v.q.z+v.q.x*v.q.y),1.f-2.f*(v.q.y*v.q.y+v.q.z*v.q.z))};
  for (unsigned i=0;i<18;++i) {
    if (!std::isfinite(values[i])) return 0;
    out[i]=values[i];
  }
  return 1;
}
