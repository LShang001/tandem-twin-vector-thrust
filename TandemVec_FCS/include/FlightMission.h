/**
 * @file    FlightMission.h
 * @module  固件/定点模式局部任务
 * @brief   遥控授权、整线校验、五次时间律、实测到点驻留及失效交还
 * @details 只提供位置参考量。定长数组，无堆分配。接收与控制在同一协作调度线程运行。
 * @frame  NED 的 D 取反得到   北、东、上，局部原点为 CH10 授权时的悬停点
 * @units   m、m/s、ms
 * @ref     PROTOCOL-001 局部任务扩展，CTL-005，MOD-002
 * @test    test_host/test_flight_mission.cpp
 */
#pragma once
#include <cmath>
#include <stdint.h>

namespace mission {
struct Vec { float n, e, u; };
inline Vec operator+(Vec a, Vec b) { return {a.n+b.n, a.e+b.e, a.u+b.u}; }
inline Vec operator-(Vec a, Vec b) { return {a.n-b.n, a.e-b.e, a.u-b.u}; }
inline Vec operator*(Vec a, float k) { return {a.n*k, a.e*k, a.u*k}; }
inline float xy2(Vec a) { return a.n*a.n + a.e*a.e; }
inline float norm2(Vec a) { return xy2(a) + a.u*a.u; }
struct Point { Vec offset; float speed; uint16_t holdMs; };
struct Circle { Vec center; float radius; };
struct Route {
  uint8_t count, zones;
  Point points[128];
  Circle avoid[4];
};
struct Observation {
  Vec pos, vel;
  uint16_t permission;
  bool pilot, centered, positionMode, navigation;
};
enum Phase : uint8_t { Locked, Ready, Running, Dwelling, Paused, Jogging, Complete, Aborted };
enum Reason : uint8_t { None, Pilot, Stick, Mode, Navigation, Envelope, Switch, Timeout,
                        Tracking, Exclusion, Cancelled, Slow, Expired, Scheduler };
enum Command : uint8_t { Query, Start, Beat, Pause, Resume, Stop, Jog, VectorJog, Piece, Commit };
enum Result : uint8_t { Ok, Malformed, Stale, WrongState, InvalidRoute, NotSettled };

// @formula 投影参数 t = clamp((c-a)·(b-a)/|b-a|²,0,1)，整段检查圆柱而非只看端点。
// @ref PROTOCOL-001 局部任务扩展。规划多留 2 m，实时越界门使用内层半米余量。
inline bool clear(const Route &r, Vec a, Vec b, float margin) {
  const Vec d = b-a;
  const float len2 = xy2(d);
  for (unsigned i=0; i<r.zones; ++i) {
    const Vec v = r.avoid[i].center-a;
    const float t = len2 > 0 ? std::fmax(0.f,std::fmin(1.f,(v.n*d.n+v.e*d.e)/len2)) : 0.f;
    const float radius = r.avoid[i].radius+margin;
    if (!(xy2(v-d*t) > radius*radius)) return false;
  }
  return true;
}
inline bool inside(Vec p, float originHeight) {
  return xy2(p) <= 900.f && std::fabs(p.u) <= 5.f &&
         originHeight+p.u >= 2.f && originHeight+p.u <= 30.f;
}
// @formula s=10t³−15t⁴+6t⁵，max s'=1.875，max |s''|=10/√3 < 5.774。
// @ref PROTOCOL-001 局部任务扩展。端点速度与加速度为零，参考速度与加速度按距离限幅。
inline uint32_t duration(Vec delta, float speed) {
  const float length = std::sqrt(norm2(delta));
  const float seconds = std::fmax(1.f, std::fmax(3.75f*std::fabs(delta.u),
      std::fmax(1.875f*length/speed, std::sqrt(5.774f*length/.35f))));
  return static_cast<uint32_t>(std::ceil(seconds*1000.f));
}
inline bool valid(const Route &r, float originHeight) {
  if (!r.count || r.count>128 || r.zones>4) return false;
  for (unsigned i=0; i<r.zones; ++i) {
    const Circle &z = r.avoid[i];
    if (!(xy2(z.center)<=1600.f && z.radius>=.5f && z.radius<=15.f)) return false;
  }
  Vec a{};
  uint32_t total = 0;
  for (unsigned i=0; i<r.count; ++i) {
    const Point &p = r.points[i];
    if (!(p.speed>=.2f && p.speed<=1.f && p.holdMs<=20000) ||
        !inside(p.offset,originHeight) || !clear(r,a,p.offset,2.f)) return false;
    total += duration(p.offset-a,p.speed) + p.holdMs + 500u;
    a = p.offset;
  }
  return total<=600000;
}

class Executive {
 public:
  Phase phase = Locked;
  Reason reason = Pilot;
  uint32_t ticket = 0, sequence = 0;
  uint8_t index = 0;
  Vec origin{}, measured{}, target{};
  bool relinquish = false;
  bool active() const { return phase>=Running && phase<=Jogging; }
  bool granted() const { return phase==Ready || active(); }
  uint8_t count() const { return route_.count; }

  void update(uint32_t now, const Observation &in) {
    relinquish = releasePending_;
    releasePending_ = false;
    const uint32_t dt = now-last_;
    last_ = now;
    measured = in.pos;
    speed2_ = norm2(in.vel);
    const Reason failure = check(in);
    const bool low = in.permission>=950 && in.permission<=1250 &&
                     !(in.permission>=990 && in.permission<=1010);
    const bool high = in.permission>=1750 && in.permission<=2050;
    if (!granted()) {
      // 授权沿必须在健康、杆居中、低速悬停时出现。无信号、上电高位、断链恢复都不能重启。
      if (failure!=None || !(speed2_<=.25f)) {
        armedEdge_ = false;
        if (phase==Locked) reason = failure==None ? Slow : failure;
      } else if (low) {
        if (!armedEdge_ || dt>50 || now-lastLow_>50) lowSince_=now;
        armedEdge_=true;
        phase=Locked;
        reason=Switch;
      } else if (high) {
        if (armedEdge_ && lastLow_-lowSince_>=300 && now-lastLow_<=500 && dt<=50) {
          phase=Ready;
          reason=None;
          ticket=now ? now : 1;
          sequence=0;
          index=0;
          route_.count=route_.zones=0;
          origin=target=measured;
          since_=now;
        } else if (phase==Locked) reason=Switch;
        armedEdge_=false;
      } else if (now-lastLow_>500) armedEdge_=false;
      if (low) lastLow_=now;
      return;
    }
    if (failure!=None) return finish(failure);
    if (!high) return finish(Switch);
    if (dt>50) return finish(Scheduler);
    if (expired(now)) return finish(phase==Ready ? Expired : Timeout);
    if (phase==Ready) {
      if (speed2_>.25f || norm2(measured-origin)>1.f) finish(Slow);
      return;
    }
    if (now-since_>=900000) return finish(Expired);
    if (norm2(measured-target)>6.25f || speed2_>9.f) return finish(Tracking);
    if (!inside(measured-origin,origin.u)) return finish(Envelope);
    if (!clear(route_, measured-origin, measured-origin,.5f)) return finish(Exclusion);
    if (phase==Paused) return;
    if (phase==Jogging) {
      const Vec next = target + jog_*(dt*.001f);
      if (!inside(next-origin,origin.u)) return finish(Envelope);
      target=next;
      return;
    }
    const Point &p=route_.points[index];
    // @formula dτ/dt=r∈[0,1]，|dr/dt|≤0.25/s。|a|≤0.35r²+1·0.25≤0.6 m/s²。
    // @ref PROTOCOL-001 时间伸缩只影响参考进度。误差 0.8 m 开始减速，2 m 目标进度为零。
    // 失联、停滞、驻留、任务总超时全部使用独立的飞控时钟，不受慢放影响。
    if (progressMs_ < legMs_) {
      const float distance = std::sqrt(norm2(measured-target));
      const float requested = std::fmax(0.f,std::fmin(1.f,(2.f-distance)/1.2f));
      const float step = .00025f*dt;
      const float next = std::fmax(rate_-step,std::fmin(rate_+step,requested));
      progressMs_ += .5f*(next+rate_)*dt;
      rate_=next;
      if (now-legStart_ > 3u*legMs_+15000u) return finish(Tracking);
      if (progressMs_ < legMs_) {
        const float t=progressMs_/legMs_;
        target=from_+(origin+p.offset-from_)*(t*t*t*(10.f+t*(-15.f+6.f*t)));
        return;
      }
      endpoint_=now;
    }
    target=origin+p.offset;
    if (now-endpoint_ > 15000u+p.holdMs) return finish(Tracking);
    // 到点判据使用导航反馈，连续满足至少 0.5 s；偏离就重新计时。
    const Vec error=measured-target;
    if (xy2(error)>.36f || std::fabs(error.u)>.35f || speed2_>.16f) {
      phase=Running;
    } else if (phase!=Dwelling) {
      phase=Dwelling;
      dwell_=now;
    } else if (now-dwell_>=500u+p.holdMs) {
      if (index+1>=route_.count) return finish(None);
      ++index;
      beginLeg(now);
    }
  }

  Result command(uint32_t now, Command op, uint32_t key, uint32_t seq, uint32_t stamp,
                 const Route *plan=nullptr, uint8_t direction=0, Vec vector={}) {
    if (op==Query) return Ok; // 查询永不续租
    if (!granted() || key!=ticket || seq<=sequence || now-stamp>400 ||
        now-last_>50 || expired(now)) return Stale;
    if (op==Piece && phase==Ready) {
      // 分片只推进序号，不改变就绪窗口，不产生运动。
      sequence=seq;
      return Ok;
    }
    if (op==Stop) {
      releasePending_=active();
      finish(Cancelled);
    } else if (op==Start && phase==Ready) {
      if (!plan || !valid(*plan,origin.u) || !clear(*plan,measured-origin,plan->points[0].offset,2.f))
        return InvalidRoute;
      if (speed2_>.25f || norm2(measured-origin)>1.f) return NotSettled;
      route_=*plan;
      target=measured;
      since_=now;
      beginLeg(now);
    } else if (op==Pause && (phase==Running || phase==Dwelling)) {
      phase=Paused;
      target=measured;
    } else if (op==Resume && phase==Paused) {
      if (speed2_>.25f) return NotSettled;
      if (!clear(route_,measured-origin,route_.points[index].offset,2.f)) return InvalidRoute;
      target=measured;
      beginLeg(now);
    } else if ((op==Jog || op==VectorJog) && (phase==Ready || phase==Jogging)) {
      // 触屏杆量归一化，水平按圆盘限幅。分轴松杆只撤销对应方向的未跟完位移。
      if (op==Jog) {
        if (direction>6) return Malformed;
        const Vec directions[]={{},{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
        vector=directions[direction];
      }
      if (!(xy2(vector)<=1.002f && std::fabs(vector.u)<=1.f)) return Malformed;
      if (phase==Ready) {
        if (!norm2(vector)) return Malformed;
        target=measured; since_=now; phase=Jogging;
      } else {
        if (jog_.n && !vector.n) target.n=measured.n;
        if (jog_.e && !vector.e) target.e=measured.e;
        if (jog_.u && !vector.u) target.u=measured.u;
        if (!norm2(vector) && norm2(jog_)) target=measured;
      }
      const float scale=.5f/std::fmax(1.f,std::sqrt(xy2(vector)));
      jog_={scale*vector.n,scale*vector.e,.3f*vector.u};
    } else if (op!=Beat || !active() || phase==Jogging) return WrongState;
    sequence=seq;
    received_=now;
    return Ok;
  }

 private:
  static Reason check(const Observation &in) {
    if (!in.pilot) return Pilot;
    if (!in.centered) return Stick;
    if (!in.positionMode) return Mode;
    if (!in.navigation || !std::isfinite(norm2(in.pos)) || !std::isfinite(norm2(in.vel))) return Navigation;
    if (!(in.pos.u>=2.f && in.pos.u<=30.f)) return Envelope;
    return None;
  }
  bool expired(uint32_t now) const {
    return phase==Ready ? now-since_>=20000 : now-received_>=(phase==Jogging ? 350u : 750u);
  }
  void beginLeg(uint32_t now) {
    from_=target;
    legStart_=now;
    progressMs_=0.f;
    rate_=1.f;
    legMs_=duration(origin+route_.points[index].offset-from_,route_.points[index].speed);
    phase=Running;
  }
  void finish(Reason why) {
    relinquish=active();
    phase=why==None ? Complete : Aborted;
    reason=why;
    ticket=0;
    armedEdge_=false;
  }
  bool armedEdge_=false, releasePending_=false;
  uint32_t lowSince_=0, lastLow_=0, last_=0, since_=0, received_=0, legStart_=0, legMs_=0, dwell_=0;
  float speed2_=0, progressMs_=0, rate_=1;
  uint32_t endpoint_=0;
  Vec from_{}, jog_{};
  Route route_{};
};
inline Executive &controller() { static Executive instance; return instance; }
} // namespace mission
