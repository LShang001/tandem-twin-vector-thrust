/**
 * @file    FlightMission.h
 * @module  固件/定点模式局部任务
 * @brief   遥控授权、整线校验、五次时间律、实测到点驻留、原高返航及失效交还
 * @details 只提供位置参考量。定长数组，无堆分配。接收与控制在同一协作调度线程运行。
 * @frame  NED 的 D 取反得到   北、东、上，局部原点为 CH10 授权时的悬停点
 * @units   m、m/s、ms
 * @ref     PROTOCOL-001 局部任务扩展，CTL-005，MOD-002
 * @test    test_host/test_flight_mission.cpp
 */
#pragma once
#include "MissionLaunch.h"
#include "HeadingRotation.h"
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
  bool guided = false; // 机载机只下调已核验轨迹的时间推进上限
  bool smooth = false;  // 仅新版显式请求才允许飞越，旧包留在停稳模式
};
struct Observation {
  Vec pos, vel;
  uint16_t permission;
  bool pilot, centered, positionMode, navigation, launchValid;
  float heading; // 弧度，与实体定点摇杆读取同一个 AHRS_Packet.Heading
};
enum Phase : uint8_t { Locked, Ready, Running, Dwelling, Paused, Jogging, Complete, Aborted };
enum Reason : uint8_t { None, Pilot, Stick, Mode, Navigation, Envelope, Switch, Timeout,
                        Tracking, Exclusion, Cancelled, Slow, Expired, Scheduler, HomeLost, ReturnBlocked };
enum Command : uint8_t { Query, Start, Beat, Pause, Resume, Stop, Jog, VectorJog, Piece, Commit,
                         ReturnNow, StartWithReturn, CommitWithReturn };
enum Result : uint8_t { Ok, Malformed, Stale, WrongState, InvalidRoute, NotSettled,
                        NoHome, HomeOutside, NoReturnPath };
enum ReturnStage : uint8_t { NoReturn, AtEnd, Braking, Inbound, Arrived, Interrupted };
enum HomeStatus : uint8_t { Unavailable, Available, Outside };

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
inline bool validZones(const Route &r) {
  if (r.zones>4) return false;
  for (unsigned i=0; i<r.zones; ++i) {
    const Circle &z = r.avoid[i];
    if (!(xy2(z.center)<=1600.f && z.radius>=.5f && z.radius<=15.f)) return false;
  }
  return true;
}
// 新版 v3 轨迹模式。仅 0xff 表示飞越，0 仍是“停稳后立即继续”。
constexpr uint16_t kFlyThrough=25500;
inline bool fly(const Point &p) { return p.holdMs==kFlyThrough; }
// @formula 五次 Hermite 的两端速度沿相邻弦的单位角平分线，端点加速度为零。
// @ref PROTOCOL-001 连续段。|v|T ≤ .55L，|vz|T ≤ .55|Δz|，保守时间界保证限幅。
inline uint32_t smoothDuration(Vec d,float speed) {
  const float length=std::sqrt(norm2(d));
  const float t=std::fmax(1.f,std::fmax(5.f*std::fabs(d.u),
      std::fmax(2.5f*length/speed,std::sqrt(9.2f*length/.35f))));
  return uint32_t(std::ceil(1000.f*t));
}
inline Vec hermite(Vec a, Vec b, Vec v, Vec w, float seconds, float t) {
  const float u=1.f-t;
  return a+(b-a)*(t*t*t*(10.f+t*(-15.f+6.f*t)))+
      (v*(t*u*u*u*(1.f+3.f*t))-w*(u*t*t*t*(1.f+3.f*u)))*seconds;
}
inline bool tangent(Vec a,const Point &b,const Point &c,Vec &v) {
  const Vec x=b.offset-a,y=c.offset-b.offset;
  const float l=std::sqrt(norm2(x)),r=std::sqrt(norm2(y));
  if (!(l>=.09999f && r>=.09999f)) return false;
  const float t=smoothDuration(x,b.speed)*.001f,u=smoothDuration(y,c.speed)*.001f;
  const Vec bisect=x*(1.f/l)+y*(1.f/r);
  const float magnitude=std::sqrt(norm2(bisect));
  if (!(magnitude>=.52f)) return false; // 近反向折返必须显式停稳
  v=bisect*(.55f*std::fmin(l/t,r/u)/magnitude);
  const float vertical=.55f*std::fmin(std::fabs(x.u)/t,std::fabs(y.u)/u);
  v.u=x.u*y.u<=0.f?0.f:std::copysign(std::fmin(vertical,std::fabs(v.u)),x.u);
  return norm2(v)>1e-8f;
}
// 五次 Bézier 控制多边形由 A、A+vT/5、A+2vT/5、B−2wT/5、B−wT/5、B 组成。
// 包线为凸集。按端点偏移扩张直线的净距，覆盖整条曲线，不依赖离散采样碰撞检测。
inline bool smoothClear(const Route &r, Vec a,Vec b,Vec v,Vec w,float seconds,float height) {
  const Vec x=v*(.4f*seconds),y=w*(.4f*seconds);
  return inside(a+x,height) && inside(b-y,height) &&
      clear(r,a,b,2.f+std::sqrt(std::fmax(xy2(x),xy2(y))));
}
inline bool valid(const Route &r, float originHeight, uint32_t *nominalMs=nullptr,
                  Vec a={},unsigned first=0) {
  if (!r.count || r.count>128 || first>=r.count || !validZones(r) || !inside(a,originHeight)) return false;
  uint32_t total=0;
  for (unsigned i=first;i<r.count;i++) {
    const Point &p=r.points[i];
    if (!(p.speed>=.2f && p.speed<=1.f) || !inside(p.offset,originHeight) ||
        (fly(p) ? (!r.smooth || i+1>=r.count) : p.holdMs>20000)) return false;
  }
  Vec entry{};
  for (unsigned i=first;i<r.count;++i) {
    const Point &p=r.points[i];
    Vec exit{};
    if (fly(p) && !tangent(a,p,r.points[i+1],exit)) return false;
    const bool curved=fly(p)||norm2(entry)>0.f;
    const uint32_t ms=curved?smoothDuration(p.offset-a,p.speed):duration(p.offset-a,p.speed);
    if (curved ? !smoothClear(r,a,p.offset,entry,exit,ms*.001f,originHeight) : !clear(r,a,p.offset,2.f)) return false;
    total+=ms+(fly(p)?0u:p.holdMs+500u);
    entry=exit; a=p.offset;
  }
  if (nominalMs) *nominalMs=total;
  return total<=600000;
}

// 平面直返优先。直线受阻时，只使用已完成航段的端点逆序回退，每段重新验净空。
// via 保存原航线的一基下标，0 是授权悬停点，255 是地面解锁点上方。
// 最多 127 个已飞中间点 + 授权点 + HOME。只在下令、停稳时计算，不占用每拍循环。
struct ReturnPath {
  uint8_t via[129]{};
  uint8_t count=0, step=0;
  float up=0;
  static constexpr float speed=.75f;
  static Vec offset(const Route &r, Vec origin, unsigned code, float u) {
    // @formula p_HOME = (0,0,h) - p_CH10，返航保持 h，不读取地面站 HOME 航点或地图坐标。
    // @ref PROTOCOL-001 局部任务返航。所有中间点只取水平坐标。
    const Vec xy=code==255 ? Vec{-origin.n,-origin.e,0} : code ? r.points[code-1].offset : Vec{};
    return {xy.n,xy.e,u};
  }
  bool build(const Route &r, Vec origin, Vec start, unsigned passed, uint32_t budgetMs) {
    step=count=0;
    up=start.u;
    const Vec home=offset(r,origin,255,up);
    if (!inside(home,origin.u) || !inside(start,origin.u) || passed>127 || passed>r.count || !validZones(r))
      return false;
    for (;;) {
      const bool direct=clear(r,start,home,2.f);
      const unsigned code=direct ? 255u : passed;
      const Vec next=offset(r,origin,code,up);
      if (!direct && !clear(r,start,next,2.f)) return false;
      if (direct || xy2(next-start)>0.f) {
        const uint32_t cost=duration(next-start,speed)+500u;
        if (cost>budgetMs || count>=sizeof(via)) return false;
        budgetMs-=cost;
        via[count++]=uint8_t(code);
      }
      if (direct) return true;
      if (!passed) {
        // 不能用未飞过的航点试探禁区，授权点到 HOME 也必须畅通。
        if (!clear(r,next,home,2.f)) return false;
      } else --passed;
      start=next;
    }
  }
};

class Executive {
 public:
  Phase phase = Locked;
  Reason reason = Pilot;
  uint32_t ticket = 0, sequence = 0;
  uint8_t index = 0;
  Vec origin{}, measured{}, target{};
  bool relinquish = false;
  float heading=NAN;
  bool guided() const {return route_.guided && !returning() && active() && phase!=Jogging;}
  bool canJogBody() const { return std::isfinite(heading) && std::fabs(heading)<=6.284f; }
  ReturnStage rtl=NoReturn;
  HomeStatus homeStatus() const {
    if (!launchValid_ || phase==Locked) return Unavailable;
    return xy2(origin)<=900.f ? Available : Outside;
  }
  Vec homeOffset() const { return Vec{}-origin; }
  bool returning() const { return rtl==Braking || rtl==Inbound; }
  uint8_t returnStep() const { return path_.step; }
  uint8_t returnCount() const { return path_.count; }
  Vec destination() const { return returning() || rtl==Arrived ? inbound_.offset : target-origin; }
  bool active() const { return phase>=Running && phase<=Jogging; }
  bool granted() const { return phase==Ready || active(); }
  uint8_t count() const { return route_.count; }

  void update(uint32_t now, const Observation &in) {
    relinquish = releasePending_;
    releasePending_ = false;
    const uint32_t dt = now-last_;
    last_ = now;
    measured = in.pos;
    launchValid_=in.launchValid;
    heading=in.navigation ? in.heading : NAN;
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
        rtl=NoReturn;
        path_.step=path_.count=0;
        reason=Switch;
      } else if (high) {
        if (armedEdge_ && lastLow_-lowSince_>=300 && now-lastLow_<=500 && dt<=50) {
          phase=Ready;
          reason=None;
          ticket=now ? now : 1;
          sequence=0;
          index=0;
          route_.count=route_.zones=0;
          route_.smooth=route_.guided=false;
          origin=target=measured;
          rtl=NoReturn;
          path_.step=path_.count=0;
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
    if ((returning() || rtl==AtEnd) && homeStatus()!=Available) return finish(HomeLost);
    if (phase==Paused) return;
    if (rtl==Braking) {
      // 取消旧参考后先刹停，避免从有速度的航段直接反向。静止后按实测起点和高度再算一遍。
      if (now-legStart_>8000u) return finish(Tracking);
      if (speed2_>.16f || xy2(measured-target)>.36f || std::fabs(measured.u-target.u)>.35f) dwell_=now;
      if (now-dwell_<500u) return;
      if (!path_.build(route_,origin,measured-origin,index,900000u-(now-since_)))
        return finish(ReturnBlocked);
      rtl=Inbound;
      target=measured;
      beginLeg(now);
      return;
    }
    if (phase==Jogging) {
      Vec velocity=jog_;
      if (bodyJog_) {
        if (!canJogBody()) return finish(Navigation);
        // @formula 水平速度每拍取当前航向旋转，前推为机头方向，右推为机体右侧。
        // @ref MOD-002 §2、PROTOCOL-001。只转增量，绝不能让旧位置目标跟随机头绕原点旋转。
        bodyToNed(jog_.n,jog_.e,heading,velocity.n,velocity.e);
      }
      const Vec next = target + velocity*(dt*.001f);
      if (!inside(next-origin,origin.u)) return finish(Envelope);
      target=next;
      return;
    }
    const Point &p=leg();
    // @formula dτ/dt=r∈[0,1]，|dr/dt|≤0.25/s。|a|≤0.35r²+1·0.25≤0.6 m/s²。
    // @ref PROTOCOL-001 时间伸缩只影响参考进度。误差 0.8 m 开始减速，2 m 目标进度为零。
    // 失联、停滞、驻留、任务总超时全部使用独立的飞控时钟，不受慢放影响。
    if (progressMs_ < legMs_) {
      const float distance = std::sqrt(norm2(measured-target));
      const float ceiling=guided() ? pace_ : 1.f;
      const float requested = std::fmax(0.f,std::fmin(ceiling,(2.f-distance)/1.2f));
      const float step = .00025f*dt;
      const float next = std::fmax(rate_-step,std::fmin(rate_+step,requested));
      progressMs_ += .5f*(next+rate_)*dt;
      rate_=next;
      if (now-legStart_ > 3u*legMs_+15000u) return finish(Tracking);
      if (progressMs_ < legMs_) {
        const float t=progressMs_/legMs_;
        target=curved_ ? hermite(from_,origin+p.offset,entry_,exit_,legMs_*.001f,t) :
                        from_+(origin+p.offset-from_)*(t*t*t*(10.f+t*(-15.f+6.f*t)));
        return;
      }
      if (rtl!=Inbound && fly(p)) {
        // 交界处不重置时间伸缩率。带入不足一拍的余量，避免反复短暂停顿。
        const float carry=progressMs_-legMs_;
        target=origin+p.offset;
        ++index;
        beginLeg(now,true);
        if (phase!=Running) return;
        progressMs_=carry;
        target=hermite(from_,origin+leg().offset,entry_,exit_,legMs_*.001f,carry/legMs_);
        return;
      }
      endpoint_=now;
    }
    target=origin+p.offset;
    // 到点圈内仍可能切入禁区余量。先在原折返点收敛，实测起点至下一段也要连续可通行。
    // 不提前切段、不减余量、不重置超时。用故障原因区分净空不足与单纯跟踪不良。
    const bool blocked=rtl==Inbound && path_.step+1<path_.count &&
        !clear(route_,measured-origin,ReturnPath::offset(route_,origin,path_.via[path_.step+1],path_.up),2.f);
    if (now-endpoint_ > 15000u+p.holdMs) return finish(blocked ? ReturnBlocked : Tracking);
    // 到点判据使用导航反馈，连续满足至少 0.5 s；偏离就重新计时。
    const Vec error=measured-target;
    if (blocked || xy2(error)>.36f || std::fabs(error.u)>.35f || speed2_>.16f) {
      phase=Running;
    } else if (phase!=Dwelling) {
      phase=Dwelling;
      dwell_=now;
    } else if (now-dwell_>=500u+p.holdMs) {
      if (rtl==Inbound) {
        if (path_.step+1>=path_.count) {
          rtl=Arrived;
          return finish(None);
        }
        ++path_.step;
      } else if (index+1>=route_.count) {
        if (rtl!=AtEnd) return finish(None);
        brake(now);
        return;
      } else ++index;
      beginLeg(now);
    }
  }

  Result command(uint32_t now, Command op, uint32_t key, uint32_t seq, uint32_t stamp,
                 const Route *plan=nullptr, uint8_t direction=0, Vec vector={}, bool body=false) {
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
    } else if (op==ReturnNow) {
      if (returning()) return WrongState;
      if (homeStatus()!=Available) return homeStatus()==Outside ? HomeOutside : NoHome;
      // 就绪和微调下使用本次下发的禁区。执行中只读板内已经锁定的禁区，不能中途删区。
      const bool standalone=phase==Ready || phase==Jogging;
      if (!plan || plan->count || (!standalone && plan->zones) || !validZones(*plan)) return InvalidRoute;
      const Route &fence=standalone ? *plan : route_;
      const uint32_t elapsed=phase==Ready ? 0u : now-since_;
      ReturnPath preview;
      if (elapsed>=900000u || !preview.build(fence,origin,measured-origin,index,900000u-elapsed))
        return NoReturnPath;
      if (standalone) {
        route_.zones=fence.zones;
        for (unsigned i=0;i<fence.zones;++i) route_.avoid[i]=fence.avoid[i];
      }
      if (phase==Ready) since_=now;
      brake(now);
    } else if ((op==Start || op==StartWithReturn) && phase==Ready) {
      uint32_t planned=0;
      if (!plan || !valid(*plan,origin.u,&planned) || !clear(*plan,measured-origin,plan->points[0].offset,2.f))
        return InvalidRoute;
      if (speed2_>.25f || norm2(measured-origin)>1.f) return NotSettled;
      if (plan->smooth && !valid(*plan,origin.u,&planned,measured-origin)) return InvalidRoute;
      if (op==StartWithReturn) {
        if (homeStatus()!=Available) return homeStatus()==Outside ? HomeOutside : NoHome;
        ReturnPath preview;
        const unsigned last=plan->count-1;
        if (!preview.build(*plan,origin,plan->points[last].offset,last,900000u-planned)) return NoReturnPath;
        rtl=AtEnd;
      }
      route_=*plan;
      pace_=1.f;
      target=measured;
      since_=now;
      beginLeg(now);
    } else if (op==Pause && (phase==Running || phase==Dwelling)) {
      phase=Paused;
      target=measured;
    } else if (op==Resume && phase==Paused) {
      if (speed2_>.25f) return NotSettled;
      if (rtl==Braking) brake(now);
      else {
        if (!clear(route_,measured-origin,leg().offset,2.f)) return InvalidRoute;
        if (rtl!=Inbound && route_.smooth && !valid(route_,origin.u,nullptr,measured-origin,index))
          return InvalidRoute;
        target=measured;
        beginLeg(now);
      }
    } else if ((op==Jog || op==VectorJog) && (phase==Ready || phase==Jogging)) {
      // v3 的前两轴是水平前、右。v1/v2 保留北、东，单次微调不允许混用坐标语义。
      if ((phase==Jogging && bodyJog_!=body) || (body && !canJogBody())) return WrongState;
      // 触屏杆量归一化，水平按圆盘限幅。分轴松杆只撤销对应方向的未跟完位移。
      if (op==Jog) {
        if (direction>6) return Malformed;
        const Vec directions[]={{},{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
        vector=directions[direction];
      }
      if (!(xy2(vector)<=1.002f && std::fabs(vector.u)<=1.f)) return Malformed;
      if (phase==Ready) {
        if (!norm2(vector)) return Malformed;
        target=measured; since_=now; phase=Jogging;bodyJog_=body;
      } else {
        const bool dropFirst=jog_.n && !vector.n;
        const bool dropSecond=jog_.e && !vector.e;
        if (body && (dropFirst || dropSecond)) {
          // @formula Δp' = R(ψ) D R(−ψ)(目标−实测)，D 把已释放的机身分量置零。
          // @ref PROTOCOL-001。水平整盘回中时直接锚定，保持仍压住的升降杆。
          if (!vector.n && !vector.e) {
            target.n=measured.n;target.e=measured.e;
          } else {
            float forward,right,n,e;
            nedToBody(target.n-measured.n,target.e-measured.e,heading,forward,right);
            bodyToNed(dropFirst?0.f:forward,dropSecond?0.f:right,heading,n,e);
            target.n=measured.n+n;target.e=measured.e+e;
          }
        } else {
          if (dropFirst) target.n=measured.n;
          if (dropSecond) target.e=measured.e;
        }
        if (jog_.u && !vector.u) target.u=measured.u;
        if (!norm2(vector) && norm2(jog_)) target=measured;
      }
      const float scale=.5f/std::fmax(1.f,std::sqrt(xy2(vector)));
      jog_={scale*vector.n,scale*vector.e,.3f*vector.u};
    } else if (op!=Beat || !active() || phase==Jogging) return WrongState;
    else if (guided()) {
      // 带制导标志必须每拍收到有界速率，不允许普通心跳代替。返航由板端单独接管。
      if (direction<35 || direction>100) return Malformed;
      pace_=direction*.01f;
    } else if (direction && !returning()) return Malformed;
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
  void brake(uint32_t now) {
    rtl=Braking;
    phase=Running;
    target=measured;
    jog_={};
    inbound_={measured-origin,ReturnPath::speed,0};
    legStart_=dwell_=now;
  }
  const Point &leg() const { return rtl==Inbound ? inbound_ : route_.points[index]; }
  void beginLeg(uint32_t now,bool crossing=false) {
    if (rtl==Inbound)
      inbound_={ReturnPath::offset(route_,origin,path_.via[path_.step],path_.up),ReturnPath::speed,0};
    from_=target;
    legStart_=now;
    progressMs_=0.f;
    if (!crossing) rate_=guided()?pace_:1.f;
    entry_=crossing?exit_:Vec{};
    exit_={};
    const bool through=rtl!=Inbound && fly(leg());
    curved_=through||crossing;
    if (through && !tangent(from_-origin,leg(),route_.points[index+1],exit_)) return finish(Tracking);
    legMs_=curved_?smoothDuration(origin+leg().offset-from_,leg().speed):duration(origin+leg().offset-from_,leg().speed);
    if (curved_ && !smoothClear(route_,from_-origin,leg().offset,entry_,exit_,legMs_*.001f,origin.u))
      return finish(Exclusion);
    phase=Running;
  }
  void finish(Reason why) {
    relinquish=active();
    if (returning() || rtl==AtEnd) rtl=Interrupted;
    phase=why==None ? Complete : Aborted;
    reason=why;
    ticket=0;
    armedEdge_=false;
  }
  bool armedEdge_=false, releasePending_=false, launchValid_=false, bodyJog_=false;
  ReturnPath path_{};
  Point inbound_{};
  uint32_t lowSince_=0, lastLow_=0, last_=0, since_=0, received_=0, legStart_=0, legMs_=0, dwell_=0;
  float speed2_=0, progressMs_=0, rate_=1;
  uint32_t endpoint_=0;
  Vec from_{}, jog_{}, entry_{}, exit_{};
  bool curved_=false;
  float pace_=1.f;
  Route route_{};
};
inline Executive &controller() { static Executive instance; return instance; }
} // namespace mission
