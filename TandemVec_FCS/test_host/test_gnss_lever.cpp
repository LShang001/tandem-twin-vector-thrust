/**
 * @file test_gnss_lever.cpp
 * @module 测试/导航/天线杆臂
 * @brief 用独立双精度旋转与 WGS-84 局部曲率真值，验证 EKF 的天线到 IMU 归算。
 * @details 默认跑确定性用例，--sweep 另跑噪声、延迟与失锁矩阵。所有输入均为合成数据。
 * @formula p_A^n = p_I^n + R(t)r，v_A^n = v_I^n + d(Rr)/dt，速度真值用中心差分独立求导。
 * @frame FRD 机体系、NED 导航系 @units m、m/s、s、rad、rad/s
 * @ref REF-120 §9.6、MOD-002 §0、S05-机载制导协议 §4
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>
#include "ekf_15_state.h"
#include "S05Protocol.h"

using V = Eigen::Vector3d;
using F = Eigen::Vector3f;
using M = Eigen::Matrix3d;
using Filter = bfs::Ekf15State;
static const V arm(.01,0.,-.33);
static const V axis[] = {V::UnitX(),V::UnitY(),V::UnitZ(),V(2.,-1.,3.).normalized()};
static unsigned checks=0, failures=0;
static bool wide_prior=false;
static void check(bool ok,const char *why) {
  ++checks;
  if (!ok && ++failures<=15) std::fprintf(stderr,"[FAIL] %s\n",why);
}

// @formula N=a/(1-e²sin²φ)^0.5，M=a(1-e²)/(1-e²sin²φ)^1.5。@ref REF-120 §2，WGS-84。
// 小于数十米的局部真值独立于被测库的 ECEF 变换。高度向上，第三个 NED 分量向下。
struct Site {
  V lla;
  double rn,re,g;
  V earth;
  explicit Site(double lat=.49):lla(lat,1.97,51.) {
    const double s=std::sin(lat),u=1.-.0066943799901413165*s*s;
    const double N=6378137./std::sqrt(u);
    rn=N*(1.-.0066943799901413165)/u+lla.z();re=(N+lla.z())*std::cos(lat);
    g=9.7803253359*(1.+.00193185265241*s*s)/std::sqrt(u)-3.086e-6*lla.z();
    earth=7.292115e-5*V(std::cos(lat),0.,-s);
  }
  V position(const V &p) const { return lla+V(p.x()/rn,p.y()/re,-p.z()); }
  V displacement(const V &p) const { return (p-lla).cwiseProduct(V(rn,re,-1.)); }
};

struct Rotation {
  int k;
  double speed;
  bool oscillate;
  M matrix(double t) const {
    const double x=oscillate ? .4*speed*std::sin(2.5*t) : speed*t;
    return Eigen::AngleAxisd(x,axis[k]).toRotationMatrix();
  }
  V velocity(double t) const {
    const double step=1.e-5;
    return ((matrix(t+step)-matrix(t-step))*arm)/(2.*step);
  }
  V omega(double t) const { return axis[k]*(oscillate ? speed*std::cos(2.5*t) : speed); }
};

static void init(Filter &ekf,const Site &s,const V &bias,const V &lever,const V &v=V::Zero()) {
  ekf.gnss_lever_arm_body_m(lever.cast<float>());
  if (!wide_prior) {
    // 与 navigation_task.cpp 共轴内置导航的初始化取值相同，噪声由每次注入显式设置。
    ekf.gyro_std_radps(.0015f); ekf.gyro_markov_bias_std_radps(.00524f); ekf.gyro_tau_s(180.f);
    ekf.accel_std_mps2(.25f); ekf.init_pos_err_std_m(2.f); ekf.init_vel_err_std_mps(.08f);
    ekf.init_att_err_std_rad(.08f); ekf.init_heading_err_std_rad(.2f);
    ekf.init_accel_bias_std_mps2(.196f); ekf.init_gyro_bias_std_radps(.00698f);
  }
  ekf.gnss_pos_ne_std_m(.032f);ekf.gnss_pos_d_std_m(.056f);
  ekf.gnss_vel_ne_std_mps(.03f);ekf.gnss_vel_d_std_mps(.04f);
  ekf.Initialize(F(0,0,-float(s.g)),(bias+s.earth).cast<float>(),F(30,0,40),v.cast<float>(),s.position(arm),0.f,true);
}

// 用独立双精度中心差分核对 H 的姿态与陀螺零偏列，包含带延迟的匀速外推。
static void jacobians() {
  Filter e;
  const Site s;
  init(e,s,V::Zero(),arm);
  for (int k=0;k<12;++k) {
    const M r=Eigen::AngleAxisd(k*.35,axis[k%4]).toRotationMatrix();
    const V gyro(.1*k-1.,.3,-.5);
    e.set_quaternion_for_test(Eigen::Quaternionf(r.cast<float>()));
    const auto offset=bfs::gnssLeverOffset(r.cast<float>(),gyro.cast<float>(),F::Zero(),arm.cast<float>());
    for (bool stationary:{false,true}) {
      const auto H=e.lever_jacobian_for_test(&offset,.12f,stationary).cast<double>().eval();
      for (int j:{6,7,8,12,13,14}) {
        auto predicted=[&](double dx) {
          const V step=V::Unit(j%3)*dx;
          M rot=r;
          V rate=gyro;
          if (j<9) rot=r*Eigen::AngleAxisd(dx,V::Unit(j-6)).toRotationMatrix();
          else rate-=step;
          Eigen::Matrix<double,6,1> pred;
          pred.head<3>()=rot*arm;
          pred.tail<3>()=rot*rate.cross(arm);
          if (stationary) pred.tail<3>().setZero();
#if BFS_NAVIGATION_GNSS_MEAS_EXTRAPOLATE
          pred.head<3>()+=.12*pred.tail<3>();
#endif
          return pred;
        };
        const auto numeric=((predicted(1.e-5)-predicted(-1.e-5))/2.e-5).eval();
        check((H.col(j)-numeric).norm()<3.e-6,"杆臂观测矩阵中心差分");
      }
    }
    check(e.lever_jacobian_for_test(nullptr,0,false).rightCols<9>().isZero(),"恢复零杆臂观测矩阵");
  }
}

static void regression() {
  const Site s;
  const V bias(.1,-.07,.012);
  check(arm.cast<float>()==F(s05::kLeverX,s05::kLeverY,s05::kLeverZ),"共轴安装几何");
  Filter a;
  init(a,s,bias,arm);
  check(s.displacement(a.lla_rad_m()).norm()<2.e-6,"真定位初始化只扣一次");
  a.Initialize(F(0,0,-float(s.g)),s.earth.cast<float>(),F(30,0,40),F::Zero(),s.lla);
  check(a.lla_rad_m()==s.lla,"伪原点不能移动");
  a.gnss_lever_arm_body_m(F(NAN,0,0));
  a.gnss_lever_arm_body_m(F(0,INFINITY,0));
  a.gnss_lever_arm_body_m(F(0,0,6));
  check(a.gnss_lever_arm_body_m()==arm.cast<float>(),"非法杆臂不能污染配置");
  F velocity=F::Zero();V point=s.position(arm),copy=point;
  check(!a.AntennaToImu(velocity,point,.12f) && point==copy,"无历史拒绝外推");
  const F invalid(NAN,0,0);
  check(!a.MeasurementUpdateDetailed(invalid,point,.005f,0.f).input_valid,"无效速度拒绝");
  check(!a.AntennaToImu(velocity,point,NAN) && !a.AntennaToImu(velocity,point,-.01f),"非法延迟拒绝");
  for (double lat : {-1.2,0.,.49,1.2}) for (int k=0;k<4;++k) for (double w : {0.,-4.,2.,4.}) {
    const Site site(lat);
    const Rotation spin{k,w,false};
    for (bool two : {false,true}) {
      Filter e;
      init(e,site,bias,arm);
      const float dt=.005f;
      for (int i=0;i<120;++i) {
        const double t=(i+.5)*dt;
        const M b=spin.matrix(t).transpose();
        const F gyro=(spin.omega(t)+b*site.earth+bias).cast<float>();
        const F accel=(b*V(0,0,-site.g)).cast<float>();
        if (two) e.TimeUpdateTwoSample(gyro*dt*.5f,gyro*dt*.5f,accel*dt*.5f,accel*dt*.5f,dt);
        else e.TimeUpdate(accel,gyro,dt);
      }
      for (float age : {0.f,.025f,.12f,.20f,.30f}) {
        const double t=120.*dt-age;
        V p=site.position(spin.matrix(t)*arm);F v=spin.velocity(t).cast<float>();
        const bool ok=e.AntennaToImu(v,p,age);
        check(ok && site.displacement(p).norm()<3.e-5 && v.norm()<1.e-4,"双精度真值下延迟和零偏修正");
      }
      V p=site.position(arm);F v=F::Zero();
      check(!e.AntennaToImu(v,p,.46f),"过期观测不借当前姿态");
      const double at=120.*dt-.12;
      const auto result=e.MeasurementUpdateDetailed(spin.velocity(at).cast<float>(),
           site.position(spin.matrix(at)*arm),dt,.12f,true);
      check(result.fused && result.innovation_norm<.001f && e.covariance_is_healthy(),"旋转量测融合且新息小于门限");
    }
  }
  // 启动原点在测量位置 50 m 外，连续一致的远端绝对位置才可重锚。
  init(a,s,bias,arm);
  for (int i=0;i<660;++i) a.TimeUpdate(F(0,0,-float(s.g)),(s.earth+bias).cast<float>(),.005f);
  check(a.time_since_gnss_update_s()>3.f,"失锁时钟在实板外推构型必须增长");
  const V jump(80.,-40.,1.);
  int resets=0;
  for (int k=0;k<3;++k) {
    const auto r=a.MeasurementUpdateDetailed(F::Zero(),s.position(jump+arm),.005f,.12f,true);
    resets+=r.reacquired;
    if (k<2) check(!r.fused,"单个野值不得触发重锚");
  }
  check(resets==1 && (s.displacement(a.lla_rad_m())-jump).norm()<.003,"失锁重锚必须对准 IMU");
  check(a.covariance_is_healthy(),"重锚后协方差健康");
}

struct Measure {
  double p=0,v=0;int n=0;
  void record(const V &pos,const V &vel) {p+=pos.squaredNorm();v+=vel.squaredNorm();++n;}
  double pos() const { return n?std::sqrt(p/n):NAN; }
  double vel() const { return n?std::sqrt(v/n):NAN; }
};

/// 比较组有相同导航初始误差、IMU、GNSS、延迟与失锁。只有杆臂几何不同。
static void scenario(int id, FILE *trace) {
  const int seed=id/8;
  const Site s((seed%3-1)*.62+.25);
  const Rotation motion{id%4,1.5+(seed/4)%4*.55,true};
  const bool noisy=(id/4)%2;
  const V bias(.025,-.015,.006),velocity(.7,-.3,.05);
  Filter fixed, original;
  init(fixed,s,bias,arm,velocity);init(original,s,bias,V::Zero(),velocity);
  const double nominal[]={.025,.06,.12,.20};
  const double delay=nominal[seed%4];
  std::mt19937 rand(1729+seed*13+motion.k);
  std::normal_distribution<double> normal(0,1);
  auto noise=[&](double stddev)->V {return V(normal(rand),normal(rand),normal(rand))*stddev;};
  Measure raw,corrected,baseEst,estimate;
  double now=0.,next=.5;int nGood=0,nRejected=0,misses=0,recovery=0;
  for (int i=0;i<2400;++i) {
    const double dt=.005+(noisy?.0004*std::sin(i*.76):0.);
    const double t=now+dt*.5;
    const M b=motion.matrix(t).transpose();
    V gyro=motion.omega(t)+b*s.earth+bias;
    V accel=b*V(0,0,-s.g);
    if (noisy) {
      gyro+=noise(.003);
      accel+=noise(.045)+V(.11,-.07,.14)*std::sin(2.*3.141592653589793*87*t);
    }
    const F om=gyro.cast<float>(),specific=accel.cast<float>();
    for (auto *e:{&original,&fixed}) {
      if (seed%2) e->TimeUpdate(specific,om,float(dt));
      else e->TimeUpdateTwoSample(om*float(.5*dt),om*float(.5*dt),specific*float(.5*dt),specific*float(.5*dt),float(dt));
    }
    now+=dt;
    if (now<next) continue;
    next+=seed<16?.1:.125;
    if (now>=4. && now<6.5) {++misses;continue;}
    const double actualAge=delay+(noisy?.003*std::sin(t*11.):0.);
    const double sample=now-actualAge;
    const V truth=velocity*sample;
    V antenna=truth+motion.matrix(sample)*arm;
    V speed=velocity+motion.velocity(sample);
    if (noisy) {
      antenna+=noise(.015).cwiseProduct(V(1.,1.,2.));speed+=noise(.016);
    }
    const V pos=s.position(antenna);
    V p=pos;F v=speed.cast<float>();
    const bool ok=fixed.AntennaToImu(v,p,float(delay));
    check(ok,"历史缓存应覆盖该延迟");
    const auto result=fixed.MeasurementUpdateDetailed(speed.cast<float>(),pos,float(dt),float(delay),true);
    original.MeasurementUpdateDetailed(speed.cast<float>(),pos,float(dt),float(delay),true);
    if (result.fused) {++nGood;if(now>6.5) ++recovery;} else ++nRejected;
    check(fixed.covariance_is_healthy() && fixed.lla_rad_m().allFinite() && fixed.ned_vel_mps().allFinite(),"状态及协方差有限");
    raw.record(antenna-truth,speed-velocity);
    corrected.record(s.displacement(p)-truth,v.cast<double>()-velocity);
    const V posEst=s.displacement(fixed.lla_rad_m()),posBase=s.displacement(original.lla_rad_m());
    const V velEst=fixed.ned_vel_mps().cast<double>(),velBase=original.ned_vel_mps().cast<double>();
    estimate.record(posEst-now*velocity,velEst-velocity);
    baseEst.record(posBase-now*velocity,velBase-velocity);
    if (trace) std::fprintf(trace,"%d,%.6f,%.6f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%d\n",id,now,actualAge,
        (antenna-truth).norm(),(s.displacement(p)-truth).norm(),(speed-velocity).norm(),(v.cast<double>()-velocity).norm(),
        (posBase-velocity*now).norm(),(posEst-velocity*now).norm(),int(result.fused));
  }
  check(misses>=19 && nGood>=66 && recovery>35 && nRejected<=4,"失锁前后成功融合数量");
  check(corrected.pos()<(noisy?.085:.018) && corrected.vel()<(noisy?.085:.028),"独立真值三维位置和速度误差");
  check(estimate.pos()<(noisy?.17:.06) && estimate.vel()<(noisy?.14:.055),"EKF 位置速度误差有界");
  std::printf("CASE,%d,%d,%d,%d,%.3f,%d,%d,%d,%d,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f\n",
      id,seed,motion.k,int(noisy),delay,nGood,nRejected,misses,recovery,raw.pos(),corrected.pos(),raw.vel(),corrected.vel(),
      baseEst.pos(),estimate.pos(),baseEst.vel(),estimate.vel());
}

int main(int argc,char **argv) {
  regression();
  jacobians();
  if (argc==3 && (!std::strcmp(argv[1],"--sweep") || !std::strcmp(argv[1],"--stress"))) {
    wide_prior=!std::strcmp(argv[1],"--stress");
    auto *f=std::fopen(argv[2],"wx");
    if (!f) return 2;
    std::fprintf(f,"case,time_s,age_s,raw_pos_m,corrected_pos_m,raw_vel_ms,corrected_vel_ms,base_ekf_pos_m,ekf_pos_m,fused\n");
    for (int i=0;i<256;++i) scenario(i,f);
    if (std::fclose(f)) return 3;
  } else if (argc!=1) return 4;
  std::printf("[%s] GNSS lever checks=%u failures=%u, replay=%d, bytes=%zu\n",
              failures?"FAIL":"PASS",checks,failures,!BFS_NAVIGATION_EMBEDDED_DISABLE_GNSS_DELAY_REPLAY,sizeof(Filter));
  return failures?1:0;
}
