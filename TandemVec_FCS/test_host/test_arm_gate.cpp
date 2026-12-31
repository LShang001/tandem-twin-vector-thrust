/**
 * @file    test_arm_gate.cpp
 * @module  宿主测试/控制（解锁门判据）
 * @brief   解锁门（ArmGatePlan.h）回归：地面必查、空中放行
 * @details 覆盖三类必须成立的行为：
 *          ① 地面「锁定→解锁」必须要求检查导航就绪（防止 EKF 已坏还放行起飞）；
 *          ② 空中「锁定→解锁」必须放行（空中误上锁后要能立刻解锁恢复控制）；
 *          ③ 已解锁/无解锁沿不检查（不干扰正常飞行）。
 *          反证：把 armGateRequiresNavReady 改成恒 false，T1 系列会红；
 *          改成恒 true，T2 系列（空中）会红。
 * @note    只要判据被"顺手统一"成每次都查或都不查，本测试必红。
 */
#include <cmath>
#include <initializer_list>
#include <cstdio>
#include <limits>

#include "ArmGatePlan.h"

namespace arming = bfs::arming;

static int g_fail = 0;
static int g_checks = 0;

static void check(bool ok, const char *what)
{
  ++g_checks;
  if (!ok)
  {
    ++g_fail;
    std::printf("  [FAIL] %s\n", what);
  }
  else
  {
    std::printf("  [PASS] %s\n", what);
  }
}

int main()
{
  std::printf("== 解锁门回归（ArmGatePlan.h）==\n");
  std::printf("阈值：高度 %.2f m，垂速 %.2f m/s\n", (double)arming::kInAirHeightM,
              (double)arming::kInAirSpeedMps);

  // ---- T1 地面：锁定→解锁 必须要求检查 ----
  std::printf("T1 地面解锁必须查导航就绪\n");
  check(arming::armGateRequiresNavReady(false, true, 0.0f, 0.0f, true),
        "T1 地面静止（高度 0、垂速 0）要求检查");
  check(arming::armGateRequiresNavReady(false, true, 0.2f, -0.1f, true),
        "T1 地面微小高度/垂速仍要求检查");
  check(arming::armGateRequiresNavReady(false, true, -0.15f, 0.0f, true),
        "T1 高度略负（下沉几厘米）仍要求检查");

  // ---- T2 空中：锁定→解锁 必须放行（本文件存在的理由）----
  std::printf("T2 空中解锁必须放行\n");
  check(!arming::armGateRequiresNavReady(false, true, 5.0f, 0.0f, true),
        "T2 高度 5 m 悬停：放行（height 判据）");
  check(!arming::armGateRequiresNavReady(false, true, 0.0f, 2.0f, true),
        "T2 垂速 2 m/s 上升：放行（速度判据，覆盖低空穿越）");
  check(!arming::armGateRequiresNavReady(false, true, 0.0f, -3.0f, true),
        "T2 垂速 −3 m/s 下降：放行（速度取绝对值）");
  check(!arming::armGateRequiresNavReady(false, true, 120.0f, -0.2f, true),
        "T2 高空缓慢下降：放行");
  // 关键回归：飞行中 g_ekf_converged 恒 false（speed>=0.5），若此处要求检查
  // 就等于空中永久锁死。这条断言把"空中必须放行"钉住。
  check(!arming::armGateRequiresNavReady(false, true, 1.0f, 0.6f, true),
        "T2 低空但垂速超阈值：放行（不得因 g_ekf_converged=false 被拦）");

  // ---- T3 已解锁或仍在锁定：不检查 ----
  std::printf("T3 无解锁沿不检查\n");
  check(!arming::armGateRequiresNavReady(true, true, 0.0f, 0.0f, true),
        "T3 已解锁：不检查（不干扰飞行中状态）");
  check(!arming::armGateRequiresNavReady(false, false, 0.0f, 0.0f, true),
        "T3 请求仍为锁定：不检查");

  // ---- T4 边界与异常输入 ----
  std::printf("T4 边界与非有限输入\n");
  check(arming::isAirborneAtArmRequest(arming::kInAirHeightM, 0.0f) == false,
        "T4 高度恰等于阈值判地面（严格大于）");
  check(arming::isAirborneAtArmRequest(arming::kInAirHeightM + 0.01f, 0.0f),
        "T4 高度刚超阈值判空中");
  check(arming::isAirborneAtArmRequest(0.0f, arming::kInAirSpeedMps) == false,
        "T4 垂速恰等于阈值判地面（严格大于）");
  check(arming::isAirborneAtArmRequest(0.0f, -(arming::kInAirSpeedMps + 0.01f)),
        "T4 垂速刚超阈值判空中（取绝对值）");

  const float nan_v = std::numeric_limits<float>::quiet_NaN();
  const float inf_v = std::numeric_limits<float>::infinity();
  check(arming::isAirborneAtArmRequest(nan_v, 0.0f),
        "T4 高度 NaN 判在空中（解算异常时优先保证能解锁）");
  check(arming::isAirborneAtArmRequest(0.0f, nan_v),
        "T4 垂速 NaN 判在空中");
  check(arming::isAirborneAtArmRequest(inf_v, 0.0f),
        "T4 高度 Inf 判在空中");
  check(!arming::armGateRequiresNavReady(false, true, nan_v, 0.0f, true),
        "T4 非有限输入 → 不检查（放行解锁，绝不锁死）");

  // ---- T5 判据自证：阈值方向不能反 ----
  // 若有人把 > 改成 <，下面两条会同时红。
  std::printf("T5 阈值方向自证\n");
  check(!arming::isAirborneAtArmRequest(0.1f, 0.1f),
        "T5 地面小量（0.1/0.1）判地面");
  check(arming::isAirborneAtArmRequest(10.0f, 10.0f),
        "T5 大量（10/10）判空中");

  arming::RecoveryHistory history;
  for (float h : {0.0f, .767344f, -1.0f, 110.13f, nan_v}) {
    check(arming::armGateRequiresNavReady(false, true, h, .04f, history.admitted),
          "T5 首次解锁不能由漂移或非有限高度免检");
  }
  history.observe(true, false, 1.f, 1);
  history.observe(false, false, 1.f, 2);
  check(!arming::armGateRequiresNavReady(false,true,1.f,1.f,history.admitted), "T5 空中短暂误锁可立即恢复");
  history.observe(false,true,0.f,3);
  history.observe(false,false,1.f,2900);
  history.observe(false,true,0.f,0xffffff00U);
  history.observe(false,true,0.f,2743);
  check(history.admitted, "T5 静止中断需重新计时，跨时钟回绕");
  history.observe(false,true,0.f,2744);
  check(arming::armGateRequiresNavReady(false,true,.76f,0.f,history.admitted), "T5 静置上锁后漂移不能免检");

  // ---- T6 地面解锁导航就绪合成：通用收敛与室内气压相对收敛二选一，且必须已初始化 ----
  std::printf("T6 地面解锁导航就绪合成\n");
  check(arming::navReadyForGroundArm(true, false, true),
        "T6 通用 g_ekf_converged=true 放行（原 GNSS/真原点路径不变）");
  check(arming::navReadyForGroundArm(false, true, true),
        "T6 假原点水平 σ 不可观但室内气压相对收敛就绪：放行");
  check(!arming::navReadyForGroundArm(false, false, true),
        "T6 两条收敛判据都不满足：拒绝地面解锁");
  check(!arming::navReadyForGroundArm(true, true, false),
        "T6 导航未初始化即使两个收敛标志异常为 true 也拒绝");

  std::printf("\n解锁门回归：%s（%d 项检查，失败 %d 项）\n",
              g_fail == 0 ? "全部通过" : "存在失败", g_checks, g_fail);
  return g_fail == 0 ? 0 : 1;
}
