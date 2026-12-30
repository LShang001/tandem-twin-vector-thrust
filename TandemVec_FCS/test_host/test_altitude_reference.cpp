/**
 * @file    test_altitude_reference.cpp
 * @module  固件/宿主回归测试（fw-tests：高度参考系换算纯函数）
 * @brief   验证气压/控制/GNSS 重锚三条高度参考换算与非法输入拒绝
 * @details 被测：`include/ins_altitude_reference.h` 的
 *          `InsComputeAbsoluteBaroAltitude()`、`InsRelativeHeightUpFromNedDown()`、
 *          `InsVerticalVelocityUpFromNedDown()`、`InsTakeoffOriginAltitudeFromCurrent()`。
 *          输入：手工构造的起飞点绝对高度与相对气压高度、NED 向下位置/速度；
 *          处理：逐条 require 断言返回值与数值；
 *          输出：任一断言失败即 exit(1) 并打印 FAILED 行。
 *          运行（仓库根目录）：
 *          g++ -std=c++17 -Iinclude test_host/test_altitude_reference.cpp -o bin/ar
 * @theory  高度基准换算：EKF 内部保持 WGS84 绝对高度，DPS310 对外发布相对起飞点高度，
 *          入 EKF 前必须叠加 `origin_alt_m`；控制/遥测高度用“向上为正”，
 *          与 NED 的“向下为正”差一次符号翻转。@ref AGENTS.md（模块化架构：不得把相对值直传 EKF）
 * @frame   NED（向下为正）→ 控制/遥测（向上为正）的显式换算式
 * @units   高度 m，垂直速度 m/s，容差 1e-6（double 双精度有效位内）
 * @note    “基准错位”是历史事故点：把相对高度当绝对高度会让高度环整体偏移一个
 *          起飞点海拔，本文件是该类改动的回归闸门。
 * @test    T1 相对气压高度叠加起飞点；T2 NED 向下位置→向上高度；
 *          T3 NED 向下速度→爬升率；T4 GNSS 重锚保持起飞点相对高度；
 *          T5 NaN/Inf/空指针三类非法输入拒绝；
 *          T6 气压新鲜度门控（正常/边界/陈旧/0样本/未初始化/零时间戳哨兵/毫秒回绕）；
 *          T7 ALT_STA 位图组合（地面气压死+假原点=0、室内气压有效未锚定=1、双有效=3、疑似漂移）
 * @see     TandemVec_FCS/include/ins_altitude_reference.h
 */
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <limits>

#include "ins_altitude_reference.h"

namespace
{
void require(bool condition, const char *message)
{
  if (!condition)
  {
    std::fprintf(stderr, "FAILED: %s\n", message);
    std::exit(1);
  }
}

bool nearlyEqual(double lhs, double rhs, double tolerance = 1.0e-6)
{
  return std::fabs(lhs - rhs) <= tolerance;
}
} // namespace

int main()
{
  double absolute_baro_altitude_m = 0.0;
  require(InsComputeAbsoluteBaroAltitude(123.4, 2.5f,
                                         &absolute_baro_altitude_m),
          "finite barometer observation should be accepted");
  require(nearlyEqual(absolute_baro_altitude_m, 125.9),
          "relative barometer height should be anchored to takeoff altitude");

  require(nearlyEqual(InsRelativeHeightUpFromNedDown(-4.25f), 4.25f),
          "negative NED down should become positive control height");
  require(nearlyEqual(InsVerticalVelocityUpFromNedDown(0.8f), -0.8f),
          "positive NED down velocity should become negative climb rate");

  require(nearlyEqual(InsTakeoffOriginAltitudeFromCurrent(152.0, -12.0),
                      140.0),
          "GNSS reanchor should preserve the existing takeoff-relative height");

  require(!InsComputeAbsoluteBaroAltitude(
              std::numeric_limits<double>::quiet_NaN(), 1.0f,
              &absolute_baro_altitude_m),
          "invalid origin altitude should be rejected");
  require(!InsComputeAbsoluteBaroAltitude(
              123.4, std::numeric_limits<float>::infinity(),
              &absolute_baro_altitude_m),
          "invalid relative barometer height should be rejected");
  require(!InsComputeAbsoluteBaroAltitude(123.4, 1.0f, nullptr),
          "null output pointer should be rejected");

  // T6：气压新鲜度门控——钉死“init 失败但 baro_altitude 初值为 0.0 仍被融合”的假绿缺陷
  require(InsBaroObservationFresh(1000U, 992U, 1U, true),
          "fresh initialized barometer sample should be accepted");
  require(InsBaroObservationFresh(1300U, 1000U, 5U, true),
          "sample exactly at max age boundary should be accepted");
  require(!InsBaroObservationFresh(1301U, 1000U, 5U, true),
          "sample older than max age should be rejected");
  require(!InsBaroObservationFresh(1000U, 995U, 0U, true),
          "zero successful sample count should never be accepted");
  require(!InsBaroObservationFresh(1000U, 995U, 10U, false),
          "failed driver init must block fusion even with finite 0 height");
  require(!InsBaroObservationFresh(50U, 0U, 1U, true),
          "zero last-sample sentinel (never sampled) should be rejected");
  require(InsBaroObservationFresh(50U, 0xFFFFFFCEU, 3U, true),
          "unsigned timestamp subtraction should survive millis rollover");

  // T7：ALT_STA 位图——气压正常与融合原点解耦表达
  require(InsAltitudeStatusByte(false, false, false) == 0x00U,
          "dead barometer without GNSS origin should report 0x00");
  require(InsAltitudeStatusByte(true, false, false) == 0x01U,
          "fresh barometer with fake origin should report bit0 only (0x01)");
  require(InsAltitudeStatusByte(true, true, false) == 0x03U,
          "fresh barometer and anchored fusion height should report 0x03");
  require(InsAltitudeStatusByte(true, true, true) == 0x07U,
          "barometer suspect flag should set bit2 without clearing validity bits");

  // T8：假原点室内气压相对高度换算——气压融合参与、相对高度以基准为零
  float rel_down_m = 99.0f;
  require(InsComputeBaroRelativeDown(50.0, 53.25f, &rel_down_m) &&
              nearlyEqual(rel_down_m, -3.25) &&
              nearlyEqual(InsRelativeHeightUpFromNedDown(rel_down_m), 3.25),
          "3.25 m climb above EKF baro origin should map to relative_down=-3.25 (height up +3.25)");
  require(InsComputeBaroRelativeDown(50.0, 48.5f, &rel_down_m) &&
              nearlyEqual(rel_down_m, 1.5) &&
              nearlyEqual(InsRelativeHeightUpFromNedDown(rel_down_m), -1.5),
          "1.5 m descent below EKF baro origin should map to height up -1.5");
  require(InsComputeBaroRelativeDown(50.0, 50.0f, &rel_down_m) && rel_down_m == 0.0f,
          "current EKF altitude equal to reference should give exact zero relative height");
  rel_down_m = 77.0f;
  require(!InsComputeBaroRelativeDown(
              std::numeric_limits<double>::quiet_NaN(), 50.0f, &rel_down_m) &&
              rel_down_m == 77.0f,
          "NaN reference altitude must be rejected without writing output");
  require(!InsComputeBaroRelativeDown(
              50.0, std::numeric_limits<float>::infinity(), &rel_down_m),
          "Inf current altitude must be rejected");
  require(!InsComputeBaroRelativeDown(50.0, 50.0f, nullptr),
          "null output pointer for relative_down must be rejected");

  // T9：室内假原点地面解锁收敛判据——豁免不可观水平 σ 但绝不放宽垂直/姿态/速度门
  const InsIndoorArmConvInput ok_in{true, true, true, 1.8f, 0.2f, 0.6f, 0.7f, 0.05f};
  require(InsIndoorBaroConvOk(ok_in),
          "nominal indoor baro vertical and attitude convergence should pass");
  require(InsIndoorBaroConvOk(
              InsIndoorArmConvInput{true, true, true, 4.9f, 0.2f, 0.6f, 0.7f, 0.49f}),
          "values strictly below all thresholds should pass");
  require(!InsIndoorBaroConvOk(
              InsIndoorArmConvInput{true, true, false, 1.8f, 0.2f, 0.6f, 0.7f, 0.05f}),
          "stale or missing barometer must block indoor relative arm convergence");
  require(!InsIndoorBaroConvOk(
              InsIndoorArmConvInput{false, true, true, 1.8f, 0.2f, 0.6f, 0.7f, 0.05f}),
          "uninitialized navigation must block indoor relative arm convergence");
  require(!InsIndoorBaroConvOk(
              InsIndoorArmConvInput{true, false, true, 1.8f, 0.2f, 0.6f, 0.7f, 0.05f}),
          "unhealthy covariance must block indoor relative arm convergence");
  require(!InsIndoorBaroConvOk(
              InsIndoorArmConvInput{true, true, true, 5.0f, 0.2f, 0.6f, 0.7f, 0.05f}),
          "vertical position sigma exactly at 5 m must fail (strict <)");
  require(!InsIndoorBaroConvOk(
              InsIndoorArmConvInput{true, true, true, 20.0f, 0.2f, 0.6f, 0.7f, 0.05f}),
          "large vertical position sigma must fail (baro not constraining EKF height)");
  require(!InsIndoorBaroConvOk(
              InsIndoorArmConvInput{true, true, true, 1.8f, 1.0f, 0.6f, 0.7f, 0.05f}),
          "velocity sigma at 1 m/s boundary must fail (strict <)");
  require(!InsIndoorBaroConvOk(
              InsIndoorArmConvInput{true, true, true, 1.8f, 0.2f, 3.0f, 0.7f, 0.05f}),
          "tilt sigma at 3 deg boundary must fail (strict <)");
  require(!InsIndoorBaroConvOk(
              InsIndoorArmConvInput{true, true, true, 1.8f, 0.2f, 0.6f, 3.1f, 0.05f}),
          "body xy sigma above 3 deg must fail");
  require(!InsIndoorBaroConvOk(
              InsIndoorArmConvInput{true, true, true, 1.8f, 0.2f, 0.6f, 0.7f, 0.5f}),
          "ground speed at 0.5 m/s boundary must fail (strict <)");
  require(!InsIndoorBaroConvOk(
              InsIndoorArmConvInput{true, true, true,
                                   std::numeric_limits<float>::quiet_NaN(),
                                   0.2f, 0.6f, 0.7f, 0.05f}),
          "NaN vertical position sigma must fail closed");

  std::puts("[PASS] altitude reference tests");
  return 0;
}
