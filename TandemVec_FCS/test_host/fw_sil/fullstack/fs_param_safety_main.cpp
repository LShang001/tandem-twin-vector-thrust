/**
 * @file    fs_param_safety_main.cpp
 * @module  固件/全链路数字孪生（fs：参数协议线上安全门禁验证）
 * @brief   链接真实 ano_params.cpp / state_data.cpp / flight_control.cpp 验证解锁态参数写入门禁
 * @details 覆盖 AnoCom 0xE1 写参数、0xE0 CMD 0x10 恢复默认、失控保护空中保持解锁、
 *          只读命令不受影响、E2 参数信息与 GCS 注册表一致。
 * @theory  N/A（协议安全门禁）
 * @ref     src/ano_params.cpp、src/communication.cpp、GCS/server/anocom.py
 * @frame   N/A
 * @units   参数值量纲随字段
 * @test    build_and_run_param_gate.sh（run_all.sh 套件 apg）
 */
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "AnoComProtocol.h"
#include "ano_params.h"
#include "state_data.h"

namespace
{
int g_fail = 0;
void check(bool cond, const char *name)
{
  std::printf(cond ? "[PASS] %s\n" : "[FAIL] %s\n", name);
  if (!cond) ++g_fail;
}

class MockSerial : public Stream
{
public:
  std::vector<uint8_t> tx;
  int available() override { return 0; }
  int read() override { return -1; }
  using Print::write;
  size_t write(uint8_t b) override
  {
    tx.push_back(b);
    return 1;
  }
  size_t write(const uint8_t *buf, size_t len) override
  {
    tx.insert(tx.end(), buf, buf + len);
    return len;
  }
};

}  // namespace

int main()
{
  MockSerial serial;
  AnoComProtocol ano(&serial);
  const uint16_t id = static_cast<uint16_t>(anoParamIdByName("att_roll.kp"));
  check(id == 0, "att_roll.kp 参数 ID 为 0");
  check(anoParamCount() == ANO_PARAMS_COUNT, "注册表条数等于 ANO_PARAMS_COUNT");

  g_is_unlocked = false;
  failsafe_in_flight = false;
  const int16_t lo = anoParamIdByName("coax.motor_min_us");
  const int16_t hi = anoParamIdByName("coax.motor_max_us");
  if (lo<0 || hi<0) return 2;
  float saved[ANO_PARAMS_COUNT]{};
  saved[lo]=1000.f; saved[hi]=2000.f; saved[id]=3.25f;
  check(!anoMigrateCoaxEscRange(saved, ANO_PARAMS_COUNT-1), "条数不匹配不迁移");
  check(anoMigrateCoaxEscRange(saved, ANO_PARAMS_COUNT) && saved[lo]==800.f &&
        saved[hi]==2200.f && saved[id]==3.25f, "只迁移旧 1000/2000 端点");
  check(!anoMigrateCoaxEscRange(saved, ANO_PARAMS_COUNT), "重复加载新端点不变");
  saved[lo]=850.f; saved[hi]=2150.f;
  check(!anoMigrateCoaxEscRange(saved, ANO_PARAMS_COUNT) && saved[lo]==850.f &&
        saved[hi]==2150.f, "非默认合法标定保留");
  saved[lo]=950.f;
  check(anoMigrateCoaxEscRange(saved, ANO_PARAMS_COUNT) && saved[lo]==800.f && saved[hi]==2200.f,
        "历史停机端高于零推力点时成对迁移");
  check(!anoParamWriteFloat(lo,901.f), "停机端不能高于零推力点");
  saved[hi]=NAN;
  check(anoMigrateCoaxEscRange(saved, ANO_PARAMS_COUNT) && saved[lo]==800.f &&
        saved[hi]==2200.f, "损坏端点成对回退");
  check(!anoParamWriteFloat(lo,799.f) && !anoParamWriteFloat(hi,2201.f) &&
        !anoParamWriteFloat(lo,2200.f), "拒绝超出标定范围或反向端点");
  uint8_t invalid[6]; float high=2300.f;
  std::memcpy(invalid,&hi,2); std::memcpy(invalid+2,&high,4);
  anoParamsHandleRx(ano, ANO_FUNC_PARAM_WRITE_READ, invalid, sizeof(invalid));
  check(kFlightCtrlParams.coax.motor_max_us==2200.f && kFlightCtrlParams.coax.motor_min_us==800.f,
        "0xE1 不允许越过电调量程");
  uint8_t w1[6];
  std::memcpy(w1, &id, 2);
  const float target = 3.75f;
  std::memcpy(w1 + 2, &target, 4);
  anoParamsHandleRx(ano, ANO_FUNC_PARAM_WRITE_READ, w1, sizeof(w1));
  float back = 0.0f;
  check(anoParamReadFloat(id, &back) && std::fabs(back - target) < 1e-6f, "上锁时 0xE1 写入生效");

  g_is_unlocked = true;
  const float bad = 99.0f;
  std::memcpy(w1 + 2, &bad, 4);
  anoParamsHandleRx(ano, ANO_FUNC_PARAM_WRITE_READ, w1, sizeof(w1));
  check(anoParamReadFloat(id, &back) && std::fabs(back - target) < 1e-6f, "解锁时 0xE1 写入被拒");

  g_is_unlocked = false;
  failsafe_in_flight = true;
  anoParamsHandleRx(ano, ANO_FUNC_PARAM_WRITE_READ, w1, sizeof(w1));
  check(anoParamReadFloat(id, &back) && std::fabs(back - target) < 1e-6f, "失控保护空中保持解锁时 0xE1 同样被拒");
  failsafe_in_flight = false;

  kFlightCtrlParams.att_roll.kp = 7.5f;
  g_is_unlocked = true;
  uint8_t cmdDefault[3] = {0x10, 0xAA, 0x00};
  anoParamsHandleRx(ano, ANO_FUNC_PARAM_CMD, cmdDefault, sizeof(cmdDefault));
  check(std::fabs(kFlightCtrlParams.att_roll.kp - 7.5f) < 1e-6f, "解锁时 0x10/0xAA 恢复默认被拒");

  g_is_unlocked = false;
  anoParamsHandleRx(ano, ANO_FUNC_PARAM_CMD, cmdDefault, sizeof(cmdDefault));
  check(std::fabs(kFlightCtrlParams.att_roll.kp - kFlightCtrlParamsDefaults.att_roll.kp) < 1e-6f,
        "上锁时 0x10/0xAA 恢复默认正常生效");

  g_is_unlocked = true;
  // 注：SIL 桩 Stream::write(buf,n) 为非虚 override，Stream* 直调不落子类缓冲，
  // 这里验证解锁态只读命令仍被消费、且绝不触发写参数或参数值变更。
  const float beforeRead = kFlightCtrlParams.att_roll.kp;
  uint8_t readVal[3] = {0x02, 0x00, 0x00};
  check(anoParamsHandleRx(ano, ANO_FUNC_PARAM_CMD, readVal, sizeof(readVal)) &&
            std::fabs(kFlightCtrlParams.att_roll.kp - beforeRead) < 1e-6f,
        "解锁时只读 0x02 参数值正常消费且不改变参数");
  uint8_t readInfo[3] = {0x03, 0x00, 0x00};
  check(anoParamsHandleRx(ano, ANO_FUNC_PARAM_CMD, readInfo, sizeof(readInfo)) &&
            std::fabs(kFlightCtrlParams.att_roll.kp - beforeRead) < 1e-6f,
        "解锁时只读 0x03 参数信息正常消费且不改变参数");

  g_is_unlocked = false;
  std::printf("\n%s（失败 %d 项）\n", g_fail == 0 ? "=== 全部通过 ===" : "=== 存在失败 ===", g_fail);
  return g_fail == 0 ? 0 : 1;
}
