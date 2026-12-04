/**
 * @file    test_onboard_mavlink.cpp
 * @module  固件/宿主回归测试（fw-tests：机载链 MAVLink 帧语义）
 * @brief   验证机载链上行帧判定与下行目标打包，不依赖串口与板级外设
 * @details 被测：`include/OnboardMavProtocol.h` 的三个纯函数
 *            decodeAccelCommand / packAccelTarget / customModeOf
 *          输入：用 lib/MAVLink 官方编码器构造的 SET_POSITION_TARGET_LOCAL_NED
 *          处理：解码后交给同一份判定函数，最后用官方解码器读回下行帧
 *          输出：CHECK 失败计数，main 返回非零即失败
 *          运行：g++ -std=c++17 -Iinclude -Ilib/MAVLink \
 *                test_host/test_onboard_mavlink.cpp -o bin/omav
 * @theory  MAVLink z 轴向下、type_mask 位定义见
 *          @ref lib/MAVLink/mavlink/common/mavlink_msg_set_position_target_local_ned.h
 * @frame   MAVLink 侧 LOCAL_NED（x 北 / y 东 / z 下）；固件侧 U 向上
 * @units   加速度 m/s²，与固件 MAX_SAFE_ACCEL_XY / _Z 同量级
 * @note    T1/T2 是安全项：坐标系必须先于掩码判定，否则 body 系帧会带着
 *          "掩码错"的理由被拒，把真正危险的方向错误藏起来。
 * @test    T1 合法帧接受且 z 取负；T2 坐标系先于掩码判定；T3 四种掩码缺位全部拒；
 *          T4 NaN/Inf 拒；T5 限幅边界严格小于；T6 下行打包制导/非制导；
 *          T7 custom_mode 映射不搞反；T8 官方编码器端到端字段语义一致
 * @see     TandemVec_FCS/include/OnboardMavProtocol.h、
 *          TandemVec_FCS/src/communication.cpp（handleGuidanceCommandsMavlink）
 */
#include <cstdio>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <limits>
#include <vector>

#include "OnboardMavProtocol.h"
#include "MAVLink.h"

static int g_fail = 0;
static int g_checks = 0;

#define CHECK(cond, msg)                                              \
  do {                                                                \
    ++g_checks;                                                       \
    if (!(cond)) {                                                    \
      printf("FAIL: %s (line %d)\n", msg, __LINE__);                  \
      ++g_fail;                                                       \
    }                                                                 \
  } while (0)

using bfs::onboard_mav::AccelCommand;
using bfs::onboard_mav::UplinkVerdict;

static constexpr float kMaxXY = 10.0f;
static constexpr float kMaxU = 10.0f;

// ---- T1/T8：用官方编码器构造上行帧，解码后走判定 ----
static UplinkVerdict verdictOf(uint8_t frame, uint16_t mask,
                               float afx, float afy, float afz,
                               AccelCommand *out)
{
  mavlink_message_t msg;
  mavlink_msg_set_position_target_local_ned_pack(
      255, 1, &msg, 0u, 255, 1, frame, mask,
      0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      afx, afy, afz, 0.0f, 0.0f);

  mavlink_set_position_target_local_ned_t sp;
  mavlink_msg_set_position_target_local_ned_decode(&msg, &sp);
  return bfs::onboard_mav::decodeAccelCommand(
      sp.coordinate_frame, sp.type_mask, sp.afx, sp.afy, sp.afz,
      kMaxXY, kMaxU, out);
}

static void testAcceptAndSignConvention()
{
  AccelCommand cmd;
  // 制导给"向上 3 m/s²"，MAVLink 侧 z 向下，所以 afz = -3
  const UplinkVerdict v = verdictOf(MAV_FRAME_LOCAL_NED, 0x33,
                                    1.0f, -2.0f, -3.0f, &cmd);
  CHECK(v == UplinkVerdict::kAccept, "T1 合法帧应被接受");
  CHECK(std::fabs(cmd.n - 1.0f) < 1e-6f, "T1 北向分量应原样保留");
  CHECK(std::fabs(cmd.e + 2.0f) < 1e-6f, "T1 东向分量应原样保留");
  CHECK(std::fabs(cmd.u - 3.0f) < 1e-6f, "T1 天向应为 -afz（向上为正）");
}

static void testFrameCheckedBeforeMask()
{
  AccelCommand cmd;
  // body 系 + 错误掩码：必须先报坐标系错，不能报掩码错
  const UplinkVerdict v = verdictOf(MAV_FRAME_BODY_NED, 0x00,
                                    0.0f, 0.0f, 0.0f, &cmd);
  CHECK(v == UplinkVerdict::kRejectFrame,
        "T2 坐标系错必须先于掩码判定，否则方向错误会被掩码错掩盖");

  const UplinkVerdict v9 = verdictOf(MAV_FRAME_BODY_OFFSET_NED, 0x33,
                                     0.0f, 0.0f, 0.0f, &cmd);
  CHECK(v9 == UplinkVerdict::kRejectFrame, "T2 BODY_OFFSET_NED 也必须拒");

  const UplinkVerdict v7 = verdictOf(MAV_FRAME_LOCAL_OFFSET_NED, 0x33,
                                     0.0f, 0.0f, 0.0f, &cmd);
  CHECK(v7 == UplinkVerdict::kRejectFrame, "T2 LOCAL_OFFSET_NED 也必须拒");
}

static void testMaskBits()
{
  AccelCommand cmd;
  const uint16_t bits[4] = {1u << 0, 1u << 1, 1u << 4, 1u << 5};
  for (int i = 0; i < 4; ++i)
  {
    // 去掉任意一位都要拒
    const UplinkVerdict v = verdictOf(MAV_FRAME_LOCAL_NED,
                                      static_cast<uint16_t>(0x33 & ~bits[i]),
                                      0.0f, 0.0f, 0.0f, &cmd);
    CHECK(v == UplinkVerdict::kRejectMask, "T3 掩码缺任一位都应拒收");
  }
  // 带位置目标（典型误用：想让它飞过去）
  const UplinkVerdict vpos = verdictOf(MAV_FRAME_LOCAL_NED, 0x0C, 0.0f, 0.0f, 0.0f, &cmd);
  CHECK(vpos == UplinkVerdict::kRejectMask, "T3 只给位置不给加速度必须拒");

  // ---- T3b：必须真的"只给加速度"（2026-12-05 补）----
  // 旧实现只做子集判定，多余位一律放行，于是 0xFFF（位置/速度/加速度/推力/yaw
  // 全忽略）这种标准写法也能通过，固件把 afx/afy/afz 当有效指令采纳——对端本意
  // 是"这帧没有加速度指令"（通常填 0），等于下发了一条零加速度指令。
  {
    // ① 全忽略帧必须拒
    CHECK(verdictOf(MAV_FRAME_LOCAL_NED, 0xFFF, 1.0f, 0.0f, 0.0f, &cmd) ==
              UplinkVerdict::kRejectMask,
          "T3b 0xFFF（含加速度忽略位）必须拒收");

    // ② 逐位验证三个加速度忽略位，且被拒时不得写出 cmd
    const uint16_t accel_ignores[3] = {1u << 6, 1u << 7, 1u << 8};
    for (int i = 0; i < 3; ++i)
    {
      AccelCommand untouched;
      untouched.n = 7.0f;
      untouched.e = 8.0f;
      untouched.u = 9.0f;
      const uint16_t mask = static_cast<uint16_t>(0x33 | accel_ignores[i]);
      CHECK(verdictOf(MAV_FRAME_LOCAL_NED, mask, 1.0f, 2.0f, 3.0f, &untouched) ==
                UplinkVerdict::kRejectMask,
            "T3b 置任一加速度忽略位必须拒收");
      CHECK(untouched.n == 7.0f && untouched.e == 8.0f && untouched.u == 9.0f,
            "T3b 拒收时不得写出指令");
    }

    // ③ FORCE_SET（推力语义）必须拒：本机只接受加速度
    CHECK(verdictOf(MAV_FRAME_LOCAL_NED, static_cast<uint16_t>(0x33 | (1u << 9)),
                    1.0f, 0.0f, 0.0f, &cmd) == UplinkVerdict::kRejectMask,
          "T3b FORCE_SET（推力）必须拒收");

    // ④ 标准全忽略位 0x3F（位置+速度全忽略）必须仍通过——不能把正常用法拒掉
    CHECK(verdictOf(MAV_FRAME_LOCAL_NED, 0x3F, 1.0f, 2.0f, -3.0f, &cmd) ==
              UplinkVerdict::kAccept,
          "T3b 0x3F（位置速度全忽略）必须通过");
    CHECK(cmd.n == 1.0f && cmd.e == 2.0f && cmd.u == 3.0f,
          "T3b 0x3F 的解码结果正确（z 取负转 up）");

    // ⑤ 兼容口径：老对端只发 0x33 仍须通过
    CHECK(verdictOf(MAV_FRAME_LOCAL_NED, 0x33, 0.0f, 0.0f, 0.0f, &cmd) ==
              UplinkVerdict::kAccept,
          "T3b 0x33（历史兼容口径）必须仍通过");
  }
}

static void testValueGuards()
{
  AccelCommand cmd;
  const float nan_v = std::numeric_limits<float>::quiet_NaN();
  const float inf_v = std::numeric_limits<float>::infinity();

  CHECK(verdictOf(MAV_FRAME_LOCAL_NED, 0x33, nan_v, 0.0f, 0.0f, &cmd) ==
            UplinkVerdict::kRejectValue, "T4 北向 NaN 应拒");
  CHECK(verdictOf(MAV_FRAME_LOCAL_NED, 0x33, 0.0f, inf_v, 0.0f, &cmd) ==
            UplinkVerdict::kRejectValue, "T4 东向 Inf 应拒");
  CHECK(verdictOf(MAV_FRAME_LOCAL_NED, 0x33, 0.0f, 0.0f, -inf_v, &cmd) ==
            UplinkVerdict::kRejectValue, "T4 天向 Inf 应拒");

  // 限幅是严格小于：9.99 收，10.0 拒
  CHECK(verdictOf(MAV_FRAME_LOCAL_NED, 0x33, 9.99f, 0.0f, 0.0f, &cmd) ==
            UplinkVerdict::kAccept, "T5 9.99 应接受");
  CHECK(verdictOf(MAV_FRAME_LOCAL_NED, 0x33, 10.0f, 0.0f, 0.0f, &cmd) ==
            UplinkVerdict::kRejectValue, "T5 恰好等于限幅应拒（严格小于）");
  CHECK(verdictOf(MAV_FRAME_LOCAL_NED, 0x33, -10.0f, 0.0f, 0.0f, &cmd) ==
            UplinkVerdict::kRejectValue, "T5 负向超限同样拒");
  // 天向单独一个阈值：afz = -10 对应 u = +10，正好在边界
  CHECK(verdictOf(MAV_FRAME_LOCAL_NED, 0x33, 0.0f, 0.0f, -10.0f, &cmd) ==
            UplinkVerdict::kRejectValue, "T5 天向等于限幅也应拒");
}

static void testPackTarget()
{
  float afx = 9.0f, afy = 9.0f, afz = 9.0f;

  // 制导中：z 取负
  bfs::onboard_mav::packAccelTarget(true, 1.0f, 2.0f, 3.0f, &afx, &afy, &afz);
  CHECK(std::fabs(afx - 1.0f) < 1e-6f, "T6 制导时 x 原样");
  CHECK(std::fabs(afy - 2.0f) < 1e-6f, "T6 制导时 y 原样");
  CHECK(std::fabs(afz + 3.0f) < 1e-6f, "T6 制导时 z 取负");

  // 非制导：全 0，不能回传作废指令
  bfs::onboard_mav::packAccelTarget(false, 1.0f, 2.0f, 3.0f, &afx, &afy, &afz);
  CHECK(afx == 0.0f && afy == 0.0f && afz == 0.0f,
        "T6 非制导模式必须回 0，不能回传上一次残留指令");
}

static void testCustomMode()
{
  // 注意固件枚举顺序：0 MANUAL / 1 AUTO_POSITION / 2 AUTO_ALTITUDE / 3 GUIDED
  CHECK(bfs::onboard_mav::customModeOf(0) == 0u, "T7 手动应是 STABILIZE(0)");
  CHECK(bfs::onboard_mav::customModeOf(1) == 5u, "T7 定点应是 LOITER(5)");
  CHECK(bfs::onboard_mav::customModeOf(2) == 2u, "T7 定高应是 ALT_HOLD(2)");
  CHECK(bfs::onboard_mav::customModeOf(3) == 4u, "T7 制导应是 GUIDED(4)");
  CHECK(bfs::onboard_mav::customModeOf(200) == 0u, "T7 未知模式回退 STABILIZE");
}

// ---- T8：下行打包后用官方解码器读回，确认字段真的落在 MAVLink 约定的位置 ----
static void testDownlinkRoundTrip()
{
  float afx, afy, afz;
  bfs::onboard_mav::packAccelTarget(true, 0.5f, -1.5f, 2.5f, &afx, &afy, &afz);

  mavlink_message_t msg;
  mavlink_msg_position_target_local_ned_pack(
      1, MAV_COMP_ID_AUTOPILOT1, &msg, 12345u,
      MAV_FRAME_LOCAL_NED, bfs::onboard_mav::kTargetTypeMask,
      0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      afx, afy, afz, 0.0f, 0.0f);

  mavlink_position_target_local_ned_t back;
  mavlink_msg_position_target_local_ned_decode(&msg, &back);

  CHECK(back.coordinate_frame == MAV_FRAME_LOCAL_NED, "T8 回传坐标系应为 LOCAL_NED");
  CHECK(back.type_mask == 0x33, "T8 回传掩码应为 0x33");
  CHECK(std::fabs(back.afx - 0.5f) < 1e-6f, "T8 afx 落在 x 分量");
  CHECK(std::fabs(back.afy + 1.5f) < 1e-6f, "T8 afy 落在 y 分量");
  CHECK(std::fabs(back.afz + 2.5f) < 1e-6f, "T8 afz 落在 z 分量且已取负");
  CHECK(back.time_boot_ms == 12345u, "T8 时间戳原样");

  // 帧长锁死：本仓库 lib/MAVLink 定义的载荷是 51 字节。
  // ★ 手算字段是 53（time 4 + 位置 12 + 速度 12 + 加速度 12 + yaw 8 +
  //   type_mask 2 + target_sys/comp 1+1 + frame 1），但库把 v2 扩展字段
  //   按规则截断后 LEN=51。以库头文件为准，别按字段手算。
  CHECK(MAVLINK_MSG_ID_POSITION_TARGET_LOCAL_NED_LEN == 51,
        "T8 载荷长度应为 51 字节（库定义变了要重新核字段顺序）");
}

// ---- T9-T12：帧流连续性 ----
// 真实串口不是一帧一帧整齐到达的：会粘包、会插噪声、会被截断、会 CRC 错。
// 这里复刻固件 handleGuidanceCommandsMavlink 的逐字节解析循环（同样的
// mavlink_parse_char + 同样的判定），验证异常输入之后解析器能自己恢复。
class StreamParser
{
public:
  explicit StreamParser(uint8_t chan) : chan_(chan) { std::memset(&st_, 0, sizeof(st_)); }

  /** @brief 喂一段字节，返回解出并通过判定的指令条数 */
  int feed(const std::vector<uint8_t> &data, float *last_u = nullptr)
  {
    int accepted = 0;
    for (size_t i = 0; i < data.size(); ++i)
    {
      if (mavlink_parse_char(static_cast<mavlink_channel_t>(chan_), data[i], &msg_, &st_) !=
          MAVLINK_FRAMING_OK)
      {
        continue;
      }
      if (msg_.msgid != MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED)
      {
        continue;
      }
      mavlink_set_position_target_local_ned_t sp;
      mavlink_msg_set_position_target_local_ned_decode(&msg_, &sp);
      AccelCommand cmd;
      if (bfs::onboard_mav::decodeAccelCommand(sp.coordinate_frame, sp.type_mask,
                                               sp.afx, sp.afy, sp.afz,
                                               kMaxXY, kMaxU, &cmd) ==
          UplinkVerdict::kAccept)
      {
        ++accepted;
        if (last_u != nullptr)
        {
          *last_u = cmd.u;
        }
      }
    }
    return accepted;
  }

private:
  uint8_t chan_;
  mavlink_message_t msg_{};
  mavlink_status_t st_{};
};

/** @brief 构造一条合法加速度帧（afz 向下为正），追加到字节流 */
static void appendFrame(std::vector<uint8_t> &out, float afz)
{
  mavlink_message_t m;
  mavlink_msg_set_position_target_local_ned_pack(
      255, 1, &m, 0u, 255, 1, MAV_FRAME_LOCAL_NED, 0x33,
      0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      0.0f, 0.0f, afz, 0.0f, 0.0f);
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  const uint16_t len = mavlink_msg_to_send_buffer(buf, &m);
  out.insert(out.end(), buf, buf + len);
}

static void testStreamContinuity()
{
  // T9：200 帧连续（真实工况 50 Hz × 4 s），一条都不能丢
  {
    StreamParser p(MAVLINK_COMM_0);
    std::vector<uint8_t> s;
    for (int i = 0; i < 200; ++i)
    {
      appendFrame(s, -1.0f);
    }
    float u = 0.0f;
    CHECK(p.feed(s, &u) == 200, "T9 连续 200 帧应全部解出（粘包不能丢帧）");
    CHECK(std::fabs(u - 1.0f) < 1e-6f, "T9 最后一帧天向应为 1.0");
  }

  // T10：帧间插噪声字节，解析器应能跳过并继续
  {
    StreamParser p(MAVLINK_COMM_1);
    std::vector<uint8_t> s;
    const uint8_t noise[3] = {0x00, 0xAA, 0x55};
    for (int i = 0; i < 50; ++i)
    {
      appendFrame(s, -2.0f);
      s.insert(s.end(), noise, noise + 3);
    }
    CHECK(p.feed(s) == 50, "T10 帧间插噪声后仍应解出全部 50 帧");
  }

  // T11：先来半帧（模拟上一包被截断），再连发两帧。
  // ★ 实测行为：解析器会先把后一帧的前若干字节当成上一帧的尾巴吃掉，
  //   因此紧接的那一帧解不出、再下一帧恢复——最坏丢一帧（50 Hz 下 20 ms）。
  //   500 ms 超时窗口内有 25 帧，丢一帧不影响控制，但不能永久失锁。
  {
    StreamParser p(MAVLINK_COMM_2);
    std::vector<uint8_t> first;
    appendFrame(first, -1.0f);
    std::vector<uint8_t> s(first.begin(), first.begin() + 20); // 只给前 20 字节
    appendFrame(s, -3.0f);   // 大概率被当成上一帧的尾巴吃掉
    appendFrame(s, -5.0f);   // 这一帧应能重新同步
    float u = 0.0f;
    const int n = p.feed(s, &u);
    CHECK(n == 1, "T11 半包后最坏丢一帧，再下一帧必须恢复（不能永久失锁）");
    CHECK(std::fabs(u - 5.0f) < 1e-6f, "T11 恢复后解出的应是后面那帧的值");
  }

  // T12：CRC 损坏的帧必须被丢，且不影响后一帧（用真实机载通道 COMM_3）
  {
    StreamParser p(MAVLINK_COMM_3);
    std::vector<uint8_t> bad;
    appendFrame(bad, -1.0f);
    bad.back() ^= 0xFF;            // 破坏 CRC
    std::vector<uint8_t> s = bad;
    appendFrame(s, -4.0f);
    float u = 0.0f;
    CHECK(p.feed(s, &u) == 1, "T12 坏 CRC 帧应丢弃，好帧仍应解出");
    CHECK(std::fabs(u - 4.0f) < 1e-6f, "T12 解出的应是好帧的值");
  }
}

// ---- --dump：输出真实帧的十六进制，供 tools/verify_onboard_mavlink.py
//      用 pymavlink（标准库）交叉解析，证明对端看到的就是我们要表达的东西 ----
static void dumpFrame(const char *name, const mavlink_message_t &msg)
{
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  printf("%s ", name);
  for (uint16_t i = 0; i < len; ++i)
  {
    printf("%02x", buf[i]);
  }
  printf("\n");
}

static int runDump()
{
  // 1) HEARTBEAT：制导模式、已解锁
  {
    const uint8_t base = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED |
                         MAV_MODE_FLAG_STABILIZE_ENABLED |
                         MAV_MODE_FLAG_SAFETY_ARMED |
                         MAV_MODE_FLAG_GUIDED_ENABLED;
    mavlink_message_t m;
    mavlink_msg_heartbeat_pack(1, MAV_COMP_ID_AUTOPILOT1, &m,
                               MAV_TYPE_ROCKET, MAV_AUTOPILOT_ARDUPILOTMEGA,
                               base, bfs::onboard_mav::customModeOf(3),
                               MAV_STATE_ACTIVE);
    dumpFrame("HEARTBEAT", m);
  }

  // 2) POSITION_TARGET：制导中，北 0.5 / 东 -1.5 / 上 2.5 m/s²
  {
    float afx, afy, afz;
    bfs::onboard_mav::packAccelTarget(true, 0.5f, -1.5f, 2.5f, &afx, &afy, &afz);
    mavlink_message_t m;
    mavlink_msg_position_target_local_ned_pack(
        1, MAV_COMP_ID_AUTOPILOT1, &m, 12345u,
        MAV_FRAME_LOCAL_NED, bfs::onboard_mav::kTargetTypeMask,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
        afx, afy, afz, 0.0f, 0.0f);
    dumpFrame("POSITION_TARGET", m);
  }

  // 3) COMMAND_ACK：SET_MODE 被拒
  {
    mavlink_message_t m;
    mavlink_msg_command_ack_pack(1, MAV_COMP_ID_AUTOPILOT1, &m,
                                 176u, MAV_RESULT_DENIED, 0, 0, 0, 0);
    dumpFrame("COMMAND_ACK", m);
  }
  return 0;
}

int main(int argc, char **argv)
{
  if (argc > 1 && std::strcmp(argv[1], "--dump") == 0)
  {
    return runDump();
  }

  testAcceptAndSignConvention();
  testFrameCheckedBeforeMask();
  testMaskBits();
  testValueGuards();
  testPackTarget();
  testCustomMode();
  testDownlinkRoundTrip();
  testStreamContinuity();

  printf("[onboard-mav] %d checks, %d failed\n", g_checks, g_fail);
  return g_fail == 0 ? 0 : 1;
}