/**
 * @file    hil_link_test.cpp
 * @brief   hil_link.h 纯逻辑的宿主单测（超时判定 / CRC / 帧解析边界）
 * @module  tools/hil/hil-link-test
 * @details 检查超时和时钟回绕、GNSS 样本单次消费、CRC 标准值及下行帧长度。
 *          用 UART 替身验证输入帧解析。
 * @frame   FRD（IMU）、WGS84 LLA / NED（GNSS）。
 * @units   ms、µs、rad、m、m/s、m/s²。
 *
 * 编译运行由 check_hil_link.py 驱动，或手动：
 *   g++ -O2 -std=c++14 -I ../../TandemVec_FCS/src hil_link_test.cpp -o hil_link_test.exe
 */

#include <cstdio>
#include <cstdint>
#include <cstring>

// 可注入字节的 Uart 桩：poll 从这里读，测试用它喂坏帧/好帧
struct Uart
{
  const uint8_t *data = nullptr;
  int len = 0;
  int pos = 0;
  int available() { return len - pos; }
  int read() { return (pos < len) ? data[pos++] : -1; }
  size_t write(const uint8_t *, size_t n) { return n; }
};

#include "hil_link.h"
#include "hil_gnss_input.h"

static int g_fail = 0;

#define CHECK(cond, msg)                                            \
  do                                                                \
  {                                                                 \
    if (cond)                                                       \
    {                                                               \
      printf("  [PASS] %s\n", msg);                                 \
    }                                                               \
    else                                                            \
    {                                                               \
      printf("  [FAIL] %s\n", msg);                                 \
      ++g_fail;                                                     \
    }                                                               \
  } while (0)

int main()
{
  printf("== rcTimedOut 边界 ==\n");
  CHECK(!hil_link::rcTimedOut(1000, 0), "last=0（未收到过）不判超时");
  CHECK(!hil_link::rcTimedOut(1499, 1000), "差值 499 < 500 不超时");
  CHECK(!hil_link::rcTimedOut(1500, 1000), "差值 500 恰等于阈值不超时（严格大于）");
  CHECK(hil_link::rcTimedOut(1501, 1000), "差值 501 > 500 超时");
  CHECK(hil_link::rcTimedOut(100000, 1000), "长时间差超时");

  printf("\n== millis 回绕（49.7 天）==\n");
  // last 在回绕前，now 在回绕后，真实差值是 0x200 = 512 ms
  CHECK(hil_link::rcTimedOut(0x00000100u, 0xFFFFFF00u), "回绕后差值 512ms 判超时");
  CHECK(!hil_link::rcTimedOut(0x00000010u, 0xFFFFFFF0u), "回绕后差值 32ms 不超时");

  printf("\n== HIL GNSS 缓冲、收帧时标和超时 ==\n");
  {
    HilGnssInput input;
    hil_link::GnssFrame frame;
    frame.valid = true;
    input.publish(frame, 0xFFFFFF00u, 0xFFFFFFF0u);
    CHECK(input.fresh(0x000000F4u), "millis 回绕后的恰好 500 ms 仍新鲜");
    CHECK(!input.fresh(0x000000F5u), "millis 回绕后的 501 ms 超时");
    input.expire(0x000000F5u);
    CHECK(!input.take(0x000000F5u), "超时的待消费帧被清除");
    input.publish(frame, 0u, 0u);
    frame.num_sv = 19;
    input.publish(frame, 1u, 987u);
    const auto *sample = input.take(2u);
    CHECK(sample && sample->frame.num_sv == 19 &&
              sample->received_ms == 1u && sample->received_us == 987u,
          "导航积压时只取最新样本及固定收帧时间");
    CHECK(input.fresh(2u) && !input.take(2u), "样本只消费一次，链路仍新鲜");
    input.publish(frame, 0u, 0u);
    CHECK(input.fresh(0u) && input.take(0u), "零收帧时间也是有效时标");
  }

  printf("\n== CRC16 标准值 ==\n");
  const uint8_t ccitt[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  CHECK(hil_link::crc16(ccitt, 9) == 0x31C3u, "crc16(\"123456789\") == 0x31C3");
  const uint8_t empty[1] = {0};
  CHECK(hil_link::crc16(empty, 0) == 0x0000u, "crc16(空) == 0");

  printf("\n== 下行帧组装 ==\n");
  {
    float vals[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    uint8_t buf[64];
    const uint16_t n = hil_link::buildStatus(buf, vals);
    CHECK(n == 46, "状态帧长 = 46");
    CHECK(buf[0] == 0xAA && buf[1] == 0x55, "帧头 AA 55");
    CHECK(buf[2] == hil_link::kTypeDownStatus, "类型 0x81");
    CHECK(buf[3] == hil_link::kDownLen, "长度 40");
    // 自校验：body（类型+长度+载荷）的 CRC 与帧尾一致
    uint8_t body[hil_link::kDownLen + 2];
    body[0] = buf[2];
    body[1] = buf[3];
    memcpy(&body[2], &buf[4], hil_link::kDownLen);
    const uint16_t c = hil_link::crc16(body, hil_link::kDownLen + 2);
    const uint16_t recv = static_cast<uint16_t>((buf[44] << 8) | buf[45]);
    CHECK(c == recv, "状态帧 CRC 自洽");
  }

  printf("\n== poll：坏帧不进、好帧进 ==\n");
  {
    // 构造一条合法上行 IMU 帧
    float up[6] = {0.1f, 0.2f, 0.3f, 0.0f, 0.0f, -9.79f};
    uint8_t body[hil_link::kUpImuLen + 2];
    body[0] = hil_link::kTypeUpImu;
    body[1] = hil_link::kUpImuLen;
    memcpy(&body[2], up, hil_link::kUpImuLen);
    const uint16_t c = hil_link::crc16(body, hil_link::kUpImuLen + 2);
    uint8_t frame[64];
    frame[0] = hil_link::kHead0;
    frame[1] = hil_link::kHead1;
    memcpy(&frame[2], body, hil_link::kUpImuLen + 2);
    frame[4 + hil_link::kUpImuLen] = static_cast<uint8_t>(c >> 8);
    frame[5 + hil_link::kUpImuLen] = static_cast<uint8_t>(c & 0xFF);
    const int frameLen = 6 + hil_link::kUpImuLen;

    Uart u;
    u.data = frame; u.len = frameLen; u.pos = 0;
    const hil_link::UpFrame ok = hil_link::poll(u);
    CHECK(ok.imu.valid, "合法帧解析成功");
    CHECK(ok.imu.gyro[0] > 0.09f && ok.imu.gyro[0] < 0.11f, "gyro_x 回读 0.1");

    // 一次 USB 到达两帧，控制要最新一帧，导航要两帧合计。非有限样本不能进队。
    uint8_t burst[3*frameLen];
    for(unsigned i=0;i<3;++i) {
      uint8_t *part=burst+i*frameLen;
      memcpy(part,frame,frameLen);
      const float rate=i==0?.1f:(i==1?.3f:NAN);
      memcpy(part+4,&rate,sizeof(rate));
      const uint16_t crc=hil_link::crc16(part+2,frameLen-4);
      part[frameLen-2]=uint8_t(crc>>8);part[frameLen-1]=uint8_t(crc);
    }
    Uart batch;
    batch.data=burst;batch.len=sizeof(burst);batch.pos=0;
    const auto two=hil_link::poll(batch);
    CHECK(two.imu_count==2 && two.imu.gyro[0]==.3f && std::fabs(two.gyro_sum[0]-.4f)<1e-5f &&
          std::fabs(two.accel_sum[2]+19.58f)<1e-5f, "IMU 同批两帧参与导航，最新有效帧送 GNC");
    CHECK(hil_link::poll(batch).imu_count==0, "空轮询不能重复积分");

    // 把 CRC 改坏，应拒收
    uint8_t bad[64];
    memcpy(bad, frame, frameLen);
    bad[frameLen - 1] ^= 0xFF;
    Uart u2;
    u2.data = bad; u2.len = frameLen; u2.pos = 0;
    const hil_link::UpFrame ng = hil_link::poll(u2);
    CHECK(!ng.imu.valid, "CRC 错帧被拒收");

    // 帧头前塞垃圾字节，应能重同步
    uint8_t noisy[80];
    const uint8_t junk[3] = {0x11, 0x22, 0x33};
    memcpy(noisy, junk, 3);
    memcpy(noisy + 3, frame, frameLen);
    Uart u3;
    u3.data = noisy; u3.len = 3 + frameLen; u3.pos = 0;
    const hil_link::UpFrame rs = hil_link::poll(u3);
    CHECK(rs.imu.valid, "帧头前有垃圾字节时能重同步");
  }

  printf("\n== poll：GNSS 帧 ==\n");
  {
    uint8_t gnbody[hil_link::kUpGnssLen + 2];
    gnbody[0] = hil_link::kTypeUpGnss;
    gnbody[1] = hil_link::kUpGnssLen;
    const double lat = 0.5, lon = 1.9;
    const float alt = 100.0f;
    const float vel[3] = {1.0f, 2.0f, -3.0f};
    const float acc3[3] = {5.0f, 6.0f, 7.0f};
    memcpy(&gnbody[2 + hil_link::kGnssOffLat], &lat, 8);
    memcpy(&gnbody[2 + hil_link::kGnssOffLon], &lon, 8);
    memcpy(&gnbody[2 + hil_link::kGnssOffAlt], &alt, 4);
    memcpy(&gnbody[2 + hil_link::kGnssOffVel], vel, 12);
    memcpy(&gnbody[2 + hil_link::kGnssOffAcc], acc3, 12);
    gnbody[2 + hil_link::kGnssOffFix] = 3;
    gnbody[2 + hil_link::kGnssOffSv] = 14;
    const uint16_t gc = hil_link::crc16(gnbody, hil_link::kUpGnssLen + 2);
    uint8_t gnframe[64];
    gnframe[0] = hil_link::kHead0;
    gnframe[1] = hil_link::kHead1;
    memcpy(&gnframe[2], gnbody, hil_link::kUpGnssLen + 2);
    gnframe[4 + hil_link::kUpGnssLen] = static_cast<uint8_t>(gc >> 8);
    gnframe[5 + hil_link::kUpGnssLen] = static_cast<uint8_t>(gc & 0xFF);
    const int gnLen = 6 + hil_link::kUpGnssLen;

    Uart gu;
    gu.data = gnframe; gu.len = gnLen; gu.pos = 0;
    const hil_link::UpFrame g = hil_link::poll(gu);
    CHECK(g.gnss.valid, "GNSS 帧解析成功");
    CHECK(g.gnss.lat_rad > 0.499999 && g.gnss.lat_rad < 0.500001, "纬度 double 精度保持");
    CHECK(g.gnss.lon_rad > 1.899999 && g.gnss.lon_rad < 1.900001, "经度 double 精度保持");
    CHECK(g.gnss.fix == 3 && g.gnss.num_sv == 14, "fix/num_sv 回读正确");
    CHECK(g.gnss.vd < -2.9f && g.gnss.vd > -3.1f, "NED 地向速度回读正确");

    // CRC 改坏应拒收
    uint8_t gbad[64];
    memcpy(gbad, gnframe, gnLen);
    gbad[gnLen - 1] ^= 0xFF;
    Uart gu2;
    gu2.data = gbad; gu2.len = gnLen; gu2.pos = 0;
    CHECK(!hil_link::poll(gu2).gnss.valid, "GNSS CRC 错帧被拒收");
  }

  printf("\n== stale：多路独立超时 ==\n");
  CHECK(!hil_link::stale(1000, 0, hil_link::kImuTimeoutMs), "last=0 不判超时");
  CHECK(!hil_link::stale(1100, 1000, hil_link::kImuTimeoutMs), "差值 100 恰等于门限不超时");
  CHECK(hil_link::stale(1101, 1000, hil_link::kImuTimeoutMs), "差值 101 > 100 超时");
  CHECK(hil_link::kImuTimeoutMs < hil_link::kGnssTimeoutMs,
        "IMU 门限比 GNSS 紧（1600Hz vs 10Hz）");
  CHECK(!hil_link::stale(500, 0, hil_link::kBaroTimeoutMs), "气压从未收到时不判超时");
  CHECK(hil_link::stale(0x00000060u, 0xFFFFFFF0u, hil_link::kImuTimeoutMs),
        "回绕后差值 112ms > 100 判超时");

  printf("\n== resetParser：丢掉上一次的半帧 ==\n");
  {
    // 构造一条合法 IMU 帧，先只喂前 10 字节让状态机停在 WAIT_PAYLOAD
    float up[6] = {0.1f, 0.2f, 0.3f, 0.0f, 0.0f, -9.79f};
    uint8_t body[hil_link::kUpImuLen + 2];
    body[0] = hil_link::kTypeUpImu;
    body[1] = hil_link::kUpImuLen;
    memcpy(&body[2], up, hil_link::kUpImuLen);
    const uint16_t c = hil_link::crc16(body, hil_link::kUpImuLen + 2);
    uint8_t frame[64];
    frame[0] = hil_link::kHead0;
    frame[1] = hil_link::kHead1;
    memcpy(&frame[2], body, hil_link::kUpImuLen + 2);
    frame[4 + hil_link::kUpImuLen] = static_cast<uint8_t>(c >> 8);
    frame[5 + hil_link::kUpImuLen] = static_cast<uint8_t>(c & 0xFF);
    const int frameLen = 6 + hil_link::kUpImuLen;

    Uart half;
    half.data = frame; half.len = 10; half.pos = 0;
    hil_link::poll(half);  // 停在载荷中途

    hil_link::resetParser();  // 不 reset 的话，下次整帧会被拼进这半条 → CRC 必错
    Uart full;
    full.data = frame; full.len = frameLen; full.pos = 0;
    CHECK(hil_link::poll(full).imu.valid, "resetParser 后完整帧正常解析");
  }

  printf("\n== 文本逃生：Serial8 上的 hil off ==\n");
  {
    hil_link::resetParser();
    const char *cmd = "hil off\n";
    Uart u;
    u.data = reinterpret_cast<const uint8_t *>(cmd);
    u.len = 8; u.pos = 0;
    const hil_link::UpFrame r = hil_link::poll(u);
    CHECK(r.exit_requested, "收到 \"hil off\\n\" 置 exit_requested");
    CHECK(!r.imu.valid, "退出请求自身不携带数据帧");
  }
  {
    hil_link::resetParser();
    const char *cmd = "hil on\n";
    Uart u;
    u.data = reinterpret_cast<const uint8_t *>(cmd);
    u.len = 7; u.pos = 0;
    CHECK(!hil_link::poll(u).exit_requested, "\"hil on\" 不触发退出");
  }
  {
    hil_link::resetParser();
    const char *cmd = "HIL OFF\n";
    Uart u;
    u.data = reinterpret_cast<const uint8_t *>(cmd);
    u.len = 8; u.pos = 0;
    CHECK(!hil_link::poll(u).exit_requested, "大写不触发（协议固定小写）");
  }
  {
    // 文本命令与二进制帧在同一批字节里：两者都要正确处理，互不吞掉
    hil_link::resetParser();
    float up[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -9.79f};
    uint8_t body[hil_link::kUpImuLen + 2];
    body[0] = hil_link::kTypeUpImu;
    body[1] = hil_link::kUpImuLen;
    memcpy(&body[2], up, hil_link::kUpImuLen);
    const uint16_t c = hil_link::crc16(body, hil_link::kUpImuLen + 2);
    uint8_t mix[80];
    const char *cmd = "hil off\n";
    memcpy(mix, cmd, 8);
    mix[8] = hil_link::kHead0;
    mix[9] = hil_link::kHead1;
    memcpy(&mix[10], body, hil_link::kUpImuLen + 2);
    mix[12 + hil_link::kUpImuLen] = static_cast<uint8_t>(c >> 8);
    mix[13 + hil_link::kUpImuLen] = static_cast<uint8_t>(c & 0xFF);
    const int mixLen = 14 + hil_link::kUpImuLen;
    Uart u;
    u.data = mix; u.len = mixLen; u.pos = 0;
    const hil_link::UpFrame r = hil_link::poll(u);
    CHECK(r.exit_requested, "混排时文本命令被识别");
    CHECK(r.imu.valid, "混排时二进制帧也完整解析");
  }

  printf("\n");
  if (g_fail == 0)
  {
    printf("[PASS] hil_link 纯逻辑单测全部通过\n");
    return 0;
  }
  printf("[FAIL] %d 项失败\n", g_fail);
  return 1;
}
