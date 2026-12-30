/**
 * @file    fs_main_main.cpp
 * @module  固件/全链路数字孪生（fs：真实 main.cpp 初始化与主循环）
 * @brief   让真实 `src/main.cpp` 的 `setup()` 与 `loop()` 在宿主完整执行
 * @details 被测：`src/main.cpp`（589 行，含完整初始化顺序与真实任务注册表）、
 *          `src/navigation_task.cpp`、`src/sensor_imu.cpp`、`src/sensor_peripheral.cpp`、
 *          `src/communication.cpp`、`src/ubx_config.cpp` —— 全部**一行不改**链接进来。
 *          输入（唯一替身层）：
 *            - SPI 寄存器级替身（预置 ICM-42688-P WHO_AM_I=0x47、DRDY 常置位、
 *              一帧静止数据），否则 `initImu()` 失败会进 main.cpp:385 的
 *              `while(1){digitalToggle(LED_yellow); delay(200);}` 闪灯死循环；
 *            - `delay()` 时间推进钩子（推进虚拟时钟并触发 TIM8 tick），
 *              否则 `while(millis()-t0 < TIMEOUT)` 类等待永不退出。
 *          输出：setup/loop 是否返回、SPI 写寄存器次数、调度器统计可用性。
 *          双串口回放验证真实 UBX 解析与 HIL 历元的切换、停发和复链。
 * @theory  N/A（装配与初始化流程验证）
 * @ref     src/main.cpp（setup 顺序、BFS_ADD_TASK 任务注册、while(1) 故障分支）
 * @frame   N/A
 * @units   Hz（调度 tick）、µs（虚拟时间）
 * @note    ★这是全链路目标里覆盖面最广的一条：它把 14 个源文件里的 11 个一次性
 *          装配起来跑真实初始化流程。能证明"这些模块在同一进程里互不冲突、
 *          初始化顺序成立、任务表注册成功"；不能证明任何硬件时序。
 * @test    本文件即测试：退出码 0 = 通过。
 * @see     test_host/fw_sil/fullstack/README.md
 */

#include "Arduino.h"
#include "SPI.h"
#include "ImuDevice.h"
#include "task_scheduler.h"
#include "hil_gnss_input.h"
#include "navigation_task.h"
#include "../sil_sensor_model.h"

#include <cstdio>
#if defined(BFS_UNIFIED_RUN_MODE) && defined(_WIN32)
#include <fcntl.h>
#include <io.h>
#endif

void setup();
void loop();
bool debugProfileOutputAllowed();

namespace
{
int g_fail = 0;
void check(bool cond, const char *name)
{
  std::printf(cond ? "[PASS] %s\n" : "[FAIL] %s\n", name);
  if (!cond) ++g_fail;
}

// 与 fs_scheduler_main.cpp 相同的时基：1 tick = 156.25 µs = 625/4 定点。
uint64_t g_abs_q4 = 0;
uint64_t g_next_tick_q4 = 625;

void advanceQ4(uint64_t dq4)
{
  g_abs_q4 += dq4;
  while (g_next_tick_q4 <= g_abs_q4)
  {
    g_sil_time_us = static_cast<uint32_t>(g_next_tick_q4 / 4ULL);
    g_next_tick_q4 += 625ULL;
    if (TaskTimer != nullptr) TaskTimer->silTick();
  }
}

/// delay() 钩子：固件里 delay 期间 TIM8 中断照常跑，这里照常推进虚拟时钟。
void delayHook(uint32_t us) { advanceQ4(static_cast<uint64_t>(us) * 4ULL); }

/// 预置 ICM-42688-P 寄存器：身份 + 数据就绪 + 一帧静止数据。
void primeImuRegisters()
{
  SPI.silResetRegs();
  SPI.silEnableRegMode(true);
  SPI.silSetReg(0x75, 0x47);  // WHO_AM_I
  SPI.silSetReg(0x2D, 0x08);  // INT_STATUS.DRDY 常置位
  // TEMP_DATA1(0x1D) 起 14 字节。温度 2B，RUB 系加速度 Y 在 0x21，8 g 档静止为 +4096。
  const uint8_t frame[14] = {0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00,
                             0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  for (uint8_t i = 0; i < 14; ++i) SPI.silSetReg(static_cast<uint8_t>(0x1D + i), frame[i]);
}

void stepMs(uint32_t elapsed_ms)
{
  for (uint32_t i = 0; i < elapsed_ms; ++i)
  {
    delay(1);
    loop();
  }
}

void feedConsole(const char *text)
{
  // 调试模式从数传口进入，HIL 的文本退出走实际注入口 Serial8。
  (g_hil_mode ? Serial8 : Serial6).feed(
      reinterpret_cast<const uint8_t *>(text), std::strlen(text));
  stepMs(10);
}

void feedLiveGnss(uint32_t tow_ms)
{
  sil::UbxPvtFields pvt{};
  pvt.itow = tow_ms;
  pvt.lat_1e7 = 282000000;
  pvt.lon_1e7 = 1129000000;
  pvt.height_mm = pvt.h_msl_mm = 50000;
  uint8_t frame[100];
  const auto pvt_len = sil::BuildNavPvt(pvt, frame, sizeof(frame));
  Serial4.feed(frame, pvt_len);
  const auto eoe_len = sil::BuildNavEoe(tow_ms, frame, sizeof(frame));
  Serial4.feed(frame, eoe_len);
}

template <size_t N>
void feedHilFrame(uint8_t type, const uint8_t (&payload)[N])
{
  uint8_t frame[N + 6] = {hil_link::kHead0, hil_link::kHead1, type, N};
  std::memcpy(frame + 4, payload, N);
  const uint16_t crc = hil_link::crc16(frame + 2, N + 2);
  frame[N + 4] = static_cast<uint8_t>(crc >> 8);
  frame[N + 5] = static_cast<uint8_t>(crc);
  Serial8.feed(frame, sizeof(frame));
}

void feedHilGnss(int8_t fix)
{
  // 与 Serial4 使用不同的卫星数，用导航快照辨认来源。
  const double lat_rad = 0.492182848;
  const double lon_rad = 1.970476823;
  const float altitude_m = 50.0f;
  const float accuracy[] = {1.0f, 1.5f, 0.1f};
  uint8_t payload[hil_link::kUpGnssLen] = {};
  std::memcpy(payload + hil_link::kGnssOffLat, &lat_rad, sizeof(lat_rad));
  std::memcpy(payload + hil_link::kGnssOffLon, &lon_rad, sizeof(lon_rad));
  std::memcpy(payload + hil_link::kGnssOffAlt, &altitude_m, sizeof(altitude_m));
  std::memcpy(payload + hil_link::kGnssOffAcc, accuracy, sizeof(accuracy));
  payload[hil_link::kGnssOffFix] = static_cast<uint8_t>(fix);
  payload[hil_link::kGnssOffSv] = 18;
  feedHilFrame(hil_link::kTypeUpGnss, payload);
}

void runHilMs(uint32_t elapsed_ms, float gx=0.f)
{
  const float imu[] = {gx, 0.0f, 0.0f, 0.0f, 0.0f, -9.793f};
  uint8_t payload[hil_link::kUpImuLen];
  std::memcpy(payload, imu, sizeof(payload));
  for (uint32_t i = 0; i < elapsed_ms; i += 5)
  {
    feedHilFrame(hil_link::kTypeUpImu, payload);
    stepMs(5);
  }
}

void verifyGnssSourceSwitch()
{
  stepMs(100);
  feedLiveGnss(40000);
  stepMs(20);
  check(isGnssInstantValidForNav() && gnss_status.last_tow_ms == 40000,
        "正常模式消费真实 UART4 历元");
  const auto count_before_hil = gnss_status.fix3d_count;
  const auto pvt_before_hil = ubx.nav_pvt_count();
  const auto overflow_before_hil = ubx.queue_overflow_count();

  feedConsole("DBG\n");
  feedConsole("hil on\n");
  check(g_hil_mode, "真实控制台进入 HIL");
  if (!g_hil_mode) return;
  for (uint32_t i = 1; i <= 8; ++i)
  {
    feedLiveGnss(40000 + 100 * i);
  }
  runHilMs(25);
  check(ubx.nav_pvt_count() == pvt_before_hil + 8 && ubx.pending_epoch_count() == 0 &&
            ubx.queue_overflow_count() == overflow_before_hil,
        "HIL 继续解析真实 UBX 突发输入，导航队列无积压或溢出");
  check(!isGnssDataFreshForNav() && gnss_status.fix3d_count == count_before_hil,
        "HIL 尚未注入 GNSS 时隔离真实定位");

  for (uint32_t i = 0; i < 10; ++i)
  {
    feedHilGnss(3);
    feedLiveGnss(40900 + 100 * i);
    runHilMs(100);
  }
  check(isGnssInstantValidForNav() && gnss_status.fix3d_count == count_before_hil + 10 &&
            gnss_status.last_obs_num_sv == 18,
        "200 Hz 导航对 10 Hz 注入逐帧消费一次，并仅使用注入 GNSS");
  feedHilGnss(2);
  runHilMs(20);
  check(isGnssDataFreshForNav() && !isGnssInstantValidForNav(),
        "注入 2D 定位不可借用真实接收机的 3D 定位等级");

  for (uint32_t i = 0; i < 6; ++i)
  {
    feedLiveGnss(41900 + 100 * i);
    runHilMs(100);
  }
  check(!isGnssDataFreshForNav() && gnss_status.fix3d_count == count_before_hil + 10 &&
            ubx.pending_epoch_count() == 0,
        "注入停发超时后进入无 GNSS 路径，真实 UBX 继续进串口");
  feedHilGnss(3);
  runHilMs(30);
  check(isGnssInstantValidForNav() && gnss_status.fix3d_count == count_before_hil + 11,
        "注入恢复后只新增一帧有效历元");
  // 原始硬件 IMU 仍在台架不停给静止帧。检查 GNC 的二次排空没有覆盖 Serial8 数值。
  runHilMs(45,.123f);
  check(std::fabs(icm_gyro_x-.123f)<.0001f && g_imu_health_no_sample_s<.02f,
        "HIL 注入角速率进入控制输入，导航也持续收到样本");
  stepMs(180);
  check(g_imu_health_no_sample_s>.08f && !imu_read_success,
        "只停发 HIL IMU 后，真实器件不能替注入样本续期");
  runHilMs(30);
  check(g_imu_health_no_sample_s<.02f,"恢复注入后导航接收新 IMU 样本");
  feedConsole("hil off\n");
  check(!g_hil_mode && !isGnssDataFreshForNav() && !gnss_status.has_obs && !g_is_unlocked,
        "退出 HIL 清除注入快照并保持锁定");
  check(gnss_status.last_obs_fix_type==0 && gnss_status.last_obs_num_sv==0 &&
            gnss_status.last_obs_h_acc_m<0 && gnss_status.last_obs_lla_rad_m.isZero(),
        "退出 HIL 不向 health 呈报已过期的注入 fix、星数、精度和位置");
  feedLiveGnss(42500);
  stepMs(40);
  check(isGnssInstantValidForNav() && gnss_status.fix3d_count == count_before_hil + 12 &&
            gnss_status.last_tow_ms == 42500 && gnss_status.last_obs_num_sv == 14,
        "退出后首个新物理历元通过导航质检，无历史数据补灌");
}
}  // namespace

#ifdef BFS_UNIFIED_RUN_MODE
// 在 Arduino 引脚边界审计所有真实写调用，独立于固件自报的门控和计数。
static unsigned pinPwm=0, pinIgnition=0;
static uint32_t motorDuty[2]{};
void silPinWrite(uint8_t pin,int level,bool pwm) {
  if (pwm && (pin==SERVO1_PIN || pin==SERVO2_PIN || pin==SERVO3_PIN || pin==SERVO4_PIN || pin==SERVO7_PIN)) ++pinPwm;
  if (!pwm && pin==uint8_t(ignition) && level==HIGH) ++pinIgnition;
  if (pwm && pin==MOTOR1_PIN) motorDuty[0]=uint32_t(level);
  if (pwm && pin==MOTOR2_PIN) motorDuty[1]=uint32_t(level);
}
namespace run_mode {
static RunMode requested=RunMode::Pilot;
RunMode hostBootTarget() {return requested;}
}

#include "fs_s05_case.h"
// 宿主专用双串口夹具。Serial1 收独立的接收机线帧，Serial8 收与真板相同的传感器字节。
// 不能用直接写全局通道/导航状态的捷径。仅在此进程替换时钟、SPI 和 UART。
int main(int argc,char **argv)
{
  if (argc==2 && !std::strcmp(argv[1],"s05")) return s05Host();
  if (argc>1) {
    if (!std::strcmp(argv[1],"flight")) run_mode::requested=run_mode::RunMode::Flight;
    else if (!std::strcmp(argv[1],"auto")) run_mode::requested=run_mode::RunMode::Automatic;
    else return 4;
  }
#ifdef _WIN32
  _setmode(_fileno(stdin),_O_BINARY);
  _setmode(_fileno(stdout),_O_BINARY);
#endif
  primeImuRegisters();
  g_sil_delay_hook=&delayHook;
  setup();
  stepMs(50);
  for (;;) {
    uint16_t len[2]{};
    const size_t got=std::fread(len,1,sizeof(len),stdin);
    if (got==0 && std::feof(stdin)) {
      if (run_mode::outputs() && !pinPwm) return 8;
      return 0;
    }
    uint8_t data[2048];
    const unsigned n=len[0]+len[1];
    if (got!=sizeof(len) || n>sizeof(data) || std::fread(data,1,n,stdin)!=n) return 2;
    Serial1.feed(data,len[0]);
    Serial8.feed(data+len[0],len[1]);
    Serial8.silClearTx();
    Serial1.silClearTx();
    // 每批 1.25 ms，仍由真实 TIM8 调度器驱动 8 个 tick。
    for (int tick=0;tick<8;++tick) { advanceQ4(625); loop(); }
    if (run_mode::bench() && (pinPwm || pinIgnition || run_mode::outputs() || isDatalogging ||
                              Serial5.silTxLen() || g_guidance_rx_frames)) return 6;
    if (run_mode::current()!=run_mode::requested || !run_mode::boot().cleared()) return 7;
    const uint16_t header[]={uint16_t(Serial8.silTxLen()),uint16_t(g_hil_mode),uint16_t(g_is_unlocked),
                             uint16_t(Serial1.silTxLen())};
    std::fwrite(header,1,sizeof(header),stdout);
    std::fwrite(Serial8.silTxBuf(),1,Serial8.silTxLen(),stdout);
    std::fwrite(Serial1.silTxBuf(),1,Serial1.silTxLen(),stdout);
    if (std::fflush(stdout)) return 3;
  }
}
#else
int main()
{
  std::setvbuf(stdout, nullptr, _IONBF, 0);
  std::printf("== 真实 main.cpp 初始化与主循环 ==\n");

  primeImuRegisters();
  g_sil_delay_hook = &delayHook;

  // ---------- setup() ----------
  std::printf("  执行 setup() ...\n");
  setup();
  std::printf("  setup() 已返回\n");
  check(true, "setup() 完整执行并返回（未进入故障死循环）");

  const unsigned writes = static_cast<unsigned>(SPI.silWriteCount());
  std::printf("  SPI 写寄存器次数 = %u\n", writes);
  check(writes > 0, "初始化过程确实配置了 IMU 寄存器");

  // ---------- loop() ----------
  std::printf("  执行 loop() ...\n");
  loop();
  std::printf("  loop() 已返回\n");
  check(true, "loop() 完整执行并返回");

  // ---------- 调度器可用性 ----------
  const uint32_t cpu = schedulerCpuPermille();
  std::printf("  调度器 CPU 负荷 = %u‰，窗口 = %u ms\n", static_cast<unsigned>(cpu),
              static_cast<unsigned>(schedulerWindowMs()));
  check(cpu < 1000U, "调度器统计接口可用且负荷 < 100%");
  verifyGnssSourceSwitch();
  // FIFO 自检必须只用消费侧缓存。旧版重配 SPI 并同步等待 20/200 ms，
  // 可能与 TIM8 争用外设。比较寄存器写次数和调度时钟，可同时抓住两类回归。
  feedConsole("DBG\n");
  check(debugProfileOutputAllowed(), "进入 DBG 检查只读 IMU 快照");
  const auto beforeWrites=SPI.silWriteCount();
  const uint64_t beforeTime=g_abs_q4;
  feedConsole("imufifo\n");
  feedConsole("imufifohist\n");
  check(SPI.silWriteCount()==beforeWrites && g_abs_q4-beforeTime==80000ULL,
        "两个 FIFO 诊断不写 SPI、不等待新样本");
  feedConsole("exit\n");
  check(!debugProfileOutputAllowed(), "退出诊断后恢复遥测");

  // 取自独立编码器 build_up_crsf(channels()) 的固定接收机线帧。尾字节 0xDE，
  // 故意先送尾字节为 0 的坏帧。若误链接恒返回 0 的桩，两项断言都会失败。
  uint8_t packet[]={0xc8,0x18,0x16,0xdf,0xfb,0xde,0x2f,0xbe,0xc7,0x0a,0x56,0x7c,0x8f,
                    0x15,0xac,0x60,0x05,0x2b,0x58,0xc1,0x0a,0x56,0xb0,0x82,0x15,0x00};
  const auto count=crsf.channelPackets();
  const auto bad=crsf.crcErrors();
  Serial1.feed(packet,sizeof(packet));stepMs(110);
  check(crsf.channelPackets()==count && crsf.crcErrors()>bad,"Serial1 拒收 CRC8 为零的损坏帧");
  packet[25]=0xde;
  Serial1.feed(packet,sizeof(packet));stepMs(10);
  check(crsf.channelPackets()==count+1 && isLinkUp && raw_rc_values[2]==999 && raw_rc_values[4]==987,
        "Serial1 真实 CRC8、通道解码和接收机回调全部生效");

  std::printf("\n%s（失败 %d 项）\n", g_fail == 0 ? "=== 全部通过 ===" : "=== 存在失败 ===",
              g_fail);
  return g_fail == 0 ? 0 : 1;
}

#endif
