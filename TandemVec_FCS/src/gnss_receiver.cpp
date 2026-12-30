/**
 * @file    gnss_receiver.cpp
 * @module  固件/输入适配
 * @brief   装配并轮询 UART4 上的 UBX/NMEA 接收机
 * @details 复用现有串口配置与解析器，维护历元队列和最后收包时间。
 * @theory  N/A（现有器件及协议入口的装配）
 * @frame   N/A（仅输运）
 * @units   波特率 bit/s，GNSS 时间 ms 或 µs
 */
#include "gnss_receiver.h"
#include "state_data.h"
#include "ubx_config.h"

void beginGnssReceiverPort()
{
  // UART4 每次 begin 都会清 FIFOEN 并恢复框架默认 IRQ 优先级，统一在
  // ubxGnssSerialBegin 内配置并重启接收；后续 UBX 探测/切速也走同一入口。
  (void)ubxGnssSerialBegin(gpsSerialPort, 921600UL); // UART4: DETA100 IMU/GNSS 模块数据输入
}

void initGnssReceiverParser()
{
  ubx.Config(&gpsSerialPort); // 将 Serial4 绑定到 UBX 协议解析器 (默认路径，DETA100 检测通过后切换)
  // GNSS 双协议（2026-08-09 库内实现）：kAuto = UBX 优先 + NMEA 兜底。
  // 接收机仅 NMEA 输出（UBX 配置失败/非 u-blox 模块）时自动用 NMEA 合成 epoch。
  // 运行时用 DBG `gpsproto` 查看/切换（含波特率）。
  ubx.SetProtocol(bfs::Ubx::GpsProtocol::kAuto);
}

void configureInternalGnssReceiver()
{
  // ====================================================================
  // 1.6 UBX 接收机自动配置（★2026-08-09，仅 INTERNAL 路径）
  // ====================================================================
  // Serial4 与 DETA100 共用——仅在确认 INTERNAL（无 DETA100）时配置接收机：
  // 波特率探测（含出厂默认 9600 NMEA）→ CFG-PRT 切 921600 → CFG-RATE 10Hz →
  // CFG-MSG NAV-PVT/NAV-EOE → 回读校验。失败不阻塞（回退"已预配置"模式）。
  // 目标值见下方常量；详见 src/ubx_config.cpp 与 docs/reference/sparkfun-ublox-gnss。
  if (nav_data_source == NavDataSource::INTERNAL)
  {
    // 921600 高速率；bad_pvt 的诊断要避免频繁 DBG 打印（会阻塞主循环导致
    // Serial4 RX 缓冲溢出），静默窗口内测试才反映真实链路质量。
    const uint32_t GPS_TARGET_BAUD = 921600UL;
    const uint16_t GPS_NAV_RATE_MS = 100;    // 10Hz
    const uint8_t  GPS_AIRBORNE_G = 4;       // Airborne<4g> 高机动，减接收机内部平滑延迟。
    Serial8.println("[UBXCFG] Auto-configuring GNSS receiver...");
    UbxConfigOptions cfg_opt = kUbxDefaultCfg;
    cfg_opt.target_baud = GPS_TARGET_BAUD;
    cfg_opt.nav_rate_ms = GPS_NAV_RATE_MS;
    cfg_opt.airborne_g = GPS_AIRBORNE_G;
    // ★2026-11-19：全量配置后固化到接收机 NVRAM。以前 persist=false，配置从不落盘，
    //   接收机靠"上次被 u-center 配过"的状态凑合；换接收机/擦除后每次上电都要全量
    //   重配（约 1.5 s），且开机快路径的"已验证"前提不牢。固化后：首次上电全量配置
    //   并写 NVRAM，之后每次上电走快路径（仅 400 ms 验证），稳态零 NVRAM 写入。
    cfg_opt.persist = true;
    const UbxCfgResult cfg = ubxAutoConfig(gpsSerialPort, &cfg_opt);
    Serial8.print("[UBXCFG] detect=");
    Serial8.print(cfg.detected ? "YES" : "NO");
    Serial8.print(" baud=");
    Serial8.print(cfg.detected ? cfg.found_baud : 0);
    Serial8.print(" fast=");
    Serial8.print(cfg.fast_path ? "YES" : "NO");
    Serial8.print(" prt=");
    Serial8.print(cfg.prt_ok ? "OK" : "FAIL");
    Serial8.print(" rate=");
    Serial8.print(cfg.rate_ok ? "OK" : "FAIL");
    Serial8.print(" msg=");
    Serial8.print(cfg.msg_pvt_ok ? "OK" : "FAIL");
    Serial8.print("/");
    Serial8.print(cfg.msg_eoe_ok ? "OK" : "FAIL");
    Serial8.print(" verify=");
    Serial8.println(cfg.verify_ok ? "OK" : "FAIL");
    // ★2026-11-03：检测窗口与配置轮询期间 Serial4 已积压大量 UBX 字节，且
    // ubx.Pump() 把 epoch 入队但导航任务尚未启动；只清队列不够——导航启动后
    // 第一次 Pump 会把积压字节重新解析成历元，再次填满容量 4 的队列（实测
    // 上电 qovf=16）。先排空 UART RX，再 Reset 解析器状态/统计/队列。
    while (gpsSerialPort.available() > 0)
    {
      (void)gpsSerialPort.read();
    }
    ubx.Reset();
  }
}

void prepareGnssReceiverForLoop()
{
  // ★2026-11-03：1.6 的排空之后还要初始化 Flash/CAN/传感器等数秒，期间
  // Serial4 继续以 10 Hz 收数；若不在进 loop 前再排空，第一次 Pump 会把
  // 十几帧积压一次解析，容量 4 的 epoch 队列仍会 qovf=16（实测）。
  if (nav_data_source == NavDataSource::INTERNAL)
  {
    while (gpsSerialPort.available() > 0)
    {
      (void)gpsSerialPort.read();
    }
    ubx.ClearEpochQueue();
  }
}

void pumpGnssReceiver()
{
  auto output = bfs::Ubx::EpochOutput::Queue;
  if (g_hil_mode || run_mode::bench())
  {
    // 继续解析真实串口，保留诊断并防止 UART 积压；本会话仅用注入历元。
    ubx.DiscardPendingEpochs();
    output = bfs::Ubx::EpochOutput::Discard;
  }
  // 无字节且无半帧/待合成 NMEA 快照时 Pump 没有可推进的工作；避免每次主循环都调昂贵的 micros()。
  if (gpsSerialPort.available() <= 0 && !ubx.HasPendingOutput())
  {
    return;
  }
  if (ubx.Pump(GNSS_PUMP_MAX_BYTES, micros(), output))
  {
    last_gnss_data_ms = millis();  // 记录最后 GNSS epoch 接收时间 (用于新鲜度判断)
  }
}
