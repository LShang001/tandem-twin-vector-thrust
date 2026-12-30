/**
 * @file fs_s05_case.h
 * @module 测试/共轴机载制导串口
 * @brief 仅宿主桥。用真实启动代码、串口解析器和控制任务，标准输入输出代替 USB 及伴随机。
 * @details 每次 10 ms，输入为按长度分开的接收机、定位、机载、调试字节。
 * @frame FRD、NED @units µs、ms、字节 @ref VER-014
 */
#pragma once
#include "communication.h"
#include "flight_control.h"
#include "math_utils.h"

static int s05Host() {
#ifdef _WIN32
  _setmode(_fileno(stdin),_O_BINARY);
  _setmode(_fileno(stdout),_O_BINARY);
#endif
  run_mode::requested=run_mode::RunMode::Flight;
  primeImuRegisters();
  g_sil_delay_hook=&delayHook;
  setup();
  stepMs(50);
  for (;;) {
    uint16_t sizes[4]{};
    const size_t n=std::fread(sizes,1,sizeof(sizes),stdin);
    if (!n && std::feof(stdin)) return 0;
    if (n!=sizeof(sizes)) return 2;
    Serial5.silClearTx(); Serial8.silClearTx(); Serial1.silClearTx();
    for (unsigned i=0; i<4; ++i) {
      uint8_t buf[512];
      if (sizes[i]>sizeof(buf) || std::fread(buf,1,sizes[i],stdin)!=sizes[i]) return 3;
      auto &uart=i==0 ? Serial1 : i==1 ? Serial4 : i==2 ? Serial5 : Serial8;
      if (sizes[i]) uart.feed(buf,sizes[i]);
    }
    // 量化噪声 ±1 LSB，避免把理想常量当作 0.5 s 不变的冻结 IMU。保留真实冻结保护。
    const uint16_t y=(millis()/10u)%2 ? 4097 : 4095;
    SPI.silSetReg(0x21,uint8_t(y>>8)); SPI.silSetReg(0x22,uint8_t(y));
    for (int tick=0;tick<64;++tick) { advanceQ4(625);loop(); }
    const uint32_t result[]={uint32_t(Serial5.silTxLen()),uint32_t(Serial8.silTxLen()),
        g_onboard_link_proto,uint32_t(g_current_flight_mode),uint32_t(g_is_unlocked),
        pinIgnition,g_guidance_rx_frames,g_guidance_rx_bad,uint32_t(last_guidance_command_millis),
        uint32_t(nav_system_initialized),uint32_t(g_heading_hold_allowed),uint32_t(g_ekf_converged)};
    std::fwrite(result,1,sizeof(result),stdout);
    // 宿主夹具专有旁路。核对引脚占空比、原始日志和百分比三个独立读点，不能更改 UART5 帧。
    const auto &pwm=pwmLogOutputs();
    const float motors[]={pwm.ch3,pwm.ch4,ch3_output,ch4_output};
    std::fwrite(motorDuty,1,sizeof(motorDuty),stdout);
    std::fwrite(motors,1,sizeof(motors),stdout);
    std::fwrite(Serial5.silTxBuf(),1,Serial5.silTxLen(),stdout);
    std::fwrite(Serial8.silTxBuf(),1,Serial8.silTxLen(),stdout);
    if (std::fflush(stdout)) return 4;
  }
}
