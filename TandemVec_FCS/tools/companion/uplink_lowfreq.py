"""低频上行测试：10 Hz 发 20 帧，验证丢帧是速率问题还是物理层问题。

@file    uplink_lowfreq.py
@module  工具/链路测试
@brief   低频上行测试：10 Hz 发 20 帧，判定丢帧属速率问题还是物理层问题
@details 输入/处理/输出见正文；本文件只做链路与协议层验证
@frame   N/A（链路/协议层，不解算姿态/位置）
@units   Hz、帧、百分比（按正文）
@note    仅用于断动力、飞控上锁的 S05 台架。以 DBG onboard 中 obs 的增量核对 20 个 0xAB。
如果计数异常，还须检查复用、积压与字节流，不能单独据此判定硬件故障。
"""

import sys
import time

import serial
from onboard_link import pack_s05_up

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM11"
BAUD = int(sys.argv[2]) if len(sys.argv) > 2 else 921600
N = 20
PERIOD = 0.100


def main():
    s = serial.Serial(PORT, BAUD, timeout=0.2)
    t_start = time.time()
    try:
        time.sleep(0.3)
        sent = 0
        for i in range(N):
            # 诊断回显：U=0.1 m/s² 恒定，E/N=0，便于在飞控侧区分
            s.write(pack_s05_up(0.1, 0.0, 0.0, echo=True))
            s.flush()
            sent += 1
            time.sleep(PERIOD)
        dt = time.time() - t_start
        print(f"[lowfreq] sent={sent} frames in {dt:.1f}s = {sent / dt:.1f} Hz")
        print(f"[lowfreq] expected S05 obs to grow by {sent}")
        return 0
    finally:
        s.close()


if __name__ == "__main__":
    sys.exit(main())
