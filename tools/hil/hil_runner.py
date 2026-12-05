#!/usr/bin/env python3
"""
@file    hil_runner.py
@brief   HIL 台架主程序：Serial8 注入 IMU、回读执行器与状态
@module  tools/hil/hil-runner

链路（与固件 hil_link.h 对应）：
    电脑 --AA55/01 IMU--> 飞控（200Hz 注入）
    电脑 <--AA55/81 状态-- 飞控（50Hz 回传）

用法：
    # 开环：注入静止姿态，验证链路通、飞控认得数据
    py -3.12 tools/hil/hil_runner.py --port COM10 --mode openloop --seconds 10

    # 闭环：接 plant，看定高是否收敛
    py -3.12 tools/hil/hil_runner.py --port COM10 --mode closedloop --seconds 20

设计取舍：
- 串口 4 Mbaud：上行 30B@200Hz = 6 KB/s、下行 46B@50Hz = 2.3 KB/s，
  合计 8.3 KB/s，占 4M 的 2%，余量足够。
- 只写 Serial8，Serial4 全程不碰（用户约束：Serial4 接真实设备）。
- plant 默认用简化刚体模型；要精确对标可用 --plant fw_sil 走 C++ 移植版（后续）。
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

# 允许从 tools/hil 直接运行
sys.path.insert(0, str(Path(__file__).resolve().parent))

import hil_proto  # noqa: E402

# ------------------------------------------------------------------ plant
G = 9.80665


class RigidBodyPlant:
    """极简六自由度刚体，够验证闭环，不追求与 fw_sil 逐位一致。

    参数取自 models/aircraft-model.json 的纵列双发配置：
      m=0.7 kg、力臂 0.315 m、单桨最大 13.75 N、摆角限 ±15°。
    这只用于台架闭环，不外推实飞。
    """

    def __init__(self, mass=0.7, arm=0.315, max_thrust=13.75, vane_gain=0.26):
        self.m = mass
        self.arm = arm
        self.max_thrust = max_thrust
        self.vane_gain = vane_gain  # 每度摆角产生的侧向力系数（近似）
        # 状态：位置 NED（向下为正）、速度、四元数（w,x,y,z）
        self.pos = [0.0, 0.0, 0.0]
        self.vel = [0.0, 0.0, 0.0]
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.omega = [0.0, 0.0, 0.0]  # 机体系 rad/s

    def _rot_body_to_ned(self, v):
        w, x, y, z = self.q
        # 旋转矩阵 R
        r00 = 1 - 2 * (y * y + z * z)
        r01 = 2 * (x * y - w * z)
        r02 = 2 * (x * z + w * y)
        r10 = 2 * (x * y + w * z)
        r11 = 1 - 2 * (x * x + z * z)
        r12 = 2 * (y * z - w * x)
        r20 = 2 * (x * z - w * y)
        r21 = 2 * (y * z + w * x)
        r22 = 1 - 2 * (x * x + y * y)
        return [
            r00 * v[0] + r01 * v[1] + r02 * v[2],
            r10 * v[0] + r11 * v[1] + r12 * v[2],
            r20 * v[0] + r21 * v[1] + r22 * v[2],
        ]

    def _qdot(self, q, omega):
        w, x, y, z = q
        p, qq, r = omega
        return [
            0.5 * (-x * p - y * qq - z * r),
            0.5 * (w * p + y * r - z * qq),
            0.5 * (w * qq - x * r + z * p),
            0.5 * (w * r + x * qq - y * p),
        ]

    def step(self, status: hil_proto.StatusFrame, dt: float):
        """按飞控回传的执行器状态推进一步。"""
        # 推力（两个电机平均，%→N）
        thrust = (status.mot_front_pct + status.mot_rear_pct) / 2.0 / 100.0 * self.max_thrust
        # 摆角产生的侧向力（近似线性）
        fx = status.tvc_front_deg * self.vane_gain
        fy = status.tvc_rear_deg * self.vane_gain
        # 机体系受力：推力沿 -z（向上），侧向力在 x/y
        f_body = [fx, fy, -thrust]
        f_ned = self._rot_body_to_ned(f_body)
        # 重力
        a_ned = [f_ned[0] / self.m, f_ned[1] / self.m, f_ned[2] / self.m + G]

        # 角加速度（摆角产生力矩，近似）
        alpha = [
            status.tvc_front_deg * 0.02,
            status.tvc_rear_deg * 0.02,
            status.dw * 0.5,
        ]
        self.omega = [self.omega[i] + alpha[i] * dt for i in range(3)]

        # 积分（半隐式）
        for i in range(3):
            self.vel[i] += a_ned[i] * dt
            self.pos[i] += self.vel[i] * dt
        dq = self._qdot(self.q, self.omega)
        self.q = [self.q[i] + dq[i] * dt for i in range(4)]
        n = math.sqrt(sum(v * v for v in self.q))
        self.q = [v / n for v in self.q]
        return self.sensors()

    def sensors(self):
        """给出机体系 IMU 读数（含重力比力的反作用）。"""
        # 比力 = 加速度 - 重力，再转到机体系
        acc_ned = [
            (self.vel[0] - getattr(self, "_v0", [0, 0, 0])[0]) / 0.005,
            0.0,
            0.0,
        ]
        # 简化：直接用姿态把重力投到机体系（静止时 accel≈(0,0,-g)）
        w, x, y, z = self.q
        r00 = 1 - 2 * (y * y + z * z)
        r01 = 2 * (x * y - w * z)
        r02 = 2 * (x * z + w * y)
        r10 = 2 * (x * y + w * z)
        r11 = 1 - 2 * (x * x + z * z)
        r12 = 2 * (y * z - w * x)
        r20 = 2 * (x * z - w * y)
        r21 = 2 * (y * z + w * x)
        r22 = 1 - 2 * (x * x + y * y)
        # R^T * (0,0,g) 给出机体系里的重力分量
        g_body = [r02 * G, r12 * G, r22 * G]
        # 静止悬停时推力抵消重力，比力读数接近 (0,0,-g)
        return self.omega, g_body


# ------------------------------------------------------------------ runner
class HilRunner:
    def __init__(self, port: str, baud: int = 4000000):
        self.port = port
        self.baud = baud
        self.ser = None
        self.parser = hil_proto.DownParser()
        self.sent = 0
        self.recv = 0

    def open(self, timeout: float = 5.0):
        import serial
        self.ser = serial.Serial(self.port, self.baud, timeout=0.02, write_timeout=0.05)
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        # 进入 HIL 模式
        self.ser.write(b"\r\nhil on\r\n")
        time.sleep(0.5)
        raw = self.ser.read(4096)
        ok = b"HIL ON" in raw
        print(f"  HIL 模式: {'已进入' if ok else '未确认'}（收到 {len(raw)} B）")
        if not ok:
            print(f"  回显: {raw[:200]!r}")
        return ok

    def step(self, gyro, accel):
        """发一帧 IMU，收一帧状态（非阻塞，返回最新状态或 None）。"""
        self.ser.write(hil_proto.build_up_imu(gyro, accel))
        self.sent += 1
        chunks = self.ser.read(max(1, self.ser.in_waiting))
        frames = self.parser.feed(chunks) if chunks else []
        if frames:
            self.recv += len(frames)
            return frames[-1]
        return None

    def close(self):
        if self.ser:
            try:
                self.ser.write(b"\r\nhil off\r\n")
                time.sleep(0.2)
            except Exception:
                pass
            self.ser.close()
            self.ser = None

    def stats(self):
        return {
            "sent": self.sent,
            "recv": self.recv,
            "crc_err": self.parser.crc_errors,
            "dropped": self.parser.dropped_bytes,
        }


def main(argv):
    ap = argparse.ArgumentParser(description="HIL 台架（Serial8 注入）")
    ap.add_argument("--port", default="AUTO", help="COM 口，AUTO 自动找")
    ap.add_argument("--baud", type=int, default=4000000)
    ap.add_argument("--mode", choices=["openloop", "closedloop"], default="openloop")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--rate", type=float, default=200.0, help="注入频率 Hz")
    args = ap.parse_args(argv)

    port = args.port
    if port.upper() == "AUTO":
        import serial.tools.list_ports
        cands = [p.device for p in serial.tools.list_ports.comports()]
        if not cands:
            print("找不到串口")
            return 1
        print(f"可用串口: {cands}")
        port = cands[0]

    print(f"HIL 台架 {args.mode}，{port} @ {args.baud}，{args.seconds}s，{args.rate}Hz")
    r = HilRunner(port, args.baud)
    if not r.open():
        print("进入 HIL 模式失败，退出")
        return 1

    plant = RigidBodyPlant() if args.mode == "closedloop" else None
    dt = 1.0 / args.rate
    t0 = time.time()
    last = t0
    last_status = None
    frames = 0
    gyro = (0.0, 0.0, 0.0)
    accel = (0.0, 0.0, -G)  # 静止：机体系比力约 (0,0,-g)

    try:
        while time.time() - t0 < args.seconds:
            now = time.time()
            if now - last < dt:
                continue
            step_dt = now - last
            last = now
            st = r.step(gyro, accel)
            if st is not None:
                last_status = st
                frames += 1
                if plant is not None:
                    gyro, accel = plant.step(st, step_dt)
                if frames % int(args.rate) == 0:
                    print(
                        f"  t={now - t0:5.1f}s  vaneF={st.tvc_front_deg:+6.2f} "
                        f"vaneR={st.tvc_rear_deg:+6.2f} motF={st.mot_front_pct:5.1f}% "
                        f"motR={st.mot_rear_pct:5.1f}% alt={st.height_m:6.2f}m "
                        f"roll={math.degrees(st.roll_rad):+6.2f}° "
                        f"pitch={math.degrees(st.pitch_rad):+6.2f}°"
                    )
    finally:
        s = r.stats()
        r.close()

    print(f"\n统计: 发 {s['sent']} 帧、收 {s['recv']} 帧、"
          f"CRC 错 {s['crc_err']}、丢弃字节 {s['dropped']}")
    if last_status is None:
        print("未收到任何状态帧——检查接线/波特率/是否真进了 HIL 模式")
        return 1
    print("链路通。" if s["crc_err"] == 0 else "链路通但存在 CRC 错，检查波特率与线缆。")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
