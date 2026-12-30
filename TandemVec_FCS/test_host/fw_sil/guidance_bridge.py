#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""@file    guidance_bridge.py
@module  测试/宿主机
@brief   制导算法（SOCP 轨迹规划 + 跟踪）与飞控 SIL 的 UDP 联合仿真桥
@details 状态上行 0xAA + 18×float + 3×double + 0x55（98 B：auto/fire/t/pn/pe/pu/vn/ve/vu/
         roll/pitch/yaw/gx/gy/gz/acc_u/acc_e/acc_n），指令下行 0xAA + 3×float(U,E,N)
         + 0x55（14 B），与飞控 Serial5 私有帧一致；t≥tf 后把前馈归零只留 PD，
         避免 kp·Δr=a_ff 的假平衡。CSV 供 check_socp_joint.py 判定。
@frame   NED（上行状态的位置/速度/姿态）
@units   m、m/s、deg、s

协议（与飞控 Serial5 私有帧一致）：
  状态上行（SIL → 本脚本）：0xAA + 18×float + 3×double + 0x55（98 B）
      [0]auto [1]fire [2]t [3]pn [4]pe [5]pu(Up+) [6]vn [7]ve [8]vu
      [9]roll [10]pitch [11]yaw [12]gx [13]gy [14]gz [15]acc_u [16]acc_e [17]acc_n
  指令下行（本脚本 → SIL）：0xAA + 3×float(U,E,N) + 0x55（14 B）

用法：
  py guidance_bridge.py --gnc-dir "D:/电火箭制导控制/vtvl-gnc/latte-panda/tests" \
      --target 10 3 0 --duration 60 --out tmp/guidance_joint.csv

终端前馈：SOCP 只约束终端 jerk（a_N=a_{N-1}），不保证 a_N=g；t>tf 若继续用
规划末端 app_acc 当前馈，会形成 kp·Δr=a_ff 的假平衡（实测停在 1.21 m）。
本脚本在 t>=tf 后把前馈归零，只留 PD，详见
docs/04-数学建模/代码理论核查/SOCP制导联合仿真-2026-11-03.md。

"""
import argparse
import math
import os
from pathlib import Path
import socket
import struct
import sys
import time

import numpy as np


def observation(state, r_ref, v_ref, planner, tracker):
    """@brief 从本次 SIL 上行状态和同拍参考量构造独立的显示帧。
    @formula [N,E,D] = [r[2],r[1],-r[0]]，上行机体角由弧度转度。
    @ref MOD-002 §0、fw_sil_guidance_main.cpp::send_state
    """
    def ned(uen):
        return [float(uen[2]), float(uen[1]), -float(uen[0])]

    return {'t': state['t'], 'vehicle': 'tandem', 'plant': 'external',
            'planner': planner, 'tracker': tracker,
            'truth': {'p': ned(state['r']), 'v': ned(state['v']),
                      'rpy': [math.degrees(x) for x in state['att']]},
            'reference': {'p': ned(r_ref), 'v': ned(v_ref)}}


def load_gnc(gnc_dir):
    sys.path.insert(0, gnc_dir)
    import vtvl_sim  # noqa: E402

    return vtvl_sim


class Bridge:
    def __init__(self, gnc, rx_port, tx_port, target, kp=1.2, kd=0.9,
                 planner_kind="pd", minsnap_path="circle", use_ff=True, tracker="pd"):
        self.gs = gnc
        self.planner_kind = planner_kind
        self.minsnap_path = minsnap_path
        self.use_ff = use_ff
        self.tracker = tracker
        self.mpc = None
        if tracker == "mpc":
            import mpc_tracker
            self.mpc = mpc_tracker.MPCTracker()
        # 无外部规划器时用标准重力常量作前馈（PD 回落）；有规划器时取其 g0。
        self.g0 = gnc.g0 if gnc is not None else 9.80665
        self.target = np.asarray(target, dtype=float)  # [up, east, north]
        self.kp, self.kd = kp, kd

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", rx_port))
        self.sock.settimeout(0.5)
        self.dst = ("127.0.0.1", tx_port)

        self.plan = None
        self.t0 = None
        self.last_cmd_t = -1.0
        self.rows = []
        self.frames = 0
        self.cmds = 0
        # 指令中断注入状态（--drop A:B）
        self.drop = None            # (t0, t1) SIL 时间窗；None=不注入
        self.drop_active = False
        self.drop_resumes = 0

    # ---------- 协议 ----------
    def recv_state(self):
        try:
            data, _ = self.sock.recvfrom(256)
        except socket.timeout:
            return None
        if len(data) != 98 or data[0] != 0xAA or data[97] != 0x55:
            return None
        f = struct.unpack("<18f3d", data[1:97])
        return {
            "auto": f[0], "fire": f[1], "t": f[2],
            "r": np.array([f[5], f[4], f[3]], dtype=float),   # [up, east, north]
            "v": np.array([f[8], f[7], f[6]], dtype=float),
            "att": (f[9], f[10], f[11]),
            "gyro": (f[12], f[13], f[14]),
            "acc": (f[15], f[16], f[17]),
        }

    def send_cmd(self, acc_u, acc_e, acc_n):
        frame = b"\xaa" + struct.pack("<3f", acc_u, acc_e, acc_n) + b"\x55"
        self.sock.sendto(frame, self.dst)
        self.cmds += 1

    # ---------- 制导 ----------
    def plan_once(self, state):
        # minimum-snap 多航点动态轨迹（圆/8字/方形），前馈+PD 跟踪。
        if self.planner_kind == "minsnap":
            import minsnap_planner
            wp, st = minsnap_planner.PATHS[self.minsnap_path]()
            self.plan = minsnap_planner.make_plan(wp, st, g0=self.g0)
            self.t_plan_t0 = state["t"]
            print(f"[bridge] minsnap path={self.minsnap_path} "
                  f"段数={len(st)} tf={self.plan['tf']:.1f}s")
            return True
        # 无外部规划器（gnc=None）：直接悬停到目标点，只验证 GUIDED 链路代码通，
        # 不验证 SOCP。自动回归用这条，不依赖项目外的 vtvl_sim.py。
        if self.gs is None:
            self.plan = {"time": np.array([0.0, 1.0]),
                         "position": np.tile(self.target, (2, 1)),
                         "velocity": np.zeros((2, 3)),
                         "app_acc": np.tile([self.g0, 0.0, 0.0], (2, 1))}
            self.t_plan_t0 = state["t"]
            print(f"[bridge] no planner: direct PD to {self.target}")
            return True
        r_i = np.clip(state["r"], -50, 50)
        v_i = np.clip(state["v"], -5, 5)
        if r_i[0] < 0.5:
            # 制导侧规划器位置下限 -0.5 m；还没爬升到 0.5 m 以上时先不规划
            return False
        self.t_plan_t0 = state["t"]
        # 自由终端时间搜索（二分）在部分初始状态下单次可达数十秒，会拖死实时闭环；
        # 这里改为「按距离/速度给候选 t_f，逐个求解取第一个可行解」，单次约 0.13 s。
        dist = float(np.linalg.norm(self.target - r_i))
        v_mag = float(np.linalg.norm(v_i))
        base = max(3.0, (dist + 0.5 * v_mag) / 2.5)
        plan = None
        for tf in (base, base * 1.4, base * 2.0, 4.0, 6.0, 8.0, 12.0):
            tf = float(np.clip(tf, 2.0, 20.0))
            plan = self.gs.solve_trajplan(r_i, v_i, self.target, np.zeros(3),
                                          t_i=0.0, t_f=tf)
            if plan is not None:
                break
        if plan is None:
            print("[bridge] trajplan FAILED (all candidate t_f infeasible)")
            return False
        self.plan = plan
        print(f"[bridge] trajplan OK tf={plan['tf']:.2f}s "
              f"f_opt={plan.get('f_opt', float('nan')):.4f} "
              f"from r={np.round(r_i, 2)} v={np.round(v_i, 2)} to {self.target}")
        return True

    def command(self, state):
        if self.plan is None:
            return None
        t_rel = state["t"] - self.t_plan_t0 if hasattr(self, "t_plan_t0") else 0.0
        times = self.plan["time"]
        idx = int(np.searchsorted(times, t_rel))
        idx = min(max(idx, 0), len(times) - 1)
        r_ref = self.plan["position"][idx]
        v_ref = self.plan["velocity"][idx]
        # SOCP 只约束终端 jerk（a_N=a_{N-1}），不约束 a_N=g；实测规划末端
        # app_acc=11.24（悬停应为 9.79），t>tf 继续用它作前馈会形成
        # kp*Δr=a_ff 的假平衡（SIL 实测停在 1.21 m）。规划结束后前馈归零，
        # 只留位置/速度反馈把终端误差拉回 0。
        if t_rel >= float(times[-1]) or not self.use_ff:
            a_ff = np.zeros(3)
        else:
            a_ff = self.plan["app_acc"][idx] - np.array([self.g0, 0.0, 0.0])

        r_err = r_ref - state["r"]
        v_err = v_ref - state["v"]
        if self.tracker == "mpc" and self.mpc is not None:
            import mpc_tracker
            self.plan["g0"] = self.g0
            a_cmd = mpc_tracker.command(self.mpc, self.plan, t_rel, state["r"], state["v"])
        else:
            a_cmd = a_ff + self.kp * r_err + self.kd * v_err

        # 水平/垂直限幅（与制导侧 ±1 m/s² 保守量级一致，可调）
        a_cmd = np.clip(a_cmd, -6.0, 6.0)
        return a_cmd, r_ref, v_ref, float(t_rel)

    def run(self, duration, out_csv, observer=None):
        t_start = time.time()
        while time.time() - t_start < duration:
            state = self.recv_state()
            if state is None:
                continue
            self.frames += 1

            if self.plan is None:
                if self.plan_once(state):
                    self.t_plan_t0 = state["t"]
                else:
                    continue

            # 指令中断注入：在 SIL 时间 [drop_a, drop_b) 内停发。
            # 固件 GUIDED 超时 500 ms 应回 MANUAL；恢复发指令后应回 GUIDED。
            # 这里按 SIL 时间（state["t"]）而不是墙钟判，保证与飞控时钟对齐。
            t_sil = state["t"]
            if self.drop is not None and self.drop[0] <= t_sil < self.drop[1]:
                self.drop_active = True
                continue
            if self.drop_active:
                self.drop_active = False
                self.drop_resumes += 1

            now = time.time()
            if self.plan is not None and (now - self.last_cmd_t) >= 0.02:
                self.last_cmd_t = now
                res = self.command(state)
                if res is not None:
                    a_cmd, r_ref, v_ref, t_rel = res
                    self.send_cmd(a_cmd[0], a_cmd[1], a_cmd[2])
                    self.rows.append([
                        state["t"], t_rel,
                        state["r"][0], state["r"][1], state["r"][2],
                        state["v"][0], state["v"][1], state["v"][2],
                        r_ref[0], r_ref[1], r_ref[2],
                        a_cmd[0], a_cmd[1], a_cmd[2],
                    ])
                    if observer is not None:
                        observer.publish(observation(state, r_ref, v_ref, self.planner_kind, self.tracker))

        os.makedirs(os.path.dirname(out_csv) or ".", exist_ok=True)
        with open(out_csv, "w", encoding="utf-8") as fh:
            fh.write("t_sil,t_rel,r_up,r_e,r_n,v_up,v_e,v_n,"
                     "rref_up,rref_e,rref_n,a_up,a_e,a_n\n")
            for row in self.rows:
                fh.write(",".join(f"{v:.6f}" for v in row) + "\n")
        print(f"[bridge] frames={self.frames} cmds={self.cmds} rows={len(self.rows)}")
        print(f"[bridge] log -> {out_csv}")
        if self.rows:
            last = self.rows[-1]
            print(f"[bridge] final pos = ({last[2]:.2f}, {last[3]:.2f}, {last[4]:.2f}) "
                  f"target = {self.target}")
        # 机器可读汇总（run_guidance_acceptance.sh 解析这一行）
        last = self.rows[-1] if self.rows else [0]*14
        err = float(np.linalg.norm(np.array(last[2:5]) - self.target))
        print(f"[bridge-summary] final_err={err:.4f} frames={self.frames} "
              f"cmds={self.cmds} drop_resumes={self.drop_resumes}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gnc-dir", default=None,
                    help="vtvl_sim.py 所在目录；不给则走纯 PD 悬停（自动回归用）")
    ap.add_argument("--rx-port", type=int, default=7002, help="SIL 回传状态的端口")
    ap.add_argument("--tx-port", type=int, default=7001, help="发给 SIL 指令的端口")
    ap.add_argument("--target", type=float, nargs=3, default=[10.0, 3.0, 0.0],
                    metavar=("UP", "EAST", "NORTH"))
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--kp", type=float, default=1.2)
    ap.add_argument("--kd", type=float, default=0.9)
    ap.add_argument("--drop", type=float, nargs=2, default=None, metavar=("T0", "T1"),
                    help="SIL 时间 [T0,T1) 内停发指令，验证固件 GUIDED 超时保护")
    ap.add_argument("--planner", default="auto", choices=["auto", "pd", "socp", "minsnap"],
                    help="auto=有 --gnc-dir 走 SOCP 否则 PD；minsnap=多航点动态轨迹")
    ap.add_argument("--path", default="circle", choices=["circle", "figure8", "square"],
                    help="minsnap 航路模板")
    ap.add_argument("--no-ff", action="store_true",
                    help="关闭加速度前馈（对照实验：纯 PD 跟踪动态轨迹的滞后）")
    ap.add_argument("--tracker", default="pd", choices=["pd", "mpc"],
                    help="跟踪律：pd=前馈+PD；mpc=线性模型预测跟踪")
    ap.add_argument("--out", default="tmp/guidance_joint.csv")
    ap.add_argument("--linkhub", help="可选，把同拍参考和 SIL 真值送到本机 LinkHub 外部仿真页，填写 HTTP 根地址")
    a = ap.parse_args()

    gnc = load_gnc(a.gnc_dir) if a.gnc_dir else None
    kind = a.planner
    if kind == "auto":
        kind = "socp" if gnc else "pd"
    if kind == "socp" and gnc is None:
        print("[bridge] --planner socp 需要 --gnc-dir", file=sys.stderr)
        return 2
    br = Bridge(gnc, a.rx_port, a.tx_port, a.target, kp=a.kp, kd=a.kd,
                planner_kind=kind, minsnap_path=a.path, use_ff=not a.no_ff,
                tracker=a.tracker)
    br.drop = a.drop
    print(f"[bridge] listening 127.0.0.1:{a.rx_port}, sending to :{a.tx_port}, "
          f"target={a.target} planner={kind}"
          + (f" path={a.path}" if kind == "minsnap" else "")
          + (f" drop={a.drop}" if a.drop else ""))
    stream = None
    if a.linkhub:
        sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'tools' / 'hil'))
        from linkhub_stream import LinkHubStream
        stream = LinkHubStream(a.linkhub, source='external')
        stream.start()
    try:
        br.run(a.duration, a.out, stream)
    finally:
        if stream:
            stream.close()
            print(f'[linkhub] delivered={stream.delivered}')


if __name__ == "__main__":
    main()
