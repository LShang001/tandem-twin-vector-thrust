#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""@file    mpc_tracker.py
@module  测试/宿主机（高级轨迹跟踪）
@brief   线性模型预测跟踪控制（双积分模型、滚动时域、加速度箱约束）+ 离线自测
@details 状态 x=[p,v]（6 维），输入 u=a（3 维），离散双积分 p'=v、v'=u。
         滚动时域 N 步，代价=位置/速度跟踪误差 + 加速度偏离参考，箱约束 |u|≤a_max
         按固件倾角权限设水平上限。condensed QP：J=0.5·UᵀHU+fU，H 常数预计算，
         f 随当前状态/参考更新，scipy L-BFGS-B 解析梯度求解，取首步 u 下发。
         相比前馈+PD，MPC 显式 anticipates 参考并处理加速度约束。
@frame   [up,east,north]，与 bridge 一致
@units   m、m/s、m/s²、s
@ref     Rawlings & Mayne, "Model Predictive Control: Theory and Design", Nob Hill
         Publishing 2009；双积分轨迹跟踪的线性 MPC 为业界惯例形式。

用法：
    py -3.12 mpc_tracker.py --selftest   # 离线闭环自测（理想双积分跟踪圆轨迹）
"""
import argparse
import sys

import numpy as np
from scipy.optimize import minimize


class MPCTracker:
    def __init__(self, dt=0.1, N=15, qp=20.0, qv=4.0, ru=0.3,
                 a_max=(6.0, 2.0, 2.0)):
        self.dt, self.N = dt, N
        self.qp, self.qv, self.ru = qp, qv, ru
        self.a_max = np.asarray(a_max, dtype=float)
        n = 6
        # 离散双积分
        A = np.eye(n); A[0:3, 3:6] = np.eye(3) * dt
        B = np.zeros((n, 3)); B[0:3] = np.eye(3) * dt * dt / 2; B[3:6] = np.eye(3) * dt
        # 预测矩阵：堆叠 k=1..N 的 [p;v]
        Phi = np.zeros((6 * N, 6)); Gam = np.zeros((6 * N, 3 * N))
        Ak = np.eye(n)
        for k in range(1, N + 1):
            Ak = Ak @ A
            Phi[6 * (k - 1):6 * k] = Ak
            for j in range(k):
                Aj = np.linalg.matrix_power(A, k - 1 - j)
                Gam[6 * (k - 1):6 * k, 3 * j:3 * j + 3] = Aj @ B
        self.Gp = np.vstack([Gam[6 * k:6 * k + 3] for k in range(N)])
        self.Gv = np.vstack([Gam[6 * k + 3:6 * k + 6] for k in range(N)])
        self.Phip = np.vstack([Phi[6 * k:6 * k + 3] for k in range(N)])
        self.Phiv = np.vstack([Phi[6 * k + 3:6 * k + 6] for k in range(N)])
        self.H = 2 * (qp * self.Gp.T @ self.Gp + qv * self.Gv.T @ self.Gv + ru * np.eye(3 * N))
        self.bounds = [(-self.a_max[i % 3], self.a_max[i % 3]) for i in range(3 * N)]

    def solve(self, x0, pref, vref, aref):
        """x0=[p,v](6,)；pref/vref/aref (N,3) 未来参考。返回首步 a_cmd(3,)。"""
        ep = self.Phip @ x0 - pref.reshape(-1)
        ev = self.Phiv @ x0 - vref.reshape(-1)
        f = 2 * (self.qp * self.Gp.T @ ep + self.qv * self.Gv.T @ ev - self.ru * aref.reshape(-1))
        U0 = np.clip(aref.reshape(-1), -np.tile(self.a_max, self.N), np.tile(self.a_max, self.N))
        res = minimize(lambda U: 0.5 * U @ self.H @ U + f @ U, U0,
                       jac=lambda U: self.H @ U + f, method="L-BFGS-B",
                       bounds=self.bounds, options={"maxiter": 60, "ftol": 1e-8})
        return res.x[:3]


def _ref_at(plan, t):
    """在 plan 采样数组上插值取 (p,v,a_net) 于时刻 t。"""
    ts = plan["time"]
    p = np.array([np.interp(t, ts, plan["position"][:, i]) for i in range(3)])
    v = np.array([np.interp(t, ts, plan["velocity"][:, i]) for i in range(3)])
    a = np.array([np.interp(t, ts, plan["app_acc"][:, i]) for i in range(3)])
    a[0] -= plan.get("g0", 9.80665)
    return p, v, a


def command(mpc, plan, t_rel, r, v):
    """滚动时域：取未来 N 步参考，解 QP 返回首步加速度。"""
    N, dt = mpc.N, mpc.dt
    pref = np.zeros((N, 3)); vref = np.zeros((N, 3)); aref = np.zeros((N, 3))
    for k in range(1, N + 1):
        p, vv, a = _ref_at(plan, t_rel + k * dt)
        pref[k - 1], vref[k - 1], aref[k - 1] = p, vv, a
    x0 = np.concatenate([r, v])
    return mpc.solve(x0, pref, vref, aref)


def selftest():
    import minsnap_planner
    wp, st = minsnap_planner.circle_waypoints()
    plan = minsnap_planner.make_plan(wp, st)
    plan["g0"] = 9.80665
    mpc = MPCTracker()
    # 理想双积分闭环（无固件内环滞后），验证 MPC 本身跟踪能力
    dt = 0.02
    r = wp[0].copy(); v = np.zeros(3)
    errs = []
    t = 0.0
    while t < plan["tf"]:
        a = command(mpc, plan, t, r, v)
        v = v + a * dt
        r = r + v * dt
        pref, _, _ = _ref_at(plan, t)
        errs.append(np.linalg.norm(r - pref))
        t += dt
    rms = float(np.sqrt(np.mean(np.array(errs) ** 2)))
    mx = float(np.max(errs))
    ok = rms < 0.15
    print(f"[selftest] MPC 理想双积分跟踪圆 RMS={rms:.4f} max={mx:.4f} {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    sys.exit(selftest() if a.selftest else 0)
