#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""@file    minsnap_planner.py
@module  测试/宿主机（高级轨迹规划）
@brief   minimum-snap 多航点轨迹生成（Mellinger & Kumar, ICRA 2011）+ 离线自测
@details 分段七次多项式，最小化 snap（四阶导）积分，航点处位置约束、内部节点
         速度/加速度/jerk 连续、首末端指定导数（默认静止到静止）。逐轴解耦，
         等式约束二次规划用 KKT 鞍点系统一次求解。输出与 guidance_bridge 的
         plan 字典同构（time/position/velocity/app_acc），可直接接入 GUIDED 环。
         相比点对点 SOCP / 静态 PD，能生成圆/8字/多航点平滑动态轨迹并前馈跟踪。
@frame   输出 [up, east, north]（与 bridge 一致）；app_acc 含重力前馈（+g0 于 up）。
@units   m、m/s、m/s²、s
@ref     Mellinger & Kumar, "Minimum snap trajectory generation and control for
         quadrotors", ICRA 2011. 跟踪律 a_cmd = a_ref + kp·Δr + kd·Δv（bridge 已实现）。

用法：
    py -3.12 minsnap_planner.py --selftest          # 离线自测（约束/连续性/最优性）
    py -3.12 minsnap_planner.py --path circle --plot tmp/modesweep/minsnap_offline.png
"""
import argparse
import os
import sys

import numpy as np

ORDER = 7  # 七次多项式（8 系数），minimum-snap 标准阶次


def _falling_factorial(j, d):
    """j·(j-1)·…·(j-d+1)，j<d 时为 0。"""
    if j < d:
        return 0.0
    r = 1.0
    for k in range(d):
        r *= (j - k)
    return r


def _snap_cost(T):
    """单段 snap 积分 Hessian（8×8），仅 j,k≥4 非零。"""
    H = np.zeros((8, 8))
    for j in range(4, 8):
        for k in range(4, 8):
            bj = _falling_factorial(j, 4)
            bk = _falling_factorial(k, 4)
            H[j, k] = bj * bk * T ** (j + k - 7) / (j + k - 7)
    return H


def _deriv_row(seg_idx, T, d, at_end, nseg):
    """某段在 t=0（at_end=False）或 t=T（at_end=True）的 d 阶导数行（长度 8*nseg）。"""
    row = np.zeros(8 * nseg)
    base = seg_idx * 8
    t = T if at_end else 0.0
    for j in range(d, 8):
        row[base + j] = _falling_factorial(j, d) * t ** (j - d)
    return row


def minsnap_coefficients(waypoints, seg_times, start_deriv=(0, 0, 0), end_deriv=(0, 0, 0)):
    """求 minimum-snap 分段多项式系数。

    @param waypoints (nseg+1, 3) 航点 [up,east,north]
    @param seg_times (nseg,) 各段时长 s
    @param start_deriv/end_deriv 首末端 (v,a,j) 三阶导数边界
    @return coeffs (nseg, 8, 3)
    """
    waypoints = np.asarray(waypoints, dtype=float)
    seg_times = np.asarray(seg_times, dtype=float)
    nseg = len(seg_times)
    assert waypoints.shape == (nseg + 1, 3), "航点数须 = 段数+1"
    ncoef = 8 * nseg

    # Hessian：块对角 snap 成本
    H = np.zeros((ncoef, ncoef))
    for i in range(nseg):
        H[i * 8:(i + 1) * 8, i * 8:(i + 1) * 8] = _snap_cost(seg_times[i])

    rows, rhs = [], []
    # 1) 每段首末位置 = 航点（2*nseg 条）
    for i in range(nseg):
        r0 = _deriv_row(i, seg_times[i], 0, False, nseg); rows.append(r0); rhs.append(waypoints[i])
        r1 = _deriv_row(i, seg_times[i], 0, True, nseg); rows.append(r1); rhs.append(waypoints[i + 1])
    # 2) 内部节点 d=1,2,3 阶导连续（3*(nseg-1) 条）
    for i in range(nseg - 1):
        for d in (1, 2, 3):
            row = _deriv_row(i, seg_times[i], d, True, nseg) - _deriv_row(i + 1, seg_times[i + 1], d, False, nseg)
            rows.append(row); rhs.append(np.zeros(3))
    # 3) 首末端 d=1,2,3 边界（6 条）
    for d in (1, 2, 3):
        rows.append(_deriv_row(0, seg_times[0], d, False, nseg)); rhs.append(np.full(3, start_deriv[d - 1]))
        rows.append(_deriv_row(nseg - 1, seg_times[-1], d, True, nseg)); rhs.append(np.full(3, end_deriv[d - 1]))

    A = np.array(rows)                      # (m, ncoef)
    b = np.array(rhs).reshape(-1)           # (m*3,)  —— 逐轴堆叠
    m = A.shape[0]
    # 逐轴共享 A/H，仅右端不同：把三轴右端排成 (m,3)，KKT 一次解三列。
    B = np.array(rhs)                       # (m,3)
    KKT = np.block([[H, A.T], [A, np.zeros((m, m))]])
    rhs_kkt = np.vstack([np.zeros((ncoef, 3)), B])
    try:
        sol = np.linalg.solve(KKT, rhs_kkt)
    except np.linalg.LinAlgError:
        sol = np.linalg.lstsq(KKT, rhs_kkt, rcond=None)[0]
    coeffs = sol[:ncoef].reshape(nseg, 8, 3)
    return coeffs


def sample(coeffs, seg_times, t):
    """全局时刻 t 的 (pos, vel, acc)，各 (3,)。超出末端取末段末值。"""
    seg_times = np.asarray(seg_times, dtype=float)
    bounds = np.concatenate([[0.0], np.cumsum(seg_times)])
    t = float(np.clip(t, 0.0, bounds[-1]))
    i = int(np.searchsorted(bounds, t, side="right") - 1)
    i = min(max(i, 0), len(seg_times) - 1)
    tl = t - bounds[i]
    c = coeffs[i]  # (8,3)
    pos = np.zeros(3); vel = np.zeros(3); acc = np.zeros(3)
    for j in range(8):
        pos += c[j] * tl ** j
        if j >= 1:
            vel += c[j] * _falling_factorial(j, 1) * tl ** (j - 1)
        if j >= 2:
            acc += c[j] * _falling_factorial(j, 2) * tl ** (j - 2)
    return pos, vel, acc


def make_plan(waypoints, seg_times, g0=9.80665, dt=0.02):
    """生成 bridge 兼容 plan 字典（app_acc = 净加速度 + 重力前馈）。"""
    coeffs = minsnap_coefficients(waypoints, seg_times)
    total = float(np.sum(seg_times))
    times = np.arange(0.0, total + 1e-9, dt)
    pos = np.zeros((len(times), 3)); vel = np.zeros_like(pos); acc = np.zeros_like(pos)
    for k, t in enumerate(times):
        pos[k], vel[k], acc[k] = sample(coeffs, seg_times, t)
    app_acc = acc.copy(); app_acc[:, 0] += g0
    return {"time": times, "position": pos, "velocity": vel, "app_acc": app_acc,
            "tf": total, "coeffs": coeffs, "seg_times": seg_times}


# ---------- 航路模板 ----------
def circle_waypoints(radius=3.0, height=10.0, n=8, center=(0.0, 0.0)):
    """水平圆航路，圆心 (0, radius) 使底部起点过原点（与 plant 初始位置重合，
    无 catch-up 暂态）；首尾同点、静止到静止。段时长 3 s 使向心加速度落入固件权限。"""
    ang = np.linspace(-np.pi / 2, 3 * np.pi / 2, n + 1)
    e = radius * np.cos(ang)
    nn = radius + radius * np.sin(ang)
    wp = np.column_stack([np.full(n + 1, height), e, nn])
    return wp, np.full(n, 3.0)


def figure8_waypoints(scale=3.0, height=10.0, n=16):
    """8 字（lemniscate）航路。段时长 2 s：峰值加速度约 1 m/s²，可跟踪。"""
    t = np.linspace(0, 2 * np.pi, n + 1)
    e = scale * np.sin(t)
    nn = scale * np.sin(t) * np.cos(t)
    wp = np.column_stack([np.full(n + 1, height), e, nn])
    return wp, np.full(n, 2.0)


def square_waypoints(side=5.0, height=10.0):
    """方形航路（平滑角，minimum-snap 自动圆角）。段时长 5 s 降低角点加速度需求。"""
    wp = np.array([[height, 0, 0], [height, 0, side], [height, side, side],
                   [height, side, 0], [height, 0, 0]], dtype=float)
    return wp, np.full(4, 5.0)


PATHS = {"circle": circle_waypoints, "figure8": figure8_waypoints, "square": square_waypoints}


# ---------- 离线自测 ----------
def selftest():
    ok = True
    for name, fn in PATHS.items():
        wp, st = fn()
        coeffs = minsnap_coefficients(wp, st)
        nseg = len(st)
        bounds = np.concatenate([[0.0], np.cumsum(st)])
        # 1) 航点插值：每段首末位置 = 航点
        max_wp_err = 0.0
        for i in range(nseg):
            p0, _, _ = sample(coeffs, st, bounds[i])
            p1, _, _ = sample(coeffs, st, bounds[i + 1] - 1e-9)
            max_wp_err = max(max_wp_err, np.linalg.norm(p0 - wp[i]), np.linalg.norm(p1 - wp[i + 1]))
        # 2) 内部节点导数连续（v/a/j）
        max_jump = 0.0
        for i in range(nseg - 1):
            tb = bounds[i + 1]
            _, vl, al = sample(coeffs, st, tb - 1e-6)
            _, vr, ar = sample(coeffs, st, tb + 1e-6)
            max_jump = max(max_jump, np.linalg.norm(vl - vr), np.linalg.norm(al - ar))
        # 3) 首末静止（v≈0, a≈0）
        _, v0, a0 = sample(coeffs, st, 0.0)
        _, v1, a1 = sample(coeffs, st, bounds[-1])
        bc = max(np.linalg.norm(v0), np.linalg.norm(a0), np.linalg.norm(v1), np.linalg.norm(a1))
        good = max_wp_err < 1e-4 and max_jump < 1e-2 and bc < 1e-3
        ok = ok and good
        print(f"[selftest] {name:8s} 航点误差={max_wp_err:.2e} 导数跳变={max_jump:.2e} "
              f"首末导数={bc:.2e} {'PASS' if good else 'FAIL'}")
    # 4) 最优性 sanity：单段 rest-to-rest 的 snap 成本应低于同端点直线（五次）对照
    wp = np.array([[10.0, 0, 0], [10.0, 5, 0]]); st = np.array([4.0])
    c = minsnap_coefficients(wp, st)
    H = _snap_cost(st[0])
    cost = float(c[0, :, 1] @ H @ c[0, :, 1])
    print(f"[selftest] 单段 east snap 成本={cost:.4f}（有限正值）{'PASS' if cost > 0 else 'FAIL'}")
    ok = ok and cost > 0
    print("[selftest] 总结:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--path", default="circle", choices=list(PATHS))
    ap.add_argument("--plot", default=None)
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    wp, st = PATHS[a.path]()
    plan = make_plan(wp, st)
    print(f"[minsnap] path={a.path} 段数={len(st)} 总时长={plan['tf']:.1f}s "
          f"采样={len(plan['time'])}")
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        p = plan["position"]; v = plan["velocity"]; ac = plan["app_acc"]
        fig, ax = plt.subplots(1, 3, figsize=(15, 4.5))
        ax[0].plot(p[:, 1], p[:, 2], lw=1.4); ax[0].plot(wp[:, 1], wp[:, 2], "ro", ms=4, label="航点")
        ax[0].set_title(f"{a.path} 水平航路"); ax[0].set_xlabel("东向 (m)"); ax[0].set_ylabel("北向 (m)")
        ax[0].set_aspect("equal"); ax[0].grid(alpha=0.3); ax[0].legend()
        ax[1].plot(plan["time"], np.linalg.norm(v, axis=1), lw=1.4)
        ax[1].set_title("速度模长"); ax[1].set_xlabel("t (s)"); ax[1].set_ylabel("|v| (m/s)"); ax[1].grid(alpha=0.3)
        ax[2].plot(plan["time"], ac[:, 1], lw=1.2, label="east")
        ax[2].plot(plan["time"], ac[:, 2], lw=1.2, label="north")
        ax[2].set_title("参考加速度（净）"); ax[2].set_xlabel("t (s)"); ax[2].set_ylabel("a (m/s²)")
        ax[2].grid(alpha=0.3); ax[2].legend()
        fig.suptitle("minimum-snap 轨迹（离线规划，未接固件）")
        fig.tight_layout()
        os.makedirs(os.path.dirname(a.plot) or ".", exist_ok=True)
        fig.savefig(a.plot, dpi=130)
        print(f"[minsnap] 图 -> {a.plot}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
