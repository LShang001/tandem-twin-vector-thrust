#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
@file    check-sil-prereq.py
@module  工具/仿真覆盖审计（SIL 入口 ⇄ 飞行状态前置条件）
@brief   守住两条：① SIL 入口不得手抄解锁前置条件，必须调 declareFlightReady()；
         ② 固件首次解锁门不得再被任何 SIL 宏旁路
@details 输入：`test_host/fw_sil/fw_sil_*main.cpp`、`src/flight_control.cpp`
         处理：
           R1 入口里出现 `nav_system_initialized = true` / `is_origin_lla_set = true`
              / `g_ekf_converged = true` 的直接赋值 → FAIL（必须走集中函数）
           R2 入口里调了 runGNCExecutive() 却既没调 declareFlightReady() 也没调
              handleNavigationSystem() → FAIL（解锁门必然拒绝）
           R3 flight_control.cpp 的解锁门（armGateRequiresNavReady 调用点）上方
              12 行内出现 `#ifndef FW_SIL_REAL_NAV` → FAIL（安全检查不得被 SIL 宏旁路）
         输出：逐项 PASS/FAIL + 退出码
@theory  2026-12-03 实测：前置条件在 6 个入口手抄 6 遍，同一 bug 11-07 修过一次
        只修了 2 处，guidance/mode_main 漏到 12-03；且解锁门被 #ifndef FW_SIL_REAL_NAV
        旁路，6 个脚本编出的 SIL 固件没这道门、5 个有——同一个固件两种行为。
        本脚本把这两类问题变成红灯。
@ref     docs/04-数学建模/代码理论核查/SOCP制导联合仿真-2026-11-03.md §6
@frame   N/A
@units   N/A
@note    R2 的判据是语义的（调了控制律就必须满足解锁前提），不是文本的。
        只跑导航不跑控制的入口（如 --missile）不触发 R2。
@see     test_host/fw_sil/sil_flight_state.h、tools/check-sil-coverage.py
@test    本脚本即自检；构造反例验证见 README §13
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FW = ROOT / "TandemVec_FCS"
SIL_DIR = FW / "test_host" / "fw_sil"
FLIGHT_CTRL = FW / "src" / "flight_control.cpp"

# 直接赋值即违规的字段（只能通过 declareFlightReady 设置）
FORBIDDEN_ASSIGN = [
    "nav_system_initialized",
    "g_ekf_converged",
    "is_origin_lla_set",
    "g_pos_hold_degraded",
]

problems: list[str] = []


def check_entries() -> int:
    n = 0
    for f in sorted(SIL_DIR.glob("fw_sil_*main.cpp")):
        n += 1
        text = f.read_text(encoding="utf-8", errors="replace")
        name = f.name

        # R1：手抄前置条件
        for ln, line in enumerate(text.splitlines(), 1):
            s = line.strip()
            if s.startswith("//"):
                continue
            for fld in FORBIDDEN_ASSIGN:
                if re.search(rf"\b{fld}\s*=\s*true\b", s):
                    problems.append(
                        f"R1 {name}:{ln} 手抄 `{fld} = true`，"
                        f"改为 bfs::sil::declareFlightReady()")

        # R2：调了控制律却没有解锁前提
        calls_gnc = "runGNCExecutive()" in text
        declares = "declareFlightReady()" in text
        runs_nav = "handleNavigationSystem()" in text
        if calls_gnc and not declares and not runs_nav:
            problems.append(
                f"R2 {name} 调了 runGNCExecutive() 却没调 declareFlightReady()，"
                f"也没跑 handleNavigationSystem()：首次解锁门必然拒绝")

        # R2 补：调了 declareFlightReady 必须 include 头
        if declares and '#include "sil_flight_state.h"' not in text:
            problems.append(f"R2 {name} 调了 declareFlightReady() 但没 include sil_flight_state.h")

        status = "ok" if not any(p.startswith(("R1", "R2")) and name in p for p in problems) else "FAIL"
        print(f"  [{status}] {name}: gnc={calls_gnc} declare={declares} realnav={runs_nav}")
    return n


def check_unlock_gate_not_bypassed() -> None:
    text = FLIGHT_CTRL.read_text(encoding="utf-8", errors="replace")
    lines = text.splitlines()
    # 锚点：解锁门判据的调用点（2026-12-05 起判据收在 ArmGatePlan.h 的
    # armGateRequiresNavReady，原先的 s_has_armed_once 已删除）。
    # 不钉死变量名，只认"这道门在这里、且没有被 SIL 宏旁路"。
    for i, line in enumerate(lines):
        if "armGateRequiresNavReady" in line and "(" in line:
            window = lines[max(0, i - 12):i]
            # 预处理指令必在行首；注释里提到宏名不算（否则解释性注释会误报）
            if any(re.match(r"^\s*#ifndef\s+FW_SIL_REAL_NAV", w) for w in window):
                problems.append(
                    f"R3 flight_control.cpp:{i+1} 解锁门被 #ifndef FW_SIL_REAL_NAV "
                    f"旁路：SIL 宏不得关掉安全检查，前置条件由 declareFlightReady() 构造")
            else:
                print(f"  [ok] flight_control.cpp:{i+1} 解锁门未被 SIL 宏旁路")
            return
    problems.append("R3 flight_control.cpp 里找不到解锁门（armGateRequiresNavReady）")


def main() -> int:
    print("=" * 70)
    print("SIL 入口 ⇄ 飞行状态前置条件审计")
    print("=" * 70)
    n = check_entries()
    print()
    check_unlock_gate_not_bypassed()
    print()
    print(f"入口文件 {n} 个")
    if problems:
        print(f"[FAIL] {len(problems)} 项：")
        for p in problems:
            print(f"  ★ {p}")
        return 1
    print("[PASS] 所有入口走 declareFlightReady()，解锁门未被旁路")
    return 0


if __name__ == "__main__":
    sys.exit(main())
