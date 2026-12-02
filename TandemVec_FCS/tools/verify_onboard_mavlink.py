#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""verify_onboard_mavlink.py — 用 pymavlink 交叉验机载链 MAVLink 帧。

@file    verify_onboard_mavlink.py
@module  工具/机载链验证
@brief   拿固件侧真实打包的帧，交给 MAVLink 标准库解析，确认对端看到的语义正确
@details 输入：test_onboard_mavlink 的 --dump 输出（每行「名称 hex」）
         处理：pymavlink v2.0 common 方言逐字节解析
         输出：逐项 PASS/FAIL；任一失败返回非零
@frame   MAVLink LOCAL_NED（x 北 / y 东 / z 下）
@units   加速度 m/s²
@note    这一步不能省：C 侧自己解自己只能证明自洽，用标准库解才能证明
         「别人拿 pymavlink 接进来看到的是同一个意思」。帧长/CRC/字段顺序
         任何一处不对，pymavlink 直接解不出或字段错位。

用法（在 TandemVec_FCS 目录）：
  g++ -std=c++17 -Iinclude -Ilib/MAVLink test_host/test_onboard_mavlink.cpp -o ../tmp/omav.exe
  py -3.12 tools/verify_onboard_mavlink.py --exe ../tmp/omav.exe
"""
from __future__ import annotations

import argparse
import subprocess
import sys

FAILS = 0


def check(cond: bool, msg: str) -> None:
    global FAILS
    if cond:
        print(f"  PASS  {msg}")
    else:
        print(f"  FAIL  {msg}")
        FAILS += 1


class _Sink:
    """pymavlink 需要一个可写对象，这里丢弃写出的数据。"""

    def write(self, data):
        return len(data)


def parse_hex(hex_str: str):
    from pymavlink.dialects.v20 import common as mav

    link = mav.MAVLink(_Sink())
    link.robust_parsing = True
    raw = bytes.fromhex(hex_str)
    msgs = link.parse_buffer(raw)
    return msgs or []


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--exe", required=True, help="test_onboard_mavlink 可执行文件路径")
    args = ap.parse_args()

    try:
        out = subprocess.run(
            [args.exe, "--dump"], capture_output=True, text=True, timeout=30
        )
    except Exception as exc:  # noqa: BLE001
        print(f"[verify] 无法运行 {args.exe}: {exc}")
        return 2
    if out.returncode != 0:
        print(f"[verify] --dump 退出码 {out.returncode}\n{out.stderr}")
        return 2

    frames = {}
    for line in out.stdout.splitlines():
        line = line.strip()
        if not line or " " not in line:
            continue
        name, hexs = line.split(" ", 1)
        frames[name] = hexs

    if not frames:
        print("[verify] --dump 没有输出任何帧")
        return 2

    # ---- HEARTBEAT ----
    print("[verify] HEARTBEAT")
    for m in parse_hex(frames.get("HEARTBEAT", "")):
        if m.get_type() != "HEARTBEAT":
            continue
        check(m.type == 9, f"机型 = ROCKET(9)，实际 {m.type}")
        check(m.autopilot == 3, f"自驾仪 = ARDUPILOTMEGA(3)，实际 {m.autopilot}")
        check(m.custom_mode == 4, f"custom_mode = GUIDED(4)，实际 {m.custom_mode}")
        check(bool(m.base_mode & 128), "base_mode 置了 SAFETY_ARMED(128)")
        check(m.system_status == 4, f"system_status = ACTIVE(4)，实际 {m.system_status}")
        break
    else:
        check(False, "HEARTBEAT 解析失败（帧长/CRC/字段顺序有问题）")

    # ---- POSITION_TARGET_LOCAL_NED ----
    print("[verify] POSITION_TARGET_LOCAL_NED")
    for m in parse_hex(frames.get("POSITION_TARGET", "")):
        if m.get_type() != "POSITION_TARGET_LOCAL_NED":
            continue
        check(m.coordinate_frame == 1, f"坐标系 = LOCAL_NED(1)，实际 {m.coordinate_frame}")
        check(m.type_mask == 0x33, f"type_mask = 0x33，实际 0x{m.type_mask:04x}")
        check(abs(m.afx - 0.5) < 1e-6, f"afx 北 = 0.5，实际 {m.afx}")
        check(abs(m.afy + 1.5) < 1e-6, f"afy 东 = -1.5，实际 {m.afy}")
        check(abs(m.afz + 2.5) < 1e-6, f"afz 下 = -2.5（向上 2.5 取负），实际 {m.afz}")
        check(m.time_boot_ms == 12345, f"时间戳 = 12345，实际 {m.time_boot_ms}")
        break
    else:
        check(False, "POSITION_TARGET_LOCAL_NED 解析失败")

    # ---- COMMAND_ACK ----
    print("[verify] COMMAND_ACK")
    for m in parse_hex(frames.get("COMMAND_ACK", "")):
        if m.get_type() != "COMMAND_ACK":
            continue
        check(m.command == 176, f"命令 = DO_SET_MODE(176)，实际 {m.command}")
        check(m.result == 2, f"结果 = DENIED(2)，实际 {m.result}")
        break
    else:
        check(False, "COMMAND_ACK 解析失败")

    print(f"\n[verify] {'全部通过' if FAILS == 0 else f'{FAILS} 项失败'}")
    return 0 if FAILS == 0 else 1


if __name__ == "__main__":
    sys.exit(main())