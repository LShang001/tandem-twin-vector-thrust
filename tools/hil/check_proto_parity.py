#!/usr/bin/env python3
"""
@file    check_proto_parity.py
@brief   HIL 协议一致性验证：编译固件真实头文件，与 Python 实现对拍
@module  tools/hil/proto-parity

用固件真实的 hil_link.h 编译取样程序，与 hil_proto.py 逐字节对照。
不需要板子、不碰串口，验证的是「两边 CRC 与帧布局是否同一份合同」。

判据：CRC 用例全部相等 + 上下行帧 hex 完全相同，任一不同即 FAIL。

用法：
    py -3.12 tools/hil/check_proto_parity.py
"""

import re
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

# ★ 不写 .pyc：hil_proto.py 改动后若命中陈旧字节码，会拿旧实现算 CRC，
#   表现为「源文件明明是对的、import 出来却是错的」。自证改坏→恢复时踩过一次，
#   当时 up_hex 显示还被截断，两边恰好相等，构成假绿。
sys.dont_write_bytecode = True

ROOT = Path(__file__).resolve().parent.parent.parent
HIL_DIR = ROOT / "tools" / "hil"
SRC_DIR = ROOT / "TandemVec_FCS" / "src"


def find_gpp() -> str | None:
    """找 g++：优先 Strawberry，其次 PATH。"""
    cand = Path(r"C:\Strawberry\c\bin\g++.exe")
    if cand.exists():
        return str(cand)
    return shutil.which("g++")


def build_and_run(gpp: str) -> dict[str, str]:
    """编译固件侧取样程序并解析输出。"""
    source = HIL_DIR / "proto_parity_check.cpp"
    if not source.exists():
        raise FileNotFoundError(f"缺少 {source}")
    with tempfile.TemporaryDirectory() as td:
        exe = Path(td) / "parity.exe"
        cmd = [gpp, "-O2", "-std=c++14", "-I", str(SRC_DIR), str(source), "-o", str(exe)]
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
        if r.returncode != 0:
            raise RuntimeError(f"编译失败:\n{r.stderr[:2000]}")
        out = subprocess.run([str(exe)], capture_output=True, text=True, timeout=30)
        if out.returncode != 0:
            raise RuntimeError(f"运行失败:\n{out.stderr[:500]}")
        result = {}
        for line in out.stdout.splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                result[k.strip()] = v.strip()
        return result


def python_values() -> dict[str, str]:
    """按同一取样集算 Python 侧的值。"""
    sys.path.insert(0, str(HIL_DIR))
    import hil_proto as P

    vals = [1.5, -2.5, 30.0, 28.0, 0.01, 0.1, -0.05, 1.57, 10.2, 0.02]
    body = bytes([P.TYPE_DOWN_STATUS, P.DOWN_LEN]) + struct.pack("<10f", *vals)
    c = P.crc16(body)
    down = bytes([0xAA, 0x55]) + body + bytes([(c >> 8) & 0xFF, c & 0xFF])

    up_vals = [0.0, 0.0, 0.0, 0.0, 0.0, -9.80665]
    return {
        "crc16_empty": f"0x{P.crc16(b''):04X}",
        "crc16_one": f"0x{P.crc16(bytes([0x01])):04X}",
        "crc16_ccitt": f"0x{P.crc16(b'123456789'):04X}",
        "crc16_up_prefix": f"0x{P.crc16(bytes([P.TYPE_UP_IMU, P.UP_IMU_LEN])):04X}",
        "down_len": str(len(down)),
        "down_hex": down.hex().upper(),
        "up_hex": P.build_up_imu(up_vals[:3], up_vals[3:]).hex().upper(),
        "rc_hex": P.build_up_rc([1500] * 4 + [1800] + [1500] * 11).hex().upper(),
        "gnss_hex": P.build_up_gnss(0.5, 1.9, 100.0, (0.0, 0.0, 0.0)).hex().upper(),
        # CRSF 通道帧直接取 build_up_crsf 的内层 26 字节
        "crsf_hex": P.build_up_crsf([1500, 1500, 1000, 1500, 988] + [1500] * 11)[4:30].hex().upper(),
        "baro_hex": P.build_up_baro(3.25).hex().upper(),
    }


def main() -> int:
    print("=" * 66)
    print("HIL 协议一致性验证（固件 hil_link.h vs tools/hil/hil_proto.py）")
    print("=" * 66)
    gpp = find_gpp()
    if not gpp:
        print("[SKIP] 找不到 g++，无法编译固件侧取样程序")
        return 0

    try:
        cpp = build_and_run(gpp)
    except Exception as e:
        print(f"[FAIL] 固件侧取样失败：{e}")
        return 1
    py = python_values()

    keys = ["crc16_empty", "crc16_one", "crc16_ccitt", "crc16_up_prefix",
            "down_len", "down_hex", "up_hex", "rc_hex", "gnss_hex", "crsf_hex", "baro_hex"]
    bad = []
    # ★ 帧长度断言：防「两边输出都被截断后恰好相等」的假绿
    for k, want in (("up_hex", 60), ("down_hex", 92), ("rc_hex", 76), ("gnss_hex", 104), ("crsf_hex", 52), ("baro_hex", 20)):
        for side, val in (("固件", cpp.get(k, "")), ("python", py.get(k, ""))):
            if len(val) != want:
                bad.append(f"{k}: {side} 长度 {len(val)} != {want}（输出被截断？）")
    for k in keys:
        cv, pv = cpp.get(k), py.get(k)
        same = cv == pv
        mark = "OK  " if same else "DIFF"
        shown = cv or ""
        print(f"  [{mark}] {k:<18} {shown}")
        if not same:
            bad.append(f"{k}: 固件={cv} python={pv}")

    print()
    if bad:
        print(f"[FAIL] {len(bad)} 项不一致——两边协议实现已分叉：")
        for b in bad:
            print(f"  - {b}")
        return 1
    print(f"[PASS] {len(keys)} 项全部一致：固件与上位机使用同一份协议合同。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
