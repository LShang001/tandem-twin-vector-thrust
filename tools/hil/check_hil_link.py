#!/usr/bin/env python3
"""
@file    check_hil_link.py
@brief   编译并运行 hil_link.h 的宿主单测（超时判定 / CRC / 帧解析）
@module  tools/hil/check-hil-link

不需要板子。覆盖固件里最容易悄悄写错的纯逻辑：millis 回绕下的超时判定、
CRC 标准值、下行帧长度、poll 对坏帧与重同步的处理。

用法：
    py -3.12 tools/hil/check_hil_link.py
"""

import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent


def find_gpp() -> str | None:
    cand = Path(r"C:\Strawberry\c\bin\g++.exe")
    if cand.exists():
        return str(cand)
    return shutil.which("g++")


def main() -> int:
    gpp = find_gpp()
    if not gpp:
        print("[SKIP] 找不到 g++，跳过 hil_link 单测")
        return 0
    exe = HERE / "hil_link_test.exe"
    # MinGW ld 写不了中文绝对路径，cwd 到目录内用相对名
    cmd = [gpp, "-O2", "-std=c++14",
           "-I", "../../TandemVec_FCS/src",
           "hil_link_test.cpp", "-o", "hil_link_test.exe"]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=180, cwd=str(HERE))
    if r.returncode != 0:
        print("[FAIL] 编译失败：")
        print(r.stderr[:3000])
        return 1
    out = subprocess.run([str(exe)], capture_output=True, text=True, timeout=60)
    sys.stdout.write(out.stdout)
    if out.returncode != 0:
        sys.stderr.write(out.stderr)
    return out.returncode


if __name__ == "__main__":
    sys.exit(main())
