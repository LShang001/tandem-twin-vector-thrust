#!/usr/bin/env python3
"""
@file    build_plant_dll.py
@brief   编译 HIL plant DLL（fw_sil 的 SilBody6Dof + 固件 computeWrench）
@module  tools/hil/plant-dll

DLL 由 plant_dll.cpp 编译，源码引用固件的
`TandemVec_Config.h` / `TandemVec_Propulsion.h` / `test_host/fw_sil/fw_sil_plant_6dof.h`，
所以 plant 与 SIL 用同一份实现，Python 侧只是调用方，不可能分叉。

产物 plant_dll.dll 是二进制，不入库；每次需要时用本脚本重编。

用法：
    py -3.12 tools/hil/build_plant_dll.py
"""

import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
SRC = ROOT / "TandemVec_FCS"


def find_gpp() -> str | None:
    cand = Path(r"C:\Strawberry\c\bin\g++.exe")
    if cand.exists():
        return str(cand)
    return shutil.which("g++")


def main() -> int:
    gpp = find_gpp()
    if not gpp:
        print("[FAIL] 找不到 g++（试过 Strawberry 与 PATH）")
        return 1
    out = HERE / "plant_dll.dll"
    # ★ MinGW ld 写不了中文绝对路径（本仓库路径含中文），报
    #   "cannot open output file ...: No such file or directory"。
    #   办法：cwd 到目录内、输出用相对名；输入也用相对名。
    cmd = [
        gpp, "-O2", "-std=c++14", "-shared",
        "-I", "../../TandemVec_FCS/include",
        "-I", "../../TandemVec_FCS/src",
        "plant_dll.cpp",
        "-o", "plant_dll.dll",
    ]
    print(f"编译 {HERE / 'plant_dll.cpp'} ...")
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=300, cwd=str(HERE))
    if r.returncode != 0:
        print("[FAIL] 编译失败：")
        print(r.stderr[:3000])
        return 1
    print(f"[PASS] 生成 {out}（{out.stat().st_size} 字节）")

    # 冒烟：调一次确认能加载并跑通悬停量级
    import ctypes
    import math
    dll = ctypes.CDLL(str(out))
    f = ctypes.c_float
    dll.hil_plant_params.argtypes = [ctypes.POINTER(f)]
    p = (f * 8)()
    dll.hil_plant_params(p)
    m, w_max, kt, g = p[0], p[1], p[2], p[7]
    pct = (math.sqrt(m * g / 2 / kt) / w_max) ** 2 * 100

    dll.hil_plant_step.argtypes = [f, f, f, f, f]
    dll.hil_plant_read.argtypes = [ctypes.POINTER(f)]
    dll.hil_plant_reset()
    o = (f * 12)()
    for _ in range(200):
        dll.hil_plant_step(0, 0, pct, pct, 0.005)
    dll.hil_plant_read(o)
    drift = abs(o[11])
    ok = drift < 0.01 and abs(o[8] + g) < 0.1
    print(f"  冒烟：悬停油门 {pct:.1f}%，pos_d 漂移 {drift:.4f} m，"
          f"比力 z={o[8]:.2f}（应 ≈{-g:.2f}）")
    print("  [PASS] 物理量级正常" if ok else "  [FAIL] 悬停不收敛，检查 plant 接线")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
