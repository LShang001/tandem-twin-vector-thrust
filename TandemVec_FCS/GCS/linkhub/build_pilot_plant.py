"""@file build_pilot_plant.py
@module LinkHub/真遥控硬件在环
@brief 在开发机或打包时构建共轴动力学共享库，不在飞行循环临时编译。
@frame N/A @units N/A @ref VER-014
"""
from pathlib import Path
import os
import subprocess

ROOT = Path(__file__).resolve().parents[3]
NAME = 'coaxial_plant.dll' if os.name == 'nt' else 'coaxial_plant.so'


def build():
    target = ROOT / 'tmp' / 'linkhub-sil' / NAME
    target.parent.mkdir(exist_ok=True, parents=True)
    tmp = target.with_name(f'{target.stem}-{os.getpid()}{target.suffix}')
    if target.parent.resolve() != target.parent or target.is_symlink():
        raise ValueError('仿真库必须构建到项目本地目录')
    args = ['g++', '-std=c++17', '-O2', '-shared', '-static' if os.name == 'nt' else '-fPIC',
            '-I', 'TandemVec_FCS/include', '-I', 'TandemVec_FCS/test_host/fw_sil',
            'tools/hil/coaxial_plant.cpp', '-o', str(tmp.relative_to(ROOT))]
    try:
        subprocess.run(args, cwd=ROOT, check=True)
        tmp.replace(target)
    finally:
        tmp.unlink(missing_ok=True)
    return target


if __name__ == '__main__':
    print(build())
