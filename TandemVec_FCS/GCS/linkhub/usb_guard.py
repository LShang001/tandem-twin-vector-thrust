"""@file usb_guard.py @module LinkHub/机载网关
@brief Linux 驱动独占锁不覆盖未加锁的旧串口程序，打开前再查使用者。
@frame N/A @units N/A @ref VER-014
"""
import subprocess
import sys


def require_free(port):
    if not sys.platform.startswith('linux'):
        return
    result = subprocess.run(['fuser', port], capture_output=True, timeout=2)
    if result.returncode != 1 or result.stdout.strip() or result.stderr.strip():
        raise RuntimeError('无法确认 USB 空闲，请先结束原串口程序')
