"""@file test_verify_board.py
@module 工具/飞控上板验收
@brief 验证实机自检从固件正本取期望值且保留速率覆盖。
@details 使用隔离的头文件与假串口命令输出，无需设备。
@frame N/A
@units Hz
"""
from pathlib import Path
import runpy
import subprocess
import sys

import pytest


@pytest.mark.parametrize('actual, expected', [(193, 0), (169, 1)])
def test_board_count_checked_independently_of_reply(tmp_path, monkeypatch, actual, expected):
    """板上计数错误时必须报错，非默认 USB 速率传给每个子命令。"""
    program = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'verify_board.py'))
    main = program['main']
    (tmp_path / 'src').mkdir()
    (tmp_path / 'src/ano_params.h').write_text('#define ANO_PARAMS_COUNT 193\n', encoding='utf8')
    monkeypatch.setitem(main.__globals__, 'GCS', tmp_path / 'GCS')
    monkeypatch.setattr(sys, 'argv', ['verify_board.py', 'COM3', 'CoaxialVTVL', '--baud', '4000000'])

    def respond(cmd, **kwargs):
        assert cmd[4:8] == ['--port', 'COM3', '--baud', '4000000']
        reply = (f'{actual} 参数' if cmd[-1] == 'device' else
                 '[DBG] veh=CoaxialVTVL cal=1 drop=0.0s rate=1600.0Hz cpu_permille=250 chip=NONE')
        return subprocess.CompletedProcess(cmd, 0, reply, '')

    monkeypatch.setattr(subprocess, 'run', respond)
    assert main() == expected
