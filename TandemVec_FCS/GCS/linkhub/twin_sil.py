"""@file linkhub/twin_sil.py
@module LinkHub/数字孪生
@brief 按需运行本地编译的真实固件 SIL，将同步的真值、导航和控制输出转换为回放帧。
@details 纵列和共轴走 200 Hz 真实导航任务，抽取 50 Hz 并保留末拍。单涵道仅有 1 Hz 标准输出。
@ref MOD-002 §0、test_host/fw_sil/fw_sil_env_main.cpp、fw_sil_singleedf_main.cpp
@frame NED 位置与速度，固件存档系滚转、俯仰、偏航。
@units s、m、m/s、度、百分比。wind 为东向侧风等效加速度 m/s²，无风速观测。
@note 源码版在仓库根手动运行 bash TandemVec_FCS/GCS/linkhub/build_twin_sil.sh。
      桌面版只使用随包提供的 linkhub/sil_bin 程序，不在请求中编译或访问硬件。
"""
from __future__ import annotations

import csv
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import threading

_FROZEN = getattr(sys, 'frozen', False) or (Path(__file__).with_name('sil_bin') / 'arm64-release').is_file()
_MODULE = Path(__file__).resolve().parent
_BIN = _MODULE / 'sil_bin' if _FROZEN else _MODULE.parents[2] / 'tmp' / 'linkhub-sil'
_PROGRAMS = {'tandem': 'fw_real', 'coaxial': 'fw_coax', 'edf': 'fw_sedf'}
_SCENARIOS = ('altitude', 'position', 'leg')
_TIMEOUT = 30
_BUSY = threading.Lock()
_BUILD_HINT = '请用 Git Bash 运行 TandemVec_FCS/GCS/linkhub/build_twin_sil.sh'


def _program(vehicle: str) -> Path | None:
    """只接受规定位置的本机程序，拒绝链接、构建中的文件及已知过期的产物。"""
    directory = _BIN if _FROZEN else _BIN / vehicle
    path = directory / (_PROGRAMS[vehicle] + ('.exe' if os.name == 'nt' else ''))
    try:
        if not path.is_file() or not os.access(path, os.X_OK) or path.resolve() != path:
            return None
        info = path.stat()
        if not info.st_size:
            return None
        if not _FROZEN:
            if (_BIN / 'FAILED_OR_BUILDING').exists():
                return None
            # 与宿主构建直接关联的入口或固件源有更新时，提示重新构建。
            fcs = _MODULE.parents[1]
            sil = fcs / 'test_host' / 'fw_sil'
            sources = [fcs / 'src' / 'state_data.cpp', fcs / 'src' / 'flight_control.cpp',
                       sil / 'fw_sil_stubs.cpp', _MODULE / 'build_twin_sil.sh']
            headers = [fcs / 'include', fcs / 'src', sil, sil / 'stub']
            if vehicle == 'edf':
                sources.extend((sil / 'fw_sil_singleedf_main.cpp', sil / 'build_and_run_singleedf.sh'))
            else:
                script = 'build_and_run_real.sh' if vehicle == 'tandem' else 'build_and_run_coaxial.sh'
                sources.extend((sil / 'fw_sil_env_main.cpp', fcs / 'src' / 'navigation_task.cpp', sil / script))
                headers.append(fcs / 'lib' / 'navigation-main' / 'src')
            if any(src.stat().st_mtime_ns > info.st_mtime_ns for src in sources):
                return None
            for folder in headers:
                with os.scandir(folder) as files:
                    if any(f.stat().st_mtime_ns > info.st_mtime_ns for f in files if f.name.endswith('.h')):
                        return None
        return path
    except (OSError, RuntimeError):
        return None


def sil_status() -> dict:
    """查询本机可运行的机型，不启动仿真进程。"""
    vehicles = [v for v in _PROGRAMS if _program(v)]
    if vehicles:
        detail = '本机固件 SIL 可用'
    elif _FROZEN:
        detail = '安装包中未找到可用的固件 SIL 程序'
    else:
        detail = '固件 SIL 未构建、构建未完成或已过期。' + _BUILD_HINT
    return {'available': bool(vehicles), 'vehicles': vehicles, 'detail': detail}


def _arguments(vehicle: str, scenario: str, seconds: int, seed: int, wind: float) -> list[str]:
    """将有限的界面参数映射到固定的宿主命令行，禁止透传路径和其他开关。"""
    if type(vehicle) is not str or vehicle not in _PROGRAMS:
        raise ValueError('不支持的 SIL 机型')
    if type(seconds) is not int or not 1 <= seconds <= 60:
        raise ValueError('SIL 时长须为 1 至 60 秒的整数')
    if type(seed) is not int or not 1 <= seed <= 2_147_483_647:
        raise ValueError('SIL 随机种子须为 1 至 2147483647 的整数')
    if type(wind) not in (int, float) or not 0 <= wind <= 2:
        raise ValueError('东向侧风等效加速度须在 0 至 2 m/s² 之间')
    if vehicle == 'edf':
        if seconds != 40 or seed != 1 or wind or scenario not in ('altitude', 'manual'):
            raise ValueError('单涵道仅支持固定 40 秒定高或手动阶跃，种子固定为 1，侧风为 0')
        return ['--manual'] if scenario == 'manual' else []
    if scenario not in _SCENARIOS:
        raise ValueError('不支持的 SIL 场景')
    args = ['--real-nav', '--ekf', '--profile', 'mag_clean', '--seed', str(seed),
            '--seconds', str(seconds), '--alt', '10', '--wind-force', str(wind),
            '--wind-window', '20:25', '--trace-csv', 'truth.csv', '--trace-nav', 'nav.csv',
            '--trace-ctrl', 'ctrl.csv']
    if vehicle == 'coaxial':
        args += ['--coax-plant-model', 'rigorous']
    if scenario in ('position', 'leg'):
        # 仅本次 SIL 使用连续磁辅助，避免初始对准的短时定点窗口结束后降级。
        args += ['--pos-hold', '--heading-aid-mode', '0']
    if scenario == 'leg':
        args += ['--pos-hold-at', '20', '--pos-leg', '10:0']
    return args


def _number(value: str) -> float:
    """损坏的数值不进入回放，也不替换成有物理含义的零。"""
    val = float(value)
    if not math.isfinite(val):
        raise RuntimeError('SIL 输出出现非有限数值')
    return val


def _trace(path: Path, fields: str, count: int, *, optional_outputs=False) -> list[list[float | None]]:
    """按表头定位列。仅可选的显示通道允许缺测，时标、行长和总拍数始终严格核对。"""
    rows = []
    # 当前最长的导航行约 2 KiB，限定每拍平均 3 KiB 的文件预算。
    if path.stat().st_size > 3072 * (count + 1):
        raise RuntimeError('SIL 追踪文件超出大小限制')
    with path.open('r', encoding='ascii', newline='') as fp:
        reader = csv.reader(fp, strict=True)
        header = next(reader, [])
        if len(header) != len(set(header)):
            raise RuntimeError('SIL 追踪表头重复')
        stamp = header.index('t')
        indices = [None if optional_outputs and name not in header else header.index(name)
                   for name in fields.split()]
        for k in range(count):
            row = next(reader, None)
            if row is None or len(row) != len(header):
                raise RuntimeError('SIL 追踪文件缺帧或时间戳不匹配')
            t = _number(row[stamp])
            if t != k / 200:
                raise RuntimeError('SIL 追踪文件缺帧或时间戳不匹配')
            if k % 4 == 0 or k == count - 1:
                values = [None if i is None or (optional_outputs and not row[i].strip())
                          else _number(row[i]) for i in indices]
                rows.append([t, *values])
        if next(reader, None) is not None:
            raise RuntimeError('SIL 追踪帧数超出请求时长')
    return rows


def _coaxial_outputs(row: list[float | None]) -> dict:
    """将共轴固件最终输出还原为 SIL 使用的名义摆座指令，未包含量化和执行器滞后。

    @formula roll=(ch1−50)·15/16.6667，pitch=(50−ch2)·15/16.6667，舵机通道单位 %。
    @ref fw_sil_env_main.cpp 的 FW_SIL_COAXIAL 分支、ActuatorOutputMap.h::mapCoaxialVtvOutputs
    @note 两轴共用一个摆座。兼容字段 front/rear 只对应电机 1/2，未指明物理上下位置。
    """
    _, roll, pitch, motor1, motor2 = row
    # 与 SIL 的逆映射一致。共轴机型输出表中 ±16.667 个百分点对应舵机半行程。
    def angle(value, sign):
        if value is None or not 33.333 <= value <= 66.667:
            return None
        return sign * (value - 50) * 15 / 16.6667

    return {'front_pct': motor1 if motor1 is not None and 0 <= motor1 <= 100 else None,
            'rear_pct': motor2 if motor2 is not None and 0 <= motor2 <= 100 else None,
            'upper_deg': angle(roll, 1), 'lower_deg': angle(pitch, -1)}


def _real_nav(folder: Path, vehicle: str, seconds: int) -> list[dict]:
    """同步输出同一控制拍的六自由度真值、真实导航解和机型对应的分配指令。"""
    count = seconds * 200
    truth = _trace(folder / 'truth.csv',
                   'true_n true_e truth_alt truth_roll truth_pitch truth_yaw truth_vz', count)
    nav = _trace(folder / 'nav.csv', 'init rn re rd roll pitch heading vn ve vd', count)
    # 共轴控制路径不写纵列的 delta_f / delta_t，这两列即使恒为零也不能视作摆座角。
    coax = vehicle == 'coaxial'
    ctrl = (_trace(folder / 'ctrl.csv', 'ch1 ch2 ch3 ch4', count, optional_outputs=True) if coax
            else _trace(folder / 'ctrl.csv', 'ch3 ch4 delta_f delta_t', count))
    frames = []
    for i, (t, n, e, alt, roll, pitch, yaw, vz) in enumerate(truth):
        # @formula D = -alt, v_D = -v_z。真值的水平速度未输出，不能用 GNSS 量测代替。
        # @ref fw_sil_env_main.cpp 的 --trace-csv 写出点，MOD-002 §0
        frame = {'t': t, 'vehicle': vehicle, 'estimate': None,
                 'truth': {'p': [n, e, -alt], 'rpy': [roll, pitch, yaw], 'v': [None, None, -vz]}}
        row = nav[i]
        if row[1] not in (0, 1):
            raise RuntimeError('SIL 导航初始化状态异常')
        if row[1] == 1:
            frame['estimate'] = {'p': row[2:5], 'rpy': row[5:8], 'v': row[8:11]}
        if coax:
            frame['act'] = _coaxial_outputs(ctrl[i])
        else:
            # 取固件发出的指令值，不代表执行机构的动态实测反馈。
            _, front, rear, upper, lower = ctrl[i]
            frame['act'] = {'front_pct': front, 'rear_pct': rear,
                            'upper_deg': upper, 'lower_deg': lower}
        frames.append(frame)
    return frames


def _edf(path: Path) -> list[dict]:
    """单涵道只报告高度和姿态，不套用纵列的执行通道或构造独立估计。"""
    if path.stat().st_size > 16384:
        raise RuntimeError('单涵道 SIL 输出超出大小限制')
    frames = []
    for line in path.read_text(encoding='ascii').splitlines():
        match = re.match(r'^t=\s*(\S+) alt=\s*(\S+) roll=\s*(\S+) pitch=\s*(\S+) yaw=\s*(\S+) vane=', line)
        if not match:
            raise RuntimeError('单涵道 SIL 输出格式不符')
        t, alt, roll, pitch, yaw = map(_number, match.groups())
        if t != len(frames):
            raise RuntimeError('单涵道 SIL 时间戳不匹配')
        frames.append({'t': t, 'vehicle': 'edf', 'estimate': None,
                       'truth': {'p': [None, None, -alt], 'rpy': [roll, pitch, yaw]}})
    if len(frames) != 40:
        raise RuntimeError('单涵道 SIL 输出缺帧')
    return frames


def run_sil(*, seconds: int, seed: int, vehicle: str = 'tandem',
            scenario: str = 'altitude', wind: float = 0.0) -> list[dict]:
    """运行一次离线固件仿真。参数错误抛 ValueError，程序或数据异常抛 RuntimeError。"""
    args = _arguments(vehicle, scenario, seconds, seed, wind)
    program = _program(vehicle)
    if not program:
        raise RuntimeError('该机型的固件 SIL 不可用。' + ('请检查桌面安装包' if _FROZEN else _BUILD_HINT))
    if not _BUSY.acquire(blocking=False):
        raise RuntimeError('已有固件 SIL 正在运行，请稍后重试')
    try:
        # 只给 C++ 传 ASCII 相对文件名，兼容中文目录。输出限于本次独有的工作目录。
        with tempfile.TemporaryDirectory(prefix='linkhub-sil-', dir=None if _FROZEN else _BIN) as wd:
            folder = Path(wd)
            with (folder / 'stdout.txt').open('wb') as out:
                subprocess.run([str(program), *args], cwd=folder, stdin=subprocess.DEVNULL,
                               stdout=out if vehicle == 'edf' else subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL, timeout=_TIMEOUT, check=True,
                               creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
            return _edf(folder / 'stdout.txt') if vehicle == 'edf' else _real_nav(folder, vehicle, seconds)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(f'固件 SIL 运行超过 {_TIMEOUT} 秒，已终止') from exc
    except subprocess.CalledProcessError as exc:
        raise RuntimeError(f'固件 SIL 运行失败，退出码 {exc.returncode}') from exc
    except OSError as exc:
        raise RuntimeError('固件 SIL 程序或追踪文件不可访问') from exc
    except (csv.Error, ValueError) as exc:
        raise RuntimeError('固件 SIL 追踪字段缺失或格式异常') from exc
    finally:
        _BUSY.release()
