"""@file replay.py
@module LinkHub/记录回放
@brief 为 ULog、CSV、tlog 建立按原始时间排列的稀疏列索引，支持定位与单步。
@details 每个通道只索引实际更新行。快照合并不能给低频通道增加采样点。
@frame 记录时间轴 @units ms、秒、行号
"""
from __future__ import annotations

from array import array
from bisect import bisect_right
from collections import deque
import math
from pathlib import Path
import time

from datalog import ReplaySource, TlogReplaySource
from flight_ulog import ULogReplaySource, HIL_PROTOCOLS
from .hil_sample import training_format, training_snapshot


class Timeline:
    """每条记录仅保存一个时间戳，每个实际读数占 4 字节行号和 8 字节数值。"""

    def __init__(self, path: Path, speed: float):
        self.name = path.name
        self.hil = None
        self.times = array('d')
        self.columns = {}
        self.layouts = []
        self.layout_index = array('I')
        self.skipped = 0
        self.speed = check_speed(speed)
        self.paused = False
        self.exited = False
        self.index = -1
        self.error = ''
        self.id = str(time.time_ns())
        self._load(path)
        self.duration = self.times[-1] - self.times[0]
        self.anchor_ms = self.times[0]
        self.anchor_clock = time.perf_counter()

    def _load(self, path):
        suffix = path.suffix.lower()
        factory = {'.tlog': TlogReplaySource, '.bin': TlogReplaySource,
                   '.csv': ReplaySource, '.ulg': ULogReplaySource}.get(suffix)
        if factory is None:
            raise ValueError('请选择 ULog、CSV 或 MAVLink tlog 文件')
        if not path.is_file():
            raise ValueError('没有找到记录文件')
        options = {TlogReplaySource: {'sparse': True}, ReplaySource: {'count_rows': False}}
        src = factory(str(path), **options.get(factory, {}))
        layouts = {}
        try:
            src.open()
            self.multi = getattr(src, 'multi_topic', False)
            if getattr(src, 'protocol', None) in HIL_PROTOCOLS:
                self.hil = src.protocol[4:]
            training = None
            self.complete = getattr(src, 'complete', None)
            while (row := src.next_row()) is not None:
                if training is None:
                    training = (training_format(row) or False) if suffix == '.csv' else False
                    if training == 'legacy':
                        self.hil = 'pilot'
                if training:
                    row = dict(training_snapshot(row, training), t_ms=row['t_ms'])
                if 'hil_valid' in row and 'hil_time_ms' in row:
                    valid = row['hil_valid']
                    if not isinstance(valid, (int, float)) or not 0 <= valid <= 63 or int(valid) != valid:
                        raise ValueError('HIL 记录有效位不正确')
                    mode = 'auto' if int(valid) & 16 else 'pilot'
                    if self.hil and self.hil != mode:
                        raise ValueError('同一文件出现不同 HIL 遥控来源')
                    self.hil = mode
                stamp = row.pop('t_ms', None)
                if not isinstance(stamp, (float, int)) or not math.isfinite(stamp):
                    self.skipped += 1
                    continue
                if self.times and stamp < self.times[-1]:
                    raise ValueError(f'第 {len(self.times) + 1} 行时间回退，请检查原始记录')
                index = len(self.times)
                keys = []
                for name, value in row.items():
                    if not name or not isinstance(value, (int, float)) or not math.isfinite(value):
                        continue
                    if name not in self.columns:
                        self.columns[name] = (array('I'), array('d'))
                    indices, values = self.columns[name]
                    indices.append(index)
                    values.append(value)
                    keys.append(name)
                self.times.append(stamp)
                key = tuple(keys)
                if key not in layouts:
                    layouts[key] = len(self.layouts)
                    self.layouts.append(key)
                self.layout_index.append(layouts[key])
        finally:
            src.close()
        if not self.times or not self.columns:
            raise ValueError('没有可回放的数值样本，CSV 需包含 t_ms 毫秒时间列')

    def row(self, index: int):
        row = {'t_ms': self.times[index]}
        for name in self.layouts[self.layout_index[index]]:
            indices, values = self.columns[name]
            row[name] = values[bisect_right(indices, index) - 1]
        return row

    def window(self, index, limit):
        """定位时仅重建各通道截止目标行的历史，绝不显示目标之后的点。"""
        history = {}
        snapshot = {'t_ms': self.times[index]}
        for name, (indices, values) in self.columns.items():
            end = bisect_right(indices, index)
            if not end:
                continue
            if self.multi or indices[end - 1] == index:
                snapshot[name] = values[end - 1]
            start = max(0, end - limit)
            history[name] = deque(((self.times[indices[i]] / 1000, values[i])
                                   for i in range(start, end)), maxlen=limit)
        return history, snapshot

    def target(self, position_ms):
        if not math.isfinite(position_ms):
            raise ValueError('定位时间必须是有限数')
        stamp = self.times[0] + max(0, min(position_ms, self.duration))
        return max(0, bisect_right(self.times, stamp) - 1)

    def reanchor(self):
        self.anchor_ms = self.times[self.index]
        self.anchor_clock = time.perf_counter()

    def wait_seconds(self):
        # @formula 绝对截止时间 = 墙钟锚点 + (下一条记录时刻 − 日志锚点) / 倍速。
        # @ref Python time.perf_counter；相邻行逐次 sleep 会累积解码与系统唤醒延迟。
        if not self.speed:
            return 0
        offset = (self.times[self.index + 1] - self.anchor_ms) / (1000 * self.speed)
        return self.anchor_clock + offset - time.perf_counter()

    @property
    def finished(self):
        return self.index == len(self.times) - 1

    def status(self):
        elapsed = self.times[self.index] - self.times[0]
        pct = elapsed * 100 / self.duration if self.duration else (self.index + 1) * 100 / len(self.times)
        return dict(on=True, file=self.name, id=self.id, speed=self.speed, paused=self.paused,
                    finished=self.finished, index=self.index + 1, total=len(self.times),
                    position_ms=elapsed, duration_ms=self.duration, start_ms=self.times[0],
                    hil=self.hil, pct=round(pct, 3), complete=self.complete, skipped=self.skipped, error=self.error)


def check_speed(speed):
    if not math.isfinite(speed) or not 0 <= speed <= 50:
        raise ValueError('回放倍速范围为 0 至 50，0 表示直接加载整段')
    return speed
