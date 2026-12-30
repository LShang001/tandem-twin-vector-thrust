"""@file hil_monitor.py
@module LinkHub/HIL 监控源
@brief 把飞控 0x86 已接收的传感器、融合结果和控制输出接入现有仪表、波形、报警与录制。
@details 每个会话使用独立内存，不打开串口或 UDP，不用于真机权限判断。真值独立于飞控估计。
@frame FRD、NED、显示高度和升速向上。@units s、ms、m、m/s、deg、µs @ref VER-014
"""
from __future__ import annotations

import time
import threading

from .core import LinkCore, RECORD_PERIOD_S

from .hil_sample import decode

STALE_MS = 350


class HilMonitor(LinkCore):
    """只读观测源。串口和任务权限仍由原物理 LinkCore 管理。"""
    def __init__(self, mode, session, port, modules):
        super().__init__(port=port,baud=4_000_000,enable_broadcast=False)
        self.hil_mode=mode
        self.session=session
        self.protocol='hil-'+mode
        self.set_modules([*modules, 'monitor'])
        self._started_at=time.time()
        self._epoch=None
        self._last_stamp=-1.
        self._ended=False
        self._arrival=None
        self._csv_session = self._last_csv_us = None
        self._threads=[threading.Thread(target=self._hist_loop,daemon=True,name='hil-display-history')]
        self._threads[0].start()

    @property
    def running(self):
        return not self._ended

    def start(self):
        raise RuntimeError('HIL 只读监控不打开串口')

    def _expired(self):
        return self._ended or self._arrival is None or time.monotonic()-self._arrival > STALE_MS / 1000

    def telemetry(self):
        return {} if self._expired() else super().telemetry()

    def flat_snapshot(self):
        return {} if self._expired() else super().flat_snapshot()

    def ages(self, now=None):
        return {} if self._expired() else super().ages(now)

    def _hist_loop(self):
        # 高速历史由 push 写入，10 Hz 回填只采新帧。停流期间不把最后姿态续成直线。
        previous = 0
        while not self._stop.wait(.1):
            if 'alarm' in self.modules:
                self._feed_alarms()
            with self._lock:
                if self._expired() or previous == self._frames_total:
                    continue
                previous = self._frames_total
                att, alt, vel = (self._latest.get(k, {}) for k in (3, 5, 7))
                cutoff = time.time() - 1
                while self._fps_window and self._fps_window[0] < cutoff:
                    self._fps_window.popleft()
                self._history.append(dict(ts=self._epoch + self._last_stamp*.001,
                    roll=att.get('roll_deg'), pitch=att.get('pitch_deg'), yaw=att.get('heading_deg'),
                    alt=alt.get('alt_fu_m', alt.get('alt_bar_m')), vz=vel.get('vel_up_ms'),
                    fps=len(self._fps_window)))

    def status(self):
        status = super().status()
        status.update(hil={'mode':self.hil_mode, 'session':self.session, 'power':'board',
                           'sensors':'injected', 'navigation':'firmware', 'output':'virtual'}, udp={})
        if self._expired():
            status['link_state'] = 'down' if self._ended else 'stalled'
        return status

    def push(self, batch):
        """一次只接收一个有界批次。先验整批，避免异常时发布半个批次。"""
        if self._ended or not isinstance(batch, (list, tuple)) or not 1 <= len(batch) <= 4:
            raise ValueError('HIL 监控批次无效')
        decoded = [decode(row, self.hil_mode) for row in batch]
        last = self._last_stamp
        for row in batch:
            if row[0] <= last:
                raise ValueError('HIL 监控时标回退')
            last = row[0]
        stamp = time.time()
        if self._epoch is None:
            self._epoch = stamp - batch[-1][0] * .001
        for row, groups in zip(batch, decoded):
            # 一批可包含四个 GNC 拍。用展开的 MCU 时标恢复采样间距，链路新鲜度另按到达时刻。
            t = self._epoch + row[0] * .001
            with self._lock:
                self._arrival = time.monotonic()
                self._last_stamp = row[0]
                self._packets.put('HIL:86', self._arrival, {k:v for part in groups.values() for k,v in part.items()}, '台架监控 · 0x86')
                self._latest = groups
                self._func_rx = {code: stamp for code in groups}
                self._last_rx_ms = stamp * 1000
                self._frames_total += 1
                self._bytes_total += 254
                self._fps_window.append(stamp)
                for code in groups:
                    self._funcs[code] = self._funcs.get(code, 0) + 1
            flat = {k: v for snapshot in groups.values() for k, v in snapshot.items()}
            flat['unlocked'] = int(flat['unlocked'])
            self._record_hist(flat, ts=t, func=0x86)
            rec = self._recorder
            if rec is not None:
                board_us = round(row[0] * 1000)
                if rec.format == 'csv':
                    if (rec is self._csv_session and self._last_csv_us is not None and
                            board_us - self._last_csv_us < round(RECORD_PERIOD_S * 1e6)):
                        continue
                    self._csv_session, self._last_csv_us = rec, board_us
                rec.submit(0x86, flat, stamp_us=board_us)

    def finish(self):
        self._ended=True
        self._csv_session = None
        self._stop.set()
        self.record_stop()
        self.set_wave_wake(None)
        self._threads[0].join(.4)
