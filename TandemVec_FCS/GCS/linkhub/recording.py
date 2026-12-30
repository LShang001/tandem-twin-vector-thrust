"""@file recording.py
@module LinkHub/地面遥测记录
@brief 将地面接收帧交给单个后台写盘线程，显式报告丢弃与写盘失败。
@details 支持逐帧 ULog、快照 CSV 和 MAVLink 原帧 tlog。
@frame 见 MOD-002 §0 @units 地面接收时间 µs、持续时间 s、文件大小 B
"""
from __future__ import annotations

import queue
import struct
import threading
import time
from pathlib import Path

from datalog import CsvRecorder
from flight_ulog import HIL_FIELDS, HIL_PROTOCOLS, TelemetryULog


class Recording:
    """每个文件独立的有限队列。停止时先封口，再排空已接受的记录。"""

    def __init__(self, path: Path, protocol: str):
        self.format = path.suffix.lower().lstrip('.')
        if self.format not in ('csv', 'ulg', 'tlog'):
            raise ValueError('请选择 ULog、CSV 或 tlog')
        if self.format == 'tlog' and protocol != 'mavlink':
            raise ValueError('原帧 tlog 仅适用于 MAVLink 输入')
        self.protocol = protocol
        self.pending = queue.Queue(maxsize=8192)
        self.lock = threading.Lock()
        self.closing = False
        self.started = time.perf_counter_ns()
        self.utc_us = time.time_ns() // 1000
        self.elapsed = None
        self.accepted = self.written = self.dropped = self.size = 0
        self.error = ''
        self.last_stamp = -1
        self.writer = None
        self.stream = None
        path.parent.mkdir(parents=True, exist_ok=True)
        # 原子独占创建，重名时保留既有文件。连续点击、同秒启动和并发上传也走此规则。
        suffix = 0
        while True:
            self.path = path if not suffix else path.with_name(f'{path.stem}_{suffix}{path.suffix}')
            try:
                if self.format == 'csv':
                    fields = ['t_ms', *HIL_FIELDS] if protocol in HIL_PROTOCOLS else None
                    self.writer = CsvRecorder(str(self.path), fields=fields)
                    self.writer.start(exclusive=True)
                else:
                    self.stream = self.path.open('xb')
                break
            except FileExistsError:
                suffix += 1
        try:
            if self.format == 'ulg':
                self.writer = TelemetryULog(self.stream, protocol, self.utc_us)
            self._flush()
            self.thread = threading.Thread(target=self._run, name='link-record', daemon=True)
            self.thread.start()
        except Exception:
            self._close()
            self.path.unlink(missing_ok=True)
            raise

    def submit(self, code, sample, *, stamp_us=None):
        # 解码字典在发布后只读。原始 MAVLink 帧为不可变 bytes，串口线程不做磁盘 I/O。
        with self.lock:
            if self.closing or self.error:
                return
            if stamp_us is None:
                stamp = max(self.last_stamp + 1, (time.perf_counter_ns() - self.started) // 1000)
            else:
                # HIL 以展开的飞控板时计时，不能把 SSH 同批到达当作真实采样间隔。
                if self.last_stamp < 0:
                    self.first_board_us = stamp_us
                stamp = stamp_us - self.first_board_us
                if stamp <= self.last_stamp:
                    self.dropped += 1
                    return
            if stamp_us is not None and self.format == 'csv':
                sample = dict(sample, t_ms=stamp / 1000)
            self.last_stamp = stamp
            try:
                self.pending.put_nowait((stamp, code, sample))
                self.accepted += 1
            except queue.Full:
                self.dropped += 1

    def _flush(self):
        if self.stream is None:
            self.writer.flush()
        else:
            self.stream.flush()
        self.size = self.path.stat().st_size

    def _close(self):
        if self.stream is not None:
            self.stream.close()
        elif self.writer is not None:
            self.writer.stop()

    def _run(self):
        deadline = time.perf_counter() + 1
        try:
            while True:
                try:
                    item = self.pending.get(timeout=max(0, deadline - time.perf_counter()))
                except queue.Empty:
                    self._flush()
                    deadline = time.perf_counter() + 1
                    continue
                if item is None:
                    break
                stamp, code, sample = item
                if self.format == 'csv':
                    self.writer.write(sample)
                elif self.format == 'ulg':
                    self.writer.write(stamp, code, sample)
                else:
                    # MAVLink tlog 记录大端 Unix µs 和原帧。最低两位为链路编号。
                    self.stream.write(struct.pack('>Q', (self.utc_us + stamp) & ~3) + sample)
                self.written += 1
                if time.perf_counter() >= deadline:
                    self._flush()
                    deadline = time.perf_counter() + 1
            if self.format == 'ulg':
                self.writer.finish(self.written, self.dropped)
            self._flush()
        except Exception as exc:
            with self.lock:
                self.error = f'写入失败：{exc}'
                self.dropped += self.accepted - self.written
        finally:
            self.elapsed = (time.perf_counter_ns() - self.started) / 1e9
            try:
                self._close()
            except OSError as exc:
                self.error = f'关闭文件失败：{exc}'

    def stop(self):
        with self.lock:
            self.closing = True
        while self.thread.is_alive():
            try:
                self.pending.put(None, timeout=.1)
                break
            except queue.Full:
                continue
        self.thread.join()

    def state(self):
        elapsed = self.elapsed if self.elapsed is not None else (time.perf_counter_ns() - self.started) / 1e9
        return dict(on=self.thread.is_alive(), file=str(self.path), format=self.format,
                    seconds=round(elapsed, 2), written=self.written, bytes=self.size,
                    dropped=self.dropped, error=self.error, protocol=self.protocol)
