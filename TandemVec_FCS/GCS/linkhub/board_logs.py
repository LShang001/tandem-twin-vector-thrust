"""@file board_logs.py
@module LinkHub/板载日志
@brief 在 LinkCore 的现有读线程上分片取回一个架次，退出 DBG 后离线转换。
@details 文本标记可能跨串口包，也可能同包紧跟二进制数据，逐字节保留未消费的尾部。
@frame N/A
@units 设备时间 ms，物理页 2048 B
"""
from __future__ import annotations

from contextlib import contextmanager
from pathlib import Path
import queue
import threading
import time
import uuid

import anocom
import nand_log


class _Port:
    """只消费读线程投递的数据，不打开端口，不调用串口 read。"""
    def __init__(self, serial, baud):
        self.serial = serial
        self.timeout = 2 + 10 * 8 * nand_log.PAGE / baud
        self.chunks = queue.Queue()
        self.buf = bytearray()
        self.cancel = threading.Event()
        self.done = threading.Event()

    def reset_input_buffer(self):
        self.buf.clear()
        while not self.chunks.empty():
            self.chunks.get_nowait()

    def write(self, data):
        if self.cancel.is_set():
            raise RuntimeError('已取消板载日志读取')
        if self.serial.write(data) != len(data):
            raise RuntimeError('串口命令未完整发送')

    def _read(self, limit, marker=None):
        deadline = time.monotonic() + self.timeout
        while True:
            end = self.buf.find(marker) if marker else -1
            if end >= 0:
                limit = end + len(marker)
            if len(self.buf) >= limit:
                result = bytes(self.buf[:limit])
                del self.buf[:limit]
                return result
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError('飞控响应超时，请检查连接及上锁状态')
            try:
                self.buf.extend(self.chunks.get(timeout=remaining))
            except queue.Empty:
                raise RuntimeError('飞控响应超时，请检查连接及上锁状态') from None

    def read_until(self, marker, limit):
        return self._read(limit, marker)

    def read(self, size):
        return self._read(size)


@contextmanager
def session(core):
    """数传有状态帧时先拦截解锁与过期状态。USB 只回命令，两种入口都必须再查 health。"""
    with core._serial_write_lock:
        if not core.running or core.mode != 'telemetry' or core._board_port:
            raise RuntimeError('请连接串口并退出其他 DBG 操作')
        if core.record_state()['on'] or core.replay_state()['on']:
            raise RuntimeError('请先停止录制和回放')
        with core._lock:
            mode = anocom.FUNC_FLIGHT_MODE
        # 连续“列表→下载”时前一次 DBG 刚退出，5Hz 的 0x06 缓存可能只是过期且仍为未解锁。
        # 仅在这种情况最多等 1s 让新帧刷新；已解锁或状态异常立即走原判据拒绝，绝不放宽安全门。
        deadline = time.monotonic() + 1.0
        while True:
            with core._lock:
                st = core._latest.get(mode)
                age = time.time() - core._func_rx.get(mode, 0)
                need_wait = (st is not None and st.get('unlocked') is False
                             and not (0 <= age < 2) and time.monotonic() < deadline)
            if not need_wait:
                break
            time.sleep(0.05)
        with core._lock:
            age = time.time() - core._func_rx.get(mode, 0)
            if mode in core._latest and (not 0 <= age < 2 or core._latest[mode].get('unlocked') is not False):
                raise RuntimeError('未收到最近两秒内的上锁状态，拒绝进入 DBG')
        port = _Port(core._ser, core.baud)
        core._board_port = port
        core._mode = 'dbg'
    try:
        yield port
    finally:
        with core._serial_write_lock:
            try:
                if core._ser is port.serial and port.serial.is_open:
                    port.serial.write(b'exit\n')
                    # 等待固件把 DBG 文本尾包和 Debug mode OFF 发出来再交还协议解析器。
                    # 否则在途文本会被切帧器当坏帧，或污染紧接着的下一次 DBG 会话。
                    deadline = time.monotonic() + 0.25
                    while time.monotonic() < deadline:
                        try:
                            port.chunks.get(timeout=0.03)
                        except queue.Empty:
                            if time.monotonic() > deadline - 0.15:
                                break
            finally:
                core._board_port = None
                core._mode = 'telemetry'
                port.done.set()


def drain_command(port, command, timeout=3.0, quiet_s=0.2, max_bytes=65536):
    """发送一条文本命令并按「安静期」收全完整回复。

    不用固定结束子串截断，避免如 health 的 `uptime_s=` 后还跟着多行数据而把剩余字节
    留给下一条命令。先清掉本端口残留缓冲再发送，直到连续 quiet_s 秒无新字节或超时。
    """
    port.reset_input_buffer()
    deadline = time.monotonic() + timeout
    data = bytearray()
    last_rx = None
    port.write(command.encode('ascii') + b'\n')
    while time.monotonic() < deadline and len(data) < max_bytes:
        if getattr(port, 'cancel', None) is not None and port.cancel.is_set():
            raise RuntimeError('命令已被取消')
        try:
            chunk = port.chunks.get(timeout=0.05)
            data.extend(chunk)
            last_rx = time.monotonic()
        except queue.Empty:
            if last_rx is not None and time.monotonic() - last_rx >= quiet_s:
                break
            if last_rx is None and len(data) == 0 and time.monotonic() > deadline - 0.3:
                # 一直无响应时按完整超时返回空
                pass
    return bytes(data)


def fetch(core, directory: Path, selection=None):
    """按块代次和起始时间复核选择，避免旧列表指向新写入的同号架次。"""
    if not core._board_job.acquire(blocking=False):
        raise RuntimeError('另一项板载日志操作正在进行')
    raw = directory / ('.nand-' + uuid.uuid4().hex + '.bin')
    try:
        core.board_progress = {'phase': 'index'}
        with session(core) as port:
            groups = {}
            for flight, gen, block, stamp in nand_log.read_index(port):
                groups.setdefault(flight, []).append((flight, gen, block, stamp))
            if selection is None:
                return {'flights': [dict(flight=flight, generation=group[0][1],
                                         start_ms=group[0][3], blocks=len(group))
                                    for flight, group in reversed(groups.items())]}
            blocks = groups.get(selection.flight)
            if not blocks or (blocks[0][1], blocks[0][3]) != (selection.generation, selection.start_ms):
                raise RuntimeError('架次已变化，请重新读取列表')

            def progress(pages, total):
                core.board_progress = {'phase': 'download', 'pages': pages, 'limit': total}

            nand_log.download(port, blocks, raw, progress)
        core.board_progress = {'phase': 'decode'}
        stem = f'flight_{selection.flight}_{time.time_ns()}'
        dest = directory / f'{stem}.{selection.format}'
        report = nand_log.decode(raw, dest)
        if not report['complete']:
            dest = dest.rename(directory / f'{stem}_partial.{selection.format}')
        return {'name': dest.name, **report}
    finally:
        core.board_progress = {'phase': 'idle'}
        core._board_job.release()
        raw.unlink(missing_ok=True)
