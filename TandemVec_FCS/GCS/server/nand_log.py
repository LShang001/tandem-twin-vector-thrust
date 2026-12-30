"""@file nand_log.py
@module GCS/板载日志
@brief 上锁时通过调试串口按架次读取 UGL3，离线解码全量 CSV 或标准 ULog。
@details 按写入代次跨块排序，逐页、逐帧校验，未收尾或丢样时返回失败。
@frame N/A
@units 时间 ms，页 2048 字节
"""
from __future__ import annotations

import argparse
import binascii
import csv
from contextlib import contextmanager
import json
from pathlib import Path
import queue
import re
import struct
import time
import zlib

PAGE = 2048
BLOCK = 64
INDEX = re.compile(rb'block=(\d+) gen=(\d+) flight=(\d+) tms=(\d+)')


def checked(data: bytes) -> bool:
    """CRC16-CCITT-FALSE，初值与固件相同。"""
    return binascii.crc_hqx(data[:-2], 0xffff) == int.from_bytes(data[-2:], 'little')


def header(page: bytes):
    """拒绝错误块、撕裂的页头和不支持的通道格式。"""
    if len(page) != PAGE or page[:4] != b'UGL3' or not checked(page[:24]):
        raise ValueError('invalid UGL3 page header or CRC')
    gen, flight, start, address, used, end, n = struct.unpack_from('<IIIHHBB', page, 4)
    if not gen or not flight or n not in (21, 22) or not 24 < used <= PAGE or end > 1:
        raise ValueError('invalid UGL3 field count or length')
    return gen, flight, start, address, used, end, n


def page_frames_ok(page: bytes) -> bool:
    """逐帧核对页内 S/I/E 帧的边界、身份与 CRC（与 _samples 同口径）。"""
    try:
        _gen, flight, start, addr, used, end, n = header(page)
    except ValueError:
        return False
    pos = 24
    if addr % BLOCK == 0:
        sf = page[pos:pos + 236]
        if (used < pos + 236 or sf[:3] != b'\xaa\x55S' or not checked(sf) or
                struct.unpack_from('<HI', sf, 3) != (flight & 0xffff, start)):
            return False
        pos += 236
    closed = False
    while pos < used:
        if closed:
            return False
        kind = page[pos:pos + 3]
        if kind not in (b'\xaa\x55I', b'\xaa\x55E'):
            return False
        size = 15 if kind[-1] == ord('E') else 11 + 4 * n
        frame = page[pos:pos + size]
        if pos + size > used or not checked(frame):
            return False
        if size == 15:
            if struct.unpack_from('<H', frame, 3)[0] != (flight & 0xffff):
                return False
            closed = True
        pos += size
    return pos == used and bool(end) == closed


def _samples(raw: Path, report: dict):
    """逐页验证后交付样本。计时取自 I 帧的整数时钟，展开毫秒回绕。"""
    names = None
    expected = 0
    previous = None
    elapsed = 0
    with raw.open('rb') as src:
        while page := src.read(PAGE):
            gen, flight, start, addr, used, end, n = header(page)
            if report['closed']:
                raise ValueError('unexpected page after flight end')
            if previous is None:
                if addr % BLOCK:
                    raise ValueError('first page must be block-aligned')
                report.update(flight=flight, start_ms=start)
                last_ms = start
            else:
                prev_gen, prev_addr = previous
                if flight != report['flight'] or start != report['start_ms']:
                    raise ValueError('mixed flight identities')
                if addr % BLOCK:
                    if (gen, addr) != (prev_gen, prev_addr + 1):
                        raise ValueError('page out of order')
                elif gen != prev_gen + 1:
                    raise ValueError('missing block generation')
            previous = gen, addr
            if names and len(names) != n:
                raise ValueError('channel count changed within flight')
            report['pages'] += 1
            pos = 24
            if addr % BLOCK == 0:
                sf = page[pos:pos+236]
                if (used < pos + 236 or sf[:3] != b'\xaa\x55S' or not checked(sf) or
                        struct.unpack_from('<HI', sf, 3) != (flight & 0xffff, start)):
                    raise ValueError(f'invalid channel frame at {addr}')
                columns = sf[9:-2].split(b'\x00')[0].decode('ascii').split(',')
                if (len(columns) != n or len(set(columns)) != n or
                        any(not re.fullmatch(r'[A-Za-z_][A-Za-z_0-9]*', c) for c in columns) or
                        set(columns) & {'timestamp', 'seq', 'frame_t_ms', 'seg'} or
                        (names and columns != names)):
                    raise ValueError('inconsistent channel names')
                if names is None:
                    names = columns
                    yield names
                pos += 236
            while pos < used:
                kind = page[pos:pos+3]
                if kind not in (b'\xaa\x55I', b'\xaa\x55E') or report['closed']:
                    raise ValueError(f'invalid frame at {addr}:{pos}')
                size = 15 if kind[-1] == ord('E') else 11 + 4*n
                frame = page[pos:pos+size]
                if pos + size > used or not checked(frame):
                    raise ValueError(f'frame CRC or size at {addr}:{pos}')
                seq, ts = struct.unpack_from('<HI', frame, 3)
                if size == 15:
                    if seq != flight & 0xffff:
                        raise ValueError('invalid end identity')
                    report.update(closed=True, duration_ms=ts, samples=struct.unpack_from('<I', frame, 9)[0])
                else:
                    if seq != expected:
                        report['gaps'] += 1
                    expected = (seq + 1) & 0xffff
                    step = (ts - last_ms) & 0xffffffff
                    if step >= 0x80000000:
                        raise ValueError('device time went backwards')
                    last_ms = ts
                    elapsed += step
                    report['rows'] += 1
                    yield seq, ts, start + elapsed, struct.unpack_from(f'<{n}f', frame, 9)
                pos += size
            if bool(end) != report['closed']:
                raise ValueError('page and end marker disagree')
    if not report['pages']:
        raise ValueError('empty recording')
    report['complete'] = report['closed'] and not report['gaps'] and report['samples'] == report['rows']


@contextmanager
def _staged(output: Path):
    """不发布校验失败的半文件，也不删除或覆盖别人的临时文件。"""
    staging = output.with_suffix(output.suffix + '.part')
    if output.exists():
        raise FileExistsError(output)
    stream = staging.open('xb')
    try:
        with stream:
            yield stream
        if output.exists():
            raise FileExistsError(output)
        staging.rename(output)
    finally:
        staging.unlink(missing_ok=True)


def decode(raw: Path, output: Path) -> dict:
    """串行写出全部样本，使用文件后缀选择标准 ULog 或 CSV。"""
    report = dict(rows=0, pages=0, complete=False, gaps=0, closed=False)
    samples = _samples(raw, report)
    with _staged(output) as stream:
        columns = next(samples)
        report['raw_pwm'] = all(f'pwm{i}_us' in columns for i in (1, 2, 3, 4, 7))
        if output.suffix.lower() == '.ulg':
            if __package__:
                from .flight_ulog import write_ulog
            else:
                from flight_ulog import write_ulog
            write_ulog(stream, columns, samples, report)
        elif output.suffix.lower() == '.csv':
            import io
            dest = io.TextIOWrapper(stream, encoding='utf-8', newline='')
            writer = csv.writer(dest)
            clock = [] if 't_ms' in columns else ['t_ms']
            writer.writerow(['seq', 'frame_t_ms', *clock, *columns, 'seg'])
            for seq, ts, extended, values in samples:
                writer.writerow([seq, ts, *([extended] if clock else []), *values, report['flight']])
            dest.flush()
        else:
            raise ValueError('choose .ulg or .csv')
    return report


def request(port, command, marker):
    """DBG 文本一次只发一条，以特定结束标记确认收全。"""
    port.write(command.encode('ascii') + b'\n')
    data = port.read_until(marker, 16384)
    if marker not in data:
        raise ValueError(f'{command} failed: {data[-120:]!r}')
    return data


def enter_dbg(port, attempts=4, timeout_s=0.35, retry_gap_s=0.13):
    r"""发送 DBG 并确认收到 Debug mode ON，未确认自动重发，覆盖无线半帧吞首包窗口。

    背景（2026-12-29 LR24 真板注入实测）：当飞控 AnoCom 解析器停在残缺半帧时，为保护 100ms
    内正常跨包参数帧，DBG 文本扫描器暂不消费串口，首包 DBG\n 会被 receiveData 当残帧字节吞掉。
    只要重发间隔跨过 100ms 半帧超时窗口，后续重发即可 100% 触发进入。
    """
    orig_timeout = getattr(port, 'timeout', None)
    last_err = None
    for attempt in range(attempts):
        if orig_timeout is not None:
            port.timeout = timeout_s
        port.reset_input_buffer()
        port.write(b'DBG\n')  # 写失败（断连等）直接抛出，不作重试掩盖
        try:
            got = port.read_until(b'Debug mode ON', 4096)
            last_err = (RuntimeError(f'未收到 DBG 确认标记，实收 {got[-80:]!r}')
                        if got else TimeoutError('DBG 确认超时未收到任何字节'))
        except (TimeoutError, RuntimeError) as exc:
            # LinkHub _Port 超时抛 RuntimeError，pyserial 超时返回空或 TimeoutError；仅读超时类异常重试
            last_err = exc
        finally:
            if orig_timeout is not None:
                port.timeout = orig_timeout
        if 'got' in locals() and b'Debug mode ON' in got:
            return got
        if attempt + 1 < attempts:
            time.sleep(retry_gap_s)
    raise RuntimeError(f'DBG 入口 {attempts} 次重试均未确认: {last_err}')

def read_index(port):
    """仅在确认已上锁且无待写数据后读取块索引。"""
    port.reset_input_buffer()
    enter_dbg(port)
    disarmed_ok = False
    for _ in range(4):
        try:
            info = request(port, 'health', b' uptime_s=') + _drain_quiet(port, 0.05, 0.4)
        except (ValueError, RuntimeError, TimeoutError):
            _drain_quiet(port, 0.05, 0.3)
            continue
        m = re.search(rb'\[DBG\] veh=\w+ mode=\d+ unlock=(\d+) uptime_s=', info)
        if m:
            if m.group(1) == b'1':
                raise ValueError('disarmed status unavailable')
            disarmed_ok = True
            break
        _drain_quiet(port, 0.05, 0.3)
    if not disarmed_ok:
        raise ValueError('disarmed status unavailable')
    ready_ok = False
    for _ in range(4):
        try:
            state = request(port, 'flash stat', b'busy=NO') + _drain_quiet(port, 0.05, 0.4)
        except (ValueError, RuntimeError, TimeoutError):
            _drain_quiet(port, 0.05, 0.3)
            continue
        if b'navPrint=1' in state:
            raise ValueError('请先关闭 USB 导航周期打印（prof nav off）')
        mr, mb = re.search(rb'ready=(\d+)', state), re.search(rb'busy=(\w+)', state)
        if mr and mb:
            if mr.group(1) != b'1':
                raise ValueError('UGL3 recorder unavailable')
            ready_ok = True
            break
        _drain_quiet(port, 0.05, 0.3)
    if not ready_ok:
        raise ValueError('UGL3 recorder unavailable')
    blocks = []
    for start in range(0, 1024, 32):
        text = None
        for _ in range(4):
            try:
                # index end 是本条应答最后一行，含行尾一次收全，不再额外排空等待。
                text = request(port, f'flash index {start}', b'[DBG] index end\r\n')
            except (ValueError, RuntimeError, TimeoutError):
                _drain_quiet(port, 0.05, 0.3)
                continue
            bad_line = any(b'block=' in ln and not INDEX.search(ln) for ln in text.splitlines())
            if b'[DBG] index end' in text and not bad_line:
                break
            text = None
            _drain_quiet(port, 0.05, 0.3)
        if text is None:
            raise ValueError(f'flash index {start} failed')
        for m in INDEX.finditer(text):
            block, gen, flight, stamp = map(int, m.groups())
            blocks.append((flight, gen, block, stamp))
    return sorted(blocks)


def _drain_quiet(port, quiet_s=0.06, max_s=0.5, keep=False) -> bytes:
    """读到连续安静窗口为止，排空在途尾字节；兼容 pyserial 与 LinkHub 队列端口。

    keep=True 时返回收集到的尾部字节（用于核对固件 export end 尾标），缓冲上限 4096 B。
    """
    out = bytearray()
    deadline = time.monotonic() + max_s
    last_rx = None
    chunks = getattr(port, 'chunks', None)
    if chunks is not None:
        buf = getattr(port, 'buf', None)
        if buf is not None and len(buf):
            # _Port.read 切剩的字节比队列里未取的更早到达，先拼回保持时序
            out.extend(buf)
            buf.clear()
        while time.monotonic() < deadline:
            try:
                data = chunks.get(timeout=quiet_s)
            except queue.Empty:
                if last_rx is None or time.monotonic() - last_rx >= quiet_s:
                    break
                continue
            if data:
                last_rx = time.monotonic()
                if keep and len(out) < 4096:
                    out.extend(data[:4096 - len(out)])
        return bytes(out)
    while time.monotonic() < deadline:
        waiting = getattr(port, 'in_waiting', 0)
        if waiting:
            data = port.read(min(waiting, 4096))
            if data:
                last_rx = time.monotonic()
                if keep and len(out) < 4096:
                    out.extend(data[:4096 - len(out)])
                continue
        if last_rx is None or time.monotonic() - last_rx >= quiet_s:
            break
        time.sleep(0.005)
    return bytes(out)


def _read_exact(port, size: int, timeout_s: float) -> bytes:
    out = bytearray()
    deadline = time.monotonic() + timeout_s
    old_timeout = getattr(port, 'timeout', None)
    try:
        while len(out) < size:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            if old_timeout is not None:
                port.timeout = min(float(old_timeout), remaining) if float(old_timeout) > 0 else remaining
            try:
                part = port.read(min(size - len(out), 65536))
            except (RuntimeError, TimeoutError) as exc:
                raise TimeoutError(f'read timeout at {len(out)}/{size}') from exc
            if part:
                out.extend(part)
    finally:
        if old_timeout is not None:
            try:
                port.timeout = old_timeout
            except Exception:
                pass
    if len(out) != size:
        raise TimeoutError(f'short read {len(out)}/{size}')
    return bytes(out)


def _recover_dbg(port) -> None:
    """取消可能仍在发送的导出并重新确认进入 DBG。"""
    try:
        port.write(b'exit\n')
    except Exception:
        pass
    _drain_quiet(port, quiet_s=0.08, max_s=0.5)
    port.reset_input_buffer()
    try:
        enter_dbg(port)
    except (RuntimeError, TimeoutError):
        time.sleep(0.15)
        port.reset_input_buffer()
        enter_dbg(port)


def _export_chunk(port, start: int, count: int, gen: int, flight: int,
                  stamp: int, offset: int, retries: int):
    """导出 start 起 count 页并整批验收；失败自动重进 DBG 重试。

    返回 (有效页列表, 是否遇块内空页提前收尾, 是否遇架次结束帧 E)。
    固件新版尾部若带 export end crc32=...，必须匹配 zlib.crc32（老固件仅有换行则按页/帧 CRC 验收）。
    """
    marker = f'export start={start} count={count}\r\n'.encode()
    timeout_s = max(2.0, 4.0 * count * PAGE / 400000.0)
    last_err = None
    for attempt in range(1, retries + 1):
        try:
            port.reset_input_buffer()
            request(port, f'flash export {start} {count}', marker)
            body = _read_exact(port, count * PAGE, timeout_s)
            tail = _drain_quiet(port, quiet_s=0.05, max_s=0.35, keep=True)
            m = re.search(rb'export end count=(\d+) crc32=([0-9A-Fa-f]+)', tail)
            if m:
                if int(m.group(1)) != count:
                    raise ValueError(f'export end count mismatch at {start}')
                if int(m.group(2), 16) != zlib.crc32(body):
                    raise ValueError(f'export CRC32 mismatch at {start}')
            valid_pages = []
            stop_block = False
            end_flight = False
            for i in range(count):
                pg = body[i * PAGE:(i + 1) * PAGE]
                if pg == b'\xff' * PAGE:
                    if i == 0 and offset == 0:
                        raise ValueError(f'missing block header at {start}')
                    stop_block = True
                    break
                fields = header(pg)
                if fields[:4] != (gen, flight, stamp, start + i):
                    raise ValueError(f'wrong page identity at {start + i}')
                if not page_frames_ok(pg):
                    raise ValueError(f'frame CRC/size error at page {start + i}')
                valid_pages.append(pg)
                if fields[5]:
                    end_flight = True
                    break
            return valid_pages, stop_block, end_flight
        except (ValueError, RuntimeError, TimeoutError) as exc:
            last_err = exc
            if attempt < retries:
                _recover_dbg(port)
    raise ValueError(f'flash export failed after {retries} attempts at page {start}: {last_err}')


def download(port, blocks, raw: Path, progress=None, retries: int = 5):
    """按 8 页小批下载，逐批做页+帧 CRC（及 CRC32 尾标）校验并重试；未收尾架次保留可读前缀。"""
    pages = 0
    with _staged(raw) as dest:
        for flight, gen, block, stamp in blocks:
            for offset in range(0, BLOCK, 8):
                start = block * BLOCK + offset
                valid_pages, stop_block, end_flight = _export_chunk(
                    port, start, 8, gen, flight, stamp, offset, retries)
                for pg in valid_pages:
                    dest.write(pg)
                    pages += 1
                    if progress:
                        progress(pages, len(blocks) * BLOCK)
                if end_flight:
                    return
                if stop_block:
                    break


def main():
    """串口与离线入口。已有文件不覆盖。"""
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--port')
    source.add_argument('--raw', type=Path)
    parser.add_argument('--baud', type=int, default=4000000)
    parser.add_argument('--flight', type=int, help='omit to list flights')
    parser.add_argument('--out', type=Path, help='new .ulg or .csv path')
    args = parser.parse_args()
    if args.raw and args.flight is not None:
        parser.error('choose --raw or --port with --flight')
    if (args.raw or args.flight is not None) and not args.out:
        parser.error('--out required')
    if args.out and args.out.suffix.lower() not in ('.csv', '.ulg'):
        parser.error('choose .ulg or .csv')
    raw = args.raw
    if args.port:
        import serial
        with serial.Serial(args.port, args.baud, timeout=1.5, write_timeout=0.5) as port:
            try:
                blocks = read_index(port)
                if args.flight is None:
                    for flight in sorted({b[0] for b in blocks}):
                        group = [b for b in blocks if b[0] == flight]
                        print(f'flight={flight} start_ms={group[0][3]} blocks={len(group)}')
                    return 0
                group = [b for b in blocks if b[0] == args.flight]
                if not group:
                    raise ValueError('flight not found')
                raw = args.out.with_suffix('.bin')
                download(port, group, raw)
            finally:
                port.write(b'exit\n')
    report = decode(raw, args.out)
    print(json.dumps(report))
    return 0 if report['complete'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
