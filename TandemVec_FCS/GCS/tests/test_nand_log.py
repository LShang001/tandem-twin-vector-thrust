"""@file test_nand_log.py
@module GCS/板载飞行日志
@brief 对照独立生成的页、跨圈架次、未收尾与损坏样本，检查全量导出。
@details 直接使用板载日志 CLI 的公开解码入口和原 GCS 的预览接口。
@frame N/A
@units ms
"""
import csv
from pathlib import Path
import struct
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'server'))
import blackbox as bb
import nand_log


def page(addr, generation, seq, last, flight=42):
    """每块一个完整样本，使用已有 GCS CRC16 实现独立封包。"""
    def seal(data):
        return data + struct.pack('<H', bb.crc16(data))

    names = ','.join(f'v{i}' for i in range(21)).encode()
    payload = seal(struct.pack('<3sHI225s', b'\xaa\x55S', flight, 123, names))
    payload += seal(struct.pack('<3sHI21f', b'\xaa\x55I', seq, 123 + 5*seq, *[seq+i for i in range(21)]))
    if last:
        payload += seal(struct.pack('<3sHII', b'\xaa\x55E', flight, 10, seq+1))
    hdr = seal(struct.pack('<4sIIIHHBB', b'UGL3', generation, flight, 123, addr, 24 + len(payload), last, 21))
    return (hdr + payload).ljust(2048, b'\xff')


def test_full_resolution_crosses_physical_wrap(tmp_path):
    raw = tmp_path / 'log.bin'
    out = tmp_path / 'log.csv'
    raw.write_bytes(page(65472, 1024, 0, False) + page(0, 1025, 1, True))
    report = nand_log.decode(raw, out)
    assert report['complete'] and report['rows'] == 2 and report['duration_ms'] == 10
    with out.open(encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    assert [r['seq'] for r in rows] == ['0', '1']
    assert [float(r['v12']) for r in rows] == [12, 13]
    preview, flights, cols = bb.decode_frames(bb.extract_frames(raw.read_bytes()))
    assert [r[0] for r in preview] == [0, 1]
    assert len(cols) == 21 and len(flights) == 1 and flights[0]['frames'] == 2
    with pytest.raises(FileExistsError):
        nand_log.decode(raw, out)


@pytest.mark.parametrize('seq, last', [(0, False), (2, True)])
def test_recovered_prefix_and_dropped_samples_are_incomplete(tmp_path, seq, last):
    from flight_ulog import inspect_ulog
    raw = tmp_path / 'log.bin'
    raw.write_bytes(page(0, 1, seq, last))
    report = nand_log.decode(raw, tmp_path / 'log.csv')
    assert not report['complete'] and report['rows'] == 1
    assert report['closed'] == last and report['gaps'] == int(seq != 0)
    nand_log.decode(raw, tmp_path / 'log.ulg')
    quality = inspect_ulog(tmp_path / 'log.ulg')
    assert quality['flight']['closed'] == last and quality['flight']['breaks'] == int(seq != 0)
    assert quality['flight']['missing'] == (2 if last else None)
    assert quality['flight']['first_break'] == (1 if last else None)
    assert quality['topics'][0]['hz'] is None


@pytest.mark.parametrize('offset', [0, 25, 280, 357])
def test_corruption_is_not_published_as_a_complete_csv(tmp_path, offset):
    raw = tmp_path / 'log.bin'
    out = tmp_path / 'log.csv'
    data = bytearray(page(64, 1, 0, True))
    data[offset] ^= 1
    raw.write_bytes(data)
    with pytest.raises(ValueError):
        nand_log.decode(raw, out)
    assert not out.exists()
    assert not out.with_suffix('.csv.part').exists()


def test_ulog_old_columns_and_unclosed_flight(tmp_path):
    from pyulog import ULog
    from flight_ulog import ULogReplaySource
    raw = tmp_path / 'old.bin'
    raw.write_bytes(page(64, 1, 0, False))
    out = tmp_path / 'old.ulg'
    report = nand_log.decode(raw, out)
    assert not report['raw_pwm'] and not report['complete']
    log = ULog(str(out))
    assert not log.file_corruption and log.msg_info_dict['unignc_complete'] == 0
    assert [ds.name for ds in log.data_list] == ['unignc_flight']
    source = ULogReplaySource(out)
    source.open()
    row = source.next_row()
    assert row['v12'] == 12 and row['t_ms'] == 123 and 'pwm1_us' not in row
    assert source.next_row() is None
    source.close()


def test_px4_ulog_raw_outputs_and_millis_wrap(tmp_path):
    from pyulog import ULog
    from flight_ulog import ULogReplaySource
    import math

    def seal(data):
        return data + struct.pack('<H', bb.crc16(data))

    cols = 'roll_deg,pwm1_us,pwm2_us,pwm3_us,pwm4_us,pwm7_us,armed,' + ','.join(f'v{i}' for i in range(15))
    start = 0xfffffffe
    payload = seal(struct.pack('<3sHI225s', b'\xaa\x55S', 3, start, cols.encode()))
    for i, stamp in enumerate((start, 3)):
        payload += seal(struct.pack('<3sHI22f', b'\xaa\x55I', i, stamp,
                                    -7, 1500+i, 1300, 1872, 1000, 1200-i, 1, *([0]*15)))
    payload += seal(struct.pack('<3sHII', b'\xaa\x55E', 3, 10, 2))
    raw = tmp_path / 'wrap.bin'
    header = seal(struct.pack('<4sIIIHHBB', b'UGL3', 1, 3, start, 0, 24+len(payload), 1, 22))
    raw.write_bytes((header + payload).ljust(2048, b'\xff'))
    dest = tmp_path / 'wrap.ulg'
    assert nand_log.decode(raw, dest)['complete']
    log = ULog(str(dest))
    assert not log.file_corruption and log.start_timestamp == start * 1000
    assert log.msg_info_dict['unignc_pwm_ports'] == '1,2,3,4,7'
    flight = log.get_dataset('unignc_flight').data
    actuators = log.get_dataset('actuator_outputs').data
    assert list(flight['timestamp']) == list(actuators['timestamp']) == [start*1000, (start+5)*1000]
    assert list(actuators['noutputs']) == [5, 5]
    assert list(actuators['output[4]']) == [1200, 1199]
    assert math.isnan(actuators['output[5]'][0])
    source = ULogReplaySource(dest)
    source.open()
    assert source.next_row()['unlocked'] == 1
    assert source.next_row()['t_ms'] == start + 5
    source.close()
    dest.write_bytes(dest.read_bytes()[:-15])
    with pytest.raises(ValueError):
        source.open()


@pytest.mark.parametrize('bad', ['value', 'stamp', 'count', 'port', 'missing', 'none'])
def test_ulog_output_consistency(tmp_path, bad):
    """等长且仍能解析的副本也可能损坏，包含未下发的 NaN 和非连续硬件编号。"""
    from flight_ulog import ULogReplaySource, write_ulog
    path = tmp_path / 'channels.ulg'
    cols = ['pwm1_us', 'pwm2_us', 'pwm3_us', 'pwm4_us', 'pwm7_us']
    values = (1500., float('nan'), 1000., 1100., 1250.)
    report = dict(start_ms=5, flight=1, rows=2, raw_pwm=True, complete=True)
    with path.open('wb') as stream:
        write_ulog(stream, cols, [(0, 5, 5, values), (1, 10, 10, values)], report)
    raw = bytearray(path.read_bytes())
    original = struct.pack('<HQI', 1, 10000, 5)
    offset = raw.index(original)
    if bad == 'value':
        struct.pack_into('<f', raw, offset + 14 + 4*4, 1800.)
    elif bad == 'stamp':
        struct.pack_into('<Q', raw, offset + 2, 10001)
    elif bad == 'count':
        struct.pack_into('<I', raw, offset + 10, 4)
    elif bad == 'port':
        raw = raw.replace(b'1,2,3,4,7', b'1,2,3,4,5')
    elif bad == 'missing':
        raw = raw.replace(b'unignc_pwm_ports', b'absent_pwm_ports')
    path.write_bytes(raw)
    source = ULogReplaySource(path)
    if bad == 'none':
        source.open()
        row = source.next_row()
        assert row['pwm7_us'] == 1250 and 'pwm2_us' not in row
        source.close()
    else:
        with pytest.raises(ValueError, match='输出'):
            source.open()


def test_import_native_px4_topics(tmp_path):
    from flight_ulog import ULogReplaySource, inspect_ulog
    def packet(key, body):
        return struct.pack('<Hc', len(body), key) + body

    # 独立的 PX4 主题样本，检查单位、NED 符号和时间合并。
    fixture = b'ULog\x01\x12\x35\x01' + struct.pack('<Q', 1000) + packet(b'B', bytes(40))
    fixture += packet(b'F', b'vehicle_angular_velocity:uint64_t timestamp;float[3] xyz;')
    fixture += packet(b'F', b'vehicle_local_position:uint64_t timestamp;float vz;')
    fixture += packet(b'A', struct.pack('<BH', 0, 1) + b'vehicle_angular_velocity')
    fixture += packet(b'A', struct.pack('<BH', 0, 2) + b'vehicle_local_position')
    fixture += packet(b'D', struct.pack('<HQ3f', 1, 2000, 1, 0, 0))
    fixture += packet(b'O', struct.pack('<H', 30))
    fixture += packet(b'D', struct.pack('<HQf', 2, 3100, -2))
    path = tmp_path / 'external.ulg'
    path.write_bytes(fixture)
    quality = inspect_ulog(path)
    assert quality['dropout_count'] == 1 and quality['dropout_ms'] == 30
    assert len(quality['topics']) == 2 and 'flight' not in quality
    source = ULogReplaySource(path)
    source.open()
    assert source.next_row()['gyro_x_dps'] == pytest.approx(57.29578)
    assert source.next_row() == {'t_ms': 3.1, 'vel_up_ms': 2.0}
    assert source.next_row() is None
    source.close()


def test_quality_sequence_wrap_and_jitter(tmp_path):
    from flight_ulog import write_ulog, inspect_ulog
    path = tmp_path / 'rollover.ulg'
    count = 65538
    report = dict(start_ms=5, flight=1, rows=count, raw_pwm=False, complete=True,
                  closed=True, duration_ms=count*5, samples=count)
    rows = ((i & 65535, 0, 5 + i*5 + i%2, (0.,)) for i in range(count))
    with path.open('wb') as stream:
        write_ulog(stream, ['roll_deg'], rows, report)
    result = inspect_ulog(path)
    assert result['flight']['breaks'] == result['flight']['missing'] == 0
    assert result['topics'][0]['max_ms'] == result['topics'][0]['p99_ms'] == 6
    assert result['topics'][0]['hz'] == pytest.approx(200, abs=.002)


def test_timing_non_monotonic_and_missing_sample_timestamp():
    import numpy as np
    from flight_ulog import _topic_timing
    report = _topic_timing({'timestamp': np.array([1000, 1000, 900, 1100], dtype=np.uint64),
                            'timestamp_sample': np.array([900, 0, 1000, 1000], dtype=np.uint64)})
    assert report['hz'] is None and report['backward'] == report['duplicate'] == 1
    assert report['max_ms'] == .2 and report['age_invalid'] == 2 and report['age_p99_ms'] == .1


def _multi_ugl3_pages():
    seal = lambda d: d + struct.pack('<H', bb.crc16(d))
    names = ','.join(f'v{i}' for i in range(22)).encode()
    pages = {}
    seq = 0
    start = 5000
    for page_idx in range(10):
        addr = 64 + page_idx
        is_first = page_idx == 0
        last = page_idx == 9
        body = seal(struct.pack('<3sHI225s', b'\xaa\x55S', 7, start, names)) if is_first else b''
        n_i = 3 if last else 18
        for _ in range(n_i):
            vals = [float(seq)] + [0.0] * 21
            body += seal(struct.pack('<3sHI22f', b'\xaa\x55I', seq, start + 5 * seq, *vals))
            seq += 1
        if last:
            body += seal(struct.pack('<3sHII', b'\xaa\x55E', 7, seq * 5, seq))
        hdr = seal(struct.pack('<4sIIIHHBB', b'UGL3', 4, 7, start, addr, 24 + len(body), int(last), 22))
        pages[addr] = (hdr + body).ljust(2048, b'\xff')
    assert seq == 165
    return pages


class _FlakyPySerial:
    def __init__(self, mode='ok'):
        self.rx = bytearray()
        self.timeout = 0.5
        self.sent = []
        self.mode = mode
        self.export_calls = 0
        self.health_calls = 0
        self.pages = _multi_ugl3_pages()

    @property
    def in_waiting(self):
        return len(self.rx)

    def reset_input_buffer(self):
        self.rx.clear()

    def write(self, data):
        import zlib
        cmd = data.decode().strip()
        self.sent.append(cmd)
        if cmd == 'exit':
            resp = b'[DBG] Debug mode OFF. Back to telemetry.\r\n'
        elif cmd == 'DBG':
            resp = b'[DBG] Debug mode ON\r\n'
        elif cmd == 'health':
            self.health_calls += 1
            un = b'1' if self.mode == 'armed' else b'0'
            if self.mode == 'flaky_health' and self.health_calls == 1:
                un = b'X'
            resp = b'[DBG] veh=CoaxialVTVL mode=0 unlock=' + un + b' uptime_s=58\r\n'
        elif cmd == 'flash stat':
            resp = b'[DBG] ready=1 enabled=1\r\n[DBG] navPrint=0\r\n[DBG] busy=NO\r\n'
        elif cmd.startswith('flash index '):
            s = int(cmd.split()[-1])
            row = b'[DBG] block=1 gen=4 flight=7 tms=5000\r\n' if s <= 1 < s + 32 else b''
            resp = row + b'[DBG] index end\r\n'
        elif cmd.startswith('flash export '):
            s, c = map(int, cmd.split()[2:4])
            body = b''.join(self.pages.get(s + i, b'\xff' * 2048) for i in range(c))
            self.export_calls += 1
            crc = zlib.crc32(body)
            if self.mode == 'corrupt_chunk' and self.export_calls == 1:
                body = body[:2100] + body[2220:] + b'\x00' * 120
                crc = zlib.crc32(body)
            elif self.mode == 'bad_crc32' and self.export_calls == 1:
                crc ^= 1
            trailer = f'\r\n[DBG] export end count={c} crc32={crc:08X}\r\n'.encode()
            resp = f'[DBG] export start={s} count={c}\r\n'.encode() + body + trailer
        else:
            raise AssertionError(cmd)
        self.rx.extend(resp)
        return len(data)

    def read_until(self, marker, limit):
        idx = self.rx.find(marker)
        end = idx + len(marker) if idx >= 0 else min(len(self.rx), limit)
        out = bytes(self.rx[:end])
        del self.rx[:end]
        return out

    def read(self, size):
        out = bytes(self.rx[:size])
        del self.rx[:size]
        return out


@pytest.mark.parametrize('mode', ['corrupt_chunk', 'bad_crc32'])
def test_download_retries_bad_batch_and_decodes_complete(tmp_path, mode):
    port = _FlakyPySerial(mode)
    blocks = nand_log.read_index(port)
    assert blocks == [(7, 4, 1, 5000)]
    raw = tmp_path / f'{mode}.bin'
    nand_log.download(port, blocks, raw)
    report = nand_log.decode(raw, tmp_path / f'{mode}.csv')
    assert report['complete'] and report['rows'] == 165 and report['gaps'] == 0
    assert port.export_calls == 3 and 'exit' in port.sent and port.sent.count('DBG') >= 2


def test_read_index_retries_corrupted_health_only():
    port = _FlakyPySerial('flaky_health')
    assert nand_log.read_index(port) == [(7, 4, 1, 5000)]
    assert port.health_calls == 2
    armed = _FlakyPySerial('armed')
    with pytest.raises(ValueError, match='disarmed'):
        nand_log.read_index(armed)
    assert armed.health_calls == 1
