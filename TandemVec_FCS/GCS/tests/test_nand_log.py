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
    raw = tmp_path / 'log.bin'
    raw.write_bytes(page(0, 1, seq, last))
    report = nand_log.decode(raw, tmp_path / 'log.csv')
    assert not report['complete'] and report['rows'] == 1
    assert report['closed'] == last and report['gaps'] == int(seq != 0)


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
