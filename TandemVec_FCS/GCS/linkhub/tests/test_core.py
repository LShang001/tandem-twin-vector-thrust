# -*- coding: utf-8 -*-
"""核心契约测试：切帧黄金向量 / 断链自动重连 / 多消费者 UDP 分发。

跑法：py -3.12 -m unittest discover -s TandemVec_FCS/GCS/linkhub/tests -v
不碰真实串口与用户正在跑的服务：假串口 + 191xx 测试端口。
"""
from __future__ import annotations

import socket
import struct
import sys
import time
import types
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # GCS 目录
from linkhub import core as C  # noqa: E402
import anocom  # noqa: E402


def mk(func: int, data: bytes, src: int = 5, dst: int = 0xFF) -> bytes:
    body = bytes([0xAB, src, dst, func]) + len(data).to_bytes(2, 'little') + data
    return body + bytes([sum(body) & 0xFF, 0xAC])


class SplitFramesGolden(unittest.TestCase):
    def test_single_valid(self):
        f = mk(0x03, struct.pack('<fff', 1.0, 2.0, 3.0))
        out, bad, used = C.split_frames(f)
        self.assertEqual(out, [f])
        self.assertEqual(bad, 0)
        self.assertEqual(used, len(f))

    def test_matches_anocom_encoder(self):
        f = anocom.encode_frame(anocom.FUNC_ATTITUDE_EULER, struct.pack('<fff', 1, 2, 3))
        out, bad, used = C.split_frames(f)
        self.assertEqual(out, [f])
        self.assertEqual(bad, 0)
        self.assertEqual(used, len(f))

    def test_two_frames_concat(self):
        a, b = mk(0x01, b'\x00' * 12), mk(0x03, struct.pack('<fff', 4, 5, 6))
        out, bad, used = C.split_frames(a + b)
        self.assertEqual(out, [a, b])
        self.assertEqual(used, len(a) + len(b))

    def test_bad_checksum_counted_and_skipped(self):
        a = mk(0x03, struct.pack('<fff', 1, 2, 3))
        broken = a[:-2] + bytes([(a[-2] + 1) & 0xFF, 0xAC])
        b = mk(0x01, b'\x00' * 12)
        out, bad, used = C.split_frames(broken + b)
        self.assertEqual(bad, 1)
        self.assertEqual(out, [b])
        self.assertEqual(used, len(broken) + len(b))

    def test_half_frame_waits(self):
        a = mk(0x03, struct.pack('<fff', 1, 2, 3))
        out, bad, used = C.split_frames(a[:-3])
        self.assertEqual(out, [])
        self.assertEqual(used, 0)

    def test_garbage_prefix_resync(self):
        a = mk(0x03, struct.pack('<fff', 1, 2, 3))
        out, bad, used = C.split_frames(b'\x00\x01\x02' + a)
        self.assertEqual(out, [a])
        self.assertEqual(used, 3 + len(a))


class FakeSerial:
    """假串口：类级故障预算模拟拔线一次；队列喂帧；重连后新实例继续出数"""
    fail_remaining = 0
    queue: list = []

    def __init__(self, port, baud, timeout=0.05):
        self.is_open = True
        self.port = port

    @property
    def in_waiting(self):
        return len(FakeSerial.queue)

    def read(self, n):
        if FakeSerial.fail_remaining > 0:
            FakeSerial.fail_remaining -= 1
            raise OSError('模拟拔线')
        if FakeSerial.queue:
            return FakeSerial.queue.pop(0)
        return b''

    def write(self, data):
        return len(data)

    def flush(self):
        pass

    def close(self):
        self.is_open = False


class Reconnect(unittest.TestCase):
    def test_auto_reconnect_after_driver_error(self):
        FakeSerial.fail_remaining = 1
        FakeSerial.queue = [anocom.encode_frame(
            anocom.FUNC_ATTITUDE_EULER, struct.pack('<fff', 1, 2, 3))] * 40
        old = C.serial
        C.serial = types.SimpleNamespace(Serial=FakeSerial)
        try:
            lc = C.LinkCore('FAKE', udp_local=19112, udp_assistant=19114,
                            udp_broadcast=19113, udp_cmd=19111, agg_ms=0)
            lc.set_modules(['relay', 'monitor'])   # 切帧计数只在 monitor 路径
            lc.start()
            t0 = time.time()
            while time.time() - t0 < 5:
                if lc.status()['reconnects'] >= 1 and lc.status()['frames_total'] > 0:
                    break
                time.sleep(0.05)
            st = lc.status()
            lc.stop()
            self.assertGreaterEqual(st['reconnects'], 1)
            self.assertGreater(st['frames_total'], 0)
            self.assertEqual(st['link_state'], 'ok')
        finally:
            C.serial = old
            FakeSerial.fail_remaining = 0
            FakeSerial.queue = []


class Distribution(unittest.TestCase):
    def test_broadcast_reaches_all_reuseaddr_consumers(self):
        socks = []
        for _ in range(2):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind(('0.0.0.0', 19123))
            s.settimeout(2.0)
            socks.append(s)
        local = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        local.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        local.bind(('127.0.0.1', 19122))
        local.settimeout(2.0)
        FakeSerial.fail_remaining = 0
        FakeSerial.queue = [anocom.encode_frame(
            anocom.FUNC_ATTITUDE_EULER, struct.pack('<fff', 7, 8, 9))] * 60
        old = C.serial
        C.serial = types.SimpleNamespace(Serial=FakeSerial)
        try:
            lc = C.LinkCore('FAKE', udp_local=19122, udp_assistant=19124,
                            udp_broadcast=19123, udp_cmd=19121, agg_ms=0)
            lc.start()
            got = [s.recv(4096) for s in socks]
            loc = local.recv(4096)
            time.sleep(0.3)
            st = lc.status()
            lc.stop()
            self.assertEqual(got[0], got[1])
            self.assertIn(anocom.encode_frame(
                anocom.FUNC_ATTITUDE_EULER, struct.pack('<fff', 7, 8, 9)), got[0])
            self.assertEqual(loc, got[0])
            self.assertGreater(st['udp_tx']['broadcast']['pkts'], 0)
            self.assertGreater(st['udp_tx']['local']['pkts'], 0)
            self.assertGreater(st['udp_tx']['assistant']['pkts'], 0)
        finally:
            C.serial = old
            FakeSerial.queue = []
            for s in socks + [local]:
                s.close()


if __name__ == '__main__':
    unittest.main()