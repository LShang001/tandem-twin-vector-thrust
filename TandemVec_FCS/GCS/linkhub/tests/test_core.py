# -*- coding: utf-8 -*-
"""@file tests/test_core.py
@module LinkHub/核心测试
@brief 核验切帧、断链重连和多消费者 UDP 分发。
@details 使用模拟串口和测试端口，避免连接实际设备。
@frame N/A
@units 字节、秒

跑法：py -3.12 -m unittest discover -s TandemVec_FCS/GCS/linkhub/tests -v
不碰真实串口与用户正在跑的服务：假串口 + 191xx 测试端口。
"""
from __future__ import annotations

import csv
import socket
import struct
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # GCS 目录
from linkhub import core as C  # noqa: E402
import anocom  # noqa: E402


def free_udp_ports(n: int) -> list[int]:
    """由系统分配 n 个当前空闲的 UDP 端口，避免写死端口与本机其他服务冲突"""
    socks, ports = [], []
    try:
        for _ in range(n):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.bind(('127.0.0.1', 0))
            socks.append(s)
            ports.append(s.getsockname()[1])
    finally:
        for s in socks:
            s.close()
    return ports


def mk(func: int, data: bytes, src: int = 5, dst: int = 0xFF) -> bytes:
    """按固件 sendData 构帧：帧尾是和校验 + 附加校验（不是固定 0xAC）"""
    body = bytes([0xAB, src, dst, func]) + len(data).to_bytes(2, 'little') + data
    return body + bytes([anocom.sum_check(body), anocom.add_check(body)])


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
        broken = a[:-2] + bytes([(a[-2] + 1) & 0xFF, a[-1]])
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

    def test_add_check_mismatch_rejected(self):
        """和校验对、附加校验错的帧不能当成好帧"""
        a = anocom.encode_frame(anocom.FUNC_ATTITUDE_EULER, struct.pack('<3hB', 1, 2, 3, 0))
        broken = a[:-1] + bytes([(a[-1] + 1) & 0xFF])
        out, bad, _ = C.split_frames(broken)
        self.assertEqual(out, [])
        self.assertGreaterEqual(bad, 1)

    def test_corrupted_length_does_not_stall(self):
        """长度字段被干扰成大数：不等满 64 KB，立刻在后续字节里找到好帧"""
        good = anocom.encode_frame(anocom.FUNC_ATTITUDE_EULER, struct.pack('<3hB', 1, 2, 3, 0))
        junk = bytes([0xAB, 0x05, 0xFF, 0x03, 0xFF, 0xFF])
        out, bad, _ = C.split_frames(junk + good)
        self.assertEqual(out, [good])
        self.assertGreaterEqual(bad, 1)

    def test_bad_frame_does_not_swallow_following_frame(self):
        """坏帧的声明长度覆盖了后面的好帧：只前移 1 字节重同步，好帧仍能切出"""
        good = anocom.encode_frame(anocom.FUNC_ATTITUDE_EULER, struct.pack('<3hB', 1, 2, 3, 0))
        fake = bytes([0xAB, 0x05, 0xFF, 0x03, 4, 0])      # 声明 4 字节负载，校验不成立
        out, _, _ = C.split_frames(fake + good + good)
        self.assertEqual(out, [good, good])


def euler_frame(roll_deg: float) -> bytes:
    return anocom.encode_frame(anocom.FUNC_ATTITUDE_EULER,
                               struct.pack('<3hB', int(roll_deg * 100), 0, 0, 0))


class RecordAndAlarm(unittest.TestCase):
    """录制与报警读的是扁平字段：按功能码分组的快照会让两者一个字段都读不到"""

    def _core(self, modules):
        lc = C.LinkCore('FAKE')
        lc.set_modules(modules)
        return lc

    def test_csv_rows_have_fields_and_unix_ms(self):
        lc = self._core(['relay', 'monitor', 'record'])
        tmp = Path(__file__).resolve().parents[4] / 'tmp'
        tmp.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=tmp, prefix='linkhub-rec-') as d:
            path = Path(d) / 'r.csv'
            lc.record_start(str(path))
            t0 = time.time()
            for i in range(3):
                lc._ingest_frame(euler_frame(10.0 + i))
                time.sleep(C.RECORD_PERIOD_S * 1.5)
            lc.record_stop()
            with path.open(encoding='utf-8', newline='') as f:
                rows = list(csv.DictReader(f))
        self.assertGreaterEqual(len(rows), 2)
        self.assertAlmostEqual(float(rows[0]['roll_deg']), 10.0, places=2)
        self.assertAlmostEqual(float(rows[0]['t_ms']) / 1000.0, t0, delta=2.0)
        self.assertLess(float(rows[0]['t_ms']), float(rows[-1]['t_ms']))

    def test_csv_replay_retains_original_time_and_separates_live_history(self):
        lc = self._core(['relay', 'monitor', 'record'])
        tmp = Path(__file__).resolve().parents[4] / 'tmp'
        with tempfile.TemporaryDirectory(dir=tmp, prefix='linkhub-replay-') as folder:
            path = Path(folder) / 'replay.csv'
            path.write_text('t_ms,roll_deg\n1000,10\n1100,20\n', encoding='utf-8')
            try:
                lc.replay_start(str(path), speed=0)
                lc._replay_thread.join(timeout=2)
                self.assertTrue(lc.replay_state()['finished'])
                lc._ingest_frame(euler_frame(60))
                self.assertEqual(lc.hist_raw('roll_deg'), [(1.0, 10.0), (1.1, 20.0)])
                self.assertEqual(lc.telemetry()['replay']['roll_deg'], 20)
            finally:
                lc.replay_stop()
            self.assertEqual(lc.hist_raw('roll_deg'), [])
            lc._ingest_frame(euler_frame(60))
            self.assertEqual(lc.hist_raw('roll_deg')[-1][1], 60)

    def test_attitude_alarm_reads_flat_snapshot(self):
        lc = self._core(['relay', 'monitor', 'alarm'])
        lc.enable_alarms()
        lc._ingest_frame(euler_frame(60.0))
        lc._last_rx_ms = time.time() * 1000.0
        lc._feed_alarms()
        keys = {a.get('key') for a in lc.alarms_state()['active']}
        self.assertIn('attitude', keys)

    def test_link_loss_alarm_fires_without_new_frames(self):
        """链路断开后没有新帧，定时评估仍要报「遥测中断」"""
        lc = self._core(['relay', 'monitor', 'alarm'])
        lc.enable_alarms()
        lc._ingest_frame(euler_frame(1.0))
        lc._last_rx_ms = (time.time() - 5.0) * 1000.0
        lc._feed_alarms()
        keys = {a.get('key') for a in lc.alarms_state()['active']}
        self.assertIn('link', keys)

    def test_ages_per_function(self):
        lc = self._core(['relay', 'monitor'])
        lc._ingest_frame(euler_frame(1.0))
        ages = lc.ages()
        self.assertIn(str(anocom.FUNC_ATTITUDE_EULER), ages)
        self.assertLess(ages[str(anocom.FUNC_ATTITUDE_EULER)], 1000.0)
        self.assertIsNone(lc.func_age_ms(anocom.FUNC_GPS_INFO1))

    def test_series_since_returns_only_newer_points(self):
        lc = self._core(['relay', 'monitor'])
        for i in range(10):
            lc._record_hist({'roll_deg': float(i)}, ts=1000.0 + i)
        got = lc.hist_series(['roll_deg'], n=2000, since=1006.0)['roll_deg']
        self.assertEqual([p[1] for p in got], [7.0, 8.0, 9.0])
        tail = lc.hist_series(['roll_deg'], n=2)['roll_deg']
        self.assertEqual([p[1] for p in tail], [8.0, 9.0])

    def test_ws_alarm_events_limited(self):
        lc = self._core(['relay', 'monitor', 'alarm'])
        lc.enable_alarms()
        for i in range(80):
            lc._alarm_events.append({'kind': 'x', 'ts': i})
        st = lc.alarms_state(50)
        self.assertEqual(len(st['events']), 50)
        self.assertEqual(st['events_total'], 80)
        self.assertEqual(st['events'][-1]['ts'], 79)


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
            cmd, local, bcast, assist = free_udp_ports(4)
            lc = C.LinkCore('FAKE', udp_local=local, udp_assistant=assist,
                            udp_broadcast=bcast, udp_cmd=cmd, agg_ms=0)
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
        cmd_port, local_port, bcast_port, assist_port = free_udp_ports(4)
        socks = []
        for _ in range(2):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind(('0.0.0.0', bcast_port))
            s.settimeout(2.0)
            socks.append(s)
        local = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        local.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        local.bind(('127.0.0.1', local_port))
        local.settimeout(2.0)
        FakeSerial.fail_remaining = 0
        FakeSerial.queue = [anocom.encode_frame(
            anocom.FUNC_ATTITUDE_EULER, struct.pack('<fff', 7, 8, 9))] * 60
        old = C.serial
        C.serial = types.SimpleNamespace(Serial=FakeSerial)
        try:
            lc = C.LinkCore('FAKE', udp_local=local_port, udp_assistant=assist_port,
                            udp_broadcast=bcast_port, udp_cmd=cmd_port, agg_ms=0)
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