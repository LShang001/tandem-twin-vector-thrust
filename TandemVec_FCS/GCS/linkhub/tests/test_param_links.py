"""@file test_param_links.py
@module LinkHub/参数链路测试
@brief 验证参数独立读回、E2 身份核对、上锁门禁和纯 USB 调试口参数访问行为。
@frame N/A
@units 无
"""

"""LinkHub 参数链路与飞控参数安全契约测试。

复现并锁定以下缺陷：
1. 固件 0xE1 写入只回 0x00 校验帧，LinkHub 错等 0xE1 数据帧导致每次写入误报失败。
2. uint8 参数负值/小数被 & 0xFF 静默回绕，服务端未核对 E2 名称与类型。
3. request(match=...) 事后才过滤、并发 waiter 互相凑满 expect 提前退出。
4. api_param_scan(batch<=0) 死循环或越界。
5. 恢复默认与参数保存不检查上锁、0xAB 假保存误报成功、UDP 回程写参数无门禁。
"""
from __future__ import annotations

import json
import socket
import struct
import threading
import time
import unittest
from types import SimpleNamespace
from urllib import error, request

from server_fixture import LinkHubServerTest
from linkhub.core import LinkCore  # noqa: E402
import anocom  # noqa: E402
import params as pm  # noqa: E402


def _check_frame(out_frame: bytes) -> bytes:
    body = out_frame[:-2]
    return anocom.encode_frame(
        anocom.FUNC_DATA_CHECK,
        bytes([out_frame[3], anocom.sum_check(body), anocom.add_check(body)]))


def _value_frame(pid: int, value, is_float=True) -> bytes:
    payload = struct.pack('<Hf', pid, float(value)) if is_float else struct.pack('<HB', pid, int(value))
    return anocom.encode_frame(anocom.FUNC_PARAM_WRITE_READ, payload)


def _info_frame(pid: int, name: str, is_float=True) -> bytes:
    code = anocom.ANO_FLOAT if is_float else anocom.ANO_UINT8
    raw = name.encode('ascii')
    payload = struct.pack('<HB', pid, code) + raw + b'\x00' * (20 - len(raw))
    return anocom.encode_frame(anocom.FUNC_PARAM_INFO, payload)


class FirmwareParamPeer:
    """按 ano_params.cpp 真实语义响应 AnoCom 请求的模拟飞控。"""

    def __init__(self, core, unlocked=False):
        self.core = core
        self.values = {}
        self.frames = []
        self.unlocked = unlocked
        self.drop_reads = False
        self.drop_writes = False
        self.lock = threading.RLock()
        for pid, name in enumerate(pm.expected_names()):
            self.values[pid] = 1.25 if pm.is_float_name(name) else 0

    def is_float(self, pid):
        return pm.is_float_name(pm.expected_names()[pid])

    def _push(self, raw):
        frame = anocom.Frame(raw[3], bytes(raw[6:-2]), raw[-2], raw[-1], True)
        self.core._ingest_frame(raw)
        return frame

    def request_many(self, frames, funcs, timeout=1.0, expect=None, match=None):
        replies = []
        for raw in frames:
            with self.lock:
                self.frames.append(raw)
                func = raw[3]
                payload = raw[6:-2]
                replies.append(_check_frame(raw))
                if func == anocom.FUNC_PARAM_WRITE_READ and len(payload) >= 3:
                    pid = payload[0] | (payload[1] << 8)
                    is_float = len(payload) >= 6
                    val = struct.unpack('<f', payload[2:6])[0] if is_float else payload[2]
                    if (not self.unlocked and not self.drop_writes and pid in self.values
                            and is_float == self.is_float(pid)):
                        self.values[pid] = val
                elif func == anocom.FUNC_PARAM_CMD and payload:
                    cmd = payload[0]
                    pid = payload[1] | (payload[2] << 8) if len(payload) >= 3 else payload[1]
                    if cmd == 0x02 and pid in self.values and not self.drop_reads:
                        replies.append(_value_frame(pid, self.values[pid], self.is_float(pid)))
                    elif cmd == 0x03 and pid in self.values:
                        replies.append(_info_frame(pid, pm.expected_names()[pid], self.is_float(pid)))
                    elif cmd == 0x10 and payload[1] == 0xAA and not self.unlocked:
                        for i, name in enumerate(pm.expected_names()):
                            meta = pm.meta_for(name) or {}
                            lo = meta.get('min')
                            self.values[i] = (float(lo) + 0.5) if (pm.is_float_name(name) and isinstance(lo, (int, float))) else 1
        out = {f: [] for f in funcs}
        for raw in replies:
            f = anocom.Frame(raw[3], raw[6:-2], raw[-2], raw[-1], True)
            if f.func in out and (match is None or match(f.payload)):
                out[f.func].append(f)
        for raw in replies:
            if raw[3] in funcs:
                self._push(raw)
        return out

    def send_raw(self, data):
        self.frames.append(data)
        return len(data)


class ParamHttp(LinkHubServerTest):
    def setUp(self):
        self.link = LinkCore('FAKE', 4000000, enable_broadcast=False)
        self.link.set_modules(self.service.M.profile_modules('full'))
        self.link.protocol = 'anocom'
        self.link._ser = SimpleNamespace(is_open=True, write=lambda b: len(b), flush=lambda: None)
        self.peer = FirmwareParamPeer(self.link)
        self.link.request_many = self.peer.request_many
        self.link.send_raw = self.peer.send_raw
        self.link._latest[6] = {'flight_mode': 0, 'unlocked': False}
        self.link._func_rx[6] = time.time()
        self.service.core = self.link
        self.addCleanup(setattr, self.service, 'core', None)

    def get_status(self, path):
        try:
            with request.urlopen(self.base + path, timeout=5) as r:
                return r.status, json.load(r)
        except error.HTTPError as e:
            with e:
                return e.code, json.load(e)

    def test_write_reads_back_independently(self):
        pid = pm.expected_names().index('att_roll.kp')
        st, body = self.post(f'/api/param/{pid}', {'value': 2.75})
        self.assertEqual(st, 200, body)
        self.assertTrue(body.get('ok'), body)
        self.assertAlmostEqual(body['value'], 2.75, places=5)
        self.assertTrue(body.get('verified'))
        self.assertEqual(self.peer.values[pid], 2.75)
        sent = [f for f in self.peer.frames if f[3] == anocom.FUNC_PARAM_CMD
                and f[6] == 0x02 and (f[7] | (f[8] << 8)) == pid]
        self.assertTrue(sent, '写入后必须主动发送 0xE0 CMD 0x02 独立读回')

    def test_write_rejected_by_board_is_not_reported_as_success(self):
        pid = pm.expected_names().index('att_roll.kp')
        self.peer.drop_writes = True
        st, body = self.post(f'/api/param/{pid}', {'value': 2.75})
        self.assertEqual(st, 200, body)
        self.assertFalse(body['ok'])
        self.assertEqual(body['value'], 1.25)
        self.assertIn(body.get('code'), ('readback_mismatch', 'readback_timeout', 'write_unacked'))

    def test_uint8_type_integer_and_bounds_enforced(self):
        pid = pm.expected_names().index('inertia_comp_mask')
        for bad in (-1, 1.5, 256, 4):
            st, body = self.post(f'/api/param/{pid}', {'value': bad})
            self.assertEqual(st, 400, (bad, st, body))
        st, body = self.post(f'/api/param/{pid}', {'value': 3})
        self.assertEqual(st, 200, body)
        self.assertTrue(body['ok'])
        self.assertEqual(body['value'], 3)

    def test_name_type_mismatch_aborts_before_write(self):
        pid = pm.expected_names().index('att_roll.kp')
        swapped = pm.expected_names()[pid + 1]
        base = self.peer.request_many

        def wrong_info(frames, funcs, timeout=1.0, expect=None, match=None):
            out = base(frames, funcs, timeout, expect, match)
            for f in out.get(anocom.FUNC_PARAM_INFO, []):
                f.payload = (f.payload[:2] + bytes([anocom.ANO_UINT8]) + swapped.encode().ljust(20, b'\0')[:20])
            return out

        self.link.request_many = wrong_info
        st, body = self.post(f'/api/param/{pid}', {'value': 2.5})
        self.assertEqual(st, 409, body)
        writes = [f for f in self.peer.frames if f[3] == anocom.FUNC_PARAM_WRITE_READ]
        self.assertFalse(writes)

    def test_scan_rejects_invalid_batch_and_bounds(self):
        for query in ('batch=0', 'batch=-3', 'start=-2', 'start=5&end=3', 'batch=1000'):
            st, body = self.get_status(f'/api/params/scan?{query}')
            self.assertEqual(st, 400, (query, st, body))

    def test_restore_requires_disarmed_and_verifies(self):
        self.link._latest[6] = {'unlocked': True}
        st, body = self.post('/api/params/restore', {})
        self.assertEqual(st, 409, body)
        self.assertFalse(any(f[3] == anocom.FUNC_PARAM_CMD and f[6] == 0x10 for f in self.peer.frames))
        self.link._latest[6] = {'unlocked': False}
        st, body = self.post('/api/params/restore', {})
        self.assertEqual(st, 200, body)
        self.assertTrue(body.get('verified'))

    def test_save_does_not_claim_0xab_persists(self):
        import contextlib
        from linkhub import param_ops

        @contextlib.contextmanager
        def fake_session(core):
            import queue
            port = SimpleNamespace(timeout=4.0, reset_input_buffer=lambda: None, cancel=threading.Event())
            chunks = queue.Queue()
            port.chunks = chunks
            replies = {
                'DBG': b'[DBG] Debug mode ON\r\n',
                'health': b'[DBG] veh=CoaxialVTVL mode=0 unlock=0 uptime_s=12\r\n',
                'param save': b'[DBG] param save: OK (verified readback)\r\n',
            }

            def write(data):
                cmd = data.decode().strip()
                chunks.put(replies[cmd])
                return len(data)

            port.write = write
            port.buf = bytearray()
            # read_until 直接消费队列
            def read_until(marker, limit):
                data = chunks.get(timeout=2)
                return data
            port.read_until = read_until
            yield port

        orig = param_ops.save_flash
        param_ops.save_flash = lambda c: orig(c, fake_session)
        try:
            st, body = self.post('/api/params/save', {})
        finally:
            param_ops.save_flash = orig
        self.assertEqual(st, 200, body)
        self.assertTrue(body.get('persisted'), body)
        self.assertFalse(any(f[3] == anocom.FUNC_PARAM_CMD and f[6] == 0x10 and f[7] == 0xAB
                             for f in self.peer.frames),
                         '0xAB 在固件里不写 Flash，不得作为持久化手段发送')

    def test_raw_send_blocks_param_write_while_unlocked(self):
        self.link._latest[6] = {'unlocked': True}
        write = anocom.cmd_write_param(0, 9.9).hex()
        st, _ = self.post('/api/raw', {'hex': write})
        self.assertEqual(st, 409)
        st, _ = self.post('/api/send', {'func': 0xE0, 'payload_hex': '10 aa 00'})
        self.assertEqual(st, 409)


class CoreWaitersAndUplink(unittest.TestCase):
    def _core(self):
        c = LinkCore('FAKE', enable_broadcast=False)
        c.protocol = 'anocom'
        written = []
        c._ser = SimpleNamespace(is_open=True, write=lambda b: written.append(b) or len(b), flush=lambda: None)
        return c, written

    def test_request_match_filters_during_wait(self):
        c, _ = self._core()

        def emit():
            time.sleep(0.05)
            wrong = anocom.Frame(0xE2, struct.pack('<HB', 2, 8) + b'x\0'.ljust(20, b'\0'), 0, 0, True)
            right = anocom.Frame(0xE2, struct.pack('<HB', 7, 8) + b'y\0'.ljust(20, b'\0'), 0, 0, True)
            with c._lock:
                for w in list(c._waiters):
                    for f in (wrong, right):
                        if w['func'] == f.func and (w.get('match') is None or w['match'](f.payload)):
                            w['frames'].append(f)
                            w['hit'] = True
                            w['event'].set()

        threading.Thread(target=emit, daemon=True).start()
        got = c.request(anocom.cmd_read_param_info(7), 0xE2, timeout=0.5,
                        match=lambda p: p[:2] == struct.pack('<H', 7))
        self.assertIsNotNone(got)
        self.assertEqual(got.payload[:2], b'\x07\x00')

    def test_request_many_match_isolates_waiters(self):
        c, _ = self._core()
        done_a, done_b = {}, {}

        def run_a():
            done_a.update(c.request_many(
                [anocom.cmd_read_param_value(0)], [0xE1], timeout=0.6, expect=1,
                match=lambda p: (p[0] | (p[1] << 8)) == 0))

        def run_b():
            done_b.update(c.request_many(
                [anocom.cmd_read_param_value(1)], [0xE1], timeout=0.6, expect=1,
                match=lambda p: (p[0] | (p[1] << 8)) == 1))

        ta, tb = threading.Thread(target=run_a), threading.Thread(target=run_b)
        ta.start(); tb.start()
        time.sleep(0.05)
        f0 = anocom.Frame(0xE1, struct.pack('<Hf', 0, 1.0), 0, 0, True)
        f1 = anocom.Frame(0xE1, struct.pack('<Hf', 1, 2.0), 0, 0, True)
        with c._lock:
            for w in list(c._waiters):
                for f in (f1, f0):
                    if w['func'] == f.func and (w.get('match') is None or w['match'](f.payload)):
                        w['frames'].append(f)
                        w['hit'] = True
                        w['event'].set()
        ta.join(2); tb.join(2)
        self.assertEqual([x.payload[:2] for x in done_a[0xE1]], [b'\x00\x00'])
        self.assertEqual([x.payload[:2] for x in done_b[0xE1]], [b'\x01\x00'])

    def test_udp_uplink_policy(self):
        c, written = self._core()
        c._latest[6] = {'unlocked': False}
        c._func_rx[6] = time.time()
        write_frame = anocom.cmd_write_param(0, 9.9)
        read_frame = anocom.cmd_read_param_value(0)
        restore = anocom.cmd_param_restore_defaults()
        self.assertFalse(c.uplink_frame_allowed(write_frame, ('192.168.1.50', 5000)))
        self.assertFalse(c.uplink_frame_allowed(restore, ('192.168.1.50', 5000)))
        self.assertFalse(c.uplink_frame_allowed(restore, ('127.0.0.1', 5000)))
        self.assertTrue(c.uplink_frame_allowed(read_frame, ('192.168.1.50', 5000)))
        self.assertTrue(c.uplink_frame_allowed(write_frame, ('127.0.0.1', 5000)))
        c._latest[6] = {'unlocked': True}
        self.assertFalse(c.uplink_frame_allowed(write_frame, ('127.0.0.1', 5000)))


if __name__ == '__main__':
    unittest.main()
