"""@file test_ultimate.py @module LinkHub/终极版全双工与访问模式测试
@brief 覆盖定向单播、跨平台子网广播、开放上行、无码开放模式热切换与任务/参数全双工并发。
@details 使用模拟串口与回环 HTTP 服务，不访问实物飞控。
@frame N/A
@units Hz、s、B
@ref LinkHub README
"""
from __future__ import annotations

import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
from urllib import error as urlerr

from server_fixture import LinkHubServerTest
from linkhub.core import LinkCore, parse_unicast_targets, _subnet_broadcasts
from linkhub import mission as mission_mod
from linkhub import param_ops as PO
from linkhub.core import anocom


class PureHelpers(unittest.TestCase):
    def test_parse_unicast_targets_dedup_and_validation(self):
        items = parse_unicast_targets(['192.168.0.75:19003', '192.168.0.75:19003', ('10.8.0.2', 19004)])
        self.assertEqual(items, [('192.168.0.75', 19003), ('10.8.0.2', 19004)])
        for bad in (['bad-item'], ['127.0.0.1:80'], ['ip:99999'], [123]):
            with self.assertRaises(ValueError):
                parse_unicast_targets(bad)

    def test_subnet_broadcasts_cross_platform_pairs(self):
        b = _subnet_broadcasts([
            ('192.168.0.75', '255.255.255.0'),
            ('10.8.0.6', '255.255.255.0'),
            ('127.0.0.1', '255.0.0.0'),
            ('8.8.8.8', '0.0.0.0'),
            ('192.168.1.5', '255.255.255.0'),
        ])
        self.assertIn('192.168.0.255', b)
        self.assertIn('10.8.0.255', b)
        self.assertIn('192.168.1.255', b)
        self.assertFalse(any(x.startswith('127.') for x in b))
        self.assertNotIn('255.255.255.255', b)

    def test_flush_sends_unicast_without_broadcast(self):
        core = LinkCore('FAKE', 4000000, enable_broadcast=False, udp_unicast=['192.168.0.208:19003'])
        self.addCleanup(core.stop)
        core._tx_sock = Mock()
        core._tx_counts = {}
        core._flush([b'\xab\x01'])
        kinds = list(core._tx_counts.keys())
        self.assertIn('unicast:192.168.0.208:19003', kinds)
        targets = [c.args[1] for c in core._tx_sock.sendto.call_args_list]
        self.assertIn(('192.168.0.208', 19003), targets)
        self.assertFalse(any(t[0] == '255.255.255.255' for t in targets))


class FullDuplex(unittest.TestCase):
    def test_uplink_open_policy_respects_hil_owner(self):
        core = LinkCore('FAKE', 4000000, enable_broadcast=False, open_uplink=True)
        self.addCleanup(core.stop)
        frame = anocom.encode_frame(anocom.FUNC_PARAM_CMD, bytes([0x10]))  # 默认模式下禁发的参数帧类型
        self.assertTrue(core.uplink_frame_allowed(frame, ('192.168.0.208', 50000)))
        core._bench_owner = object()
        self.assertFalse(core.uplink_frame_allowed(frame, ('192.168.0.208', 50000)))
        core._bench_owner = None
        core.open_uplink = False
        self.assertFalse(core.uplink_frame_allowed(frame, ('192.168.0.208', 50000)))

    def test_exchange_once_does_not_hold_serial_lock_while_waiting(self):
        lock = threading.RLock()
        held_flags = []
        fake_frame = object()

        def fake_request(frame, want, timeout=0.2, match=None):
            held_flags.append(lock._is_owned())
            return fake_frame

        link = SimpleNamespace(
            _serial_write_lock=lock, _ser=SimpleNamespace(is_open=True), running=True,
            protocol='anocom', _mode='telemetry', _board_port=None, _replay=None,
            modules={'monitor'}, request=fake_request)
        with patch.object(mission_mod.anocom, 'mission_reply',
                          side_effect=lambda p: {'op': 2, 'echo': 7} if p == b'ok' else None):
            # matches 走 mission_reply；返回帧先按假 payload 处理
            fake_reply_frame = SimpleNamespace(payload=b'ok')
            def fake_req2(frame, want, timeout=0.2, match=None):
                held_flags.append(lock._is_owned())
                return fake_reply_frame if match(b'ok') else None
            link.request = fake_req2
            out = mission_mod._exchange_once(link, link._ser, b'\x02\x02x', 2, 7, 0.05)
        self.assertEqual(held_flags, [False])
        self.assertEqual(out, {'op': 2, 'echo': 7})

    def test_concurrent_mission_and_param_requests_share_monitor(self):
        """模拟 FC 即时回包线程：任务与参数请求并发 40 次互不抢包，监测帧同时持续解码。"""
        core = LinkCore('FAKE', 4000000, enable_broadcast=False)
        self.addCleanup(core.stop)

        def on_write(data):
            raw = bytes(data)
            func = raw[3]
            payload = raw[6:-2]
            if func == 0x77:
                core._ingest_frame(anocom.encode_frame(0xF7, b'M' + payload))
            elif func == 0x78:
                core._ingest_frame(anocom.encode_frame(0xE1, b'P' + payload))

        fake_ser = SimpleNamespace(is_open=True, write=on_write, flush=lambda: None)
        core._ser = fake_ser
        core.protocol = 'anocom'

        errors = []
        counts = {'m': 0, 'p': 0}

        def mission_worker():
            try:
                for i in range(40):
                    token = bytes([i])
                    r = core.request(anocom.encode_frame(0x77, token), 0xF7, timeout=0.5,
                                     match=lambda p, t=token: p == b'M' + t)
                    if r is None or r.payload != b'M' + token:
                        raise AssertionError('mission reply mismatch')
                    counts['m'] += 1
            except Exception as exc:  # pragma: no cover
                errors.append(exc)

        def param_worker():
            try:
                for i in range(40):
                    token = bytes([i, i + 1])
                    r = core.request(anocom.encode_frame(0x78, token), 0xE1, timeout=0.5,
                                     match=lambda p, t=token: p == b'P' + t)
                    if r is None or r.payload != b'P' + token:
                        raise AssertionError('param reply mismatch')
                    counts['p'] += 1
            except Exception as exc:  # pragma: no cover
                errors.append(exc)

        def monitor_feed():
            for _ in range(60):
                core._ingest_frame(anocom.encode_frame(3, bytes([1, 2, 3, 4])))
                time.sleep(0.001)

        threads = [threading.Thread(target=mission_worker), threading.Thread(target=param_worker),
                   threading.Thread(target=monitor_feed)]
        for t in threads: t.start()
        for t in threads: t.join(5.0)
        self.assertFalse(errors, str(errors))
        self.assertEqual(counts, {'m': 40, 'p': 40})
        self.assertGreaterEqual(core._funcs.get(3, 0), 60)


class OpenAccessServer(LinkHubServerTest):
    def setUp(self):
        self.core = self.service.core = LinkCore('COM_FAKE', 4000000, enable_broadcast=False)
        self.core.set_modules(self.service.M.profile_modules('ultimate'))
        self.core.protocol = 'anocom'
        self.core._ser = SimpleNamespace(is_open=True, write=lambda d: len(d), flush=lambda: None)
        self.service.update_config(dict(pairing_code='234567', write_protect=True))
        self.enterContext(patch.dict(self.service.runtime,
                                     gateway=True, gateway_serial='TEST', access_mode='paired'))
        self.addCleanup(self._restore_core)
        self.addCleanup(self.service.agent_hub.close)

    def _restore_core(self):
        self.core._ser = None
        if self.service.core is self.core:
            self.service.core = None

    def remote(self, path, body=None, code=''):
        headers = {'Content-Type': 'application/json'}
        if code:
            headers['X-LinkHub-Code'] = code
        data = None if body is None else __import__('json').dumps(body).encode()
        with patch.object(self.service, '_is_loopback', return_value=False):
            try:
                from urllib import request
                with request.urlopen(request.Request(self.base + '/api/' + path, headers=headers, data=data),
                                     timeout=3) as r:
                    return r.status, __import__('json').load(r)
            except urlerr.HTTPError as e:
                with e:
                    return e.code, __import__('json').load(e)

    def test_open_mode_removes_remote_gates_and_switches_back(self):
        # 默认 paired 模式：无配对码的远端写被拦截
        self.assertEqual(self.remote('raw', {'hex': 'ab'})[0], 403)
        self.assertEqual(self.remote('pairing')[0], 403)

        # 本机切换到 open 模式
        st, cfg = self.post('/api/config', {'access_mode': 'open',
                                           'udp_unicast_targets': ['192.168.0.208:19003', '192.168.0.208:19003']})
        self.assertEqual(st, 200, cfg)
        self.assertEqual(self.service.runtime.get('access_mode'), 'open')
        self.assertTrue(self.core.open_uplink)
        self.assertEqual(self.core.udp_unicast, [('192.168.0.208', 19003)])

        self.assertEqual(self.remote('pairing')[0], 200)
        self.assertEqual(self.remote('pairing')[1].get('enabled'), False)

        sc, raw = self.remote('raw', {'hex': 'ab 05 ff e0 05 00 00 00 00 00 00 94 a5'})
        self.assertEqual(sc, 200, raw)
        self.assertTrue(raw.get('ok'))
        self.assertEqual(raw.get('sent'), 13)

        sc, snd = self.remote('send', {'func': int(anocom.FUNC_MISSION), 'payload_hex': '0000'})
        self.assertEqual(sc, 200, snd)
        self.assertTrue(snd.get('ok'))

        with patch.object(PO, 'set_param', return_value={'ok': True, 'verified': True}):
            self.assertEqual(self.remote('param/0', {'value': 4.25, 'is_float': True})[0], 200)

        sc, ag = self.remote('agent/status')
        self.assertEqual(sc, 200, ag)
        self.assertTrue(ag.get('local'))
        self.assertEqual(len(ag.get('groups', {})), 10)

        # 任务接口不占 _link_lock：主线程持有 _link_lock 时远端请求仍须在超时内返回
        self.service._link_lock.acquire()
        try:
            t0 = time.monotonic()
            sc, body = self.remote('mission/control', {'action': 'connect', 'data': {'confirm': 'WRONG'}})
            dt = time.monotonic() - t0
        finally:
            self.service._link_lock.release()
        self.assertLess(dt, 2.0)
        self.assertEqual(sc, 400)
        self.assertFalse(body.get('need_code'))

        # 热切换回 paired 后恢复写保护
        st, _ = self.post('/api/config', {'access_mode': 'paired'})
        self.assertEqual(st, 200)
        self.assertEqual(self.remote('raw', {'hex': 'ab'})[0], 403)


class GcsProtocolUnit(unittest.TestCase):
    def test_mav_storage_only_on_explicit_save(self):
        core = Mock(protocol='mavlink')
        core._disarmed_proof = None
        with patch.object(PO, '_mav_save_flash') as save, patch.object(PO, 'ensure_disarmed') as guard:
            with self.assertRaises(PO.ParamError):
                PO.ensure_disarmed_via_dbg(core)
            save.assert_not_called()
            PO.save_flash(core)
            guard.assert_called_once()
            save.assert_called_once_with(core)

    def test_mav_short_names_and_identity(self):
        names = PO.pm.expected_names()
        self.assertEqual(len(names), len({PO._mav_name16(n) for n in names}))
        msg = Mock(param_index=3, param_id='att_roll.omin')
        msg.get_type.return_value = 'PARAM_VALUE'
        msg.get_srcSystem.return_value = msg.get_srcComponent.return_value = 1
        self.assertTrue(PO._mav_match_param_value(msg, 3, 'att_roll.out_min'))
        self.assertFalse(PO._mav_match_param_value(msg, 3, 'att_roll.out_max'))

    def test_pack_and_parse_layout_exact(self):
        import struct as st
        from linkhub.gcs_control import pack_request, parse_reply, GcsLink, REQ_STRUCT, RESP_STRUCT
        self.assertEqual(REQ_STRUCT.size, 20)
        self.assertEqual(RESP_STRUCT.size, 32)
        p = pack_request(11, 0x1234, 1.5, -0.5, 0.25, -10.0)
        self.assertEqual(len(p), 20)
        self.assertEqual(p[0], 1)
        self.assertEqual(p[1], 11)
        self.assertEqual(p[2:4], b'\x34\x12')
        vals = st.unpack('<4f', p[4:20])
        self.assertAlmostEqual(vals[0], 1.5, places=5)
        rep = RESP_STRUCT.pack(1, 11, 0x1234, 0, 0x01 | 0x20, 2, 1, 3.25, 0.6, 0.5, 0.1, 0.0, 20.0)
        d = parse_reply(rep)
        self.assertTrue(d['ok_cmd'] and d['session_active'] and not d['armed'])
        self.assertEqual(d['ctrl_mode'], 2)
        self.assertAlmostEqual(d['height_m'], 3.25, places=4)

    def test_gcslink_dual_transport_dispatch(self):
        from linkhub.gcs_control import GcsLink, pack_request, RESP_STRUCT
        import struct as st

        # AnoCom 路径：走 core.request(want 0xC5)
        core_a = Mock()
        core_a.protocol = 'anocom'

        def fake_req(frame, want, timeout=0.2, match=None):
            self.assertEqual(want, 0xC5)
            seq = frame[6:8]  # AnoCom 头 6B 之后是 20B 负载的前两字节序号（验证长度即可）
            payload = RESP_STRUCT.pack(1, frame[6 - 0], 0, 0, 0, 0, 0, 0.0, 0, 0, 0, 0, 0.0) if False else None
            # 直接从 frame 中提取 cmd 与 seq：AnoCom encode_frame 负载位于 6:-2
            body = frame[6:-2]
            cmd = body[1]
            seq_b = body[2:4]
            rp = bytearray(RESP_STRUCT.pack(1, cmd, 1, 0, 0x03, 1, 1, 5.0, 1, 2, 3, 0, 5))
            rp[2:4] = seq_b
            self.assertTrue(match(bytes(rp)))
            return SimpleNamespace(payload=bytes(rp))

        core_a.request.side_effect = fake_req
        out = GcsLink().execute(core_a, 'altitude', 5.0, 0.0)
        self.assertTrue(out['ok_cmd'])
        self.assertEqual(out['transport'], 'anocom')

        # MAVLink 路径：走 core.mavlink_request 并带 seq 匹配
        core_m = Mock()
        core_m.protocol = 'mavlink'

        def fake_mreq(raw, match, timeout=0.2):
            self.assertIsInstance(raw, bytes)
            # 用 pymavlink 解析发出的 TUNNEL 包验证 payload_type
            from linkhub.mavlink_input import mavlink2
            parser = mavlink2.MAVLink(None)
            msg = parser.parse_char(raw)
            self.assertEqual(msg.get_type(), 'TUNNEL')
            self.assertEqual(int(msg.payload_type), 0x4743)
            pl = list(msg.payload)[:20]
            seq_b = bytes(pl[2:4])
            rp = bytearray(RESP_STRUCT.pack(1, pl[1], 0, 0, 0x01, 4, 0, 2.0, 4, 0, 0, 0, -1))
            rp[2:4] = seq_b
            tm = mavlink2.MAVLink_tunnel_message(
                target_system=255, target_component=190, payload_type=0x4743,
                payload_length=32, payload=bytes(rp).ljust(128, b'\x00'))
            self.assertFalse(match(tm))
            tm = parser.parse_char(tm.pack(mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)))
            self.assertTrue(match(tm))
            return tm

        core_m.mavlink_request.side_effect = fake_mreq
        out_m = GcsLink().execute(core_m, 'status')
        self.assertTrue(out_m['ok_cmd'])
        self.assertEqual(out_m['transport'], 'mavlink')


if __name__ == '__main__':
    unittest.main()
