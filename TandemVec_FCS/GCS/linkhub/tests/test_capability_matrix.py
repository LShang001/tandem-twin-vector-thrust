"""@file test_capability_matrix.py
@module LinkHub/天枢能力矩阵测试
@brief 校验天枢 REST 路由、DBG 命令和面板覆盖声明与实际实现一致且白名单自检无遗漏。
@frame N/A
@units 无

LinkHub/天枢 全功能覆盖矩阵与扩展工具测试。

验证：
1. LinkHub 所有 HTTP 路由和飞控 DBG 一级命令 100% 在覆盖矩阵中有明确去向。
2. DBG 白名单中的命令在固件主控制台或子模块（如 rc_receiver.cpp 的 rc）中确实存在。
3. 新增的设备/参数/快照/频谱/时频/记录库工具在本地模拟数据上正确运行。
4. 模型不能读取未附加文件、不能执行非白名单 DBG 命令、不能绕过确认。
"""

from __future__ import annotations

import math
import queue
import re
import struct
import sys
import threading
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock

from server_fixture import GCS_DIR  # 触发 server 路径配置
sys.path.insert(0, str(GCS_DIR / 'server'))
sys.path.insert(0, str(GCS_DIR / 'linkhub'))

import anocom
import params
from linkhub.core import LinkCore
from linkhub.assistant.capabilities import HTTP_POLICY, VIEW_WIDGETS, audit
from linkhub.assistant.context import Context
from linkhub.assistant.registry import GROUPS, create_registry
from linkhub.assistant.operations import DBG_WHITELIST


class CapabilityMatrix(unittest.TestCase):
    def test_firmware_dbg_and_http_routes_complete(self):
        result = audit()
        self.assertEqual(result['missing_firmware_dbg_tokens'], [])
        self.assertEqual(result['missing_linkhub_routes'], [])
        self.assertTrue(result['complete'])
        self.assertGreaterEqual(result['firmware_dbg_token_count'], 40)
        self.assertGreaterEqual(result['linkhub_routes_count'], 65)

    def test_http_policy_has_no_phantom_routes(self):
        from server_fixture import LinkHubServerTest
        created_here = not hasattr(LinkHubServerTest, 'service')
        if created_here:
            LinkHubServerTest.setUpClass()
        self.addCleanup(lambda: LinkHubServerTest.tearDownClass() if created_here else None)
        from linkhub.assistant.capabilities import _live_route_paths
        live = set(_live_route_paths(LinkHubServerTest.service.app))
        prefixes = ('/api/agent/', '/plugins/', '/twin-assets/')
        for path in HTTP_POLICY:
            ok = path in live or path in ('/', '/api/agent', '/plugins', '/twin-assets') or any(path.startswith(pre) for pre in prefixes)
            self.assertTrue(ok, f'HTTP_POLICY 声明了运行时并不存在的路径 {path}')

    def test_audit_packaged_mode_never_false_green_on_empty_routes(self):
        """打包环境无源码时仍返回真实计数，且空路由或漏声明路由一律 complete=False。"""
        from server_fixture import LinkHubServerTest
        created_here = not hasattr(LinkHubServerTest, 'service')
        if created_here:
            LinkHubServerTest.setUpClass()
        self.addCleanup(lambda: LinkHubServerTest.tearDownClass() if created_here else None)
        app = LinkHubServerTest.service.app
        packaged = audit(app=app, scan_source=False)
        self.assertTrue(packaged['complete'])
        self.assertEqual(packaged['audit_source']['linkhub_routes'], 'runtime_app_routes')
        self.assertEqual(packaged['audit_source']['firmware_dbg'], 'packaged_baseline')
        self.assertGreater(packaged['linkhub_routes_count'], 60)
        self.assertGreater(packaged['firmware_dbg_token_count'], 40)

        empty = audit(app=object(), repo_root=Path('Z:/nonexistent-audit-root'), scan_source=False)
        self.assertFalse(empty['complete'], '空路由集合绝不能给出 complete=True')

        bogus = SimpleNamespace(routes=list(app.routes) + [SimpleNamespace(path='/api/unregistered_probe_test')])
        unknown = audit(app=bogus, scan_source=False)
        self.assertFalse(unknown['complete'])
        self.assertIn('/api/unregistered_probe_test', unknown['missing_linkhub_routes'])

    def test_dbg_whitelist_commands_exist_in_firmware(self):
        base = Path(GCS_DIR).parent / 'src'
        comm = (base / 'communication.cpp').read_text(encoding='utf-8')
        rc_src = (base / 'rc_receiver.cpp').read_text(encoding='utf-8')
        self.assertIn('rc', DBG_WHITELIST)
        self.assertIn("line[0] == 'r' && line[1] == 'c'", rc_src)
        self.assertIn('handleRcDebugCommand(serial, line)', comm)
        for label, wire in DBG_WHITELIST.items():
            tok = wire.split()[0]
            if tok == 'rc':
                continue
            # 命令首 token 必须在 communication.cpp 的分派里出现（含 help 文本或 strcmp）
            self.assertIn(f'"{tok}', comm, f'DBG 命令 {wire} 未在固件主控制台分派中找到')

class ManagementTools(unittest.TestCase):
    def setUp(self):
        folder = Path(self.enterContext(TemporaryDirectory(dir=Path(__file__).resolve().parents[4] / 'tmp')))
        self.folder = folder
        core = self.core = LinkCore('FAKE', 4000000, enable_broadcast=False)
        core.set_modules(['relay', 'monitor', 'record', 'analysis', 'params', 'diag', 'calib', 'alarm', 'mavlink'])
        core.protocol = 'anocom'
        core._ser = SimpleNamespace(is_open=True)
        self.host = SimpleNamespace(core=core, OUTPUT_DIR=folder, pm=params,
                                    _link_lock=threading.Lock(), load_config=lambda: {})
        self.confirm = Mock(return_value=True)
        # 合成两份 10Hz 正弦与 25Hz 正弦叠加数据
        for idx, (a, b) in enumerate(((1.0, 0.0), (1.0, 0.8)), 1):
            rows = ['t_ms,gyro_x_dps,gyro_y_dps,unattached_secret_val']
            for i in range(2000):
                t = i * 0.005
                v1 = a * math.sin(2 * math.pi * 10 * t) + b * math.sin(2 * math.pi * 25 * t)
                v2 = 0.6 * a * math.sin(2 * math.pi * 10 * t)
                rows.append(f'{i*5},{v1:.4f},{v2:.4f},9999')
            (folder / f'log{idx}.csv').write_text('\n'.join(rows) + '\n', encoding='utf-8')
        (folder / 'unattached.csv').write_text('t_ms,secret\n1,1\n', encoding='utf-8')
        self.ctx = Context(self.host, GROUPS, ['log1.csv', 'log2.csv'], lambda: False, self.confirm)
        self.reg = create_registry()

    def call(self, name, **kw):
        return self.reg.invoke(self.ctx, name, kw)

    def test_matrix_and_human_handoff_tools(self):
        m = self.call('coverage_matrix')
        self.assertTrue(m['complete'])
        self.assertEqual(m['missing_firmware_dbg_tokens'] if 'missing_firmware_dbg_tokens' in m else [], [])
        h = self.call('open_human_action', target='upload_record')
        self.assertEqual(h['view'], 'record')
        self.assertEqual(h['widget'], 'record')
        self.assertEqual(h['action'], 'open_widget')

    def test_record_library_lists_names_but_content_requires_attachment(self):
        lib = self.call('record_library')
        names = {r['name'] for r in lib['recent']}
        self.assertIn('unattached.csv', names)
        # 但模型只凭文件名调用 channel_stats(source='A') 只能读 A，无法指定 unattached.csv
        with self.assertRaises(ValueError):
            self.reg.invoke(self.ctx, 'channel_stats', {'names': ['secret'], 'source': 'unattached.csv'})
        out = self.call('channel_stats', names=['gyro_x_dps'], source='A', start=0, end=2)
        self.assertIn('gyro_x_dps', out['channels'])

    def test_spectra_comparison_and_spectrogram(self):
        res = self.call('compare_spectra', names=['gyro_x_dps', 'gyro_y_dps'], source='A', start=0, end=10)
        self.assertEqual(res['n_compared'], 2)
        self.assertTrue(res['common'], '两通道共享 10Hz 共模峰应被识别')
        self.assertTrue(any(abs(c['freq_hz'] - 10) < 1.5 for c in res['common']))
        sg = self.call('spectrogram_summary', channel='gyro_x_dps', source='B', start=0, end=10)
        self.assertEqual(sg['channel'], 'gyro_x_dps')
        self.assertGreater(sg['dominant_freq_median_hz'], 5)

    def test_map_status_never_leaks_credentials(self):
        self.host.load_config = lambda: {'map_credentials': {'tianditu': 'TOP_SECRET_TOKEN_123'}}
        m = self.call('map_status')
        self.assertNotIn('TOP_SECRET_TOKEN_123', str(m))
        self.assertIn('sources', m)

    def test_parameter_snapshot_list_and_compare_offline_cache(self):
        self.core._ser = None  # 离线缓存测试：core.running=False 走本地快照分支
        # flat_snapshot 合并所有字段；先测试离线缓存路径（未在线连接时不读串口）
        # flat_snapshot 的键需与参数名一致才纳入快照
        # 直接给 core._latest 赋这两个键（模拟 telemetry cache 字段名）
        self.core._latest = {'x': {'att_roll.kp': 2.0, 'rate_roll.kp': 4.0}}  # type: ignore
        snap1 = self.call('parameter_snapshot', action='save', names=['att_roll.kp', 'rate_roll.kp'])
        self.assertIn('saved', snap1)
        time.sleep(0.005)
        self.core._latest = {'x': {'att_roll.kp': 2.5, 'rate_roll.kp': 4.0}}  # type: ignore
        snap2 = self.call('parameter_snapshot', action='save', names=['att_roll.kp', 'rate_roll.kp'])
        listed = self.call('parameter_snapshot', action='list')
        self.assertEqual(len(listed['snapshots']), 2)
        cmp = self.call('parameter_snapshot', action='compare', a=snap1['saved'], b=snap2['saved'])
        self.assertEqual(cmp['changed_count'], 1)
        self.assertEqual(cmp['changes'][0]['name'], 'att_roll.kp')
        with self.assertRaises(ValueError):
            self.call('parameter_snapshot', action='compare', a='../../etc/passwd', b=snap2['saved'])

    def test_read_parameters_and_device_identity_with_fake_frames(self):
        values = {pid: (2.25 if params.is_float_name(n) else 0) for pid, n in enumerate(params.expected_names())}

        def fake_request_many(frames, funcs, timeout=1.0, expect=None, match=None):
            out = {f: [] for f in funcs}
            for raw in frames:
                p = raw[6:-2]
                if raw[3] == 0xE0 and p[0] == 0x03:
                    pid = p[1] | (p[2] << 8)
                    nm = params.expected_names()[pid].encode('ascii')
                    t = anocom.ANO_FLOAT if params.is_float_name(params.expected_names()[pid]) else anocom.ANO_UINT8
                    payload = struct.pack('<HB', pid, t) + nm.ljust(20, b'\0')
                    fn = 0xE2
                elif raw[3] == 0xE0 and p[0] == 0x02:
                    pid = p[1] | (p[2] << 8)
                    nm = params.expected_names()[pid]
                    payload = (struct.pack('<Hf', pid, float(values[pid])) if params.is_float_name(nm)
                               else struct.pack('<HB', pid, int(values[pid])))
                    fn = 0xE1
                elif raw[3] == 0xE0 and p[0] == 0x00:
                    payload = bytes([5]) + struct.pack('<hhhh', 1, 5, 0, 1) + b'UniGNC-FCS'
                    fn = 0xE3
                else:
                    continue
                if fn in out and (match is None or match(payload)):
                    out[fn].append(SimpleNamespace(payload=payload))
            return out

        self.core.request_many = fake_request_many
        out = self.call('read_parameters', names=['att_roll.kp', 'nonexistent.param'])
        self.assertEqual(out['count'], 1)
        self.assertEqual(out['parameters'][0]['value'], 2.25)
        self.assertEqual(out['unknown_names'], ['nonexistent.param'])
        info = self.call('device_identity')
        self.assertEqual(info['sw_ver'], 5)
        self.assertEqual(info['dev_name'], 'UniGNC-FCS')

    def test_flight_diagnostic_rejects_non_whitelist(self):
        # 非白名单的持久化/修改命令在枚举校验阶段即被拒绝
        with self.assertRaises(ValueError):
            self.call('flight_diagnostic', command='param save')


if __name__ == '__main__':
    unittest.main()
