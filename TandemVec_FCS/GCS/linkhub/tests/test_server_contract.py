# -*- coding: utf-8 -*-
"""服务端契约测试：caps 清单 / 布局同步 / 配对码 / 写保护判定。

在临时配置目录和系统分配的回环端口上运行。

@file test_server_contract.py
@module LinkHub/HTTP 测试
@brief 核对配置、布局、配对码和能力端点。
@details 用真实回环请求覆盖并发落盘及保存失败路径。
@frame N/A
@units N/A
"""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import types
import unittest
from unittest.mock import patch
from urllib import request
from urllib.error import HTTPError

from server_fixture import LinkHubServerTest


def _req(host, code=None):
    return types.SimpleNamespace(
        client=types.SimpleNamespace(host=host),
        headers={'x-linkhub-code': code} if code else {},
        method='POST', url=types.SimpleNamespace(path='/api/params'))


class ServerContract(LinkHubServerTest):
    def test_caps_lists_new_endpoints(self):
        paths = {e['path'] for e in self.get('/api/caps')['http']}
        for p in ('/api/layout', '/api/link/doc', '/api/pairing',
                  '/api/plugins', '/api/widgets', '/api/mavlink'):
            self.assertIn(p, paths)

    def test_layout_roundtrip(self):
        items = [{'id': 'pfd', 'w': 6, 'h': 2.3}]
        st, d = self.post('/api/layout', {'page': 'unittest', 'v': 5,
                                         'cols': 72, 'items': items})
        self.assertEqual(st, 200)
        # 键带网格档位：桌面 72 列与平板 24 列各存一份，互不覆盖
        self.assertEqual(d.get('key'), 'unittest@72')
        got = self.get('/api/layout')['layouts']['unittest@72']
        self.assertEqual(got['items'], items)
        self.assertEqual(got['v'], 5)
        self.assertEqual(got['cols'], 72)
        self.assertGreater(got['ts'], 0)
        # 另一个档位写同一 page 不应覆盖 72 列那份
        self.post('/api/layout', {'page': 'unittest', 'v': 5, 'cols': 24, 'items': items[:1]})
        lays = self.get('/api/layout')['layouts']
        self.assertEqual(lays['unittest@72']['items'], items)
        self.assertEqual(len(lays['unittest@24']['items']), 1)

    def test_failed_layout_save_keeps_existing_config(self):
        config_path = self.service._config_path()
        self.post('/api/layout', {'page': 'keep.desktop', 'items': []})
        previous = config_path.read_bytes()
        with patch.object(type(config_path), 'replace', side_effect=PermissionError('test')):
            with self.assertLogs(self.service.__name__, level='WARNING'):
                status, body = self.post('/api/layout', {'page': 'failed.desktop', 'items': []})
        self.assertEqual(status, 500)
        self.assertFalse(body['ok'])
        self.assertEqual(config_path.read_bytes(), previous)
        self.assertEqual(list(config_path.parent.glob('.config-*.tmp')), [])

    def test_concurrent_layout_and_settings_updates(self):
        requests = [('/api/layout', {'page': f'race-{n}.desktop', 'v': 5, 'items': []})
                    for n in range(16)]
        requests.append(('/api/config', {'write_protect': True}))
        with ThreadPoolExecutor(max_workers=8) as pool:
            responses = list(pool.map(lambda args: self.post(*args), requests))
        for status, body in responses:
            self.assertEqual(status, 200, body)
            self.assertTrue(body['ok'], body)

        config = self.service.load_config()
        self.assertIs(config.get('write_protect'), True)
        self.assertLessEqual({body['page'] for _, body in requests[:-1]},
                             config.get('layouts', {}).keys())

    def test_pairing_loopback_only_and_six_digits(self):
        d = self.get('/api/pairing')
        self.assertTrue(d['ok'])
        self.assertRegex(d['code'], r'^\d{6}$')

    def test_debug_default_and_local_override(self):
        service = self.service
        path = service._config_path().with_name('pairing-test.json')
        with patch.object(service, '_config_path', return_value=path):
            self.assertEqual(service._pairing_code(), '123456')
            self.assertEqual(service.load_config()['pairing_code'], '123456')
            for invalid in ('', '12345', '1234567', 'abc123', '１２３４５６', 123456, None):
                self.assertEqual(self.post('/api/config', {'pairing_code':invalid})[0], 400)
            with patch.object(service, '_is_loopback', return_value=False):
                self.assertEqual(self.post('/api/config', {'pairing_code':'999888'})[0], 403)
            self.assertEqual(self.get('/api/pairing')['code'], '123456')
            status, body = self.post('/api/config', {'pairing_code':'017243'})
            self.assertEqual(status, 200)
            self.assertNotIn('pairing_code', body['config'])
            self.assertEqual(service._pairing_code(), '017243')
            self.assertIsNone(service._write_guard(_req('10.1.2.3', '017243')))
            self.assertEqual(service._write_guard(_req('10.1.2.3', '123456')).status_code, 403)

    def test_write_guard_matrix(self):
        service = self.service
        self.post('/api/config', {'write_protect': True})
        code = self.get('/api/pairing')['code']
        # 非回环无码 → 403
        g = service._write_guard(_req('10.1.2.3'))
        self.assertIsNotNone(g)
        self.assertEqual(g.status_code, 403)
        # 非回环带正确码 → 放行
        self.assertIsNone(service._write_guard(_req('10.1.2.3', code)))
        # 回环无码 → 放行
        self.assertIsNone(service._write_guard(_req('127.0.0.1')))
        # 开关关闭 → 非回环也放行
        self.addCleanup(self.post, '/api/config', {'write_protect': True})
        self.post('/api/config', {'write_protect': False})
        self.assertIsNone(service._write_guard(_req('10.1.2.3')))

    def test_config_hides_pairing_code(self):
        self.get('/api/pairing')                          # 确保配对码已生成
        self.assertIn('pairing_code', self.service.load_config())
        self.assertNotIn('pairing_code', self.get('/api/config')['config'])
        _, body = self.post('/api/config', {'write_protect': True})
        self.assertNotIn('pairing_code', body['config'])

    def _raw_post(self, path, headers):
        req = request.Request(self.base + path, data=b'{}', method='POST',
                              headers={'Content-Type': 'application/json', **headers})
        try:
            with request.urlopen(req, timeout=5) as response:
                return response.status
        except HTTPError as exc:
            with exc:
                return exc.code

    def test_cross_origin_write_rejected(self):
        """本机任意网页跨站 POST 到回环服务：带外站 Origin 一律拒绝"""
        self.assertEqual(self._raw_post('/api/dbg/clear', {'Origin': 'https://evil.example'}), 403)
        self.assertEqual(self._raw_post('/api/dbg/clear', {'Origin': 'null'}), 403)
        self.assertEqual(self._raw_post('/api/dbg/clear', {'Origin': self.base}), 200)
        self.assertEqual(self._raw_post('/api/dbg/clear', {}), 200)      # CLI 不带 Origin

    def test_dns_rebinding_host_rejected(self):
        req = request.Request(self.base + '/api/status', headers={'Host': 'evil.example:80'})
        with self.assertRaises(HTTPError) as raised:
            request.urlopen(req, timeout=5)
        with raised.exception as response:
            self.assertEqual(response.code, 421)

    def test_html_has_csp(self):
        with request.urlopen(self.base + '/', timeout=5) as response:
            csp = response.headers.get('Content-Security-Policy', '')
        self.assertIn("script-src 'self'", csp)
        self.assertNotIn('unsafe-eval', csp)

    def test_lan_need_code_flag(self):
        g = self.service._write_guard(_req('10.1.2.3'))
        self.assertIn(b'need_code', g.body)

    def test_telemetry_has_ages(self):
        d = self.get('/api/telemetry')
        self.assertIn('ages', d)
        self.assertIn('ts', d)

    def test_tile_bad_request(self):
        with self.assertRaises(HTTPError) as raised:
            self.get('/tiles/osm/2/9/0')                  # z=2 时 x 只能取 0..3
        with raised.exception as response:
            self.assertEqual(response.code, 400)

    def test_module_gating_403(self):
        # core=None 时分析端点应 403/503 而非 200 假数据（spectrum 是 GET）
        with self.assertRaises(HTTPError) as raised:
            self.get('/api/analysis/spectrum?channel=roll_deg')
        with raised.exception as response:
            self.assertIn(response.code, (403, 503))


if __name__ == '__main__':
    unittest.main()
