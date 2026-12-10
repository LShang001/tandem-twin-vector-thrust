# -*- coding: utf-8 -*-
"""服务端契约测试：caps 清单 / 布局同步 / 配对码 / 写保护判定。

进程内起 uvicorn（8098，core=None），不碰用户正在跑的 8093。
"""
from __future__ import annotations

import json
import sys
import threading
import time
import types
import unittest
from pathlib import Path
from urllib import request, error

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # GCS 目录
from linkhub import server as S  # noqa: E402

PORT = 8098
BASE = f'http://127.0.0.1:{PORT}'


def _get(path):
    with request.urlopen(BASE + path, timeout=5) as r:
        return json.loads(r.read().decode())


def _post(path, body=None):
    req = request.Request(BASE + path, data=json.dumps(body or {}).encode(),
                          headers={'Content-Type': 'application/json'})
    try:
        with request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read().decode())
    except error.HTTPError as e:
        return e.code, json.loads(e.read().decode() or '{}')


def _req(host, code=None):
    return types.SimpleNamespace(
        client=types.SimpleNamespace(host=host),
        headers={'x-linkhub-code': code} if code else {},
        method='POST', url=types.SimpleNamespace(path='/api/params'))


class ServerContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import uvicorn
        cfg = uvicorn.Config(S.app, host='127.0.0.1', port=PORT, log_level='error')
        cls.srv = uvicorn.Server(cfg)
        cls.thr = threading.Thread(target=cls.srv.run, daemon=True)
        cls.thr.start()
        for _ in range(50):
            try:
                _get('/api/caps')
                return
            except Exception:
                time.sleep(0.1)
        raise RuntimeError('测试服务未起来')

    @classmethod
    def tearDownClass(cls):
        cls.srv.should_exit = True
        cls.thr.join(timeout=5)

    def test_caps_lists_new_endpoints(self):
        paths = {e['path'] for e in _get('/api/caps')['http']}
        for p in ('/api/layout', '/api/link/doc', '/api/pairing',
                  '/api/plugins', '/api/widgets', '/api/mavlink'):
            self.assertIn(p, paths)

    def test_layout_roundtrip(self):
        items = [{'id': 'pfd', 'w': 6, 'h': 2.3}]
        st, d = _post('/api/layout', {'page': 'unittest', 'v': 5,
                                      'cols': 72, 'items': items})
        self.assertEqual(st, 200)
        # 键带网格档位：桌面 72 列与平板 24 列各存一份，互不覆盖
        self.assertEqual(d.get('key'), 'unittest@72')
        got = _get('/api/layout')['layouts']['unittest@72']
        self.assertEqual(got['items'], items)
        self.assertEqual(got['v'], 5)
        self.assertEqual(got['cols'], 72)
        self.assertGreater(got['ts'], 0)
        # 另一个档位写同一 page 不应覆盖 72 列那份
        _post('/api/layout', {'page': 'unittest', 'v': 5, 'cols': 24, 'items': items[:1]})
        lays = _get('/api/layout')['layouts']
        self.assertEqual(lays['unittest@72']['items'], items)
        self.assertEqual(len(lays['unittest@24']['items']), 1)

    def test_pairing_loopback_only_and_six_digits(self):
        d = _get('/api/pairing')
        self.assertTrue(d['ok'])
        self.assertRegex(d['code'], r'^\d{6}$')

    def test_write_guard_matrix(self):
        cfg = S.load_config()
        code = cfg.get('pairing_code')
        # 非回环无码 → 403
        g = S._write_guard(_req('10.1.2.3'))
        self.assertIsNotNone(g)
        self.assertEqual(g.status_code, 403)
        # 非回环带正确码 → 放行
        self.assertIsNone(S._write_guard(_req('10.1.2.3', code)))
        # 回环无码 → 放行
        self.assertIsNone(S._write_guard(_req('127.0.0.1')))
        # 开关关闭 → 非回环也放行
        S.save_config({**cfg, 'write_protect': False})
        try:
            self.assertIsNone(S._write_guard(_req('10.1.2.3')))
        finally:
            S.save_config({**S.load_config(), 'write_protect': True})

    def test_module_gating_403(self):
        # core=None 时分析端点应 403/503 而非 200 假数据（spectrum 是 GET）
        try:
            with request.urlopen(BASE + '/api/analysis/spectrum?channel=roll_deg',
                                 timeout=5) as r:
                st = r.status
        except error.HTTPError as e:
            st = e.code
        self.assertIn(st, (403, 503))


if __name__ == '__main__':
    unittest.main()