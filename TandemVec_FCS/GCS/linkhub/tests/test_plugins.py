# -*- coding: utf-8 -*-
"""插件层契约测试：发现 / 启停持久化 / 依赖校验 / ext 分发 / 面板清单。

跑法：py -3.12 -m unittest discover -s TandemVec_FCS/GCS/linkhub/tests -v
进程内起 uvicorn（端口 8099，core=None），不碰用户正在跑的 8093 服务。
"""
from __future__ import annotations

import json
import sys
import threading
import time
import unittest
from pathlib import Path
from urllib import request, error

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # GCS 目录
from linkhub import server as S  # noqa: E402
from linkhub import plugins as PL  # noqa: E402

PORT = 8099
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


class PluginContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import uvicorn
        cfg = uvicorn.Config(S.app, host='127.0.0.1', port=PORT, log_level='error')
        cls.srv = uvicorn.Server(cfg)
        cls.thr = threading.Thread(target=cls.srv.run, daemon=True)
        cls.thr.start()
        for _ in range(50):
            try:
                _get('/api/plugins')
                return
            except Exception:
                time.sleep(0.1)
        raise RuntimeError('测试服务未起来')

    @classmethod
    def tearDownClass(cls):
        cls.srv.should_exit = True
        cls.thr.join(timeout=5)

    def test_01_discover_three_layers(self):
        d = _get('/api/plugins')
        srcs = {p['source'] for p in d['plugins']}
        self.assertIn('builtin', srcs)
        self.assertIn('repo', srcs)          # hello 示例插件
        ids = {p['id'] for p in d['plugins']}
        self.assertIn('hello', ids)
        self.assertIn('monitor', ids)

    def test_02_ext_echo_and_sum(self):
        d = _get('/api/ext/hello/echo?x=1')
        self.assertTrue(d['ok'])
        self.assertTrue(d['pong'])
        self.assertEqual(d['query'].get('x'), '1')
        st, d = _post('/api/ext/hello/sum', {'a': 2, 'b': 3})
        self.assertEqual(st, 200)
        self.assertEqual(d['sum'], 5)

    def test_03_widgets_manifest_has_plugin(self):
        d = _get('/api/widgets')
        ids = {w['id'] for w in d['widgets']}
        self.assertIn('hello', ids)
        self.assertIn('trend', ids)          # 内置扫目录
        hello = next(w for w in d['widgets'] if w['id'] == 'hello')
        self.assertTrue(hello['url'].startswith('/plugins/hello/'))

    def test_04_disable_blocks_ext_and_enable_restores(self):
        st, _ = _post('/api/plugins/hello/disable')
        self.assertEqual(st, 200)
        st, d = _post('/api/ext/hello/sum', {'a': 1, 'b': 1})
        self.assertEqual(st, 404)
        st, _ = _post('/api/plugins/hello/enable')
        self.assertEqual(st, 200)
        st, d = _post('/api/ext/hello/sum', {'a': 1, 'b': 1})
        self.assertEqual(st, 200)
        self.assertEqual(d['sum'], 2)

    def test_05_needs_missing_403(self):
        PL.HOST.register({'id': 'needtest', 'name': '依赖测试', 'needs': ['analysis'],
                          'api': [], 'widgets': [], 'hooks': {}, 'settings': {}},
                         'repo', '')
        st, d = _post('/api/plugins/needtest/enable')
        self.assertEqual(st, 403)
        self.assertIn('analysis', d.get('error', ''))

    def test_06_module_sync_auto_off_on(self):
        PL.HOST.register({'id': 'synctest', 'name': '联动测试', 'needs': ['monitor'],
                          'api': [], 'widgets': [], 'hooks': {}, 'settings': {}},
                         'repo', '', enabled=True)
        PL.HOST.sync_modules(set())           # monitor 关 → 联动禁用
        row = next(p for p in _get('/api/plugins')['plugins'] if p['id'] == 'synctest')
        self.assertFalse(row['enabled'])
        PL.HOST.sync_modules({'monitor'})     # 恢复 → 自动回启
        row = next(p for p in _get('/api/plugins')['plugins'] if p['id'] == 'synctest')
        self.assertTrue(row['enabled'])

    def test_07_caps_lists_plugin_endpoints(self):
        d = _get('/api/caps')
        paths = {e['path'] for e in d['http']}
        self.assertIn('/api/plugins', paths)
        self.assertIn('/api/widgets', paths)


if __name__ == '__main__':
    unittest.main()