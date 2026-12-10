# -*- coding: utf-8 -*-
"""插件层契约测试：发现 / 启停持久化 / 依赖校验 / ext 分发 / 面板清单。

跑法：py -3.12 -m unittest discover -s TandemVec_FCS/GCS/linkhub/tests -v
在临时配置目录和系统分配的回环端口上运行。

@file test_plugins.py
@module LinkHub/插件测试
@brief 验证插件发现、依赖与 HTTP 扩展路由。
@details 使用独立的插件宿主和 HTTP 测试服务。
@frame N/A
@units N/A
"""
from __future__ import annotations

import unittest

from server_fixture import LinkHubServerTest

class PluginContract(LinkHubServerTest):
    def test_01_discover_builtin_and_repo(self):
        d = self.get('/api/plugins')
        srcs = {p['source'] for p in d['plugins']}
        self.assertIn('builtin', srcs)
        self.assertIn('repo', srcs)          # hello 示例插件
        ids = {p['id'] for p in d['plugins']}
        self.assertIn('hello', ids)
        self.assertIn('monitor', ids)

    def test_02_ext_echo_and_sum(self):
        d = self.get('/api/ext/hello/echo?x=1')
        self.assertTrue(d['ok'])
        self.assertTrue(d['pong'])
        self.assertEqual(d['query'].get('x'), '1')
        st, d = self.post('/api/ext/hello/sum', {'a': 2, 'b': 3})
        self.assertEqual(st, 200)
        self.assertEqual(d['sum'], 5)

    def test_03_widgets_manifest_has_plugin(self):
        d = self.get('/api/widgets')
        ids = {w['id'] for w in d['widgets']}
        self.assertIn('hello', ids)
        self.assertIn('trend', ids)          # 内置扫目录
        hello = next(w for w in d['widgets'] if w['id'] == 'hello')
        self.assertTrue(hello['url'].startswith('/plugins/hello/'))

    def test_04_disable_blocks_ext_and_enable_restores(self):
        st, _ = self.post('/api/plugins/hello/disable')
        self.assertEqual(st, 200)
        st, d = self.post('/api/ext/hello/sum', {'a': 1, 'b': 1})
        self.assertEqual(st, 404)
        st, _ = self.post('/api/plugins/hello/enable')
        self.assertEqual(st, 200)
        st, d = self.post('/api/ext/hello/sum', {'a': 1, 'b': 1})
        self.assertEqual(st, 200)
        self.assertEqual(d['sum'], 2)

    def test_05_needs_missing_403(self):
        self.service.PL.HOST.register({'id': 'needtest', 'name': '依赖测试', 'needs': ['analysis'],
                                       'api': [], 'widgets': [], 'hooks': {}, 'settings': {}},
                                      'repo', '')
        st, d = self.post('/api/plugins/needtest/enable')
        self.assertEqual(st, 403)
        self.assertIn('analysis', d.get('error', ''))

    def test_06_module_sync_auto_off_on(self):
        host = self.service.PL.HOST
        host.register({'id': 'synctest', 'name': '联动测试', 'needs': ['monitor'],
                       'api': [], 'widgets': [], 'hooks': {}, 'settings': {}},
                      'repo', '', enabled=True)
        host.sync_modules(set())           # monitor 关 → 联动禁用
        row = next(p for p in self.get('/api/plugins')['plugins'] if p['id'] == 'synctest')
        self.assertFalse(row['enabled'])
        host.sync_modules({'monitor'})     # 恢复 → 自动回启
        row = next(p for p in self.get('/api/plugins')['plugins'] if p['id'] == 'synctest')
        self.assertTrue(row['enabled'])

    def test_07_caps_lists_plugin_endpoints(self):
        d = self.get('/api/caps')
        paths = {e['path'] for e in d['http']}
        self.assertIn('/api/plugins', paths)
        self.assertIn('/api/widgets', paths)


if __name__ == '__main__':
    unittest.main()
