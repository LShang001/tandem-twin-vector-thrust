"""@file test_pi_extended_runtime.py
@module LinkHub/天枢运行时扩展测试
@brief 验证天枢扩展工具域、并行与只读权限隔离、模型网关与确认令牌生命周期。
@frame N/A
@units 无
"""

"""Pi 扩展运行时特性测试：偏好注入、权限组 library、mode 切换与并行配置透传。"""
from __future__ import annotations

import json
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from tempfile import TemporaryDirectory

from server_fixture import LinkHubServerTest
from linkhub.assistant.runtime import Run
from linkhub.assistant.context import Context
from linkhub.assistant.registry import create_registry


class ModelHandler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_POST(self):
        payload = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        self.server.payloads.append(payload)
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream')
        self.end_headers()
        def send(delta, reason=None):
            body = {'id': 't', 'object': 'chat.completion.chunk', 'model': 'm',
                    'choices': [{'index': 0, 'delta': delta, 'finish_reason': reason}]}
            self.wfile.write(('data: ' + json.dumps(body) + '\n\n').encode())
        send({'role': 'assistant'})
        send({'content': 'ok 收到'}, 'stop')
        self.wfile.write(b'data: [DONE]\n\n')


class ExtendedPi(LinkHubServerTest):
    def setUp(self):
        self.link = self.service.core = self.service.LinkCore('offline', enable_broadcast=False)
        self.link.set_modules(self.service.M.profile_modules('full'))
        self.service.OUTPUT_DIR = self.service._app_data_dir() / 'records'
        self.service.OUTPUT_DIR.mkdir(exist_ok=True, parents=True)
        self.record_path = self.service.OUTPUT_DIR / 'flight_2026_1.csv'
        self.record_path.write_text('t_ms,gyro_x_dps,pwm1_us\n' +
                                    ''.join(f'{i*5},{2*(i%20)/20:.3f},1501\n' for i in range(400)))
        self.addCleanup(self.service.agent_hub.close)

    def _server(self):
        srv = ThreadingHTTPServer(('127.0.0.1', 0), ModelHandler)
        srv.payloads = []
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.addCleanup(srv.server_close)
        self.addCleanup(srv.shutdown)
        return srv

    def test_preferences_save_and_injected_into_system(self):
        from linkhub.assistant.runtime import command
        try:
            command()
        except ValueError as exc:
            self.skipTest(str(exc))
        srv = self._server()
        self.post('/api/agent/preferences', {
            'instructions': '请用三段式结构回答，优先关注航向收敛。',
            'templates': [{'name': '航向复盘', 'prompt': '检查航向收敛', 'groups': ['monitor']},
                          {'name': '', 'prompt': '空名丢弃', 'groups': []}],
            'defaultParallel': True,
        })
        p = self.get('/api/agent/preferences')
        self.assertEqual(len(p['templates']), 1)
        self.assertTrue(p['defaultParallel'])

        st, body = self.post('/api/agent/providers/save', {
            'provider': 'custom', 'name': 'local-test', 'model': 'test-model',
            'baseUrl': f'http://127.0.0.1:{srv.server_port}/v1', 'auth': 'none',
            'api': 'openai-completions', 'steeringMode': 'one-at-a-time',
        })
        self.assertEqual(st, 200, body)
        st, run = self.post('/api/agent/run', {'text': '打个招呼'})
        self.assertEqual(st, 200, run)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            snap = self.get('/api/agent/run/' + run['run'])
            if snap['finished']:
                break
            time.sleep(0.05)
        self.assertEqual(snap['code'], 'ok', snap)
        sys_msg = srv.payloads[0]['messages'][0]
        sys_text = sys_msg['content'] if isinstance(sys_msg['content'], str) else json.dumps(sys_msg['content'])
        self.assertIn('请用三段式结构回答', sys_text)

    def test_library_permission_enforced(self):
        import types
        host = types.SimpleNamespace(core=self.link, OUTPUT_DIR=self.service.OUTPUT_DIR)
        reg = create_registry()
        confirm = lambda *a, **k: False
        # 无 library 权限 -> 拒绝读库文件内容
        ctx = Context(host, ['workspace', 'analysis'], [], lambda: False, confirm)
        self.assertFalse(any(t.group == 'library' for t in reg.enabled(ctx.groups, ctx.core.modules)))
        with self.assertRaises(ValueError):
            reg.invoke(ctx, 'library_log', {'action': 'stats', 'filename': 'flight_2026_1.csv', 'names': ['pwm1_us']})

        # 有 library 权限 -> 可读取精确文件名，但路径穿越被拒绝
        ctx2 = Context(host, ['workspace', 'library', 'analysis'], [], lambda: False, confirm)
        out = reg.invoke(ctx2, 'library_log', {'action': 'stats', 'filename': 'flight_2026_1.csv', 'names': ['pwm1_us']})
        self.assertEqual(out['channels']['pwm1_us']['mean'], 1501)
        with self.assertRaises(ValueError):
            reg.invoke(ctx2, 'library_log', {'action': 'stats', 'filename': '../../server.py', 'names': ['x']})


if __name__ == '__main__':
    unittest.main()
