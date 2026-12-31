"""@file test_pi_providers.py
@module LinkHub/Pi 配置测试
@brief 验证凭据隔离、模型清单与用户切换。
@details 只用合成凭据与回环模拟服务，测试文件限制在仓库 tmp。
@frame N/A @units N/A
"""
import json
import os
import sys
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from linkhub.assistant.providers import Providers, discover, endpoint


class ProviderTests(unittest.TestCase):
    def setUp(self):
        root = Path(__file__).resolve().parents[4] / 'tmp'
        root.mkdir(exist_ok=True)
        folder = self.enterContext(TemporaryDirectory(dir=root))
        self.store = Providers(folder)
        self.enterContext(patch.dict(os.environ, DEEPSEEK_API_KEY='test-do-not-print'))

    def test_isolate_builtin(self):
        self.assertEqual(self.store.runtime()['key'], 'test-do-not-print')
        self.assertNotIn('test-do-not-print', json.dumps(self.store.public()))
        for auth in ('env', 'keep', 'none'):
            with self.assertRaises(ValueError):
                self.store.save(dict(provider='custom', name='remote', id='deepseek', model='abc',
                                     auth=auth, baseUrl='https://example.org/v1'))
        with self.assertRaises(ValueError):
            self.store.save(dict(provider='deepseek', baseUrl='https://example.org/v1'))
        self.assertFalse(self.store.path.exists())

    def test_session_secret_and_profile_switch(self):
        cfg = self.store.save(dict(provider='custom', baseUrl='https://example.org/v1',
                                   name='test', model='family/tuned:9b', auth='key', key='offline-only'))
        pid = cfg['active']
        self.assertNotIn('offline-only',self.store.path.read_text())
        self.assertNotIn('offline-only',json.dumps(cfg))
        self.assertEqual(self.store.runtime()['key'],'offline-only')
        with self.assertRaises(ValueError):
            Providers(self.store.path.parent).runtime()
        with self.assertRaises(ValueError):
            self.store.save(dict(id=pid, provider='custom',baseUrl='https://another.example/v1',model='new'))
        self.store.select('deepseek')
        self.assertEqual(self.store.runtime()['provider'],'deepseek')
        self.store.select(pid,delete=True)
        with self.assertRaises(ValueError):
            self.store.select('deepseek',delete=True)

    def test_saved_key_protected_and_reopened(self):
        cfg = self.store.save(dict(provider='custom',baseUrl='https://example.org',model='a',
                                   key='example-persist-key',auth='key',remember=True))
        self.assertNotIn('example-persist-key',self.store.path.read_text())
        self.assertNotIn('sealed',json.dumps(cfg))
        self.assertTrue(self.store.public()['canSaveKey'])
        if os.name != 'nt':
            self.assertEqual(os.stat(self.store.key_path).st_mode & 0o777, 0o600)
        self.assertEqual(Providers(self.store.path.parent).runtime()['key'],'example-persist-key')
        self.store.save(dict(id=cfg['active'],provider='custom',baseUrl='https://example.org',model='a',
                             auth='key',key='session-only-key'))
        if os.name != 'nt':
            self.assertNotIn('example-persist-key', self.store.key_path.read_text(encoding='utf8'))

    def test_local_and_remote_endpoints(self):
        for url in ('http://example.org','https://user@example.com','http://localhost.invalid',
                    'file:///a','https://host/path?token=x','https://host/#bad', 'https://x:99999'):
            with self.assertRaises(ValueError):
                endpoint(url)
        self.assertEqual(endpoint('http://[::1]:8000/v1/'),('http://[::1]:8000/v1',True))
        self.store.save(dict(provider='local',model='test:local'))
        self.assertFalse(self.store.runtime()['key'])

    def test_discovery_and_no_redirect(self):
        seen = []
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                seen.append(self.path)
                if self.path.startswith('/redirect'):
                    self.send_response(302)
                    self.send_header('Location','/forbidden')
                    self.end_headers()
                    return
                self.send_response(200)
                self.end_headers()
                self.wfile.write(b'{"data":[{"id":"m-2"},{"id":"a:1"},{"id":"a:1"}]}')
        server = ThreadingHTTPServer(('127.0.0.1',0),Handler)
        self.addCleanup(server.server_close)
        thread = threading.Thread(target=server.serve_forever,daemon=True)
        thread.start()
        self.addCleanup(server.shutdown)
        base='http://127.0.0.1:'+str(server.server_port)
        self.store.save(dict(provider='local',baseUrl=base+'/v1',model='test'))
        self.assertEqual(discover(self.store.runtime()),['a:1','m-2'])
        with self.assertRaises(ValueError):
            discover(dict(self.store.runtime(),baseUrl=base+'/redirect'))
        self.assertEqual(seen,['/v1/models','/redirect/models'])
