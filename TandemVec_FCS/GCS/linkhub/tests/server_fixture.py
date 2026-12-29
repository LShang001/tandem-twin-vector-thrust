"""LinkHub HTTP 契约测试的临时配置和回环服务。

@file server_fixture.py
@module LinkHub/HTTP 测试
@brief 在进程内启动独立测试服务。
@details 在加载服务前隔离 AppData 与插件宿主，由系统分配回环端口。
@frame N/A
@units N/A
"""

from __future__ import annotations

import importlib.util
import json
import os
import socket
import sys
import threading
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from urllib import error, request

import uvicorn

GCS_DIR = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(GCS_DIR))
from linkhub import plugins  # noqa: E402


class LinkHubServerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp_root = GCS_DIR.parents[1] / 'tmp'
        tmp_root.mkdir(exist_ok=True)
        app_data = cls.enterClassContext(TemporaryDirectory(dir=tmp_root, prefix='linkhub-test-'))
        cls.enterClassContext(patch.dict(os.environ, APPDATA=app_data))
        cls.enterClassContext(patch.object(plugins, 'HOST', plugins.PluginHost()))

        # 服务加载时即扫描插件，所以要在隔离配置生效之后执行模块。
        spec = importlib.util.spec_from_file_location(
            'linkhub._contract_server', GCS_DIR / 'linkhub' / 'server.py')
        cls.service = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = cls.service
        cls.addClassCleanup(sys.modules.pop, spec.name, None)
        spec.loader.exec_module(cls.service)

        listener = cls.enterClassContext(socket.socket())
        # Windows 可分配浏览器保留端口，导航被拒绝时服务仍占用资源。
        blocked={2049,3659,4045,5060,5061,6000,6566,6665,6666,6667,6668,6669,6697,10080}
        listener.bind(('127.0.0.1', 0))
        while listener.getsockname()[1] in blocked:
            listener=cls.enterClassContext(socket.socket())
            listener.bind(('127.0.0.1',0))
        cls.base = f'http://127.0.0.1:{listener.getsockname()[1]}'
        server = uvicorn.Server(uvicorn.Config(cls.service.app, log_level='error',timeout_graceful_shutdown=2))
        thread = threading.Thread(target=server.run, kwargs={'sockets': [listener]}, daemon=True)
        thread.start()

        def stop_server():
            server.should_exit = True
            thread.join(timeout=5)
            if thread.is_alive():
                raise RuntimeError('LinkHub 测试服务未退出')

        cls.addClassCleanup(stop_server)
        deadline = time.monotonic() + 5
        while not server.started:
            if not thread.is_alive() or time.monotonic() >= deadline:
                raise RuntimeError('LinkHub 测试服务未就绪')
            time.sleep(0.02)

    def get(self, path):
        with request.urlopen(self.base + path, timeout=5) as response:
            return json.load(response)

    def post(self, path, body=None):
        req = request.Request(self.base + path, data=json.dumps(body or {}).encode(),
                              headers={'Content-Type': 'application/json'})
        try:
            with request.urlopen(req, timeout=5) as response:
                return response.status, json.load(response)
        except error.HTTPError as exc:
            with exc:
                return exc.code, json.load(exc)
