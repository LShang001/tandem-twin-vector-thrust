# -*- coding: utf-8 -*-
"""LinkHub 桌面入口：窗口即服务生命周期（关窗 = 停服务 = 释放串口）。

@file    linkhub/app.py
@module  GCS/LinkHub（链路中枢）桌面壳
@brief   起本地服务 -> 打开原生窗口（系统 WebView2）-> 窗口关闭时停服务并退出。
@details 输入：命令行参数（同 server.py）；处理：LinkCore + uvicorn + pywebview；
         输出：一个可见的桌面窗口，窗口存在期间服务才运行。
@theory  N/A（进程与窗口生命周期绑定）
@ref     linkhub/README.md
@frame   N/A
@units   N/A
@note    ★ 不提供"无界面的后台常驻"：想让服务继续跑，就必须保留窗口。
  ★ 单实例：同一端口只允许一个实例，重复启动直接提示并退出。
  ★ 打包成 .pyw 双击启动时无控制台；调试可用 `py -3.12 -m linkhub.app --console`。
用法：
    py -3.12 -m linkhub.app                 # 自动选口、自动端口
    py -3.12 -m linkhub.app --port COM6     # 指定串口
"""
from __future__ import annotations

import argparse
import os
import socket
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'server'))

import uvicorn  # noqa: E402

from .core import LinkCore  # noqa: E402
from . import discovery  # noqa: E402
from . import server as srv  # noqa: E402


def _port_in_use(port: int) -> bool:
    return not discovery.tcp_port_free(port)


class DesktopApp:
    """窗口 + 服务的一体化容器。"""

    def __init__(self, args, cfg: dict):
        self.args = args
        self.cfg = cfg
        self.core: LinkCore | None = None
        self.server: uvicorn.Server | None = None
        self.http_port = 0
        self.port = ''
        self.evidence = ''

    # ---------- 服务 ----------
    def start_service(self) -> None:
        ports = srv.resolve_ports(self.args, self.cfg)
        for key in ('udp_local', 'udp_assistant', 'udp_broadcast', 'udp_cmd'):
            override = getattr(self.args, key, None)
            if override:
                ports[key] = override
        self.http_port = ports['http_port']
        if _port_in_use(self.http_port):
            raise RuntimeError(f'端口 {self.http_port} 已被占用（可能已有实例在运行）')

        self.port, self.evidence = srv.resolve_serial(self.args, self.cfg)
        self.core = LinkCore(
            port=self.port or 'auto', baud=self.args.baud,
            udp_local=ports['udp_local'], udp_assistant=ports['udp_assistant'],
            udp_broadcast=ports['udp_broadcast'], udp_cmd=ports['udp_cmd'],
            enable_broadcast=not self.args.no_broadcast,
            agg_ms=self.args.agg_ms, poll_ms=self.args.poll_ms)
        if self.port:
            try:
                self.core.start()
            except Exception as exc:
                print(f'链路启动失败（窗口仍可用，可在界面里换串口）: {exc}', flush=True)

        srv.core = self.core
        srv.runtime['http_port'] = self.http_port
        srv.runtime['host'] = '127.0.0.1'
        srv.runtime['config'] = self.cfg
        srv.save_config({
            **self.cfg, 'port': self.port or self.cfg.get('port', ''),
            'baud': self.args.baud, 'http_port': self.http_port,
            'udp_local': self.core.udp_local, 'udp_assistant': self.core.udp_assistant,
            'udp_broadcast': self.core.udp_broadcast, 'udp_cmd': self.core.udp_cmd,
        })

        config = uvicorn.Config(srv.app, host='127.0.0.1', port=self.http_port,
                                log_level='warning')
        self.server = uvicorn.Server(config)
        threading.Thread(target=self.server.run, name='linkhub-http', daemon=True).start()

        deadline = time.time() + 10
        while time.time() < deadline:
            if socket.socket().connect_ex(('127.0.0.1', self.http_port)) == 0:
                break
            time.sleep(0.1)

        print(f'LinkHub {srv.APP_VERSION} | 串口 {self.port or "未连接"}@{self.args.baud} | '
              f'HTTP {self.http_port}', flush=True)
        print(f'选口依据: {self.evidence}', flush=True)

    def stop_service(self) -> None:
        try:
            if self.server:
                self.server.should_exit = True
        except Exception:
            pass
        try:
            if self.core:
                self.core.stop()
        except Exception:
            pass

    # ---------- 窗口 ----------
    def run(self) -> int:
        import webview
        try:
            self.start_service()
        except Exception as exc:
            print(f'启动失败: {exc}', flush=True)
            return 2

        url = f'http://127.0.0.1:{self.http_port}/'
        window = webview.create_window(
            'UniGNC LinkHub · 飞行监控', url,
            width=1520, height=960, min_size=(1080, 700),
            background_color='#060911', text_select=False, confirm_close=False)
        try:
            webview.start(debug=self.args.debug)
        finally:
            self.stop_service()
            print('窗口已关闭，服务停止。', flush=True)
        return 0


def main() -> int:
    ap = argparse.ArgumentParser(description='UniGNC LinkHub 桌面版')
    ap.add_argument('--port', default='auto', help='串口名或 auto')
    ap.add_argument('--baud', type=int, default=921600)
    ap.add_argument('--http-port', default='auto', help='本地窗口服务端口或 auto')
    ap.add_argument('--udp', default='auto', help='UDP 基准端口或 auto')
    ap.add_argument('--udp-local', type=int, default=None)
    ap.add_argument('--udp-assistant', type=int, default=None)
    ap.add_argument('--udp-broadcast', type=int, default=None)
    ap.add_argument('--udp-cmd', type=int, default=None)
    ap.add_argument('--no-broadcast', action='store_true')
    ap.add_argument('--agg-ms', type=float, default=10.0)
    ap.add_argument('--poll-ms', type=float, default=1.0)
    ap.add_argument('--debug', action='store_true', help='打开 WebView 调试')
    ap.add_argument('--console', action='store_true', help='保留控制台窗口（调试用）')
    args = ap.parse_args()

    cfg = srv.load_config()
    app = DesktopApp(args, cfg)
    return app.run()


if __name__ == '__main__':
    raise SystemExit(main())