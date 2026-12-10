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
from . import modules as M  # noqa: E402
from . import server as srv  # noqa: E402


def _port_in_use(port: int) -> bool:
    return not discovery.tcp_port_free(port)


def _alert(msg: str) -> None:
    """@brief 报错出口：有控制台就打印，无控制台（pyw/pythonw）弹系统对话框

    双击无控制台启动器时 print 无处可去，错误会静默消失；
    单实例冲突、串口占用这类必须让人看见的原因走弹窗。
    """
    _log(msg)
    if sys.stderr is None:
        try:
            import ctypes
            ctypes.windll.user32.MessageBoxW(0, msg, 'UniGNC LinkHub', 0x10)
        except Exception:
            pass


def _log(msg: str) -> None:
    """@brief 安全打印：pythonw/pyw 下 sys.stdout 为 None，直接 print 会抛异常"""
    if sys.stdout is not None:
        print(msg, flush=True)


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
        if self.args.baud is None:
            self.args.baud = int(self.cfg.get('baud') or 921600)
        ports = srv.resolve_ports(self.args, self.cfg)
        for key in ('udp_local', 'udp_assistant', 'udp_broadcast', 'udp_cmd'):
            override = getattr(self.args, key, None)
            if override:
                ports[key] = override
        self.http_port = ports['http_port']
        if _port_in_use(self.http_port):
            raise RuntimeError(f'端口 {self.http_port} 已被占用（可能已有实例在运行）')

        self.port, self.evidence = srv.resolve_serial(self.args, self.cfg)
        protocol = srv.serial_protocol(self.args.protocol, self.cfg)
        self.core = LinkCore(
            port=self.port or 'auto', baud=self.args.baud,
            udp_local=ports['udp_local'], udp_assistant=ports['udp_assistant'],
            udp_broadcast=ports['udp_broadcast'], udp_cmd=ports['udp_cmd'],
            enable_broadcast=not self.args.no_broadcast,
            agg_ms=self.args.agg_ms, poll_ms=self.args.poll_ms, protocol=protocol)

        # 模块：命令行 > 配置 > 默认全功能（与 server.py 同一套规则）
        if self.args.modules:
            wanted = [m.strip() for m in self.args.modules.split(',') if m.strip()]
        elif self.args.profile:
            wanted = M.profile_modules(self.args.profile)
        elif self.cfg.get('modules'):
            wanted = list(self.cfg['modules'])
        else:
            wanted = M.profile_modules('full')
        mod_result = self.core.set_modules(wanted)
        if 'alarm' in self.core.modules:
            self.core.enable_alarms()

        if self.port:
            try:
                self.core.start()
            except Exception as exc:
                _log(f'链路启动失败（窗口仍可用，可在界面里换串口）: {exc}')

        srv.core = self.core
        srv.runtime['http_port'] = self.http_port
        srv.runtime['host'] = self.args.host
        srv.runtime['config'] = self.cfg
        srv.update_config({
            'port': self.port or self.cfg.get('port', ''),
            'baud': self.args.baud, 'http_port': self.http_port, 'protocol': protocol,
            'udp_base': self.core.udp_cmd,
            'udp_local': self.core.udp_local, 'udp_assistant': self.core.udp_assistant,
            'udp_broadcast': self.core.udp_broadcast, 'udp_cmd': self.core.udp_cmd,
            'modules': mod_result['modules'], 'profile': self.args.profile or '',
        })
        srv.sync_mavlink()

        config = uvicorn.Config(srv.app, host=self.args.host, port=self.http_port,
                                log_level='warning')
        self.server = uvicorn.Server(config)
        threading.Thread(target=self.server.run, name='linkhub-http', daemon=True).start()

        deadline = time.time() + 10
        while time.time() < deadline:
            if socket.socket().connect_ex(('127.0.0.1', self.http_port)) == 0:
                break
            time.sleep(0.1)

        _log(f'LinkHub {srv.APP_VERSION} | 串口 {self.port or "未连接"}@{self.args.baud} | '
             f'HTTP {self.http_port}')
        _log(f'选口依据: {self.evidence}')
        _log(f"功能模块: {', '.join(mod_result['modules'])}")

    def stop_service(self) -> None:
        try:
            if self.server:
                self.server.should_exit = True
        except Exception:
            pass
        try:
            if srv.mavout:
                srv.mavout.stop()
            if srv.core:
                srv.core.stop()
        except Exception:
            pass

    # ---------- 窗口 ----------
    def run(self) -> int:
        import webview
        from webview.menu import Menu, MenuAction
        try:
            self.start_service()
        except Exception as exc:
            _alert(f'启动失败: {exc}')
            return 2

        url = f'http://127.0.0.1:{self.http_port}/'
        # 菜单里的回调在点击时才执行，那时 window 已赋值，闭包晚绑定没问题
        menu = [Menu('视图', [
            MenuAction('刷新页面', lambda: window.evaluate_js('location.reload()')),
            MenuAction('切换全屏', lambda: window.toggle_fullscreen()),
        ])]
        window = webview.create_window(
            'UniGNC LinkHub · 飞行监控', url,
            width=1520, height=960, min_size=(1080, 700),
            background_color='#060911', text_select=True, confirm_close=False,
            menu=menu)
        try:
            # debug=True 才会开右键菜单（复制/粘贴）与 F12 开发者工具；
            # 关掉自动弹 devtools 窗口，只保留快捷键入口，不影响正常使用
            webview.settings['OPEN_DEVTOOLS_IN_DEBUG'] = False
            webview.start(debug=True)
        finally:
            self.stop_service()
            _log('窗口已关闭，服务停止。')
        return 0


def main() -> int:
    ap = argparse.ArgumentParser(description='UniGNC LinkHub 桌面版')
    ap.add_argument('--port', default='auto', help='串口名或 auto')
    ap.add_argument('--baud', type=int, help='串口波特率，默认沿用上次选择')
    ap.add_argument('--protocol', choices=srv.PROTOCOLS, help='串口输入协议，默认沿用上次选择')
    ap.add_argument('--host', default='0.0.0.0',
                    help='监听地址；默认 0.0.0.0 让手机/平板也能访问（只监听本机用 127.0.0.1）')
    ap.add_argument('--http-port', default='auto', help='本地窗口服务端口或 auto')
    ap.add_argument('--udp', default='auto', help='UDP 基准端口或 auto')
    ap.add_argument('--udp-local', type=int, default=None)
    ap.add_argument('--udp-assistant', type=int, default=None)
    ap.add_argument('--udp-broadcast', type=int, default=None)
    ap.add_argument('--udp-cmd', type=int, default=None)
    ap.add_argument('--profile', default=None,
                    choices=list(M.PROFILES.keys()),
                    help='运行模式：relay-only=纯中转 / monitor=地面站监控 / full=全功能')
    ap.add_argument('--modules', default=None,
                    help='直接指定模块列表（逗号分隔），优先于 --profile')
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
