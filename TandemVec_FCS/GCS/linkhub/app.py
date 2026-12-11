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
        """@brief 走与 server.main 相同的 bootstrap，再在后台线程起 HTTP 服务"""
        if str(self.args.http_port).lower() != 'auto' and _port_in_use(int(self.args.http_port)):
            raise RuntimeError(f'端口 {self.args.http_port} 已被占用（可能已有实例在运行）')
        srv.setup_logging()
        info = srv.bootstrap(self.args, log=_log)
        self.http_port = info['http_port']
        self.port = info['port']
        self.evidence = info['evidence'].get('reason', '')
        self.core = srv.core

        self.server = srv.make_server(self.args.host, self.http_port)
        threading.Thread(target=self.server.run, name='linkhub-http', daemon=True).start()

        deadline = time.time() + 10
        while time.time() < deadline:
            with socket.socket() as probe:
                if probe.connect_ex(('127.0.0.1', self.http_port)) == 0:
                    break
            time.sleep(0.1)

    def stop_service(self) -> None:
        try:
            if self.server:
                self.server.should_exit = True
        except Exception:
            pass
        srv._stop_runtime()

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
    # 参数与 server.py 同源；桌面版默认监听 0.0.0.0，让手机/平板也能访问
    ap = srv.build_parser('UniGNC LinkHub 桌面版', default_host='0.0.0.0')
    ap.add_argument('--debug', action='store_true', help='打开 WebView 调试')
    ap.add_argument('--console', action='store_true', help='保留控制台窗口（调试用）')
    args = ap.parse_args()

    cfg = srv.load_config()
    app = DesktopApp(args, cfg)
    return app.run()


if __name__ == '__main__':
    raise SystemExit(main())
