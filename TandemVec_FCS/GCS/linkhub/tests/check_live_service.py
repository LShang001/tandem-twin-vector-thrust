"""启动真实 LinkHub 服务（离线、隔离配置），用 Edge 打开各页面检查运行期错误。

@file check_live_service.py
@module LinkHub/前端回归
@brief 覆盖 CSP 违例、页面脚本异常、外网请求、独立窗 XSS 与 WebSocket 字段。
@details 服务以 --offline 启动，APPDATA 指向仓库 tmp/ 下的临时目录，HTTP 端口由系统分配；
         运行结束停止服务并删除临时目录。需要 Playwright 与 Edge。
@frame N/A
@units N/A
"""
from __future__ import annotations

import argparse
import json
import os
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from urllib import request

from playwright.sync_api import sync_playwright

GCS = Path(__file__).resolve().parents[2]
ROOT = GCS.parents[1]
PAGES = ('overview', 'telemetry', 'params', 'calib', 'analysis', 'record', 'diag', 'settings')


def free_port() -> int:
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def wait_up(base: str, proc) -> None:
    deadline = time.time() + 20
    while time.time() < deadline:
        if proc.poll() is not None:
            raise RuntimeError(f'服务提前退出，退出码 {proc.returncode}')
        try:
            with request.urlopen(base + '/api/status', timeout=1) as r:
                if r.status == 200:
                    return
        except Exception:
            time.sleep(0.2)
    raise RuntimeError('服务 20 s 内未就绪')


def check_pages(browser, base: str) -> list[str]:
    problems: list[str] = []
    page = browser.new_page(viewport={'width': 1440, 'height': 900})
    page.add_init_script("localStorage.setItem('linkhub.onboard', '1');")
    external: list[str] = []
    page.on('request', lambda r: external.append(r.url)
            if not r.url.startswith(base) and not r.url.startswith(('data:', 'blob:')) else None)
    page.on('pageerror', lambda e: problems.append(f'页面异常: {e}'))
    # 资源加载失败只在 response 里有 URL，控制台那条不带地址，单独按响应记录
    # /tiles 在无外网或未缓存时按约定返回 404，地图降级为离线网格，不算错误
    page.on('response', lambda r: problems.append(f'HTTP {r.status}: {r.url}')
            if r.status >= 400 and 'favicon' not in r.url and '/tiles/' not in r.url else None)
    page.on('console', lambda m: problems.append(f'控制台 {m.type}: {m.text}')
            if m.type == 'error' and 'Failed to load resource' not in m.text else None)
    page.add_init_script("""document.addEventListener('securitypolicyviolation', e =>
        console.error('CSP 违例 ' + e.violatedDirective + ' ' + e.blockedURI));""")
    ticks: list[dict] = []
    page.on('websocket', lambda ws: ws.on('framereceived', lambda f: ticks.append(json.loads(f))
                                          if isinstance(f, str) and f.startswith('{') else None))
    page.goto(base + '/')
    page.wait_for_timeout(1500)
    for view in PAGES:
        page.goto(f'{base}/#/{view}')
        page.wait_for_timeout(900)
    if not ticks:
        problems.append('未收到 WebSocket tick')
    else:
        t = ticks[-1]
        for key in ('ts', 'ages', 'status', 'telemetry'):
            if key not in t:
                problems.append(f'tick 缺字段 {key}')
    if external:
        problems.append(f'页面请求了外网地址: {sorted(set(external))[:5]}')
    page.close()
    return problems


def check_widget_xss(browser, base: str) -> list[str]:
    problems: list[str] = []
    page = browser.new_page()
    marker = '%3Cstrong%3Etest%3C%2Fstrong%3E'
    page.goto(f'{base}/widget.html?w={marker}')
    page.wait_for_timeout(800)
    if page.locator('#body strong').count() or '<strong>test</strong>' not in page.locator('#body').inner_text():
        problems.append('独立窗 w 参数未按纯文本显示')
    for wid in ('pfd', 'map', 'gnss', 'params', 'dbg'):
        errs: list[str] = []
        p = browser.new_page()
        p.on('pageerror', lambda e: errs.append(str(e)))
        p.goto(f'{base}/widget.html?w={wid}')
        p.wait_for_timeout(900)
        problems += [f'独立窗 {wid} 异常: {e}' for e in errs]
        p.close()
    page.close()
    return problems


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--service-exe', type=Path, help='验证发行包内置服务')
    args = parser.parse_args()
    command = ([str(args.service_exe.resolve(strict=True))] if args.service_exe
               else [sys.executable, '-m', 'linkhub.server'])
    tmp_root = ROOT / 'tmp'
    tmp_root.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=tmp_root, prefix='linkhub-live-') as appdata:
        port = free_port()
        base = f'http://127.0.0.1:{port}'
        env = {**os.environ, 'APPDATA': appdata, 'PYTHONUNBUFFERED': '1'}
        log_path = Path(appdata) / 'service-stdout.log'
        log = log_path.open('w', encoding='utf-8', errors='replace')
        proc = subprocess.Popen(
            [*command, '--offline', '--http-port', str(port), '--udp', str(free_port())],
            cwd=appdata if args.service_exe else GCS, env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            wait_up(base, proc)
            with sync_playwright() as pw:
                browser = pw.chromium.launch(channel='msedge')
                problems = check_pages(browser, base) + check_widget_xss(browser, base)
                browser.close()
            # 优雅退出：/api/shutdown 后进程应自行结束
            req = request.Request(base + '/api/shutdown', data=b'{}', method='POST',
                                  headers={'Content-Type': 'application/json'})
            request.urlopen(req, timeout=3).close()
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                problems.append('/api/shutdown 后 8 s 内服务未退出')
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
            log.close()
            tail = log_path.read_text(encoding='utf-8', errors='replace').splitlines()[-15:]
    if problems:
        print('服务输出末尾:')
        for line in tail:
            print('   ', line)
        print('FAIL')
        for p in problems:
            print(' -', p)
        return 1
    print('PASS: 8 页与 5 个独立窗无脚本异常、无 CSP 违例、无外网请求；独立窗 XSS 已堵；tick 带 ts/ages；/api/shutdown 正常退出')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
