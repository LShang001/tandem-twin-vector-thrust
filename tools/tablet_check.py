#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
@file    tablet_check.py
@module  工具/GCS 平板响应式验收
@brief   用 Playwright 以真实平板视口打开 GCS，检查横向溢出并截图

@details 为什么必须用真实视口：CSS 的 @media 断点只有浏览器真的按那个宽度布局
         才会触发。把桌面截图缩小（screenshot 的 maxWidth）只是缩放像素，
         媒体查询根本不生效——那样"验证"出来的结论是假的。

         检查项：scrollWidth > clientWidth 表示有横向溢出，平板上会左右拖动，
         这是响应式最常见的硬伤。
@test    本脚本即自检：无溢出 + 截图生成
@see     TandemVec_FCS/GCS/web/css/style.css（@media 断点）
"""
from __future__ import annotations

import os
import re
import subprocess
import sys
import tempfile
import time
from contextlib import contextmanager
from pathlib import Path
from urllib import request

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'tmp' / 'checks' / 'tablet'

SIZES = [
    ('ipad_1024x768', 1024, 768),
    ('android_1280x800', 1280, 800),
]

# 人机工程判据：触控目标最小 44×44 CSS px（iOS HIG）／48×48 dp（Material）。
# 取 40 作判据下限——低于它误触率明显上升，而 40–43 在平板上还能接受。
MIN_TOUCH = 40

# 关键交互元素：漏了哪一个都可能在平板上点不准
TOUCH_SELECTORS = [
    ('.nav-btn', '顶部导航'),
    ('.btn', '通用按钮'),
    ('#connectBtn', '连接按钮'),
    ('#vehSelect', '机号选择'),
    ('#scopeWrap canvas', '曲线画布'),
    ('#specRun', '频谱按钮'),
]


@contextmanager
def _demo_server():
    """由系统分配回环端口，既不复用也不关闭用户的地面站。"""
    with tempfile.TemporaryDirectory(dir=OUT, prefix='tablet-') as work:
        log = Path(work) / 'startup.log'
        with log.open('wb') as output:
            proc = subprocess.Popen(
                [sys.executable, '-u', '-m', 'uvicorn', 'server.main:app',
                 '--host', '127.0.0.1', '--port', '0', '--no-use-colors'],
                cwd=ROOT / 'TandemVec_FCS' / 'GCS', stdout=output, stderr=subprocess.STDOUT,
                env=dict(os.environ, GCS_DEMO='1', PYTHONUTF8='1', APPDATA=work))
        try:
            deadline = time.monotonic() + 30
            opener = request.build_opener(request.ProxyHandler({}))
            while proc.poll() is None and time.monotonic() < deadline:
                match = re.search(r'Uvicorn running on (http://127\.0\.0\.1:\d+)',
                                  log.read_text(encoding='utf-8', errors='replace'))
                if match:
                    url = match[1]
                    with opener.open(url + '/', timeout=3) as response:
                        if response.status != 200 or response.headers.get_content_type() != 'text/html':
                            raise RuntimeError('演示首页响应不符合预期')
                    print(f'演示后端已就绪：{url}', flush=True)
                    yield url
                    return
                time.sleep(0.1)
            raise RuntimeError(f'演示后端未就绪，退出码：{proc.poll()}')
        except Exception:
            print(log.read_text(encoding='utf-8', errors='replace')[-3000:], file=sys.stderr)
            raise
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=5)


def main() -> int:
    """在隔离的演示实例中测量两个触控视口。"""
    OUT.mkdir(parents=True, exist_ok=True)
    with _demo_server() as url:
        return _run_checks(url)


def _run_checks(url: str) -> int:
    bad = 0
    with sync_playwright() as p:
        b = p.chromium.launch()
        for name, w, h in SIZES:
            # has_touch=True 让浏览器按「粗指针」设备处理，
            # 否则 @media (pointer: coarse) 的触控放大部分根本不生效，
            # 测出来的仍是桌面尺寸（那样验证等于没验证）。
            pg = b.new_page(viewport={'width': w, 'height': h}, has_touch=True,
                            is_mobile=False)

            pg.goto(url, wait_until='domcontentloaded')
            pg.locator('.nav-btn:visible').first.wait_for(timeout=10000)
            pg.wait_for_timeout(3500)
            m = pg.evaluate(
                "() => ({sw: document.documentElement.scrollWidth,"
                " cw: document.documentElement.clientWidth,"
                " navOverflow: (() => { const n = document.querySelector('.nav');"
                "   return n ? n.scrollWidth > n.clientWidth + 1 : null; })()})")
            over = m['sw'] > m['cw']
            print(f"[{name}] viewport {w}x{h}  scrollW={m['sw']} clientW={m['cw']}  "
                  f"横向溢出={over}  导航溢出={m['navOverflow']}")
            # 触控尺寸：逐选择器量第一个可见元素的渲染尺寸
            small = pg.evaluate(
                '''(sel) => {
                    const out = [];
                    for (const [css, label] of sel) {
                      const el = document.querySelector(css);
                      if (!el) continue;
                      const r = el.getBoundingClientRect();
                      if (r.width < 1 && r.height < 1) continue;
                      out.push({label, css, w: Math.round(r.width), h: Math.round(r.height)});
                    }
                    return out;
                }''',
                [[c, l] for c, l in TOUCH_SELECTORS])
            # 面板「死空白」：面板底边 − 最后一个可见子元素底边。
            # 网格把面板拉高了但内容没撑满时，仪表盘会出现大片空区——
            # 这是"看着丑"最常见的成因，且截图缩略图看不出来，只能量。
            dead = pg.evaluate(
                '''() => {
                    const out = [];
                    document.querySelectorAll('.page.active .glass.panel').forEach(el => {
                      const pr = el.getBoundingClientRect();
                      let last = pr.top;
                      for (const ch of el.children) {
                        if (getComputedStyle(ch).display === 'none') continue;
                        last = Math.max(last, ch.getBoundingClientRect().bottom);
                      }
                      const gap = Math.round(pr.bottom - last);
                      if (gap > 40) {
                        const cls = Array.from(el.classList).find(c => c.endsWith('-panel')) || el.className;
                        out.push({panel: cls, gap});
                      }
                    });
                    return out;
                }''')
            if dead:
                print('  面板死空白偏大：' + '、'.join(f"{d['panel']} {d['gap']}px" for d in dead))
                bad += 1
            under = [x for x in small if x['w'] < MIN_TOUCH or x['h'] < MIN_TOUCH]
            print(f'  触控尺寸（判据 {MIN_TOUCH}px）：')
            for x in small:
                mark = '  <-- 偏小' if x in under else ''
                print(f"    {x['label']:<10} {x['w']:>4}x{x['h']:<4}{mark}")
            if under or not small:
                bad += 1
            pg.screenshot(path=str(OUT / f'tablet_{name}.png'))
            pg.close()
            if over:
                bad += 1
        b.close()
    print(f'截图完成，溢出 {bad}/{len(SIZES)}')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
