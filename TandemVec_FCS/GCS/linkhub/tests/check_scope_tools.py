"""@file check_scope_tools.py @module LinkHub/波形回归
@brief 检查手机对照、独立面板和手动量程。传 --head 可换用 HEAD 的波形及样式。
@details Playwright 进程内拦截 HTTP 和 WebSocket，仅使用合成波形，不启动服务。
@frame 面板局部坐标 @units CSS px
"""
import argparse
from datetime import datetime, timezone
import math
from pathlib import Path
import subprocess
from urllib.parse import urlsplit

from playwright.sync_api import expect, sync_playwright


WEB = Path(__file__).resolve().parents[1] / 'web'
ORIGIN = 'http://localhost:17519'
NOW = 1800000000
SERIES = {key: [[NOW - j / 100, amplitude * math.sin(j / 24)] for j in range(600, 0, -1)]
          for key, amplitude in [('roll_deg', 8), ('pitch_deg', 4), ('heading_deg', 2)]}


def swipe_channels(page, root):
    # 前两步向下偏 6–7 px，足以误触纵向偏移。使用真实触摸事件走浏览器横向滚动。
    rect = root.locator('.sc-chip .sc-name').first.bounding_box()
    session = page.context.new_cdp_session(page)
    for dx, dy in [(0, 0), (9, 6), (18, 7), (28, 8), (36, 8)]:
        session.send('Input.dispatchTouchEvent', {
            'type': 'touchMove' if dx else 'touchStart',
            'touchPoints': [{'x': rect['x'] + 12 - dx, 'y': rect['y'] + 8 + dy}],
        })
    session.send('Input.dispatchTouchEvent', {'type': 'touchEnd', 'touchPoints': []})
    session.detach()
    page.wait_for_function("document.querySelector('.scope-desk').scrollLeft > 0")


def check(browser, web, overrides, width, height, touch, compare):
    page = browser.new_page(viewport={'width': width, 'height': height}, has_touch=touch)
    page.set_default_timeout(5000)
    errors, writes = [], []
    page.on('pageerror', lambda error: errors.append(str(error)))
    page.clock.set_fixed_time(datetime.fromtimestamp(NOW, timezone.utc))
    page.add_init_script('''
        localStorage.setItem('linkhub.onboard', '1');
        localStorage.setItem('linkhub.theme', 'dark');
        localStorage.setItem('linkhub.scope', JSON.stringify({chans: [
          {key:'roll_deg', vert:0.1, offset:1}, {key:'pitch_deg', vert:'auto'},
          {key:'heading_deg', vert:2, on:false, offset:3}]}));
        // 读取真正画线的裁剪框，排除上下刻度和画布边距。
        const rect = CanvasRenderingContext2D.prototype.rect;
        CanvasRenderingContext2D.prototype.rect = function(x, y, w, h) {
          if (this.canvas.classList.contains('scope-cv')) this.canvas.plotHeight = h;
          return rect.call(this, x, y, w, h);
        };
    ''')

    def route(request):
        url = request.request.url
        if not url.startswith(ORIGIN + '/'):
            return request.abort()
        path = urlsplit(url).path.lstrip('/') or 'index.html'
        if request.request.method not in ('GET', 'HEAD'):
            writes.append(path)
        if path in overrides:
            return request.fulfill(body=overrides[path], content_type='text/css' if path.endswith('.css') else 'text/javascript')
        if path == 'api/analysis/series':
            return request.fulfill(json={'ok': True, 'series': SERIES})
        if path.startswith('api/'):
            return request.fulfill(json={'ok': True, 'enabled': ['monitor', 'analysis', 'record', 'relay'], 'ports': []})
        file = web / path
        return request.fulfill(path=file) if file.is_file() else request.fulfill(status=404)

    page.route('**/*', route)
    page.route_web_socket('**/*', lambda ws: None)
    page.goto(ORIGIN + ('/#/telemetry' if compare else '/widget.html?w=trend'))
    page.locator('.flight-bar [data-tools]').click()
    root = page.locator('.scope-root.sc-tools')
    expect(root).to_be_visible()
    expect(page.locator('html')).to_have_attribute('data-theme', 'dark')
    cv = root.locator('canvas')
    if compare and not page.locator('.widget[data-id=imu]').count():
        page.locator('#btnMenu').click()
        page.locator('#workbenchTools [data-act=menu]').click()
        with page.expect_response(lambda r: r.url.endswith('/api/layout') and r.request.method == 'POST'):
            page.locator('.wb-menu input[data-w=imu]').check()
        # 加入 IMU 会保存工作台布局。波形交互和临时对照不应再发写请求。
        assert writes == ['api/layout'], writes
        writes.clear()
        page.locator('.wb-menu [data-act=close]').click()
    if compare:
        page.wait_for_selector('.widget[data-id=imu] canvas')
        page.wait_for_function("!document.querySelector('[data-act=arrange]').disabled")
        if not page.locator('#side.open').count():
            page.locator('#btnMenu').click()
        page.locator('#compareOpen').click()
        for item in ['trend', 'imu']:
            page.locator(f'#compareOptions [data-panel={item}]').click()
        page.locator('#compareGo').click()
        expect(page.locator('#content.comparing .widget:visible')).to_have_count(2)

    def control(name):
        return root.locator(f'[data-k={name}]')

    original = cv.element_handle()
    expect(control('refit')).to_be_visible()
    page.wait_for_function('cv => cv.plotHeight >= 160 && cv.plotHeight <= cv.clientHeight', arg=original)
    dimensions = cv.evaluate('e => [e.clientWidth, e.clientHeight, e.plotHeight]')
    assert root.evaluate('el => el.scrollWidth <= el.clientWidth + 1')
    if touch:
        assert control('top').evaluate('''el => [...el.querySelectorAll('button,select')]
          .filter(b => b.offsetWidth).every(b => b.offsetWidth >= 40 && b.offsetHeight >= 40)''')
        if control('desk').evaluate('el => el.scrollWidth > el.clientWidth'):
            swipe_channels(page, root)
    if compare:
        expect(control('meas')).to_be_hidden()
        expect(control('top')).to_have_css('flex-wrap', 'nowrap')
        assert control('top').evaluate('el => el.scrollWidth <= el.clientWidth + 1')
    if control('span').is_visible():
        control('span').select_option('5')
        expect(cv).to_have_attribute('data-span', '5.00')
    if control('more').is_visible():
        control('more').click()
        control('trig').click()
        expect(control('pop')).to_be_visible()
        page.keyboard.press('Escape')
        expect(control('pop')).to_be_hidden()
        if compare:
            expect(page.locator('#compareBar')).to_be_visible()
    root.locator('[data-m=split]').click()
    expect(cv).to_have_attribute('data-mode', 'split')
    root.locator('[data-m=overlay]').click()
    if not control('meas').is_visible():
        control('stats').click()
    expect(control('meas')).to_be_visible()
    control('stats').click()
    expect(control('meas')).to_be_hidden()
    control('hold').click()
    expect(cv).to_have_attribute('data-run', 'hold')
    expect(control('refit')).to_be_hidden()
    control('run').click()
    expect(control('refit')).to_be_visible()
    state = 'window.__linkhubScope.S.chans.map(c => [c.vert, c.offset])'
    assert page.evaluate(state) == [[0.1, 1], ['auto', 0], [2, 3]]
    control('refit').click()
    expect(control('refit')).to_be_hidden()
    assert page.evaluate(state) == [['auto', 0], ['auto', 0], [2, 3]]
    if compare:
        page.locator('#compareFlip').click()
        page.locator('#compareEnd').click()
        page.locator('#btnMenu').click()
    theme = '#themeSegSide' if compare else '#themeSeg'
    page.locator(f'{theme} [data-mode=light]').click()
    expect(page.locator('html')).to_have_attribute('data-theme', 'light')
    assert original.evaluate('el => el.isConnected')
    assert not errors and not writes, (errors, writes)
    print('PASS', width, height, '对照' if compare else '独立面板', '画布宽、高、绘图区高', dimensions, flush=True)
    page.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('web', type=Path, nargs='?', default=WEB)
    parser.add_argument('--head', action='store_true')
    args = parser.parse_args()
    overrides = {}
    if args.head:
        for name in ('js/scope.js', 'css/app.css', 'css/widgets.css'):
            overrides[name] = subprocess.check_output(['git', 'show', 'HEAD:./' + name], cwd=WEB)
    with sync_playwright() as pw:
        browser = pw.chromium.launch()
        for case in [(390, 844, True, True), (360, 780, True, True), (320, 640, True, True),
                     (1152, 720, False, False), (390, 844, True, False)]:
            check(browser, args.web, overrides, *case)
        browser.close()
