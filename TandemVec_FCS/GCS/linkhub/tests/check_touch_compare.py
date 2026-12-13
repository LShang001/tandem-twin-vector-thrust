"""@file check_touch_compare.py @module LinkHub/工作台
@brief 双主题临时对照。测量真实画线高度并用浏览器触摸事件拖动中线。
@details HTTP 和 WebSocket 均在 Playwright 内拦截。--before 仅用 HEAD 的对照样式和脚本测基线。
@frame 浏览器视口 @units CSS px
"""
import argparse
import json
import math
import subprocess
from datetime import datetime, timezone
from pathlib import Path
from urllib.parse import urlsplit

from playwright.sync_api import expect, sync_playwright

from check_scope_tools import NOW, ORIGIN, SERIES, WEB


SIZES = [(844, 390), (880, 400), (920, 412), (390, 844), (320, 640), (1152, 720),
         (720, 1152), (960, 600), (600, 960), (1440, 900)]
IMU = {key: [[NOW - j / 60, math.sin(j / (12 + i) + i) * .5] for j in range(600, 0, -1)]
       for i, key in enumerate(['gyro_x_dps', 'gyro_y_dps', 'gyro_z_dps', 'acc_x_ms2', 'acc_y_ms2', 'acc_z_ms2'])}
DATA = json.dumps({'ok': True, 'series': {**SERIES, **IMU}})
MODULES = ['monitor', 'analysis', 'record', 'relay']


def check(browser, args, theme, width, height, overrides):
    touch = width != 1440
    page = browser.new_page(viewport={'width': width, 'height': height}, has_touch=touch)
    page.set_default_timeout(6000)
    page.clock.set_fixed_time(datetime.fromtimestamp(NOW, timezone.utc))
    errors, writes, clients = [], [], []
    page.on('pageerror', lambda e: errors.append(str(e)))
    page.add_init_script(f"localStorage.setItem('linkhub.theme','{theme}');" + '''
        localStorage.setItem('linkhub.onboard','1');
        const items=['trend','imu','power'].map(id=>({id,w:12,h:4}));
        for(const profile of ['phone','phoneWide','portrait','landscape','desktop'])
          localStorage.setItem('linkhub.layout.telemetry.'+profile,JSON.stringify({v:5,items}));
        localStorage.setItem('linkhub.scope',JSON.stringify({chans:[{key:'roll_deg'},{key:'pitch_deg'}]}));
        const rect=CanvasRenderingContext2D.prototype.rect;
        CanvasRenderingContext2D.prototype.rect=function(x,y,w,h){
          if(this.canvas.classList.contains('scope-cv'))this.canvas.plot=h;
          return rect.call(this,x,y,w,h);
        };
    ''')

    def route(r):
        if not r.request.url.startswith(ORIGIN + '/'):
            return r.abort()
        path = urlsplit(r.request.url).path[1:] or 'index.html'
        if r.request.method not in ('GET', 'HEAD'):
            writes.append(path)
        if path in overrides:
            return r.fulfill(body=overrides[path], content_type='text/css' if path.endswith('.css') else 'text/javascript')
        if path == 'api/analysis/series':
            return r.fulfill(body=DATA, content_type='application/json')
        if path.startswith('api/'):
            return r.fulfill(json={'ok': True, 'enabled': MODULES, 'ports': []})
        file = args.web / path
        return r.fulfill(path=file) if file.is_file() else r.fulfill(status=404)

    page.route('**/*', route)
    page.route_web_socket('**/*', lambda ws: clients.append(ws))
    page.goto(ORIGIN + '/#/telemetry')
    page.wait_for_function("document.querySelector('[data-act=arrange]')?.disabled===false")
    clients[-1].send(json.dumps({'type': 'tick', 'ts': NOW, 'ages': {'1': 5},
                                 'status': {'modules': MODULES, 'running': True, 'protocol': 'anocom', 'fps':100,'last_rx_age_ms':8},
                                 'telemetry': {'1': {k: v[-1][1] for k, v in IMU.items()}}, 'alarms': {'active': []}}))
    expect(page.locator('html')).to_have_attribute('data-theme', theme)
    host = page.locator('#content')
    original = page.locator('canvas.scope-cv').element_handle()
    expect(host.locator('.imu-top [data-k=gyro_x_dps] span')).not_to_have_text('—')
    page.evaluate('()=>new Promise(done=>requestAnimationFrame(()=>requestAnimationFrame(()=>done())))')
    snapshot = '''e=>[e.scrollTop,...[...e.querySelectorAll(':scope>.widget')].map(c=>[c.dataset.id,c.style.gridColumn,c.style.gridRow])]'''
    host.evaluate('e=>e.scrollTop=80')
    initial = host.evaluate(snapshot)
    page.keyboard.press('Alt+c')
    for panel in ['trend', 'imu']:
        page.locator(f'#compareOptions [data-panel={panel}]').click()
    page.locator('#compareGo').click()
    expect(host.locator('.widget:visible')).to_have_count(2)
    page.wait_for_function('c=>c.plot>0 && c.plot<=c.clientHeight', arg=original)
    page.wait_for_timeout(175)
    first, second = [host.locator(f'[data-slot="{slot}"]') for slot in [1, 2]]
    a, b = first.bounding_box(), second.bounding_box()
    plot = original.evaluate('c=>Math.round(c.plot*c.getBoundingClientRect().height/c.clientHeight)')
    print(theme, width, height, '分栏', round(a['width']), round(a['height']), '画线高度', plot, flush=True)
    if args.shots:
        page.screenshot(path=args.shots / f'{theme}-{width}x{height}.png')
    if not args.before:
        wide = width > height
        axis, size = ('x', 'width') if wide else ('y', 'height')
        assert a[axis] + a[size] <= b[axis] and abs(a[size] - b[size]) < 1, (a, b)
        assert plot >= 145 and host.evaluate('e=>e.scrollWidth<=e.clientWidth+1'), plot
        assert page.locator('#compareBar').evaluate('e=>e.scrollWidth<=e.clientWidth+1')
        if touch:
            assert page.locator('#compareBar button:visible, .flight-bar button:visible').evaluate_all('''els=>els.every(e=>{
              const r=e.getBoundingClientRect();return r.width>=39.9 && r.height>=39.9;
            })''')
        divider = host.get_by_role('separator')
        expect(divider).to_have_attribute('aria-orientation', 'vertical' if wide else 'horizontal')
        box = divider.bounding_box()
        x, y = box['x'] + box['width']/2, box['y'] + box['height']/2
        if touch:
            # 偏离可见中线 19px 仍应命中手柄，不能误拖图表。
            assert divider.evaluate('(e,[x,y])=>document.elementFromPoint(x,y)===e', [x + 19*wide, y + 19*(not wide)])
            session = page.context.new_cdp_session(page)
            for delta in [0, 15, 30, 50]:
                point = {'x': x, 'y': y}
                point[axis] += delta
                session.send('Input.dispatchTouchEvent', {'type': 'touchMove' if delta else 'touchStart', 'touchPoints': [point]})
            session.send('Input.dispatchTouchEvent', {'type': 'touchEnd', 'touchPoints': []})
            session.detach()
        else:
            page.mouse.move(x, y)
            page.mouse.down()
            page.mouse.move(x + 50, y, steps=4)
            page.mouse.up()
        assert abs(first.bounding_box()[size] - a[size] - 50) < 2, first.bounding_box()
        if touch:
            divider.tap()
            divider.tap()
        else:
            divider.dblclick()
        assert abs(first.bounding_box()[size] - a[size]) < 1, (a, first.bounding_box(), divider.get_attribute('aria-valuenow'))
        divider.press('ArrowRight' if wide else 'ArrowDown')
        assert first.bounding_box()[size] > a[size] + 5
        divider.press('Enter')
        page.locator('#compareWorkspace').click()
        expect(page.locator('#workspaceDialog[open]')).to_be_visible()
        page.keyboard.press('Escape')
        expect(page.locator('#workspaceDialog[open]')).to_have_count(0)
        expect(divider).to_be_visible()
        if width in (844, 1152):
            page.set_viewport_size({'width': height, 'height': width})
            expect(divider).to_have_attribute('aria-orientation', 'horizontal')
            page.set_viewport_size({'width': width, 'height': height})
            expect(divider).to_have_attribute('aria-orientation', 'vertical')
        page.locator('#compareFlip').click()
        expect(first).to_have_attribute('data-id', 'imu')
        page.locator('#compareEnd').click()
        expect(divider).to_have_count(0)
        page.wait_for_timeout(100)
        restored = host.evaluate(snapshot)
        # 旋屏过程中不同缩放档位会将 scrollTop 舍入到整像素。
        assert restored[1:] == initial[1:] and abs(restored[0] - initial[0]) < 2, (restored, initial)
        assert original.evaluate('e=>e.isConnected')
    assert not errors and not writes, (errors, writes)
    page.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('web', type=Path, nargs='?', default=WEB)
    parser.add_argument('--before', action='store_true')
    parser.add_argument('--shots', type=Path)
    args = parser.parse_args()
    overrides = {}
    if args.before:
        for path in ['css/compare.css', 'js/compare.js']:
            overrides[path] = subprocess.check_output(['git', 'show', 'HEAD:./' + path], cwd=WEB)
    with sync_playwright() as pw:
        browser = pw.chromium.launch()
        for theme in ('dark', 'light'):
            for width, height in SIZES:
                check(browser, args, theme, width, height, overrides)
        browser.close()
