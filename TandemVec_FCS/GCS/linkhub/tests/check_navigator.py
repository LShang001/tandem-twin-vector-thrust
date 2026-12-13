"""@file check_navigator.py @module LinkHub/工作台
@brief 双主题触屏快捷导航、窄屏顶栏与桌面布局回归。
@details Playwright 拦截静态资源、API 和 WebSocket，使用合成状态，无需本地服务。
@frame 视口 @units CSS px
"""
import json
from pathlib import Path
from urllib.parse import urlsplit

from playwright.sync_api import expect, sync_playwright

WEB = Path(__file__).resolve().parents[1] / 'web'
MODULES = ['monitor', 'relay', 'record', 'analysis']
TOUCH = [(412, 852), (916, 392), (1152, 720), (720, 1152), (960, 600), (600, 960)]
DESK = [(1366, 768), (1920, 1080), (2560, 1440), (3840, 2160)]


def serve(route):
    url = urlsplit(route.request.url)
    if url.hostname != 'localhost':
        return route.fulfill(status=204)
    if url.path.startswith('/api/'):
        return route.fulfill(json={'ok': True, 'enabled': MODULES, 'series': {}, 'serial': [
            {'device': 'COM157', 'desc': 'Synthetic long USB serial controller ' * 8}]})
    file = WEB / (url.path[1:] or 'index.html')
    return route.fulfill(path=file) if file.is_file() else route.fulfill(status=404)


def measure(page, touch, offline):
    result = page.evaluate('''() => {
      const rect = node => node.getBoundingClientRect();
      const top = document.querySelector('#topBar'), content = rect(document.querySelector('#content'));
      const buttons = [...document.querySelectorAll('#quickNav button')].filter(b => b.offsetWidth);
      const controls = [...top.querySelectorAll('.top-connect > *')].filter(el => el.offsetWidth);
      const outside = [...top.querySelectorAll('button, select, #pLinkTxt, #pSession')].filter(el => {
        const r = rect(el);
        return r.width && (r.left < rect(top).left - 1 || r.right > rect(top).right + 1);
      }).map(el => el.id);
      return {theme: document.documentElement.dataset.theme, scale: Number(document.documentElement.style.zoom), outside,
        overflow: top.scrollWidth - top.clientWidth, height: rect(top).height,
        count: buttons.length, size: buttons.map(b => Math.min(rect(b).width, rect(b).height)),
        controls: controls.map(b => Math.min(rect(b).width, rect(b).height)),
        overlap: controls.some((el,i) => controls.slice(i+1).some(peer => {
          const a = rect(el), b = rect(peer);
          return a.right > b.left + 1 && a.bottom > b.top + 1;
        })),
        tiles: [...document.querySelectorAll('.watch-tile')].map(b => b.scrollWidth - b.clientWidth),
        covered: buttons.filter(b => rect(b).top < content.bottom - 1 && rect(b).right > content.left + 1)
          .map(b => b.id || b.dataset.quick),
        dataHeight: content.height, dataWidth: content.width};
    }''')
    assert not result['outside'] and result['overflow'] <= 1 and not result['covered'], result
    assert not result['overlap'] and max(result['tiles']) <= 1, result
    assert result['count'] == (5 if touch else 0), result
    if touch:
        assert min(result['size'] + result['controls']) >= 39.5, result
    if offline:
        for control in ('portSel', 'protocolSel', 'baudSel', 'btnProbe', 'btnConnect'):
            expect(page.locator('#' + control)).to_be_in_viewport(ratio=0.99)
    return result


def navigate(page):
    quick = page.locator('#quickNav')
    arrange = quick.locator('[data-quick=arrange]')
    wave = quick.locator('[data-quick=telemetry]')
    wave.tap()
    expect(wave).to_have_attribute('aria-current', 'page')
    expect(arrange).to_be_enabled()
    canvas = page.locator('.widget[data-id=trend] canvas').first
    original = canvas.element_handle()
    wave.tap()
    arrange.tap()
    undo = page.locator('.toast.act button')
    expect(undo).to_be_in_viewport()
    undo.tap()
    quick.locator('[data-quick=compare]').tap()
    page.locator('#compareOptions button').first.tap()
    page.locator('#compareGo').tap()
    expect(quick).to_be_hidden()
    page.locator('#compareEnd').tap()
    expect(quick).to_be_visible()
    assert canvas.evaluate('(node, before) => node === before', original)
    home = quick.locator('[data-quick=overview]')
    home.tap()
    expect(home).to_have_attribute('aria-current', 'page')
    assert urlsplit(page.url).fragment == '/overview'
    expect(arrange).to_be_enabled()
    menu = quick.locator('#workspaceMenu')
    menu.tap()
    expect(menu).to_have_attribute('aria-expanded', 'true')
    lock = page.locator('#workbenchTools [data-act=lock]')
    lock.tap()
    expect(arrange).to_be_disabled()
    lock.tap()
    expect(arrange).to_be_enabled()
    page.locator('#sideTop').tap()
    page.locator('#sideClose').tap()
    expect(page.locator('#topBar')).to_be_hidden()
    menu.tap()
    page.locator('#sideTop').tap()
    page.locator('#nav [data-id=telemetry]').tap()
    expect(wave).to_have_attribute('aria-current', 'page')
    expect(menu).to_have_attribute('aria-expanded', 'false')
    page.locator('#topBar [data-fullscreen]').tap()
    page.wait_for_function('document.fullscreenElement !== null')
    expect(quick).to_be_hidden()
    page.evaluate('document.exitFullscreen()')
    expect(quick).to_be_visible()


def check(browser, width, height, theme, touch):
    page = browser.new_page(viewport={'width': width, 'height': height}, has_touch=touch)
    page.set_default_timeout(5000)
    errors, sockets = [], []
    page.on('pageerror', lambda err: errors.append(str(err)))
    page.route('**/*', serve)
    page.route_web_socket('**/ws', lambda ws: sockets.append(ws))
    page.add_init_script("localStorage.setItem('linkhub.onboard','1')")
    page.goto(f'http://localhost:17519/?theme={theme}#/overview')
    expect(page.locator('#portSel')).to_have_value('COM157')
    expect(page.locator('#workbenchTools [data-act=arrange]')).to_be_enabled()

    def tick(running, record=False, replay=False):
        status = {'modules': MODULES, 'running': running, 'protocol': 'sim', 'fps': 100,
                  'last_rx_age_ms': 5, 'port': 'SIMULATED-' * 10,
                  'record': {'on': record}, 'replay': {'on': replay}}
        data = {'5': {'alt_fu_m': 12.65}, '7': {'vel_n_ms': 2, 'vel_e_ms': 3, 'vel_up_ms': -.12},
                '13': {'bat_voltage_v': 15.21}} if running else {}
        sockets[0].send(json.dumps({'type': 'tick', 'status': status, 'ts': 1800000000,
                                   'telemetry': data, 'ages': {k: 5 for k in data}, 'alarms': {'active': []}}))

    tick(False)
    expect(page.locator('#pLinkTxt')).to_have_text('串口未连')
    off = measure(page, touch, True)
    tick(True, record=True)
    expect(page.locator('#pLinkTxt')).to_have_text('模拟数据')
    expect(page.locator('#pSession')).to_have_text('录制中')
    expect(page.locator('#pLink[data-sim]')).to_be_in_viewport(ratio=0.99)
    expect(page.locator('#pSession[data-recording]')).to_be_in_viewport(ratio=0.99)
    on = measure(page, touch, False)
    print(width, height, theme, 'header', round(off['height']), round(on['height']),
          'content', round(on['dataWidth']), round(on['dataHeight']), flush=True)
    assert on['theme'] == theme and len(sockets) == 1
    assert on['height'] / on['scale'] <= 58 and off['height'] / off['scale'] <= 103, (off, on)
    if not touch:
        assert abs(on['height'] - off['height']) <= 2, (off, on)
    page.locator('#pCode').evaluate('b => b.hidden = false')
    expect(page.locator('#pCode')).to_be_in_viewport(ratio=0.99)
    measure(page, touch, False)
    page.locator('#pCode').evaluate('b => b.hidden = true')
    tick(False, replay=True)
    expect(page.locator('#pSession')).to_have_text('回放中')
    expect(page.locator('#pLink[data-sim],#pSession[data-recording]')).to_have_count(0)
    measure(page, touch, True)
    if touch:
        tick(True)
        expect(page.locator('#pSession')).to_be_hidden()
        navigate(page)
    assert not errors and len(sockets) == 1, errors
    page.close()


if __name__ == '__main__':
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=['--enable-unsafe-swiftshader'])
        for theme in ('dark', 'light'):
            for width, height in TOUCH + DESK:
                check(browser, width, height, theme, (width, height) in TOUCH)
        browser.close()
