"""用合成快照校验实时通道显示，不连接现场设备。

@file check_monitor_review.py
@module LinkHub/前端回归
@brief 覆盖停更、冻结、补拉、恢复与独立复盘。
@details 浏览器请求在进程内拦截，加载实际工作台资源。
@frame 服务端时间轴
@units 秒、毫秒、CSS 像素
"""
import json
import math
import time
from pathlib import Path
from urllib.parse import urlsplit, unquote, parse_qs

from playwright.sync_api import sync_playwright, expect

WEB = Path(__file__).resolve().parents[1] / 'web'
OUT = WEB.parents[3] / 'tmp/screens/linkhub/monitor'
ORIGIN = 'http://127.0.0.1:17439'
KEYS = ('roll_deg', 'pitch_deg', 'heading_deg')


def click_in_panel(root, selector):
    """点击示波器控件；若位于 compact 模式折叠的「高级」面板内，先展开面板再点击。"""
    el = root.locator(selector).first
    if not el.is_visible():
        more = root.locator('button[data-k="more"]').first
        if more.count() and more.is_visible():
            more.evaluate('(b)=>b.click()')
    expect(el).to_be_visible()
    el.click()


def check(browser, width, height, touch, solo=False):
    page = browser.new_page(viewport={'width': width, 'height': height}, has_touch=touch)
    page.set_default_timeout(5000)
    sockets, errors, calls = [], [], []
    modules = ['relay', 'monitor', 'analysis', 'record']
    series = {key: [] for key in KEYS}
    page.on('pageerror', lambda e: errors.append(str(e)))
    page.on('console', lambda m: errors.append(m.text) if m.type == 'error' else None)
    page.add_init_script("localStorage.setItem('linkhub.onboard','1')")
    page.route_web_socket('**/ws', lambda ws: sockets.append(ws))

    def route(r):
        u = urlsplit(r.request.url)
        path = unquote(u.path)
        if not r.request.url.startswith(ORIGIN + '/'):
            return r.abort()
        if path.startswith('/api/'):
            calls.append((r.request.method, path, parse_qs(u.query)))
            data = {'ok': True}
            if path == '/api/modules':
                data['enabled'] = modules
            if path == '/api/analysis/series':
                data['series'] = series
            return r.fulfill(json=data)
        file = WEB / (path.lstrip('/') or 'index.html')
        if file.is_file():
            return r.fulfill(path=file)
        return r.fulfill(status=204)

    page.route('**/*', route)
    page.goto(ORIGIN + ('/widget.html?w=trend' if solo else '/#/telemetry'))
    more = page.get_by_role('button', name='高级分析工具').first
    expect(more).to_be_visible()
    more.evaluate('(el)=>el.click()')
    root = page.locator('.scope-root')
    expect(root).to_be_visible()
    # 窄屏 compact 模式由 scope-tools.js 默认收起统计表，先点「统计」展开再测试表内聚焦
    stats_btn = root.locator('button[data-k="stats"]')
    if stats_btn.count() and stats_btn.is_visible():
        meas_el = root.locator('.scope-meas')
        if meas_el.get_attribute('hidden') is not None:
            stats_btn.evaluate('(el)=>el.click()')
    assert sockets
    # 第一组毫秒往返有浮点误差，其余组的接口返回向上取整后的毫秒。
    base = 1797049995.000056 if solo else 1797049995.0008

    def feed(dt, missing=False, replay=False):
        now = base + dt
        for i, key in enumerate(KEYS):
            if missing and i == 2:
                continue
            series[key] = [[now - j / 100, (5, 3, 8)[i] * math.sin((dt - j / 100) * (1 + i * .55)) + i * 2]
                           for j in range(1000, -1, -1)]
        tele = {'3': {k: series[k][-1][1] for k in KEYS[:2]}, '4': {KEYS[2]: series[KEYS[2]][-1][1]}}
        if replay:
            tele = {'replay': {'t_ms': now * 1000}}
            if not solo:
                for key in KEYS:
                    series[key] = [[round(t, 3), v] for t, v in series[key]]
        sockets[-1].send(json.dumps({'type': 'tick', 'ts': now, 'telemetry': tele,
            'ages': {'3': 0, '4': 3500 if missing else 0}, 'status': {'running': True,
            'modules': modules, 'fps': 100, 'protocol': 'anocom', 'last_rx_age_ms': 0,
            'replay': {'on': replay, 'id': 'sample'}}}))
        page.wait_for_function('(ts)=>import("/js/core.js").then(m=>m.state.tickTs===ts)', arg=now)
        page.evaluate('()=>window.__linkhubScope.backfill()')

    def button(name):
        return root.locator(f'[data-k={name}]')

    def shot(label):
        root.screenshot(path=OUT / f'{width}-{label}.png')

    feed(0)
    expect(button('source')).to_contain_text('3/3')
    values = root.locator('.sc-value')
    expect(values.first).to_have_text('0°')
    cv = root.locator('canvas')
    before = cv.evaluate('el=>el.toDataURL()')
    feed(.5)
    expect(values.first).not_to_have_text('0°')
    assert cv.evaluate('el=>el.toDataURL()') != before
    button('fit').click()
    shot('live')
    if not solo:
        page.screenshot(path=OUT / f'{width}-workbench.png')
    print(width, '画布和工具高度', root.evaluate('el=>[...el.children].map(x=>[x.className,x.clientWidth,x.clientHeight,x.scrollWidth,x.scrollHeight])'), flush=True)
    assert root.evaluate('el=>el.scrollWidth<=el.clientWidth+2')
    assert cv.evaluate('el=>el.clientHeight>=110')
    if touch:
        button('span').select_option('5')
        expect(cv).to_have_attribute('data-span', '5.00')
        button('span').select_option('10')
    second = root.locator('[data-focus=pitch_deg]')
    second.click()
    expect(button('source')).to_contain_text('单路')
    expect(root.locator('[data-focus]')).to_have_count(1)
    second.click()
    expect(root.locator('[data-focus]')).to_have_count(3)
    click_in_panel(root, '[data-m=split]')
    expect(cv).to_have_attribute('data-mode','split')
    shot('split')
    click_in_panel(root, '[data-m=overlay]')
    feed(3.6, missing=True)
    expect(values.last).to_have_text('已过期')
    expect(button('source')).to_have_text('实时 · 2/3')
    shot('stale')
    feed(3.8)
    expect(button('source')).to_have_text('实时 · 3/3')
    button('hold').click()
    expect(button('source')).to_contain_text('冻结')
    saved = values.all_text_contents()
    feed(4.8)
    assert page.evaluate('window.__linkhubScope.buf.get("roll_deg").at(-1).t') == base + 4.8
    assert values.all_text_contents() == saved
    if solo:
        # 将滚动缓冲完全挤出原窗口，冻结后的统计和导出仍要保留。
        page.evaluate('''()=>{
          const s=window.__linkhubScope;
          const t=s.buf.get('roll_deg').at(-1).t;
          for(let i=1;i<=26000;i++) s.pushPoint('roll_deg',t+i/1e5,77);
        }''')
        button('fit').click()
        expect(values.first).to_have_text(saved[0])
        button('export').click()
        with page.expect_download() as out:
            button('csv').click()
        text = out.value.path().read_text(encoding='utf8')
        assert 'roll_deg' in text and len(text.splitlines())>100
    button('run').click()
    expect(button('source')).to_have_text('实时 · 3/3')
    expect(values.first).not_to_have_text(saved[0])
    calls.clear()
    cv.dispatch_event('wheel', {'deltaY': 400, 'clientX': 50})
    page.wait_for_timeout(350)
    assert any(path.endswith('/series') and 'since' not in q and int(q['n'][0]) > 1600 for _, path, q in calls), calls
    feed(5, replay=True)
    expect(button('source')).to_have_text('回放 · 3/3')
    expect(values.first).to_have_text('-4.79°')
    feed(6)
    expect(button('source')).to_have_text('实时 · 3/3')
    if width == 1440:
        # 实际刷新路径：后续不再手动调用 backfill，逐拍更新快照和高密度序列。
        keys = ['gyro_x_dps', 'gyro_y_dps', 'gyro_z_dps', 'acc_x_ms2', 'acc_y_ms2', 'acc_z_ms2']
        first_imu = page.locator('.imu-top [data-k=gyro_x_dps] span')
        before_chip = values.first.element_handle()
        for step in range(32):
            stamp = base + 6 + (step + 1) / 10
            for i, key in enumerate([*KEYS, *keys]):
                series.setdefault(key, []).extend([[stamp - j / 100, round(2 * math.sin(step + i - j / 10), 3)]
                                                  for j in range(9, -1, -1)])
            tele = {'1': {k: series[k][-1][1] for k in keys}, '3': {k: series[k][-1][1] for k in KEYS}}
            sockets[-1].send(json.dumps({'type': 'tick', 'ts': stamp, 'telemetry': tele,
                'ages': {'1': 0, '3': 0}, 'status': {'running': True, 'fps': 100, 'modules': modules,
                'protocol': 'anocom', 'last_rx_age_ms': 0}}))
            page.wait_for_timeout(100)
        expect(first_imu).to_have_text(f'{series[keys[0]][-1][1]:.2f}')
        assert values.first.evaluate('(node,original)=>node===original', before_chip)
        page.screenshot(path=OUT/'monitor-stream.png')
        expect(button('source')).to_have_text('实时 · 0/3', timeout=4000)
        expect(first_imu).to_have_text('—', timeout=2500)
        feed(12)
        expect(button('source')).to_have_text('实时 · 3/3')
        print('连续推流 32 拍、停更和恢复通过，读数节点未重建')
    assert not errors, errors
    page.close()


if __name__ == '__main__':
    OUT.mkdir(exist_ok=True, parents=True)
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=['--enable-unsafe-swiftshader'])
        for case in [(1440, 900, False), (390, 844, True), (1152, 720, True), (720, 1152, True), (640, 520, False, True)]:
            check(browser, *case)
        browser.close()
