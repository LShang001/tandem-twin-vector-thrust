"""@file check_workspaces.py  @module LinkHub/工作台交互回归
@brief 验证本机工作区、空页恢复、存储失败、锁定及临时对照。
@details 拦截静态资源、API 和 WebSocket，使用独立 Edge 上下文，无需启动服务。
@frame 页面视口  @units CSS px
"""
from pathlib import Path
from urllib.parse import urlsplit

from playwright.sync_api import expect, sync_playwright

WEB = Path(__file__).resolve().parents[1] / 'web'
URL = 'https://linkhub.test/'


def check(browser, width, theme, profile):
    mobile = profile == 'phone'
    page = browser.new_page(viewport={'width': width, 'height': 844}, has_touch=mobile)
    page.set_default_timeout(4000)
    errors, writes = [], []
    page.on('pageerror', lambda e: errors.append(str(e)))

    def route_request(route):
        request = route.request
        path = urlsplit(request.url).path
        if path.startswith('/api/'):
            if path == '/api/layout' and request.method == 'POST':
                writes.append(request.post_data_json)
            route.fulfill(json={'ok': True, 'enabled': ['relay', 'monitor']})
            return
        file = (WEB / (path.lstrip('/') or 'index.html')).resolve()
        if file.is_relative_to(WEB) and file.is_file():
            route.fulfill(path=file)
        else:
            route.abort()

    page.route('**/*', route_request)
    page.route_web_socket('**/ws', lambda ws: None)
    page.add_init_script("localStorage.setItem('linkhub.onboard','1')")
    page.goto(URL + '#/telemetry')
    launcher = page.locator('#workspaceOpen')
    tools = page.locator('#workbenchTools')
    dialog = page.locator('#workspaceDialog[open]')
    cards = page.locator('#content > .widget')
    rows = dialog.locator('li')
    key = 'linkhub.layout.telemetry.' + profile
    library = 'linkhub.workspaces.telemetry.' + profile

    def read(storage_key):
        return page.evaluate('key => JSON.parse(localStorage.getItem(key))', storage_key)

    def sidebar():
        expect(page.locator('#content')).to_have_attribute('aria-label', '遥测波形')
        expect(tools.locator('[data-act=menu]')).to_be_enabled()
        if mobile and not page.locator('#side.open').count():
            page.locator('#btnMenu').click()

    def open_dialog():
        sidebar()
        launcher.click()
        expect(dialog).to_be_visible()

    def save(name):
        dialog.locator('input').fill(name)
        dialog.get_by_text('收藏当前布局').click()

    def close():
        dialog.get_by_text('关闭', exact=True).click()

    sidebar()
    page.locator(f':is(#themeSegSide,#themeSeg) [data-mode={theme}]:visible').first.click()
    expect(page.locator('html')).to_have_attribute('data-theme', theme)
    original = cards.count()
    trend = page.locator('.widget[data-id=trend] canvas').first
    canvas = trend.element_handle()
    open_dialog()
    save('  ')
    expect(dialog).to_contain_text('请输入')
    save('初始布局')
    save(' 初始布局 ')
    expect(dialog).to_contain_text('名称已存在')
    expect(rows).to_have_count(1)
    assert read(key) is None and not writes
    close()
    tools.locator('[data-act=menu]').click()
    page.locator('.wb-menu input[data-w=link]').check()
    page.locator('.wb-menu [data-act=close]').click()
    expect(cards).to_have_count(original + 1)
    tools.locator('[data-act=arrange]').click()
    expect(page.locator('.toast').filter(has_text='已自动排列')).to_be_visible()
    arranged = read(key)['items']
    open_dialog()
    save('<b>布局</b>' + '长' * 20)
    expect(rows).to_have_count(2)
    assert not rows.locator('b').count()
    assert dialog.evaluate('e => e.scrollWidth <= e.clientWidth && e.getBoundingClientRect().right <= innerWidth')
    rows.last.get_by_text('切换').click()
    expect(cards).to_have_count(original)
    assert trend.evaluate('(el,prev) => el === prev', canvas)
    with page.expect_response(lambda r: r.url.endswith('/api/layout') and r.request.method == 'POST'
                              and r.request.post_data_json['items'] == arranged):
        page.locator('.toast').filter(has_text='已切换到').get_by_text('撤销').click()
    expect(cards).to_have_count(original + 1)
    assert read(key)['items'] == arranged
    page.reload()
    open_dialog()
    expect(rows).to_have_count(2)
    rows.first.get_by_text('删除').click()
    rows.first.get_by_text('取消').click()
    assert len(read(library)) == 2
    rows.first.get_by_text('删除').click()
    rows.first.get_by_text('确认删除').click()
    expect(rows).to_have_count(1)
    dialog.get_by_text('撤销删除').click()
    expect(rows).to_have_count(2)
    close()
    lock = tools.locator('[data-act=lock]')
    lock.click()
    open_dialog()
    expect(rows.last.get_by_text('切换')).to_be_disabled()
    close()
    lock.click()
    page.locator('#compareOpen').click()
    page.locator('#compareOptions button').first.click()
    page.locator('#compareGo').click()
    expect(page.locator('#content.comparing')).to_have_count(1)
    page.locator('#compareWorkspace').click()
    expect(dialog).to_be_visible()
    expect(rows.last.get_by_text('切换')).to_be_disabled()
    close()
    page.locator('#compareEnd').click()
    open_dialog()
    page.set_viewport_size({'width': 760, 'height': 1000})
    expect(dialog).to_have_count(0)
    if not page.locator('#side.open').count():
        page.locator('#btnMenu').click()
    launcher.click()
    expect(rows).to_have_count(0)
    expect(dialog).to_contain_text('平板竖屏')
    close()
    page.set_viewport_size({'width': width, 'height': 844})
    expect(cards).to_have_count(original + 1)
    page.evaluate('key => localStorage.setItem(key, JSON.stringify({v:5,items:[]}))', key)
    page.reload()
    open_dialog()
    expect(dialog.get_by_role('button', name='添加面板')).to_be_visible()
    expect(dialog.locator('form')).to_be_hidden()
    rows.last.get_by_text('切换').click()
    expect(cards).to_have_count(original)
    page.locator('.toast').filter(has_text='已切换到').get_by_text('撤销').click()
    expect(cards).to_have_count(0)
    assert read(key)['items'] == []
    open_dialog()
    page.evaluate("() => { Storage.prototype.setItem = () => { throw Error('quota') } }")
    rows.last.get_by_text('切换').click()
    expect(dialog).to_contain_text('无法写入')
    expect(cards).to_have_count(0)
    close()
    page.evaluate("() => { Storage.prototype.getItem = () => { throw Error('disabled') } }")
    open_dialog()
    expect(dialog).to_contain_text('无法读取')
    expect(dialog.locator('form')).to_be_hidden()
    assert writes and all(set(post) == {'page', 'v', 'items'} and post['page'] == 'telemetry.' + profile
                          for post in writes), writes
    assert not errors, errors
    print(profile, theme, 'PASS', len(writes), 'layout writes')
    page.close()


if __name__ == '__main__':
    with sync_playwright() as pw:
        edge = pw.chromium.launch(channel='msedge')
        check(edge, 1440, 'dark', 'desktop')
        check(edge, 390, 'light', 'phone')
        edge.close()
