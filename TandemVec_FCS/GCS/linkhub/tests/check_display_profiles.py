"""用 Edge 验证设备预设与旋屏恢复。运行 py -3.12 check_display_profiles.py。

@file check_display_profiles.py
@module LinkHub/工作台交互回归
@brief 验证横竖屏缩放、布局持久化和姿态触控。
@details 用同组面板检查自动布局与撤销，并测量画布上方向标记的运动。
@frame 方向标记计算见 att3d.js。
@units CSS px。
"""
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Thread

from playwright.sync_api import expect, sync_playwright


class QuietHandler(SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass


def check_auto_layout(browser, url):
    selected = ['trend', 'imu', 'velvec', 'rc']
    for width, height, touch, profile in (
        (1920, 1080, False, 'desktop'), (1152, 720, True, 'landscape'),
        (720, 1152, True, 'portrait'), (390, 844, True, 'phone'),
    ):
        page = browser.new_page(viewport={'width': width, 'height': height}, has_touch=touch)
        page.add_init_script("localStorage.setItem('linkhub.onboard','1')")
        responses = []

        def api(route):
            if route.request.url.endswith('/api/modules'):
                route.fulfill(json={'ok': True, 'enabled': ['relay', 'monitor']})
            elif route.request.url.endswith('/api/layout') and route.request.method == 'POST':
                responses.append(route.request.post_data_json)
                route.fulfill(json={'ok': True})
            else:
                route.fulfill(json={'ok': True})

        page.route('**/api/**', api)
        page.route_web_socket('**/ws', lambda ws: None)
        page.goto(url + '/#/telemetry')
        cards = page.locator('#content > .widget')
        tools = page.locator('#workbenchTools')
        arrange = tools.get_by_role('button', name='自动布局')
        expect(arrange).to_be_enabled()
        expect(page.locator('#content > .wb-bar')).to_have_count(0)
        # 由面板菜单选择相同的集合。不同设备原有的默认布局各不相同。
        if touch:
            page.locator('#btnMenu').click()
        tools.get_by_role('button', name='面板', exact=True).click()
        checkboxes = page.locator('.wb-menu input[data-w]')
        for box in checkboxes.all():
            box.set_checked(box.get_attribute('data-w') in selected)
        page.get_by_role('button', name='完成').click()
        expect(cards).to_have_count(len(selected))
        # 下方卡片在首次添加时会滚进视野。点击工具条后应回到顶部。
        trend = page.locator('.widget[data-id=trend] canvas')
        original_canvas = trend.element_handle()
        snapshot = "cards => cards.map(e => [e.dataset.id,e.style.gridColumn,e.style.gridRow])"
        previous = cards.evaluate_all(snapshot)
        arrange.click()
        expect(page.get_by_text('已自动排列当前面板')).to_be_visible()
        assert trend.evaluate('(e,old) => e === old', original_canvas)
        assert cards.evaluate_all('cards => cards.map(e => e.dataset.id).sort()') == sorted(selected)
        bounds = cards.evaluate_all('cards => cards.map(card => card.getBoundingClientRect().toJSON())')
        row_sizes = [sum(abs(box['top'] - peer['top']) < 2 for peer in bounds) for box in bounds]
        assert max(row_sizes) == 1 if profile == 'phone' else max(row_sizes) >= 2, bounds
        for i, a in enumerate(bounds):
            for b in bounds[i + 1:]:
                assert a['right'] <= b['left'] or b['right'] <= a['left'] or a['bottom'] <= b['top'] or b['bottom'] <= a['top'], bounds
        content = page.locator('#content')
        assert abs(min(box['top'] for box in bounds) - content.bounding_box()['y']) < 15, bounds
        rc = page.locator('.widget[data-id=rc]')
        unused = rc.evaluate("""card => card.querySelector('.bd').clientHeight
            - card.querySelector('.intrinsic-content').offsetHeight""")
        assert 0 <= unused <= 16, unused
        expect(page.locator('#content')).to_have_js_property('scrollTop', 0)

        page.get_by_role('button', name='撤销').click()
        assert cards.evaluate_all(snapshot) == previous
        if touch:
            page.locator('#btnMenu').click()
        arrange.click()
        with page.expect_response(lambda res: res.url.endswith('/api/layout') and res.request.method == 'POST'):
            if touch:
                page.locator('#btnMenu').click()
            tools.locator('[data-act=lock]').click()
        assert responses[-1]['page'] == 'telemetry.' + profile
        assert len(responses[-1]['items']) == len(selected)
        expect(arrange).to_be_disabled()
        saved = cards.evaluate_all(snapshot)
        page.reload()
        expect(cards).to_have_count(len(selected))
        expect(arrange).to_be_disabled()
        assert cards.evaluate_all(snapshot) == saved
        if profile in ('desktop', 'portrait'):
            if touch:
                page.locator('#btnMenu').click()
            page.locator('#sideTop').click()
            page.locator('#sideClose').click()
            page.locator('#workspaceMenu').click()
            expect(tools.get_by_role('button', name='面板', exact=True)).to_be_in_viewport()
            expect(page.locator('#workspaceMenu')).to_have_attribute('aria-expanded', 'true')
        page.close()


def check_attitude_drag(browser, url):
    page = browser.new_page(viewport={'width': 1152, 'height': 720}, has_touch=True)
    page.add_init_script("""(() => {
      localStorage.setItem('linkhub.onboard', '1');
      localStorage.setItem('linkhub.layout.overview.landscape',
        JSON.stringify({v: 5, items: [{id: 'attitude', w: 12, h: 3}]}));
      const fillText = CanvasRenderingContext2D.prototype.fillText;
      CanvasRenderingContext2D.prototype.fillText = function(label, x, ...args) {
        if (label === 'E' && this.canvas.matches('.att3d')) this.canvas.dataset.eastX = x;
        return fillText.call(this, label, x, ...args);
      };
    })()""")
    page.route('**/api/**', lambda route: route.fulfill(json={'ok': True, 'enabled': ['relay', 'monitor']}))
    page.route_web_socket('**/ws', lambda ws: None)
    page.goto(url + '/#/overview')
    canvas = page.locator('.att3d')
    session = page.context.new_cdp_session(page)

    def point(kind, x=None, y=None):
        points = [] if x is None else [{'x': x, 'y': y}]
        session.send('Input.dispatchTouchEvent', {'type': kind, 'touchPoints': points})

    for direction in (1, -1):
        page.get_by_role('button', name='等轴').click()
        # 侧视时 E 轴接近点标记，标签会切换位置。等轴预设下用矢量标记的横坐标。
        page.wait_for_function("Math.abs(+document.querySelector('.att3d').dataset.eastX - 52.4) < 0.15",
                               timeout=3000)
        box = canvas.bounding_box()
        x, y = box['x'] + box['width'] / 2, box['y'] + box['height'] / 2
        point('touchStart', x, y)
        point('touchMove', x + direction * 70, y)
        page.wait_for_function("d => d * (+document.querySelector('.att3d').dataset.eastX - 52.4) > 5",
                               arg=direction, timeout=2000)
        point('touchCancel')
    page.close()


def main():
    web = Path(__file__).resolve().parents[1] / "web"
    with ThreadingHTTPServer(("127.0.0.1", 0), partial(QuietHandler, directory=web)) as server, sync_playwright() as pw:
        Thread(target=server.serve_forever, daemon=True).start()
        try:
            browser = pw.chromium.launch(channel="msedge")
            url = f"http://127.0.0.1:{server.server_port}"
            page = browser.new_page(viewport={"width": 1152, "height": 720}, has_touch=True)
            errors = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.add_init_script("localStorage.setItem('linkhub.onboard','1')")
            layouts = {}
            fail_sync = False

            def api(route):
                name = route.request.url.split("/api/")[-1].split("?")[0]
                response = {"ok": True}
                if name == "layout":
                    if route.request.method == "POST":
                        if fail_sync:
                            route.fulfill(status=500, json={"ok": False, "error": "布局保存失败"})
                            return
                        body = route.request.post_data_json
                        layouts[body["page"]] = body
                    response["layouts"] = layouts
                elif name == "modules":
                    response["enabled"] = ["relay", "monitor"]
                route.fulfill(json=response)

            page.route("**/api/**", api)
            page.route_web_socket("**/ws", lambda ws: None)
            page.goto(url + "/#/telemetry")
            zoom = page.locator(".page-zoom")
            ratio = zoom.locator("[data-zoom=auto]")
            trend = page.locator(".widget[data-id=trend]")
            expect(ratio).to_have_text("90%")
            canvas = trend.locator("canvas").element_handle()
            expect(page.locator('#workbenchTools [data-act=arrange]')).to_be_enabled()
            page.locator('#btnMenu').click()
            zoom.get_by_role("button", name="放大页面").click()
            page.locator('#sideClose').click()
            expect(ratio).to_have_text("95%")
            trend.locator(".rz-se").press("ArrowDown")
            height = trend.evaluate("el=>el.offsetHeight")
            page.set_viewport_size({"width": 720, "height": 1152})
            expect(ratio).to_have_text("95%")
            assert trend.locator("canvas").evaluate("(el,old)=>el===old", canvas)
            page.locator('#btnMenu').click()
            assert zoom.locator("button").first.bounding_box()["width"] >= 43
            zoom.get_by_role("button", name="放大页面").click()
            page.locator('#sideClose').click()
            expect(ratio).to_have_text("100%")
            trend.locator(".rz-se").press("ArrowDown")
            page.wait_for_timeout(750)
            assert {"telemetry.landscape", "telemetry.portrait"} <= layouts.keys()
            # 尺寸存为 12 列基准单位，实际像素向最近的显示网格舍入。
            assert abs(layouts["telemetry.landscape"]["items"][0]["w"] - 7) < 0.03
            assert abs(layouts["telemetry.portrait"]["items"][0]["w"] - 12) < 0.03
            page.set_viewport_size({"width": 1152, "height": 720})
            expect(ratio).to_have_text("95%")
            assert trend.evaluate("el=>el.offsetHeight") == height
            page.reload()
            expect(ratio).to_have_text("95%")
            assert trend.evaluate("el=>el.offsetHeight") == height
            expect(page.locator('#workbenchTools [data-act=arrange]')).to_be_enabled()
            page.locator('#btnMenu').click()
            ratio.click()
            expect(ratio).to_have_text("90%")
            page.locator('#workbenchTools [data-act=menu]').click()
            page.locator('.wb-menu [data-act=reset]').click()
            page.locator('#sideClose').click()
            page.wait_for_timeout(750)
            assert layouts["telemetry.landscape"]["v"] == 0
            assert layouts["telemetry.portrait"]["items"]
            fail_sync = True
            trend.locator(".rz-se").press("ArrowDown")
            expect(page.get_by_text("布局同步失败 · 布局保存失败")).to_be_visible()
            local_height = trend.evaluate("el=>el.offsetHeight")
            page.reload()
            assert trend.evaluate("el=>el.offsetHeight") == local_height
            page.set_viewport_size({"width": 720, "height": 1152})
            page.goto(url + "/widget.html?w=trend")
            expect(ratio).to_have_text("100%")
            assert not errors, errors
            page.close()
            check_auto_layout(browser, url)
            check_attitude_drag(browser, url)
            browser.close()
        finally:
            server.shutdown()
    print("PASS: display profiles, one-click layout on four devices, undo, restore and touch orbit direction")


if __name__ == "__main__":
    main()
