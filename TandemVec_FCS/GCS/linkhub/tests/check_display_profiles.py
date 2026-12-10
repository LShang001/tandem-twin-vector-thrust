"""用 Edge 验证设备预设与旋屏恢复。运行 py -3.12 check_display_profiles.py。

@file check_display_profiles.py
@module LinkHub/工作台交互回归
@brief 验证横竖屏缩放、布局持久化与旋屏时的面板复用。
"""
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Thread

from playwright.sync_api import expect, sync_playwright


class QuietHandler(SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass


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
            zoom.get_by_role("button", name="放大页面").click()
            expect(ratio).to_have_text("95%")
            trend.locator(".rz-se").press("ArrowDown")
            height = trend.evaluate("el=>el.offsetHeight")
            page.set_viewport_size({"width": 720, "height": 1152})
            expect(ratio).to_have_text("95%")
            assert trend.locator("canvas").evaluate("(el,old)=>el===old", canvas)
            assert zoom.locator("button").first.bounding_box()["width"] >= 43
            zoom.get_by_role("button", name="放大页面").click()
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
            ratio.click()
            expect(ratio).to_have_text("90%")
            page.locator(".wb-bar [data-act=reset]").click()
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
            browser.close()
        finally:
            server.shutdown()
    print("PASS: display profiles, layout restore, failed sync feedback and detached panel")


if __name__ == "__main__":
    main()
