"""@file check_wave_controls.py @module LinkHub/波形交互回归
@brief 通过生产 WebSocket 增量帧检查时基与量程、冻结及多窗口订阅。
@frame 日志与服务端时间轴 @units 秒、CSS 像素
"""
import math
import time
import unittest

from playwright.sync_api import sync_playwright, expect
from server_fixture import LinkHubServerTest


class Controls(LinkHubServerTest):
    def test_axis_controls(self):
        link = self.service.core = self.service.LinkCore('fixture')
        link.set_modules(['monitor', 'record'])
        self.addCleanup(link.stop)
        with sync_playwright() as pw:
            browser = pw.chromium.launch()
            page = browser.new_page(viewport={'width':1280, 'height':760})
            page.set_default_timeout(5000)
            # 测试浏览器关闭前主动释放 HTTP 连接池，避免 Windows Proactor 在退出时重置空闲连接。
            page.route('**/*', lambda route: route.continue_(headers={**route.request.headers, 'connection':'close'}))
            errors = []
            page.on('pageerror', lambda e:errors.append(str(e)))
            page.on('console', lambda m:errors.append(m.text) if m.type=='error' else None)
            page.goto(self.base + '/widget.html?w=trend')
            page.locator('[data-tools]').click()
            expect(page.locator('.scope-stage canvas')).to_be_visible()
            page.wait_for_timeout(250)
            self.assertIsNotNone(link._wave_wake)
            now = time.time()
            for i in range(150):
                link._record_hist(dict(roll_deg=math.sin(i),pitch_deg=2,heading_deg=155),now+i*.0001,3)
            page.wait_for_timeout(170)
            self.assertTrue(page.evaluate('window.__linkhubScope.stream().streaming'))
            self.assertEqual(page.evaluate('window.__linkhubScope.buf.get("roll_deg")?.length'),150)
            cv = page.locator('.scope-stage canvas')
            def snapshot():
                return page.evaluate('''()=>{
                    const {S,perf}=window.__linkhubScope;
                    return {span:S.span, end:S.tEnd, axes:S.chans.map(c=>[c.vert,c.offset]),paint:perf().n};
                }''')
            def wheel(x, y):
                page.mouse.move(x,y)
                page.mouse.wheel(0,-100)
                page.wait_for_timeout(130)
            box = cv.bounding_box()
            mid = box['x'] + box['width']*.5
            x, y = box['x'] + box['width'] - 20, box['y'] + box['height'] - 7
            first = snapshot()
            wheel(mid, y)
            second = snapshot()
            self.assertLess(second['span'], first['span'])
            self.assertEqual(second['axes'], first['axes'])
            page.mouse.dblclick(mid,y)
            self.assertIsNone(snapshot()['end'])
            page.locator('[data-m=split]').click()
            expect(cv).to_have_attribute('data-mode','split')
            center=box['y']+box['height']*.5
            wheel(x, center)
            third = snapshot()
            self.assertEqual(second['span'],third['span'])
            self.assertEqual([a[0]!='auto' for a in third['axes']],[False,True,False])
            page.mouse.down()
            page.mouse.move(x,center+15,steps=4)
            page.mouse.up()
            self.assertGreater(snapshot()['axes'][1][1],third['axes'][1][1])
            page.mouse.dblclick(x,center)
            self.assertEqual(snapshot()['axes'],first['axes'])
            page.locator('[data-k=hold]').click()
            page.mouse.move(10,10)
            page.wait_for_timeout(180)
            frozen = snapshot()
            for _ in range(12):
                link._record_hist({'roll_deg':3.14},time.time(),3)
                page.wait_for_timeout(18)
            self.assertEqual(frozen['paint'],snapshot()['paint'])
            page.locator('.back-flight').click()
            expect(page.locator('.flight-stage canvas')).to_be_visible()
            self.assertFalse(errors,errors)
            page.goto('about:blank')
            page.wait_for_timeout(300)
            self.assertIsNone(link._wave_wake)
            browser.close()


if __name__ == '__main__':
    unittest.main()
