"""@file check_mission.py @module LinkHub/任务飞行浏览器验收
@brief 通过本机 HTTP 服务控制共轴 SIL，核对手动松手、切页接管和桌面/移动布局。
@frame NED 垂直取反的局部坐标系 @units m、秒
@ref PROTOCOL-001
"""
import unittest
from playwright.sync_api import sync_playwright, expect
from server_fixture import LinkHubServerTest


class MissionUI(LinkHubServerTest):
    def test_workstation(self):
        link = self.service.core = self.service.LinkCore('fixture')
        link.set_modules(['monitor', 'record'])
        self.addCleanup(self.service.mission_station.close)
        self.addCleanup(link.stop)
        with sync_playwright() as pw:
            browser = pw.chromium.launch()
            page = browser.new_page(viewport={'width': 1440, 'height': 900})
            page.set_default_timeout(5000)
            errors = []
            page.on('pageerror', lambda exc: errors.append(str(exc)))
            page.route('**/*', lambda route: route.continue_(headers={**route.request.headers, 'connection':'close'}))
            page.add_init_script("localStorage.setItem('linkhub.onboard','1')")
            page.goto(self.base + '/#/mission')

            def ui(name):
                return page.locator('[data-m="' + name + '"]')

            try:
                expect(ui('metrics')).to_contain_text('10.33')
                ui('clear').click()
                box = ui('map').bounding_box()
                x, y = box['x'] + box['width']/2, box['y'] + box['height']/2
                page.mouse.click(x, y)
                expect(ui('metrics')).to_contain_text('1 个执行点')
                page.mouse.move(x, y)
                page.mouse.down()
                page.mouse.move(x + 40, y - 40, steps=5)
                page.mouse.up()
                expect(ui('metrics')).not_to_contain_text(' · 0 m')
                for field in ['n', 'e']:
                    self.assertGreater(float(ui('table').locator(f'[data-field={field}]').input_value()), 0)
                ui('table').locator('[data-field=n]').fill('10')
                ui('table').locator('[data-field=e]').fill('0')
                expect(ui('metrics')).to_contain_text('10 m')
                ui('zones').click()
                page.mouse.click(x, y)
                expect(ui('metrics')).to_contain_text('绕行 3 点')
                ui('detour').uncheck()
                expect(ui('metrics')).to_contain_text('穿过禁入区')
                expect(ui('start')).to_be_disabled()
                ui('demo').click()
                expect(ui('metrics')).to_contain_text('10.33')
                for w, h in [(390, 844), (910, 420), (1440, 900)]:
                    page.set_viewport_size({'width': w, 'height': h})
                    page.wait_for_timeout(200)
                    self.assertTrue(page.locator('.mission').evaluate('e=>e.scrollWidth<=e.clientWidth+1'))
                if not self.service.mission.twin_sil._program('coaxial'):
                    self.fail('请先构建三机型 SIL')
                ui('simulate').click()
                expect(ui('phase')).to_have_text('就绪')
                ui('start').click()
                expect(ui('phase')).to_have_text('执行中')
                expect(ui('clear')).to_be_disabled()
                ui('pause').click()
                expect(ui('phase')).to_have_text('已暂停')
                ui('pause').click()
                expect(ui('phase')).to_have_text('执行中')
                page.keyboard.press('Escape')
                expect(ui('phase')).to_have_text('已交还')
                page.wait_for_timeout(300)
                ui('simulate').click()
                expect(ui('phase')).to_have_text('就绪')
                ui('manual').locator('summary').click()
                page.locator('[data-dir="3"]').hover()
                page.mouse.down()
                expect(ui('phase')).to_have_text('手动微调')
                page.wait_for_timeout(850)
                east = float(ui('goal').inner_text().split('/')[1])
                self.assertGreater(east, .25)
                page.mouse.up()
                expect(ui('message')).to_contain_text('手动保持')
                target = ui('goal').inner_text()
                page.wait_for_timeout(450)
                self.assertEqual(target, ui('goal').inner_text())
                page.evaluate("async()=> (await import('/js/core.js')).showView('record')")
                page.wait_for_timeout(500)
                self.assertIsNone(self.service.mission_station.sid)
                self.assertIsNone(self.service.mission_station.console)
                self.assertFalse(link.running)
                self.assertEqual(errors, [])
            finally:
                page.goto('about:blank')
                browser.close()


if __name__ == '__main__':
    unittest.main()
