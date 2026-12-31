"""用合成记录验证服务、工作线程、复盘页面和主窗口的隔离。

@file check_review_window.py
@module LinkHub/前端回归
@brief 真实回环 HTTP 服务上核对单记录与双记录读取。
@details 临时目录只存测试数据，使用真实记录器，不打开串口。
@frame 记录相对坐标
@units 毫秒、米
"""
import csv
import math
import unittest
from io import BytesIO
from pathlib import Path
from PIL import Image, ImageChops
from playwright.sync_api import expect, sync_playwright
from server_fixture import LinkHubServerTest

OUT = Path(__file__).resolve().parents[4] / 'tmp/screens/linkhub/review-window'


class ReviewWindow(LinkHubServerTest):
    def test_review(self):
        from datalog import CsvRecorder
        OUT.mkdir(exist_ok=True, parents=True)
        root = self.service._app_data_dir() / 'records'
        self.service.OUTPUT_DIR = root
        core = self.service.core = self.service.LinkCore('offline', enable_broadcast=False)
        core.set_modules(['relay', 'monitor', 'record'])
        self.addCleanup(core.record_stop)
        self.addCleanup(core.replay_stop)
        names = ['主记录 A & 01.csv', '对照 B #2.csv']
        for i, name in enumerate(names):
            rec = CsvRecorder(str(root / name))
            rec.start()
            try:
                for j in range(601):
                    rec.write({'t_ms': j * 50, 'rel_n_m': 7 * math.sin(j / 83 + i * .2),
                               'rel_e_m': j / 22, 'rel_h_m': (12 - i * 3) * math.sin(j * math.pi / 600)})
            finally:
                rec.stop()
        current = root / '当前录制.csv'
        core.record_start(str(current))
        core._write_record(1000)
        with sync_playwright() as pw:
            browser = pw.chromium.launch(args=['--enable-unsafe-swiftshader'])
            context = browser.new_context(viewport={'width': 1366, 'height': 768})
            errors, writes = [], []
            context.on('page', lambda p: p.on('pageerror', lambda e: errors.append(str(e))))
            context.on('request', lambda r: writes.append(r.url) if r.method != 'GET' and '/api/record/' in r.url else None)
            page = context.new_page()
            page.add_init_script("localStorage.setItem('linkhub.onboard','1')")
            page.goto(self.base + '/#/record')
            find = page.get_by_role('searchbox', name='筛选记录')
            launch = page.locator('[data-k=review]')
            expect(launch).to_be_enabled()
            find.fill('当前录制')
            expect(launch).to_be_disabled()
            find.fill('主记录')
            page.locator('[data-k=against]').select_option(names[1])
            expect(launch).to_have_text('双记录复盘')
            page.locator('.widget[data-id=record]').screenshot(path=OUT/'records.png')
            with page.expect_popup() as popup:
                launch.click()
            review = popup.value
            expect(review.locator('#name0')).to_contain_text(names[0])
            expect(review.locator('#name1')).to_contain_text(names[1])
            review.locator('#peak').click()
            expect(review.locator('#h0')).to_have_text('12.00 m')
            expect(review.locator('#h1')).to_have_text('9.00 m')
            for w, h in [(1366,768),(390,844)]:
                review.set_viewport_size({'width':w,'height':h})
                review.locator('#persp').click()
                review.screenshot(path=OUT/f'review-{w}.png', full_page=True)
                self.assertTrue(review.evaluate('document.documentElement.scrollWidth<=innerWidth'))
                def image():
                    im = Image.open(BytesIO(review.locator('#world').screenshot())).convert('RGB')
                    return im.crop((im.width//5, im.height//3, im.width*4//5, im.height*4//5))
                before = image()
                palette = before.getcolors(before.width * before.height)
                self.assertGreater(sum(n for n,(r,g,b) in palette if g>170 and b>115 and r<125),50)
                self.assertGreater(sum(n for n,(r,g,b) in palette if r>210 and g>120 and b<140),50)
                review.locator('#top').click()
                self.assertIsNotNone(ImageChops.difference(before, image()).getbbox())
            review.close()
            self.assertTrue(core.record_state()['on'])
            core._write_record(1001)
            core.record_stop()
            with current.open(encoding='utf8') as f:
                self.assertEqual(len(list(csv.DictReader(f))),2)
            core.replay_start(str(root/names[0]), .5)
            previous = core.replay_state()['id']
            page.locator('[data-k=against]').select_option('')
            with page.expect_popup() as popup:
                launch.click()
            review = popup.value
            expect(review.locator('#name0')).to_contain_text(names[0])
            expect(review.locator('#second')).to_be_hidden()
            review.locator('#play').click()
            expect(review.locator('#time')).not_to_have_text('0.00 s / 30.00 s')
            # 测试大文件列表先行拦截，错误时不退回示例轨迹。
            with (root / 'large.csv').open('xb') as f:
                f.truncate(32 * 1024 * 1024 + 1)
            fetched = []
            context.on('request', lambda r: fetched.append(r.url))
            review.goto(self.base + '/review.html?large=1#a=large.csv')
            expect(review.locator('#notice')).to_contain_text('32 MiB')
            self.assertFalse(any('/download/large.csv' in url for url in fetched))
            expect(review.locator('#world')).to_be_hidden()
            review.goto(self.base + '/review.html?missing=1#a=absent.csv')
            expect(review.locator('#notice')).to_contain_text('找不到记录')
            expect(review.locator('#world')).to_be_hidden()
            review.close()
            self.assertEqual(core.replay_state()['id'],previous)
            self.assertFalse(core.replay_state()['finished'])
            self.assertEqual(writes, [])
            self.assertEqual(errors, [])
            browser.close()


if __name__ == '__main__':
    unittest.main()
