"""@file check_packets.py @module LinkHub/原始数据包浏览器验收
@brief 本地模拟串口，验证多包读数、波形、冻结、缓存隔离及桌面和触屏布局。
@frame 仅测试输入 @units ms、Hz、B @ref PROTOCOL-001
"""
import math
from pathlib import Path
import struct
import threading
import time
import unittest
from playwright.sync_api import sync_playwright, expect
from server_fixture import LinkHubServerTest
from linkhub.core import anocom


class Stream:
    is_open=True

    def __init__(self):
        self.pause=threading.Event()
        self.count=0

    def read(self, n):
        time.sleep(.01)
        if self.pause.is_set():
            return b''
        self.count+=1
        a=round(math.sin(self.count*.08)*123)
        def pkt(code,fmt,*args):
            return anocom.encode_frame(code,struct.pack('<'+fmt,*args))
        out=pkt(1,'6hB',a,21,-980,13,39,a,0)+pkt(3,'3hB',a,-132,2418,1)
        if self.count%2==0:
            out+=pkt(5,'3iB',631,0,624,5)+pkt(7,'3h',18,21,a)+pkt(8,'3i',842,-48,602)
        if self.count%10==0:
            out+=pkt(2,'4hB',181,49,310,264,31)+pkt(6,'5B',2,0,0,0,0)+pkt(13,'5H',1235,185,0,0,1)
            out+=pkt(64,'10h',*([1500]*10))+pkt(32,'8H',*range(8))+pkt(0xf5,'8I',self.count,2021,0,0,0,0,0,0)
        return out

    def close(self):
        self.is_open=False


class PacketUI(LinkHubServerTest):
    def test_packets(self):
        folder=Path(__file__).resolve().parents[4]/'tmp/screens/linkhub/packets'
        folder.mkdir(exist_ok=True,parents=True)
        link=self.service.core=self.service.LinkCore('模拟串口',poll_ms=0)
        link.set_modules(['monitor','record','analysis'])
        stream=link._ser=Stream()
        link._flush=lambda _:time.perf_counter()
        link._threads=[threading.Thread(target=link._read_loop,daemon=True)]
        link._threads[0].start()
        self.addCleanup(link.stop)
        with sync_playwright() as pw:
            browser=pw.chromium.launch()
            page=browser.new_page(has_touch=True,viewport=dict(width=1480,height=960))
            page.set_default_timeout(6500)
            errors=[]
            page.on('pageerror',lambda e: errors.append(str(e)))
            page.add_init_script("localStorage.setItem('linkhub.onboard','1')")
            page.route('**/*',lambda r:r.continue_(headers={**r.request.headers,'connection':'close'}))
            try:
                page.goto(self.base+'/#/overview')
                page.locator('#quickNav [data-quick="packets"]').click()
                first=page.locator('.pk-list button').first
                expect(first).to_contain_text('惯性测量')
                page.locator('.pk-scroll tr[data-field="2"] strong').click()
                expect(page.locator('.pk-bytes .picked')).to_have_count(2)
                page.wait_for_function("document.querySelector('.pk-list b').innerText !== '0 Hz'")
                expect(page.locator('#content > .widget')).to_have_count(0)
                page.screenshot(path=folder/'desktop.png')
                page.locator('[data-pin=values]').nth(2).click()
                page.locator('[data-pin=waves]').nth(0).click()
                page.locator('.pk-list button').filter(has_text='姿态欧拉角').click()
                page.locator('[data-pin=values]').first.click()
                page.locator('[data-pin=values]').nth(1).click()
                expect(page.locator('.pk-values .pk-tile')).to_have_count(3)
                expect(page.locator('.pk-waves svg path')).to_have_count(1)
                page.locator('[data-op=pause]').click()
                frozen=page.locator('.pk-metrics b').nth(1).inner_text()
                page.wait_for_timeout(350)
                self.assertEqual(frozen,page.locator('.pk-metrics b').nth(1).inner_text())
                page.locator('[data-op=pause]').click()
                page.screenshot(path=folder/'pinned.png')
                page.locator('[data-op=values]').click()
                expect(page.locator('.widget[data-id="packet-values"] .pk-tile')).to_have_count(3)
                page.locator('.widget[data-id="packet-values"]').scroll_into_view_if_needed()
                page.screenshot(path=folder/'panel.png')
                page.locator('#quickNav [data-quick="packets"]').click()
                page.locator('.pk-search input').fill('角速度')
                expect(page.locator('.pk-list button')).to_have_count(1)
                page.locator('.pk-search input').fill('')
                for name,width,height in [('tablet',1024,768),('phone',390,844)]:
                    page.set_viewport_size(dict(width=width,height=height))
                    page.wait_for_timeout(350)
                    self.assertTrue(page.evaluate("document.querySelector('.pk-page').scrollWidth<=document.querySelector('.pk-page').clientWidth+1"))
                    page.screenshot(path=folder/(name+'.png'))
                page.locator('.pk-detail').scroll_into_view_if_needed()
                page.evaluate("document.documentElement.dataset.theme='light'")
                page.screenshot(path=folder/'phone-fields.png')
                self.assertTrue(page.evaluate("document.querySelector('.pk-scroll').scrollWidth <= document.querySelector('.pk-scroll').clientWidth+1"))
                stream.pause.set()
                expect(page.locator('.pk-values footer').first).to_contain_text('过期')
                page.locator('[data-op=clear]').tap()
                expect(page.locator('.pk-list button')).to_have_count(0)
                expect(page.locator('.pk-values b').first).to_have_text('—')
                stream.pause.clear()
                expect(page.locator('.pk-values b').first).to_have_text('-9.8')
                self.assertFalse(errors,errors)
            finally:
                page.screenshot(path=folder/'last.png')
                print(errors)
                browser.close()


if __name__=='__main__':
    unittest.main()
