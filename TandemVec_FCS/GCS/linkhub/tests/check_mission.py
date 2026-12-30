"""@file check_mission.py @module LinkHub/任务飞行浏览器验收
@brief 通过本机 HTTP 服务控制共轴 SIL，核对手动松手、切页接管和桌面/移动布局。
@frame NED 垂直取反的局部坐标系 @units m、秒
@ref PROTOCOL-001
"""
import csv
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from playwright.sync_api import sync_playwright, expect
from server_fixture import LinkHubServerTest


class MissionUI(LinkHubServerTest):
    def test_workstation(self):
        link = self.service.core = self.service.LinkCore('fixture')
        link.set_modules(['monitor', 'record'])
        tmp = self.enterContext(TemporaryDirectory(dir=Path(__file__).resolve().parents[4] / 'tmp'))
        self.enterContext(patch.object(self.service, 'OUTPUT_DIR', Path(tmp)))
        self.addCleanup(self.service.mission_station.close)
        self.addCleanup(link.stop)
        with sync_playwright() as pw:
            browser = pw.chromium.launch()
            page = browser.new_page(has_touch=True,viewport={'width': 1440, 'height': 900})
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
                # 只做离线规划，不创建实机会话；模板、复核、撤销与播放不应触发飞控命令。
                actions=[]
                page.on('request',lambda req:actions.append(req.url) if '/api/mission/control' in req.url else None)
                ui('templateTab').click()
                for kind in ('circle','eight','rectangle','grid'):
                    page.locator(f'[data-pattern={kind}]').click()
                    expect(ui('mini').locator('polyline')).to_have_count(1)
                ui('generate').click()
                expect(ui('metrics')).to_contain_text('8 个执行点')
                ui('continuous').check()
                expect(ui('smoothNote')).to_contain_text('带速通过')
                ui('spaceToggle').click();expect(ui('space')).to_be_visible()
                ui('higher').click();expect(ui('zRead')).to_have_text('0.10 m')
                ui('spaceToggle').click();expect(ui('map')).to_be_visible()
                page.locator('.ms-gradient summary').click();ui('ramp').click()
                expect(ui('table').locator('[data-field=up]').last).to_have_value('1')
                expect(ui('metrics')).to_contain_text('8 个执行点')
                ui('legsTab').click(); page.locator('[data-leg="2"]').click()
                self.assertGreater(float(ui('seek').input_value()),0)
                ui('rewind').click();ui('play').click();page.wait_for_timeout(200);ui('play').click()
                self.assertGreater(float(ui('seek').input_value()),0)
                ui('routeTab').click();ui('copy').click();ui('undo').click();ui('redo').click()
                expect(ui('table').locator('[data-i]')).to_have_count(9)
                ui('undo').click();expect(ui('metrics')).to_contain_text('8 个执行点')
                ui('library').click();ui('title').fill('巡检');ui('stash').click();ui('clear').click();ui('restore').click()
                expect(ui('metrics')).to_contain_text('8 个执行点');ui('library').click()
                ui('continuous').uncheck()
                ui('file').set_input_files(dict(name='route.csv',mimeType='text/csv',buffer=
                    b'n,e,up,speed,hold\n8,0,0,1,0\n1,0,0,1,0\n9,0,0,1,0\n'))
                expect(ui('metrics')).to_contain_text('23 m')
                ui('optimize').click();page.get_by_role('button',name='替换顺序').click()
                expect(ui('metrics')).to_contain_text('9 m')
                ui('undo').click();expect(ui('metrics')).to_contain_text('23 m')
                ui('demo').click();expect(ui('metrics')).to_contain_text('10.33')
                self.assertEqual(actions,[])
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
                ui('clear').click()
                ui('draw').click()
                page.mouse.move(x-80,y)
                page.mouse.down()
                page.mouse.move(x,y-60,steps=8)
                page.mouse.move(x+80,y,steps=8)
                page.mouse.up()
                expect(ui('table').locator('[data-i]')).to_have_count(3)
                page.locator('.ms-geo summary').click()
                ui('lat').fill('30.01')
                ui('lon').fill('110.25')
                ui('bind').click()
                expect(ui('origin')).to_contain_text('30.0100000')
                page.locator('.ms-geo summary').click()
                ui('demo').click()
                expect(ui('metrics')).to_contain_text('10.33')
                for w, h in [(390, 844), (910, 420), (1440, 900)]:
                    page.set_viewport_size({'width': w, 'height': h})
                    page.wait_for_timeout(200)
                    self.assertTrue(page.locator('.mission').evaluate('e=>e.scrollWidth<=e.clientWidth+1'))
                if not self.service.mission.twin_sil._program('coaxial'):
                    self.fail('请先构建三机型 SIL')
                ui('guided').check();expect(ui('metrics')).to_contain_text('10.33')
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
                with page.expect_download() as download:
                    ui('log').click()
                with download.value.path().open(encoding='utf8') as stream:
                    rows = list(csv.DictReader(stream))
                times = [int(r['t_ms']) for r in rows]
                self.assertEqual(times, sorted(set(times)))
                with page.expect_response('**/api/record/upload') as upload:
                    ui('store').click()
                name = upload.value.json()['name']
                self.assertTrue(name.startswith('LinkHub-SIL-'))
                _, replay = self.post('/api/record/replay', {'file': name, 'speed': 0})
                self.assertEqual(replay['total'], len(times))
                self.post('/api/record/replay_stop')
                self.assertTrue({1, 2, 4, 7} <= {int(r['phase']) for r in rows})
                ui('simYaw').select_option('90')
                ui('simulate').click()
                expect(ui('phase')).to_have_text('就绪')
                ui('manual').locator('summary').click()
                expect(page.locator('[data-yaw]')).to_contain_text('东')
                expect(page.locator('[data-stick=horizontal]')).to_contain_text('前右后左')
                expect(page.locator('[data-dir="3"]')).to_have_text('右')
                page.locator('[data-dir="3"]').hover()
                page.mouse.down()
                expect(ui('phase')).to_have_text('手动微调')
                page.wait_for_timeout(850)
                north,east,_ = map(float,ui('goal').inner_text().split('/'))
                self.assertLess(north,-.25)
                self.assertLess(abs(east),.05)
                page.mouse.up()
                expect(ui('message')).to_contain_text('手动保持')
                target = ui('goal').inner_text()
                page.wait_for_timeout(450)
                self.assertEqual(target, ui('goal').inner_text())
                page.locator('[data-wide]').click()
                cdp=page.context.new_cdp_session(page)
                def finger(selector,idx,x,y):
                    bounds=page.locator(selector).bounding_box()
                    return dict(id=idx,x=bounds['x']+x*bounds['width'],y=bounds['y']+y*bounds['height'])
                def touch(phase,*fingers):
                    cdp.send('Input.dispatchTouchEvent',{'type':'touch'+phase,'touchPoints':list(fingers)})
                # 小屏只有容器不滚动仍可能是圆盘被裁切或缩成零。核对实际触控区和操作按钮。
                for width,height in [(320,568),(360,640),(390,844),(568,320),(844,390),(1024,768)]:
                    page.set_viewport_size({'width':width,'height':height})
                    page.wait_for_timeout(120)
                    regions=ui('sticks').evaluate('''el=>Array.from(el.querySelectorAll(
                        '.ms-dial, .ms-stick-head button, .ms-stick-bottom')).map(n=>{
                        const r=n.getBoundingClientRect();
                        return [n.dataset.stick||n.tagName,r.x,r.y,r.right,r.bottom,r.width,r.height];
                    })''')
                    self.assertEqual(len(regions),7)
                    for kind,x,y,right,bottom,w,h in regions:
                        self.assertTrue(x>=0 and y>=0 and right<=width+1 and bottom<=height+1,regions)
                        if kind in ('lift','horizontal'):
                            self.assertGreaterEqual(min(w,h),115,regions)
                            self.assertAlmostEqual(w,h,delta=1)
                        if kind=='BUTTON':self.assertGreaterEqual(min(w,h),40,regions)
                # 触点仍按下时转屏，旧坐标失效，下一条杆量必须回中，不能继续沿用旧方向。
                sent=[]
                page.on('request',lambda req:sent.append(req.post_data_json)
                        if req.url.endswith('/api/mission/control') else None)
                touch('Start',finger('[data-stick=lift]',1,.5,.75),finger('[data-stick=horizontal]',2,.23,.74))
                expect(page.locator('[data-axes]')).to_contain_text('后')
                page.wait_for_timeout(230)
                self.assertTrue(all(v<0 for v in sent[-1]['data']))
                self.assertEqual(page.locator('[data-axes]').inner_text().split()[::2],['后','左','下'])
                page.set_viewport_size({'width':390,'height':844})
                expect(page.locator('[data-axes]')).to_have_text('前 0 右 0 上 0')
                page.wait_for_timeout(380)
                self.assertEqual((sent[-1]['action'],sent[-1]['data']),('body_stick',[0,0,0]))
                touch('End')
                page.set_viewport_size({'width':1440,'height':900})
                page.wait_for_timeout(170)
                left=finger('[data-stick=lift]',1,.5,.2)
                right=finger('[data-stick=horizontal]',2,.75,.25)
                touch('Start',left,right)
                page.wait_for_timeout(250)
                values=page.locator('[data-axes]').inner_text().split()
                self.assertTrue(all(int(v)>0 for v in values[1::2]))
                touch('End',left)
                page.wait_for_timeout(150)
                remaining=page.locator('[data-axes]').inner_text().split()
                self.assertEqual(remaining[1:4],values[1:4])
                self.assertEqual(remaining[-1],'0')
                touch('End')
                expect(page.locator('[data-axes]')).to_have_text('前 0 右 0 上 0')
                expect(ui('message')).to_contain_text('手动保持')
                expect(page.locator('[data-return]')).to_be_enabled()
                page.locator('[data-return]').click()
                expect(ui('phase')).to_have_text('自动返航')
                expect(ui('rtl')).to_be_disabled()
                page.locator('[data-wide]').click()
                ui('pause').click()
                expect(ui('phase')).to_have_text('返航暂停')
                ui('pause').click()
                expect(ui('phase')).to_have_text('自动返航')
                page.evaluate("async()=> (await import('/js/core.js')).showView('record')")
                page.wait_for_timeout(500)
                self.assertIsNone(self.service.mission_station.sid)
                self.assertIsNone(self.service.mission_station.console)
                self.assertFalse(link.running)
                page.evaluate("async()=> (await import('/js/core.js')).showView('mission')")
                page.set_viewport_size({'width':390,'height':844})
                ui('clear').click()
                ui('add').click()
                ui('after').check()
                expect(ui('metrics')).to_contain_text('另含返航')
                ui('simulate').click()
                expect(ui('range')).to_contain_text('距离')
                ui('start').click()
                expect(ui('homeNote')).to_contain_text('结束后自动返航')
                expect(ui('after')).to_be_disabled()
                expect(ui('phase')).to_have_text('自动返航',timeout=25000)
                self.assertTrue(page.locator('.mission').evaluate('e=>e.scrollWidth<=e.clientWidth+1'))
                expect(ui('phase')).to_have_text('返航到达',timeout=65000)
                expect(ui('stop')).to_be_disabled()
                with page.expect_download() as download:
                    ui('log').click()
                with download.value.path().open(encoding='utf8') as stream:
                    rows = list(csv.DictReader(stream))
                self.assertEqual({int(row['rtl']) for row in rows},{0,1,2,3,4})
                self.assertLessEqual(float(rows[-1]['home_distance_m']),.60)
                self.assertLess(float(rows[-1]['truth_launch_n_m'])**2+float(rows[-1]['truth_launch_e_m'])**2,2.56)
                self.assertEqual(errors, [])
            finally:
                page.goto('about:blank')
                page.wait_for_timeout(250)
                browser.close()


if __name__ == '__main__':
    unittest.main()
