"""@file check_wave_controls.py @module LinkHub/波形交互回归
@brief 通过生产 WebSocket 增量帧检查时基与量程、冻结及多窗口订阅。
@frame 日志与服务端时间轴 @units 秒、CSS 像素
"""
import math
import time
import unittest

from playwright.sync_api import sync_playwright, expect
from server_fixture import LinkHubServerTest


def prepare_page(page):
    # 只跟踪真实连接，页面仍使用浏览器原生 WebSocket。退出前等待关闭握手，避免直接销毁进程。
    page.route('**/*', lambda route: route.continue_(headers={**route.request.headers, 'connection':'close'}))
    page.add_init_script('''{
      const sockets = new Set();
      window.WebSocket = class extends WebSocket {
        constructor(...args) {
          super(...args); sockets.add(this);
          this.addEventListener('close', () => sockets.delete(this), {once:true});
        }
      };
      window.finishWaveTest = () => Promise.all(Array.from(sockets, socket => new Promise(resolve => {
        socket.addEventListener('close', resolve, {once:true}); socket.close(1000);
      })));
    }''')


class Controls(LinkHubServerTest):
    def test_replay_mission_channels(self):
        link = self.service.core = self.service.LinkCore('fixture')
        link.set_modules(['monitor', 'record'])
        self.addCleanup(link.stop)
        folder = self.service._app_data_dir() / self._testMethodName
        folder.mkdir(exist_ok=True, parents=True)
        f7 = folder / 'mission.csv'
        f7.write_text('t_ms,mission_heading_deg,mission_position_n_m,mission_home_distance,mission_rtl\n'
                      '0,358,0,1.2,2\n100,359,0,1.1,3\n200,0,0,1,3\n300,1,0,.9,3\n', encoding='utf8')
        route = folder / 'track.csv'
        route.write_text('t_ms,phase,n_m,e_m,target_n_m,target_e_m,truth_n_m\n0,5,0,1,1,2,0\n', encoding='utf8')
        ordinary = folder / 'other.csv'
        ordinary.write_text('t_ms,phase,index\n0,1,3\n', encoding='utf8')

        def replay(path):
            link.replay_start(str(path), 0)
            link._replay_thread.join(2)
            self.assertTrue(link.replay_state()['finished'])

        with sync_playwright() as pw:
            browser = pw.chromium.launch()
            page = browser.new_page(viewport={'width':1280,'height':760})
            page.set_default_timeout(5000)
            prepare_page(page)
            errors=[]
            page.on('pageerror',lambda e:errors.append(str(e)))

            def open_scope():
                if not page.locator('.scope-stage canvas').is_visible():page.locator('[data-tools]').click()
                expect(page.locator('.scope-stage canvas')).to_be_visible()

            def choice(key):
                return page.locator(f'.sc-pi[data-k="{key}"]')

            try:
                page.goto(self.base+'/widget.html?w=trend')
                open_scope();page.locator('.sc-add').click()
                heading=choice('mission_heading_deg')
                expect(heading).to_have_count(0)
                replay(f7)
                expect(heading).to_have_text('任务机头航向')
                expect(choice('mission_home_distance')).to_have_text('距起飞点')
                expect(choice('mission_position_n_m')).to_have_text('导航 · 北')
                heading.click()
                self.assertGreater(page.locator('.sc-pick').evaluate('el=>el.scrollTop'),0)
                expect(heading).to_be_in_viewport()
                # 将首屏历史回填压在统计节流窗口内，又晚于首轮空画布和 ResizeObserver。
                def slow_history(route):
                    time.sleep(.09)
                    route.fallback()
                page.route('**/api/analysis/series?**', slow_history)
                page.evaluate('finishWaveTest()')
                page.reload();open_scope()
                expect(page.locator('[data-key=mission_heading_deg] .sc-name')).to_have_text('任务机头航向')
                # 等实际测量行就绪，避免 wait_for_function 在启用脚本 CSP 的页面执行字符串。
                stats = page.locator('.sc-m').filter(has=page.locator('[data-focus=mission_heading_deg]'))
                expect(stats.locator('[data-m=pp]')).to_have_text('3.00')
                self.assertEqual(page.evaluate('window.__linkhubScope.buf.get("mission_heading_deg")?.length'),4)
                self.assertEqual(page.evaluate('window.__linkhubScope.stats().find(x=>x.key==="mission_heading_deg").st.pp'),3)
                self.assertEqual([x[1] for x in link.hist_raw('mission_heading_deg')],[358,359,0,1])
                # 暂停定位时第一条快照先到，历史请求稍后才到。表格和曲线应一起收敛，随后停止重绘。
                state=link.replay_state()
                link.replay_control(state['id'],position_ms=200,paused=True)
                expect(stats.locator('[data-m=pp]')).to_have_text('2.00')
                page.wait_for_timeout(360)
                painted=page.evaluate('window.__linkhubScope.perf().n')
                page.wait_for_timeout(360)
                self.assertEqual(page.evaluate('window.__linkhubScope.perf().n'),painted)
                link.replay_control(state['id'],step=1)
                expect(stats.locator('[data-m=pp]')).to_have_text('3.00')
                link.replay_stop();replay(route)
                page.locator('.sc-add').click();expect(choice('phase')).to_have_text('任务阶段')
                choice('phase').click()
                link.replay_stop();replay(ordinary)
                expect(page.locator('[data-key=phase] .sc-name')).to_have_text('phase')
                self.assertFalse(errors,errors)
            finally:
                page.evaluate('window.finishWaveTest?.()')
                page.goto('about:blank');page.wait_for_timeout(300);browser.close()

    def test_axis_controls(self):
        link = self.service.core = self.service.LinkCore('fixture')
        link.set_modules(['monitor', 'record'])
        self.addCleanup(link.stop)
        with sync_playwright() as pw:
            browser = pw.chromium.launch()
            page = browser.new_page(viewport={'width':1280, 'height':760})
            page.set_default_timeout(5000)
            prepare_page(page)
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
            page.evaluate('finishWaveTest()')
            page.goto('about:blank')
            page.wait_for_timeout(300)
            self.assertIsNone(link._wave_wake)
            browser.close()


if __name__ == '__main__':
    unittest.main()
