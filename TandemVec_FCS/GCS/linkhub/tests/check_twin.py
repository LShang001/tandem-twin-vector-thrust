"""@file check_twin.py
@module LinkHub/全场景浏览器回归
@brief 在临时回环测试夹具中运行 Edge，检查 WebGL 和各数据源的实际界面。
@details 不打开设备，不保存用户配置。截图仅写入本次独立目录。
@frame NED @units 秒、米、度、像素
"""
import json
import base64
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import time
import unittest

from playwright.sync_api import sync_playwright, expect
from server_fixture import LinkHubServerTest, GCS_DIR


class CheckTwin(LinkHubServerTest):
    @classmethod
    def setUpClass(cls):
        package = os.environ.get('LINKHUB_TEST_PORTABLE')
        if not package:
            return super().setUpClass()
        # 便携版必须直接测冻结后的依赖及资源，仍然隔离 AppData 和串口。
        exe = Path(package).resolve() / 'resources/linkhub-service/linkhub-service.exe'
        test_dir = cls.enterClassContext(tempfile.TemporaryDirectory(dir=GCS_DIR.parents[1]/'tmp'))
        with socket.socket() as sock:
            sock.bind(('127.0.0.1',0))
            port=sock.getsockname()[1]
        cls.base=f'http://127.0.0.1:{port}'
        proc=subprocess.Popen([str(exe),'--offline','--no-broadcast','--host','127.0.0.1',
                               '--http-port',str(port),'--modules','relay,monitor'],
                              env=dict(os.environ,APPDATA=test_dir))
        def stop():
            try:
                if proc.poll() is None:
                    cls().post('/api/shutdown')
                    proc.wait(timeout=6)
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait(timeout=5)
        cls.addClassCleanup(stop)
        deadline=time.monotonic()+15
        while proc.poll() is None and time.monotonic()<deadline:
            try:
                info=cls().get('/api/twin/status')
                assert set(info['sil']['vehicles'])=={'tandem','coaxial','edf'}
                return
            except OSError:
                time.sleep(.1)
        raise RuntimeError('便携版未就绪')

    def test_scene(self):
        root = GCS_DIR.parents[1]
        screens = root / 'tmp/screens/linkhub'
        screens.mkdir(parents=True, exist_ok=True)
        out = Path(tempfile.mkdtemp(dir=screens, prefix='linkhub-twin-view-'))
        print('screenshots', out, flush=True)
        with sync_playwright() as pw:
            browser = pw.chromium.launch(channel='msedge', args=['--enable-unsafe-swiftshader'])
            page = browser.new_page(viewport={'width': 1440, 'height': 900})
            errors = []
            page.on('pageerror', lambda e: errors.append(str(e)))
            page.on('console', lambda m: errors.append(m.text) if m.type == 'error' and 'favicon' not in m.text else None)
            page.route('**/favicon.ico', lambda r: r.fulfill(status=204))
            sockets = []
            page.route_web_socket('**/ws', lambda ws: sockets.append(ws))
            page.set_default_timeout(15000)
            page.goto(self.base + '/twin.html')

            def shot(name):
                page.screenshot(path=out / (name+'.png'), full_page=True)
                self.assertTrue(page.evaluate('document.body.scrollWidth<=innerWidth'))
                self.assertEqual(errors, [])

            def seek(t):
                page.locator('#seek').evaluate('(el,t)=>{el.value=t;el.dispatchEvent(new Event("input"))}', t)
                expect(page.locator('#time')).to_have_text(f'T {t:.2f} s')

            try:
                page.wait_for_selector('#viewport canvas')
                expect(page.locator('#plate')).to_contain_text('共轴双桨')
                expect(page.locator('#vehicle')).to_have_value('coaxial')
                for name in ['profile','electronics','chassis','battery','rotors']:
                    page.click('[data-camera='+name+']')
                    page.wait_for_timeout(260)
                    shot(name)
                # 独立的绘图缓冲区输出同一个运行模型的五视图，不依赖桌面缩放。
                plate=page.evaluate('''async () => {
                  const {createScene}=await import('/js/twin/scene.mjs');
                  const {WebGLRenderer}=await import('/twin-assets/three/three.module.js');
                  const renderer=new WebGLRenderer({antialias:true,preserveDrawingBuffer:true});
                  const host=document.createElement('div');
                  host.style.cssText='position:fixed;left:-4000px;top:0;';document.body.append(host);
                  const view=createScene(host,renderer);
                  const sheet=document.createElement('canvas');sheet.width=2400;sheet.height=1510;
                  const pen=sheet.getContext('2d');pen.fillStyle='#101d2a';pen.fillRect(0,0,2400,1510);
                  pen.font='bold 44px Microsoft YaHei UI';pen.fillStyle='#f2f7fc';pen.fillText('共轴双桨',42,75);
                  pen.font='28px Microsoft YaHei UI';pen.fillStyle='#b7cad9';pen.fillText('底置双旋翼  /  开放式碳管机架',278,73);
                  pen.font='600 28px Consolas';pen.fillStyle='#87daff';pen.fillText('UniGNC    /    LinkHub',2000,72);
                  const shots=[['profile',32,112,1114,1352],['battery',1164,112,594,632],
                               ['electronics',1776,112,592,632],['chassis',1164,805,594,632],['rotors',1776,805,592,632]];
                  const labels=['整机外观','顶部电池舱','航电舱','着陆腿座','底置共轴双桨'];
                  let calls=0,triangles=0;
                  try {
                    for (const [i,[name,x,y,w,h]] of shots.entries()) {
                      host.style.width=w+'px';host.style.height=h+'px';view.setCamera(name);
                      view.inspectModel(0,false);
                      calls=Math.max(calls,renderer.info.render.calls);
                      triangles=Math.max(triangles,renderer.info.render.triangles);
                      pen.drawImage(renderer.domElement,x,y,w,h);
                      pen.fillStyle=i?'#d8e7f1':'#1d3448';pen.font='600 23px Microsoft YaHei UI';
                      pen.fillText(labels[i],x+(i?2:34),i?y+h+37:y+60);
                    }
                    const count=renderer.info.render.frame;
                    view.inspectModel(.1,false);
                    if(renderer.info.render.frame!==count) throw Error('静止机库重复渲染');
                    if(renderer.getContext().getError()) throw Error('WebGL 错误');
                  } finally {view.dispose();host.remove();}
                  return {image:sheet.toDataURL().split(',')[1],calls,triangles,after:renderer.info.memory};
                }''')
                (out/'coaxial.png').write_bytes(base64.b64decode(plate.pop('image')))
                print('studio render stats',plate)
                self.assertEqual(plate['after'],{'geometries':0,'textures':0})
                with page.expect_download() as download:
                    page.click('#glb')
                download.value.save_as(out/'LinkHub-Coaxial.glb')
                # 使用同一页面验证新旧机型的切换，不能下载到上一次检视的机体。
                page.click('[data-hangar-model=tandem]')
                expect(page.locator('#plate')).to_contain_text('纵列双发')
                for name in ['profile','electronics','chassis','battery','rotors']:
                    page.click('[data-camera='+name+']')
                    page.wait_for_timeout(180)
                    shot('tandem-'+name)
                page.click('#bareMotor')
                expect(page.locator('#bareMotor')).to_have_attribute('aria-pressed','true')
                page.click('[data-camera=battery]')
                page.wait_for_timeout(180)
                shot('tandem-bare')
                page.click('#bareMotor')
                page.check('#hangarSweep')
                page.click('#spin')
                expect(page.locator('#hangarSweep')).to_be_checked()
                page.click('#spin')
                page.uncheck('#hangarSweep')
                with page.expect_download() as download:
                    page.click('#glb')
                self.assertEqual(download.value.suggested_filename,'LinkHub-Tandem.glb')
                glb = out/'LinkHub-Tandem.glb'
                download.value.save_as(glb)
                data = glb.read_bytes()
                doc = json.loads(data[20:20+int.from_bytes(data[12:16], 'little')])
                self.assertEqual(doc['nodes'][0]['name'], 'tandem')
                self.assertIn('tandem-upper-rotor-blades', {n['name'] for n in doc['nodes']})
                if 'tandem' in self.get('/api/twin/status')['sil']['vehicles']:
                    page.click('#coaxRun')
                    expect(page.locator('#identity')).to_contain_text('纵列双发',timeout=40000)
                    expect(page.locator('#vehicle')).to_have_value('tandem')
                    seek(24)
                    shot('tandem-sil')
                    page.click('[data-source=studio]')
                page.click('[data-hangar-model=coaxial]')
                expect(page.locator('#plate')).to_contain_text('共轴双桨')
                page.click('#spin')
                expect(page.locator('#spin')).to_have_attribute('aria-pressed','true')
                page.click('[data-camera=profile]')
                page.set_viewport_size({'width':390,'height':844})
                page.wait_for_timeout(250)
                shot('studio-phone')
                page.set_viewport_size({'width':1440,'height':900})
                if 'coaxial' in self.get('/api/twin/status')['sil']['vehicles']:
                    page.click('#coaxRun')
                    expect(page.locator('#identity')).to_contain_text('共轴双桨',timeout=40000)
                    seek(20.8)
                    expect(page.locator('#details')).to_contain_text('电机 1')
                    expect(page.locator('#details')).to_contain_text('俯仰摆角')
                    page.select_option('#metric','front')
                    expect(page.locator('#truthKey')).to_have_text('电机 1')
                    shot('coax-sil')
                    with page.expect_download() as download:
                        page.click('#save')
                    download.value.save_as(out/'coaxial-sil.json')
                page.click('[data-source=virtual]')
                expect(page.locator('#identity')).to_contain_text('升高与横移', timeout=20000)
                expect(page.locator('#identity')).to_contain_text('纵列双发')
                page.wait_for_selector('#viewport canvas')
                seek(5.5)
                shot('virtual')
                page.click('#step')
                expect(page.locator('#time')).to_have_text('T 5.52 s')
                page.click('[data-camera=ground]')
                page.click('[data-camera=orbit]')
                page.click('[data-source=sil]')
                if self.get('/api/twin/status')['sil']['available']:
                    expect(page.locator('#identity')).to_contain_text('向北', timeout=40000)
                    seek(27)
                    expect(page.locator('#stats')).to_contain_text('估计 RMSE')
                    shot('sil')
                page.click('[data-source=plan]')
                expect(page.locator('#identity')).to_contain_text('MPC')
                page.select_option('#planner','convex')
                page.select_option('#scenario','figure8')
                page.click('#run')
                expect(page.locator('#identity')).to_contain_text('凸优化')
                seek(22)
                expect(page.locator('#stats')).to_contain_text('跟踪 RMSE')
                shot('plan')
                with page.expect_download() as download:
                    page.click('#save')
                path=out/'archive.json'
                download.value.save_as(path)
                page.set_input_files('#file',path)
                expect(page.locator('#identity')).to_contain_text('archive.json')
                csv = root/'TandemVec_FCS/tmp/modesweep/opt_mpc.csv'
                if csv.is_file():
                    page.set_input_files('#file',csv)
                    expect(page.locator('#identity')).to_contain_text('opt_mpc.csv')
                    expect(page.locator('#stats')).to_contain_text('跟踪 RMSE')
                    shot('csv')
                if os.environ.get('LINKHUB_TEST_ARCHIVE'):
                    archive=Path(os.environ['LINKHUB_TEST_ARCHIVE']).resolve()
                    page.set_input_files('#file',archive)
                    expect(page.locator('#identity')).to_contain_text(archive.name)
                    page.locator('#seek').evaluate('el=>{el.value=16;el.dispatchEvent(new Event("input"))}')
                    page.click('[data-camera=orbit]')
                    expect(page.locator('#metrics')).to_contain_text('滚转')
                    page.select_option('#metric','tracking')
                    expect(page.locator('#stats')).to_contain_text('跟踪 RMSE')
                    page.wait_for_timeout(250)
                    shot('guidance')
                page.click('[data-source=hil]')
                sample={'t':0.2,'vehicle':'tandem','plant':'dll','truth':{'p':[2,1,-8],'rpy':[5,0,0]},
                        'estimate':{'p':[None,None,-7.8],'rpy':[5,0,1]}}
                status,_ = self.post('/api/twin/hil',{'session':'simulated','frames':[sample]})
                self.assertEqual(status,200)
                expect(page.locator('#details')).to_contain_text('-0.200')
                expect(page.locator('#status')).to_contain_text('断流')
                page.click('[data-source=live]')
                page.wait_for_timeout(200)
                sockets[-1].send(json.dumps({'type':'tick','ts':123.1,'status':{'running':True,'last_rx_age_ms':3,'protocol':'mavlink'},
                    'ages':{'3':10,'8':30},'telemetry':{'3':{'roll_deg':10,'pitch_deg':2,'heading_deg':30},
                    '8':{'rel_n_m':1,'rel_e_m':3,'rel_h_m':7.55}}}))
                expect(page.locator('#metrics')).to_contain_text('7.55')
                expect(page.locator('#details')).not_to_contain_text('真值')
                page.click('[data-source=virtual]')
                expect(page.locator('#identity')).to_contain_text('升高与横移')
                page.set_viewport_size({'width':390,'height':844})
                seek(13)
                shot('phone')
                if os.environ.get('LINKHUB_TEST_PORTABLE'):
                    page.set_viewport_size({'width':1366,'height':768})
                    page.goto(self.base + '/')
                    page.wait_for_selector('#flightTwin')
                    page.click('#onboard [data-x]')
                    with page.expect_popup() as popup:
                        page.click('#flightTwin')
                    opened=popup.value
                    expect(opened.locator('#plate')).to_contain_text('共轴双桨')
                    expect(opened.locator('#viewport canvas')).to_be_visible()
                    opened.close()
                    page.goto(self.base + '/twin.html?embedded=1&source=live')
                    expect(page.locator('header')).to_be_hidden()
                    expect(page.locator('#viewport canvas')).to_be_visible()
                    self.assertTrue(any(w['id']=='twin' for w in self.get('/api/widgets')['widgets']))
                print('Edge WebGL, SIL, planner, CSV, replay, HIL, live and phone layout OK')
            finally:
                if errors:
                    print('browser errors',errors[:4])
                if page.locator('#status').count():
                    print('last state',page.locator('#status').inner_text(),page.locator('#notice').text_content())
                browser.close()


if __name__=='__main__':
    unittest.main()
