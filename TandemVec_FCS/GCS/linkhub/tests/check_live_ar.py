"""AR 实时遥测回归，不读日志、不访问串口或真实摄像头。

@file check_live_ar.py
@module LinkHub/实时 AR
@brief 模拟 WebSocket 推送并验证浏览器和左右眼的实际画面。
@details 传入 --device 指定独立 IWER 测试驱动，可用 --web 核对便携版。
@frame 头显视野
@units 米、秒、毫秒、像素
"""
import argparse
import json
import math
from io import BytesIO
from pathlib import Path
from urllib.parse import urlsplit
from PIL import Image
from playwright.sync_api import sync_playwright, expect

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT.parents[2] / 'tmp/screens/linkhub/live-ar'
URL = 'http://localhost:17519'


def check(browser, web, width, height, device=None):
    page = browser.new_page(viewport={'width': width, 'height': height}, has_touch=width < 800)
    page.set_default_timeout(6000)
    errors, sockets, requests = [], [], []
    packages = set()
    page.on('pageerror', lambda e: errors.append(str(e)))
    page.on('console', lambda m: errors.append(m.text) if m.type == 'error' else None)
    if device:
        page.add_init_script(path=device)
    else:
        page.add_init_script("Object.defineProperty(navigator,'xr',{value:undefined})")

    def route(r):
        path = urlsplit(r.request.url).path
        requests.append(path)
        if path in ('/ar13.apk','/ar12.apk'):
            assert r.request.method == 'HEAD'
            if path in packages:
                return r.fulfill(status=200,headers={'Content-Type':'application/vnd.android.package-archive','Content-Length':'2048'})
            return r.fulfill(status=200,headers={'Content-Type':'text/html','Content-Length':'120'})
        assert r.request.url.startswith(URL + '/') and r.request.method == 'GET'
        if path == '/api/modules':
            return r.fulfill(json={'ok':True,'enabled':['relay','monitor']})
        if path == '/api/analysis/series':
            now = 1800000000 + seq*.1
            series = {}
            for prefix,unit in [('acc','ms2'),('gyro','dps')]:
                for i,axis in enumerate('xyz'):
                    series[f'{prefix}_{axis}_{unit}'] = [
                        [now-j*.01, round((i+1)*math.sin((seq*10-j)*.13+i) +
                         (-9.8 if prefix=='acc' and i==2 else 0),3)] for j in range(300,-1,-1)]
            return r.fulfill(json={'ok':True,'series':series})
        file = web / path.lstrip('/')
        if file.is_file():
            return r.fulfill(path=file)
        return r.fulfill(status=204)

    page.route('**/*', route)
    page.route_web_socket('**/ws', lambda ws: sockets.append(ws))
    page.goto(URL+'/ar.html#ar')
    health = page.locator('#health')
    readout = page.locator('#readout')
    expect(health).to_have_text('等待状态')
    assert len(sockets) == 1
    seq = 0

    def feed(alt, expired=False, replay=False, alarm=False):
        nonlocal seq
        seq += 1
        sockets[-1].send(json.dumps({'type':'tick','ts':1800000000 + seq*.1,
            'status':{'running':True,'last_rx_age_ms':8,'fps':102,'modules':['monitor','relay'],
                      'protocol':'anocom','record':{'on':True},'replay':{'on':replay}},
            'ages':{'1':2300 if expired else 5,'8':2100 if expired else 10,
                    '3':2200 if expired else 0,'5':10,'6':12,'7':7,'13':0,'48':18},
            'telemetry':{'1':{'gyro_x_dps':0,'gyro_y_dps':-1.2,'gyro_z_dps':2.8,
                              'acc_x_ms2':.2,'acc_y_ms2':-.1,'acc_z_ms2':-9.8},
                         '8':{'rel_n_m':4*math.cos(seq*.18),'rel_e_m':4*math.sin(seq*.18),'rel_h_m':alt},
                         '3':{'roll_deg':-8,'pitch_deg':4.6,'heading_deg':271},
                         '5':{'alt_fu_m':alt},'6':{'flight_mode':1},
                         '7':{'vel_n_ms':3,'vel_e_ms':4,'vel_up_ms':2.5+seq*.04},
                         '13':{'bat_voltage_v':15.76,'bat_current_a':3.4},
                         '48':{'gps_fix':6,'gps_sats':31}},
            'alarms':{'active':[{'level':'crit','title':'测试告警'}] if alarm else []}}))

    try:
        feed(0)
        expect(readout).to_contain_text('融合高度 0.0 m')
        expect(readout).to_contain_text('地速 5.0 m/s')
        for j in range(24):
            feed(18+j*.3)
            page.wait_for_timeout(45)
        expect(readout).to_contain_text('北东上 -0.8 / -3.9 / 24.9 m')
        expect(readout).to_contain_text('角速度 0.0 / -1.2 / 2.8')
        expect(readout).to_contain_text('加速度 0.2 / -0.1 / -9.8')
        assert '/api/analysis/series' in requests
        await_waves = '''async()=>{const {snapshot}=await import('/js/space/telemetry.js');
            const d=snapshot();return Object.values(d.waves).every(a=>a.length>=250)}'''
        page.wait_for_function(await_waves,timeout=1250)
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth')
        if not device:
            expect(page.locator('#enter')).to_be_disabled()
            page.screenshot(path=OUT/f'live-{width}.png',full_page=True)
            page.locator('#themeSeg [data-mode=light]').click()
            expect(page.locator('html')).to_have_attribute('data-theme','light')
            assert page.locator('#enter').evaluate('(b)=>getComputedStyle(b).backgroundColor!==getComputedStyle(b).color')
            page.wait_for_function('''()=>document.querySelector('[data-card=att] canvas').getContext('2d').getImageData(40,85,1,1).data[0]>180''')
            assert page.evaluate('document.documentElement.scrollWidth<=innerWidth')
            page.screenshot(path=OUT/f'live-light-{width}.png',full_page=True)
            page.locator('#themeSeg [data-mode=dark]').click()
            page.wait_for_function('''()=>document.querySelector('[data-card=att] canvas').getContext('2d').getImageData(40,85,1,1).data[0]<90''')
            expect(page.locator('article:visible')).to_have_count(11)
            page.locator('#clean').click()
            expect(page.locator('article button:visible')).to_have_count(0)
            page.wait_for_timeout(160)
            page.screenshot(path=OUT/f'film-{width}.png',full_page=True)
            page.locator('#clean').click()
            page.get_by_role('checkbox',name='卫星定位').uncheck()
            expect(page.locator('article:visible')).to_have_count(10)
            page.get_by_role('button',name='放大机体姿态').click()
            expect(page.locator('[data-card=att] canvas')).to_have_attribute('title','机体姿态 · 110%')
            page.locator('#contrast').click()
            page.wait_for_timeout(140)
            page.locator('#primary').click()
            expect(page.locator('article:visible')).to_have_count(5)
            page.screenshot(path=OUT/f'compact-{width}.png',full_page=True)
            feed(57,expired=True)
            expect(readout).to_contain_text('横滚 —')
            expect(readout).to_contain_text('北东上 — / — / —')
            expect(readout).to_contain_text('角速度 — / — / —')
            expect(readout).to_contain_text('加速度 — / — / —')
            expect(readout).to_contain_text('57.0 m')
            feed(72,replay=True)
            expect(health).to_contain_text('回放中')
            expect(readout).not_to_contain_text('72.0 m')
            feed(45,alarm=True)
            expect(readout).to_contain_text('测试告警')
            expect(health).to_have_text('数据停滞',timeout=2700)
            expect(readout).not_to_contain_text('45.0 m')
            feed(82)
            expect(readout).to_contain_text('82.0 m')
            if width>800:
                # 模拟局域网 HTTP，旧版服务可能给未知路径返回站点首页。
                page.add_init_script("Object.defineProperty(window,'isSecureContext',{value:false})")
                for version in ['1.2','1.3']:
                    path='/ar'+version.replace('.','')+'.apk'
                    packages.add(path);requests_before=len(requests);page.reload()
                    link=page.locator('#getApp');expect(link).to_be_visible()
                    expect(link).to_have_attribute('href',path)
                    expect(link).to_have_attribute('download',f'LinkHub-AR-{version}.apk')
                    expect(link).to_contain_text(version)
                    assert [p for p in requests[requests_before:] if p.endswith('.apk')]==(
                        ['/ar13.apk','/ar12.apk'] if version=='1.2' else ['/ar13.apk'])
                print('PASS 安装包 1.3 优先、1.2 回退及 HTML 误响应过滤',flush=True)
        else:
            expect(page.locator('#enter')).to_be_enabled()
            # 只读截取 Three.js 实际提交的每张卡片的世界矩阵和双眼视图。
            page.evaluate('''async()=>{
              const T=await import('/js/xr/vendor/graphics.js');
              const draw=T.Mesh.prototype.onBeforeRender;
              window.matrices={};window.models={};
              T.Mesh.prototype.onBeforeRender=function(...args){
                const card=this.userData.card;
                if(card)matrices[card.id]=this.matrixWorld.toArray();
                if(this.name==='space-menu')window.actualMenu=this;
                if(this.name==='surface-preview'){window.previewPose=this.matrixWorld.toArray();window.outline=this;}
                if(this.name==='placement-help')window.placementHelp=this;
                if(this.name.startsWith('body-'))models[this.name.slice(5)]=this;
                return draw.apply(this,args);
              };
            }''')
            page.locator('#enter').click()
            page.wait_for_function('xrTest.frames>5', polling=40)
            views = page.evaluate('xrTest.views')
            assert page.evaluate('xrTest.mode')=='immersive-ar'
            assert [v['eye'] for v in views]==['left','right']
            feed(123.4)
            expect(readout).to_contain_text('123.4 m')
            page.wait_for_timeout(150)
            im = Image.open(BytesIO(page.screenshot(path=OUT/'stereo.png'))).convert('RGB')
            for v in views:
                eye = im.crop((round(v['x']*im.width),0,round((v['x']+v['w'])*im.width),im.height))
                for x in [0,eye.width//2]:
                    region = eye.crop((x,0,x+eye.width//2,eye.height))
                    assert sum(n for n,(r,g,b) in region.getcolors(region.width*region.height)
                               if g>160 and b>130 and r<145)>60
            def advance(script):
                n=page.evaluate('xrTest.frames')
                page.evaluate(script)
                page.wait_for_function('n=>xrTest.frames>n+4',arg=n,polling=30)
            original=page.evaluate('matrices')
            assert len(original)==11, original.keys()
            assert page.evaluate('models.model.visible && models.six.visible')
            assert page.evaluate('models.six.geometry.attributes.position.count>5000')
            advance('head(.24,.32)')
            assert original==page.evaluate('matrices')
            page.screenshot(path=OUT/'turn.png')
            advance('head(0,0)')
            advance('point(-.84,.19)')
            advance('trigger(1)')
            advance('point(-.60,.40)')
            advance('trigger(0)')
            moved=page.evaluate('matrices')
            assert all(moved[k]==v for k,v in original.items() if k!='position')
            delta=moved['position'][12]-original['position'][12]
            assert abs(delta-.24)<.01,delta
            advance('point(0,0);head(-.12,-.25)')
            assert moved==page.evaluate('matrices')
            feed(97)
            page.screenshot(path=OUT/'placed.png')
            print('转头与侧移前后世界矩阵不变，单独移动位置卡',round(delta,3),'m，其他十张未动',flush=True)
            # 右侧姿态卡加号。扳机按下时检验缩放，松开后不移动其它卡片。
            advance('head(0,0);point(1.08,.32)')
            advance('trigger(1)')
            advance('trigger(0)')
            resized=page.evaluate('matrices')
            assert abs(resized['att'][5]-1.1)<.001,resized['att']
            assert all(resized[k]==v for k,v in moved.items() if k!='att')
            feed(30)
            expect(readout).to_contain_text('30.0 m')
            advance('head(0,0)')
            assert page.evaluate('models.six.visible && models.model.visible')
            feed(95,replay=True)
            expect(readout).to_contain_text('回放中')
            expect(readout).not_to_contain_text('95.0 m')
            page.evaluate('window.testSession.end()')
            expect(page.locator('#eyes')).to_have_count(0)
            feed(11)
            expect(readout).to_contain_text('11.0 m')
            # 换一个朝向和站位再进，按上一次保存的相对坐标恢复。拍摄锁定不应禁止打开菜单。
            expect(page.locator('#layoutState')).to_contain_text('已保存')
            page.locator('#lock').click()
            expect(page.locator('#reset')).to_be_disabled()
            page.evaluate('window.matrices={};head(.21,.28);point(0,0)')
            page.locator('#enter').click()
            page.wait_for_function('Object.keys(matrices).length===11',polling=40)
            restored=page.evaluate('matrices')
            for k,m in resized.items():
                x,y,z=m[12:15]
                target=[.21+x*math.cos(.28)+z*math.sin(.28),y,z*math.cos(.28)-x*math.sin(.28)]
                assert math.dist(restored[k][12:15],target)<.002,(k,restored[k],target)
                assert abs(restored[k][5]-m[5])<.001,k
            advance('head(0,0);point(.12,.8);trigger(1)')
            page.wait_for_function('window.actualMenu?.visible',polling=50)
            advance('trigger(0);point(.338,-.006)')
            advance('trigger(1)');advance('trigger(0)')
            expect(page.locator('#lock')).to_have_attribute('aria-pressed','false')
            advance('point(.12,.8);trigger(1)');advance('trigger(0)')
            advance('point(.338,-.099);trigger(1)');advance('trigger(0)')
            assert not page.evaluate('actualMenu.visible')
            for k,m in resized.items():
                assert math.dist(page.evaluate('k=>matrices[k]',k),m)<.002,k
            advance('point(.12,.8);trigger(1)');advance('trigger(0)')
            advance('point(.307,.282);trigger(1)');advance('trigger(0)')
            assert not page.evaluate('actualMenu.visible')
            for k,m in restored.items():
                assert math.dist(page.evaluate('k=>matrices[k]',k),m)<.002,k
            page.evaluate('testSession.end()')
            expect(page.locator('#eyes')).to_have_count(0)
            print('PASS 改变初始朝向、平移恢复与手柄长按解锁、整组回正',flush=True)
            # 同一页切换出镜模式后二次进入。只移动虚拟手柄，读取真实提交的卡片矩阵。
            page.locator('#reset').click()
            page.locator('#clean').click()
            page.evaluate('window.matrices={};head(0,0);point(0,0)')
            page.locator('#enter').click()
            page.wait_for_function('Object.keys(matrices).length===11',polling=40)
            for key in original:
                before=page.evaluate('matrices')
                m=before[key]
                x,y,z=m[12:15]
                advance(f'point({x},{y})')
                advance('trigger(1)')
                advance(f'point({x+.02},{y+.02},-.23)')
                mid=page.evaluate('matrices')[key]
                assert abs(mid[12]-x-.02)<.002 and abs(mid[14]-z+.03)<.002,key
                advance(f'point({x+.04},{y+.03},-.26)')
                advance('trigger(0)')
                placed=page.evaluate('matrices')[key]
                assert abs(placed[12]-x-.04)<.002 and abs(placed[14]-z+.06)<.002,key
                def corner(factor):
                    # 卡面局部坐标右下角，利用实际旋转与缩放换算射线起点。
                    return f'point({placed[12]+.27*placed[0]*factor},{placed[13]-.14*placed[5]*factor},{placed[14]+.27*placed[2]*factor+.36})'
                advance(corner(1))
                advance('trigger(1)')
                advance(corner(1.14))
                mid=page.evaluate('matrices')[key]
                assert abs(mid[5]/placed[5]-1.14)<.004,(key,mid)
                advance(corner(.92))
                advance('trigger(0)')
                advance('point(0,0)')
                after=page.evaluate('matrices')
                assert abs(after[key][5]/placed[5]-.92)<.004,key
                assert after[key][12:15]==placed[12:15]
                assert all(after[k]==v for k,v in before.items() if k!=key),key
                print('PASS',key,'移动、远近、连续放大缩小、松手、隔离',flush=True)
            page.evaluate('testSession.end()')
            expect(page.locator('#eyes')).to_have_count(0)
            page.locator('#clean').click()
            expect(page.locator('article button:visible')).to_have_count(22)
            check_hands(page,advance,feed)
            # 模拟上一版只存比例、无效位姿和重载。重新打开页面必须从浏览器存储读取。
            page.evaluate('''()=>{
              const key='linkhub.ar.cards.v1', p=JSON.parse(localStorage.getItem(key));
              if(Object.values(p.cards).some(c=>c.pose))throw Error('恢复默认后仍有旧位置');
              p.cards.att.pose=[999,0,-1,0,0,0,1];p.cards.att.scale=1.2;
              p.cards.model.pose=[.08,.31,-1.8,0,0,0,1];p.lock=true;
              localStorage.setItem(key,JSON.stringify(p));
            }''')
            page.reload();expect(page.locator('#lock')).to_have_attribute('aria-pressed','true')
            expect(page.locator('#layoutState')).to_contain_text('已保存')
            assert page.evaluate("JSON.parse(localStorage.getItem('linkhub.ar.cards.v1')).cards.att.pose") is None
            page.evaluate('''async()=>{
              const T=await import('/js/xr/vendor/graphics.js');window.matrices={};
              T.Mesh.prototype.onBeforeRender=function(){const c=this.userData.card;if(c)matrices[c.id]=this.matrixWorld.toArray()};
            }''')
            page.locator('#enter').click();page.wait_for_function('Object.keys(matrices).length===11',polling=40)
            fresh=page.evaluate('matrices');assert math.dist(fresh['model'][12:15],[.08,.31,-1.8])<.002
            assert abs(fresh['att'][5]-1.2)<.002 and abs(fresh['att'][12]-.84)<.002
            page.evaluate('testSession.end()');expect(page.locator('#eyes')).to_have_count(0)
            page.locator('#lock').click();page.locator('#reset').click()
            expect(page.locator('#layoutState')).to_contain_text('默认排布')
            page.add_init_script("Storage.prototype.setItem=()=>{throw new Error('storage unavailable')}")
            page.reload();expect(page.locator('#layoutState')).to_contain_text('仅本页有效')
            page.locator('#primary').click();expect(page.locator('article:visible')).to_have_count(5)
            print('PASS 刷新读取、坏位置隔离、恢复默认、无存储回退',flush=True)
        assert not errors, errors
        assert not any('/record/' in s or '/download/' in s for s in requests)
        print('PASS',width,height,'双眼 AR' if device else '预览',seq,'拍',flush=True)
    except Exception:
        print(errors, page.locator('#hint').text_content(),page.evaluate('window.xrTest'),flush=True)
        page.screenshot(path=OUT/'error.png')
        raise
    finally:
        page.close()


def check_hands(page,advance,feed):
    """@brief 测试原生手部关节输入、双手缩放、丢失追踪和沉浸菜单。"""
    page.locator('#reset').click()
    page.evaluate('''()=>{
        useHands();handPoint('left',-.25,.265);handPoint('right',.1,.265);window.matrices={};
        // IWER 无真实桌面。只替换运行时的命中结果，保留应用选卡、射线、确认、姿态和绘制。
        const request=navigator.xr.requestSession.bind(navigator.xr);
        window.surfaceTest={mode:'wall',cancels:0};
        navigator.xr.requestSession=async (...args)=>{
          const s=await request(...args),enabled=[...(s.enabledFeatures||[])];
          Object.defineProperty(s,'enabledFeatures',{value:[...enabled,'hit-test']});
          s.requestHitTestSource=async opts=>{
            if(!opts.space||surfaceTest.mode==='deny')throw Error('not supported');
            return {cancel(){surfaceTest.cancels++}};
          };
          XRFrame.prototype.getHitTestResults=()=>surfaceTest.mode==='none'?[]:[{getPose:()=>({transform:{
            position:{x:.2,y:-.46,z:-1.15},orientation:surfaceTest.mode==='wall'?{x:.7071,y:0,z:0,w:.7071}:{x:0,y:0,z:0,w:1}}})}];
          return s;
        };
    }''')
    page.locator('#enter').click()
    page.wait_for_function('Object.keys(matrices).length===11 && xrTest.hands.length===2',polling=40)
    assert page.evaluate("xrTest.requested.includes('hand-tracking')")
    print('XRHand',page.evaluate('xrTest.hands'),flush=True)
    def hand(side,x,y,z=-.28):
        feed(12)
        advance(f"handPoint('{side}',{x},{y},{z})")
    def pinch(side,value):
        advance(f"pinch('{side}',{value})")
    def click(x,y):
        hand('right',x,y);pinch('right',1);pinch('right',0)
    def item(i):
        click((128+i%4*230-480)/1000,(325-130-i//4*98)/1000)
    def undo():
        click(.15,.82);click(.307,.282)
        assert not page.evaluate('actualMenu.visible')
    def stored():
        return page.evaluate("JSON.parse(localStorage.getItem('linkhub.ar.cards.v1'))")
    # 各卡分别抓取并拉伸，再还原。所有位移均来自模拟设备关节，逐次排除其他卡片联动。
    for key in page.evaluate('Object.keys(matrices)'):
        before=page.evaluate('matrices')
        x,y,z=before[key][12:15]
        hand('right',x,y);hand('left',x-.16,y)
        pinch('right',1);hand('right',x+.02,y+.01,-.30)
        shifted=page.evaluate('matrices')[key]
        assert shifted[12]>x+.02 and shifted[14]<z-.02,key
        hand('right',x,y);pinch('left',1);hand('left',x-.22,y)
        assert page.evaluate('matrices')[key][5]>before[key][5]*1.12,key
        hand('left',x-.16,y);pinch('left',0);pinch('right',0)
        after=page.evaluate('matrices')
        assert all(before[k]==v for k,v in after.items() if k!=key),key
        assert abs(after[key][5]-before[key][5])<.005,key
        feed(12)
        print('PASS 双手关节',key,flush=True)
    hand('left',-.25,.265);hand('right',.1,.265)
    before=page.evaluate('matrices')
    advance("pinch('right',1);pinch('left',1)")
    hand('left',-.25,.40)
    assert abs(page.evaluate('matrices.model[1]'))>.25
    hand('left',-.42,.265)
    assert page.evaluate('matrices.model[5]')>1.4
    hand('left',-.25,.265);advance("pinch('right',0);pinch('left',0)")
    pinch('right',1);hand('right',.16,.28,-.32)
    moved=page.evaluate('matrices')
    assert moved['model'][12]>.09 and moved['model'][14]<-1.66,(moved['model'],page.evaluate('xrTest.hands'))
    pinch('left',1);hand('left',-.44,.265)
    big=page.evaluate('matrices.model[5]')
    hand('left',-.16,.265)
    small=page.evaluate('matrices.model[5]')
    assert big>1.4 and small<1.2,(big,small)
    at_join=page.evaluate('matrices.model')
    pinch('right',0)
    assert math.dist(at_join,page.evaluate('matrices.model'))<.001
    hand('left',-.12,.265)
    assert page.evaluate('matrices.model[12]')>at_join[12]+.04
    pinch('right',1);pinch('left',0)
    hand('right',.12,.28,-.32)
    assert abs(page.evaluate('matrices.model[12]')-at_join[12])<.002
    pinch('right',0)
    released=page.evaluate('matrices')
    assert all(before[k]==v for k,v in released.items() if k!='model')
    before_loss=stored()
    hand('right',0,-.195);pinch('right',1);hand('right',-.03,-.21)
    advance("track('right',false)");lost=page.evaluate('matrices.six')
    hand('right',.15,-.1);advance("track('right',true)");hand('right',.19,-.08)
    assert page.evaluate('matrices.six')==lost
    pinch('right',0);hand('left',-.68,.85);feed(12)
    click(.15,.82)
    assert page.evaluate('window.actualMenu?.visible')
    page.screenshot(path=OUT/'hands-menu.png')
    click(.307,.282)
    assert not page.evaluate('actualMenu.visible') and page.evaluate('matrices')==released
    assert stored()==before_loss
    click(.15,.82)
    # 没有下一步可撤销时保持菜单打开，已消费的快照不能再次生效。
    click(.307,.282);assert page.evaluate('actualMenu.visible')
    advance("document.documentElement.dataset.theme='light'")
    menu_bg="actualMenu.material.map.image.getContext('2d').getImageData(15,80,1,1).data[2]"
    light_bg=page.evaluate(menu_bg)
    advance("document.documentElement.dataset.theme='dark'")
    assert light_bg>page.evaluate(menu_bg)
    print('PASS 失跟后撤销拖动、保存状态与单步边界、深浅菜单切换',flush=True)
    item(19);assert not page.evaluate('actualMenu.visible')
    expect(page.locator('#lock')).to_have_attribute('aria-pressed','true')
    locked=page.evaluate('matrices')
    hand('right',.84,.19);pinch('right',1);hand('right',.91,.25);pinch('right',0)
    click(.15,.82)
    assert not page.evaluate('actualMenu.visible') and page.evaluate('matrices')==locked
    feed(36);expect(page.locator('#readout')).to_contain_text('36.0 m')
    page.screenshot(path=OUT/'hands-locked.png')
    pinch('right',1);page.wait_for_function('actualMenu.visible',polling=50);pinch('right',0)
    assert page.evaluate('actualMenu.material.map.image.height')==248
    click(-.352,-.006);expect(page.locator('#contrast')).to_have_attribute('aria-pressed','true')
    click(-.352,-.006);expect(page.locator('#contrast')).to_have_attribute('aria-pressed','false')
    assert page.locator('#choices input:checked').count()==11 and page.evaluate('matrices')==locked
    feed(38);expect(page.locator('#readout')).to_contain_text('38.0 m')
    page.screenshot(path=OUT/'hands-unlock.png')
    click(.338,-.006);click(.15,.82)
    expect(page.locator('#lock')).to_have_attribute('aria-pressed','false')
    print('PASS 左右手接力、锁定防误触、锁定时读数刷新、长按解锁',flush=True)
    for i in range(11):
        item(i);assert not page.locator('#choices input').nth(i).is_checked()
        item(i);assert page.locator('#choices input').nth(i).is_checked()
    item(11);assert page.locator('#choices input:checked').count()==11
    item(12);assert page.locator('#choices input:checked').count()==5
    item(13);expect(page.locator('#contrast')).to_have_attribute('aria-pressed','true')
    item(14);expect(page.locator('#clean')).to_have_attribute('aria-pressed','true')
    item(15);assert not page.evaluate('actualMenu.visible')
    before_reset=stored()
    click(.15,.82);item(16);item(16)
    assert page.locator('#choices input:checked').count()==11
    expect(page.locator('#clean')).to_have_attribute('aria-pressed','false')
    undo();assert stored()==before_reset
    assert page.locator('#choices input:checked').count()==5
    expect(page.locator('#contrast')).to_have_attribute('aria-pressed','true')
    expect(page.locator('#clean')).to_have_attribute('aria-pressed','true')
    click(.15,.82);item(16);item(16)
    base=page.evaluate('matrices')
    def surface(mode):
        advance(f"surfaceTest.mode='{mode}'")
        click(.15,.82);click(0,.28);item(0)
        assert not page.evaluate('actualMenu.visible')
    surface('wall');click(.15,.82)
    assert page.evaluate('placementHelp.visible && surfaceTest.cancels===0')
    click(.294,-.57)
    assert base==page.evaluate('matrices') and page.evaluate('surfaceTest.cancels')==1
    surface('table');advance('void 0')
    assert page.evaluate('outline.visible')
    advance("surfaceTest.mode='none'");click(.15,.82)
    assert page.evaluate('placementHelp.visible && !outline.visible && surfaceTest.cancels===1')
    assert page.evaluate('matrices')==base
    advance("surfaceTest.mode='table'");feed(40,alarm=True)
    expect(page.locator('#readout')).to_contain_text('40.0 m')
    expect(page.locator('#readout')).to_contain_text('测试告警')
    advance('void 0');assert page.evaluate('matrices')==base
    assert page.evaluate('''()=>{
      const c=outline.material.map.image.getContext('2d');
      return outline.visible && c.getImageData(320,176,1,1).data[3]===0 &&
        c.getImageData(320,7,1,1).data[3]>200 && placementHelp.position.y<-.5;
    }''')
    page.screenshot(path=OUT/'surface.png')
    click(.15,.82);placed=page.evaluate('matrices')
    assert math.dist(placed['model'],page.evaluate('previewPose'))<.001
    assert math.dist(placed['model'][12:15],[.2,-.46+.62*352/640*1.25/2+.025,-1.15])<.002,placed['model']
    assert all(placed[k]==v for k,v in base.items() if k!='model')
    assert page.evaluate('surfaceTest.cancels')==2
    undo();assert base==page.evaluate('matrices')
    assert stored()['cards']['model']['pose'] is None
    click(.15,.82);item(13);item(18)
    surface('table');advance('void 0');assert page.evaluate('outline.visible')
    click(.294,-.57);assert base==page.evaluate('matrices') and page.evaluate('surfaceTest.cancels')==3
    surface('deny');click(.15,.82);assert base==page.evaluate('matrices')
    print('PASS 空心预览、丢标后重获、强光与普通模式主动取消、撤销、墙面和拒权回退、双手旋转',flush=True)
    click(.15,.82);item(16);item(16)
    click(.15,.82);item(18);assert not page.evaluate('actualMenu.visible')
    click(.15,.82);item(17);hand('right',-.122,-.197)
    page.evaluate("pinch('right',1)")
    expect(page.locator('#eyes')).to_have_count(0)
    print('PASS 捏合移动、推拉、双手缩放、失跟、菜单、重排、退出',flush=True)


if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--device',type=Path)
    parser.add_argument('--web',type=Path,default=ROOT/'web')
    args=parser.parse_args()
    OUT.mkdir(exist_ok=True,parents=True)
    with sync_playwright() as pw:
        browser=pw.chromium.launch(args=['--enable-unsafe-swiftshader'])
        for size in [(1440,900),(390,844)]:
            check(browser,args.web,*size)
        if args.device:
            check(browser,args.web,2000,1000,args.device)
        browser.close()
