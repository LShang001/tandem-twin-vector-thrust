"""@file check_compare.py @module LinkHub/工作台
@brief 隔离测试面板并排、单屏专注、布局恢复和局域网 AR 下载入口。
@details 拦截所有 HTTP 与 WebSocket，记录写入，测试仅使用合成数据。
@frame 浏览器视口 @units CSS px
"""
import sys, json, math
from pathlib import Path
from urllib.parse import urlsplit
from playwright.sync_api import sync_playwright, expect

ROOT=Path(__file__).resolve().parents[1]
WEB=Path(sys.argv[1]) if len(sys.argv)>1 else ROOT/'web'
OUT=ROOT.parents[2]/'tmp/screens/linkhub/compare'
OUT.mkdir(exist_ok=True,parents=True)

def test(browser,width,height):
    page=browser.new_page(viewport={'width':width,'height':height},has_touch=width<900)
    page.set_default_timeout(5500)
    page.add_init_script("localStorage.setItem('linkhub.onboard','1')")
    errors=[];writes=[];clients=[];sample=0
    page.on('pageerror',lambda e:errors.append(str(e)))
    def route(r):
        u=urlsplit(r.request.url)
        if u.hostname not in ('localhost','192.168.0.208'):return r.abort()
        if r.request.method not in ('GET','HEAD'):writes.append(u.path)
        if u.path=='/api/analysis/series':
            channels=['gyro_x_dps','gyro_y_dps','gyro_z_dps','acc_x_ms2','acc_y_ms2','acc_z_ms2']
            return r.fulfill(json={'ok':True,'series':{k:[[1800000000+sample*.06-j*.01,math.sin((sample*6-j)*.045*(i+1))*.35+math.cos(j*.022)*.1] for j in range(420,-1,-1)] for i,k in enumerate(channels)}})
        f=WEB/('index.html' if u.path=='/' else u.path[1:])
        if f.is_file():return r.fulfill(path=f)
        if u.path in ('/ar12.apk','/ar13.apk'):return r.fulfill(status=404)
        return r.fulfill(json={'ok':True,'enabled':['monitor','record','alarm','relay','analysis'],'ports':[],'series':{}})
    page.route('**/*',route);page.route_web_socket('**/ws',lambda w:clients.append(w))
    page.goto('http://localhost:17519/#/telemetry')
    page.wait_for_selector('.widget[data-id=trend] canvas')
    # 手机默认只有实时曲线，在原面板菜单显式加入 IMU 后再比较。
    if width<900:
        page.locator('#btnMenu').click()
        page.locator('#workbenchTools [data-act=menu]').click()
        page.locator('.wb-menu input[data-w=imu]').check()
        page.locator('.wb-menu [data-act=close]').click()
        if page.locator('#side').evaluate("e=>e.classList.contains('open')"):
            page.locator('#sideClose').click()
        page.wait_for_timeout(650)
    page.wait_for_selector('.widget[data-id=imu] canvas')
    page.wait_for_function("!document.querySelector('[data-act=arrange]').disabled")
    def pump(start):
        nonlocal sample
        for i in range(start,start+22):
            sample=i
            clients[-1].send(json.dumps({'type':'tick','ts':1800000000+i*.06,'status':{'running':True,'last_rx_age_ms':8,'fps':100,'modules':['monitor','record','alarm','relay','analysis'],'protocol':'anocom','record':{'on':False},'replay':{'on':False}},'ages':{str(k):5 for k in [1,3,5,7,8,13,48]},'telemetry':{'1':{'gyro_x_dps':math.sin(i*.33),'gyro_y_dps':.24,'gyro_z_dps':-.15,'acc_x_ms2':.12,'acc_y_ms2':.25,'acc_z_ms2':-9.8},'3':{'roll_deg':6*math.sin(i*.2),'pitch_deg':3*math.cos(i*.31),'heading_deg':45+i*.13},'5':{'alt_fu_m':12},'7':{'vel_n_ms':3,'vel_e_ms':4,'vel_up_ms':2.5},'8':{'rel_n_m':4*math.cos(i*.12),'rel_e_m':4*math.sin(i*.12),'rel_h_m':i*.16},'13':{'bat_voltage_v':15.76,'bat_current_a':3.4}},'alarms':{'active':[]}}));page.wait_for_timeout(32)
    pump(0)
    page.screenshot(path=OUT/f'desk-{width}.png')
    if width<900:
        page.locator('#btnMenu').click()
    host=page.locator('#content');cards=host.locator(':scope > .widget');original=page.locator('[data-id=trend] canvas').first.element_handle()
    snapshot="els=>els.map(e=>[e.dataset.id,e.style.gridColumn,e.style.gridRow])"
    layout=cards.evaluate_all(snapshot);writes.clear()
    page.locator('#compareOpen').click();opt=page.locator('#compareOptions')
    for k in ['imu','trend']:opt.locator(f'[data-panel={k}]').click()
    expect(page.locator('#compareGo')).to_be_enabled()
    page.screenshot(path=OUT/f'pick-{width}.png')
    page.locator('#compareGo').click();expect(host.locator('.widget:visible')).to_have_count(2)
    pump(22)
    a=host.locator('[data-slot="1"]').bounding_box();b=host.locator('[data-slot="2"]').bounding_box()
    assert a['width']>250 and a['height']>260 and (a['x']+a['width']<=b['x']+1 if width>850 else a['y']+a['height']<=b['y']+1),(a,b)
    page.screenshot(path=OUT/f'compare-{width}.png');page.locator('#compareFlip').click()
    expect(host.locator('[data-slot="1"]')).to_have_attribute('data-id','trend')
    page.locator('#compareEdit').click();page.keyboard.press('Escape');expect(page.locator('#compareBar')).to_be_visible()
    page.locator('#compareEnd').click();expect(host.locator('.widget:visible')).to_have_count(len(layout));page.wait_for_timeout(220)
    assert original.evaluate('e=>e.isConnected') and cards.evaluate_all(snapshot)==layout
    if width>900:
        page.locator('[data-id=trend] .hd h3').dblclick();expect(host.locator('.widget:visible')).to_have_count(1)
        page.keyboard.press('Escape');expect(page.locator('#compareBar')).to_be_hidden()
        page.keyboard.press('Alt+c');expect(page.locator('#comparePicker')).to_be_visible();page.keyboard.press('Escape')
        page.keyboard.press('Control+k');page.locator('#palInput').fill('专注 IMU');page.keyboard.press('Enter')
        expect(host.locator('[data-slot="1"]')).to_have_attribute('data-id','imu')
        page.keyboard.press('Control+k');page.keyboard.press('Escape');expect(page.locator('#compareBar')).to_be_visible()
        page.keyboard.press('Escape');expect(page.locator('#compareBar')).to_be_hidden()
        page.locator('#themeSeg [data-mode=light]').click();pump(44);page.screenshot(path=OUT/'desk-light.png')
    assert not errors and not writes,(errors,writes)
    page.goto('http://192.168.0.208:8093/ar.html');expect(page.locator('#action')).to_contain_text('192.168.0.208:8093');expect(page.locator('#enter')).to_be_disabled()
    if (WEB/'ar13.apk').exists() or (WEB/'ar12.apk').exists():expect(page.locator('#getApp')).to_be_visible()
    else:expect(page.locator('#getApp')).to_be_hidden()
    page.close();print('PASS',width,height,'对照、交换、恢复、无写入、AR 入口')

with sync_playwright() as pw:
    browser=pw.chromium.launch(args=['--enable-unsafe-swiftshader'])
    for size in [(1440,900),(390,844)]:test(browser,*size)
    browser.close()
