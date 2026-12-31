"""@file check_deck.py @module LinkHub/界面
@brief 双主题五档视口，指标栏同步回看及空态恢复。网络和设备全部使用本地合成数据。
@frame CSS 视口 @units 像素、秒
"""
import json
import math
import sys
from pathlib import Path
from urllib.parse import urlsplit
from playwright.sync_api import sync_playwright, expect

ROOT = Path(__file__).resolve().parents[1]
WEB = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / 'web'
OUT = ROOT.parents[2] / 'tmp/screens/linkhub/deck'
OUT.mkdir(exist_ok=True, parents=True)
MODS = ['monitor', 'relay', 'record', 'analysis', 'alarm']


def check(browser, w, h, theme, chart_h, tile_h):
    page = browser.new_page(viewport={'width': w, 'height': h}, has_touch=w < 900)
    page.set_default_timeout(5000)
    page.add_init_script("localStorage.setItem('linkhub.onboard','1')")
    errors, sockets = [], []
    page.on('pageerror', lambda exc: errors.append(str(exc)))
    page.on('console', lambda msg: errors.append(msg.text) if msg.type == 'error' else None)

    def route(r):
        u = urlsplit(r.request.url)
        if u.hostname != 'localhost':
            return r.fulfill(status=204)
        if u.path == '/api/analysis/series':
            keys = 'gyro_x_dps gyro_y_dps gyro_z_dps acc_x_ms2 acc_y_ms2 acc_z_ms2'.split()
            return r.fulfill(json={'ok': True, 'series': {key: [[1800000000 + j*.01, math.sin(j*.035*(i+1))] for j in range(-540, 421)] for i,key in enumerate(keys)}})
        f = WEB / (u.path[1:] or 'index.html')
        if f.is_file():
            return r.fulfill(path=f)
        assert u.path.startswith('/api/'), u.path
        return r.fulfill(json={'ok':True,'enabled':MODS,'serial':[],'series':{}})

    def tick(i, rc=None, age=5, source='sim', replay=False, altitude=None):
        ages = {str(k):age for k in (1,3,5,7,8,13,48,64)}
        t=i*.1
        data={'1':{'gyro_x_dps':.18,'gyro_y_dps':.1,'gyro_z_dps':-.04,'acc_x_ms2':.4,'acc_y_ms2':.12,'acc_z_ms2':-9.8},
              '3':{'roll_deg':1.3*math.sin(t*3),'pitch_deg':math.cos(4*t),'heading_deg':1.6*math.sin(2*t)},
              '5':{'alt_fu_m':10+t+.45*math.sin(t*4)},
              '7':{'vel_n_ms':3+math.cos(t*2),'vel_e_ms':4,'vel_up_ms':.3*math.cos(3*t)},
              '8':{'rel_n_m':3*math.cos(t),'rel_e_m':3*math.sin(t),'rel_h_m':t},
              '13':{'bat_voltage_v':15.85-.02*t+.01*math.sin(t*8),'bat_current_a':3.2},'48':{'gps_sats':24}}
        if altitude is not None:
            data['5']=altitude
            data['6']={'unlocked':False,'flight_mode':0}
            ages['6']=5
        if rc is not None:
            data['64']=rc
        if replay:
            data['replay']={'alt_fu_m':72.4}
        sockets[-1].send(json.dumps({'type':'tick','ts':1800000000+t,'ages':ages,'telemetry':data,
            'status':{'running':True,'last_rx_age_ms':8,'fps':100,'protocol':source,'modules':MODS,'version':'demo','replay':{'on':replay}},'alarms':{'active':[]}}))
        page.wait_for_timeout(22)

    page.route('**/*',route)
    page.route_web_socket('**/ws',lambda ws:sockets.append(ws))
    page.goto(f'http://localhost:17519/?theme={theme}#/telemetry')
    page.wait_for_selector('.widget[data-id=trend] canvas')
    page.wait_for_function("!document.querySelector('[data-act=arrange]').disabled")
    if w==1440 and theme=='dark':
        page.evaluate("location.hash='#/overview'")
        pos=page.locator('[data-id=position] [data-k=alt]')
        expect(pos).to_be_attached()
        for i,(bits,h,expected) in enumerate(((0,110.13,'—'),(1,110.13,'2.50'),(3,0,'0.00'),(3,.76,'0.76'))):
            tick(i,altitude=dict(alt_sta=bits,alt_fu_m=h,alt_bar_m=2.5))
            expect(pos).to_contain_text(expected)
        expect(page.locator('[data-id=flightstate] [data-k="3"] b')).to_have_text('上锁·核对高度')
        # 只挂载到模拟 API，设备 A 的迟到会话回复不得在 B 上启动心跳。
        result = page.evaluate("""async () => {
          const {default:widget}=await import('/js/widgets/gcs.js');
          const root=document.createElement('div'); document.body.append(root);
          const status={port:'A',protocol:'anocom',reconnects:0};
          const calls=[]; let reply;
          const dispose=widget.mount(root,{state:{status,tele:{6:{unlocked:false}}},
            api:async (url,req)=>{
              if(!req)return {protocol:'anocom',connected:true};
              calls.push(req.body.cmd);return new Promise(resolve=>{reply=resolve;});
            }});
          try {
            const start=root.querySelector('[data-g=sess_on]').onclick();
            status.port='B';
            reply({command_ok:true,session_active:true,height_m:110.13});
            await start;
            await new Promise(resolve=>setTimeout(resolve,200));
            return [calls,root.querySelector('[data-g=msg]').textContent];
          } finally {dispose();root.remove();}
        }""")
        assert result[0]==['session_start'] and '连接已变化' in result[1], result
        page.evaluate("location.hash='#/telemetry'")
        page.wait_for_selector('.widget[data-id=trend] canvas')
    tick(0)
    value=page.locator('[data-key=height] strong')
    expect(value).to_have_text('10.00')
    for i,(bits,expected) in enumerate(((0,'—'),(1,'2.50'),(3,'0.00')),1):
        tick(i,altitude=dict(alt_sta=bits,alt_fu_m=0,alt_bar_m=2.5))
        expect(value).to_have_text(expected)
    for i in range(4,43):
        tick(i)
    expect(value).not_to_have_text('10.00')
    stats=page.evaluate('''() => {
      const root=document.documentElement, c=document.querySelector('[data-id=trend] canvas'), strip=document.querySelector('#watchStrip');
      return [root.clientWidth,root.scrollWidth,root.dataset.theme,getComputedStyle(root).getPropertyValue('--chart-h'),
        getComputedStyle(strip).getPropertyValue('--pin-h'),c.clientWidth,c.clientHeight,c.width,c.height,devicePixelRatio,
        document.querySelector('#topBar').scrollWidth<=document.querySelector('#topBar').clientWidth,
        [...strip.children].every(b=>b.scrollWidth<=b.clientWidth+1),!document.querySelector('.widget .alert.bad')];
    }''')
    page.screenshot(path=OUT/f'{theme}-{w}.png')
    print(stats, errors,flush=True)
    assert stats[:5]==[w,w,theme,f'{chart_h}px',f'{tile_h}px'] and all(stats[10:]), stats
    assert min(stats[5:9])>20 and abs(stats[7]/stats[5]-stats[9])<.12
    page.locator('[data-key=height]').click()
    dlg=page.locator('.deck-dialog')
    dlg.locator('input[type=range]').press('Home')
    expect(dlg.locator('strong').first).to_have_text('10.00 m')
    tick(43)
    expect(dlg.locator('strong').first).to_have_text('10.00 m')
    dlg.locator('svg').last.click()
    assert 0 < int(dlg.locator('input').input_value()) < int(dlg.locator('input').get_attribute('max'))
    if w==1440:
        page.screenshot(path=OUT/f'review-{theme}.png')
    page.keyboard.press('Escape')
    page.locator('#pinSetup').click()
    dlg.locator('.deck-options button').nth(4).click()
    dlg.locator('[data-save]').click()
    expect(page.locator('.watch-tile')).to_have_count(5)
    tick(44,{'rc1':999})
    if w==1440:
        expect(page.locator('.rc-row.lost')).to_have_count(1)
        expect(page.locator('.rc-row.rc-missing')).to_have_count(9)
    tick(45,{'rc1':1240},2400)
    expect(page.locator('[data-key=height] small')).to_have_text('过期')
    tick(46,{'rc1':1240},source='anocom')
    expect(page.locator('.rc-row.lost')).to_have_count(0)
    page.locator('[data-key=height]').click()
    expect(dlg.locator('input')).to_have_attribute('max','0')
    page.keyboard.press('Escape')
    tick(47,replay=True)
    expect(value).to_have_text('72.40')
    expect(page.locator('[data-key=speed] small')).to_have_text('缺测')
    page.locator('#pinSetup').click()
    dlg.locator('input').uncheck();dlg.locator('[data-save]').click()
    expect(page.locator('#watchStrip')).to_be_hidden()
    page.reload();page.wait_for_selector('.widget[data-id=trend] canvas')
    expect(page.locator('#watchStrip')).to_be_hidden()
    expect(page.locator('.watch-tile')).to_have_count(5)
    assert not errors,errors
    page.close()


if __name__=='__main__':
    with sync_playwright() as pw:
        browser=pw.chromium.launch(args=['--enable-unsafe-swiftshader'])
        for w,h,chart,tile in [(1440,900,112,62),(390,844,96,53),(844,390,86,39),(1024,768,110,62),(1920,1080,150,62)]:
            for theme in ('dark','light'):
                check(browser,w,h,theme,chart,tile)
        browser.close()
