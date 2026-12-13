"""@file check_flight_trend.py @module LinkHub/飞行趋势
@brief 使用合成遥测检查分组、回绕、回看及跨设备布局。
@frame 浏览器视口 @units CSS px、秒、度
"""
from pathlib import Path
import sys
import json
from playwright.sync_api import sync_playwright,expect
from check_multiscreen import ORIGIN,LINKHUB,OUT,serve,tick,history

WEB=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else LINKHUB/'web'
TARGET=OUT.parent/'flight'
TARGET.mkdir(exist_ok=True,parents=True)


def run(browser,width,height,dpr,theme):
    page=browser.new_page(viewport={'width':width,'height':height},has_touch=width<1300,device_scale_factor=dpr)
    page.set_default_timeout(3500)
    errors=[];clients=[];series=history()
    # 合成的原始历史与快照使用同一条回绕轨迹，避免向同一时刻注入两个不同的航向。
    for point in series['heading_deg'][-50:]:point[1]=359
    page.on('pageerror',lambda e:errors.append(str(e)))
    page.on('console',lambda m:errors.append(m.text) if m.type=='error' else None)
    page.route('**/*',lambda r:serve(r,WEB,series));page.route_web_socket('**/*',lambda w:clients.append(w))
    page.add_init_script("localStorage.setItem('linkhub.onboard','1')")
    page.goto(f'{ORIGIN}/?theme={theme}#/telemetry')
    cv=page.locator('.flight-stage canvas');original=cv.element_handle();group=page.locator('[data-group]');hold=page.locator('[data-hold]')
    heading=page.locator('[data-field=heading_deg] b')
    def push(i,yaw=None,replay=False):
        m=json.loads(tick(i))
        if yaw is not None:m['telemetry']['3']['heading_deg']=yaw
        if replay:
            m['status']['replay']={'on':True,'id':27}
            m['telemetry']['replay']={'t_ms':10000,'heading_deg':91.5}
        clients[-1].send(json.dumps(m));page.wait_for_timeout(32)
    push(0,359);expect(heading).to_have_text('359.00');expect(cv).to_have_attribute('data-lanes','2')
    push(1,1);expect(heading).to_have_text('1.00');hold.click()
    # 通过键盘定位最近一帧和上一帧。游标命中真实采样点，不补全转角。
    cv.focus()
    for _ in range(8):
        if heading.text_content()=='359.00':break
        cv.press('ArrowLeft');page.wait_for_timeout(26)
    expect(heading).to_have_text('359.00');page.locator('[data-anchor]').click()
    for _ in range(8):
        cv.press('ArrowRight');page.wait_for_timeout(27)
        if heading.text_content()=='Δ+2.00':break
    expect(heading).to_have_text('Δ+2.00');push(2,128);expect(heading).to_have_text('Δ+2.00')
    hold.click();expect(heading).to_have_text('128.00');push(3,replay=True);expect(heading).to_have_text('91.50')
    expect(page.locator('[data-field=roll_deg] b')).to_have_text('—');push(4,8);expect(heading).to_have_text('8.00')
    for i,count in [(1,2),(2,1),(3,1),(4,1),(5,1),(6,2),(0,1)]:
        group.select_option(str(i));push(i+6);expect(cv).to_have_attribute('data-lanes',str(count))
        assert page.locator('.flight-bar').evaluate('e=>e.scrollWidth<=e.clientWidth+1')
    page.locator('[data-split]').click();expect(cv).to_have_attribute('data-lanes','3');page.locator('[data-split]').click()
    group.select_option('1')
    for i in range(20,121):
        clients[-1].send(tick(i))
        if i%4==0:page.wait_for_timeout(22)
    page.wait_for_timeout(85);cv.click(position={'x':int(cv.bounding_box()['width']*.36),'y':55})
    page.locator('[data-anchor]').click();cv.click(position={'x':int(cv.bounding_box()['width']*.76),'y':55});page.wait_for_timeout(65)
    assert 'Δ' in page.locator('.flight-labels').inner_text()
    page.screenshot(path=TARGET/f'{theme}-{width}.png',scale='css')
    hold.click();page.locator('[data-tools]').click();expect(page.locator('.scope-root')).to_be_visible()
    page.locator('.back-flight').click();expect(group).to_have_value('1');push(122)
    if width==412:
        page.locator('[data-quick=arrange]').tap();page.wait_for_timeout(100)
        current=cv.element_handle()
        for w,h,screen in [(916,392,'hand-wide'),(1152,720,'pad-wide'),(720,1152,'pad-tall'),(412,852,'hand-tall')]:
            page.set_viewport_size({'width':w,'height':h});expect(page.locator('html')).to_have_attribute('data-screen',screen)
            page.wait_for_timeout(160);assert current.evaluate('e=>e.isConnected')
            assert page.evaluate('document.documentElement.scrollWidth<=innerWidth')
        assert len(clients)==1
    assert not errors,errors
    print(width,height,theme,'PASS');page.close()


with sync_playwright() as p:
    browser=p.chromium.launch(args=['--enable-unsafe-swiftshader'])
    for w,h,dpr in [(1920,1080,1),(412,852,3.5),(916,392,3.5),(1152,720,2),(720,1152,2)]:
        for theme in ('dark','light'):run(browser,w,h,dpr,theme)
    browser.close()
