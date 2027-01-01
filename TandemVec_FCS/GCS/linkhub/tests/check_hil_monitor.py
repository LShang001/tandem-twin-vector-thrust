"""@file check_hil_monitor.py
@module LinkHub/硬件在环浏览器验收
@brief 通过测试专属子进程向真实监测和录放服务输送宿主双串口产生的 0x86 记录，禁止连接设备。
@details 先执行 tools/hil/check_unified_monitor.py --out。使用临时配置和系统分配的回环端口。
@frame NED @units ms、s、m、deg、µs @ref VER-014
"""
import csv
from pathlib import Path
import sys
import time
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT))


def feed(path):
    from tools.hil.pilot_bench import Recorder, emit, HEADER, DETAIL
    import hashlib
    import threading
    args = sys.argv
    arg = lambda key: args[args.index(key)+1]
    if '--boot' in args:
        mode = arg('--boot')
        if mode == 'read':
            mode = 'flight'
        emit(type='boot', status=dict(mode=mode, output=int(mode=='flight'), armed=0, rc=1, low=1,
                                      consumed=1, fifo=1, stream=0, failsafe=0, busy=0, reason=''))
        return
    assert '--monitor' in args and arg('--serial') == 'HOST_TEST_ONLY'
    mode = arg('--mode')
    stop = threading.Event()
    def read():
        while sys.stdin.buffer.read(1)==b'.':
            pass
        stop.set()
    threading.Thread(target=read,daemon=True).start()
    target = Path(arg('--output'))
    with (path/(mode+'.csv')).open() as f:
        reader=csv.reader(f)
        assert next(reader)==HEADER+DETAIL
        rows=[list(map(float,r)) for r in reader]
    emit(type='start',mode=mode)
    rec=Recorder(target,True,True)
    start=time.perf_counter()
    for row in rows:
        if stop.wait(max(0,start+row[0]/1000-time.perf_counter())):
            break
        rec.enqueue(row)
    rec.finish()
    emit(type='finish',locked=True,mode=mode,file=target.name,frames=rec.count,rows=rec.count,
         sha256=hashlib.sha256(target.read_bytes()).hexdigest())


def run(path):
    from server_fixture import LinkHubServerTest as Fixture
    from playwright.sync_api import sync_playwright, expect
    from pyulog import ULog
    from linkhub import core, pilot
    captures=path/'screens'
    captures.mkdir(exist_ok=True)
    errors=[]
    # Windows 下 Uvicorn 的 Proactor 在测试页并发关闭 keep-alive 连接时可抛出 10054。
    # 仅 HTTP 测试线程使用 Selector，Playwright 子进程仍走系统默认事件循环。
    import asyncio
    import contextlib
    import socket
    @contextlib.contextmanager
    def http_loop():
        if sys.platform != 'win32':
            yield
            return
        original = asyncio.get_event_loop_policy()
        try:
            asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())
            yield
        finally:
            asyncio.set_event_loop_policy(original)
    with http_loop():
        Fixture.setUpClass()
    from urllib.parse import urlsplit
    check_port = urlsplit(Fixture.base).port
    try:
        server=Fixture.service
        server.core=core.LinkCore('offline')
        server.core.set_modules(['monitor','alarm','analysis','record','agent'])
        server.OUTPUT_DIR=server._app_data_dir()/'logs'
        server.OUTPUT_DIR.mkdir(parents=True,exist_ok=True)
        # 只替换物理设备发现与子进程命令，不在产品中提供测试入口。
        server.pilot.remote=None
        server.pilot.devices=lambda _: [dict(port='COM1852',serial='HOST_TEST_ONLY',busy=False)]
        server.pilot.command=lambda _: [sys.executable,'-u',str(Path(__file__).resolve()),'--feed',str(path)]
        with patch.object(pilot,'PLANT',path/'auto.csv'), sync_playwright() as pw:
            browser=pw.chromium.launch(channel='msedge',args=['--enable-unsafe-swiftshader'])
            def page(route,w=1440,h=940,touch=False):
                p=browser.new_page(viewport={'width':w,'height':h},has_touch=touch)
                p.add_init_script("if (location.protocol==='http:') localStorage.setItem('linkhub.onboard','1')")
                # 验收不依赖在线地图服务。用本机图片响应，不让地图回源拖住 HTTP 退出。
                p.route('**/tiles/**', lambda route: route.fulfill(status=204,body=''))
                p.set_default_timeout(12000)
                p.on('pageerror',lambda e: errors.append(str(e)))
                p.goto(Fixture.base+route,wait_until='domcontentloaded')
                if touch:
                    assert p.evaluate("matchMedia('(pointer:coarse)').matches")
                return p
            def shot(p,name):
                p.wait_for_timeout(320)
                width=p.evaluate('document.documentElement.scrollWidth-innerWidth')
                p.screenshot(path=str(captures/(name+'.png')),timeout=15000)
                print(name,'overflow',width, flush=True)
                assert width<=1
            home=page('/#/overview')
            home.wait_for_selector('#bootModes',state='attached')
            with home.expect_popup() as launch:
                home.locator('#bootModes').evaluate('(button)=>button.click()')
            twin=launch.value
            twin.set_default_timeout(12000)
            twin.on('pageerror',lambda e: errors.append(str(e)))
            home.goto('about:blank')
            twin.wait_for_selector('#pilotRead:enabled')
            twin.click('#pilotRead')
            expect(twin.locator("#pilotBootState")).to_contain_text("正常飞行",timeout=18000)
            assert twin.is_disabled('#pilotStart')
            assert twin.input_value('#pilotModeSelect')=='flight' and twin.is_disabled('#pilotSwitch')
            assert set(twin.locator('#pilotModeSelect option').evaluate_all('opts=>opts.map(o=>o.value)'))=={'flight','pilot','auto'}
            twin.select_option('#pilotModeSelect','auto')
            twin.click('#pilotSwitch')
            assert twin.is_disabled('#pilotAccept')
            shot(twin,'boot')
            twin.check('#pilotIsolated');twin.click('#pilotAccept')
            twin.wait_for_selector('#pilotStart:enabled')
            twin.select_option('#pilotScenario','leg')
            main=page('/#/overview')
            main.wait_for_selector('#pLink')
            main.evaluate("""() => { window.hilwaves=[];window.wire=new WebSocket('ws://'+location.host+'/ws');
                wire.onmessage=e=>{const data=JSON.parse(e.data);if(data.type==='wave')hilwaves.push(data)};
                wire.onopen=()=>wire.send(JSON.stringify({type:'wave_sub',on:true,channels:['roll_deg','hil_truth_roll_deg']})) }""")
            twin.click('#pilotStart');assert twin.is_disabled('#pilotAccept')
            twin.check('#pilotIsolated');twin.click('#pilotAccept')
            try:
                twin.wait_for_selector('#pilotReadout:visible')
                main.wait_for_selector('#hilStrip:not([hidden])')
                expect(main.locator("#pLinkTxt")).to_have_text("自动 HIL",timeout=8000)
                main.evaluate("location.hash='#/record'")
                main.fill('.rec-studio [data-k=fn]','bench')
                assert main.is_disabled('.rec-studio [data-act=board]')
                main.click('.rec-studio [data-act=rec]')
                main.wait_for_selector('.rec-studio [data-act=stop]:visible')
                main.evaluate("location.hash='#/telemetry'")
                expect(main.locator("#hilFlow")).to_contain_text("虚拟解锁",timeout=18000)
                expect(main.locator('.rc-row[data-k=rc3] small').first).to_contain_text('油门')
                expect(main.locator('.rc-row[data-k=rc3] b').first).to_have_text('1880',timeout=4000)
                main.wait_for_timeout(3800)
                expect(main.locator('.flight-trend [data-group]').first).to_have_value('8')
                for field in ('hil_truth_h_m','alt_bar_m','alt_fu_m'):
                    expect(main.locator(f'.flight-trend [data-field="{field}"] b').first).not_to_have_text('—')
                shot(main,'wave')
                main.evaluate("location.hash='#/overview'")
                shot(main,'instruments')
                shot(twin,'auto')
                assert main.evaluate('hilwaves.some(d=>d.f.some(g=>g.k.includes("roll_deg")&&g.k.includes("hil_truth_roll_deg")))')
                print('WAVE',main.evaluate('hilwaves.length'),flush=True)
                main.evaluate("location.hash='#/record'")
                main.click('.rec-studio [data-act=stop]')
                main.wait_for_selector('.rec-studio [data-act=rec]:visible')
                shot(main,'record')
                twin.click('#pilotStop')
                twin.wait_for_selector('#pilotReplay:visible')
                main.wait_for_selector('#hilStrip',state='hidden')
                main.click('[data-play="bench.ulg"]')
                expect(main.locator("#hilSource")).to_contain_text("回放",timeout=18000)
                shot(main,'replay')
                raw=ULog(str(server.OUTPUT_DIR/'bench.ulg'))
                assert not raw.file_corruption and raw.msg_info_dict['linkhub_dropped']==0
                data=raw.get_dataset('linkhub_hil').data
                assert len(data['timestamp'])>=400 and all(b-a==5000 for a,b in zip(data['timestamp'],data['timestamp'][1:]))
                assert any(abs(a-b)>.001 for a,b in zip(data['roll_deg'],data['hil_truth_roll_deg']))
                print('BOARD_TIMELINE',len(data['timestamp']),raw.msg_info_dict,flush=True)
                assert server.pilot.result['locked'] and not server.pilot.result.get('error')
                twin.click('#pilotReplay')
                expect(twin.locator("#origin")).to_contain_text("仿真真值",timeout=18000)
                shot(twin,'three-replay')
                for w,h,tag in [(390,844,'phone'),(1024,768,'tablet')]:
                    p=page('/twin.html?source=pilot',w,h,True)
                    p.wait_for_selector('#pilotRead:enabled');shot(p,tag);p.close()
                    p=page('/#/overview',w,h,True)
                    p.wait_for_selector('#hilStrip:not([hidden])');shot(p,tag+'-monitor');p.goto('about:blank');p.close()
                main.evaluate("wire.close()")
                main.evaluate("location.hash='#/record'")
                main.wait_for_selector('.rec-studio [data-k=player]:visible')
                response=main.request.post(Fixture.base+'/api/record/replay_stop',data={})
                assert response.ok
                # 连续第二场使用独立的真遥控宿主记录。无页面刷新也必须换代并清空旧自动输入。
                old_gen=server.core.wave_cursor()[0]
                twin.click('nav [data-source=pilot]')
                twin.wait_for_selector('#pilotRead:enabled'); twin.click('#pilotRead')
                expect(twin.locator('#pilotBootState')).to_contain_text('正常飞行')
                twin.select_option('#pilotModeSelect','pilot');twin.click('#pilotSwitch')
                twin.check('#pilotIsolated');twin.click('#pilotAccept')
                twin.wait_for_selector('#pilotStart:enabled');twin.click('#pilotStart')
                twin.check('#pilotIsolated');twin.click('#pilotAccept')
                expect(main.locator('#pLinkTxt')).to_have_text('真遥控 HIL', timeout=8000)
                expect(twin.locator('#pilotSource')).to_contain_text('Serial1')
                assert server.pilot.monitor.wave_cursor()[0]!=old_gen
                main.evaluate("location.hash='#/telemetry'")
                expect(main.locator('.rc-row[data-k=rc3] b').first).to_have_text('987',timeout=4000)
                shot(main,'pilot-wave')
                twin.click('#pilotStop')
                twin.wait_for_selector('#pilotReplay:visible')
                main.wait_for_selector('#hilStrip',state='hidden')
                assert server.core._bench_owner is None and not server.core.running
                twin.wait_for_selector('#pilotRead:enabled');twin.click('#pilotRead')
                expect(twin.locator('#pilotBootState')).to_contain_text('正常飞行')
                twin.select_option('#pilotModeSelect','auto');twin.click('#pilotSwitch')
                twin.check('#pilotIsolated');twin.click('#pilotAccept')
                twin.wait_for_selector('#pilotStart:enabled')
                twin.select_option('#pilotModeSelect','flight');twin.click('#pilotSwitch')
                assert twin.is_disabled('#pilotAccept')
                twin.check('#pilotIsolated');twin.click('#pilotAccept')
                expect(twin.locator('#pilotBootState')).to_contain_text('正常飞行')
                assert twin.is_disabled('#pilotStart') and twin.is_disabled('#pilotSwitch')
                print('PASS auto -> replay -> pilot -> offline',flush=True)
                main.goto('about:blank');twin.goto('about:blank')
                main.wait_for_timeout(300)
                assert not errors, errors
            except Exception:
                print('errors',errors,'session',server.pilot.status(),flush=True)
                for p,name in [(twin,'error-twin'),(main,'error-main')]:
                    if not p.is_closed():shot(p,name)
                raise
            finally:
                browser.close()
    finally:
        server.pilot.close()
        server.core.stop()
        Fixture.doClassCleanups()
        assert not Fixture.tearDown_exceptions, Fixture.tearDown_exceptions
        with socket.socket() as probe:
            probe.settimeout(1.)
            assert probe.connect_ex(('127.0.0.1',check_port))!=0, '测试端口没有释放'
        print('PASS released',check_port,flush=True)


if __name__=='__main__':
    if sys.argv[1]=='--feed':
        feed(Path(sys.argv[2]))
    else:
        run(Path(sys.argv[1]).resolve())
