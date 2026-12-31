"""@file check_multiscreen.py @module LinkHub/布局验收
@brief 在独立 Chromium 上下文中用同一批合成数据测量总览和遥测页。
@details --web 指向包含 index.html 的目录，缺省取源码。--label 区分版本。
         所有 HTTP、WebSocket 请求在浏览器内应答，不启动服务或访问设备。
         输出 metrics.json 和首屏 PNG。按 screen/theme/view/layout 对照两次运行。
         visible 只计完整面板，partial 单列。emptyPct 以首末面板之间的网格为分母，
         firstEmptyPct 以可滚动工作区首屏为分母。两者均含卡片间距，不含卡片内部余量。
         plotH 为默认叠加曲线的净高，plotVisibleH 只取与首屏相交的部分。
         运行失败退出非零。横溢、内部滚动和留白作为比较数据，不设版本相关阈值。
@frame 浏览器视口左上角 @units CSS px、百分比，截图保留设备像素比。
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
from urllib.parse import parse_qs, unquote, urlsplit

from playwright.sync_api import expect, sync_playwright


LINKHUB = Path(__file__).resolve().parents[1]
OUT = LINKHUB.parents[2] / 'tmp/screens/linkhub/multiscreen'
MODULES = ['monitor', 'relay', 'record', 'analysis', 'alarm']
ORIGIN = 'http://localhost:17519'
# 顺序为宽、高、触摸和 DPR。触屏尺寸是浏览器可用区域，不代表真机面板分辨率。
VIEWS = {
    'fhd': (1920, 1080, False, 1), 'vivo-p': (412, 852, True, 1),
    'vivo-l': (916, 392, True, 1), 'pad-l': (1152, 720, True, 1),
    'pad-p': (720, 1152, True, 1), 'uhd': (3840, 2160, False, 1),
    'qhd': (2560, 1440, False, 1), 'uhd150': (2560, 1440, False, 1.5),
    'laptop': (1536, 864, False, 1), 'pad-small-l': (960, 600, True, 1),
    'pad-small-p': (600, 960, True, 1),
}
QUICK = {'fhd', 'vivo-p', 'vivo-l', 'pad-l', 'pad-p'}
EPOCH = 1800000000


def sample(t):
    """快照与曲线历史复用同一时序。所有读数均为占位样本。"""
    s, c = math.sin, math.cos
    return {
        '1': {'gyro_x_dps': 4*s(5*t), 'gyro_y_dps': 2*c(6*t), 'gyro_z_dps': s(7*t),
              'acc_x_ms2': .4*c(3*t), 'acc_y_ms2': .2*s(8*t), 'acc_z_ms2': -9.8+.12*c(9*t)},
        '3': {'roll_deg': 4*s(2*t), 'pitch_deg': 2*c(3*t), 'heading_deg': 7*s(t)},
        '5': {'alt_fu_m': 12+.5*s(t), 'alt_bar_m': 12+.6*s(t)},
        '7': {'vel_n_ms': 2+c(2*t), 'vel_e_ms': 4, 'vel_up_ms': .3*c(3*t)},
        '8': {'rel_n_m': 3*c(t), 'rel_e_m': 3*s(t), 'rel_h_m': 12+.5*s(t)},
        '13': {'bat_voltage_v': 15.85+.01*s(t*8), 'bat_current_a': 3.2},
        '48': {'gps_sats': 24, 'gps_fix': 3, 'gps_lat': 30.1234567+.0001*c(t),
               'gps_lon': 120.7654321+.0001*s(t), 'gps_alt_m': 42.3},
        '64': {f'rc{i}': 1500+round(150*s(t+i)) for i in range(1, 11)},
    }


def history():
    series = {}
    for i in range(-1200, 1):
        for group in sample(i/100).values():
            for key, value in group.items():
                series.setdefault(key, []).append([EPOCH+i/100, round(value, 7)])
    return series


def tick(i):
    data = sample(i/10)
    return json.dumps({'type': 'tick', 'ts': EPOCH+i/10, 'telemetry': data,
                       'ages': {k: 8 for k in data}, 'alarms': {'active': []},
                       'functions': {k: {'count': 1000+20*j+i} for j, k in enumerate(data)},
                       'status': {'running': True, 'last_rx_age_ms': 8, 'fps': 100,
                                  'protocol': 'sim', 'modules': MODULES, 'version': 'demo'}})


def serve(route, web, series):
    url = urlsplit(route.request.url)
    if url.netloc != urlsplit(ORIGIN).netloc:
        return route.fulfill(status=204)  # 离线地图
    if url.path == '/api/analysis/series':
        query = parse_qs(url.query)
        keys = query.get('channels', [''])[0].split(',')
        count = int(query.get('n', ['1201'])[0])
        return route.fulfill(json={'ok': True, 'series': {k: series.get(k, [])[-count:] for k in keys}})
    if url.path.startswith('/api/'):
        return route.fulfill(json={'ok': True, 'enabled': MODULES, 'serial': []})
    path = (web / (unquote(url.path).lstrip('/') or 'index.html')).resolve()
    if path.is_relative_to(web) and path.is_file():
        return route.fulfill(path=path)
    return route.fulfill(status=404)


# scope.js 在数据有效时逐通道用 rect + clip 限制曲线。读取实际裁剪框，
# 保留变换后的设备坐标，量测时再换回可见 CSS 像素，避免手写留边常量。
INIT = """() => {
  localStorage.setItem('linkhub.onboard','1');
  const proto = CanvasRenderingContext2D.prototype, rect = proto.rect;
  proto.rect = function(x, y, w, h) {
    const cv = this.canvas;
    if (cv.dataset?.k === 'cv' && cv.closest('[data-id=trend]')) {
      const m = this.getTransform();
      cv._benchPlot = {top: y*m.d+m.f, h: h*m.d, height: cv.height, width: cv.width};
    }
    return rect.call(this,x,y,w,h);
  };
}"""

MEASURE = """area => {
  const root = document.documentElement, box = area.getBoundingClientRect();
  const css = getComputedStyle(area), scale = box.width / area.offsetWidth;
  const width = scale * (area.clientWidth - parseFloat(css.paddingLeft) - parseFloat(css.paddingRight));
  const top = Math.max(0,box.top), bottom = Math.min(innerHeight,box.bottom);
  const cards = [...area.querySelectorAll(':scope > .widget')].filter(c => c.getClientRects().length);
  const rects = cards.map(c => c.getBoundingClientRect());
  const height = Math.max(...rects.map(r => r.bottom)) - Math.min(...rects.map(r => r.top));
  const cover = r => Math.max(0, Math.min(bottom,r.bottom) - Math.max(top,r.top));
  const inside = r => r.left >= box.left-1 && r.right <= box.right+1 && cover(r) >= r.height-1;
  const pct = (used,total) => +(100*(1-used/total)).toFixed(1);
  const sum = f => rects.reduce((n,r) => n + f(r)*r.width,0);
  const overflow = (el,axis) => Math.max(0, Math.round((el['scroll'+axis]-el['client'+axis])*scale));
  const bodyExcess = axis => cards.filter(c => overflow(c.querySelector('.bd'),axis)>2).map(c=>c.dataset.id);
  const cv = area.querySelector('[data-id=trend] canvas[data-k=cv]');
  const canvas = cv?.getBoundingClientRect(), p = cv?._benchPlot;
  const k = p && canvas.height / cv.height;
  const plot = p && {top: canvas.top+p.top*k, bottom: canvas.top+(p.top+p.h)*k};
  const font=sel=>{const el=document.querySelector(sel);return el?parseFloat(getComputedStyle(el).fontSize):null;};
  const overlap=[...document.querySelectorAll('.flight-bar,.flight-labels')].map(e=>e.getBoundingClientRect());
  return {
    typeSizes:['.watch-tile strong','.flight-labels b','[data-id=trend] .hd h3','.flight-bar button','.watch-tile small'].map(font),
    barOverlap:overlap.length===2&&overlap[0].right>overlap[1].left+1&&overlap[0].bottom>overlap[1].top+1,
    clipped:[...document.querySelectorAll('.widget .hd h3,.watch-tile,.flight-bar,.flight-trend,.metric b,.state-chip b')]
      .filter(e=>e.clientWidth>0&&e.scrollWidth>e.clientWidth+2).map(e=>e.className+':'+e.textContent.slice(0,30)),
    width:innerWidth, height:innerHeight, dpr:devicePixelRatio, touch:matchMedia('(pointer:coarse)').matches,
    theme:root.dataset.theme, zoom:+scale.toFixed(3), workH:Math.round(bottom-top), gridH:Math.round(height),
    scrollY:overflow(area,'Height'), pageX:Math.max(0,root.scrollWidth-innerWidth),
    gridX:overflow(area,'Width'), topX:overflow(document.querySelector('#topBar'),'Width'),
    overflowX:bodyExcess('Width'), scrollBodies:bodyExcess('Height'),
    total:cards.length, visible:rects.filter(inside).length, partial:rects.filter(r=>cover(r)>1 && !inside(r)).length,
    emptyPct:pct(sum(r=>r.height),width*height), firstEmptyPct:pct(sum(cover),width*(bottom-top)),
    canvasH:canvas ? Math.round(canvas.height) : null, plotH:p ? Math.round(p.h*k) : null,
    plotVisibleH:p ? Math.round(cover(plot)) : null,
    sizes:cards.map((c,i)=>[c.dataset.id,...['x','y','width','height'].map(key=>Math.round(rects[i][key]))]),
  };
}"""


def measure(page, name, view, theme, layout, out):
    # 等字体、网格重排和画布刷新完成。截图前确保工作区回到顶端。
    page.evaluate('''async () => {
      await document.fonts.ready;
      document.querySelector('#content').scrollTop = 0;
      for(let i=0;i<4;i++) await new Promise(requestAnimationFrame);
    }''')
    if view == 'telemetry':
        page.wait_for_function('''() => {
          const cv = document.querySelector('[data-id=trend] canvas[data-k=cv]');
          return cv?._benchPlot?.height === cv?.height && cv?._benchPlot?.width === cv?.width && !!cv?.height;
        }''')
    m = page.locator('#content').evaluate(MEASURE)
    expected = (*VIEWS[name], theme)
    actual = (m['width'], m['height'], m['touch'], m['dpr'], m['theme'])
    if actual != expected or not m['total'] or not m['gridH']:
        raise ValueError(f'视口、主题或面板未就绪，预期 {expected}，实际 {m}')
    png = f'{name}-{theme}-{view}-{layout}.png'
    page.screenshot(path=out/png, animations='disabled', scale='device')
    return dict(screen=name, view=view, layout=layout, screenshot=png, **m)


def run_case(browser, web, series, out, name, view, theme):
    w, h, touch, dpr = VIEWS[name]
    page = browser.new_page(viewport={'width': w, 'height': h}, device_scale_factor=dpr,
                            has_touch=touch, is_mobile=touch, service_workers='block')
    page.set_default_timeout(6000)
    # 首条快照之前绘图模块使用 Date.now()，先对齐以免小图丢弃整窗历史。
    page.clock.set_fixed_time(datetime.fromtimestamp(EPOCH, timezone.utc))
    errors, sockets = [], []
    page.on('pageerror', lambda e: errors.append(str(e)))
    page.on('console', lambda m: errors.append(m.text) if m.type == 'error' else None)
    page.add_init_script(f'({INIT})()')
    page.route('**/*', lambda route: serve(route, web, series))
    page.route_web_socket('**/*', lambda ws: sockets.append(ws))
    stage = '加载页面'
    try:
        page.goto(f'{ORIGIN}/?theme={theme}#/{view}')
        arrange = page.locator('[data-act=arrange]')
        expect(arrange).to_be_enabled()
        if not sockets:
            raise RuntimeError('未建立合成数据连接')
        stage = '注入合成数据'
        for i in range(-20, 1):
            sockets[-1].send(tick(i))
            if i%2==0:page.wait_for_timeout(22)
        expect(page.locator('#pLinkTxt')).to_have_text('模拟数据')
        stage = '默认布局'
        default = measure(page, name, view, theme, 'default', out)
        stage = '点击自动布局'
        if page.locator('#side').evaluate('el => el.getBoundingClientRect().right <= 1 || !el.offsetWidth'):
            page.locator('#btnMenu').click()
        arrange.click()
        toast = page.get_by_text('已自动排列当前面板')
        expect(toast).to_be_visible()
        toast.evaluate('el => el.remove()')
        stage = '自动布局'
        sockets[-1].send(tick(0))
        auto = measure(page, name, view, theme, 'auto', out)
        if sorted(r[0] for r in default['sizes']) != sorted(r[0] for r in auto['sizes']):
            raise RuntimeError('自动布局前后面板集合不一致')
        if errors:
            raise RuntimeError('浏览器报错')
        return [default, auto]
    except Exception as exc:
        page.screenshot(path=out/f'{name}-{theme}-{view}-error.png')
        raise RuntimeError(f'{stage} {exc} {errors[:3]}') from exc
    finally:
        page.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--web', type=Path, default=LINKHUB/'web')
    parser.add_argument('--label', required=True, help='输出子目录名，建议使用独立版本号')
    parser.add_argument('--quick', action='store_true', help='仅 FHD、手机双向、平板双向')
    args = parser.parse_args()
    web = args.web.resolve()
    if not (web/'index.html').is_file():
        parser.error(f'找不到 {web / "index.html"}')
    out = (OUT / args.label).resolve()
    if out.parent != OUT or not args.label:
        parser.error('--label 只能指定一个子目录名')
    out.mkdir(parents=True, exist_ok=True)
    series = history()
    rows, failures = [], []
    print('深色首屏完整面板数/总数、网格空白率、波形净高（总览默认/自动，遥测默认/自动）')
    with sync_playwright() as pw, pw.chromium.launch(args=['--enable-unsafe-swiftshader']) as browser:
        for name in VIEWS:
            if args.quick and name not in QUICK:
                continue
            for theme in ('dark', 'light'):
                for view in ('overview', 'telemetry'):
                    key = f'{name}/{theme}/{view}'
                    try:
                        rows.extend(run_case(browser, web, series, out, name, view, theme))
                    except Exception as exc:
                        failures.append(f'{key} {exc}')
                        print(f'FAIL {failures[-1]}', file=sys.stderr, flush=True)
            summary = [f"{m['visible']}/{m['total']} {m['emptyPct']}%" + (f" {m['plotH']}px" if m['plotH'] else '')
                       for m in rows if m['screen'] == name and m['theme'] == 'dark']
            print(name, ' | '.join(summary), flush=True)
            report = dict(web=str(web), label=args.label, quick=args.quick, chromium=browser.version,
                          rows=rows, failures=failures)
            (out/'metrics.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    excess = [r['screenshot'] for r in rows if r['overflowX'] or r['pageX'] or r['gridX'] or r['topX']]
    if excess:
        print(f'横向溢出 {len(excess)} 项，详见 metrics.json，前四项', ', '.join(excess[:4]))
    print(f'{len(rows)} 项测量，{len(failures)} 组失败，输出 {out}')
    return int(bool(failures))


if __name__ == '__main__':
    sys.exit(main())
