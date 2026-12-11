"""用同一批实录遥测对照新旧自动布局。

@file check_recorded_layout.py
@module LinkHub/布局验收
@brief 注入实录快照和波形，测量工作台实际布局。
@details CSV 值按 LinkHub 已解码字段分组，WebSocket 和历史接口复用相同样本。
@frame 沿用原始录制字段，不变换坐标。
@units 测量使用 CSS px，遥测沿用 CSV 单位。
"""

import argparse
import csv
from functools import partial
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import subprocess
from threading import Thread
import time
from urllib.parse import parse_qs

from playwright.sync_api import expect, sync_playwright

from check_display_profiles import QuietHandler


ROOT = Path(__file__).resolve().parents[4]
LINKHUB = Path(__file__).resolve().parents[1]
GROUPS = {
    '1': 'acc_x_ms2 acc_y_ms2 acc_z_ms2 gyro_x_dps gyro_y_dps gyro_z_dps',
    '3': 'roll_deg pitch_deg heading_deg',
    '5': 'alt_bar_m alt_fu_m',
    '6': 'flight_mode unlocked',
    '7': 'vel_n_ms vel_e_ms vel_up_ms',
    '8': 'rel_n_m rel_e_m rel_h_m',
    '13': 'bat_voltage_v p1_mpa p2_mpa',
    '48': 'gps_fix gps_sats gps_lat gps_lon gps_alt_m',
    '64': 'rc1 rc2 rc3 rc4 rc5 rc6 rc7 rc8',
}


def measure(page):
    return page.locator('#content').evaluate('''area => {
      const cards = [...area.querySelectorAll(':scope > .widget')];
      const box = area.getBoundingClientRect();
      const css = getComputedStyle(area);
      const bounds = cards.map(card => card.getBoundingClientRect());
      const width = box.width - parseFloat(css.paddingLeft) - parseFloat(css.paddingRight);
      const height = Math.max(...bounds.map(r => r.bottom)) - Math.min(...bounds.map(r => r.top));
      const used = bounds.reduce((sum, r) => sum + r.width * r.height, 0);
      return {height: Math.round(height), emptyPct: +(100 * (1 - used / (width * height))).toFixed(1),
        visible: bounds.filter(r => r.bottom <= box.bottom + 1).length,
        overflow: cards.filter(card => {
          const body = card.querySelector('.bd');
          return body.scrollWidth > body.clientWidth + 2;
        }).map(card => card.dataset.id),
        sizes: cards.map((card,i) => [card.dataset.id, Math.round(bounds[i].width), Math.round(bounds[i].height)])};
    }''')


def run_case(browser, url, view, viewport, touch, rows, baseline, artifact):
    page = browser.new_page(viewport={'width': viewport[0], 'height': viewport[1]}, has_touch=touch)
    page.add_init_script("""localStorage.setItem('linkhub.onboard', '1');
        localStorage.setItem('linkhub.ui', JSON.stringify({noStats: true}));""")
    errors = []
    page.on('pageerror', lambda error: errors.append(str(error)))
    now = time.time()
    origin = float(rows[-1]['t_ms']) / 1000
    samples = [(now + float(row['t_ms']) / 1000 - origin, row) for row in rows]
    modules = ['relay', 'monitor', 'analysis']
    ws = []
    page.route_web_socket('**/ws', lambda route: ws.append(route))

    def api(route):
        path = route.request.url.split('/api/', 1)[1]
        response = {'ok': True}
        if path == 'modules':
            response['enabled'] = modules
        elif path.startswith('analysis/series?'):
            channels = parse_qs(path.partition('?')[2]).get('channels', [''])[0].split(',')
            response['series'] = {key: [[stamp, float(row[key])] for stamp, row in samples if row.get(key)]
                                  for key in channels}
        route.fulfill(json=response)

    page.route('**/api/**', api)
    def assets(route):
        if not route.request.url.startswith(url + '/'):
            route.abort()  # 使用本地离线底图
            return
        name = route.request.url.split('?', 1)[0].rsplit('/', 1)[-1]
        if name in baseline:
            mime = 'text/css' if name.endswith('.css') else 'text/javascript'
            route.fulfill(content_type=mime, body=baseline[name])
        else:
            route.fallback()

    page.route('**/*', assets)
    page.goto(url + '/#/' + view)
    arrange = page.locator('[data-act=arrange]')
    expect(arrange).to_be_enabled()
    assert ws, '未建立遥测 WebSocket'
    status = {'running': True, 'fps': 1,
              'last_rx_age_ms': 0, 'modules': modules, 'protocol': 'anocom'}
    # CSV 是样本表，里面没有帧计数。帧分布面板保留真实缺测状态。
    for row in rows[-12:]:
        telemetry = {group: {key: float(row[key]) for key in fields.split() if row.get(key)}
                     for group, fields in GROUPS.items()}
        present = {group: fields for group, fields in telemetry.items() if fields}
        # 服务端每拍下发 ts 与各功能码数据龄 ages；缺 ages 的功能码会被面板判为过期
        ws[-1].send(json.dumps({'type': 'tick', 'ts': time.time(), 'status': status,
                               'telemetry': present,
                               'ages': {group: 10.0 for group in present}}))
        page.wait_for_timeout(30)
    expect(page.locator('#pLinkTxt')).to_have_text('遥测在线')
    if touch:
        page.locator('#btnMenu').click()
    arrange.click()
    expect(page.get_by_text('已自动排列当前面板')).to_be_visible()
    page.get_by_text('已自动排列当前面板').evaluate('el => el.remove()')
    if artifact:
        page.screenshot(path=str(artifact), animations='disabled')
    result = measure(page)
    if not baseline:
        assert not result['overflow'], result
    assert not errors, errors
    page.close()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--baseline', default='c51a5f57')
    parser.add_argument('--artifacts', type=Path)
    parser.add_argument('--page', choices=('telemetry', 'overview'), default='telemetry')
    args = parser.parse_args()
    with args.recording.open(encoding='utf-8-sig', newline='') as source:
        rows = list(csv.DictReader(source))
    if len(rows) < 20 or not all(key in rows[-1] and rows[-1][key] for key in ('t_ms', 'roll_deg')):
        parser.error('需要至少 20 个样本，包含时刻与姿态')
    baseline = {Path(path).name: subprocess.check_output(['git', 'show',
                f'{args.baseline}:{LINKHUB.relative_to(ROOT).as_posix()}/web/{path}'], cwd=ROOT)
                for path in ('js/layout.js', 'js/auto-layout.js', 'css/workbench-polish.css',
                             'js/widgets/map.js', 'js/widgets/funcs.js')}
    if args.artifacts:
        args.artifacts.mkdir(parents=True, exist_ok=True)
    report = {}
    web = partial(QuietHandler, directory=LINKHUB / 'web')
    with ThreadingHTTPServer(('127.0.0.1', 0), web) as server, sync_playwright() as pw:
        Thread(target=server.serve_forever, daemon=True).start()
        try:
            with pw.chromium.launch(channel='msedge') as browser:
                for name, viewport, touch in [('desktop', (1440, 900), False),
                                               ('portrait', (720, 1152), True),
                                               ('landscape', (1152, 720), True)]:
                    report[name] = {}
                    for version, sources in [('before', baseline), ('after', {})]:
                        png = args.artifacts / f'{name}-{version}.png' if args.artifacts else None
                        report[name][version] = run_case(browser, f'http://127.0.0.1:{server.server_port}', args.page,
                                                        viewport, touch, rows, sources, png)
        finally:
            server.shutdown()
    print(json.dumps(report, ensure_ascii=False))
    if args.artifacts:
        (args.artifacts / 'layout-metrics.json').write_text(json.dumps(report, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
