"""@file check_map_display.py
@module LinkHub/地图界面测试
@brief 验证图源切换、高清、注记、离线和跨屏布局。
@details 使用真实页面及地图目录。瓦片和 GNSS 帧由测试提供，避免外网与真实串口。
@frame 球面墨卡托 XYZ，GNSS 点位为经纬度。
@units 画布坐标为 CSS 像素。
"""
from __future__ import annotations

import argparse
import json
import time
import unittest
from pathlib import Path
from urllib.parse import urlsplit

from playwright.sync_api import expect, sync_playwright

from server_fixture import LinkHubServerTest
from test_map_sources import png


def wait_for_canvas(page, check):
    """定时读取画布记录，保留生产页面的 CSP。"""
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        if page.evaluate(check):
            return
        page.wait_for_timeout(50)
    raise AssertionError(f'画布条件未满足：{check}')


class MapDisplay(LinkHubServerTest):
    """在 Edge 宽屏与窄屏打开生产地图面板。"""

    artifacts: Path | None = None

    def test_provider_switching(self):
        """模拟首选图源失败并验证实际底图、高清和点位。"""
        for provider in ('tianditu', 'carto'):
            code, _ = self.post('/api/maps/credentials', {'provider': provider, 'key': 'fixture-map-key'})
            self.assertEqual(code, 200)
        with sync_playwright() as pw, pw.chromium.launch(channel='msedge') as browser:
            for width, height in [(1440, 900), (420, 860)]:
                with self.subTest(width=width):
                    self.check_view(browser, width, height)

    def check_view(self, browser, width, height):
        """检查对应视口的选择、回退及原生瓦片请求。"""
        page = browser.new_page(viewport={'width': width, 'height': height})
        errors = []
        page.on('pageerror', lambda error: errors.append(str(error)))
        page.route('**/api/modules', lambda route: route.fulfill(json={'ok': True, 'enabled': ['relay', 'monitor']}))
        page.add_init_script("""const draw = CanvasRenderingContext2D.prototype.drawImage;
          const translate = CanvasRenderingContext2D.prototype.translate;
          window.mapTiles = []; window.mapPoint = null;
          CanvasRenderingContext2D.prototype.drawImage = function(img, ...args) {
            if (this.canvas.classList.contains('map-cv')) {
              window.mapTiles.push({ src: img.src, width: img.naturalWidth, args });
              if (window.mapTiles.length > 300) window.mapTiles.shift();
            }
            return draw.call(this, img, ...args);
          };
          CanvasRenderingContext2D.prototype.translate = function(x, y) {
            if (this.canvas.classList.contains('map-cv')) window.mapPoint = [x, y];
            return translate.call(this, x, y);
          };""")
        tiles = {1: png(256), 2: png(512)}
        requests = []
        broken = {'osm'}

        def tile(route):
            url = urlsplit(route.request.url)
            layer, z, x, y = url.path.split('/')[-4:]
            scale = 2 if url.query == 'scale=2' else 1
            requests.append((layer, int(z), int(x), int(y), scale))
            if layer in broken or (layer == 'carto-dark' and scale == 2):
                route.fulfill(status=404, body='')
            else:
                route.fulfill(content_type='image/png', body=tiles[scale])

        page.route('**/tiles/**', tile)
        sockets = []
        page.route_web_socket('**/ws', lambda ws: sockets.append(ws))
        page.goto(self.base + '/widget.html?w=map')
        source = page.locator('.map-src')
        quality = page.locator('.map-quality')
        status = page.locator('.map-status')
        expect(source.locator('option[value=tdt-street]')).to_have_count(1)
        expect(status).to_contain_text('天地图 道路 · 标准 · 已回退', timeout=12000)
        expect(source).to_have_value('osm')
        expect(page.locator('.map-attribution a')).to_contain_text('天地图')
        self.assertTrue(sockets)
        sockets[0].send(json.dumps({'type': 'tick', 'ts': time.time(), 'status': {
            'running': True, 'link_state': 'ok', 'modules': ['relay', 'monitor']}, 'ages': {'48': 0},
            'telemetry': {'48': {'gps_lat': 28.228, 'gps_lon': 112.938, 'gps_fix': 5, 'gps_sats': 9}}}))
        expect(page.locator('[data-k=lat]')).to_have_text('28.228000')
        expect(page.locator('[data-k=z]')).to_have_text('17')
        wait_for_canvas(page, 'window.mapPoint !== null')
        start = page.evaluate('window.mapPoint')
        source.select_option('tdt-image')
        expect(status).to_contain_text('天地图 卫星影像 · 标准')
        wait_for_canvas(page, "window.mapTiles.some(tile => tile.src.includes('/tiles/tdt-image-labels/'))")
        page.locator('.map-overlay').uncheck()
        expect(page.locator('.map-overlay')).not_to_be_checked()
        source.select_option('carto-voyager')
        quality.select_option('hd')
        expect(status).to_contain_text('CARTO Voyager 道路 · 高清')
        wait_for_canvas(page, "window.mapTiles.some(t => t.src.includes('/carto-voyager/') && t.src.endsWith('?scale=2') && t.width === 512 && Math.abs(t.args[6] - 256) < 1.2)")
        self.assertEqual(start, page.evaluate('window.mapPoint'))
        if self.artifacts:
            wait_for_canvas(page, """() => {
              const c = document.querySelector('.map-cv');
              return c.getContext('2d').getImageData(c.width - 8, c.height - 8, 1, 1).data[0] === 128;
            }""")
            page.screenshot(path=str(self.artifacts / f'linkhub-map-{width}.png'))
        source.select_option('carto-dark')
        expect(status).to_contain_text('CARTO 深色道路 · 标准')
        self.assertTrue(any(layer == 'carto-dark' and scale == 2 for layer, _, _, _, scale in requests))
        source.select_option('esri')
        expect(status).to_contain_text('Esri 卫星影像 · 高清')
        wait_for_canvas(page, "window.mapTiles.some(t => t.src.includes('/esri/18/') && Math.abs(t.args[6] - 128) < 1.2)")
        source.select_option('tdt-terrain')
        expect(status).to_contain_text('原生 14 级放大')
        wait_for_canvas(page, "window.mapTiles.some(t => t.src.includes('/tdt-terrain/14/') && t.args[2] === 32)")
        page.locator('.map-fallback').uncheck()
        source.select_option('osm')
        expect(status).to_contain_text('在线瓦片不可用')
        source.select_option('offline')
        count = len(requests)
        expect(status).to_have_text('底图 离线经纬网')
        expect(page.locator('[data-k=fix]')).to_have_text('RTK 浮点')
        page.wait_for_timeout(350)
        self.assertEqual(count, len(requests))
        self.assertTrue(page.locator('.map-wrap').evaluate('e => e.scrollWidth <= e.clientWidth + 2'))
        self.assertEqual(errors, [])
        page.reload()
        expect(source).to_have_value('offline')
        expect(quality).to_have_value('hd')
        expect(page.locator('.map-fallback')).not_to_be_checked()
        page.close()


def main():
    """运行地图交互回归并按需保存截图。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--artifacts', type=Path)
    args = parser.parse_args()
    if args.artifacts:
        args.artifacts.mkdir(parents=True, exist_ok=True)
        MapDisplay.artifacts = args.artifacts
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(MapDisplay))
    return 0 if result.wasSuccessful() else 1


if __name__ == '__main__':
    raise SystemExit(main())
