"""@file test_map_sources.py
@module LinkHub/地图测试
@brief 验证地图目录、凭据隔离、瓦片倍率和网络恢复。
@details HTTP 使用回环测试服务，上游瓦片使用内存图片，避免依赖外网。
@frame 球面墨卡托 XYZ 瓦片坐标。
@units 瓦片边长为像素。
"""
from __future__ import annotations

import io
import os
import struct
from http.client import HTTPMessage
from unittest.mock import patch
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, urlsplit
from urllib.request import urlopen
import zlib

from server_fixture import LinkHubServerTest


def png(size: int) -> bytes:
    """生成可解码的固定灰色正方形 PNG。"""
    def chunk(kind, data):
        return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data))

    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', size, size, 8, 0, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress((b'\x00' + b'\x80' * size) * size)) + chunk(b'IEND', b''))


class TileResponse(io.BytesIO):
    """供 urllib 上游请求替身返回的图片及缓存头。"""

    headers = {'Cache-Control': 'public, max-age=604800'}


class MapSourceContract(LinkHubServerTest):
    """通过生产路由验证地图目录和瓦片响应。"""

    def setUp(self):
        self.maps = self.service.maps
        self.enterContext(patch.dict(os.environ, {env: '' for _, env in self.maps.CREDENTIALS.values()}))
        self.enterContext(patch.object(self.maps, '_NETWORK_FAILURE', {}))
        self.service.update_config({self.maps.CREDENTIAL_SECTION: {}})

    def verify_code(self, path, status):
        """断言 GET 返回指定的 HTTP 错误。"""
        with self.assertRaises(HTTPError) as err:
            self.get(path)
        with err.exception as response:
            self.assertEqual(response.code, status)
            self.assertEqual(response.headers.get('Cache-Control'), 'no-store')

    def test_catalog_and_credentials(self):
        before = self.get('/api/maps')
        self.assertTrue(before['local'])
        by_id = {s['id']: s for s in before['sources']}
        self.assertTrue(by_id['osm']['available'])
        self.assertEqual(by_id['tdt-image']['overlay'], 'tdt-image-labels')
        self.assertFalse(by_id['tdt-image']['available'])
        self.assertTrue(by_id['carto-voyager']['retina'])
        self.assertNotIn('tdt-image-labels', by_id)
        self.verify_code('/tiles/tdt-image/7/104/51', 409)
        key = 'fixture-map-key'
        status, after = self.post('/api/maps/credentials', {'provider': 'tianditu', 'key': key})
        self.assertEqual(status, 200)
        self.assertTrue(next(s for s in after['sources'] if s['id'] == 'tdt-image')['available'])
        self.assertNotIn(key, repr(after))
        self.assertNotIn(key, repr(self.get('/api/config')))
        status, _ = self.post('/api/config', {self.maps.CREDENTIAL_SECTION: {'carto': key}})
        self.assertEqual(status, 400)
        with patch.object(self.service, '_is_loopback', return_value=False):
            status, _ = self.post('/api/maps/credentials', {'provider': 'tianditu', 'key': ''})
        self.assertEqual(status, 403)
        status, after = self.post('/api/maps/credentials', {'provider': 'tianditu', 'key': ''})
        self.assertEqual(status, 200)
        self.assertFalse(next(s for s in after['sources'] if s['id'] == 'tdt-image')['available'])

    def test_tianditu_matrix_and_overlay(self):
        self.post('/api/maps/credentials', {'provider': 'tianditu', 'key': 'fixture_tdt'})
        data = png(256)
        with patch.object(self.maps, 'request') as upstream:
            upstream.urlopen.side_effect = lambda *args, **kwargs: TileResponse(data)
            upstream.Request.side_effect = lambda url, **kwargs: url
            for source, code in [('tdt-street', 'vec'), ('tdt-image-labels', 'cia'), ('tdt-terrain', 'ter')]:
                with urlopen(f'{self.base}/tiles/{source}/7/104/51', timeout=5) as response:
                    self.assertEqual(response.read(), data)
                    self.assertEqual(response.headers['Cache-Control'], 'private, no-store')
                parsed = urlsplit(upstream.Request.call_args.args[0])
                query = parse_qs(parsed.query)
                self.assertEqual(parsed.path, f'/{code}_w/wmts')
                self.assertEqual(query['TILEMATRIXSET'], ['w'])
                self.assertEqual(query['TILEMATRIX'], ['7'])
                self.assertEqual(query['TILECOL'], ['104'])
                self.assertEqual(query['TILEROW'], ['51'])
            self.assertEqual(upstream.urlopen.call_count, 3)
        self.verify_code('/tiles/tdt-terrain/15/1/1', 400)

    def test_native_512_and_invalid_images(self):
        self.post('/api/maps/credentials', {'provider': 'carto', 'key': 'fixture_carto'})
        data = png(512)
        with patch.object(self.maps, 'request') as upstream:
            upstream.Request.side_effect = lambda url, **kwargs: url
            upstream.urlopen.side_effect = [TileResponse(data), TileResponse(png(256)), TileResponse(b'{"error":true}')]
            with urlopen(self.base + '/tiles/carto-voyager/16/1/1?scale=2', timeout=5) as response:
                self.assertEqual(response.headers['Content-Type'], 'image/png')
                self.assertEqual(response.read(), data)
            self.assertIn('/16/1/1@2x.png', upstream.Request.call_args.args[0])
            self.verify_code('/tiles/carto-voyager/16/2/2?scale=2', 502)
            self.verify_code('/tiles/carto-voyager/16/3/3', 502)
            self.assertEqual(upstream.urlopen.call_count, 3)
        self.verify_code('/tiles/osm/16/1/1?scale=2', 400)

    def test_expired_tile_revalidates_with_etag(self):
        data = png(256)
        fresh_response = TileResponse(data)
        fresh_response.headers = {'ETag': '"fixture-etag"', 'Cache-Control': 'max-age=0'}
        unchanged = HTTPError('', 304, 'Not Modified', {'Cache-Control': 'max-age=300'}, io.BytesIO())
        with patch.object(self.maps, 'request') as upstream:
            upstream.Request.side_effect = lambda url, **kwargs: url
            upstream.urlopen.side_effect = [fresh_response, unchanged]
            for _ in range(3):
                with urlopen(self.base + '/tiles/osm/5/18/10', timeout=5) as response:
                    self.assertEqual(response.read(), data)
            self.assertEqual(upstream.urlopen.call_count, 2)
            self.assertEqual(upstream.Request.call_args.kwargs['headers']['If-None-Match'], '"fixture-etag"')

    def read_tile(self, path):
        """通过回环路由获取图片及实际发给浏览器的缓存策略。"""
        with urlopen(self.base + path, timeout=5) as response:
            return response.read(), response.headers['Cache-Control']

    def test_expired_tile_http_backoff_by_source(self):
        old, new = png(256), png(128)
        for x, code in enumerate((429, 500, 503), start=1):
            with self.subTest(code=code), patch.object(self.maps, '_NETWORK_FAILURE', {}), \
                    patch.object(self.maps, 'time', wraps=self.maps.time) as clock, \
                    patch.object(self.maps, 'request') as upstream:
                # 只替换地图模块的单调时钟，不能影响回环服务的超时计时。
                clock.monotonic.return_value = 100
                path = f'/tiles/osm/5/{x}/1'
                expired = TileResponse(old)
                expired.headers = {'Cache-Control': 'max-age=0'}
                upstream.urlopen.side_effect = [expired, HTTPError('', code, 'busy', {}, io.BytesIO()),
                                                TileResponse(new), TileResponse(new)]
                self.assertEqual(self.read_tile(path)[0], old)
                self.assertEqual(self.read_tile(path)[0], old)
                clock.monotonic.return_value = 100 + self.maps._NETWORK_BACKOFF - 0.1
                self.assertEqual(self.read_tile(path)[0], old)
                self.verify_code(f'/tiles/osm/5/{x}/2', 404)
                self.assertEqual(upstream.urlopen.call_count, 2)
                self.assertEqual(self.read_tile(f'/tiles/esri-topo/5/{x}/1')[0], new)
                clock.monotonic.return_value = 100 + self.maps._NETWORK_BACKOFF
                self.assertEqual(self.read_tile(path)[0], new)
                self.assertEqual(upstream.urlopen.call_count, 4)

    def test_restricted_responses_discard_expired_tile(self):
        old, new = png(256), png(128)
        for y, status in enumerate((200, 304), start=3):
            for x, directive in enumerate(('no-store', 'private', 'no-cache'), start=1):
                with self.subTest(status=status, directive=directive), patch.object(self.maps, '_NETWORK_FAILURE', {}), \
                        patch.object(self.maps, 'request') as upstream:
                    path = f'/tiles/osm/5/{x}/{y}'
                    cached = self.service._app_data_dir() / f'tiles/osm/5/{x}/{y}.png'
                    expired = TileResponse(old)
                    expired.headers = {'Cache-Control': 'max-age=0', 'ETag': '"old"'}
                    headers = HTTPMessage()
                    if directive == 'private':
                        # 同名头分两行返回时也必须读取第二行的限制。
                        headers['Cache-Control'] = 'max-age=900'
                        headers['Cache-Control'] = directive.upper()
                    else:
                        headers['Cache-Control'] = f'max-age=900, {directive.upper()}'
                    if status == 304:
                        reply = HTTPError('', 304, 'Not Modified', headers, io.BytesIO())
                    else:
                        reply = TileResponse(new)
                        reply.headers = headers
                    upstream.urlopen.side_effect = [expired, reply, URLError('fixture offline')]
                    self.assertEqual(self.read_tile(path)[0], old)
                    self.assertTrue(cached.exists() and cached.with_suffix('.json').exists())
                    data, policy = self.read_tile(path)
                    self.assertEqual(data, old if status == 304 else new)
                    self.assertIn(directive, policy.lower())
                    self.assertNotIn('public', policy.lower())
                    self.assertFalse(cached.exists())
                    self.assertFalse(cached.with_suffix('.json').exists())
                    # 下一次断网时既不能回退旧图，也不能带已撤销的条件请求标记。
                    self.verify_code(path, 404)
                    self.assertNotIn('If-None-Match', upstream.Request.call_args.kwargs['headers'])
                    self.assertEqual(upstream.urlopen.call_count, 3)

    def test_304_without_new_lifetime_preserves_previous_ttl(self):
        data = png(256)
        for x, headers in enumerate(({}, {'Cache-Control': 'public'}), start=1):
            with self.subTest(headers=headers), patch.object(self.maps, 'request') as upstream:
                path = f'/tiles/osm/5/{x}/5'
                cached = self.service._app_data_dir() / f'tiles/osm/5/{x}/5.png'
                first = TileResponse(data)
                first.headers = {'Cache-Control': 'max-age=37', 'ETag': '"old"'}
                upstream.urlopen.side_effect = [first, HTTPError('', 304, 'Not Modified', headers, io.BytesIO())]
                self.assertEqual(self.read_tile(path)[0], data)
                expired = self.maps.time.time() - 60
                os.utime(cached, (expired, expired))
                self.assertEqual(self.read_tile(path), (data, 'public, max-age=37'))
                self.assertEqual(self.read_tile(path)[0], data)
                self.assertEqual(upstream.urlopen.call_count, 2)

    def test_cache_and_failure_isolation(self):
        data = png(256)
        original_time = self.maps.time.time()
        with patch.object(self.maps, 'request') as upstream:
            upstream.Request.side_effect = lambda url, **kwargs: url
            upstream.urlopen.side_effect = [TileResponse(data), URLError('fixture offline'), TileResponse(data)]
            for _ in range(2):
                with urlopen(self.base + '/tiles/osm/5/19/10', timeout=5) as response:
                    self.assertEqual(response.read(), data)
            self.assertEqual(upstream.urlopen.call_count, 1)
            cached = self.service._app_data_dir() / 'tiles/osm/5/19/10.png'
            expired = original_time - 8 * 24 * 3600
            os.utime(cached, (expired, expired))
            with urlopen(self.base + '/tiles/osm/5/19/10', timeout=5) as response:
                self.assertEqual(response.read(), data)
            self.verify_code('/tiles/osm/5/20/10', 404)
            with urlopen(self.base + '/tiles/esri-topo/5/19/10', timeout=5) as response:
                self.assertEqual(response.read(), data)
            self.assertEqual(upstream.urlopen.call_count, 3)
            self.assertTrue(upstream.Request.call_args.args[0].endswith('/tile/5/10/19'))
