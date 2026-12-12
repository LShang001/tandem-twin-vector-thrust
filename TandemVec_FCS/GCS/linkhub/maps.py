"""@file maps.py
@module LinkHub/地图瓦片
@brief 登记在线底图并按公开接口请求图片瓦片。
@details 地图凭据按服务读取，缓存键包含瓦片级别、行列和像素倍率。
@frame 均使用与 XYZ 一致的球面墨卡托瓦片矩阵。
@units 瓦片行列为索引，倍率 2 对应 512 像素边长。
"""
from __future__ import annotations

from dataclasses import dataclass
from email.utils import parsedate_to_datetime
from pathlib import Path
import json
import logging
import os
import tempfile
import time
from urllib import error, request
from urllib.parse import urlencode


@dataclass(frozen=True)
class MapSource:
    """描述一套固定的地图瓦片接口。"""

    name: str
    kind: str
    url: str
    attribution: str
    link: str
    max_zoom: int
    min_zoom: int = 0
    credential: str | None = None
    retina: bool = False
    overlay: str | None = None
    cache_ext: str | None = None
    wmts_layer: str | None = None


CREDENTIALS = {
    'tianditu': ('天地图', 'LINKHUB_TIANDITU_KEY'),
    'carto': ('CARTO', 'LINKHUB_CARTO_KEY'),
    'maptiler': ('MapTiler', 'LINKHUB_MAPTILER_KEY'),
}
CREDENTIAL_SECTION = 'map_credentials'
ESRI = 'https://services.arcgisonline.com/ArcGIS/rest/services/'
TDT_DOC = 'https://lbs.tianditu.gov.cn/server/MapService.html'
CARTO_DOC = 'https://carto.com/basemaps/apikey/'


def _tianditu(name, kind, layer, max_zoom, overlay=None):
    return MapSource(name, kind, f'https://t0.tianditu.gov.cn/{layer}_w/wmts',
                     '© 天地图 · 国家基础地理信息中心', TDT_DOC, max_zoom,
                     min_zoom=1, credential='tianditu', overlay=overlay, wmts_layer=layer)


SOURCES = {
    'osm': MapSource('OpenStreetMap 标准', 'street', 'https://tile.openstreetmap.org/{z}/{x}/{y}.png',
                     '© OpenStreetMap contributors', 'https://www.openstreetmap.org/copyright', 19, cache_ext='png'),
    'esri': MapSource('Esri 卫星影像', 'imagery',
                     'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
                     'Esri, Maxar, Earthstar Geographics, GIS User Community',
                     'https://www.arcgis.com/home/item.html?id=10df2279f9684e4a9f6a7f08febac2a9', 19, cache_ext='jpg'),
    'tdt-street': _tianditu('天地图 道路', 'street', 'vec', 18, 'tdt-street-labels'),
    'tdt-image': _tianditu('天地图 卫星影像', 'imagery', 'img', 18, 'tdt-image-labels'),
    'tdt-terrain': _tianditu('天地图 地形晕渲', 'terrain', 'ter', 14),
    'esri-street': MapSource('Esri 道路', 'street', ESRI + 'World_Street_Map/MapServer/tile/{z}/{y}/{x}',
                            'Esri, HERE, Garmin, USGS, OpenStreetMap, GIS User Community',
                            'https://services.arcgisonline.com/ArcGIS/rest/services/World_Street_Map/MapServer', 19),
    'esri-topo': MapSource('Esri 地形', 'terrain', ESRI + 'World_Topo_Map/MapServer/tile/{z}/{y}/{x}',
                          'Esri, HERE, Garmin, USGS, OpenStreetMap, GIS User Community',
                          'https://services.arcgisonline.com/ArcGIS/rest/services/World_Topo_Map/MapServer', 19),
    'opentopo': MapSource('OpenTopoMap 等高线', 'terrain', 'https://a.tile.opentopomap.org/{z}/{x}/{y}.png',
                         '© OpenStreetMap contributors, SRTM · © OpenTopoMap (CC BY-SA)',
                         'https://opentopomap.org/about', 17),
    'carto-voyager': MapSource('CARTO Voyager 道路', 'street',
                               'https://a.basemaps.cartocdn.com/rastertiles/voyager/{z}/{x}/{y}{density}.png',
                               '© OpenStreetMap contributors · © CARTO', CARTO_DOC, 20,
                               credential='carto', retina=True),
    'carto-dark': MapSource('CARTO 深色道路', 'street',
                             'https://a.basemaps.cartocdn.com/dark_all/{z}/{x}/{y}{density}.png',
                             '© OpenStreetMap contributors · © CARTO', CARTO_DOC, 20,
                             credential='carto', retina=True),
    'maptiler-satellite': MapSource('MapTiler 卫星影像', 'imagery',
                                    'https://api.maptiler.com/tiles/satellite-v2/{z}/{x}/{y}.jpg',
                                    '© MapTiler · © OpenStreetMap contributors',
                                    'https://www.maptiler.com/copyright/', 20, credential='maptiler'),
    'tdt-street-labels': _tianditu('天地图 道路注记', 'labels', 'cva', 19),
    'tdt-image-labels': _tianditu('天地图 影像注记', 'labels', 'cia', 18),
    'offline': MapSource('离线经纬网', 'offline', '', '', '', 20),
}


def credential_value(config: dict, provider: str | None) -> str:
    """取环境变量或本机保存的凭据。"""
    if provider is None:
        return ''
    saved = config.get(CREDENTIAL_SECTION)
    value = os.getenv(CREDENTIALS[provider][1]) or (saved.get(provider) if isinstance(saved, dict) else '')
    return value.strip() if isinstance(value, str) else ''


def catalog(config: dict) -> dict:
    """只报告源的能力和凭据状态，不返回凭据值。"""
    return {
        'sources': [{
            'id': name, 'name': src.name, 'kind': src.kind, 'minZoom': src.min_zoom,
            'maxZoom': src.max_zoom, 'retina': src.retina, 'overlay': src.overlay,
            'attribution': src.attribution, 'attributionUrl': src.link,
            'available': not src.credential or bool(credential_value(config, src.credential)),
            'credential': src.credential,
        } for name, src in SOURCES.items() if src.kind != 'labels'],
        'credentials': [{
            'id': name, 'name': label, 'configured': bool(credential_value(config, name)),
            'managedByEnv': bool(os.getenv(env, '').strip()),
        } for name, (label, env) in CREDENTIALS.items()],
    }


def upstream(source: MapSource, z: int, x: int, y: int, scale: int, key: str) -> str:
    """以白名单源和校验后的瓦片编号构造上游 URL。"""
    url = source.url.format(z=z, x=x, y=y, density='@2x' if scale == 2 else '')
    if source.wmts_layer:
        return url + '?' + urlencode({
            'SERVICE': 'WMTS', 'REQUEST': 'GetTile', 'VERSION': '1.0.0',
            'LAYER': source.wmts_layer, 'STYLE': 'default', 'TILEMATRIXSET': 'w',
            'FORMAT': 'tiles', 'TILEMATRIX': z, 'TILEROW': y, 'TILECOL': x, 'tk': key,
        })
    return url + '?' + urlencode({'key': key}) if key else url


def media_type(data: bytes) -> str | None:
    """识别瓦片图片格式，排除服务商返回的 HTML 或 JSON 错误页。"""
    if data.startswith(b'\x89PNG\r\n\x1a\n'):
        return 'image/png'
    if data.startswith(b'\xff\xd8\xff'):
        return 'image/jpeg'
    if data.startswith(b'RIFF') and data[8:12] == b'WEBP':
        return 'image/webp'
    return None


class TileError(Exception):
    """携带能够安全返回给界面的地图错误。"""

    def __init__(self, status: int, message: str):
        super().__init__(message)
        self.status = status


_NETWORK_BACKOFF = 12.0
_CACHE_AGE_S = 7 * 24 * 3600
_MAX_BYTES = 2 * 1024 * 1024
_NETWORK_FAILURE: dict[str, float] = {}


def _cache_policy(headers, path: Path | None) -> tuple[str, bool]:
    """合并同名响应头；上游收紧策略时，旧图和条件请求标记也必须失效。"""
    policy = (', '.join(headers.get_all('Cache-Control', [])) if hasattr(headers, 'get_all')
              else headers.get('Cache-Control', ''))
    directives = {part.partition('=')[0].strip().lower() for part in policy.split(',')}
    if not directives.intersection({'no-store', 'private', 'no-cache'}):
        return policy, True
    if path is not None:
        try:
            # 图片删除失败时不能单独删元数据，否则旧图会被赋予默认有效期。
            path.unlink(missing_ok=True)
            path.with_suffix('.json').unlink(missing_ok=True)
        except OSError as exc:
            logging.getLogger(__name__).warning('受限瓦片缓存清理失败: %s', exc)
    # 不能把受限响应改写为 public，也不让浏览器按旧的 max-age 继续复用。
    return 'private, no-store, no-cache', False


def _cache_metadata(headers, policy: str | None = None, default_ttl: int = _CACHE_AGE_S) -> dict:
    """304 未给出新有效期时，沿用上一次校验的有效期。"""
    ttl = default_ttl
    if policy is None:
        policy = headers.get('Cache-Control', '')
    fields = {}
    for part in policy.split(','):
        key, _, value = part.partition('=')
        fields[key.strip().lower()] = value.strip()
    try:
        if 'max-age' in fields:
            ttl = int(fields['max-age'].strip('"')) - int(headers.get('Age', 0))
        elif headers.get('Expires'):
            ttl = int(parsedate_to_datetime(headers['Expires']).timestamp() - time.time())
    except (ValueError, TypeError, OverflowError):
        pass
    return {'ttl': max(0, ttl), 'etag': headers.get('ETag'), 'modified': headers.get('Last-Modified')}


def _load_metadata(path: Path) -> dict:
    try:
        meta = json.loads(path.read_text(encoding='utf-8'))
        if isinstance(meta, dict) and isinstance(meta.get('ttl'), int):
            return meta
    except (OSError, ValueError):
        pass
    return {'ttl': _CACHE_AGE_S}


def tile_image(config: dict, root: Path, user_agent: str, name: str, z: int, x: int, y: int,
               scale: int, referer: str = '') -> tuple[bytes, str, str]:
    """返回瓦片字节、图片格式与 HTTP 缓存策略。"""
    source = SOURCES.get(name)
    if source is None or not source.url or not source.min_zoom <= z <= source.max_zoom:
        raise TileError(400, '无效底图或瓦片级别')
    n = 1 << z
    if not (0 <= x < n and 0 <= y < n) or scale not in (1, 2) or scale == 2 and not source.retina:
        raise TileError(400, '无效瓦片坐标或像素倍率')
    key = credential_value(config, source.credential)
    if source.credential and not key:
        raise TileError(409, '该地图源尚未配置开发者 Key')

    # 兼容已有 OSM/Esri 缓存。新源的授权瓦片仅在打开地图时请求，不写入离线瓦片库。
    path = root / name / str(z) / str(x) / f'{y}.{source.cache_ext}' if source.cache_ext else None
    saved = None
    metadata = None
    headers = {'User-Agent': user_agent}
    if name == 'osm' and referer:
        headers['Referer'] = referer
    if path is not None:
        metadata = path.with_suffix('.json')
        try:
            with path.open('rb') as stream:
                data = stream.read(_MAX_BYTES + 1)
                age = time.time() - os.fstat(stream.fileno()).st_mtime
            mime = media_type(data)
            if mime and len(data) <= _MAX_BYTES:
                saved = (data, mime, 'public, max-age=60')
                meta = _load_metadata(metadata)
                if age < meta['ttl']:
                    return data, mime, f'public, max-age={max(0, int(meta["ttl"] - age))}'
                if meta.get('etag'):
                    headers['If-None-Match'] = meta['etag']
                if meta.get('modified'):
                    headers['If-Modified-Since'] = meta['modified']
        except OSError:
            pass
    if time.monotonic() < _NETWORK_FAILURE.get(name, 0):
        if saved is not None:
            return saved
        raise TileError(404, '底图暂不可达')
    try:
        req = request.Request(upstream(source, z, x, y, scale, key), headers=headers)
        with request.urlopen(req, timeout=4) as response:
            policy, cacheable = _cache_policy(response.headers, path)
            if not cacheable:
                saved = None  # 后续读图失败时也不能回退到受限旧图。
            data = response.read(_MAX_BYTES + 1)
            freshness = _cache_metadata(response.headers, policy)
    except error.HTTPError as exc:
        with exc:
            if exc.code == 304 and saved is not None and path is not None:
                policy, cacheable = _cache_policy(exc.headers, path)
                if not cacheable:
                    # 仅本次可返回经上游确认的图片，不续存旧图。
                    return saved[0], saved[1], policy
                updated = _cache_metadata(exc.headers, policy, meta['ttl'])
                updated['etag'] = updated['etag'] or headers.get('If-None-Match')
                updated['modified'] = updated['modified'] or headers.get('If-Modified-Since')
                _save_tile(path, saved[0])
                _save_tile(metadata, json.dumps(updated).encode('utf-8'))
                return saved[0], saved[1], f'public, max-age={updated["ttl"]}'
        # 退避针对整个底图源，不能因当前瓦片有旧图可用而跳过。
        if exc.code == 429 or 500 <= exc.code < 600:
            _NETWORK_FAILURE[name] = time.monotonic() + _NETWORK_BACKOFF
        if saved is not None:
            return saved
        if exc.code in (401, 403):
            raise TileError(403, '地图服务拒绝请求') from None
        raise TileError(404, '底图瓦片不可用') from None
    except OSError:
        _NETWORK_FAILURE[name] = time.monotonic() + _NETWORK_BACKOFF
        if saved is not None:
            return saved
        raise TileError(404, '底图暂不可达') from None
    mime = media_type(data)
    if mime is None or len(data) > _MAX_BYTES:
        raise TileError(502, '地图源未返回有效图片')
    if scale == 2 and (mime != 'image/png' or len(data) < 24
                       or data[16:24] != b'\x00\x00\x02\x00' * 2):
        raise TileError(502, '地图源未返回 512 像素瓦片')
    if path is not None and cacheable:
        _save_tile(path, data)
        _save_tile(metadata, json.dumps(freshness).encode('utf-8'))
    return data, mime, ('private, no-store' if source.credential else policy or 'public, max-age=3600')


def _save_tile(path: Path, data: bytes) -> None:
    staged = None
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=path.parent, suffix='.tmp', delete=False) as output:
            staged = Path(output.name)
            output.write(data)
        staged.replace(path)
    except OSError as exc:
        logging.getLogger(__name__).warning('瓦片缓存写入失败: %s', exc)
    finally:
        if staged is not None:
            try:
                staged.unlink(missing_ok=True)
            except OSError:
                logging.getLogger(__name__).warning('瓦片缓存临时文件清理失败')
