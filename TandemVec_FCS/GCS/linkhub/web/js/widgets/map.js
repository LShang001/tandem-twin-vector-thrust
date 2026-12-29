/**
 * @file map.js
 * @module LinkHub/GNSS 地图
 * @brief 绘制在线瓦片或离线经纬网，显示定位与轨迹。
 * @details 将 GNSS 经纬度与同源底图投影到同一视口，按图源原生层级取瓦片。
 * @theory Web Mercator 与瓦片层级换算 @ref OpenStreetMap Wiki「Slippy map tilenames」。
 * @frame 导航字段沿用 MOD-002 §0，底图与轨迹共用 Web Mercator。
 * @units 经纬度为度，画布位置为 CSS px。
 */
// 面板：GNSS 地图，瓦片和轨迹都由 Canvas 绘制。
// 图源目录与瓦片走同源接口。显示层级为 2～19，取瓦片的层级由图源原生范围和清晰度决定。
// 数据源（键名以 GCS/server/anocom.py 解码表为准，语义见约定 §6）：
//   GNSS 帧 func 48：gps_fix / gps_sats / gps_lat / gps_lon / gps_alt_m / gps_pdop / gps_sacc / gps_vacc。
//   ★ gps_sacc 是速度精度 m/s，不是位置精度，地图不画米制精度圈；精度指示用 PDOP。
//   轨迹与当前位置一律用 GNSS 经纬度：func 8 的 rel_n/rel_e 相对固件导航原点，
//   而前端拿不到该原点的经纬度，拿首个 GNSS 点当原点会让整条轨迹平移，故地图不用 NED。
// 时间：采样时间 = 帧的服务端时刻（本拍 ts − 帧龄），回填用 series 的服务端时间戳，同一时钟。
// 离线时保留经纬网格、比例尺、轨迹和标记。实际底图及署名显示在画布下方。
// 渲染：rAF 与 tick 解耦、有变化才重绘、document.hidden 停绘、读数条 setText 增量写、指针坐标除 getUiScale()。

import { num, setText, getUiScale, displayEpoch, displayFrame, displayStale } from '../core.js';
import { fitCanvas, frameTime, markStale } from '../charts.js';
import { fixInfo } from './gnss.js';

const CAP = 2400;            // 轨迹环形缓冲容量（≥2000 点）
const FADE_S = 60;           // 轨迹年龄淡出窗口（秒）
const MIN_ALPHA = 0.15;
const ALPHA_BINS = 10;       // 轨迹按透明度分档合并描边（每档一条路径）
const TILE_SIZE = 256;       // 标准显示层级下瓦片覆盖的 CSS 像素边长
const MAX_TILE_BYTES = 40 * 1024 * 1024; // 已解码瓦片按像素预算淘汰
const MAX_TILE_RECORDS = 512; // 同时约束失败记录的数量
const MAX_CONC = 4;
const TILE_TIMEOUT_MS = 12000;
const RETRY_BASE_S = 15;
const RETRY_MAX_S = 300;
const Z_MIN = 2, Z_MAX = 19;
const OFFLINE_SOURCE = { id: 'offline', name: '离线网格', kind: 'offline' };
const PREF_KEY = 'linkhub.map.preferences';
const QUALITIES = ['auto', 'standard', 'hd'];

function readPreferences() {
  try { return JSON.parse(localStorage.getItem(PREF_KEY)) || {}; }
  catch { return {}; }
}

// 独立窗口 / 主界面尚未引用 widgets.css 时运行时兜底注入（lead 加了 <link> 就跳过）
function ensureWidgetsCss() {
  if (document.querySelector('link[href$="widgets.css"]')) return;
  const l = document.createElement('link');
  l.rel = 'stylesheet';
  l.href = 'css/widgets.css';
  document.head.appendChild(l);
}

class Ring {
  constructor(cap) { this.cap = cap; this.buf = new Array(cap); this.head = 0; this.len = 0; }
  push(p) {
    this.buf[this.head] = p;
    this.head = (this.head + 1) % this.cap;
    if (this.len < this.cap) this.len++;
  }
  last() { return this.len ? this.buf[(this.head - 1 + this.cap) % this.cap] : null; }
  forEach(fn) {
    const start = (this.head - this.len + this.cap) % this.cap;
    for (let i = 0; i < this.len; i++) fn(this.buf[(start + i) % this.cap], i);
  }
}

// ---------- Web Mercator ----------
const D2R = Math.PI / 180;
const latClamp = (v) => Math.max(-85.0511, Math.min(85.0511, v));
function lon2x(lon, z) { return (lon + 180) / 360 * Math.pow(2, z); }
function lat2y(lat, z) {
  const s = Math.sin(latClamp(lat) * D2R);
  return (0.5 - Math.log((1 + s) / (1 - s)) / (4 * Math.PI)) * Math.pow(2, z);
}
function x2lon(x, z) { return x / Math.pow(2, z) * 360 - 180; }
function y2lat(y, z) {
  const n = Math.PI - 2 * Math.PI * y / Math.pow(2, z);
  return 180 / Math.PI * Math.atan(0.5 * (Math.exp(n) - Math.exp(-n)));
}

// graticule 间距按视野跨度自适应（度）：从小到大找第一个使线数 ≤8 的间距；
// 世界视野（跨度>240°）用最大档 30°，避免降序写法在大地跨度下返回极小间距炸线
function gratStep(spanDeg) {
  for (const s of [0.0001, 0.0005, 0.001, 0.005, 0.01, 0.05, 0.1, 0.5, 1, 5, 10, 30]) {
    if (spanDeg / s <= 8) return s;
  }
  return 30;
}

export default {
  id: 'map', name: '地图', group: '监控', need: 'monitor', w: 4, h: 2.2,
  mount(el, ctx) {
    ensureWidgetsCss();
    el.innerHTML = `
      <div class="map-wrap">
        <div class="map-bar">
          <label class="map-control">图源 <select class="map-src"></select></label>
          <label class="map-control">清晰度 <select class="map-quality">
            <option value="auto">自动</option><option value="standard">标准</option><option value="hd">高清</option>
          </select></label>
          <label class="map-control map-check"><input type="checkbox" class="map-fallback"> 自动回退</label>
          <label class="map-control map-check"><input type="checkbox" class="map-overlay" disabled> 标注</label>
          <button type="button" class="mini map-keys" aria-haspopup="dialog" hidden>密钥</button>
          <div class="map-zoom">
            <button class="mini" data-act="zout" title="缩小（zoom −1）">−</button>
            <b class="map-zval" data-k="z">17</b>
            <button class="mini" data-act="zin" title="放大（zoom +1）">＋</button>
          </div>
          <button class="mini map-follow on" data-act="follow" title="视图跟随当前位置">跟随</button>
          <div class="spacer"></div>
          <span class="map-hint">拖拽平移 · 双击回 HOME</span>
        </div>
        <div class="map-stage">
          <canvas class="map-cv"></canvas>
          <div class="map-empty" hidden>
            <b class="map-empty-ttl">未收到 GNSS 帧（func 48）</b>
            <small class="map-empty-sub">等待遥测链路的 GNSS 帧</small>
          </div>
        </div>
        <div class="map-meta">
          <span class="map-status" role="status">正在读取图源目录</span>
          <span class="map-attribution" aria-label="地图署名"><a hidden></a><span hidden></span></span>
        </div>
        <div class="map-read">
          <span>纬度 <b data-k="lat">—</b></span>
          <span>经度 <b data-k="lon">—</b></span>
          <span>海拔 <b data-k="alt">—</b></span>
          <span class="map-fix no" data-k="fix">无定位</span>
          <span title="位置精度因子，越小越好">PDOP <b data-k="acc">—</b></span>
          <span>卫星 <b data-k="sats">—</b></span>
        </div>
        <dialog class="map-key-dialog" aria-label="地图服务密钥">
          <form class="map-key-form">
            <b>地图服务密钥</b>
            <label>服务 <select class="map-key-provider"></select></label>
            <span class="map-key-state" role="status"></span>
            <label>新密钥 <input class="map-key-input" type="password" autocomplete="off" spellcheck="false"></label>
            <span class="map-key-feedback" role="status"></span>
            <div class="map-key-actions">
              <button class="mini" type="button" data-key-act="close">关闭</button>
              <button class="mini" type="button" data-key-act="clear">清除本地密钥</button>
              <button class="mini" type="submit">保存</button>
            </div>
          </form>
        </dialog>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const cv = el.querySelector('.map-cv');
    const stage = el.querySelector('.map-stage');
    const emptyEl = el.querySelector('.map-empty');
    const emptySub = el.querySelector('.map-empty-sub');
    const emptyTtl = el.querySelector('.map-empty-ttl');
    const followBtn = el.querySelector('[data-act=follow]');
    const sourceSelect = el.querySelector('.map-src');
    const qualitySelect = el.querySelector('.map-quality');
    const fallbackCheck = el.querySelector('.map-fallback');
    const overlayCheck = el.querySelector('.map-overlay');
    const statusEl = el.querySelector('.map-status');
    const attributionLink = el.querySelector('.map-attribution a');
    const attributionText = el.querySelector('.map-attribution span');
    const keysBtn = el.querySelector('.map-keys');
    const keysDialog = el.querySelector('.map-key-dialog');
    const keysForm = el.querySelector('.map-key-form');
    const keyProvider = el.querySelector('.map-key-provider');
    const keyInput = el.querySelector('.map-key-input');
    const keyState = el.querySelector('.map-key-state');
    const keyFeedback = el.querySelector('.map-key-feedback');
    const keySave = keysForm.querySelector('[type=submit]');
    const keyClear = keysForm.querySelector('[data-key-act=clear]');
    const fixEl = q('fix');

    // ---------- 视图与数据状态 ----------
    const prefs = readPreferences();
    const view = { lat: 0, lon: 0, zoom: 3, follow: true,
      src: typeof prefs.src === 'string' ? prefs.src : 'osm',
      quality: QUALITIES.includes(prefs.quality) ? prefs.quality : 'auto',
      fallback: prefs.fallback !== false, overlay: prefs.overlay !== false };
    qualitySelect.value = view.quality;
    fallbackCheck.checked = view.fallback;
    overlayCheck.checked = view.overlay;
    let sources = new Map([[OFFLINE_SOURCE.id, OFFLINE_SOURCE]]);
    let credentials = new Map();
    let catalogState = 'loading';
    let isLocal = false;
    let savingKey = false;
    let home = null;            // HOME 标记 = 本会话首个 3D 定位点（仅作标记，不参与坐标换算）
    let homeJumped = false;
    let lastHdg = null;
    let dirty = true;
    const gnssRing = new Ring(CAP);   // GNSS 经纬度轨迹（时间 = 服务端秒）
    let backfillDone = false;
    const pendingGnss = [];

    // ---------- 图源目录、偏好与本机密钥 ----------
    function savePreferences() {
      const { src, quality, fallback, overlay } = view;
      try { localStorage.setItem(PREF_KEY, JSON.stringify({ src, quality, fallback, overlay })); }
      catch { /* 存储不可用时仍可在当前面板切换。 */ }
      dirty = true;
    }

    function missingKey(source) {
      return source?.credential && !credentials.get(source.credential)?.configured;
    }

    function updateSourceOptions() {
      const options = Array.from(sources.values(), (source) => {
        let label = source.name;
        if (missingKey(source)) label += '（未配置密钥）';
        else if (source.kind !== 'offline' && !source.available) label += '（不可用）';
        return new Option(label, source.id);
      });
      if (catalogState !== 'ready') options.unshift(new Option('在线底图', view.src === 'offline' ? 'osm' : view.src));
      sourceSelect.replaceChildren(...options);
      sourceSelect.value = view.src;
    }

    function updateKeyDialog() {
      const meta = credentials.get(keyProvider.value);
      const editable = isLocal && meta && !meta.managedByEnv && !savingKey;
      keyProvider.disabled = savingKey;
      keyInput.disabled = !editable;
      keySave.disabled = !editable;
      keyClear.disabled = !editable || !meta.configured;
      setText(keyState, meta?.managedByEnv ? '由环境变量配置' : meta?.configured ? '已配置' : '未配置');
    }

    function applyCatalog(data) {
      if (data?.ok !== true || !Array.isArray(data.sources) || !Array.isArray(data.credentials)) {
        throw new Error('图源目录无效');
      }
      sources = new Map(data.sources.map((source) => [source.id, source]));
      if (!sources.has('offline')) sources.set('offline', OFFLINE_SOURCE);
      credentials = new Map(data.credentials.map((meta) => [meta.id, meta]));
      if (!sources.has(view.src)) view.src = sources.has('osm') ? 'osm' : 'offline';
      isLocal = data.local === true;
      catalogState = 'ready';
      updateSourceOptions();
      const selectedProvider = keyProvider.value;
      keyProvider.replaceChildren(...Array.from(credentials.values(), (meta) => new Option(meta.name, meta.id)));
      if (credentials.has(selectedProvider)) keyProvider.value = selectedProvider;
      keysBtn.hidden = !isLocal || credentials.size === 0;
      updateKeyDialog();
      dirty = true;
    }

    async function loadCatalog() {
      try {
        const data = await ctx.api('/api/maps');
        if (alive) applyCatalog(data);
      } catch {
        if (!alive) return;
        catalogState = 'error';
        updateSourceOptions();
        dirty = true;
      }
    }

    function sourceCandidates() {
      const selected = sources.get(view.src);
      if (!selected || selected.kind === 'offline') return [];
      const first = selected.available ? [selected] : [];
      if (!view.fallback) return first;
      const rank = (source) => source.kind !== selected.kind ? 2 : Number(!source.id.startsWith('tdt-'));
      const alternatives = Array.from(sources.values()).filter((source) =>
        source.available && source.kind !== 'offline' && source !== selected);
      return first.concat(alternatives.sort((a, b) => rank(a) - rank(b)));
    }

    // ---------- 瓦片引擎：同源缓存接口 + 限流 + 指数退避重试 ----------
    const tiles = new Map();    // 插入顺序用于 LRU，当前视口优先保留
    const loads = new Map();    // 在途请求的取消函数
    let tileBytes = 0;
    let wanted = new Set();

    function dropTile(key) {
      const tile = tiles.get(key);
      if (!tile) return;
      tileBytes -= tile.bytes;
      tiles.delete(key);
    }

    function cacheTile(key, tile) {
      dropTile(key);
      tiles.set(key, tile);
      tileBytes += tile.bytes;
      while (tileBytes > MAX_TILE_BYTES || tiles.size > MAX_TILE_RECORDS) {
        const needPixels = tileBytes > MAX_TILE_BYTES;
        let oldest;
        let outside;
        for (const [candidate, entry] of tiles) {
          if (needPixels && !entry.bytes) continue;
          oldest ??= candidate;
          if (!wanted.has(candidate)) { outside = candidate; break; }
        }
        dropTile(outside ?? oldest);
      }
    }

    function requestTile(cell) {
      const { key, layer, nativeZoom, x, y, scale, tile } = cell;
      const img = new Image();
      const finish = (loaded, cancelled = false) => {
        clearTimeout(timer);
        loads.delete(key);
        img.onload = img.onerror = null;
        if (cancelled) return;
        const bytes = img.naturalWidth * img.naturalHeight * 4;
        const minSize = TILE_SIZE * scale;
        const valid = loaded && img.naturalWidth >= minSize && img.naturalHeight >= minSize &&
          bytes <= MAX_TILE_BYTES;
        if (valid) cacheTile(key, { img, bytes });
        else {
          const tries = (tile?.tries || 0) + 1;
          const retryAt = performance.now() / 1000 + Math.min(RETRY_MAX_S, RETRY_BASE_S * 2 ** (tries - 1));
          cacheTile(key, { img: null, bytes: 0, tries, retryAt });
        }
        dirty = true;
      };
      const abort = (cancelled) => { finish(false, cancelled); img.removeAttribute('src'); };
      const timer = setTimeout(() => abort(false), TILE_TIMEOUT_MS);
      loads.set(key, () => abort(true));
      img.onload = () => finish(true);
      img.onerror = () => finish(false);
      img.src = `/tiles/${encodeURIComponent(layer)}/${nativeZoom}/${x}/${y}${scale === 2 ? '?scale=2' : ''}`;
    }

    /**
     * 用显示层级像素定窗口，按同一 Web Mercator 瓦片矩阵取样。
     * @formula 目标边长 = 256 × 2^(显示层级 − 网格层级)，父瓦片取对应子格。
     * @ref OpenStreetMap Wiki「Slippy map tilenames」。
     */
    function rasterCells(frame, layer, nativeZoom, scale) {
      const { z, cx, cy, w, h, ox, oy } = frame;
      const gridZoom = Math.max(z, nativeZoom);
      const size = TILE_SIZE * 2 ** (z - gridZoom);
      const parentSpan = 2 ** (gridZoom - nativeZoom);
      const n = 2 ** gridZoom;
      const x0 = Math.floor((cx - w / 2) / size), x1 = Math.ceil((cx + w / 2) / size) - 1;
      const y0 = Math.max(0, Math.floor((cy - h / 2) / size));
      const y1 = Math.min(n - 1, Math.ceil((cy + h / 2) / size) - 1);
      const nativeCols = Math.min(2 ** nativeZoom, Math.floor(x1 / parentSpan) - Math.floor(x0 / parentSpan) + 1);
      const nativeRows = Math.max(0, Math.floor(y1 / parentSpan) - Math.floor(y0 / parentSpan) + 1);
      const cells = [];
      let loaded = 0, failed = 0, maxBytes = (TILE_SIZE * scale) ** 2 * 4;
      for (let ty = y0; ty <= y1; ty++) {
        for (let tx = x0; tx <= x1; tx++) {
          const wx = ((tx % n) + n) % n;
          const x = Math.floor(wx / parentSpan), y = Math.floor(ty / parentSpan);
          const key = `${layer}/${nativeZoom}/${x}/${y}/${scale}`;
          const tile = tiles.get(key);
          if (tile?.img) {
            loaded++;
            maxBytes = Math.max(maxBytes, tile.bytes);
          } else if (tile?.retryAt !== undefined) failed++;
          cells.push({ key, tile, layer, nativeZoom, scale, x, y, parentSpan,
            u: wx % parentSpan, v: ty % parentSpan, dx: tx * size + ox, dy: ty * size + oy, size });
        }
      }
      return { cells, loaded, failed, bytes: nativeCols * nativeRows * maxBytes };
    }

    function drawRaster(c, raster) {
      const pixelRatio = c.getTransform().a;
      const snap = (v) => Math.round(v * pixelRatio) / pixelRatio;
      for (const cell of raster.cells) {
        const { key, tile, parentSpan, u, v, dx, dy, size } = cell;
        wanted.add(key);
        if (!tile?.img) continue;
        tiles.delete(key);
        tiles.set(key, tile);
        const sw = tile.img.naturalWidth / parentSpan, sh = tile.img.naturalHeight / parentSpan;
        // 相邻瓦片的公共边界对齐同一物理像素，避免全局缩放时露出细缝。
        const left = snap(dx), top = snap(dy);
        c.drawImage(tile.img, u * sw, v * sh, sw, sh, left, top, snap(dx + size) - left, snap(dy + size) - top);
      }
    }

    function renderBase(c, frame, pixelRatio) {
      wanted = new Set();
      const jobs = new Map();
      const retries = new Map();
      const now = performance.now() / 1000;
      const high = view.quality === 'hd' || (view.quality === 'auto' && pixelRatio > 1);
      let rendered = null;
      let waiting = false;
      function plan(raster, retriesOnly = false) {
        for (const cell of raster.cells) {
          const { key, tile } = cell;
          wanted.add(key);
          if (tile?.img || loads.has(key)) continue;
          if (tile?.retryAt !== undefined) {
            if (now >= tile.retryAt) retries.set(key, cell);
          } else if (!retriesOnly) jobs.set(key, cell);
        }
      }

      for (const source of sourceCandidates()) {
        const { z } = frame;
        if (z < source.minZoom) continue;
        const topZoom = Math.min(z, source.maxZoom);
        let nativeZoom = topZoom;
        let standard = rasterCells(frame, source.id, nativeZoom, 1);
        const overlay = view.overlay ? source.overlay : null;
        const baseBudget = overlay ? MAX_TILE_BYTES / 2 : MAX_TILE_BYTES;
        // 大画布也须有足够缓存覆盖整帧，避免当前视口的瓦片相互淘汰。
        while (standard.bytes > baseBudget && nativeZoom > source.minZoom) {
          standard = rasterCells(frame, source.id, --nativeZoom, 1);
        }
        let detail = high && nativeZoom === topZoom && (source.retina || z < source.maxZoom)
          ? rasterCells(frame, source.id, source.retina ? nativeZoom : z + 1, source.retina ? 2 : 1)
          : null;
        if (detail && detail.bytes + (overlay ? standard.bytes : 0) > MAX_TILE_BYTES) detail = null;
        const useDetail = detail?.cells.length > 0 && detail.failed === 0;
        const raster = useDetail ? detail : standard;
        if (!waiting) {
          plan(raster);
          if (detail && !useDetail) plan(detail, true);
          waiting = raster.failed < raster.cells.length && raster.loaded + raster.failed < raster.cells.length;
        }
        // 等待高清时沿用同源的标准瓦片。标准也全失败时仍可使用已有高清瓦片。
        let display = raster.loaded ? raster : standard;
        if (standard.failed === standard.cells.length && detail?.loaded) display = detail;
        if (!display.loaded) continue;
        drawRaster(c, display);
        if (overlay) {
          const labels = rasterCells(frame, overlay, nativeZoom, 1);
          plan(labels);
          drawRaster(c, labels);
        }
        rendered = { source, quality: z > nativeZoom ? `原生 ${nativeZoom} 级放大` : display === detail ? '高清' : '标准' };
        break;
      }
      for (const batch of [jobs, retries]) {
        for (const cell of batch.values()) {
          if (loads.size >= MAX_CONC) break;
          requestTile(cell);
        }
      }
      return { rendered, waiting };
    }

    function showBaseStatus(rendered, waiting) {
      const source = rendered?.source;
      const hasOverlay = !!source?.overlay;
      if (overlayCheck.disabled === hasOverlay) overlayCheck.disabled = !hasOverlay;
      const selected = sources.get(view.src);
      let status = `底图 ${source?.name || sources.get('offline').name}`;
      if (rendered) {
        status += ` · ${rendered.quality}`;
        if (source.id !== view.src) status += ' · 已回退';
      } else if (view.src !== 'offline') {
        if (catalogState === 'loading') status += ' · 读取图源目录';
        else if (catalogState === 'error') status += ' · 图源目录读取失败';
        else status += waiting ? ' · 正在加载' : ' · 在线瓦片不可用';
      }
      if (missingKey(selected)) status += ' · 所选图源未配置密钥';
      setText(statusEl, status);
      const attribution = source?.attribution || '';
      const url = source?.attributionUrl || '';
      const linkable = attribution && /^https?:\/\//i.test(url);
      if (linkable) {
        if (attributionLink.getAttribute('href') !== url) {
          attributionLink.href = url;
          attributionLink.target = '_blank';
          attributionLink.rel = 'noopener noreferrer';
        }
        setText(attributionLink, attribution);
      } else if (attribution) setText(attributionText, attribution);
      const textOnly = !!attribution && !linkable;
      if (attributionLink.hidden === !!linkable) attributionLink.hidden = !linkable;
      if (attributionText.hidden === textOnly) attributionText.hidden = !textOnly;
    }

    async function saveMapKey(clear) {
      const provider = keyProvider.value;
      const meta = credentials.get(provider);
      if (!isLocal || savingKey || !meta || meta.managedByEnv) return;
      const key = clear ? '' : keyInput.value.trim();
      keyInput.value = '';
      if (!clear && !key) {
        setText(keyFeedback, '请输入新密钥');
        keyInput.focus();
        return;
      }
      savingKey = true;
      setText(keyFeedback, clear ? '正在清除' : '正在保存');
      updateKeyDialog();
      try {
        const data = await ctx.api('/api/maps/credentials', { method: 'POST', body: { provider, key } });
        if (!alive) return;
        const layers = new Set();
        for (const source of sources.values()) {
          if (source.credential !== provider) continue;
          layers.add(source.id);
          if (source.overlay) layers.add(source.overlay);
        }
        applyCatalog(data);
        for (const [id, cancel] of loads) if (layers.has(id.split('/')[0])) cancel();
        for (const id of tiles.keys()) if (layers.has(id.split('/')[0])) dropTile(id);
        setText(keyFeedback, clear ? '本地密钥已清除' : '密钥已保存');
      } catch {
        // 服务端错误正文不进入界面或日志，避免回显提交值。
        if (alive) setText(keyFeedback, '更新密钥失败，请重试');
      } finally {
        savingKey = false;
        if (alive) updateKeyDialog();
      }
    }

    // ---------- 数据入口 ----------
    function validGnss(g) {
      return g && Number.isFinite(g.gps_lat) && Number.isFinite(g.gps_lon)
        && (g.gps_fix >= 2) && (g.gps_lat !== 0 || g.gps_lon !== 0)
        && Math.abs(g.gps_lat) <= 85 && Math.abs(g.gps_lon) <= 180;
    }
    // HOME 标记：本会话首个 3D 定位点（与固件判 GNSS 有效的 fix≥3 一致），只用于画标记
    function setHome(lat, lon, fix) {
      if (home || !(fix >= 3)) return;
      home = { lat, lon };
      if (!homeJumped) {
        homeJumped = true;
        view.zoom = 17;
        if (view.follow) { view.lat = lat; view.lon = lon; }
      }
    }
    // 只在该帧是新帧时入轨迹：时间戳 = 帧的服务端时刻，同一帧在多拍里重复出现时时间不前进，被丢弃
    function pushGnss(p) {
      const last = gnssRing.last();
      if (last && p.t <= last.t) return false;
      gnssRing.push(p);
      return true;
    }
    let epoch = displayEpoch(), loading = 0;
    function ingest() {
      if (epoch !== displayEpoch()) {
        epoch = displayEpoch();
        backfillDone = false;
        dirty = true;
        gnssRing.head = gnssRing.len = 0;
        home = lastHdg = lastFrameT = null;
        homeJumped = false;
        pendingGnss.length = 0;
        backfill();
      }

      const att = displayFrame(3);
      if (att && Number.isFinite(att.heading_deg) && !displayStale(3)) lastHdg = att.heading_deg;
      const g = displayFrame(48);
      let changed = false;
      if (validGnss(g) && !displayStale(48)) {
        setHome(g.gps_lat, g.gps_lon, g.gps_fix);
        const p = { t: frameTime(ctx.state, 48), lat: g.gps_lat, lon: g.gps_lon,
          alt: g.gps_alt_m, hdg: lastHdg };
        if (backfillDone) changed = pushGnss(p);
        else if (!pendingGnss.length || p.t > pendingGnss[pendingGnss.length - 1].t) pendingGnss.push(p);
      }
      if (changed && view.follow) {
        const cp = currentPos();
        if (cp) { view.lat = cp.lat; view.lon = cp.lon; }
      }
      // 只在 GNSS 帧更新（读数可能变化）或有新轨迹点时重绘；过期状态由 1 s 定时器刷新
      const ft = g ? frameTime(ctx.state, 48) : null;
      if (changed || ft !== lastFrameT) { lastFrameT = ft; dirty = true; }
    }
    let lastFrameT = null;

    // 当前位置：GNSS 经纬度（与地图同一坐标，不经 NED 换算）
    function currentPos() {
      const lg = gnssRing.last();
      if (lg) return { lat: lg.lat, lon: lg.lon, h: lg.alt, hdg: lg.hdg, t: lg.t };
      return null;
    }

    // 首屏回填：GNSS 通道走 /api/analysis/series（服务端时间戳），/api/history 补 yaw 兜底
    async function backfill() {
      const request = ++loading;
      let series = null, hist = null;
      try {
        const d = await ctx.api('/api/analysis/series?channels='
          + 'gps_lat,gps_lon,gps_alt_m,gps_fix,heading_deg&n=2000');
        if (d.gen != null && epoch != null && epoch !== d.gen) return;
        series = d.series || null;
      } catch (e) { /* 端点不可用则只走实时 */ }
      try {
        const d = await ctx.api('/api/history?n=1200');
        hist = d.history || null;
      } catch (e) { /* 忽略 */ }
      if (!alive || request !== loading) return;
      const near = (arr, t) => {
        if (!arr || !arr.length) return null;
        let lo = 0, hi = arr.length - 1;
        while (lo < hi) {
          const mid = (lo + hi) >> 1;
          if (arr[mid][0] < t) lo = mid + 1; else hi = mid;
        }
        let best = arr[lo];
        if (lo > 0 && Math.abs(arr[lo - 1][0] - t) < Math.abs(best[0] - t)) best = arr[lo - 1];
        return Math.abs(best[0] - t) <= 0.25 ? best[1] : null;
      };
      // history 按 ts 升序：二分找最近行，O(log n)（原线性扫描在 2000×1200 时上百万次比较）
      const histYaw = (t) => {
        if (!hist || !hist.length) return null;
        let lo = 0, hi = hist.length - 1;
        while (lo < hi) {
          const mid = (lo + hi) >> 1;
          if (hist[mid].ts < t) lo = mid + 1; else hi = mid;
        }
        for (const i of [lo, lo - 1]) {
          const row = hist[i];
          if (row && Math.abs(row.ts - t) <= 0.25 && Number.isFinite(row.yaw)) return row.yaw;
        }
        return null;
      };
      if (series) {
        // GNSS 轨迹：以 gps_lat 时间戳为基准
        const lats = series.gps_lat, lons = series.gps_lon;
        if (lats && lats.length) {
          for (const [t, lat] of lats) {
            const lon = near(lons, t);
            const fix = near(series.gps_fix, t);
            if (lon === null || !Number.isFinite(lat) || !(fix >= 2)) continue;
            if (lat === 0 && lon === 0) continue;
            if (Math.abs(lat) > 85 || Math.abs(lon) > 180) continue;
            setHome(lat, lon, fix);
            let hdg = near(series.heading_deg, t);
            if (hdg === null) hdg = histYaw(t);
            pushGnss({ t, lat, lon, alt: near(series.gps_alt_m, t), hdg });
          }
        }
      }
      // 合并回填期间的实时点（两者同为服务端时间，只收晚于回填末尾的）
      for (const p of pendingGnss) pushGnss(p);
      pendingGnss.length = 0;
      backfillDone = true;
      if (view.follow) {
        const cp = currentPos();
        if (cp) { view.lat = cp.lat; view.lon = cp.lon; }
      }
      dirty = true;
    }

    // ---------- 绘制 ----------
    function draw() {
      const { c, w, h, k } = fitCanvas(cv);
      if (w < 20 || h < 20) return;
      const light = ctx.theme() === 'light';
      const z = view.zoom, n = Math.pow(2, z);
      const cx = lon2x(view.lon, z) * 256, cy = lat2y(view.lat, z) * 256;
      const ox = w / 2 - cx, oy = h / 2 - cy;   // 世界像素 → 屏幕偏移
      const sample = displayFrame(48);
      const lastGnss = sample && (Number.isFinite(sample.gps_lat) || Number.isFinite(sample.gps_fix)) ? sample : null;
      const gnssStale = !!lastGnss && displayStale(48);
      markStale(el, gnssStale);

      // 底色先铺满：瓦片失败 / 未加载的区域露出底色而不是黑洞
      c.fillStyle = light ? '#dfe8f2' : '#0a101c';
      c.fillRect(0, 0, w, h);

      const { rendered, waiting } = renderBase(c, { z, cx, cy, w, h, ox, oy }, k);
      if (!rendered) drawGraticule(c, w, h, z, ox, oy, light);
      showBaseStatus(rendered, waiting);

      const cp = currentPos();
      const mpp = 156543.03392 * Math.cos(view.lat * D2R) / n;  // 米/像素

      // 轨迹折线（GNSS 经纬度；按年龄淡出）。按透明度分 ALPHA_BINS 档，每档合并为一条路径描边；
      // 相邻点时间间隔超过 5 s 视为缺口，不连线。
      const ring = gnssRing;
      if (ring.len > 1) {
        const tNew = ring.last().t;
        const bins = Array.from({ length: ALPHA_BINS }, () => new Path2D());
        const used = new Array(ALPHA_BINS).fill(false);
        let prev = null, prevT = 0;
        ring.forEach((pt, i) => {
          const sx = lon2x(pt.lon, z) * 256 + ox, sy = lat2y(pt.lat, z) * 256 + oy;
          if (prev && pt.t - prevT > 5) prev = null;   // 数据缺口：断开
          if (prev) {
            const d = Math.hypot(sx - prev[0], sy - prev[1]);
            if (d >= 0.8 || i === ring.len - 1) {
              const age = Math.max(0, tNew - pt.t);
              const u = Math.max(0, 1 - age / FADE_S);
              const b = Math.min(ALPHA_BINS - 1, Math.floor(u * ALPHA_BINS));
              bins[b].moveTo(prev[0], prev[1]); bins[b].lineTo(sx, sy); used[b] = true;
              prev = [sx, sy]; prevT = pt.t;
            }
          } else { prev = [sx, sy]; prevT = pt.t; }
        });
        c.lineWidth = 2.4; c.lineCap = 'round'; c.lineJoin = 'round';
        for (let b = 0; b < ALPHA_BINS; b++) {
          if (!used[b]) continue;
          const alpha = MIN_ALPHA + (1 - MIN_ALPHA) * (b + 1) / ALPHA_BINS;
          c.strokeStyle = light ? `rgba(14,116,144,${alpha.toFixed(3)})` : `rgba(34,211,238,${alpha.toFixed(3)})`;
          c.stroke(bins[b]);
        }
      }

      // home 标记（⌂ 形：屋顶三角 + 房体）
      if (home) {
        const hx = lon2x(home.lon, z) * 256 + ox, hy = lat2y(home.lat, z) * 256 + oy;
        c.strokeStyle = light ? '#16233a' : '#e9eefb';
        c.fillStyle = light ? 'rgba(255,255,255,.85)' : 'rgba(7,11,20,.85)';
        c.lineWidth = 1.6;
        c.beginPath();
        c.moveTo(hx, hy - 9); c.lineTo(hx + 8, hy - 1); c.lineTo(hx + 5, hy - 1);
        c.lineTo(hx + 5, hy + 7); c.lineTo(hx - 5, hy + 7); c.lineTo(hx - 5, hy - 1);
        c.lineTo(hx - 8, hy - 1); c.closePath();
        c.fill(); c.stroke();
        c.fillStyle = light ? 'rgba(22,35,58,.8)' : 'rgba(233,238,251,.8)';
        c.font = '9.5px "Cascadia Mono",Consolas,monospace';
        c.fillText('HOME', hx + 10, hy + 4);
      }

      // 不画精度圈：gps_sacc 是速度精度（m/s），协议里没有水平位置精度；精度指示看读数条 PDOP

      // 当前位置箭头（航向旋转：北 0 东 90，箭头默认朝北）。航向缺测时画圆点，不假定朝北
      if (cp) {
        const px = lon2x(cp.lon, z) * 256 + ox, py = lat2y(cp.lat, z) * 256 + oy;
        c.save();
        c.translate(px, py);
        if (gnssStale) c.globalAlpha = 0.45;
        c.fillStyle = light ? '#0e7490' : '#22d3ee';
        c.strokeStyle = light ? '#ffffff' : '#070b14';
        c.lineWidth = 1.6;
        c.beginPath();
        if (Number.isFinite(cp.hdg)) {
          c.rotate(cp.hdg * D2R);
          c.moveTo(0, -10); c.lineTo(6.5, 8); c.lineTo(0, 3.6); c.lineTo(-6.5, 8);
          c.closePath();
        } else {
          c.arc(0, 0, 5, 0, Math.PI * 2);
        }
        c.fill(); c.stroke();
        c.restore();
      }

      drawScale(c, w, h, mpp, light);

      // 空态：fix<2 或无 func 48（home 与网格照画）
      const fix = lastGnss && Number.isFinite(lastGnss.gps_fix) ? lastGnss.gps_fix : null;
      const located = fix !== null && fix >= 2 && (lastGnss.gps_lat !== 0 || lastGnss.gps_lon !== 0);
      const noGnss = !lastGnss || !located;
      emptyEl.hidden = !noGnss;
      if (noGnss) {
        // 标题与说明同步：收到了帧但没定位时，标题不能再写「未收到」
        setText(emptyTtl, lastGnss ? 'GNSS 未定位' : '未收到 GNSS 帧（func 48）');
        emptySub.textContent = lastGnss
          ? `已收到帧但无定位（fix=${fix ?? '—'}）· 等待搜星锁定`
          : '等待遥测链路的 GNSS 帧 · 网格与 home 不受影响';
      }

      // 读数条：textContent 增量写；0,0 与 fix<2 时坐标不显示
      setText(q('lat'), located && Number.isFinite(lastGnss.gps_lat) ? lastGnss.gps_lat.toFixed(6) : '—');
      setText(q('lon'), located && Number.isFinite(lastGnss.gps_lon) ? lastGnss.gps_lon.toFixed(6) : '—');
      setText(q('alt'), located ? num(lastGnss.gps_alt_m, 2) + ' m' : '—');
      const fi = fixInfo(fix);
      setText(fixEl, lastGnss ? fi.txt : '未收到');
      const cls = 'map-fix ' + (lastGnss ? fi.cls : 'no');
      if (fixEl.className !== cls) fixEl.className = cls;
      setText(q('acc'), lastGnss && Number.isFinite(lastGnss.gps_pdop) && lastGnss.gps_pdop > 0 ? num(lastGnss.gps_pdop, 1) : '—');
      setText(q('sats'), lastGnss && Number.isFinite(lastGnss.gps_sats) ? String(lastGnss.gps_sats) : '—');
      setText(q('z'), String(z));
    }

    // 离线降级：经纬 graticule（间隔自适应）+度标注
    function drawGraticule(c, w, h, z, ox, oy, light) {
      const n = Math.pow(2, z);
      const spanDeg = 360 * w / (n * 256);
      const step = gratStep(spanDeg);
      const dec = step >= 1 ? 0 : step >= 0.1 ? 1 : step >= 0.01 ? 2 : step >= 0.001 ? 3 : 4;
      const lonL = x2lon((0 - ox) / 256, z), lonR = x2lon((w - ox) / 256, z);
      const latT = y2lat((0 - oy) / 256, z), latB = y2lat((h - oy) / 256, z);
      c.strokeStyle = light ? 'rgba(22,50,90,.26)' : 'rgba(120,150,190,.26)';
      c.fillStyle = light ? 'rgba(22,35,58,.7)' : 'rgba(233,238,251,.65)';
      c.lineWidth = 1;
      c.font = '9.5px "Cascadia Mono",Consolas,monospace';
      let previousLabelEnd = 4;
      for (let lon = Math.ceil(lonL / step) * step; lon <= lonR; lon += step) {
        const x = lon2x(lon, z) * 256 + ox;
        c.beginPath(); c.moveTo(x, 0); c.lineTo(x, h); c.stroke();
        const label = lon.toFixed(dec) + '°';
        const left = x + 3;
        const right = left + c.measureText(label).width;
        if (left >= previousLabelEnd && right <= w - 4) {
          c.fillText(label, left, h - 32);
          previousLabelEnd = right + 7;
        }
      }
      let previousY = h - 31;
      for (let lat = Math.ceil(latB / step) * step; lat <= latT; lat += step) {
        if (Math.abs(lat) > 85) continue;
        const y = lat2y(lat, z) * 256 + oy;
        c.beginPath(); c.moveTo(0, y); c.lineTo(w, y); c.stroke();
        if (y >= 13 && y <= previousY - 13) {
          c.fillText(lat.toFixed(dec) + '°', 4, y - 3);
          previousY = y;
        }
      }
    }

    // 比例尺：挑 1/2/5×10^k 米使像素长度落在 56~150
    function drawScale(c, w, h, mpp, light) {
      let len = 1;
      for (const s of [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000,
        10000, 20000, 50000, 100000, 200000, 500000, 1000000, 2000000, 5000000]) {
        if (s / mpp >= 56) { len = s; break; }
        len = s;
      }
      const px = len / mpp;
      const x = 10, y = h - 12;
      c.strokeStyle = light ? 'rgba(22,35,58,.8)' : 'rgba(233,238,251,.85)';
      c.fillStyle = light ? 'rgba(22,35,58,.8)' : 'rgba(233,238,251,.85)';
      c.lineWidth = 1.6;
      c.beginPath();
      c.moveTo(x, y - 4); c.lineTo(x, y); c.lineTo(x + px, y); c.lineTo(x + px, y - 4);
      c.stroke();
      c.font = '9.5px "Cascadia Mono",Consolas,monospace';
      c.fillText(len >= 1000 ? (len / 1000) + ' km' : len + ' m', x + 3, y - 6);
    }

    // ---------- rAF 循环：与 tick 解耦，hidden 停绘 ----------
    let raf = 0;
    function loop() {
      raf = requestAnimationFrame(loop);
      if (document.hidden || !dirty) return;
      dirty = false;
      try { draw(); } catch (e) { console.error(e); }
    }
    raf = requestAnimationFrame(loop);
    let alive = true;
    // 后台期间 tick 被丢弃：回到前台超过 1 s 时重新回填一次（补拉期间实时点先暂存，完成后按时间序合并）
    let hiddenAt = 0;
    const onVis = () => {
      if (document.hidden) { hiddenAt = performance.now(); return; }
      dirty = true;
      if (hiddenAt && backfillDone && performance.now() - hiddenAt > 1000) {
        backfillDone = false;
        gnssRing.len = 0; gnssRing.head = 0;   // 回填按时间序整段重建，含后台缺口期间的点
        backfill();
      }
      hiddenAt = 0;
    };
    document.addEventListener('visibilitychange', onVis);
    const onOnline = () => {
      // 浏览器恢复联网时立即重试失败项，保留已解码的瓦片。
      for (const tile of tiles.values()) {
        if (tile.retryAt !== undefined) { tile.retryAt = 0; tile.tries = 0; }
      }
      if (catalogState === 'error') loadCatalog();
      dirty = true;
    };
    const onOffline = () => { dirty = true; };
    window.addEventListener('online', onOnline);
    window.addEventListener('offline', onOffline);

    // ---------- 交互 ----------
    const clampZoom = (v) => Math.max(Z_MIN, Math.min(Z_MAX, Math.round(v)));
    // 指针锚点缩放：保持指针下的地理点不动
    function zoomAt(mx, my, dir) {
      const z2 = clampZoom(view.zoom + dir);
      if (z2 === view.zoom) return;
      const { w, h } = { w: cv.clientWidth, h: cv.clientHeight };
      const cx = lon2x(view.lon, view.zoom) * 256, cy = lat2y(view.lat, view.zoom) * 256;
      const wx = (cx - w / 2 + mx) / 256, wy = (cy - h / 2 + my) / 256;
      const lon = x2lon(wx, view.zoom), lat = y2lat(wy, view.zoom);
      const cx2 = lon2x(lon, z2) * 256 + (w / 2 - mx);
      const cy2 = lat2y(lat, z2) * 256 + (h / 2 - my);
      view.zoom = z2;
      view.lon = x2lon(cx2 / 256, z2);
      view.lat = latClamp(y2lat(cy2 / 256, z2));
      dirty = true;
    }
    function setFollow(on) {
      view.follow = on;
      followBtn.classList.toggle('on', on);
      if (on) {
        const cp = currentPos();
        if (cp) { view.lat = cp.lat; view.lon = cp.lon; }
      }
      dirty = true;
    }

    const pointers = new Map();
    let pinchD0 = 0;
    function onDown(ev) {
      if (ev.button !== undefined && ev.button !== 0 && ev.pointerType === 'mouse') return;
      cv.setPointerCapture(ev.pointerId);
      pointers.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
      if (pointers.size === 2) {
        const [a, b] = [...pointers.values()];
        pinchD0 = Math.hypot(a.x - b.x, a.y - b.y) || 1;
      }
      ev.preventDefault();
    }
    function onMove(ev) {
      const prev = pointers.get(ev.pointerId);
      if (!prev) return;
      const z = getUiScale();   // 全局 CSS zoom：指针视觉像素 → 布局 CSS 像素
      const dx = (ev.clientX - prev.x) / z, dy = (ev.clientY - prev.y) / z;
      pointers.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
      if (pointers.size === 1) {
        // 拖拽平移：屏幕像素 → 世界像素 → 经纬度
        const cx = lon2x(view.lon, view.zoom) * 256 - dx;
        const cy = lat2y(view.lat, view.zoom) * 256 - dy;
        view.lon = x2lon(cx / 256, view.zoom);
        view.lat = latClamp(y2lat(cy / 256, view.zoom));
        if (view.follow && (Math.abs(dx) > 1 || Math.abs(dy) > 1)) setFollow(false);
        dirty = true;
      } else if (pointers.size === 2) {
        // 双指捏合：每 1.25× 进一个整数 zoom 档，锚点取两指中点
        const [a, b] = [...pointers.values()];
        const d = Math.hypot(a.x - b.x, a.y - b.y) || 1;
        const ratio = d / pinchD0;
        if (ratio > 1.25 || ratio < 0.8) {
          const rect = cv.getBoundingClientRect();
          const mx = ((a.x + b.x) / 2 - rect.left) / z;
          const my = ((a.y + b.y) / 2 - rect.top) / z;
          zoomAt(mx, my, ratio > 1 ? 1 : -1);
          pinchD0 = d;
        }
      }
    }
    function onUp(ev) {
      pointers.delete(ev.pointerId);
      try { cv.releasePointerCapture(ev.pointerId); } catch (e) { /* 忽略 */ }
    }
    let wheelAcc = 0;
    function onWheel(ev) {
      ev.preventDefault();
      wheelAcc += ev.deltaY;
      const rect = cv.getBoundingClientRect();
      const z = getUiScale();
      const mx = (ev.clientX - rect.left) / z, my = (ev.clientY - rect.top) / z;
      while (wheelAcc >= 100) { zoomAt(mx, my, -1); wheelAcc -= 100; }
      while (wheelAcc <= -100) { zoomAt(mx, my, 1); wheelAcc += 100; }
    }
    function goHome() {
      const cp = currentPos();
      const target = home || (cp ? { lat: cp.lat, lon: cp.lon } : null);
      if (target) {
        view.lat = target.lat; view.lon = target.lon; view.zoom = 17;
      } else {
        view.lat = 0; view.lon = 0; view.zoom = 3;
      }
      setFollow(false);   // 双击回 home 是主动看 home，不再被跟随拉走
      dirty = true;
    }
    cv.addEventListener('pointerdown', onDown);
    cv.addEventListener('pointermove', onMove);
    cv.addEventListener('pointerup', onUp);
    cv.addEventListener('pointercancel', onUp);
    cv.addEventListener('wheel', onWheel, { passive: false });
    cv.addEventListener('dblclick', goHome);

    const bar = el.querySelector('.map-bar');
    const onBar = (ev) => {
      if (ev.target === keysBtn) {
        const credential = sources.get(view.src)?.credential;
        if (credentials.has(credential) && !savingKey) keyProvider.value = credential;
        setText(keyFeedback, '');
        updateKeyDialog();
        keysDialog.showModal();
        return;
      }
      const act = ev.target.closest('[data-act]');
      if (!act) return;
      if (act.dataset.act === 'zin') zoomAt(cv.clientWidth / 2, cv.clientHeight / 2, 1);
      else if (act.dataset.act === 'zout') zoomAt(cv.clientWidth / 2, cv.clientHeight / 2, -1);
      else if (act.dataset.act === 'follow') setFollow(!view.follow);
    };
    const onPreference = (ev) => {
      if (ev.target === sourceSelect) {
        view.src = sourceSelect.value;
        for (const cancel of loads.values()) cancel();
      } else if (ev.target === qualitySelect) {
        view.quality = qualitySelect.value;
        for (const cancel of loads.values()) cancel();
      } else if (ev.target === fallbackCheck) view.fallback = fallbackCheck.checked;
      else if (ev.target === overlayCheck) view.overlay = overlayCheck.checked;
      else return;
      savePreferences();
    };
    const onKeyProvider = () => {
      keyInput.value = '';
      setText(keyFeedback, '');
      updateKeyDialog();
    };
    const onKeyAction = (ev) => {
      if (ev.target.dataset.keyAct === 'close') keysDialog.close();
      if (ev.target === keyClear) saveMapKey(true);
    };
    const onKeySubmit = (ev) => { ev.preventDefault(); saveMapKey(false); };
    const onKeyClose = () => { keyInput.value = ''; };
    bar.addEventListener('click', onBar);
    bar.addEventListener('change', onPreference);
    keyProvider.addEventListener('change', onKeyProvider);
    keysForm.addEventListener('click', onKeyAction);
    keysForm.addEventListener('submit', onKeySubmit);
    keysDialog.addEventListener('close', onKeyClose);

    const ro = new ResizeObserver(() => { dirty = true; });
    ro.observe(stage);
    const onWinResize = () => { dirty = true; };
    window.addEventListener('resize', onWinResize);
    const onTheme = () => { dirty = true; };
    window.addEventListener('theme', onTheme);

    const off = ctx.onTick(ingest);
    // 断链时每秒刷新一次数据过期状态，并让退避到期的瓦片进入请求队列。
    const staleTimer = setInterval(() => { dirty = true; }, 1000);
    updateSourceOptions();
    loadCatalog();
    backfill();
    draw();

    return () => {
      alive = false;
      off();
      clearInterval(staleTimer);
      for (const cancel of loads.values()) cancel();
      tiles.clear();
      keyInput.value = '';
      if (keysDialog.open) keysDialog.close();
      cancelAnimationFrame(raf);
      bar.removeEventListener('click', onBar);
      bar.removeEventListener('change', onPreference);
      keyProvider.removeEventListener('change', onKeyProvider);
      keysForm.removeEventListener('click', onKeyAction);
      keysForm.removeEventListener('submit', onKeySubmit);
      keysDialog.removeEventListener('close', onKeyClose);
      document.removeEventListener('visibilitychange', onVis);
      window.removeEventListener('online', onOnline);
      window.removeEventListener('offline', onOffline);
      ro.disconnect();
      window.removeEventListener('resize', onWinResize);
      window.removeEventListener('theme', onTheme);
      cv.removeEventListener('pointerdown', onDown);
      cv.removeEventListener('pointermove', onMove);
      cv.removeEventListener('pointerup', onUp);
      cv.removeEventListener('pointercancel', onUp);
      cv.removeEventListener('wheel', onWheel);
      cv.removeEventListener('dblclick', goHome);
    };
  },
};
