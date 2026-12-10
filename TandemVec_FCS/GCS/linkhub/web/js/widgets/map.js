/**
 * @file map.js
 * @module LinkHub/GNSS 地图
 * @brief 绘制在线瓦片或离线经纬网，显示定位与轨迹。
 * @details 从 GNSS 与相对位移读取坐标，按画布可用宽度放置刻度。
 * @theory N/A
 * @frame 导航字段沿用 MOD-002 §0，地图采用经纬度。
 * @units 经纬度为度，画布位置为 CSS px。
 */
// 面板：GNSS 地图（纯 Canvas slippy map，零依赖，不引 leaflet）。
// 瓦片源：OSM 标准图 https://tile.openstreetmap.org/{z}/{x}/{y}.png，
//   可切 Esri 影像 https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}。
//   遵守 OSM 瓦片政策：并发 ≤4、缓存命中不重复请求、zoom 整数 2..19、只请求可见瓦片。
// 数据源（键名以 GCS/server/anocom.py 解码表为准）：
//   GNSS 帧 func 48：gps_fix / gps_sats / gps_lat / gps_lon / gps_alt_m / gps_sacc / gps_vacc。
//   ★ 解码表没有 hacc 键，精度圈用 gps_sacc（SACC，最接近的水平精度量）。
//   轨迹与 trail3d 同源：func 8 的 rel_n_m / rel_e_m / rel_h_m 环形缓冲，
//   经 home 锚点（首个有效 GNSS 位置）换算经纬度；无 func 8 时退回 GNSS 经纬度轨迹。
// 离线 / 瓦片全失败降级：纯色底 + 经纬 graticule + 比例尺，轨迹与标记照画，顶栏「离线底图」。
// 渲染：rAF 与 tick 解耦、document.hidden 停绘、读数条 setText 增量写、指针坐标除 getUiScale()。

import { num, setText, getUiScale } from '../core.js';
import { fitCanvas } from '../charts.js';

const CAP = 2400;            // 轨迹环形缓冲容量（与 trail3d 一致，≥2000 点）
const FADE_S = 60;           // 轨迹年龄淡出窗口（秒）
const MIN_ALPHA = 0.15;
const MAX_TILES = 480;       // 内存瓦片缓存上限（LRU 淘汰）
const MAX_CONC = 4;          // OSM 政策：并发 ≤4
const Z_MIN = 2, Z_MAX = 19; // zoom 整数范围
const M_PER_DEG = 111320;    // 每纬度米数（地图显示级近似）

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

// fix 文本与配色（语义与 widgets/gnss.js 一致）
function fixInfo(fix) {
  if (fix >= 6) return { txt: fix === 6 ? 'RTK 固定' : 'RTK 浮点', cls: 'rtk' };
  if (fix >= 3) return { txt: fix === 4 ? 'DGPS' : '3D 定位', cls: 'ok' };
  if (fix === 2) return { txt: '2D 定位', cls: 'd2' };
  return { txt: '无定位', cls: 'no' };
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
          <div class="seg map-src">
            <button data-s="osm" class="on" title="OpenStreetMap 标准底图">标准</button>
            <button data-s="esri" title="Esri World_Imagery 影像底图">影像</button>
          </div>
          <div class="map-zoom">
            <button class="mini" data-act="zout" title="缩小（zoom −1）">−</button>
            <b class="map-zval" data-k="z">17</b>
            <button class="mini" data-act="zin" title="放大（zoom +1）">＋</button>
          </div>
          <button class="mini map-follow on" data-act="follow" title="视图跟随当前位置">跟随</button>
          <span class="map-badge" hidden>离线底图</span>
          <div class="spacer"></div>
          <span class="map-hint">拖拽平移 · 双击回 home</span>
        </div>
        <div class="map-stage">
          <canvas class="map-cv"></canvas>
          <div class="map-empty" hidden>
            <b>未收到 GNSS 帧（func 48）</b>
            <small class="map-empty-sub">等待遥测链路的 GNSS 帧</small>
          </div>
        </div>
        <div class="map-read">
          <span>纬度 <b data-k="lat">—</b></span>
          <span>经度 <b data-k="lon">—</b></span>
          <span>海拔 <b data-k="alt">—</b></span>
          <span class="map-fix no" data-k="fix">无定位</span>
          <span>精度 <b data-k="acc">—</b></span>
          <span>卫星 <b data-k="sats">—</b></span>
        </div>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const cv = el.querySelector('.map-cv');
    const stage = el.querySelector('.map-stage');
    const emptyEl = el.querySelector('.map-empty');
    const emptySub = el.querySelector('.map-empty-sub');
    const badge = el.querySelector('.map-badge');
    const followBtn = el.querySelector('[data-act=follow]');
    const srcBtns = [...el.querySelectorAll('.map-src button')];
    const fixEl = q('fix');

    // ---------- 视图与数据状态 ----------
    const view = { lat: 0, lon: 0, zoom: 3, follow: true, src: 'osm' };
    let home = null;            // home 锚点 = 首个有效 GNSS 位置（会话级）
    let homeJumped = false;
    let lastGnss = null;        // 最近一帧 func 48（读数条用，fix=0 也显示星数）
    let lastHdg = null;
    let dirty = true;
    let offline = false;
    const nedRing = new Ring(CAP);    // 与 trail3d 同源：func 8 NED 点
    const gnssRing = new Ring(CAP);   // 兜底：GNSS 经纬度点
    let backfillDone = false;
    const pendingNed = [], pendingGnss = [];

    // ---------- 瓦片引擎：缓存 + 限流 + 失败重试一次 ----------
    const tiles = new Map();    // key -> {img, ok, failed, tries, used}
    let tickCounter = 0;
    const queue = [];
    let active = 0;
    function tileUrl(src, z, x, y) {
      return src === 'esri'
        ? `https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/${z}/${y}/${x}`
        : `https://tile.openstreetmap.org/${z}/${x}/${y}.png`;
    }
    function pump() {
      while (active < MAX_CONC && queue.length) {
        const job = queue.shift();
        const t = job.t;
        if (t.ok || t.failed) continue;   // 缓存命中 / 已重试过：不重复请求
        active++;
        const img = new Image();
        img.crossOrigin = 'anonymous';    // OSM / Esri 均回 CORS *，画布不被污染
        img.onload = () => {
          t.img = img; t.ok = true; active--;
          dirty = true; pump();
        };
        img.onerror = () => {
          active--; t.tries++;
          if (t.tries < 2 && navigator.onLine) queue.push(job);  // 失败重试一次
          else t.failed = true;
          dirty = true; pump();
        };
        img.src = tileUrl(job.src, job.z, job.x, job.y);
      }
    }
    function getTile(src, z, x, y) {
      const key = `${src}/${z}/${x}/${y}`;
      let t = tiles.get(key);
      if (t) { t.used = ++tickCounter; return t; }
      t = { img: null, ok: false, failed: false, tries: 0, used: ++tickCounter };
      tiles.set(key, t);
      if (tiles.size > MAX_TILES) {
        // LRU：淘汰最久未用的（跳过在途请求，避免 onload 写回已淘汰对象）
        let oldestKey = null, oldest = Infinity;
        for (const [k, v] of tiles) {
          if (v.used < oldest && (v.ok || v.failed)) { oldest = v.used; oldestKey = k; }
        }
        if (oldestKey) tiles.delete(oldestKey);
      }
      if (navigator.onLine) { queue.push({ t, src, z, x, y }); pump(); }
      else t.failed = true;
      return t;
    }

    // ---------- 数据入口 ----------
    function validGnss(g) {
      return g && Number.isFinite(g.gps_lat) && Number.isFinite(g.gps_lon)
        && (g.gps_fix >= 2) && (g.gps_lat !== 0 || g.gps_lon !== 0)
        && Math.abs(g.gps_lat) <= 85 && Math.abs(g.gps_lon) <= 180;
    }
    function setHome(lat, lon) {
      if (home) return;
      home = { lat, lon };
      if (!homeJumped) {
        homeJumped = true;
        view.zoom = 17;
        if (view.follow) { view.lat = lat; view.lon = lon; }
      }
    }
    function ingest() {
      const t = ctx.state.tele || {};
      const att = t['3'];
      if (att && Number.isFinite(att.heading_deg)) lastHdg = att.heading_deg;
      const g = t['48'];
      if (g && Number.isFinite(g.gps_fix)) lastGnss = g;
      if (validGnss(g)) {
        setHome(g.gps_lat, g.gps_lon);
        const p = { t: Date.now() / 1000, lat: g.gps_lat, lon: g.gps_lon,
          alt: g.gps_alt_m, hdg: lastHdg };
        if (backfillDone) gnssRing.push(p); else pendingGnss.push(p);
      }
      const pos = t['8'];
      if (pos && Number.isFinite(pos.rel_n_m) && Number.isFinite(pos.rel_e_m)) {
        const p = { t: Date.now() / 1000, n: pos.rel_n_m, e: pos.rel_e_m,
          h: Number.isFinite(pos.rel_h_m) ? pos.rel_h_m : 0, hdg: lastHdg };
        if (backfillDone) nedRing.push(p); else pendingNed.push(p);
      }
      if (view.follow) {
        const cp = currentPos();
        if (cp) { view.lat = cp.lat; view.lon = cp.lon; }
      }
      dirty = true;
    }

    // NED → 经纬度（home 锚点，等距圆柱近似，地图显示级精度足够）
    function ned2lla(n, e) {
      return {
        lat: home.lat + n / M_PER_DEG,
        lon: home.lon + e / (M_PER_DEG * Math.cos(home.lat * D2R)),
      };
    }
    // 当前位置：优先 NED（与 trail3d 同源），无 func 8 时退回 GNSS
    function currentPos() {
      const ln = nedRing.last();
      if (ln && home) {
        const ll = ned2lla(ln.n, ln.e);
        return { lat: ll.lat, lon: ll.lon, h: ln.h, hdg: ln.hdg, t: ln.t };
      }
      const lg = gnssRing.last();
      if (lg) return { lat: lg.lat, lon: lg.lon, h: lg.alt, hdg: lg.hdg, t: lg.t };
      return null;
    }

    // 首屏回填：位置与 GNSS 通道走 /api/analysis/series，/api/history 补 yaw 兜底
    async function backfill() {
      let series = null, hist = null;
      try {
        const d = await ctx.api('/api/analysis/series?channels=rel_n_m,rel_e_m,rel_h_m,'
          + 'gps_lat,gps_lon,gps_alt_m,gps_fix,heading_deg&n=2000');
        series = d.series || null;
      } catch (e) { /* 端点不可用则只走实时 */ }
      try {
        const d = await ctx.api('/api/history?n=1200');
        hist = d.history || null;
      } catch (e) { /* 忽略 */ }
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
      const histYaw = (t) => {
        if (!hist) return null;
        let best = null, bd = 0.25;
        for (const row of hist) {
          const d = Math.abs(row.ts - t);
          if (d <= bd && Number.isFinite(row.yaw)) { bd = d; best = row.yaw; }
        }
        return best;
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
            setHome(lat, lon);
            let hdg = near(series.heading_deg, t);
            if (hdg === null) hdg = histYaw(t);
            gnssRing.push({ t, lat, lon, alt: near(series.gps_alt_m, t), hdg });
          }
        }
        // NED 轨迹：以 rel_n_m 时间戳为基准
        const ns = series.rel_n_m;
        if (ns && ns.length) {
          for (const [t, n] of ns) {
            const e = near(series.rel_e_m, t);
            if (e === null || !Number.isFinite(n)) continue;
            let hdg = near(series.heading_deg, t);
            if (hdg === null) hdg = histYaw(t);
            nedRing.push({ t, n, e, h: near(series.rel_h_m, t) || 0, hdg });
          }
        }
      }
      // 合并回填期间的实时点（只收晚于回填末尾的）
      const lastN = nedRing.len ? nedRing.last().t : -Infinity;
      for (const p of pendingNed) if (p.t > lastN) nedRing.push(p);
      const lastG = gnssRing.len ? gnssRing.last().t : -Infinity;
      for (const p of pendingGnss) if (p.t > lastG) gnssRing.push(p);
      pendingNed.length = 0; pendingGnss.length = 0;
      backfillDone = true;
      if (view.follow) {
        const cp = currentPos();
        if (cp) { view.lat = cp.lat; view.lon = cp.lon; }
      }
      dirty = true;
    }

    // ---------- 绘制 ----------
    function draw() {
      const { c, w, h } = fitCanvas(cv);
      if (w < 20 || h < 20) return;
      const light = ctx.theme() === 'light';
      const z = view.zoom, n = Math.pow(2, z);
      const cx = lon2x(view.lon, z) * 256, cy = lat2y(view.lat, z) * 256;
      const ox = w / 2 - cx, oy = h / 2 - cy;   // 世界像素 → 屏幕偏移

      // 底色先铺满：瓦片失败 / 未加载的区域露出底色而不是黑洞
      c.fillStyle = light ? '#dfe8f2' : '#0a101c';
      c.fillRect(0, 0, w, h);

      // 可见瓦片网格（x 环绕，y 夹在墨卡托范围内）
      const x0 = Math.floor((cx - w / 2) / 256), x1 = Math.floor((cx + w / 2) / 256);
      const y0 = Math.max(0, Math.floor((cy - h / 2) / 256));
      const y1 = Math.min(n - 1, Math.floor((cy + h / 2) / 256));
      let visible = 0, loaded = 0, failed = 0;
      for (let ty = y0; ty <= y1; ty++) {
        for (let tx = x0; tx <= x1; tx++) {
          const wx = ((tx % n) + n) % n;
          const t = getTile(view.src, z, wx, ty);
          visible++;
          if (t.ok) { c.drawImage(t.img, tx * 256 + ox, ty * 256 + oy, 256, 256); loaded++; }
          else if (t.failed) failed++;
        }
      }
      offline = !navigator.onLine || (visible > 0 && loaded === 0 && failed >= visible);
      badge.hidden = !offline;
      if (offline) drawGraticule(c, w, h, z, ox, oy, light);

      const cp = currentPos();
      const mpp = 156543.03392 * Math.cos(view.lat * D2R) / n;  // 米/像素

      // 轨迹折线（NED 优先，与 trail3d 同源；按年龄淡出）
      const useNed = nedRing.len > 1 && home;
      const ring = useNed ? nedRing : gnssRing;
      if (ring.len > 1) {
        const tNew = ring.last().t;
        let prev = null;
        c.lineWidth = 2.4; c.lineCap = 'round'; c.lineJoin = 'round';
        ring.forEach((pt, i) => {
          const ll = useNed ? ned2lla(pt.n, pt.e) : pt;
          const sx = lon2x(ll.lon, z) * 256 + ox, sy = lat2y(ll.lat, z) * 256 + oy;
          if (prev) {
            const d = Math.hypot(sx - prev[0], sy - prev[1]);
            if (d >= 0.8 || i === ring.len - 1) {
              const age = Math.max(0, tNew - pt.t);
              const alpha = MIN_ALPHA + (1 - MIN_ALPHA) * Math.max(0, 1 - age / FADE_S);
              c.strokeStyle = light ? `rgba(14,116,144,${alpha.toFixed(3)})`
                : `rgba(34,211,238,${alpha.toFixed(3)})`;
              c.beginPath(); c.moveTo(prev[0], prev[1]); c.lineTo(sx, sy); c.stroke();
              prev = [sx, sy];
            }
          } else prev = [sx, sy];
        });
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

      // 精度圈（gps_sacc；解码表无 hacc 键）
      if (cp && lastGnss && lastGnss.gps_fix > 0 && Number.isFinite(lastGnss.gps_sacc)
        && lastGnss.gps_sacc > 0) {
        const px = lon2x(cp.lon, z) * 256 + ox, py = lat2y(cp.lat, z) * 256 + oy;
        const r = lastGnss.gps_sacc / mpp;
        if (r > 2 && r < Math.max(w, h) * 2) {
          c.strokeStyle = light ? 'rgba(180,83,9,.65)' : 'rgba(245,158,11,.65)';
          c.fillStyle = light ? 'rgba(180,83,9,.10)' : 'rgba(245,158,11,.10)';
          c.lineWidth = 1.2;
          c.beginPath(); c.arc(px, py, r, 0, Math.PI * 2); c.fill(); c.stroke();
        }
      }

      // 当前位置箭头（航向旋转：北 0 东 90，箭头默认朝北）
      if (cp) {
        const px = lon2x(cp.lon, z) * 256 + ox, py = lat2y(cp.lat, z) * 256 + oy;
        c.save();
        c.translate(px, py);
        c.rotate((Number.isFinite(cp.hdg) ? cp.hdg : 0) * D2R);
        c.fillStyle = light ? '#0e7490' : '#22d3ee';
        c.strokeStyle = light ? '#ffffff' : '#070b14';
        c.lineWidth = 1.6;
        c.beginPath();
        c.moveTo(0, -10); c.lineTo(6.5, 8); c.lineTo(0, 3.6); c.lineTo(-6.5, 8);
        c.closePath(); c.fill(); c.stroke();
        c.restore();
      }

      drawScale(c, w, h, mpp, light);

      // 空态：fix=0 或无 func 48（home 与网格照画）
      const fix = lastGnss ? (lastGnss.gps_fix ?? 0) : 0;
      const noGnss = !lastGnss || fix === 0;
      emptyEl.hidden = !noGnss;
      if (noGnss) {
        emptySub.textContent = lastGnss
          ? `已收到帧但无定位（fix=${fix}）· 等待搜星锁定`
          : '等待遥测链路的 GNSS 帧 · 网格与 home 不受影响';
      }

      // 读数条：textContent 增量写
      setText(q('lat'), lastGnss && Number.isFinite(lastGnss.gps_lat) ? lastGnss.gps_lat.toFixed(6) : '—');
      setText(q('lon'), lastGnss && Number.isFinite(lastGnss.gps_lon) ? lastGnss.gps_lon.toFixed(6) : '—');
      setText(q('alt'), lastGnss ? num(lastGnss.gps_alt_m, 2) + ' m' : '—');
      const fi = fixInfo(fix);
      setText(fixEl, lastGnss ? fi.txt : '无定位');
      fixEl.className = 'map-fix ' + (lastGnss ? fi.cls : 'no');
      setText(q('acc'), lastGnss && Number.isFinite(lastGnss.gps_sacc) ? '±' + num(lastGnss.gps_sacc, 1) + ' m' : '—');
      setText(q('sats'), lastGnss ? String(lastGnss.gps_sats ?? 0) : '—');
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
    const onVis = () => { if (!document.hidden) dirty = true; };
    document.addEventListener('visibilitychange', onVis);
    const onOnline = () => {
      // 恢复在线：清掉失败标记，给瓦片一次重来的机会（缓存命中的不动）
      for (const t of tiles.values()) { if (t.failed) { t.failed = false; t.tries = 0; } }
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

    const onBar = (ev) => {
      const sb = ev.target.closest('.map-src button');
      if (sb) {
        view.src = sb.dataset.s;
        srcBtns.forEach((b) => b.classList.toggle('on', b === sb));
        dirty = true;
        return;
      }
      const act = ev.target.closest('[data-act]');
      if (!act) return;
      if (act.dataset.act === 'zin') zoomAt(cv.clientWidth / 2, cv.clientHeight / 2, 1);
      else if (act.dataset.act === 'zout') zoomAt(cv.clientWidth / 2, cv.clientHeight / 2, -1);
      else if (act.dataset.act === 'follow') setFollow(!view.follow);
    };
    el.querySelector('.map-bar').addEventListener('click', onBar);

    const ro = new ResizeObserver(() => { dirty = true; });
    ro.observe(stage);
    const onWinResize = () => { dirty = true; };
    window.addEventListener('resize', onWinResize);
    const onTheme = () => { dirty = true; };
    window.addEventListener('theme', onTheme);

    const off = ctx.onTick(ingest);
    backfill();
    draw();

    return () => {
      off();
      cancelAnimationFrame(raf);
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
