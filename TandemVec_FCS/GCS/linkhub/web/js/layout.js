/**
 * @file layout.js
 * @module LinkHub/工作台
 * @brief 布局、面板交互和设备档位存档。
 * @details 按当前屏形加载预设，通过本地存储和服务端同步保存改动。
 * @frame N/A
 * @units 网格跨度、基准尺寸和 CSS 像素。
 */
// 工作台布局：细网格上的自由面板。
// - 拖标题栏移动（鼠标拖标题任意处，触屏拖左侧抓手）
// - 拖右边缘 / 下边缘 / 右下角缩放，宽高各自独立，比例随意
// - ✕ 隐藏面板；「面板」菜单里按需重新启用，也能关掉顶栏控件
// - 布局按页面存在 localStorage，换屏幕后按比例换算
//
// 尺寸用「基准单位」存：w ∈ (0,12]，12 = 整行宽；h 以 132px 为 1。
// 显示时按当前屏幕的列数 / 行高换算成网格跨度，所以同一个布局在
// 桌面、平板、手机上按可用宽度重新排布。

import { esc, toast, api, state, onTick, currentTheme, toggleUiPref, readUiPrefs,
  getUiScale, displayProfile, openExternal, requestResize, writeBlocked, serverNow } from './core.js';
import { widgetDef, loadWidget, groupedWidgets } from './registry.js';
import { packCards } from './auto-layout.js';
import { openWorkspaces } from './workspaces.js';
import { screenPlan } from './screen-layout.js';
import { askPiForWidget } from './assistant/panel-bridge.js';

const BASE = 12;          // 宽度基准：12 = 整行
const BASE_ROW = 132;     // 高度基准：1 = 132px
const LEGACY_KEY = page => 'linkhub.layout.' + page;
const KEY = (page, profile = displayProfile()) => LEGACY_KEY(page) + '.' + profile;
const LAYOUT_VERSION = 5;   // 5：默认布局按屏形精简 + 按屏高自适应铺满
// 存档迁移链：键为旧版本号，函数把该版本的条目转成下一版本（返回 null 表示无法迁移）。
// 升级 LAYOUT_VERSION 时在这里补一条 `旧版本: items => 新条目`，用户的自定义布局即可保留。
// 没有迁移函数的旧版本不静默丢弃：原记录备份到「键 + .bak」，回到预设并提示一次。
const MIGRATIONS = {};
function migrate(rec) {
  let v = rec.v, items = rec.items;
  while (v < LAYOUT_VERSION && MIGRATIONS[v] && Array.isArray(items)) {
    items = MIGRATIONS[v](items);
    v += 1;
  }
  return v === LAYOUT_VERSION && Array.isArray(items) ? items : null;
}
let migrationNotified = false;
function backupStale(key, raw) {
  try { localStorage.setItem(key + '.bak', raw); localStorage.removeItem(key); } catch { /* 存储不可用 */ }
  if (migrationNotified) return;
  migrationNotified = true;
  toast('旧版布局存档已备份并回到默认布局');
}
const automatic = new WeakSet();
const planned = new WeakSet();
// 文本和表单按实际内容定高。画布、示波器和滚动控制台保留明确的绘图区。
const contentSized = new Set(['flightstate', 'gnss', 'position', 'power', 'actuator', 'rc',
  'link', 'record', 'device', 'calib', 'stats', 'params', 'modules', 'wiring', 'raw',
  'funcs', 'alarm', 'mavlink']);

// 当前网格档位（列数）：桌面存档与平板存档不能互相套用，否则面板会被挤成一团
// 保留旧存档的屏宽分档；实际渲染的轨道密度可独立调整。
const COLS = () => window.innerWidth >= 1200 ? 72 : window.innerWidth >= 820 ? 48 : window.innerWidth >= 600 ? 24 : 12;

// 面板的最小高度（132px 为 1）：压缩时不能低于这个值，否则内容被裁。
// 数值来自实测——各面板内容塞满时实际需要的高度。
const MIN_H = {
  pfd: 1.85, attitude: 2.15, flightstate: 2.2, position: 1.5, gnss: 1.4,
  power: 1.25, trend: 2.8, actuator: 2.2, link: 1.8, funcs: 1.7, imu: 2.45,
  rc: 1.5, target: 1.7, velvec: 1.5, params: 2.6, calib: 2.2, spectrum: 2,
  stats: 1.5, record: 2, dbg: 2.2, flash: 1.8, hex: 1.5, device: 1.5,
  modules: 2, wiring: 1.5, raw: 1.5, alarm: 1.5, trail3d: 2.0, map: 1.8,
};

const AUTO_MIN_WIDTH = {
  pfd: 290, attitude: 300, trend: 340, imu: 270, params: 440, modules: 390,
  spectrum: 305, step: 305, trail3d: 295, map: 275, dbg: 325,
};
const AUTO_ROW = 6;
// 绘图区宽高比及高度区间，卡片标题和工具条另按当前宽度实测。
const PLOT = {
  pfd: ['canvas', 1.8, 140, 260], attitude: ['.att3d', 2.6, 105, 225],
  trend: ['.flight-stage,.scope-stage', 2.6, 170, 420], trail3d: ['.t3d-stage', 2.6, 115, 310],
  map: ['.map-stage', 2.6, 108, 300], velvec: ['canvas', 2.6, 78, 150],
};

export function gridFor(width) {
  // 每轨约 2 CSS px。列数取 12 的倍数，常用的等分布局能精确贴齐。
  const cols = Math.max(12, Math.min(960, Math.round(width / 24) * 12));
  return { cols, rowH: 2 };
}
function spanCols(w, cols) {
  return Math.max(1, Math.min(cols, Math.round(w / BASE * cols)));
}
function spanRows(h, rowH) {
  // 上限跟着行高走：最高 6 个基准单位（792px），行高越细跨度数越大
  const max = Math.ceil(6 * BASE_ROW / rowH) + 2;
  return Math.max(3, Math.min(max, Math.round(h * BASE_ROW / rowH)));
}
function applySpan(card, item, g) {
  if (!item) return;
  card.style.gridColumn = `span ${spanCols(item.w, g.cols)}`;
  card.style.gridRow = `span ${spanRows(item.h, g.rowH)}`;
}

// 面板主次：一级 = 飞行时最常看的，描边提亮、标题加色点；
// 三级 = 诊断 / 辅助信息，整体压暗；没列出的按二级。
const TIER = {
  pfd: 1, attitude: 1, flightstate: 1,
  gnss: 3, link: 3, funcs: 3, alarm: 3, hex: 3, device: 3, wiring: 3, raw: 3,
};

// 主图、中图与读数列复用相同宽度，后续卡片可紧贴上一张的底边。
export const DEFAULT_LAYOUTS = {
  overview: [
    ['pfd', 5, 2.35], ['attitude', 4, 2.35], ['flightstate', 3, 1.6],
    ['gnss', 3, 1.4], ['position', 5, 1.5], ['power', 4, 1.4],
    ['actuator', 3, 1.6], ['trail3d', 5, 2.5], ['map', 4, 2.5],
  ],
  telemetry: [
    ['trend', 7, 3.2], ['imu', 5, 3.2],
    ['trail3d', 4, 2.9], ['rc', 4, 2.1], ['velvec', 4, 2.1],
    ['funcs', 4, 2.1], ['map', 12, 2.65],
  ],
  params: [['params', 8, 5], ['link', 4, 2]],
  calib: [['calib', 8, 5.2], ['device', 4, 1.5], ['imu', 4, 3.7]],
  analysis: [['spectrum', 7, 3], ['step', 5, 3], ['stats', 12, 1.6]],
  record: [['record', 6, 3.4], ['trend', 6, 3.4], ['link', 6, 2]],
  diag: [['dbg', 7, 2.65], ['device', 5, 1.5], ['flash', 5, 1.8], ['hex', 7, 1.8]],
  settings: [['modules', 7, 3.6], ['wiring', 5, 2.6], ['link', 5, 2], ['raw', 7, 2.1]],
};

// 横屏把主要仪表并排，次行给快速读数；轨迹与地图保持成对。
const PAD_LANDSCAPE_LAYOUTS = {
  ...DEFAULT_LAYOUTS,
  overview: [
    ['pfd', 5, 2.25], ['attitude', 4, 2.25], ['flightstate', 3, 1.5],
    ['gnss', 3, 1.4], ['position', 5, 1.55], ['power', 4, 1.55],
    ['trail3d', 5, 2.4], ['map', 7, 2.4],
  ],
  telemetry: [['trend', 7, 2.9], ['imu', 5, 2.9], ['funcs', 4, 1.9], ['velvec', 4, 1.9], ['rc', 4, 1.9]],
  params: [['params', 12, 3.8], ['link', 12, 1.8]],
};
// 竖屏为主要图表保留整行；状态、定位与电源两两组成读数区。
const PAD_PORTRAIT_LAYOUTS = {
  overview: [
    ['pfd', 12, 2.1], ['attitude', 7, 2.5], ['flightstate', 5, 2.5],
    ['position', 7, 1.5], ['power', 5, 1.5], ['gnss', 5, 1.8], ['map', 7, 1.8],
  ],
  telemetry: [['trend', 12, 2.95], ['imu', 7, 2.55], ['velvec', 5, 2.55], ['funcs', 5, 2], ['rc', 7, 2]],
  params: [['params', 12, 4], ['link', 12, 1.8]],
  calib: [['calib', 12, 6], ['device', 12, 1.8]],
  analysis: [['spectrum', 12, 2.8], ['step', 7, 2.3], ['stats', 5, 2.3]],
  record: [['record', 12, 2], ['trend', 12, 2.85], ['link', 12, 1.8]],
  diag: [['dbg', 12, 2.8], ['hex', 7, 2], ['device', 5, 2], ['flash', 12, 2]],
  settings: [['modules', 12, 3.2], ['wiring', 12, 2.4], ['link', 6, 2], ['raw', 6, 2]],
};

// 手机（宽 < 600，6 列 × 24px）：单列，首屏只放最要紧的两个。
const PHONE_LAYOUTS = {
  overview: [['pfd', 12, 2.2], ['flightstate', 12, 2.6]],
  telemetry: [['trend', 12, 3.25]],
  params: [['params', 12, 3.2]],
  record: [['record', 12, 3.4], ['trend', 12, 3.1]],
  diag: [['dbg', 12, 3]],
};
const WIDE_PHONE_LAYOUTS = {
  ...PHONE_LAYOUTS,
  overview: [['pfd',6,2.6],['attitude',6,2.6],['flightstate',12,1.5]],
  telemetry: [['trend',7,2.5],['imu',5,2.5]],
};

// 按屏幕宽度把面板排成行（跟网格排布规则一致，用于估算总高）
function packRows(items, cols) {
  const rows = [];
  let cur = [], used = 0;
  for (const it of items) {
    const c = spanCols(it.w, cols);
    if (used + c > cols && cur.length) { rows.push(cur); cur = []; used = 0; }
    cur.push(it); used += c;
  }
  if (cur.length) rows.push(cur);
  return rows;
}

/**
 * @brief 根据可用高度压缩默认画布，表单和读数在挂载后按内容测高。
 */
function fitToScreen(items, width, height) {
  if (!items.length) return items;
  const g = gridFor(width);
  const rows = packRows(items, g.cols);
  const totalRows = rows.reduce((s, r) => s + Math.max(...r.map((i) => i.h)), 0);
  if (totalRows <= 0) return items;
  // 应用壳里内容区高度固定：直接量它（zoom 后的 CSS 像素，与网格单位同坐标系），
  // 再扣页头/工具条/内边距；顶栏在内容区外，不用另扣
  const contentEl = document.getElementById('content');
  const inner = contentEl ? contentEl.clientHeight
    : height - (document.querySelector('.top')?.offsetHeight || 0);
  const avail = Math.max(240, inner - 18);
  let k = avail / (totalRows * BASE_ROW);
  k = Math.max(0.82, Math.min(1.35, k));
  // 同一行的主图保持相同底边，避免紧密网格把后排卡片塞进单边空出的几行。
  const paired = rows.some(row => row.some(it => it.id === 'trend') && row.some(it => it.id === 'imu'));
  return items.map(it => ({ ...it, h: Math.max(it.h * k, paired && it.id === 'imu' ? MIN_H.trend : MIN_H[it.id] || 1.2) }));
}

/** @brief 量取内容自然高度和卡片自身的内外边距。 */
function naturalHeight(card, host) {
  const body = getComputedStyle(card.querySelector('.bd'));
  const gutter = parseFloat(getComputedStyle(card).marginBottom);
  const inset = parseFloat(body.paddingTop) + parseFloat(body.paddingBottom);
  return Math.ceil(host.offsetHeight + card.querySelector('.hd').offsetHeight + inset + gutter + 2);
}

function fitHeight(card, host, viewportHeight) {
  // 校准步骤和底部保存状态应能一起看见，长参数表在卡片内滚动。
  const portion = host.querySelector('.mc-panel') ? 0.97 : 0.65;
  return Math.min(naturalHeight(card, host), Math.max(230, viewportHeight * portion));
}

function orderCards(container, items) {
  const mounted = new Map([...container.querySelectorAll(':scope > .widget')]
    .map(card => [card.dataset.id, card]));
  let index = 0;
  for (const item of items) {
    const card = mounted.get(item.id);
    if (!card) continue;
    const next = container.children[index++] || null;
    if (next !== card) container.insertBefore(card, next);
  }
}

function measureSizes(container, cards, grid, width, profile) {
  for (const panel of cards) panel.card.style.gridRow = `span ${Math.ceil(6 * BASE_ROW / grid.rowH)}`;
  for (const span of [3, 4, 5, 6, 7, 8, 9, 10, 12]) {
    if (profile === 'phone' && span < BASE) continue;
    if (profile === 'portrait' && span < 5) continue;
    const measuredWidth = width * span / BASE;
    const candidates = cards.filter(panel => span === BASE || measuredWidth >= panel.minWidth);
    // 先写整批宽度再读几何，避免为每张卡重复触发浏览器布局。
    for (const { card } of candidates) card.style.gridColumn = `span ${spanCols(span, grid.cols)}`;
    for (const panel of candidates) {
      const { card, host } = panel;
      const body = card.querySelector('.bd');
      const title = card.querySelector('.hd h3');
      if (span < BASE && (body.scrollWidth > body.clientWidth + 2 || title.scrollWidth > title.clientWidth + 2)) continue;
      const plot = PLOT[panel.id];
      const stage = plot && card.querySelector(plot[0]);
      let pixels;
      if (host) pixels = fitHeight(card, host, container.clientHeight);
      else if (stage) {
        const [, ratio, min, max] = plot;
        const drawingHeight = Math.max(min, Math.min(max, stage.clientWidth / ratio));
        const chrome = card.offsetHeight - stage.offsetHeight;
        pixels = chrome + drawingHeight + 6;
      } else if (panel.id === 'imu' && card.querySelector('.imu-grid')) {
        const imu = card.querySelector('.imu-grid');
        const columns = getComputedStyle(imu).gridTemplateColumns.split(' ').length;
        const rows = Math.ceil(imu.children.length / columns);
        pixels = card.offsetHeight - imu.offsetHeight + rows * 88 + (rows - 1) * 6 + 6;
      } else pixels = (MIN_H[panel.id] || 1.35) * BASE_ROW;
      const h = Math.ceil(Math.min(6 * BASE_ROW, pixels) / AUTO_ROW);
      const extraWidth = Math.max(0, measuredWidth / panel.preferredWidth - 1);
      const narrow = Math.max(0, 1 - measuredWidth / panel.preferredWidth);
      const penalty = Math.min(115, 22 * extraWidth ** 2) + 22 * narrow ** 2;
      panel.sizes.push({ w: span, h, penalty });
    }
  }
}

/** @brief 按当前工作区宽高重排已挂载卡片，保留面板状态与存档中暂未挂载的条目。 */
function arrangeVisible(container, items, applyGrid, profile, defaultsOnly=false) {
  const visible = new Map([...container.querySelectorAll(':scope > .widget')]
    .map(card => [card.dataset.id, card]));
  const css = getComputedStyle(container);
  const padding = (a, b) => parseFloat(css[a]) + parseFloat(css[b]);
  const width = Math.max(1, container.clientWidth - padding('paddingLeft', 'paddingRight'));
  const height = Math.max(1, container.clientHeight - padding('paddingTop', 'paddingBottom'));
  const cards = items.filter(it => visible.has(it.id)).map(it => {
    const def = widgetDef(it.id);
    const card = visible.get(it.id);
    const host = card.querySelector('.intrinsic-content');
    const minWidth = AUTO_MIN_WIDTH[it.id] || 205 + Math.max(0, def.w - 3) * 16;
    return { id: it.id, card, host, minWidth, preferredWidth: minWidth * (host ? 1.05 : 1.2),
      orderWeight: TIER[it.id] === 1 ? 28 : 5, sizes: [] };
  });
  const grid = gridFor(container.clientWidth);
  const plan = screenPlan(cards,width,height,profile,
    (card,w)=>{card.style.gridColumn=`span ${spanCols(w,grid.cols)}`;},
    (card,host)=>fitHeight(card,host,height)+2);
  if (plan) planned.add(items);
  else {
    planned.delete(items);
    if (defaultsOnly) { applyGrid(); return; }
    measureSizes(container, cards, grid, width, profile);
  }
  const arranged = plan || packCards(cards, BASE, AUTO_ROW, height);
  const byId = new Map(items.map(it => [it.id, it]));
  const ordered = arranged.map(({ id, w, h }) => {
    const it = byId.get(id);
    it.w = w;
    it.h = h * (plan ? 1 : AUTO_ROW) / BASE_ROW;
    it.fit = !plan && contentSized.has(id) || undefined;
    return it;
  });
  items.splice(0, items.length, ...ordered, ...items.filter(it => !visible.has(it.id)));
  orderCards(container, items);
  applyGrid();
}

function defaultsFor(page, width, height) {
  const profile = displayProfile();
  const table = profile === 'desktop' ? DEFAULT_LAYOUTS : profile === 'landscape'
    ? PAD_LANDSCAPE_LAYOUTS : profile === 'portrait' ? PAD_PORTRAIT_LAYOUTS : profile === 'phoneWide' ? WIDE_PHONE_LAYOUTS : PHONE_LAYOUTS;
  const rows = table[page] || PAD_PORTRAIT_LAYOUTS[page] || [];
  const items = rows.map(([id, widthUnits, h]) => ({ id, w: profile === 'phone' ? 12 : widthUnits, h }));
  return fitToScreen(items, width, height);
}

function savedLayout(page) {
  try {
    let raw = localStorage.getItem(KEY(page));
    if (raw === null) {
      const legacy = localStorage.getItem(LEGACY_KEY(page));
      if (legacy) {
        const rec = JSON.parse(legacy);
        if (rec.cols === undefined || rec.cols === COLS()) {
          localStorage.setItem(KEY(page), legacy);
          localStorage.removeItem(LEGACY_KEY(page));
          raw = legacy;
        }
      }
    }
    const rec = JSON.parse(raw);
    if (!rec || !Array.isArray(rec.items)) return null;   // 'null' 表示用户恢复了默认
    const items = Number.isFinite(rec.v) ? migrate(rec) : null;
    if (items === null) {
      backupStale(KEY(page), raw);
      return null;
    }
    if (rec.v !== LAYOUT_VERSION) {
      localStorage.setItem(KEY(page), JSON.stringify({ ...rec, v: LAYOUT_VERSION, items }));
    }
    return items.filter(it => it && widgetDef(it.id) && Number.isFinite(it.w) && Number.isFinite(it.h));
  } catch { /* 损坏或缺失的存档使用预设 */ }
  return null;
}

// 本地存档带 ts（服务端时钟秒），与服务端存档比较新旧；items 为 null 表示「恢复默认」
function persistLayout(page, items, requireLocal = false) {
  const record = { v: LAYOUT_VERSION, items, ts: serverNow() };
  try { localStorage.setItem(KEY(page), JSON.stringify(record)); }
  catch { if (requireLocal) return false; }
  pushLayout(page, items);
  return true;
}
function save(page, items) {
  automatic.delete(items);
  planned.delete(items);
  for (const item of items) delete item.flow;
  persistLayout(page, items);
}

const pendingLayouts = new Map();   // key -> { timer, body }
function sendLayout(body, keepalive = false) {
  // 缺配对码时后台写入暂停，免得每次拖动都收到 403；填码后下一次改动照常同步
  if (writeBlocked()) return;
  api('/api/layout', { method: 'POST', body, keepalive })
    .catch((err) => { if (!err.needCode) toast('布局同步失败 · ' + err.message, 'err'); });
}
export function pushLayout(page, items) {
  const key = page + '.' + displayProfile();
  const body = { page: key, v: items === null ? 0 : LAYOUT_VERSION,
    items: items?.map(it => ({ ...it })) ?? [] };
  // 以页和屏形分别排队，序列化时即固定内容，避免旋屏后把旧存档写到新档位。
  clearTimeout(pendingLayouts.get(key)?.timer);
  pendingLayouts.set(key, { body, timer: setTimeout(() => {
    pendingLayouts.delete(key);
    sendLayout(body);
  }, 600) });
}
// 窗口关闭或切到后台时立即发出排队中的布局，keepalive 保证页面卸载后请求仍能送达
window.addEventListener('pagehide', () => {
  for (const [key, { timer, body }] of pendingLayouts) {
    clearTimeout(timer);
    pendingLayouts.delete(key);
    sendLayout(body, true);
  }
});
function localTs(storageKey) {
  try { return Number(JSON.parse(localStorage.getItem(storageKey))?.ts) || 0; } catch { return 0; }
}
export async function pullLayouts() {
  let d;
  try { d = await api('/api/layout'); } catch { return; /* 离线时使用本地布局 */ }
  for (const [key, rec] of Object.entries(d.layouts || {})) {
    // 每个键单独处理：某一条写入失败（如超出存储配额）不影响其他页面
    try {
      if (!Array.isArray(rec?.items) || (rec.v !== LAYOUT_VERSION && rec.v !== 0)) continue;
      const [name, bucket] = key.split('@');
      const [page, profile] = name.split('.');
      if (!profile) {
        if (Number(bucket || rec.cols) === COLS() && !localStorage.getItem(LEGACY_KEY(page)) && !localStorage.getItem(KEY(page))) {
          localStorage.setItem(LEGACY_KEY(page), JSON.stringify(rec));
        }
        continue;
      }
      if (!['desktop','landscape','portrait','phone','phoneWide'].includes(profile)) continue;
      const storageKey = KEY(page, profile);
      // 本地缺失或服务端更新时采用服务端存档；同一页在别的设备上改过也能同步过来
      if (localStorage.getItem(storageKey) !== null && !(Number(rec.ts) > localTs(storageKey))) continue;
      const next = rec.v === 0 ? { v: LAYOUT_VERSION, items: null, ts: rec.ts } : { v: rec.v, items: rec.items, ts: rec.ts };
      localStorage.setItem(storageKey, JSON.stringify(next));
    } catch { /* 跳过这一条 */ }
  }
}

export function resetLayout(page) {
  persistLayout(page, null);
}

// 每个容器当前这版的卸载函数：重复渲染或切页时先把上一版清干净
const active = new WeakMap();
function teardown(container) {
  const fn = active.get(container);
  if (fn) fn();
}

// ---------- 渲染 ----------
export async function renderWorkbench(container, page, opts = {}) {
  teardown(container);
  const widthOf = () => container.clientWidth || window.innerWidth;
  const heightOf = () => container.clientHeight || window.innerHeight / getUiScale();
  let profile = displayProfile();
  const saved = savedLayout(page);
  const items = saved ?? defaultsFor(page, widthOf(), heightOf());
  if (saved === null) automatic.add(items);
  container.classList.add('workbench');

  const applyGrid = () => {
    const w = widthOf();
    const g = gridFor(w);
    container.style.gridTemplateColumns = `repeat(${g.cols}, minmax(0, 1fr))`;
    container.style.gridAutoRows = `${g.rowH}px`;
    container.querySelectorAll('.widget').forEach((card) => {
      applySpan(card, items.find((x) => x.id === card.dataset.id), g);
    });
    container.querySelectorAll('.widget').forEach(card => card._fitContent?.());
  };

  container.replaceChildren();
  container.setAttribute('aria-label', opts.title || page);
  const tools = document.getElementById('workbenchTools');
  const lockButton = tools.querySelector('[data-act=lock]');
  const arrangeButton = tools.querySelector('[data-act=arrange]');
  const menuButton = tools.querySelector('[data-act=menu]');
  const workspaceButton = tools.querySelector('#workspaceOpen');
  let menu, workspace;
  let done = false;
  let ready = false;
  const updateLock = () => {
    const locked = document.body.classList.contains('ui-layout-locked');
    lockButton.textContent = locked ? '布局已锁定' : '锁定布局';
    lockButton.setAttribute('aria-pressed', String(locked));
    lockButton.title = locked ? '解锁后可移动或调整面板' : '锁定面板位置、尺寸和侧栏宽度';
    arrangeButton.disabled = locked || !ready;
    menuButton.disabled = !ready;
    if (workspaceButton) workspaceButton.disabled = !ready;
  };
  updateLock();
  const closeMenu = () => { menu?.close(); workspace?.close(); };

  // 屏形切换和收藏恢复共用替换逻辑。保留共有面板的 DOM、订阅与拖动闭包引用的条目。
  const replaceItems = (updated, isDefault) => {
    planned.delete(items);
    if (isDefault) automatic.add(items); else automatic.delete(items);
    const kept = new Map(items.map(it => [it.id, it]));
    const cards = new Map([...container.querySelectorAll(':scope > .widget')].map(card => [card.dataset.id, card]));
    items.splice(0, items.length, ...updated.map(it => Object.assign(kept.get(it.id) || {}, it, { fit: it.fit, flow: it.flow })));
    for (const it of items) {
      if (!cards.delete(it.id)) mountItem(container, page, items, it).then(()=>{
        if(!done && items.includes(it)){lastSize='';onWinResize();}
      });
    }
    for (const card of cards.values()) {
      card._abortDrag?.();
      try { card._cleanup?.(); } catch (e) { console.error(e); }
      card.remove();
    }
    orderCards(container, items);
    container.scrollTop = 0;
  };
  const blocked = () => {
    if (done || profile !== displayProfile()) return '页面或屏形已变化，请重新打开工作区。';
    if (container.classList.contains('comparing')) return '退出专注对照后可切换布局。';
    if (document.body.classList.contains('ui-layout-locked')) return '解锁布局后可切换工作区。';
    if (container.querySelector('.resizing,.dragging')) return '请先完成面板调整。';
    return '';
  };
  const applyWorkspace = (next, name) => {
    if (!next.some(it => {
      const def = widgetDef(it.id);
      return def && (!def.need || state.modules.includes(def.need));
    })) return '此工作区没有可用面板，请先启用对应模块。';
    const previous = items.map(it => ({ ...it }));
    const wasDefault = automatic.has(items), previousProfile = profile;
    const failure = '无法写入本机存储，当前布局未改变。';
    if (!persistLayout(page, next, true)) return failure;
    replaceItems(next, false);
    applyGrid();
    const applied = JSON.stringify(items);
    if (document.getElementById('side').classList.contains('open')) document.getElementById('sideClose').click();
    toast(`已切换到「${name}」`, '', { label: '撤销', fn: () => {
      if (done || previousProfile !== profile || JSON.stringify(items) !== applied) {
        toast('布局已变化，无法撤销此次切换');
        return;
      }
      const reason = blocked();
      if (reason) { toast(reason); return; }
      if (!persistLayout(page, wasDefault ? null : previous, true)) { toast(failure, 'err'); return; }
      replaceItems(previous, wasDefault);
      relayout();
    } });
  };
  const showWorkspaces = () => {
    if (!ready || workspace?.open) return;
    workspace = openWorkspaces({ page, title: opts.title || page, profile, version: LAYOUT_VERSION,
      items, blocked, apply: applyWorkspace, addPanels: () => menuButton.click() });
  };
  workspaceButton?.addEventListener('click', showWorkspaces);

  const onToolClick = (ev) => {
    const b = ev.target.closest('button[data-act]');
    if (!b) return;
    if (b.dataset.act === 'lock') {
      toggleUiPref('layoutLocked');
      updateLock();
    } else if (b.dataset.act === 'menu') {
      if (!menu?.open) menu = openMenu(container, page, items, opts);
    } else if (b.dataset.act === 'arrange') {
      if (!ready || blocked()) return;
      if (!container.querySelector(':scope > .widget')) {
        toast('请先在「面板」中选择要显示的面板');
        return;
      }
      closeMenu();
      const previous = items.map(it => ({ ...it }));
      const previousProfile = profile;
      const wasDefault = automatic.delete(items);
      arrangeVisible(container, items, applyGrid, profile);
      for (const item of items) item.flow = true;
      persistLayout(page, items);
      const arranged = JSON.stringify(items);
      container.scrollTop = 0;
      if (document.getElementById('side').classList.contains('open')) document.getElementById('sideClose').click();
      toast('已自动排列当前面板', '', {
        label: '撤销',
        fn: () => {
          if (done || profile !== previousProfile || JSON.stringify(items) !== arranged
              || document.body.classList.contains('ui-layout-locked')) return;
          const byId = new Map(items.map(it => [it.id, it]));
          items.splice(0, items.length, ...previous.map(it => Object.assign(byId.get(it.id), it, { fit: it.fit, flow: it.flow })));
          orderCards(container, items);
          if (wasDefault) {
            resetLayout(page);
            automatic.add(items);
          } else persistLayout(page, items);
          planned.delete(items);
          relayout();
        },
      });
    }
  };
  tools.addEventListener('click', onToolClick);

  // 同一帧内的多次 resize（缩放、全屏、侧栏、拖动结束）合并成一次重排
  let resizeFrame = 0;
  const onWinResize = () => {
    if (resizeFrame) return;
    resizeFrame = requestAnimationFrame(() => { resizeFrame = 0; relayout(); });
  };
  let lastSize='';
  const relayout = () => {
    if (done || container.classList.contains('comparing') || container.querySelector('.resizing,.dragging')) return;
    const next = displayProfile();
    const changed = next !== profile;
    if (changed) {
      profile = next;
      // 只有换了屏形（旋屏、跨设备档位）才关菜单；地址栏收起、软键盘弹出不打断操作
      closeMenu();
      const saved = savedLayout(page);
      replaceItems(saved ?? defaultsFor(page, widthOf(), heightOf()), saved === null);
    } else if (automatic.has(items) && (!document.body.classList.contains('ui-layout-locked') || !lastSize)) {
      const preset = defaultsFor(page, widthOf(), heightOf());
      for (const it of items) {
        const match = preset.find(other => other.id === it.id);
        if (match) Object.assign(it, match);
      }
    }
    const size=`${profile}/${widthOf()}/${heightOf()}`;
    const follow = items.length && items.every(it=>it.flow===true) && !document.body.classList.contains('ui-layout-locked');
    if ((automatic.has(items) && (!document.body.classList.contains('ui-layout-locked') || !lastSize || changed)) || (follow && (size!==lastSize || changed))) {
      arrangeVisible(container,items,applyGrid,profile,automatic.has(items));
    } else applyGrid();
    lastSize=size;
  };
  // 启用模块变化：挂上新满足依赖的面板，卸下失去依赖的面板（停掉它们的轮询）
  // 挂载是异步的：同步进行中又来一次变化时只记一笔，结束后再跑一轮，避免同一面板挂两次
  let modulesBusy = false, modulesAgain = false;
  const onModules = async () => {
    if (done) return;
    if (modulesBusy) { modulesAgain = true; return; }
    modulesBusy = true;
    try {
      do {
        modulesAgain = false;
        await syncModules();
      } while (modulesAgain && !done);
    } finally { modulesBusy = false; }
  };
  const syncModules = async () => {
    const mounted = new Map([...container.querySelectorAll(':scope > .widget')].map(c => [c.dataset.id, c]));
    for (const it of items) {
      const def = widgetDef(it.id);
      const allowed = def && (!def.need || state.modules.includes(def.need));
      const card = mounted.get(it.id);
      if (card && !allowed) {
        card._abortDrag?.();
        try { card._cleanup?.(); } catch (e) { console.error(e); }
        card.remove();
      } else if (!card && allowed) {
        await mountItem(container, page, items, it);
        if (done) return;
      }
    }
    orderCards(container, items);
    lastSize='';
    relayout();
  };
  const areaObserver=new ResizeObserver(onWinResize);
  const onRevealWidget = async (ev) => {
    const detail = ev.detail || {};
    if (done || detail.page !== page || !detail.widget) return;
    const wanted = String(detail.widget);
    let card = container.querySelector(`:scope > .widget[data-id="${CSS.escape(wanted)}"]`);
    if (!card && !done) {
      const def = widgetDef(wanted);
      if (def && (!def.need || state.modules.includes(def.need)) && !items.some(it => it.id === wanted)) {
        await addItem(container, page, items, { id: wanted, w: displayProfile() === 'phone' ? BASE : def.w, h: def.h });
        card = container.querySelector(`:scope > .widget[data-id="${CSS.escape(wanted)}"]`);
      }
    }
    if (!card) return;
    card.scrollIntoView({ behavior: 'smooth', block: 'center' });
    card.classList.add('pi-spotlight');
    setTimeout(() => card.classList.remove('pi-spotlight'), 2200);
  };
  window.addEventListener('linkhub:reveal-widget', onRevealWidget);
  const cleanup = () => {
    if (done) return;
    done = true;
    window.removeEventListener('linkhub:reveal-widget', onRevealWidget);
    active.delete(container);
    tools.removeEventListener('click', onToolClick);
    workspaceButton?.removeEventListener('click', showWorkspaces);
    areaObserver.disconnect();
    closeMenu();
    cancelAnimationFrame(resizeFrame);
    window.removeEventListener('resize', onWinResize);
    window.removeEventListener('linkhub:modules', onModules);
    // 每个面板自己的定时器 / 监听；正在拖动的卡片先中止，清掉 body 上的拖动态和滚屏循环
    container.querySelectorAll('.widget').forEach((c) => {
      c._abortDrag?.();
      if (typeof c._cleanup === 'function') {
        try { c._cleanup(); } catch (e) { console.error(e); }
      }
    });
  };
  active.set(container, cleanup);
  // 首个异步面板加载期间就可能切页。提前交给路由清理，防止旧卡片追加到新页面。
  if (container === document.getElementById('content') && state.view === page) state.viewCleanup = cleanup;
  applyGrid();
  for (const it of items) {
    if (done) break;
    await mountItem(container, page, items, it);
  }
  if (!done) {
    ready = true;
    updateLock();
    // 卡片全部挂载后再注册监听，回调用到的尺寸计算此时已就绪；首次重排同步执行
    window.addEventListener('resize', onWinResize);
    window.addEventListener('linkhub:modules', onModules);
    areaObserver.observe(container);
    relayout();
  }
  return () => teardown(container);
}

// 从布局里移除一个面板（✕ 或菜单取消勾选都走这里）
function removeItem(container, page, items, id, silent = false) {
  const i = items.findIndex((x) => x.id === id);
  if (i < 0) return;
  const [it] = items.splice(i, 1);
  save(page, items);
  const card = container.querySelector(`.widget[data-id="${CSS.escape(id)}"]`);
  if (card) {
    card._abortDrag?.();
    if (typeof card._cleanup === 'function') {
      try { card._cleanup(); } catch (e) { console.error(e); }
    }
    card.remove();
  }
  if (!silent) {
    const previousWorkbench = active.get(container);
    const previousProfile = displayProfile();
    const def = widgetDef(id);
    toast(`已隐藏「${def ? def.name : id}」`, '', {
      label: '撤销',
      fn: () => {
        if (active.get(container) === previousWorkbench && previousProfile === displayProfile()) addItem(container, page, items, it);
      },
    });
  }
}

async function addItem(container, page, items, it) {
  if (items.some((x) => x.id === it.id)) return;
  items.push(it);
  save(page, items);
  await mountItem(container, page, items, it);
  container.querySelector(`.widget[data-id="${CSS.escape(it.id)}"]`)
    ?.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
}

async function mountItem(container, page, items, item) {
  const def = widgetDef(item.id);
  if (!def) return;
  if (def.need && !state.modules.includes(def.need)) return;
  const g = gridFor(container.clientWidth || window.innerWidth);
  // 网格项只当容器，不带 card 类——card 的 overflow:hidden 会把伸到间隙里的
  // 缩放手柄裁掉；圆角、边框、裁切都由内层 .wcard 负责
  const card = document.createElement('section');
  card.className = 'widget';
  if (TIER[item.id]) card.classList.add('tier-' + TIER[item.id]);
  card.dataset.id = item.id;
  applySpan(card, item, g);
  // 结构：网格项（带外边距、放手柄）> 内层卡片（圆角、裁切）> 标题栏 + 内容。
  // 手柄放在卡片之间的间隙里，不挡内容区的滚动条和按钮。
  card.innerHTML = `
    <div class="card wcard">
      <div class="hd">
        <span class="grip" title="拖动移动">⠿</span>
        <h3>${esc(def.name)}</h3>
        <div class="spacer"></div>
        <button class="mini pi-panel-btn" data-pi-widget="${esc(item.id)}" aria-label="让天枢分析${esc(def.name)}" title="让天枢分析此面板">✦</button>
        <button class="mini fs-toggle" data-fullscreen="${esc(def.name)}"
          aria-label="全屏显示${esc(def.name)}" aria-pressed="false" title="全屏显示${esc(def.name)}"></button>
        <button class="mini" data-act="pop" title="弹出独立窗口">⧉</button>
        <button class="mini" data-act="del" title="隐藏（可在「面板」菜单里重新开启）">✕</button>
      </div>
      <div class="bd"></div>
    </div>
    <i class="rz rz-e" data-dir="e" title="拖动调宽"></i>
    <i class="rz rz-s" data-dir="s" title="拖动调高"></i>
    <i tabindex="0" role="button" aria-label="调整面板尺寸，使用方向键微调" class="rz rz-se" data-dir="se" title="拖动吸附对齐 · Alt 自由拉伸 · 方向键微调"></i>`;
  container.appendChild(card);

  const body = card.querySelector('.bd');
  // 内容层自然排版，外层负责限高和滚动。列表、折叠项或设备详情变化后重新量取。
  const natural = contentSized.has(item.id);
  const host = natural ? body.appendChild(document.createElement('div')) : body;
  if (natural) host.className = 'intrinsic-content';
  const ctx = {
    state, api, toast, onTick, theme: currentTheme,
    el: host, page, item,
  };
  try {
    const w = await loadWidget(item.id);
    if (!card.isConnected) return;
    const off = await w.mount(host, ctx);
    // 清理函数记在卡片上：单独移除这个面板时也要调用
    if (typeof off === 'function') {
      if (!card.isConnected) { off(); return; }
      card._cleanup = off;
    }
  } catch (err) {
    console.error(err);
    body.innerHTML = `<div class="alert bad">面板加载失败：${esc(err.message)}</div>`;
  }

  if (natural && card.isConnected) {
    const header = card.querySelector('.hd');
    const fit = () => {
      if (planned.has(items) || (!automatic.has(items) && !item.fit) || !card.isConnected || document.fullscreenElement === card || container.classList.contains('comparing')
          || container.querySelector('.dragging,.resizing')) return;
      // 长列表留在卡片内滚动，避免某个模块独占整个工作台。
      const fitted = fitHeight(card, host, container.clientHeight);
      if (automatic.has(items)) item.h = fitted / BASE_ROW;
      const { rowH } = gridFor(container.clientWidth);
      const step = item.fit ? AUTO_ROW : rowH;
      const span = `span ${Math.ceil(fitted / step) * step / rowH}`;
      if (card.style.gridRow !== span) card.style.gridRow = span;
    };
    card._fitContent = fit;
    const observer = new ResizeObserver(fit);
    observer.observe(host);
    observer.observe(header);
    const off = card._cleanup;
    card._cleanup = () => { observer.disconnect(); off?.(); };
    fit();
  }

  card.querySelector('[data-pi-widget]').addEventListener('click', (ev) => {
    ev.stopPropagation();
    askPiForWidget(page, item.id, def.name, card);
  });
  // 弹出独立窗口
  card.querySelector('[data-act=pop]').addEventListener('click', () => {
    const url = `widget.html?w=${encodeURIComponent(item.id)}`;
    window.open(url, `lh_${item.id}`,
      'width=640,height=520,menubar=no,toolbar=no,location=no,status=no');
  });
  // 隐藏
  card.querySelector('[data-act=del]').addEventListener('click', () => {
    removeItem(container, page, items, item.id);
  });

  enableDrag(card, container, page, items);
  enableResize(card, page, items, item);
  // 触屏长按抓手 / 手柄时不弹系统的「复制 / 查询」菜单，否则会打断拖动
  card.addEventListener('contextmenu', (e) => {
    if (e.target.closest('.grip,.rz')) e.preventDefault();
  });
}

// ---------- 拖动移动（指针事件 + 实时占位） ----------
function enableDrag(card, container, page, items) {
  const hd = card.querySelector('.hd');
  let st = null;

  hd.addEventListener('pointerdown', (ev) => {
    if (container.classList.contains('comparing') || document.body.classList.contains('ui-layout-locked') || document.fullscreenElement === card || ev.target.closest('button,input,select,a')) return;
    // 触屏只从抓手起拖，标题栏其余位置留给页面滚动；触屏起拖阈值放大，防手抖误拖
    const touch = ev.pointerType === 'touch';
    if (touch && !ev.target.closest('.grip')) return;
    if (ev.button !== undefined && ev.button !== 0) return;
    st = { x0: ev.clientX, y0: ev.clientY, active: false, placeholder: null,
      lastPos: '', lx: 0, ly: 0, px: ev.clientX, py: ev.clientY,
      thr: touch ? 9 : 5, raf: 0 };
    try { hd.setPointerCapture(ev.pointerId); } catch (e) { /* 忽略 */ }
    ev.preventDefault();
  });

  // 判定落点：找指针最近的面板，按主导轴决定放在它前面还是后面
  const place = (x, y, force) => {
    // 指针挪动足够远才重新判定，避免占位框挪动引起目标抖动
    if (!force && Math.hypot(x - st.lx, y - st.ly) < 16) return;
    const target = nearestCard(container, x, y, card);
    if (!target) return;
    const tr = target.getBoundingClientRect();
    const rx = x - (tr.left + tr.width / 2);
    const ry = y - (tr.top + tr.height / 2);
    // 竖排时看上下，横排时看左右
    const before = Math.abs(ry) > Math.abs(rx) ? ry < 0 : rx < 0;
    const pos = `${target.dataset.id}:${before ? 'b' : 'a'}`;
    if (pos !== st.lastPos) {
      st.lastPos = pos;
      st.lx = x; st.ly = y;
      if (before) target.before(st.placeholder); else target.after(st.placeholder);
    }
  };

  // 拖到内容区上下边缘自动滚屏：手指不动也会持续滚，长页面上能把面板拖到视口外。
  // 应用壳里只有 #content 是滚动容器（侧栏/顶栏固定），不能滚 window
  const edgeScroll = () => {
    if (!st || !st.active) return;
    const sc = document.getElementById('content');
    const r = sc ? sc.getBoundingClientRect() : { top: 0, bottom: window.innerHeight };
    const m = 84;
    let dv = 0;
    if (st.py > r.bottom - m) dv = Math.min(18, (st.py - (r.bottom - m)) / m * 24);
    else if (st.py < r.top + m) dv = -Math.min(18, (r.top + m - st.py) / m * 24);
    if (dv && sc) {
      sc.scrollBy(0, dv / getUiScale());
      place(st.px, st.py, true);   // 内容滚动了，落点要重新判定
    }
    st.raf = requestAnimationFrame(edgeScroll);
  };

  hd.addEventListener('pointermove', (ev) => {
    if (!st) return;
    st.px = ev.clientX; st.py = ev.clientY;
    const dx = ev.clientX - st.x0, dy = ev.clientY - st.y0;
    if (!st.active) {
      if (Math.hypot(dx, dy) < st.thr) return;
      st.active = true;
      // 占位框占住原位，卡片变成跟手的浮层
      const r = card.getBoundingClientRect();
      st.placeholder = document.createElement('div');
      st.placeholder.className = 'wb-placeholder';
      st.placeholder.style.gridColumn = card.style.gridColumn;
      st.placeholder.style.gridRow = card.style.gridRow;
      card.after(st.placeholder);
      card.classList.add('dragging');
      document.body.classList.add('wb-dragging');
      // 根节点有 CSS zoom：几何读数与指针坐标是缩放后的视口像素，写回 style 前除以比例，
      // 与缩放手柄（enableResize 的 geometry）同一套换算
      const z = getUiScale();
      st.z = z;
      card.style.width = `${r.width / z}px`;
      card.style.height = `${r.height / z}px`;
      card.style.position = 'fixed';
      card.style.left = `${r.left / z}px`;
      card.style.top = `${r.top / z}px`;
      card.style.zIndex = '80';
      card.style.pointerEvents = 'none';
      st.lx = ev.clientX; st.ly = ev.clientY;
      st.raf = requestAnimationFrame(edgeScroll);
    }
    card.style.transform = `translate(${dx / st.z}px, ${dy / st.z}px) scale(1.015)`;
    place(ev.clientX, ev.clientY, false);
  });

  // commit=false：切页或卸载时中止拖动，放回原位、不保存
  const finish = (ev, commit = true) => {
    if (!st) return;
    const s = st;
    st = null;
    cancelAnimationFrame(s.raf);
    if (ev) { try { hd.releasePointerCapture(ev.pointerId); } catch (e) { /* 忽略 */ } }
    if (!s.active) return;
    card.classList.remove('dragging');
    document.body.classList.remove('wb-dragging');
    card.style.cssText = '';
    if (s.placeholder) {
      if (commit) s.placeholder.replaceWith(card);
      else s.placeholder.remove();
    }
    const g = gridFor(container.clientWidth || window.innerWidth);
    applySpan(card, items.find((x) => x.id === card.dataset.id), g);
    if (!commit) return;
    // 数据顺序跟 DOM 走
    const order = [...container.querySelectorAll('.widget')].map((c) => c.dataset.id);
    items.sort((a, b) => order.indexOf(a.id) - order.indexOf(b.id));
    save(page, items);
    requestResize();
  };
  hd.addEventListener('pointerup', (ev) => finish(ev));
  hd.addEventListener('pointercancel', (ev) => finish(ev));
  // 指针捕获被系统收回（切窗、弹出对话框）时同样结束拖动，避免页面卡在拖动态
  hd.addEventListener('lostpointercapture', (ev) => finish(ev));
  card._abortDrag = () => finish(null, false);
}

function nearestCard(container, x, y, self) {
  let best = null, bestD = Infinity;
  container.querySelectorAll('.widget').forEach((c) => {
    if (c === self) return;
    const r = c.getBoundingClientRect();
    if (r.width === 0) return;
    const d = Math.hypot(x - (r.left + r.width / 2), y - (r.top + r.height / 2));
    if (d < bestD) { bestD = d; best = c; }
  });
  return best;
}

// ---------- 拖动缩放（右边缘 / 下边缘 / 右下角，指针事件） ----------
function enableResize(card, page, items, item) {
  card.querySelectorAll('.rz').forEach((handle) => {
    const dir = handle.dataset.dir;
    const container = card.parentElement;
    const locked = () => document.body.classList.contains('ui-layout-locked');
    const gridWidth = () => {
      const css = getComputedStyle(container);
      return container.clientWidth - parseFloat(css.paddingLeft) - parseFloat(css.paddingRight);
    };
    function resize(dx, dy, start, targets, snap) {
      const edge = (pos, guides) => {
        if (!snap) return pos;
        let nearest = pos, distance = 6;
        for (const guide of guides) {
          const delta = Math.abs(guide - pos);
          if (delta < distance) { nearest = guide; distance = delta; }
        }
        return nearest;
      };
      if (dir.includes('e')) {
        const width = start.width + edge(start.right + dx, targets.x) - start.right;
        item.w = Math.max(Math.min(BASE, 140 / start.grid * BASE), Math.min(BASE, width / start.grid * BASE));
      }
      if (dir.includes('s')) {
        const height = start.height + edge(start.bottom + dy, targets.y) - start.bottom;
        delete item.fit;
        item.h = Math.max(0.5, Math.min(6, height / BASE_ROW));
      }
      applySpan(card, item, gridFor(container.clientWidth));
    }
    const geometry = () => {
      const z = getUiScale(), r = card.getBoundingClientRect(), css = getComputedStyle(card);
      return { grid: gridWidth(), right: r.right / z, bottom: r.bottom / z,
        width: r.width / z + parseFloat(css.marginRight), height: r.height / z + parseFloat(css.marginBottom) };
    };
    handle.addEventListener('keydown', (ev) => {
      const step = ev.shiftKey ? 10 : 2;
      const delta = { ArrowRight: [step, 0], ArrowLeft: [-step, 0], ArrowDown: [0, step], ArrowUp: [0, -step] }[ev.key];
      if (!delta || locked()) return;
      ev.preventDefault();
      resize(...delta, geometry(), { x: [], y: [] }, false);
      save(page, items);
      requestResize();
    });
    handle.addEventListener('pointerdown', (ev) => {
      if (locked() || ev.button !== 0 || !ev.isPrimary) return;
      ev.preventDefault();
      ev.stopPropagation();
      const z = getUiScale(), start = geometry();
      const peers = [...container.querySelectorAll('.widget')].filter(other => other !== card)
        .map(other => other.getBoundingClientRect());
      const targets = { x: peers.map(r => r.right / z), y: peers.map(r => r.bottom / z) };
      const left = start.right - start.width;
      for (const fraction of [0.25, 1/3, 0.5, 2/3, 0.75, 1]) targets.x.push(left + fraction * start.grid);
      let moved = false;
      const original = { w: item.w, h: item.h, fit: item.fit };
      handle.setPointerCapture(ev.pointerId);
      card.classList.add('resizing');
      handle.classList.add('on');
      const onMove = e => {
        if (locked() || e.pointerId !== ev.pointerId) return;
        if (!moved && e.clientX === ev.clientX && e.clientY === ev.clientY) return;
        moved = true;
        resize((e.clientX - ev.clientX) / z, (e.clientY - ev.clientY) / z, start, targets, !e.altKey);
      };
      const onUp = e => {
        if (e.pointerId !== ev.pointerId) return;
        handle.removeEventListener('pointermove', onMove);
        for (const event of ['pointerup', 'pointercancel', 'lostpointercapture']) handle.removeEventListener(event, onUp);
        if (e.type === 'pointerup') { onMove(e); if (moved) save(page, items); }
        else { Object.assign(item, original); applySpan(card, item, gridFor(container.clientWidth)); }
        card.classList.remove('resizing');
        handle.classList.remove('on');
        requestResize();
      };
      handle.addEventListener('pointermove', onMove);
      for (const event of ['pointerup', 'pointercancel', 'lostpointercapture']) handle.addEventListener(event, onUp);
    });
  });
}

// ---------- 面板菜单：显示 / 隐藏面板，开关顶栏控件 ----------
const UI_ROWS = [
  { key: 'noLinkctrl', name: '串口 / 波特率 / 探测', tip: '连接后收起' },
  { key: 'noTheme', name: '顶栏主题切换', tip: '侧栏底部仍有' },
  { key: 'noStats', name: '帧率 / 延迟 / 模式', tip: '' },
];

function openMenu(container, page, items, opts) {
  const groups = groupedWidgets(state.modules);
  const have = new Set(items.map((x) => x.id));
  let html = '<div class="wb-mh"><h2 id="panelMenuTitle">面板</h2><button type="button" class="ghost" data-act="close">完成</button></div><div class="wb-menu-body">';
  for (const [g, list] of Object.entries(groups)) {
    html += `<div class="wb-mg">${esc(g)}</div>`;
    for (const d of list) {
      const on = have.has(d.id);
      html += `<label class="wb-mi ${on ? '' : 'off'}">
        <input type="checkbox" data-w="${esc(d.id)}" ${on ? 'checked' : ''}>
        <span>${esc(d.name)}</span></label>`;
    }
  }
  const prefs = readUiPrefs();
  html += '<div class="wb-msep"></div><div class="wb-mg">界面控件</div>';
  for (const r of UI_ROWS) {
    html += `<label class="wb-mi">
      <input type="checkbox" data-ui="${r.key}" ${prefs[r.key] ? '' : 'checked'}>
      <span>${esc(r.name)}</span>${r.tip ? `<small>${esc(r.tip)}</small>` : ''}</label>`;
  }
  html += `<div class="wb-msep"></div>
    <button class="wb-mact" data-act="browser">用系统浏览器打开本页</button>
    <button class="wb-mact" data-act="allwin">全部面板 → 独立窗口</button>
    <button class="wb-mact" data-act="reset">恢复本页默认布局</button>
    </div>`;

  const menu = document.createElement('dialog');
  menu.className = 'wb-menu';
  menu.setAttribute('aria-labelledby', 'panelMenuTitle');
  menu.innerHTML = html;
  document.body.appendChild(menu);
  menu.addEventListener('close', () => menu.remove(), { once: true });
  menu.showModal();

  // 面板勾选：增删当前页的面板；界面控件：开关顶栏控件
  menu.addEventListener('change', async (ev) => {
    const cb = ev.target.closest('input[data-w]');
    if (cb) {
      const id = cb.dataset.w;
      cb.closest('.wb-mi').classList.toggle('off', !cb.checked);
      if (cb.checked) {
        const def = widgetDef(id);
        await addItem(container, page, items, { id, w: displayProfile() === 'phone' ? BASE : def.w, h: def.h });
      } else {
        removeItem(container, page, items, id, true);
      }
      return;
    }
    const ui = ev.target.closest('input[data-ui]');
    if (ui) toggleUiPref(ui.dataset.ui);
  });

  menu.addEventListener('click', (ev) => {
    if (ev.target.closest('button[data-act=close]')) {
      menu.close();
      return;
    }
    if (ev.target.closest('button[data-act=browser]')) {
      openExternal(location.href);
      menu.close();
      return;
    }
    if (ev.target.closest('button[data-act=allwin]')) {
      // 每个面板一个独立窗：浏览器里是可拖出的标签/窗，壳里是独立 WebView 窗。
      // 浏览器的弹窗拦截通常一次点击只放行第一个窗口，按 window.open 的返回值统计实际打开数。
      let opened = 0;
      for (const it of items) {
        const w = window.open(`widget.html?w=${encodeURIComponent(it.id)}`, `lh_${it.id}`,
          'width=560,height=440');
        if (w) opened++;
      }
      const blocked = items.length - opened;
      toast(blocked
        ? `已开 ${opened} 个独立窗口，${blocked} 个被浏览器拦截；请在地址栏允许本站弹出窗口后重试`
        : `已开 ${opened} 个独立窗口`, blocked ? 'err' : '');
      menu.close();
      return;
    }
    if (!ev.target.closest('button[data-act=reset]')) return;
    resetLayout(page);
    menu.close();
    toast('已恢复默认布局');
    renderWorkbench(container, page, opts);
  });

  return menu;
}
