// 工作台布局：细网格上的自由面板。
// - 拖标题栏移动（鼠标拖标题任意处，触屏拖左侧抓手）
// - 拖右边缘 / 下边缘 / 右下角缩放，宽高各自独立，比例随意
// - ✕ 隐藏面板；「面板」菜单里按需重新启用，也能关掉顶栏控件
// - 布局按页面存在 localStorage，换屏幕后按比例换算
//
// 尺寸用「基准单位」存：w ∈ (0,12]，12 = 整行宽；h 以 132px 为 1。
// 显示时按当前屏幕的列数 / 行高换算成网格跨度，所以同一个布局在
// 桌面、平板、手机上按可用宽度重新排布。

import { esc, toast, api, state, onTick, currentTheme, toggleUiPref,
  getUiScale, setUiScale, openExternal } from './core.js';
import { widgetDef, loadWidget, groupedWidgets } from './registry.js';

const BASE = 12;          // 宽度基准：12 = 整行
const BASE_ROW = 132;     // 高度基准：1 = 132px
const KEY = (page) => `linkhub.layout.${page}`;
const UI_KEY = 'linkhub.ui';
const LAYOUT_VERSION = 5;   // 5：默认布局按屏形精简 + 按屏高自适应铺满

// 当前网格档位（列数）：桌面存档与平板存档不能互相套用，否则面板会被挤成一团
// 保留旧存档的屏宽分档；实际渲染的轨道密度可独立调整。
const COLS = () => window.innerWidth >= 1200 ? 72 : window.innerWidth >= 820 ? 48 : window.innerWidth >= 600 ? 24 : 12;

// 面板的最小高度（132px 为 1）：压缩时不能低于这个值，否则内容被裁。
// 数值来自实测——各面板内容塞满时实际需要的高度。
const MIN_H = {
  pfd: 2.0, attitude: 2.5, flightstate: 2.2, position: 1.5, gnss: 1.4,
  power: 1.25, trend: 2.8, actuator: 2.2, link: 1.8, funcs: 1.7, imu: 2.45,
  rc: 1.5, target: 1.7, velvec: 1.5, params: 2.6, calib: 2.2, spectrum: 2,
  stats: 1.5, record: 2, dbg: 2.2, flash: 1.8, hex: 1.5, device: 1.5,
  modules: 2, wiring: 1.5, raw: 1.5, alarm: 1.5, trail3d: 2.0, map: 1.8,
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

// 桌面（宽 ≥ 1200，36 列 × 30px）。h 以 132px 为 1，可用小数微调高度。
// 三行：主飞行显示器一排 → 关键数字一排（矮）→ 执行器 / 曲线 / 链路一排，
// 1050 高的屏幕一屏看完。
export const DEFAULT_LAYOUTS = {
  overview: [
    ['pfd', 5, 2.65], ['attitude', 4, 2.65], ['flightstate', 3, 2.65],
    ['position', 5, 1.55], ['gnss', 3, 1.55], ['power', 4, 1.55],
    ['actuator', 5, 2.4], ['trail3d', 4, 2.4], ['map', 3, 2.4],
  ],
  telemetry: [
    ['trend', 7, 3.2], ['imu', 5, 3.2],
    ['funcs', 4, 2.1], ['velvec', 4, 2.1], ['rc', 4, 2.1],
    ['trail3d', 6, 2.2], ['map', 6, 2.2],
  ],
  params: [['params', 12, 4.5], ['link', 12, 1.5]],
  calib: [['calib', 8, 3], ['device', 4, 3]],
  analysis: [['spectrum', 7, 3], ['step', 5, 3], ['stats', 12, 1.6]],
  record: [['record', 12, 3.5]],
  diag: [['dbg', 7, 3], ['flash', 5, 3], ['hex', 6, 2], ['device', 6, 2]],
  settings: [['modules', 7, 3.6], ['wiring', 5, 3.6], ['raw', 6, 2.1], ['link', 6, 2.1]],
};

// 平板竖屏（600 ≤ 宽 < 1200，24 列 × 28px）：12 = 全宽、6 = 半宽。
// 三行铺满一屏：主飞行显示器 → 姿态 + 飞行状态 → 位置 + GNSS。
// 执行器和曲线不占首屏，需要时在「面板」菜单里开。
const COMPACT_LAYOUTS = {
  overview: [
    ['pfd', 12, 2.7], ['attitude', 6, 2.7], ['flightstate', 6, 2.7],
    ['position', 6, 1.6], ['gnss', 6, 1.6],
  ],
  telemetry: [['trend', 12, 3.25], ['funcs', 6, 2], ['imu', 6, 2.4]],
  params: [['params', 12, 3.6]],
  calib: [['calib', 12, 2.6]],
  analysis: [['spectrum', 12, 2.6], ['stats', 12, 1.8]],
  record: [['record', 12, 2.6]],
  diag: [['dbg', 12, 2.6], ['hex', 12, 1.8]],
  settings: [['modules', 12, 2.6], ['wiring', 12, 1.8]],
};

// 平板横屏（宽 > 高）：高度最紧张，两行解决——
// 主飞行显示器 + 姿态一行，飞行状态 + 曲线一行。
const LANDSCAPE_LAYOUTS = {
  overview: [
    ['pfd', 7, 2.4], ['attitude', 5, 2.4],
    ['flightstate', 5, 2.6], ['trend', 7, 2.6],
  ],
  telemetry: [['trend', 7, 3.2], ['imu', 5, 3.2]],
  params: [['params', 12, 2.8]],
  analysis: [['spectrum', 7, 2.6], ['stats', 5, 2.6]],
  diag: [['dbg', 7, 2.6], ['hex', 5, 2.6]],
};

// iQOO Pad Pro 8.8"（2304×1440，16:10，DPR2 → CSS 约 1152×720 横 / 720×1152 竖）
// 横屏一屏五块：主飞行显示器/姿态/飞行状态一排，曲线+链路一排；
// 高度按 720 - 135 页头 = 585px 预算排（343+231=574），不滚一屏看完。
const PAD_LANDSCAPE_LAYOUTS = {
  overview: [
    ['pfd', 5, 2.6], ['attitude', 3, 2.6], ['flightstate', 4, 2.6],
    ['trail3d', 6, 1.75], ['map', 6, 1.75],
  ],
  telemetry: [['trend', 7, 3.2], ['imu', 5, 3.2], ['trail3d', 6, 1.75], ['map', 6, 1.75]],
  params: [['params', 12, 3.6], ['link', 12, 1.5]],
  calib: [['calib', 8, 3.2], ['device', 4, 3.2]],
  analysis: [['spectrum', 7, 2.6], ['stats', 5, 2.6]],
  record: [['record', 12, 3.6]],
  diag: [['dbg', 7, 2.6], ['hex', 5, 2.6]],
  settings: [['modules', 12, 3.2], ['wiring', 6, 2], ['raw', 6, 2]],
};
// 竖屏一屏四排：主飞行显示器整行 → 姿态+飞行状态半宽 → 曲线整行；
// 1152 - 135 = 1017px 预算（343+343+231=917，fitToScreen 再放大铺满）。
const PAD_PORTRAIT_LAYOUTS = {
  overview: [
    ['pfd', 12, 2.4], ['attitude', 6, 2.4], ['flightstate', 6, 2.4],
    ['trail3d', 6, 2.4], ['map', 6, 2.4],
  ],
  telemetry: [['trend', 12, 3.25], ['trail3d', 6, 2.2], ['map', 6, 2.2], ['funcs', 6, 2], ['imu', 6, 2]],
  params: [['params', 12, 4.5], ['link', 12, 1.5]],
  calib: [['calib', 12, 3.5]],
  analysis: [['spectrum', 12, 2.6], ['stats', 12, 1.8]],
  record: [['record', 12, 4]],
  diag: [['dbg', 12, 3], ['hex', 12, 2]],
  settings: [['modules', 12, 3.5], ['wiring', 12, 2]],
};

// 手机（宽 < 600，6 列 × 24px）：单列，首屏只放最要紧的两个。
const PHONE_LAYOUTS = {
  overview: [['pfd', 12, 2.2], ['flightstate', 12, 2.6]],
  telemetry: [['trend', 12, 3.25]],
  params: [['params', 12, 3.2]],
  diag: [['dbg', 12, 3]],
};

// 页头 + 工具条 + 内容区内边距占掉的高度。
// 应用壳里顶栏在内容区外面，单独按实测高度扣（见 fitToScreen）
function headroom(width) {
  if (width >= 1200) return 130;
  if (width >= 600) return 135;
  return 130;
}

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
 * @brief 把默认布局等比缩放到刚好铺满一屏
 *
 * 固定高度的默认布局在不同尺寸的屏幕上不是留一条空白就是要滚一屏。
 * 按实测行数算出总高，与可用高度比一次，整体缩放高度即可两边都贴合。
 * 缩放限制在 0.7~1.3：压太狠会裁内容，放太大面板会显得空。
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
  const avail = Math.max(240, inner - headroom(width));
  let k = avail / (totalRows * BASE_ROW);
  k = Math.max(0.82, Math.min(1.3, k));
  return rows.flatMap(row => {
    const h = Math.max(...row.map(it => Math.max(it.h * k, MIN_H[it.id] || 1.2)));
    return row.map(it => ({ ...it, h }));
  });
}

function defaultsFor(page, width, height) {
  let table;
  if (width >= 1200) table = DEFAULT_LAYOUTS[page];
  else if (width < 600) table = PHONE_LAYOUTS[page] || COMPACT_LAYOUTS[page];
  else if (width / Math.max(1, height) > 1.05) {
    // 平板横屏（含 iQOO Pad Pro 1152×720）用专门按 585px 高度预算排的布局
    table = PAD_LANDSCAPE_LAYOUTS[page] || LANDSCAPE_LAYOUTS[page] || COMPACT_LAYOUTS[page];
  } else {
    table = PAD_PORTRAIT_LAYOUTS[page] || COMPACT_LAYOUTS[page];
  }
  const items = (table || DEFAULT_LAYOUTS[page] || []).map(([id, w, h]) => ({ id, w: width < 600 ? 12 : w, h }));
  return fitToScreen(items, width, height);
}

function load(page, width, height) {
  try {
    const raw = localStorage.getItem(KEY(page));
    if (raw) {
      const d = JSON.parse(raw);
      // 版本不符（网格体系改过）就丢弃旧布局，用新的默认；
      // 存档带了 cols 但与当前档位不同（旋屏/换设备残留）也丢弃
      if (d && d.v === LAYOUT_VERSION && Array.isArray(d.items) && d.items.length
          && (d.cols === undefined || d.cols === COLS())) {
        return d.items.filter((it) => it && widgetDef(it.id)
          && Number.isFinite(it.w) && Number.isFinite(it.h));
      }
    }
  } catch (e) { /* 存储不可用或已损坏，用默认 */ }
  return defaultsFor(page, width, height);
}

function save(page, items) {
  try {
    localStorage.setItem(KEY(page), JSON.stringify({ v: LAYOUT_VERSION, cols: COLS(), items }));
  } catch (e) { /* 隐私模式下不持久化，不影响使用 */ }
  pushLayout(page, items);
}

// 跨设备同步：本地存一份 + 服务端存一份（防抖 600ms）。
// 新设备/新浏览器没有本地存档时从服务端拉，打开就是同一套摆法。
let syncTimer = 0;
export function pushLayout(page, items) {
  clearTimeout(syncTimer);
  syncTimer = setTimeout(() => {
    fetch('/api/layout', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ page, v: LAYOUT_VERSION, cols: COLS(), items }),
    }).catch(() => { /* 服务不可达时本地仍可用 */ });
  }, 600);
}
export async function pullLayouts() {
  try {
    const r = await fetch('/api/layout');
    const d = await r.json();
    const cols = COLS();
    // 服务端键形如 overview@72；只取与当前档位一致的那一份，桌面摆法不会推到平板
    for (const [key, rec] of Object.entries(d.layouts || {})) {
      if (!rec || !Array.isArray(rec.items)) continue;
      const [page, keyCols] = key.split('@');
      const recCols = rec.cols ?? (keyCols ? Number(keyCols) : undefined);
      if (recCols !== cols) continue;
      const k = KEY(page);
      if (localStorage.getItem(k)) continue;
      localStorage.setItem(k, JSON.stringify(
        { v: rec.v ?? LAYOUT_VERSION, cols, items: rec.items }));
    }
  } catch (e) { /* 离线时用本地/默认 */ }
}

export function resetLayout(page) {
  try { localStorage.removeItem(KEY(page)); } catch (e) { /* 忽略 */ }
}

function readUiPrefs() {
  try {
    return JSON.parse(localStorage.getItem(UI_KEY) || '{}') || {};
  } catch (e) { return {}; }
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
  // 屏形看物理视口宽高比：widthOf 是 zoom 后的 CSS 像素，
  // 高度要换算回同一坐标系，否则全局缩放会把竖屏误判成横屏
  const heightOf = () => (window.innerHeight || 1)
    * (widthOf() / (window.innerWidth || 1));
  const items = load(page, widthOf(), heightOf());
  container.classList.add('workbench');

  const applyGrid = () => {
    const w = widthOf();
    const g = gridFor(w);
    container.style.gridTemplateColumns = `repeat(${g.cols}, minmax(0, 1fr))`;
    container.style.gridAutoRows = `${g.rowH}px`;
    container.querySelectorAll('.widget').forEach((card) => {
      applySpan(card, items.find((x) => x.id === card.dataset.id), g);
    });
  };

  // 工具条：标题 + 面板菜单 + 恢复默认
  const bar = document.createElement('div');
  bar.className = 'wb-bar';
  bar.innerHTML = `
    <div class="page-title">
      <h2>${esc(opts.title || page)}</h2>
      <span>${esc(opts.subtitle || '')}</span>
    </div>
    <div class="spacer"></div>
    <button class="ghost" data-act="side" title="展开侧栏">侧栏</button>
    <button class="ghost" data-act="top" title="展开顶栏">顶栏</button>
    <button class="ghost" data-act="lock" aria-pressed="false"></button>
    <button class="ghost wb-menu-btn" data-act="menu" title="显示 / 隐藏面板与界面控件">▦ 面板 ▾</button>
    <button class="ghost" data-act="reset" title="恢复本页默认布局">恢复默认</button>
    <span class="author wb-author" title="作者">LShang001</span>`;
  container.innerHTML = '';
  container.appendChild(bar);

  const lockButton = bar.querySelector('[data-act=lock]');
  const updateLock = () => {
    const locked = document.body.classList.contains('ui-layout-locked');
    lockButton.textContent = locked ? '布局已锁定' : '锁定布局';
    lockButton.setAttribute('aria-pressed', String(locked));
    lockButton.title = locked ? '解锁后可移动或调整面板' : '锁定面板位置、尺寸和侧栏宽度';
  };
  updateLock();
  const closeMenu = () => {
    bar.querySelector('.wb-menu')?.remove();
    bar.querySelector('[data-act=menu]')?.classList.remove('on');
    document.removeEventListener('pointerdown', onMenuDown, true);
    document.removeEventListener('keydown', onMenuKey);
  };
  const onMenuDown = (e) => {
    const menu = bar.querySelector('.wb-menu');
    if (!menu) return;
    if (menu.contains(e.target) || e.target.closest('[data-act=menu]')) return;
    closeMenu();
  };
  const onMenuKey = (e) => { if (e.key === 'Escape') closeMenu(); };

  bar.addEventListener('click', (ev) => {
    const b = ev.target.closest('button[data-act]');
    if (!b) return;
    if (b.dataset.act === 'lock') {
      toggleUiPref('layoutLocked');
      updateLock();
    } else if (b.dataset.act === 'top') {
      toggleUiPref('topHidden');
      window.dispatchEvent(new Event('resize'));
    } else if (b.dataset.act === 'side') {
      document.getElementById('btnMenu').click();
    } else if (b.dataset.act === 'menu') {
      if (bar.querySelector('.wb-menu')) { closeMenu(); return; }
      openMenu(bar, container, page, items, opts, closeMenu,
        onMenuDown, onMenuKey);
    } else if (b.dataset.act === 'reset') {
      resetLayout(page);
      toast('已恢复默认布局');
      renderWorkbench(container, page, opts);
    }
  });

  applyGrid();

  for (const it of items) {
    await mountItem(container, page, items, it);
  }
  applyGrid();

  // 每次从默认表计算，避免连续 resize 在上次已压缩的高度上再压一次。
  const onWinResize = () => {
    let saved = false;
    try { saved = !!localStorage.getItem(KEY(page)); } catch { /* 无持久化时仍可调节 */ }
    if (!saved && !container.querySelector('.resizing,.dragging')) {
      const preset = defaultsFor(page, widthOf(), heightOf());
      for (const it of items) {
        const match = preset.find(other => other.id === it.id);
        if (match) Object.assign(it, match);
      }
    }
    applyGrid();
    closeMenu();
  };
  window.addEventListener('resize', onWinResize);

  let done = false;
  const cleanup = () => {
    if (done) return;
    done = true;
    active.delete(container);
    closeMenu();
    window.removeEventListener('resize', onWinResize);
    // 每个面板自己的定时器 / 监听
    container.querySelectorAll('.widget').forEach((c) => {
      if (typeof c._cleanup === 'function') {
        try { c._cleanup(); } catch (e) { console.error(e); }
      }
    });
  };
  active.set(container, cleanup);
  return () => teardown(container);
}

// 从布局里移除一个面板（✕ 或菜单取消勾选都走这里）
function removeItem(container, page, items, id, silent = false) {
  const i = items.findIndex((x) => x.id === id);
  if (i < 0) return;
  const [it] = items.splice(i, 1);
  save(page, items);
  const card = container.querySelector(`.widget[data-id="${id}"]`);
  if (card) {
    if (typeof card._cleanup === 'function') {
      try { card._cleanup(); } catch (e) { console.error(e); }
    }
    card.remove();
  }
  if (!silent) {
    const def = widgetDef(id);
    toast(`已隐藏「${def ? def.name : id}」`, '', {
      label: '撤销',
      fn: () => { addItem(container, page, items, it); },
    });
  }
}

async function addItem(container, page, items, it) {
  if (items.some((x) => x.id === it.id)) return;
  items.push(it);
  save(page, items);
  await mountItem(container, page, items, it);
  container.querySelector(`.widget[data-id="${it.id}"]`)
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
  const ctx = {
    state, api, toast, onTick, theme: currentTheme,
    el: body, page, item,
  };
  try {
    const w = await loadWidget(item.id);
    const off = await w.mount(body, ctx);
    // 清理函数记在卡片上：单独移除这个面板时也要调用
    if (typeof off === 'function') card._cleanup = off;
  } catch (err) {
    console.error(err);
    body.innerHTML = `<div class="alert bad">面板加载失败：${esc(err.message)}</div>`;
  }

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
    if (document.body.classList.contains('ui-layout-locked') || document.fullscreenElement === card || ev.target.closest('button,input,select,a')) return;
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
      card.style.width = `${r.width}px`;
      card.style.height = `${r.height}px`;
      card.style.position = 'fixed';
      card.style.left = `${r.left}px`;
      card.style.top = `${r.top}px`;
      card.style.zIndex = '80';
      card.style.pointerEvents = 'none';
      st.lx = ev.clientX; st.ly = ev.clientY;
      st.raf = requestAnimationFrame(edgeScroll);
    }
    card.style.transform = `translate(${dx}px, ${dy}px) scale(1.015)`;
    place(ev.clientX, ev.clientY, false);
  });

  const finish = (ev) => {
    if (!st) return;
    const s = st;
    st = null;
    cancelAnimationFrame(s.raf);
    try { hd.releasePointerCapture(ev.pointerId); } catch (e) { /* 忽略 */ }
    if (!s.active) return;
    card.classList.remove('dragging');
    document.body.classList.remove('wb-dragging');
    card.style.cssText = '';
    if (s.placeholder) s.placeholder.replaceWith(card);
    // 数据顺序跟 DOM 走
    const order = [...container.querySelectorAll('.widget')].map((c) => c.dataset.id);
    items.sort((a, b) => order.indexOf(a.id) - order.indexOf(b.id));
    save(page, items);
    applySpan(card, items.find((x) => x.id === card.dataset.id),
      gridFor(container.clientWidth || window.innerWidth));
    window.dispatchEvent(new Event('resize'));
  };
  hd.addEventListener('pointerup', finish);
  hd.addEventListener('pointercancel', finish);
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
      window.dispatchEvent(new Event('resize'));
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
      const original = { w: item.w, h: item.h };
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
        window.dispatchEvent(new Event('resize'));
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

function openMenu(bar, container, page, items, opts, closeMenu, onMenuDown, onMenuKey) {
  const groups = groupedWidgets(state.modules);
  const have = new Set(items.map((x) => x.id));
  let html = '<div class="wb-mh">面板 <small>勾选显示，取消隐藏</small></div>';
  for (const [g, list] of Object.entries(groups)) {
    html += `<div class="wb-mg">${esc(g)}</div>`;
    for (const d of list) {
      const on = have.has(d.id);
      html += `<label class="wb-mi ${on ? '' : 'off'}">
        <input type="checkbox" data-w="${d.id}" ${on ? 'checked' : ''}>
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
  html += `<div class="wb-msep"></div><div class="wb-mg">界面缩放</div>
    <div class="wb-mi wb-scale">
      <button class="mini" data-scale="-1" title="缩小界面（Ctrl+Alt+-）">−</button>
      <b data-k="scaleval">${Math.round(getUiScale() * 100)}%</b>
      <button class="mini" data-scale="1" title="放大界面（Ctrl+Alt+=）">＋</button>
      <button class="mini" data-scale="0" title="恢复 100%（Ctrl+Alt+0）">重置</button>
    </div>`;
  html += `<div class="wb-msep"></div>
    <button class="wb-mact" data-act="browser">用系统浏览器打开本页</button>
    <button class="wb-mact" data-act="allwin">全部面板 → 独立窗口</button>
    <button class="wb-mact" data-act="reset">恢复本页默认布局</button>
    <div class="wb-mtip">拖标题栏移动 · 拖右边缘 / 下边缘 / 右下角缩放 · ✕ 隐藏</div>`;

  const menu = document.createElement('div');
  menu.className = 'wb-menu' + (window.innerWidth <= 640 ? ' sheet' : '');
  menu.innerHTML = html;
  bar.appendChild(menu);
  bar.querySelector('[data-act=menu]')?.classList.add('on');

  // 面板勾选：增删当前页的面板；界面控件：开关顶栏控件
  menu.addEventListener('change', async (ev) => {
    const cb = ev.target.closest('input[data-w]');
    if (cb) {
      const id = cb.dataset.w;
      cb.closest('.wb-mi').classList.toggle('off', !cb.checked);
      if (cb.checked) {
        const def = widgetDef(id);
        await addItem(container, page, items, { id, w: def.w, h: def.h });
      } else {
        removeItem(container, page, items, id, true);
      }
      return;
    }
    const ui = ev.target.closest('input[data-ui]');
    if (ui) toggleUiPref(ui.dataset.ui);
  });

  menu.addEventListener('click', (ev) => {
    if (ev.target.closest('button[data-act=browser]')) {
      openExternal(location.href);
      closeMenu();
      return;
    }
    if (ev.target.closest('button[data-act=allwin]')) {
      // 每个面板一个独立窗：浏览器里是可拖出的标签/窗，壳里是独立 WebView 窗
      let n = 0;
      for (const it of items) {
        window.open(`widget.html?w=${encodeURIComponent(it.id)}`, `lh_${it.id}`,
          'width=560,height=440');
        n++;
      }
      toast(`已开 ${n} 个独立窗口`);
      closeMenu();
      return;
    }
    const sc = ev.target.closest('button[data-scale]');
    if (sc) {
      const d = Number(sc.dataset.scale);
      const s = setUiScale(d === 0 ? 1 : getUiScale() + d * 0.05);
      const val = menu.querySelector('[data-k=scaleval]');
      if (val) val.textContent = Math.round(s * 100) + '%';
      return;
    }
    if (!ev.target.closest('button[data-act=reset]')) return;
    resetLayout(page);
    closeMenu();
    toast('已恢复默认布局');
    renderWorkbench(container, page, opts);
  });

  document.addEventListener('pointerdown', onMenuDown, true);
  document.addEventListener('keydown', onMenuKey);
}
