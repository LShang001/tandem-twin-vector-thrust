// 工作台布局：12 列网格，支持增删、拖拽排序、拖拽缩放、弹出独立窗口。
// 布局按页面 id 存 localStorage，用户改过就一直记住。

import { $, esc, toast, api, state, onTick, currentTheme } from './core.js';
import { WIDGETS, widgetDef, loadWidget, groupedWidgets } from './registry.js';

const COLS = 12;
const ROW_H = 132;          // 一行的像素高度
const KEY = (page) => `linkhub.layout.${page}`;
const cleanups = [];
let editMode = false;
let currentPage = '';

export const DEFAULT_LAYOUTS = {
  overview: [
    ['pfd', 6, 3], ['attitude', 3, 3], ['flightstate', 3, 3],
    ['position', 5, 2], ['gnss', 3, 2], ['power', 4, 2],
    ['actuator', 5, 3], ['trend', 4, 3], ['link', 3, 3],
  ],
  telemetry: [
    ['trend', 8, 3], ['funcs', 4, 2], ['imu', 4, 3],
    ['velvec', 4, 3], ['target', 8, 3], ['rc', 4, 3],
  ],
  params: [['params', 12, 4], ['link', 12, 2]],
  calib: [['calib', 8, 3], ['device', 4, 2]],
  analysis: [['spectrum', 6, 3], ['step', 6, 3], ['stats', 12, 2]],
  record: [['record', 12, 3]],
  diag: [['dbg', 6, 3], ['flash', 6, 3], ['hex', 6, 2], ['device', 6, 2]],
  settings: [['modules', 12, 3], ['wiring', 6, 2], ['raw', 6, 2], ['link', 12, 2]],
};

function load(page) {
  try {
    const raw = localStorage.getItem(KEY(page));
    if (raw) {
      const items = JSON.parse(raw);
      if (Array.isArray(items) && items.length) return items;
    }
  } catch (e) { /* 存储不可用或已损坏，用默认 */ }
  return (DEFAULT_LAYOUTS[page] || []).map(([id, w, h]) => ({ id, w, h }));
}

function save(page, items) {
  try { localStorage.setItem(KEY(page), JSON.stringify(items)); }
  catch (e) { /* 隐私模式下不持久化，不影响使用 */ }
}

export function resetLayout(page) {
  try { localStorage.removeItem(KEY(page)); } catch (e) { /* 忽略 */ }
}

function clampW(w) { return Math.max(2, Math.min(COLS, Math.round(w))); }
function clampH(h) { return Math.max(1, Math.min(6, Math.round(h))); }

// ---------- 渲染 ----------
export async function renderWorkbench(container, page, opts = {}) {
  currentPage = page;
  const items = load(page);
  container.classList.add('workbench');
  container.style.gridTemplateColumns = `repeat(${COLS}, minmax(0, 1fr))`;
  container.style.gridAutoRows = `${ROW_H}px`;
  container.innerHTML = '';

  // 工具条：编辑布局 / 添加面板 / 恢复默认
  const bar = document.createElement('div');
  bar.className = 'wb-bar';
  bar.innerHTML = `
    <div class="page-title">
      <h2>${esc(opts.title || page)}</h2>
      <span>${esc(opts.subtitle || '')}</span>
    </div>
    <div class="spacer"></div>
    <button class="ghost" data-act="add">＋ 添加面板</button>
    <button class="ghost" data-act="edit">${editMode ? '完成编辑' : '调整布局'}</button>
    <button class="ghost" data-act="reset">恢复默认</button>`;
  container.appendChild(bar);
  bar.addEventListener('click', async (ev) => {
    const b = ev.target.closest('button[data-act]');
    if (!b) return;
    const act = b.dataset.act;
    if (act === 'edit') {
      editMode = !editMode;
      container.classList.toggle('editing', editMode);
      b.textContent = editMode ? '完成编辑' : '调整布局';
    } else if (act === 'add') {
      openPicker(container, page, items);
    } else if (act === 'reset') {
      resetLayout(page);
      toast('已恢复默认布局');
      await renderWorkbench(container, page, opts);
    }
  });
  container.classList.toggle('editing', editMode);

  for (const it of items) {
    await mountItem(container, page, items, it);
  }
  return () => {
    while (cleanups.length) {
      const fn = cleanups.pop();
      try { fn(); } catch (e) { console.error(e); }
    }
  };
}

async function mountItem(container, page, items, item) {
  const def = widgetDef(item.id);
  if (!def) return;
  if (def.need && !state.modules.includes(def.need)) return;
  const card = document.createElement('section');
  card.className = 'card widget';
  card.dataset.id = item.id;
  card.style.gridColumn = `span ${clampW(item.w)}`;
  card.style.gridRow = `span ${clampH(item.h)}`;
  card.innerHTML = `
    <div class="hd">
      <h3>${esc(def.name)}</h3>
      <div class="spacer"></div>
      <button class="mini" data-act="pop" title="弹出独立窗口">⧉</button>
      <button class="mini edit-only" data-act="del" title="移除">✕</button>
    </div>
    <div class="bd"></div>
    <div class="resize edit-only" title="拖动调整大小"></div>`;
  container.appendChild(card);

  const body = card.querySelector('.bd');
  const ctx = {
    state, api, toast, onTick, theme: currentTheme,
    el: body, page, item,
  };
  try {
    const w = await loadWidget(item.id);
    const off = await w.mount(body, ctx);
    if (typeof off === 'function') cleanups.push(off);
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
  // 移除
  card.querySelector('[data-act=del]').addEventListener('click', () => {
    const i = items.findIndex((x) => x.id === item.id);
    if (i >= 0) items.splice(i, 1);
    save(page, items);
    card.remove();
  });

  enableDrag(card, container, page, items, item);
  enableResize(card, page, items, item);
}

// ---------- 拖拽排序 ----------
function enableDrag(card, container, page, items, item) {
  const hd = card.querySelector('.hd');
  hd.draggable = true;
  hd.addEventListener('dragstart', (ev) => {
    if (!container.classList.contains('editing')) { ev.preventDefault(); return; }
    ev.dataTransfer.effectAllowed = 'move';
    ev.dataTransfer.setData('text/plain', item.id);
    card.classList.add('dragging');
  });
  hd.addEventListener('dragend', () => card.classList.remove('dragging'));
  card.addEventListener('dragover', (ev) => {
    if (!container.classList.contains('editing')) return;
    ev.preventDefault();
    card.classList.add('drop-target');
  });
  card.addEventListener('dragleave', () => card.classList.remove('drop-target'));
  card.addEventListener('drop', (ev) => {
    ev.preventDefault();
    card.classList.remove('drop-target');
    const srcId = ev.dataTransfer.getData('text/plain');
    if (!srcId || srcId === item.id) return;
    const from = items.findIndex((x) => x.id === srcId);
    const to = items.findIndex((x) => x.id === item.id);
    if (from < 0 || to < 0) return;
    const [moved] = items.splice(from, 1);
    items.splice(to, 0, moved);
    save(page, items);
    // DOM 顺序跟着数据走，避免整页重挂载（会丢掉面板内部状态）
    const srcEl = container.querySelector(`.widget[data-id="${srcId}"]`);
    if (srcEl) container.insertBefore(srcEl, card);
  });
}

// ---------- 拖拽缩放 ----------
function enableResize(card, page, items, item) {
  const handle = card.querySelector('.resize');
  if (!handle) return;
  handle.addEventListener('mousedown', (ev) => {
    ev.preventDefault();
    ev.stopPropagation();
    const startX = ev.clientX, startY = ev.clientY;
    const w0 = item.w, h0 = item.h;
    const colW = card.getBoundingClientRect().width / item.w;
    const onMove = (e) => {
      const dw = Math.round((e.clientX - startX) / colW);
      const dh = Math.round((e.clientY - startY) / ROW_H);
      item.w = clampW(w0 + dw);
      item.h = clampH(h0 + dh);
      card.style.gridColumn = `span ${item.w}`;
      card.style.gridRow = `span ${item.h}`;
    };
    const onUp = () => {
      document.removeEventListener('mousemove', onMove);
      document.removeEventListener('mouseup', onUp);
      save(page, items);
      window.dispatchEvent(new Event('resize'));
    };
    document.addEventListener('mousemove', onMove);
    document.addEventListener('mouseup', onUp);
  });
  // 触屏：同样支持拖动
  handle.addEventListener('touchstart', (ev) => {
    const t = ev.touches[0];
    const startX = t.clientX, startY = t.clientY;
    const w0 = item.w, h0 = item.h;
    const colW = card.getBoundingClientRect().width / item.w;
    const onMove = (e) => {
      const p = e.touches[0];
      item.w = clampW(w0 + Math.round((p.clientX - startX) / colW));
      item.h = clampH(h0 + Math.round((p.clientY - startY) / ROW_H));
      card.style.gridColumn = `span ${item.w}`;
      card.style.gridRow = `span ${item.h}`;
      e.preventDefault();
    };
    const onUp = () => {
      handle.removeEventListener('touchmove', onMove);
      handle.removeEventListener('touchend', onUp);
      save(page, items);
      window.dispatchEvent(new Event('resize'));
    };
    handle.addEventListener('touchmove', onMove, { passive: false });
    handle.addEventListener('touchend', onUp);
  }, { passive: true });
}

// ---------- 添加面板 ----------
function openPicker(container, page, items) {
  const groups = groupedWidgets(state.modules);
  const have = new Set(items.map((x) => x.id));
  let html = '<div class="picker-list">';
  for (const [g, list] of Object.entries(groups)) {
    html += `<div class="picker-group">${esc(g)}</div>`;
    for (const d of list) {
      const on = have.has(d.id);
      html += `<button class="picker-item ${on ? 'on' : ''}" data-id="${d.id}"
        ${on ? 'disabled' : ''}>${esc(d.name)}${on ? '（已在页面）' : ''}</button>`;
    }
  }
  html += '</div>';
  const modal = document.createElement('div');
  modal.className = 'modal';
  modal.innerHTML = `<div class="modal-card">
    <div class="hd"><h3>添加面板</h3><div class="spacer"></div>
      <button class="mini" data-close>✕</button></div>
    <div class="bd">${html}</div></div>`;
  document.body.appendChild(modal);
  modal.addEventListener('click', async (ev) => {
    if (ev.target === modal || ev.target.closest('[data-close]')) { modal.remove(); return; }
    const b = ev.target.closest('.picker-item');
    if (!b || b.disabled) return;
    const def = widgetDef(b.dataset.id);
    const it = { id: def.id, w: def.w, h: def.h };
    items.push(it);
    save(page, items);
    modal.remove();
    await mountItem(container, page, items, it);
    toast(`已添加「${def.name}」，拖动标题栏排序、拖右下角缩放`);
  });
}
