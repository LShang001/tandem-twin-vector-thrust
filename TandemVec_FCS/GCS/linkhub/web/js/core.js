/**
 * @file core.js
 * @module LinkHub/工作台
 * @brief 管理前端连接、路由和通用交互。
 * @details 接收 WebSocket 快照供面板订阅，按需装卸页面，并管理全局操作入口。
 * @theory N/A
 * @frame N/A
 * @units 数据龄 ms，帧率 fps。
 */
import { mountLinkDiagnostic } from './link-diagnostic.js';

export const $ = (id) => document.getElementById(id);
export const qs = (sel, root = document) => root.querySelector(sel);
export const num = (v, d = 2) =>
  (v === null || v === undefined || !Number.isFinite(Number(v))) ? '—' : Number(v).toFixed(d);
export const esc = (s) => String(s ?? '').replace(/[&<>"']/g,
  (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));

// ---------- 增量写 DOM ----------
// 10Hz 的 tick 里无脑 innerHTML= 会整块重建节点：画面闪、框选被打断、
// 面板内滚动位置被重置。内容没变就一个字节都不写；变了也只写差异节点。
export function put(el, html) {
  if (!el) return;
  const s = String(html);
  if (el.__lastHtml === s) return;
  el.__lastHtml = s;
  el.innerHTML = s;
}
export function setText(el, s) {
  if (!el) return;
  const t = String(s);
  if (el.textContent !== t) el.textContent = t;
}

export const state = {
  status: null, tele: {}, funcs: {}, alarms: null, dbg: null,
  // ages：各功能码距服务端最近一帧的毫秒数；tickTs：最后一拍服务端 Unix 秒；
  // tickRecvAt：收到该拍时的 performance.now()。三者配合换算任意时刻的数据龄。
  ages: {}, tickTs: null, tickRecvAt: null,
  modules: [], allModules: null, profiles: [],
  view: null, viewCleanup: null,
};

// ---------- 数据龄与服务端时间 ----------
/** @brief 某功能码的数据龄（ms）。从未收到该类帧时返回 null；WebSocket 断开后随本机时间自然增长。 */
export function funcAge(func) {
  const base = state.ages?.[String(func)];
  if (base === undefined || base === null || state.tickRecvAt === null) return null;
  return Number(base) + (performance.now() - state.tickRecvAt);
}
/** @brief 数据龄超过阈值或从未收到即视为过期。 */
export function isStale(func, maxMs = 2000) {
  const age = funcAge(func);
  return age === null || age > (state.status?.hil ? Math.min(350, maxMs) : maxMs);
}
/** @brief 按服务端时钟推算的当前时刻（秒）。首拍前退回本机时间。以最近 tick 锚定+本地单调时钟插值，无指数平滑滞后。 */
export function serverNow() {
  if (state.tickTs === null || state.tickRecvAt === null) return Date.now() / 1000;
  return state.tickTs + (performance.now() - state.tickRecvAt) / 1000;
}

/** 显示面板仅从当前数据源取值，操作联锁继续使用原始设备状态。 */
export function displayFrame(code) {
  return state.status?.replay?.on ? state.tele?.replay : state.tele?.[code];
}
export function displayStale(code) {
  return state.status?.replay?.on ? !hasLiveStatus() : isStale(code);
}
export function displayEpoch() {
  return state.status?.wave_gen ?? state.status?.replay?.id ?? null;
}

/** @brief 标记面板过期：加 .is-stale 类，样式层负责去色并显示「数据过期」。 */
export function setStale(el, stale) {
  if (!el) return;
  if (el.classList.contains('is-stale') !== !!stale) el.classList.toggle('is-stale', !!stale);
}

// ---------- 合并的重排通知 ----------
// 多处操作（缩放、全屏、拖动、侧栏）都要通知面板重新量尺寸；同一帧内只派发一次 resize。
let resizeFrame = 0;
export function requestResize() {
  if (resizeFrame) return;
  resizeFrame = requestAnimationFrame(() => {
    resizeFrame = 0;
    window.dispatchEvent(new Event('resize'));
  });
}

// ---------- 通知 ----------
// action 可选：{ label: '撤销', fn: () => {} }，带上一个可点的按钮
export function toast(msg, kind = '', action = null) {
  const wrap = $('toasts');
  if (!wrap) return;
  // 同时最多保留 5 条，超出时先移除最早的，避免连续报错把提示堆满屏幕
  while (wrap.children.length >= 5) wrap.firstElementChild.remove();
  const el = document.createElement('div');
  el.className = 'toast ' + kind;
  // 错误提示立即播报，普通提示礼貌播报
  if (kind === 'err') el.setAttribute('role', 'alert');
  el.textContent = msg;
  let life = kind === 'err' ? 6000 : 3200;
  if (action && action.label) {
    el.classList.add('act');
    const b = document.createElement('button');
    b.textContent = action.label;
    b.addEventListener('click', () => { el.remove(); action.fn(); });
    el.appendChild(b);
    life = 7000;
  }
  wrap.appendChild(el);
  setTimeout(() => el.remove(), life);
}

// ---------- 界面控件显隐（顶栏的串口 / 主题 / 状态信息） ----------
// 用 body 上的类控制，记在 localStorage，布局层的「面板」菜单里开关
const UI_KEY = 'linkhub.ui';
const UI_FLAGS = {
  noLinkctrl: 'ui-no-linkctrl',
  noTheme: 'ui-no-theme',
  layoutLocked: 'ui-layout-locked',
  topHidden: 'ui-top-hidden',
  sideHidden: 'ui-side-hidden',
  noStats: 'ui-no-stats',
};
/** @brief 读取界面偏好；布局层的「面板」菜单也走这里，不再各自解析存储。 */
export function readUiPrefs() {
  try { return JSON.parse(localStorage.getItem(UI_KEY) || '{}') || {}; } catch (e) { return {}; }
}
export function loadUiPrefs() {
  const p = readUiPrefs();
  for (const [k, cls] of Object.entries(UI_FLAGS)) {
    document.body.classList.toggle(cls, !!p[k]);
  }
}
export function toggleUiPref(key) {
  const cls = UI_FLAGS[key];
  if (!cls) return false;
  const on = !document.body.classList.contains(cls);
  document.body.classList.toggle(cls, on);
  const p = readUiPrefs();
  p[key] = on;
  try { localStorage.setItem(UI_KEY, JSON.stringify(p)); } catch (e) { /* 隐私模式 */ }
  if (key === 'topHidden' || key === 'sideHidden') syncShellButtons();
  return on;
}

// ---------- 全局界面缩放 ----------
// CSS zoom 挂根节点：字号/间距/面板整体等比缩放，容器查询与媒体断点跟着重排，
// 不同分辨率的显示器调这一个值即可。按设备持久化，独立窗口共用同一份设置。
const SCALE_KEY = 'linkhub.ui.scale';
// 使用原始视口选择预设，调节应用缩放或拖侧栏时不会改变设备类别。
export function displayProfile() {
  const w = window.innerWidth, h = window.innerHeight;
  if (w < 600) return 'phone';
  const touch = matchMedia('(pointer:coarse)').matches;
  // 原生屏幕尺寸只作辅助。地址栏会压低高度，分屏和桌面窗口按当前可用区域判断。
  if (touch && w >= h && h < 520 && (w / h >= 1.88 || Math.min(screen.width,screen.height) < 500)) return 'phoneWide';
  if (touch || w < 1000) {
    return w >= h ? 'landscape' : 'portrait';
  }
  return 'desktop';
}
function recommendedScale(profile) {
  if (profile === 'phoneWide') return 0.95;
  if (profile === 'landscape') return 0.90;
  if (profile === 'portrait') return 0.95;
  if (profile === 'desktop' && (window.innerWidth < 1550 || window.innerHeight < 850)) return 0.95;
  if (profile === 'desktop') {
    // 使用浏览器报告的逻辑尺寸，避免给 Windows 已经做的高 DPI 缩放再乘一次像素比。
    const gain = Math.min(window.innerWidth / 1920, window.innerHeight / 1080);
    return Math.min(1.8,Math.max(1, Math.round((1 + (gain-1)*.8)*20)/20));
  }
  return 1;
}
let appliedScale = 1;
export function getUiScale() { return appliedScale; }

const zoomControls = new Set();
function updateZoomControls() {
  for (const group of zoomControls) {
    group.querySelector('[data-zoom=auto]').textContent = Math.round(appliedScale * 100) + '%';
    group.querySelector('[data-zoom=less]').disabled = appliedScale <= 0.7;
    group.querySelector('[data-zoom=more]').disabled = appliedScale >= 1.8;
  }
}
export function applyUiScale() {
  const profile = displayProfile();
  const key = SCALE_KEY + '.' + profile;
  let raw = null;
  try {
    raw = localStorage.getItem(key);
    const legacy = localStorage.getItem(SCALE_KEY);
    if (legacy !== null) {
      if (raw === null) { raw = legacy; localStorage.setItem(key, raw); }
      localStorage.removeItem(SCALE_KEY);
    }
  } catch { /* 无持久化也可使用自动比例 */ }
  const value = raw === null ? NaN : Number(raw);
  appliedScale = Number.isFinite(value) && value > 0
    ? Math.max(0.7, Math.min(1.8, value)) : recommendedScale(profile);
  const root = document.documentElement;
  root.dataset.display = profile === 'phoneWide' ? 'landscape' : profile;
  root.dataset.screen = {phone:'hand-tall',phoneWide:'hand-wide',portrait:'pad-tall',landscape:'pad-wide',desktop:'desk'}[profile];
  root.style.zoom = String(appliedScale);
  root.style.setProperty('--ui-scale', String(appliedScale));
  updateZoomControls();
}
export function setUiScale(value) {
  const key = SCALE_KEY + '.' + displayProfile();
  const scale = value === null ? null : Math.max(0.7, Math.min(1.8, Math.round(value * 100) / 100));
  try {
    if (scale === null) localStorage.removeItem(key);
    else localStorage.setItem(key, String(scale));
  } catch { /* 当前窗口仍可调节 */ }
  appliedScale = scale ?? recommendedScale(displayProfile());
  document.documentElement.style.zoom = String(appliedScale);
  document.documentElement.style.setProperty('--ui-scale', String(appliedScale));
  updateZoomControls();
  requestResize();
  return appliedScale;
}
export function setupDisplay() {
  let previous = '';
  const refresh = () => {
    const profile = displayProfile();
    const signature = profile + recommendedScale(profile);
    if (signature === previous) return;
    previous = signature;
    applyUiScale();
  };
  refresh();
  window.addEventListener('resize', refresh);
  window.addEventListener('storage', e => {
    if (e.key !== SCALE_KEY + '.' + displayProfile() && e.key !== null) return;
    applyUiScale();
    requestResize();
  });
}
export function setupZoomControls(group) {
  group.classList.add('page-zoom');
  group.setAttribute('role', 'group');
  group.setAttribute('aria-label', '页面缩放');
  group.innerHTML = `<button data-zoom="less" aria-label="缩小页面" title="缩小 5%">−</button>
    <button data-zoom="auto" aria-label="恢复当前屏幕推荐比例" title="恢复当前屏幕推荐比例"></button>
    <button data-zoom="more" aria-label="放大页面" title="放大 5%">＋</button>`;
  const click = e => {
    const action = e.target.closest('[data-zoom]')?.dataset.zoom;
    if (action) setUiScale(action === 'auto' ? null : appliedScale + (action === 'more' ? 0.05 : -0.05));
  };
  group.addEventListener('click', click);
  zoomControls.add(group);
  updateZoomControls();
  return () => { group.removeEventListener('click', click); zoomControls.delete(group); };
}

function setupSidebarResize() {
  const app = $('app'), side = $('side'), handle = $('sideResize');
  const key = 'linkhub.ui.sidebarWidth';
  const min = 168;
  let preferred = null;
  let drag = null;
  try {
    const stored = Number(localStorage.getItem(key));
    if (Number.isFinite(stored) && stored > 0) preferred = stored;
  } catch (e) { /* 存储不可用时仍可拖动 */ }

  const defaultWidth = () => parseFloat(getComputedStyle(app).getPropertyValue('--nav-w'));
  const maxWidth = () => Math.max(min, Math.min(360, Math.floor(app.clientWidth * 0.33)));
  const clamp = (width) => Math.min(maxWidth(), Math.max(min, Math.round(width)));
  const apply = () => {
    const width = clamp(preferred ?? defaultWidth());
    if (preferred === null) app.style.removeProperty('--sidebar-width');
    else app.style.setProperty('--sidebar-width', `${width}px`);
    handle.setAttribute('aria-valuemin', min);
    handle.setAttribute('aria-valuemax', maxWidth());
    handle.setAttribute('aria-valuenow', width);
  };
  const reflow = () => requestResize();
  const save = () => {
    try {
      if (preferred === null) localStorage.removeItem(key);
      else localStorage.setItem(key, String(preferred));
    } catch (e) { /* 存储不可用 */ }
  };
  handle.addEventListener('pointerdown', (ev) => {
    if (ev.button !== 0 || drag) return;
    handle.focus({ preventScroll: true });
    handle.setPointerCapture(ev.pointerId);
    drag = { id: ev.pointerId, x: ev.clientX, width: side.offsetWidth };
    handle.classList.add('on');
    document.body.classList.add('side-resizing');
    ev.preventDefault();
  });
  handle.addEventListener('pointermove', (ev) => {
    if (drag?.id !== ev.pointerId) return;
    const width = clamp(drag.width + (ev.clientX - drag.x) / getUiScale());
    if (width === side.offsetWidth) return;
    preferred = width;
    apply();
    reflow();
  });
  const finish = (ev) => {
    if (drag?.id !== ev.pointerId) return;
    drag = null;
    handle.classList.remove('on');
    document.body.classList.remove('side-resizing');
    save();
  };
  for (const name of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    handle.addEventListener(name, finish);
  }
  const commit = (width) => {
    preferred = width === null ? null : clamp(width);
    apply();
    save();
    reflow();
  };
  handle.addEventListener('dblclick', () => commit(null));
  handle.addEventListener('keydown', (ev) => {
    const step = ev.shiftKey ? 32 : 8;
    const widths = { ArrowLeft: side.offsetWidth - step, ArrowRight: side.offsetWidth + step,
      Home: min, End: maxWidth(), Enter: null };
    if (!Object.hasOwn(widths, ev.key)) return;
    ev.preventDefault();
    commit(widths[ev.key]);
  });
  window.addEventListener('resize', apply);
  apply();
}

export function setupFullscreen() {
  const selector = 'button[data-fullscreen]';
  const targetOf = (button) => button.closest('.widget') || document.documentElement;
  const toasts = $('toasts');
  const sync = () => {
    const activeElement = document.fullscreenElement;
    if (toasts) (activeElement?.closest('.widget') || document.body).append(toasts);
    for (const button of document.querySelectorAll(selector)) {
      const active = activeElement === targetOf(button);
      const label = active ? '退出全屏' : `全屏显示${button.dataset.fullscreen}`;
      button.setAttribute('aria-pressed', String(active));
      button.setAttribute('aria-label', label);
      button.title = label;
    }
    requestResize();
  };
  document.addEventListener('fullscreenchange', sync);
  document.addEventListener('click', async (ev) => {
    const button = ev.target.closest(selector);
    if (!button) return;
    const target = targetOf(button);
    try {
      if (document.fullscreenElement === target) await document.exitFullscreen();
      else await target.requestFullscreen();
    } catch (e) {
      toast('当前窗口无法进入全屏', 'err');
    }
  });
}

// ---------- 交给系统浏览器 ----------
// 壳内 window.open 只能开壳窗；要浏览器标签页/开发者工具/扩展就走原生命令。
// 浏览器里直接新标签。多窗口自由组合是浏览器宿主的一等能力。
export function openExternal(url) {
  const t = window.__TAURI__;
  if (t && t.core && t.core.invoke) {
    t.core.invoke('open_external', { url }).catch(() => window.open(url, '_blank'));
  } else {
    window.open(url, '_blank');
  }
}

// ---------- 复制 ----------
// 剪贴板 API 不可用（非安全上下文等）时退回选区 + execCommand，两条路都试
export async function copyText(text) {
  try {
    await navigator.clipboard.writeText(text);
    return true;
  } catch (e) {
    const ta = document.createElement('textarea');
    ta.value = text;
    ta.style.cssText = 'position:fixed;opacity:0';
    document.body.appendChild(ta);
    ta.select();
    let ok = false;
    try { ok = document.execCommand('copy'); } catch (e2) { ok = false; }
    ta.remove();
    return ok;
  }
}

// ---------- 配对码（局域网写保护） ----------
// 局域网来源的写请求要带 X-LinkHub-Code。码只存在本标签页的 sessionStorage，关页即失效。
const CODE_KEY = 'linkhub.code';
let codeBlocked = false;     // 收到 need_code 后置位：布局推送等后台写入暂停，填码后恢复
let codeNotified = false;    // 同一轮只提示一次，避免每次拖动都弹
export function getPairCode() {
  try { return sessionStorage.getItem(CODE_KEY) || ''; } catch (e) { return ''; }
}
/** @brief 后台写入是否因缺少配对码而暂停。 */
export function writeBlocked() { return codeBlocked; }
/** @brief 写请求的附加头；上传等不走 api() 的请求也用它。 */
export function authHeaders() {
  const code = getPairCode();
  return code ? { 'X-LinkHub-Code': code } : {};
}
export function setPairCode(code) {
  const value = String(code || '').trim();
  try {
    if (value) sessionStorage.setItem(CODE_KEY, value);
    else sessionStorage.removeItem(CODE_KEY);
  } catch (e) { /* 存储不可用时本次仍可重试 */ }
  codeBlocked = false;
  codeNotified = false;
  document.getElementById('pCode')?.setAttribute('hidden', '');
  window.dispatchEvent(new Event('linkhub:code'));
}
function onNeedCode() {
  codeBlocked = true;
  document.getElementById('pCode')?.removeAttribute('hidden');
  if (codeNotified) return;
  codeNotified = true;
  toast(getPairCode() ? '配对码不正确，写操作被拒绝' : '局域网写操作需要配对码', 'err',
    { label: '填写', fn: () => openPairDialog() });
}
/** @brief 配对码输入框。码在本机「设置 → 功能模块 → 访问控制」查看。 */
export function openPairDialog() {
  if (document.getElementById('pairDialog')) return;
  const dialog = document.createElement('dialog');
  dialog.className = 'confirm-dialog';
  dialog.id = 'pairDialog';
  dialog.setAttribute('aria-labelledby', 'pairDialogTitle');
  dialog.innerHTML = `<form method="dialog" class="confirm-card">
    <h2 id="pairDialogTitle">填写配对码</h2>
    <p>局域网设备修改参数、发帧、切模块和保存布局时需要配对码。在服务主机的「设置 → 功能模块 → 访问控制」或机载终端 linkhub-ctl pair 查看。</p>
    <input type="text" name="code" autocomplete="off" inputmode="numeric" aria-label="配对码">
    <div class="confirm-actions">
      <button type="submit" class="primary" value="ok">保存</button>
      <button type="submit" class="ghost" value="cancel">取消</button>
    </div></form>`;
  document.body.appendChild(dialog);
  const input = dialog.querySelector('input');
  input.value = getPairCode();
  const returnFocus = document.activeElement;
  dialog.addEventListener('close', () => {
    if (dialog.returnValue === 'ok') {
      setPairCode(input.value);
      toast(input.value.trim() ? '配对码已保存，写操作将自动带上' : '已清除配对码');
    }
    dialog.remove();
    returnFocus?.focus?.();
  }, { once: true });
  dialog.showModal();
  input.focus();
}

// ---------- 确认框 ----------
// 原生 confirm 在桌面壳和平板上样式不一、会阻塞线程；这里用 <dialog>，返回 Promise<boolean>。
export function askConfirm(message, { okText = '确定', danger = false, title = '请确认' } = {}) {
  return new Promise((resolve) => {
    const dialog = document.createElement('dialog');
    dialog.className = 'confirm-dialog';
    dialog.setAttribute('aria-labelledby', 'confirmTitle');
    dialog.innerHTML = `<form method="dialog" class="confirm-card">
      <h2 id="confirmTitle">${esc(title)}</h2><p></p>
      <div class="confirm-actions">
        <button type="submit" class="${danger ? 'danger' : 'primary'}" value="ok">${esc(okText)}</button>
        <button type="submit" class="ghost" value="cancel" autofocus>取消</button>
      </div></form>`;
    dialog.querySelector('p').textContent = message;
    document.body.appendChild(dialog);
    const returnFocus = document.activeElement;
    dialog.addEventListener('close', () => {
      resolve(dialog.returnValue === 'ok');
      dialog.remove();
      returnFocus?.focus?.();
    }, { once: true });
    dialog.showModal();
  });
}

export function askPrompt(title, defaultValue = '', { okText = '确定', maxLength = 80 } = {}) {
  return new Promise((resolve) => {
    const dialog = document.createElement('dialog');
    dialog.className = 'confirm-dialog';
    dialog.innerHTML = `<form method="dialog" class="confirm-card">
      <h2></h2><input type="text" maxlength="${maxLength}" aria-label="输入内容">
      <div class="confirm-actions">
        <button type="submit" class="primary" value="ok">${esc(okText)}</button>
        <button type="submit" class="ghost" value="cancel" autofocus>取消</button>
      </div></form>`;
    dialog.querySelector('h2').textContent = title;
    const input = dialog.querySelector('input');
    input.value = defaultValue;
    dialog.addEventListener('close', () => {
      const val = dialog.returnValue === 'ok' ? input.value.trim() : null;
      resolve(val || null);
      dialog.remove();
    }, { once: true });
    document.body.appendChild(dialog);
    dialog.showModal();
    setTimeout(() => { input.focus(); input.select(); }, 0);
  });
}

export async function openWidget(viewId, widgetId) {
  await showView(viewId || 'overview');
  if (widgetId) {
    const detail = { page: state.view, widget: widgetId };
    setTimeout(() => window.dispatchEvent(new CustomEvent('linkhub:reveal-widget', { detail })), 450);
  }
}

// ---------- API ----------
export async function api(path, opts = {}) {
  const init = { method: opts.method || 'GET', headers: { ...authHeaders() }, signal: opts.signal };
  if (path.startsWith('/api/agent/')) {
    const idKey='linkhub.agent.workspace';
    let id=localStorage.getItem(idKey);
    if (!/^[a-f0-9]{32}$/.test(id||'')) {
      id=Array.from(crypto.getRandomValues(new Uint8Array(16)),b=>b.toString(16).padStart(2,'0')).join('');
      localStorage.setItem(idKey,id);
    }
    init.headers['X-LinkHub-Workspace']=id;
  }
  if (opts.keepalive) init.keepalive = true;
  if (opts.body !== undefined) {
    init.headers['Content-Type'] = 'application/json';
    init.body = JSON.stringify(opts.body);
  }
  const r = await fetch(path, init);
  let data = {};
  try { data = await r.json(); } catch (e) { /* 非 JSON 响应 */ }
  if (!r.ok || data.ok === false) {
    const msg = data.error || data.reason || data.detail || `HTTP ${r.status}（操作未确认生效）`;
    const err = new Error(msg);
    err.status = r.status;
    err.data = data;
    if (r.status === 403 && data.need_code) {
      err.needCode = true;
      onNeedCode();
    }
    throw err;
  }
  return data;
}

// ---------- 主题 ----------
const THEME_KEY = 'linkhub.theme';
function resolvedTheme(mode) {
  if (mode === 'auto') {
    return matchMedia('(prefers-color-scheme: dark)').matches ? 'dark' : 'light';
  }
  return mode === 'light' ? 'light' : 'dark';
}
// persist=false 用于 URL 指定的临时主题和跨窗口同步：只改本窗口，不回写共享存储
export function applyTheme(mode, persist = true) {
  const m = ['dark', 'light', 'auto'].includes(mode) ? mode : 'dark';
  if (persist) {
    try { localStorage.setItem(THEME_KEY, m); } catch (e) { /* 隐私模式 */ }
  }
  document.documentElement.dataset.theme = resolvedTheme(m);
  document.querySelectorAll('#themeSeg button, #themeSegSide button').forEach((b) => {
    b.classList.toggle('on', b.dataset.mode === m);
    b.setAttribute('aria-pressed', String(b.dataset.mode === m));
  });
  window.dispatchEvent(new CustomEvent('theme', { detail: { theme: resolvedTheme(m) } }));
}
/** @brief 其他窗口改了主题时跟随，主窗口与独立窗共用一份设置。 */
export function followThemeChanges() {
  window.addEventListener('storage', (e) => {
    if (e.key === THEME_KEY && e.newValue) applyTheme(e.newValue, false);
  });
}
export function currentTheme() {
  return document.documentElement.dataset.theme || 'dark';
}

// ---------- 导航与路由 ----------
// need：该页依赖的功能模块；未启用时导航项不显示
export const VIEWS = [
  { id: 'overview', name: '总览', group: '监控', need: 'monitor', icon: 'M3 12l9-9 9 9M5 10v10h14V10' },
  { id: 'telemetry', name: '遥测波形', group: '监控', need: 'monitor', icon: 'M3 12h4l3-8 4 16 3-8h4' },
  { id: 'packets', name: '原始数据包', group: '监控', need: 'monitor', icon: 'M3 4h18v6H3zM3 14h18v6H3zM7 7h1m-1 10h1m4-10h5m-5 10h5' },
  { id: 'mission', name: '任务飞行', group: '监控', need: 'monitor', icon: 'M4 20l4-14 12 6-16 8M8 6a2 2 0 1 0 0-4 2 2 0 1 0 0 4M20 12v-6l-4 1' },
  { id: 'params', name: '参数', group: '配置', need: 'params', icon: 'M12 8a4 4 0 100 8 4 4 0 000-8zM4 12h2m12 0h2M12 4v2m0 12v2' },
  { id: 'calib', name: '传感器校准', group: '配置', need: 'calib', icon: 'M12 3v18M3 12h18M6 6l12 12M18 6L6 18' },
  { id: 'analysis', name: '频域与调参', group: '分析', need: 'analysis', icon: 'M4 20V10m5 10V4m5 16v-7m5 7V8' },
  { id: 'record', name: '记录与回放', group: '分析', need: 'record', icon: 'M5 4h11l3 3v13H5zM9 9h6M9 13h6' },
  { id: 'agent', name: '天枢智能助手', group: '分析', need: 'agent', icon: 'M12 2l2.4 7.6L22 12l-7.6 2.4L12 22l-2.4-7.6L2 12l7.6-2.4z' },
  { id: 'diag', name: '固件诊断', group: '维护', need: 'diag', icon: 'M9 3h6v4H9zM6 7h12v14H6zM10 12h4' },
  { id: 'settings', name: '设置', group: '系统', need: null, icon: 'M12 9a3 3 0 100 6 3 3 0 000-6zM4 12h2m12 0h2M12 4v2m0 12v2' },
];

const loaded = new Map();
async function loadView(id) {
  if (!loaded.has(id)) {
    loaded.set(id, import(`./views/${id}.js`));
  }
  return loaded.get(id);
}

let viewRequest = 0;
let comparison=null;
export async function showView(id) {
  comparison?.end();
  const request = ++viewRequest;
  const def = VIEWS.find((v) => v.id === id) || VIEWS[0];
  if (def.need && !state.modules.includes(def.need)) {
    id = 'settings';
  }
  const content = $('content');
  if (state.viewCleanup) {
    try { state.viewCleanup(); } catch (e) { console.error(e); }
    state.viewCleanup = null;
  }
  state.view = id;
  content.className = 'content';
  content.setAttribute('aria-label', def.name);
  // 清掉上一页工作台写入的细网格列宽，加载提示和报错按单列铺满
  content.style.removeProperty('grid-template-columns');
  content.style.removeProperty('grid-auto-rows');
  content.innerHTML = '<div class="empty">加载中…</div>';
  markCurrentView();
  try { history.replaceState(null, '', `#/${id}`); } catch (e) { /* file:// */ }
  try {
    const mod = await loadView(id);
    if (request !== viewRequest) return;
    content.innerHTML = '';
    const cleanup = await mod.render(content);
    if (request !== viewRequest) return;
    if (typeof cleanup === 'function') state.viewCleanup = cleanup;
  } catch (err) {
    console.error(err);
    if (request !== viewRequest) return;
    content.innerHTML = `<div class="alert bad full">页面加载失败：${esc(err.message)}</div>`;
  }
  closeDrawer();
}

function markCurrentView() {
  for (const link of document.querySelectorAll('#nav .nav-item')) {
    const current = link.dataset.id === state.view;
    link.classList.toggle('on', current);
    if (current) link.setAttribute('aria-current', 'page');
    else link.removeAttribute('aria-current');
  }
}

function buildNav() {
  const nav = $('nav');
  if (!nav) return;
  const enabled = new Set(state.modules);
  let html = '';
  let group = '';
  for (const v of VIEWS) {
    if (v.need && !enabled.has(v.need)) continue;
    if (v.group !== group) {
      group = v.group;
      html += `<div class="nav-group">${group}</div>`;
    }
    html += `<a class="nav-item" data-id="${v.id}" href="#/${v.id}">
      <svg class="ico" viewBox="0 0 24 24" fill="none" stroke="currentColor"
        stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round">
        <path d="${v.icon}"/></svg>
      <span>${v.name}</span></a>`;
  }
  put(nav, html);
  markCurrentView();
}

export function refreshNav() {
  buildNav();
  const cur = VIEWS.find((v) => v.id === state.view);
  if (cur && cur.need && !state.modules.includes(cur.need)) {
    showView('settings');
  }
}

// ---------- 抽屉（窄屏侧栏） ----------
const narrowSidebar = matchMedia('(max-width: 1000px), (pointer:coarse)');
function syncShellButtons() {
  const topHidden = document.body.classList.contains('ui-top-hidden');
  const sideOpen = narrowSidebar.matches ? $('side').classList.contains('open') : !document.body.classList.contains('ui-side-hidden');
  $('sideTop').textContent = topHidden ? '展开顶栏' : '收起顶栏';
  $('sideTop').setAttribute('aria-expanded', String(!topHidden));
  $('btnMenu').setAttribute('aria-expanded', String(sideOpen));
  $('btnMenu').setAttribute('aria-label', sideOpen ? '收起侧栏' : '展开侧栏');
  $('workspaceMenu').setAttribute('aria-expanded', String(sideOpen));
}
function openDrawer() {
  $('side').classList.add('open');
  $('scrim').classList.add('open');
  syncShellButtons();
}
function closeDrawer() {
  $('side').classList.remove('open');
  $('scrim').classList.remove('open');
  syncShellButtons();
}

// ---------- 模块状态 ----------
// 启用模块集合变化时派发 linkhub:modules，工作台据此挂上新面板、卸下失去依赖的面板
function setModules(list) {
  const next = list.slice().sort();
  if (next.join(',') === state.modules.join(',')) return false;
  state.modules = next;
  window.dispatchEvent(new Event('linkhub:modules'));
  return true;
}
function paintModeChip() {
  const chip = $('modeChip');
  if (!chip) return;
  const n = state.modules.length;
  const total = state.allModules?.length || 0;
  const name = n <= 1 ? '纯中转' : (total && n >= total ? '全功能' : `${n} 个模块`);
  chip.textContent = name;
  chip.title = `已启用：${state.modules.join(', ')}`;
}
export async function loadModules() {
  const d = await api('/api/modules');
  state.allModules = d.all?.modules || [];
  state.profiles = d.all?.profiles || [];
  setModules(d.enabled || []);
  paintModeChip();
  refreshNav();
}

export function hasModule(id) {
  return state.modules.includes(id);
}

// ---------- WebSocket ----------
let ws = null;
let wsTimer = null;
const listeners = new Set();
let rafPending = false;

export function onTick(fn) {
  listeners.add(fn);
  return () => listeners.delete(fn);
}

// 各面板共用当前 WebSocket。只在通道并集发生变化时通知服务端，关闭一张卡不会影响其他卡。
const waveListeners = new Map();
let waveSignature = '';
function syncWaveChannels() {
  if (!ws || ws.readyState !== WebSocket.OPEN) return;
  const keys = new Set();
  if (!document.hidden) {
    for (const channels of waveListeners.values()) for (const key of channels) keys.add(key);
  }
  const channels = [...keys].sort();
  const signature = channels.join(',');
  if (waveSignature === signature) return;
  ws.send(JSON.stringify({type: 'wave_sub', on: channels.length > 0, channels}));
  waveSignature = signature;
}
document.addEventListener('visibilitychange', syncWaveChannels);

export function setWaveChannels(listener, channels) {
  if (channels?.size) waveListeners.set(listener, channels);
  else waveListeners.delete(listener);
  syncWaveChannels();
}

/** 页面切到后台时停止重绘：浏览器本来就会节流，但省下的是自己的 CPU */
export function isHidden() {
  return document.hidden;
}

/** 把重绘合并到下一帧：10Hz 的 tick 不会在同一帧里把 DOM 写多遍 */
function scheduleFlush() {
  if (rafPending) return;
  rafPending = true;
  requestAnimationFrame(() => {
    rafPending = false;
    if (document.hidden) return;
    // 一帧内收到多拍时取最后一拍，避免首拍数值配上末拍时间戳。
    const snapshot = lastMessage;
    listeners.forEach((fn) => {
      try { fn(snapshot); } catch (e) { console.error(e); }
    });
  });
}

// 顶栏链路灯：WebSocket 通断 + 串口是否在出数，两级合成一个灯。
// 只报 WS 通会掩盖「服务活着但串口死了」——那正是台架最需要一眼看到的故障。
let wsOn = false;
let wsOpenedAt = 0;
let lastTickAt = null;
let receivedTick = false;
let paintDiagnostic = null;
let lastStatusLive = false;
function setLink(on) {
  wsOn = on;
  wsOpenedAt = on ? performance.now() : 0;
  lastTickAt = null;
  renderTop();
}
export function hasLiveStatus() {
  return wsOn && lastTickAt !== null && performance.now() - lastTickAt <= 3000;
}
export function replayLabel(rep) {
  if (rep.error) return '回放异常';
  if (rep.finished) return '回放结束';
  return rep.paused ? '回放暂停' : '回放中';
}
export function linkHealth() {
  const s = state.status || {};
  if (!wsOn) return receivedTick
    ? { cls: 'bad', txt: '服务断开', tip: '正在尝试恢复与 LinkHub 的连接。' }
    : { cls: 'warn', txt: '等待服务', tip: '正在建立与 LinkHub 的连接。' };
  if (!hasLiveStatus()) return { cls: 'warn', txt: '等待状态', tip: '已连接服务，等待新的状态快照。' };
  if (s.replay?.on) return { cls: 'on', txt: replayLabel(s.replay), tip: '主飞行显示器与飞行状态读取日志样本。', telemetry: true };
  if (s.hil) {
    const valid = s.running && s.last_rx_age_ms != null && s.last_rx_age_ms <= 350 && s.fps > 0;
    return { cls: valid ? 'on' : 'warn', telemetry:valid,
      txt: valid ? (s.hil.mode==='auto'?'自动 HIL':'真遥控 HIL') : s.frames_total?'HIL 断流':'HIL 待帧',
      tip: '仿真机提供传感器，飞控计算导航与控制。板端电源为实测值，物理执行器禁用。' };
  }
  if (s.mirror) return {cls:s.fps?'on':'warn',txt:s.fps?'只读镜像':'镜像停流',telemetry:!!s.fps,
    tip:'原 LinkHub 占用串口。此窗口只接收同机遥测，可录放、离线规划和虚拟飞行。'};
  if (s.link_state === 'reconnecting') {
    return { cls: 'warn', txt: '重连中', tip: 'LinkHub 正在自动重开串口。' };
  }
  if (!s.running) return { cls: 'bad', txt: '串口未连', tip: 'LinkHub 服务已就绪，可选择串口连接。' };
  const age = s.last_rx_age_ms;
  if (s.mode === 'dbg') return { cls: 'warn', txt: 'DBG 调试', tip: '当前处于调试模式，遥测分发暂停。' };
  if (age == null || age > 1500) {
    return { cls: 'warn', txt: age == null ? '等待数据' : '数据停滞', tip: '串口已打开，等待收到新的字节。' };
  }
  if (Array.isArray(s.modules) && !s.modules.includes('monitor')) {
    return { cls: 'on', txt: '纯中转', tip: '串口有新字节，纯中转模式按字节分发。' };
  }
  if (!(s.fps > 0)) return { cls: 'warn', txt: '无有效帧', tip: '串口近期收到字节，最近一秒未解析出有效遥测帧。' };
  return { cls: 'on', txt: '遥测在线', tip: '正在收到有效遥测帧。', telemetry: true };
}
function paintLink() {
  const p = $('pLink');
  if (!p) return;
  const h = linkHealth();
  const dot = p.querySelector('.dot');
  if (dot.className !== 'dot ' + h.cls) dot.className = 'dot ' + h.cls;
  const sim=String(state.status?.protocol).toLowerCase()==='sim';
  setText($('pLinkTxt'), sim && h.txt==='遥测在线' ? '模拟数据' : h.txt);
  p.title = h.tip;
}

// 重连退避：1.5 s 起每次 ×1.6，封顶 15 s；连上后复位。页面在后台时不重连，回到前台立即重连。
const WS_DELAY_MIN = 1500;
const WS_DELAY_MAX = 15000;
let wsDelay = WS_DELAY_MIN;
let wsEverOpened = false;
function scheduleConnect() {
  if (wsTimer || document.hidden) return;
  wsTimer = setTimeout(() => { wsTimer = null; connectWS(); }, wsDelay);
  wsDelay = Math.min(WS_DELAY_MAX, Math.round(wsDelay * 1.6));
}
function connectWS() {
  if (ws && ws.readyState < WebSocket.CLOSING) return;
  clearTimeout(wsTimer);
  wsTimer = null;
  const proto = location.protocol === 'https:' ? 'wss' : 'ws';
  try { ws = new WebSocket(`${proto}://${location.host}/ws`); }
  catch (e) { scheduleConnect(); return; }
  const socket = ws;
  socket.onopen = () => {
    if (ws !== socket) return;
    wsDelay = WS_DELAY_MIN;
    const reconnected = wsEverOpened;
    wsEverOpened = true;
    setLink(true);
    waveSignature = '';
    syncWaveChannels();
    // 服务重启或断线期间串口可能热插拔，重连后刷新一次串口列表
    if (reconnected) window.dispatchEvent(new Event('linkhub:reconnected'));
  };
  socket.onclose = () => {
    if (ws !== socket) return;
    setLink(false);
    scheduleConnect();
  };
  socket.onerror = () => socket.close();
  socket.onmessage = (ev) => {
    if (ws !== socket) return;
    let m;
    try { m = JSON.parse(ev.data); } catch (e) { return; }
    if (m.type === 'wave') {
      if (document.hidden) return;
      // 高频增量直接同步派发给波形订阅者：只写轻量缓冲，重绘由各自的 rAF 调度，不阻塞 WS 回调。
      waveListeners.forEach((channels, fn) => {
        try { fn(m); } catch (e) { console.error(e); }
      });
      return;
    }
    if (m.type !== 'tick') return;
    lastTickAt = performance.now();
    receivedTick = true;
    // 只存数据，重绘交给下一帧
    state.ages = m.ages || {};
    state.tickTs = Number.isFinite(Number(m.ts)) ? Number(m.ts) : Date.now() / 1000;
    state.tickRecvAt = lastTickAt;
    state.status = m.status || {};
    state.tele = m.telemetry || {};
    state.funcs = m.functions || {};
    state.alarms = m.alarms || null;
    state.dbg = m.dbg || null;
    lastMessage = m;
    renderTop();
    scheduleFlush();
  };
}
// 断线或快照停发时 tick 不再到来；看门狗用最后一拍重放一次，面板借此按 isStale 置灰
let lastMessage = null;

/** 启动 WebSocket（主界面与独立窗口共用；重复调用不会建两条连接） */
export function startWS() {
  if (!ws || ws.readyState > 1) connectWS();
  if (!startWS._timer) {
    // 看门狗：连接在但 3 s 没有快照就主动断开重来；连接已断且没有排队的重连时补排一次
    startWS._timer = setInterval(() => {
      if (!hasLiveStatus() && wsOn && performance.now() - (lastTickAt ?? wsOpenedAt) > 3000) ws.close();
      else if (!ws || ws.readyState >= WebSocket.CLOSING) scheduleConnect();
      if (!hasLiveStatus()) {
        renderTop();
        if (lastMessage) scheduleFlush();
      }
    }, 1500);
    document.addEventListener('visibilitychange', () => {
      if (document.hidden || (ws && ws.readyState < WebSocket.CLOSING)) return;
      wsDelay = WS_DELAY_MIN;
      connectWS();
    });
  }
}

function renderHilSource(s, live) {
  const strip = $('hilStrip');
  if (!strip) return;
  const mode = s.hil?.mode || s.replay?.hil;
  strip.hidden = !mode;
  document.body.classList.toggle('hil-session',!!s.hil);
  if (!mode) return;
  const replay = !!s.replay?.on, sample = replay ? state.tele.replay : state.tele[134];
  const stale = !live || (!replay && (!sample || isStale(134)));
  strip.dataset.stale = String(stale);
  const label = mode==='pilot'?'真遥控 HIL':'自动 HIL';
  setText($('hilSource'),label + (replay?' · 回放':stale?(s.frames_total?' · 断流':' · 待帧'):' · 禁止物理输出'));
  setText($('hilOrigin'), sample?.hil_legacy?'历史真遥控记录 · 无板端传感器快照':'模拟传感器　飞控估计　' + (mode==='pilot'?'实体遥控':'模拟遥控') + '　实板电源');
  const channel = replay ? state.tele.replay : state.tele[6];
  const armed = channel?.unlocked;
  setText($('hilFlow'),stale || !sample ? '' : (armed?'虚拟解锁':'上锁') + ' · ' + num(sample.hil_time_ms/1000,2) + ' s');
}

function renderTop() {
  const s = state.status || {};
  const live = hasLiveStatus();
  if (lastStatusLive !== live) {
    lastStatusLive = live;
    window.dispatchEvent(new Event('linkavailability'));
  }
  paintLink();
  renderHilSource(s,live);
  const playing = live && s.replay?.on;
  $('pLink')?.toggleAttribute('data-sim', !!(live && s.running && !playing && (s.hil || String(s.protocol).toLowerCase()==='sim')));
  const source = s.protocol === 'mavlink' ? 'MAVLink' : s.protocol === 'anocom' ? 'AnoCom' : '';
  setText($('pDevice'), playing ? (s.replay.speed === 0 ? '整段' : `${s.replay.speed || 1}×`) : live && s.running ? [s.port, source].filter(Boolean).join(' · ') : '');
  const decoding = live && s.running && s.mode !== 'dbg' && s.modules?.includes('monitor');
  setText($('pFps'), decoding ? num(s.fps, 0) + ' fps' : '—');
  setText($('pAge'), live && s.running && s.last_rx_age_ms != null ? num(s.last_rx_age_ms, 0) + ' ms' : '—');
  setText($('pMode'), live && s.running && !decoding ? (s.mode === 'dbg' ? 'DBG' : '中转') : '');
  const b = s.build || {};
  const tag = b.tag && (b.kind !== 'release' || b.mismatch) ? '+' + b.tag : (b.kind === 'source' ? '+src' : '');
  setText($('ver'), (s.gateway?'机载网关 · ':'') + 'v' + (s.version || '—') + tag);
  const verEl = $('ver');
  if (verEl) verEl.title = b.kind === 'source'
    ? '源码运行（未封装发行包）'
    : ['类型：' + (b.kind === 'release' ? '正式发行包' : '测试包（非正式发行）'), '提交：' + (b.commit || b.short || '未知'),
       '未提交改动：' + (b.dirty ? '有（dirty）' : '无'), '构建时间：' + (b.built_at || '未知'),
       b.shell_version ? 'Tauri 壳版本：' + b.shell_version : ''].filter(Boolean).join('\n');
  const session = $('pSession');
  if (session) {
    session.toggleAttribute('data-recording', !!(live && s.record?.on));
    const labels = [];
    if (live && s.record?.on) labels.push('录制中');
    if (playing) labels.push(replayLabel(s.replay));
    session.hidden = !labels.length;
    setText(session, labels.join(' · '));
  }
  renderConnectBtn();
  paintDiagnostic?.();
  // 模块在运行中被切换（别的页面或 CLI 改的），同步导航与工作台
  if (live && Array.isArray(s.modules) && setModules(s.modules)) {
    paintModeChip();
    refreshNav();
    loadModules().catch(() => {});
  }
}

/** @brief 判断当前状态是否可供实时仪表或回放仪表使用。 */
export function hasCurrentTelemetry() {
  const health = linkHealth();
  return !!health.telemetry;
}

// ---------- 串口 ----------
let portScan = false;
let connectionAction = '';
let portsError = '';
let portsScanned = false;

// silent：重连后或下拉框获得焦点时的后台刷新，失败不弹错误提示；串口已打开时不刷新
// 静默刷新不置 portScan：否则 renderConnectBtn 会禁用刚获得焦点的下拉框，把焦点弹走
let lastPortsAt = 0;
let silentScan = false;
let portsSignature = '';
async function loadPorts(probe = false, silent = false) {
  const sel = $('portSel');
  if (!sel || portScan || silentScan || connectionAction) return;
  if (silent && (state.status?.running || performance.now() - lastPortsAt < 3000)) return;
  lastPortsAt = performance.now();
  const selected = sel.value;
  const baud = $('baudSel');
  if (silent) silentScan = true;
  else { portScan = true; renderTop(); }
  try {
    const query = new URLSearchParams({ probe, baud: baud.value, protocol: $('protocolSel').value });
    const d = await api('/api/discover?' + query, { signal: AbortSignal.timeout(30000) });
    const items = d.serial || [];
    portsError = '';
    if (d.current?.baud && !Array.from(baud.options).some((o) => Number(o.value) === d.current.baud)) {
      baud.add(new Option(String(d.current.baud)));
    }
    if (!portsScanned && d.current?.baud) baud.value = String(d.current.baud);
    if (!portsScanned && d.current?.protocol) $('protocolSel').value = d.current.protocol;
    portsScanned = true;
    // 静默刷新且列表没变时不重建选项，正展开的下拉框不会被收起
    const signature = items.map((it) => it.device + '|' + (it.desc || '')).join(',');
    if (silent && signature === portsSignature) return;
    portsSignature = probe ? '' : signature;
    sel.replaceChildren(...items.map((it) => {
      const detail = !probe ? '' : it.fps >= 0 ? it.fps + ' fps' : it.error || '';
      const desc = (it.desc || '').replace(/\(COM\d+\)/g, '').trim();
      const option = new Option([it.device, detail, desc].filter(Boolean).join(' · '), it.device);
      option.title = option.textContent;
      return option;
    }));
    const preferred = d.current?.running ? d.current.port : selected || d.current?.port;
    if (items.some((it) => it.device === preferred)) sel.value = preferred;
    if (!items.length) sel.add(new Option('无候选串口', ''));
    if (probe) toast(items.length ? '探测完成 · ' + items.length + ' 个串口' : '未发现串口');
  } catch (e) {
    // 只有一次都没成功过才锁住「连接」；之前已拿到的列表继续可用
    portsError = portsScanned ? '' : e.message;
    if (!portsScanned) sel.replaceChildren(new Option('发现失败，点「探测」重试', ''));
    if (!silent) toast('串口发现失败 · ' + e.message, 'err');
  } finally {
    if (silent) silentScan = false;
    else portScan = false;
    renderTop();
  }
}

function renderConnectBtn() {
  const btn = $('btnConnect');
  if (!btn) return;
  const live = hasLiveStatus();
  const running = live && !!state.status?.running;
  const sel = $('portSel'), baud = $('baudSel'), probe = $('btnProbe');
  const busy = !!connectionAction || portScan;
  setText(btn, connectionAction || (running ? '断开' : '连接'));
  btn.className = running ? 'ghost' : 'primary';
  if (state.status?.mirror) setText(btn,'接入 UART8');
  btn.disabled = !!state.status?.hil || !live || busy || (!running && (!sel.value || !!portsError));
  sel.disabled = running || busy;
  if (state.status?.gateway) {baud.value='4000000';$('protocolSel').value='anocom';}
  baud.disabled = !!state.status?.gateway || running || busy;
  $('protocolSel').disabled = !!state.status?.gateway || running || busy;
  probe.disabled = !live || running || busy;
  setText(probe, portScan ? '探测中…' : '探测');
  document.body.classList.toggle('link-off', !running);
}

async function doConnect(reconnect = false) {
  if (!hasLiveStatus() || $('btnConnect').disabled) return;
  if (state.status?.mirror) {
    if (!await askConfirm('确认已在地面上锁、断开全部执行负载并退出原串口服务。接入将替换当前镜像，不会复位飞控或切换飞行模式。', {title:'接入已绑定的 UART8',okText:'确认直连'}))return;
    try {
      const ports=(await api('/api/ports')).ports;
      if(ports.length!==1)throw Error('未找到已绑定的飞控 USB');
      const updated=await api('/api/link/connect',{method:'POST',body:{port:ports[0].device,baud:4000000,protocol:'anocom'}});
      state.status={...state.status,...updated};renderTop();toast('当前会话已直连 UART8');return;
    } catch(e){toast(e.message,'err');return;}
  }
  const disconnect = !reconnect && !!state.status?.running;
  const port = reconnect ? state.status?.port : $('portSel').value;
  const baud = reconnect ? state.status?.baud : Number($('baudSel').value);
  const protocol = reconnect ? state.status?.protocol : $('protocolSel').value;
  const verb = reconnect ? '重新连接' : disconnect ? '断开' : '连接';
  connectionAction = verb + '中…';
  renderTop();
  let message;
  let failed = false;
  try {
    const body = disconnect ? undefined : { port, baud, protocol };
    const result = await api('/api/link/' + (disconnect ? 'disconnect' : 'connect'), { method: 'POST', body });
    if (hasLiveStatus()) state.status = { ...state.status, ...result };
    message = disconnect ? '已断开串口' : '串口已打开 · ' + port + ' @ ' + baud;
  } catch (e) {
    failed = true;
    message = verb + '失败 · ' + e.message;
  } finally {
    connectionAction = '';
    renderTop();
  }
  if (!$('linkDiag')?.open) toast(message, failed ? 'err' : '');
  return { message, failed };
}

export function openLinkDiag() {
  if ($('linkDiag')) return;
  const diag = mountLinkDiagnostic({
    api, copyText, setText, num, state, hasLiveStatus, linkHealth,
    connection: () => ({ busy: !!connectionAction || portScan, action: connectionAction }),
    doConnect,
    selectPort: () => ($('portSel').value ? $('portSel') : $('btnProbe')).focus(),
  });
  paintDiagnostic = diag.render;
  diag.dialog.addEventListener('close', () => {
    if (paintDiagnostic === diag.render) paintDiagnostic = null;
  }, { once: true });
}

// ---------- 通用弹层关闭 ----------
// <dialog> 走 close()，由 close 事件负责移除和归还焦点；其他弹层直接移除
export function closeModal(id) {
  const el = document.getElementById(id);
  if (!el) return;
  if (el.tagName === 'DIALOG' && el.open) el.close();
  else el.remove();
}

// ---------- 命令面板（Ctrl+K） ----------
// 所有跨页动作收进一个可搜索入口：切页 / 主题 / 缩放 / 连接 / 录制 / 诊断。
// 键盘全程可用：↑↓ 选、Enter 执行、Esc 关；鼠标点也行。
function paletteCommands() {
  const cmds = [];
  for (const v of VIEWS) {
    if (v.need && !state.modules.includes(v.need)) continue;
    cmds.push({ name: `前往：${v.name}`, kw: v.id, group: '页面', fn: () => showView(v.id) });
  }
  if(comparison&&$('content').querySelector('.widget')){
    cmds.push({name:'专注对照 · 选择面板',kw:'compare focus 并排 放大',group:'查看',fn:comparison.open});
    for(const card of $('content').querySelectorAll(':scope > .widget')){
      const name=card.querySelector('.hd h3')?.textContent;
      if(name)cmds.push({name:`专注查看 · ${name}`,kw:`focus ${card.dataset.id}`,group:'查看',fn:()=>comparison.show([card])});
    }
  }
  cmds.push({name:'飞控启动模式',kw:'hil 真遥控 复位 自动 正常飞行 台架',group:'查看',fn:()=>$('bootModes').click()});
  cmds.push({name:'打开飞行数字孪生',kw:'twin sil hil 三维 3d 虚拟仿真',group:'查看',fn:()=>$('flightTwin').click()});
  cmds.push({name:'打开 AR 空间卡片',kw:'pico webxr 头显',group:'查看',fn:()=>$('liveAR').click()});
  cmds.push({name:'自定义指标栏',kw:'pin 固定 读数 趋势 排序',group:'查看',fn:()=>$('pinSetup').click()});
  cmds.push({name:'我的工作区',kw:'workspace 收藏 切换 布局',group:'查看',fn:()=>$('workspaceOpen').click()});
  cmds.push(
    { name: '主题：深色', kw: 'dark theme', group: '界面', fn: () => applyTheme('dark') },
    { name: '主题：浅色', kw: 'light theme', group: '界面', fn: () => applyTheme('light') },
    { name: '主题：跟随系统', kw: 'auto theme', group: '界面', fn: () => applyTheme('auto') },
    { name: '界面放大 5%', kw: 'zoom +', group: '界面', fn: () => setUiScale(getUiScale() + 0.05) },
    { name: '界面缩小 5%', kw: 'zoom -', group: '界面', fn: () => setUiScale(getUiScale() - 0.05) },
    { name: '恢复当前屏幕推荐比例', kw: 'zoom 0', group: '界面', fn: () => setUiScale(null) },
    { name: '恢复本页默认布局', kw: 'reset layout', group: '界面', fn: () => { resetLayoutSafe(); } },
    { name: '用系统浏览器打开本页', kw: 'browser external', group: '界面', fn: () => openExternal(location.href) },
    { name: '链路诊断', kw: 'link doctor diag', group: '链路', fn: () => openLinkDiag() },
    { name: '连接与串口设置', kw: 'connect disconnect probe serial', group: '链路', fn: () => {
      if (!hasLiveStatus() || state.status?.running) openLinkDiag();
      else ($('portSel').value ? $('portSel') : $('btnProbe')).focus();
    } },
    { name: '快捷键帮助', kw: 'help keys ?', group: '帮助', fn: () => openHelp() },
    { name: '重看新手引导', kw: 'onboarding guide', group: '帮助', fn: () => openOnboard(true) },
  );
  if (state.modules.includes('record')) {
    if (hasLiveStatus() && state.status.record?.on) {
      cmds.push({ name: '停止录制', kw: 'record stop', group: '记录', fn: () => recordCtl('stop') });
    } else if (hasCurrentTelemetry() && !state.status.replay?.on) {
      cmds.push({ name: '开始录制遥测 ULog', kw: 'record start', group: '记录', fn: () => recordCtl('start') });
    }
    if (hasLiveStatus() && state.status.replay?.on) {
      cmds.push({ name: '停止回放', kw: 'replay stop', group: '记录', fn: () => recordCtl('replay_stop') });
    }
  }
  if (state.modules.includes('alarm')) {
    cmds.push({ name: '清空报警事件', kw: 'alarms clear', group: '维护', fn: async () => {
      try { await api('/api/alarms/clear', { method: 'POST' }); toast('报警事件已清空'); }
      catch (e) { toast('清空失败：' + e.message, 'err'); }
    } });
  }
  return cmds;
}
async function recordCtl(act) {
  try {
    await api('/api/record/' + act, { method: 'POST', body: act === 'start' ? {format:'ulg'} : {} });
    toast(act === 'start' ? '已开始录制' : act === 'stop' ? '已停止录制' : '已停止回放');
  } catch (e) { toast('操作失败：' + e.message, 'err'); }
}
function resetLayoutSafe() {
  // layout.js 的 resetLayout 只清存储；重渲染当前页才看得见效果
  import('./layout.js').then((m) => {
    m.resetLayout(state.view);
    showView(state.view);
    toast('已恢复默认布局');
  });
}

let palState = null;
export function openPalette() {
  if ($('palette')) return;
  const wrap = document.createElement('dialog');
  wrap.className = 'command-dialog';
  wrap.id = 'palette';
  wrap.setAttribute('aria-label', '搜索命令');
  const returnFocus = document.activeElement;
  wrap.innerHTML = `<div class="palette-card">
    <input id="palInput" type="search" aria-label="命令或页面名" placeholder="输入命令或页面名…" autocomplete="off">
    <div class="pal-list" id="palList"></div>
    <div class="pal-foot">↑↓ 选择 · Enter 执行 · Esc 关闭 <span class="pal-shortcut">共 <b id="palCount">0</b> 条</span></div>
  </div>`;
  document.body.appendChild(wrap);
  const input = wrap.querySelector('#palInput');
  const list = wrap.querySelector('#palList');
  const all = paletteCommands();
  palState = { items: all, sel: 0, returnFocus };
  const paint = () => {
    const q = input.value.trim().toLowerCase();
    const terms = q.split(/\s+/).filter(Boolean);
    const items = all.filter((c) => terms.every((term) => (c.name + ' ' + c.kw + ' ' + c.group).toLowerCase().includes(term)));
    palState.items = items;
    palState.sel = Math.min(palState.sel, Math.max(0, items.length - 1));
    setText(wrap.querySelector('#palCount'), String(items.length));
    let html = '';
    let group = '';
    items.forEach((c, i) => {
      if (c.group !== group) { group = c.group; html += `<div class="pal-group">${esc(group)}</div>`; }
      html += `<button class="pal-item ${i === palState.sel ? 'sel' : ''}" data-i="${i}">${esc(c.name)}</button>`;
    });
    if (!items.length) html = '<div class="empty">没有匹配的命令，试试“对照”“AR”或“主题”</div>';
    list.innerHTML = html;
    list.querySelector('.pal-item.sel')?.scrollIntoView({ block: 'nearest' });
  };
  const run = (i) => {
    const c = palState.items[i];
    if(!c)return;
    closePalette();
    if (c) c.fn();
  };
  input.addEventListener('input', () => { palState.sel = 0; paint(); });
  input.addEventListener('keydown', (ev) => {
    if (ev.isComposing || ev.keyCode === 229) return;
    if (ev.key === 'ArrowDown') { ev.preventDefault(); palState.sel = Math.max(0,Math.min(palState.sel + 1, palState.items.length - 1)); paint(); }
    else if (ev.key === 'ArrowUp') { ev.preventDefault(); palState.sel = Math.max(palState.sel - 1, 0); paint(); }
    else if (ev.key === 'Enter') { ev.preventDefault(); run(palState.sel); }
    else if (ev.key === 'Escape') { ev.preventDefault(); ev.stopPropagation(); closePalette(); }
  });
  list.addEventListener('click', (ev) => {
    const b = ev.target.closest('.pal-item');
    if (b) run(Number(b.dataset.i));
  });
  wrap.addEventListener('click', (ev) => { if (ev.target === wrap) closePalette(); });
  wrap.addEventListener('cancel', (ev) => { ev.preventDefault(); closePalette(); });
  paint();
  wrap.showModal();
  input.focus();
}
export function closePalette() {
  const dialog = $('palette');
  dialog?.close();
  dialog?.remove();
  palState?.returnFocus?.focus();
  palState = null;
}

// ---------- 快捷键帮助 ----------
export function openHelp() {
  closeModal('helpModal');
  const rows = [
    ['Ctrl+K', '命令面板'],
    ['Ctrl+1…8', '按顺序切页面（总览/波形/参数/校准/分析/记录/诊断/设置）'],
    ['Ctrl+Alt+= / - / 0', '界面放大 / 缩小 / 重置'],
    ['Esc', '关闭面板 / 弹层 / 抽屉'],
    ['?', '本帮助'],
    ['拖标题栏 / 右边缘 / 下边缘 / 右下角', '移动 / 调宽 / 调高 / 缩放面板'],
    ['⧉ / ✕', '面板弹独立窗 / 隐藏（可撤销）'],
    ['Shift+拖拽（曲线）', '选区测量 Δt / Δv'],
    ['单击数值', '复制该数值'],
  ];
  const m = modalDialog('helpModal', 'helpTitle');
  m.innerHTML = `<div class="modal-card">
    <div class="hd"><h3 id="helpTitle">快捷键与手势</h3><div class="spacer"></div><button class="mini" data-x aria-label="关闭">✕</button></div>
    <div class="bd"><table class="help-table"><tbody>
      ${rows.map(([k, v]) => `<tr><td><kbd>${esc(k)}</kbd></td><td>${esc(v)}</td></tr>`).join('')}
    </tbody></table></div></div>`;
  m.addEventListener('click', (ev) => {
    if (ev.target === m || ev.target.closest('[data-x]')) m.close();
  });
  m.showModal();
  m.querySelector('[data-x]').focus();
}

/** @brief 建一个模态 <dialog>：浏览器负责焦点限制和 Esc，关闭后移除节点并归还焦点。 */
function modalDialog(id, labelId) {
  const m = document.createElement('dialog');
  m.className = 'modal-dialog';
  m.id = id;
  m.setAttribute('aria-labelledby', labelId);
  const returnFocus = document.activeElement;
  m.addEventListener('close', () => { m.remove(); returnFocus?.focus?.(); }, { once: true });
  document.body.appendChild(m);
  return m;
}

// ---------- 首跑引导 ----------
// 只弹一次（localStorage 记版本）。把这次踩过的坑前置成 30 秒说明：
// 端口顺延、助手怎么填、面板怎么拼、命令面板在哪。
const ONBOARD_KEY = 'linkhub.onboard';
export function openOnboard(force = false) {
  if (!force) {
    try { if (localStorage.getItem(ONBOARD_KEY)) return; } catch (e) { return; }
  }
  closeModal('onboard');
  const m = modalDialog('onboard', 'onboardTitle');
  // 任意方式关闭（含 Esc）都记为已看过
  m.addEventListener('close', () => {
    try { localStorage.setItem(ONBOARD_KEY, '1'); } catch (e) { /* 隐私模式 */ }
  }, { once: true });
  m.innerHTML = `<div class="modal-card">
    <div class="hd"><h3 id="onboardTitle">欢迎用 LinkHub</h3><div class="spacer"></div><button class="mini" data-x aria-label="关闭">✕</button></div>
    <div class="bd">
      <div class="onb-list">
        <div class="onb-item"><b>串口只归 LinkHub</b><span>它独占数传串口，再分三路 UDP：本机地面站、匿名助手、局域网广播。其他软件别再直接开 COM。</span></div>
        <div class="onb-item"><b>端口被占会自动顺延</b><span>实际端口以「链路状态」面板和顶栏灯诊断为准，不要背固定数字。</span></div>
        <div class="onb-item"><b>匿名助手这样填</b><span>绑定端口＝链路面板的「助手」口；远端＝127.0.0.1:「回程」口；勾「自动」。链路面板里有一键复制。</span></div>
        <div class="onb-item"><b>面板自由拼</b><span>拖标题栏移动、拖边缘缩放、⧉ 弹独立窗放第二块屏；✕ 隐藏后可撤销。Ctrl+K 打开命令面板。</span></div>
      </div>
      <div class="toolbar" style="margin:14px 0 0">
        <button class="primary" data-act="ok">开始使用</button>
        <button class="ghost" data-act="keys">看快捷键</button>
      </div>
    </div></div>`;
  m.addEventListener('click', (ev) => {
    if (ev.target === m || ev.target.closest('[data-x]') || ev.target.closest('[data-act=ok]')) {
      m.close();
      return;
    }
    if (ev.target.closest('[data-act=keys]')) {
      m.close();
      openHelp();
    }
  });
  m.showModal();
  m.querySelector('[data-act=ok]').focus();
}

// ---------- 启动 ----------
async function boot() {
  const urlTheme = (new URLSearchParams(location.search).get('theme') || '').toLowerCase();
  let saved = 'dark';
  try { saved = localStorage.getItem(THEME_KEY) || 'dark'; } catch (e) { /* 忽略 */ }
  // URL 指定的主题只作用于本窗口，不改共享设置
  if (['dark', 'light', 'auto'].includes(urlTheme)) applyTheme(urlTheme, false);
  else applyTheme(saved);
  followThemeChanges();
  loadUiPrefs();
  setupDisplay();
  setupSidebarResize();
  setupFullscreen();

  const onThemeClick = (ev) => {
    const b = ev.target.closest('button[data-mode]');
    if (b) applyTheme(b.dataset.mode);
  };
  $('themeSeg').addEventListener('click', onThemeClick);
  $('themeSegSide').addEventListener('click', onThemeClick);
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => {
    if ($('themeSeg').querySelector('[data-mode=auto].on')) applyTheme('auto',false);
  });
  const toggleSide = () => {
    if (narrowSidebar.matches) {
      if ($('side').classList.contains('open')) closeDrawer(); else openDrawer();
    } else {
      toggleUiPref('sideHidden');
      requestResize();
    }
  };
  syncShellButtons();
  narrowSidebar.addEventListener('change', closeDrawer);
  $('btnMenu').addEventListener('click', toggleSide);
  $('workspaceMenu').addEventListener('click', toggleSide);
  setupZoomControls($('sideZoom'));
  $('sideClose').addEventListener('click', toggleSide);
  if($('compareOpen'))import('./compare.js').then(({setupComparison})=>{
    comparison=setupComparison(requestResize,closeDrawer,toast);
  });
  $('flightTwin')?.addEventListener('click', () => {
    closeDrawer();
    openExternal(new URL('/twin.html', location.href).href);
  });
  for(const [id,mode] of [['bootModes',''],['pilotTraining','pilot'],['strictHil','auto']]) {
    $(id)?.addEventListener('click',()=>{
      const url=new URL('/twin.html?source=pilot',location.href);
      if(mode)url.searchParams.set('mode',mode);
      closeDrawer();openExternal(url.href);
    });
  }
  $('liveAR')?.addEventListener('click', () => {
    closeDrawer();
    openExternal(new URL('/ar.html', location.href).href);
  });
  $('sideSearch').addEventListener('click', () => { closeDrawer(); openPalette(); });
  $('sideLink').addEventListener('click', () => { closeDrawer(); $('pLink').click(); });
  $('sideTop').addEventListener('click', () => {
    toggleUiPref('topHidden');
    requestResize();
  });
  $('scrim').addEventListener('click', closeDrawer);
  $('nav').addEventListener('click', (ev) => {
    const link = ev.target.closest('.nav-item');
    if (!link || ev.ctrlKey || ev.metaKey || ev.shiftKey || ev.altKey) return;
    ev.preventDefault();
    if (link.dataset.id === state.view) closeDrawer();
    else showView(link.dataset.id);
  });
  $('btnProbe').addEventListener('click', () => loadPorts(true));
  $('btnConnect').addEventListener('click', () => doConnect());
  $('btnPalette').addEventListener('click', openPalette);
  $('pSession').addEventListener('click', () => showView('record'));
  $('pCode')?.addEventListener('click', openPairDialog);
  // 串口热插拔：下拉框获得焦点、WebSocket 重连后各静默刷新一次列表（不做帧率探测）
  $('portSel').addEventListener('focus', () => loadPorts(false, true));
  window.addEventListener('linkhub:reconnected', () => loadPorts(false, true));

  // 全局缩放快捷键 Ctrl+Alt+= / - / 0：不占用浏览器自身的 Ctrl+± 缩放
  // 步进 5%：细粒度调节，配合面板网格 72 列 × 15px 的细步进
  window.addEventListener('keydown', (ev) => {
    if (!ev.ctrlKey || !ev.altKey) return;
    if (ev.key === '=' || ev.key === '+') { ev.preventDefault(); setUiScale(getUiScale() + 0.05); }
    else if (ev.key === '-' || ev.key === '_') { ev.preventDefault(); setUiScale(getUiScale() - 0.05); }
    else if (ev.key === '0') { ev.preventDefault(); setUiScale(null); }
  });

  // 命令面板 / 切页 / 帮助 / Esc：输入框里不抢键（除 Esc 与 Ctrl+K）
  window.addEventListener('keydown', (ev) => {
    if (ev.isComposing || ev.keyCode === 229 || document.querySelector('dialog[open]:not(#palette):not(#helpModal):not(#onboard)')) return;
    const inField = ev.target.closest && ev.target.closest('input,select,textarea');
    if (ev.key === 'Escape') {
      if (document.getElementById('palette')) { closePalette(); return; }
      if (document.getElementById('helpModal')) { closeModal('helpModal'); return; }
      if (document.getElementById('onboard')) { closeModal('onboard'); return; }
      if(!inField&&!document.fullscreenElement&&!document.querySelector('dialog[open]')&&comparison?.active()){
        comparison.end();return;
      }
      closeDrawer();
      return;
    }
    if (ev.ctrlKey && !ev.altKey && (ev.key === 'k' || ev.key === 'K')) {
      ev.preventDefault();
      if (document.getElementById('palette')) closePalette(); else openPalette();
      return;
    }
    if (inField) return;
    if (ev.ctrlKey && !ev.altKey && ev.key >= '1' && ev.key <= '8') {
      const enabled = VIEWS.filter((v) => !v.need || state.modules.includes(v.need));
      const v = enabled[Number(ev.key) - 1];
      if (v) { ev.preventDefault(); showView(v.id); }
      return;
    }
    if (ev.key === '?' && !ev.ctrlKey && !ev.altKey) { ev.preventDefault(); openHelp(); }
  });

  // 顶栏灯 = 链路诊断入口
  $('pLink').addEventListener('click', openLinkDiag);
  $('portSel').addEventListener('change', renderConnectBtn);

  // 数值单击即复制：框选之外再给一条最短复制路径。
  // 正在框选（已有选区）时不触发，避免把"想选中"误判成"想复制"。
  document.addEventListener('click', async (ev) => {
    if (ev.target.closest('button,input,select,a')) return;
    if ((getSelection() || '').toString()) return;
    const el = ev.target.closest('.metric b,.kv b,.ang b,.state-chip b');
    if (!el) return;
    const text = el.textContent.trim();
    if (!text || text === '—') return;
    // copyText 内部已处理剪贴板 API 不可用时的退路
    if (await copyText(text)) toast(`已复制 ${text}`);
    else toast('复制失败，请手动框选', 'err');
  });

  // 先连 WebSocket，三份启动数据并行拉取；任何一份失败都不阻塞首屏
  startWS();
  const [modules] = await Promise.allSettled([
    loadModules(),
    import('./registry.js').then((m) => m.syncRemoteWidgets()),
    import('./layout.js').then((m) => m.pullLayouts()),
  ]);
  if (modules.status === 'rejected') toast('模块清单读取失败：' + modules.reason?.message, 'err');
  loadPorts(false);

  const hash = (location.hash || '').replace('#/', '');
  const first = VIEWS.find((v) => v.id === hash && (!v.need || state.modules.includes(v.need)));
  showView(first ? first.id : (state.modules.includes('monitor') ? 'overview' : 'settings'));

  window.addEventListener('hashchange', () => {
    const id = (location.hash || '').replace('#/', '');
    if (id && id !== state.view) showView(id);
  });

  openOnboard();
}

// 只有主界面（有 #content 容器）才启动完整引导；独立窗口把本文件当库用
if (document.getElementById('content')) {
  boot();
}
