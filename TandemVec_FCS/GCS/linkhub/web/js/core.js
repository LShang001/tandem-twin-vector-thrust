// LinkHub 前端核心：状态、WebSocket、主题、路由、API 封装、通知。
// 各功能页是独立模块（view-*.js），由路由按需加载与销毁。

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
  modules: [], allModules: null, profiles: [],
  view: null, viewCleanup: null,
};

// ---------- 通知 ----------
// action 可选：{ label: '撤销', fn: () => {} }，带上一个可点的按钮
export function toast(msg, kind = '', action = null) {
  const wrap = $('toasts');
  if (!wrap) return;
  const el = document.createElement('div');
  el.className = 'toast ' + kind;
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
  noStats: 'ui-no-stats',
};
export function loadUiPrefs() {
  let p = {};
  try { p = JSON.parse(localStorage.getItem(UI_KEY) || '{}') || {}; } catch (e) { p = {}; }
  for (const [k, cls] of Object.entries(UI_FLAGS)) {
    document.body.classList.toggle(cls, !!p[k]);
  }
  applyUiScale();
}
export function toggleUiPref(key) {
  const cls = UI_FLAGS[key];
  if (!cls) return false;
  const on = !document.body.classList.contains(cls);
  document.body.classList.toggle(cls, on);
  let p = {};
  try { p = JSON.parse(localStorage.getItem(UI_KEY) || '{}') || {}; } catch (e) { p = {}; }
  p[key] = on;
  try { localStorage.setItem(UI_KEY, JSON.stringify(p)); } catch (e) { /* 隐私模式 */ }
  return on;
}

// ---------- 全局界面缩放 ----------
// CSS zoom 挂根节点：字号/间距/面板整体等比缩放，容器查询与媒体断点跟着重排，
// 不同分辨率的显示器调这一个值即可。按设备持久化，独立窗口共用同一份设置。
const SCALE_KEY = 'linkhub.ui.scale';
export function getUiScale() {
  let v = 1;
  try { v = Number(localStorage.getItem(SCALE_KEY)) || 1; } catch (e) { v = 1; }
  return Math.max(0.7, Math.min(1.8, v));
}
export function applyUiScale() {
  document.documentElement.style.zoom = String(getUiScale());
}
export function setUiScale(v) {
  const s = Math.max(0.7, Math.min(1.8, Math.round(v * 100) / 100));
  try { localStorage.setItem(SCALE_KEY, String(s)); } catch (e) { /* 隐私模式 */ }
  applyUiScale();
  window.dispatchEvent(new Event('resize'));
  return s;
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

// ---------- API ----------
export async function api(path, opts = {}) {
  const init = { method: opts.method || 'GET', headers: {} };
  if (opts.body !== undefined) {
    init.headers['Content-Type'] = 'application/json';
    init.body = JSON.stringify(opts.body);
  }
  const r = await fetch(path, init);
  let data = {};
  try { data = await r.json(); } catch (e) { /* 非 JSON 响应 */ }
  if (!r.ok || data.ok === false) {
    const msg = data.error || data.detail || `HTTP ${r.status}`;
    const err = new Error(msg);
    err.status = r.status;
    err.data = data;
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
export function applyTheme(mode) {
  const m = ['dark', 'light', 'auto'].includes(mode) ? mode : 'dark';
  try { localStorage.setItem(THEME_KEY, m); } catch (e) { /* 隐私模式 */ }
  document.documentElement.dataset.theme = resolvedTheme(m);
  document.querySelectorAll('#themeSeg button, #themeSegSide button').forEach((b) => {
    b.classList.toggle('on', b.dataset.mode === m);
  });
  window.dispatchEvent(new CustomEvent('theme', { detail: { theme: resolvedTheme(m) } }));
}
export function currentTheme() {
  return document.documentElement.dataset.theme || 'dark';
}

// ---------- 导航与路由 ----------
// need：该页依赖的功能模块；未启用时导航项不显示
export const VIEWS = [
  { id: 'overview', name: '总览', group: '监控', need: 'monitor', icon: 'M3 12l9-9 9 9M5 10v10h14V10' },
  { id: 'telemetry', name: '遥测波形', group: '监控', need: 'monitor', icon: 'M3 12h4l3-8 4 16 3-8h4' },
  { id: 'params', name: '参数', group: '配置', need: 'params', icon: 'M12 8a4 4 0 100 8 4 4 0 000-8zM4 12h2m12 0h2M12 4v2m0 12v2' },
  { id: 'calib', name: '传感器校准', group: '配置', need: 'calib', icon: 'M12 3v18M3 12h18M6 6l12 12M18 6L6 18' },
  { id: 'analysis', name: '频域与调参', group: '分析', need: 'analysis', icon: 'M4 20V10m5 10V4m5 16v-7m5 7V8' },
  { id: 'record', name: '记录与回放', group: '分析', need: 'record', icon: 'M5 4h11l3 3v13H5zM9 9h6M9 13h6' },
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

export async function showView(id) {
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
  content.innerHTML = '<div class="empty">加载中…</div>';
  document.querySelectorAll('.nav-item').forEach((n) => {
    n.classList.toggle('on', n.dataset.id === id);
  });
  try { history.replaceState(null, '', `#/${id}`); } catch (e) { /* file:// */ }
  try {
    const mod = await loadView(id);
    content.innerHTML = '';
    const cleanup = await mod.render(content);
    if (typeof cleanup === 'function') state.viewCleanup = cleanup;
  } catch (err) {
    console.error(err);
    content.innerHTML = `<div class="alert bad full">页面加载失败：${esc(err.message)}</div>`;
  }
  closeDrawer();
}

function buildNav() {
  const nav = $('nav');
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
  nav.innerHTML = html;
  nav.querySelectorAll('.nav-item').forEach((n) => {
    n.addEventListener('click', (ev) => {
      ev.preventDefault();
      showView(n.dataset.id);
    });
  });
}

export function refreshNav() {
  buildNav();
  const cur = VIEWS.find((v) => v.id === state.view);
  if (cur && cur.need && !state.modules.includes(cur.need)) {
    showView('settings');
  }
}

// ---------- 抽屉（窄屏侧栏） ----------
function openDrawer() {
  $('side').classList.add('open');
  $('scrim').classList.add('open');
}
function closeDrawer() {
  $('side').classList.remove('open');
  $('scrim').classList.remove('open');
}

// ---------- 模块状态 ----------
export async function loadModules() {
  const d = await api('/api/modules');
  state.modules = d.enabled || [];
  state.allModules = d.all?.modules || [];
  state.profiles = d.all?.profiles || [];
  const chip = $('modeChip');
  if (chip) {
    const n = state.modules.length;
    const name = n <= 1 ? '纯中转' : (n >= 8 ? '全功能' : `${n} 个模块`);
    chip.textContent = name;
    chip.title = `已启用：${state.modules.join(', ')}`;
  }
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

/** 页面切到后台时停止重绘：浏览器本来就会节流，但省下的是自己的 CPU */
export function isHidden() {
  return document.hidden;
}

/** 把重绘合并到下一帧：10Hz 的 tick 不会在同一帧里把 DOM 写多遍 */
function scheduleFlush(lastMsg) {
  if (rafPending) return;
  rafPending = true;
  requestAnimationFrame(() => {
    rafPending = false;
    if (document.hidden) return;
    listeners.forEach((fn) => {
      try { fn(lastMsg); } catch (e) { console.error(e); }
    });
  });
}

// 顶栏链路灯：WebSocket 通断 + 串口是否在出数，两级合成一个灯。
// 只报 WS 通会掩盖「服务活着但串口死了」——那正是台架最需要一眼看到的故障。
let wsOn = false;
function setLink(on) {
  wsOn = on;
  paintLink();
}
export function linkHealth() {
  const s = state.status || {};
  if (!wsOn) return { cls: 'bad', txt: '服务断开', tip: 'WebSocket 未连接，服务可能已停' };
  if (s.link_state === 'reconnecting') {
    return { cls: 'warn', txt: '重连中', tip: `串口断链，自动重连第 ${s.reconnects || 0} 次，点灯查看诊断` };
  }
  if (!s.running) return { cls: 'bad', txt: '串口未连', tip: '服务在跑但串口未连接，点灯查看诊断' };
  const age = s.last_rx_age_ms;
  if (age == null || age > 1500 || !(s.fps > 0)) {
    return { cls: 'warn', txt: '链路停滞', tip: `串口已连但 ${age == null ? '—' : Math.round(age)}ms 无新数据，点灯查看诊断` };
  }
  return { cls: 'on', txt: '链路正常', tip: `${s.port}@${s.baud} · ${Math.round(s.fps)}fps · 数据龄 ${Math.round(age)}ms` };
}
function paintLink() {
  const p = $('pLink');
  if (!p) return;
  const h = linkHealth();
  p.querySelector('.dot').className = 'dot ' + h.cls;
  setText($('pLinkTxt'), h.txt);
  p.title = h.tip;
}

function connectWS() {
  const proto = location.protocol === 'https:' ? 'wss' : 'ws';
  try { ws = new WebSocket(`${proto}://${location.host}/ws`); }
  catch (e) { wsTimer = setTimeout(connectWS, 1500); return; }
  ws.onopen = () => { setLink(true); };
  ws.onclose = () => { setLink(false); wsTimer = setTimeout(connectWS, 1500); };
  ws.onerror = () => { try { ws.close(); } catch (e) { /* 忽略 */ } };
  ws.onmessage = (ev) => {
    let m;
    try { m = JSON.parse(ev.data); } catch (e) { return; }
    if (m.type !== 'tick') return;
    // 只存数据，重绘交给下一帧
    state.status = m.status || {};
    state.tele = m.telemetry || {};
    state.funcs = m.functions || {};
    state.alarms = m.alarms || null;
    state.dbg = m.dbg || null;
    renderTop();
    scheduleFlush(m);
  };
}

/** 启动 WebSocket（主界面与独立窗口共用；重复调用不会建两条连接） */
export function startWS() {
  if (!ws || ws.readyState > 1) connectWS();
  if (!startWS._timer) {
    startWS._timer = setInterval(() => { if (!ws || ws.readyState > 1) connectWS(); }, 4000);
  }
}

function renderTop() {
  const s = state.status || {};
  paintLink();
  const el = $('pFps'); if (el) el.textContent = num(s.fps, 0);
  const age = $('pAge');
  if (age) {
    age.textContent = (s.last_rx_age_ms === null || s.last_rx_age_ms === undefined)
      ? '—' : num(s.last_rx_age_ms, 1) + 'ms';
  }
  const md = $('pMode');
  if (md) md.textContent = s.mode === 'dbg' ? 'DBG 调试' : '遥测';
  const v = $('ver'); if (v) v.textContent = 'v' + (s.version || '—');
  if (!connecting) renderConnectBtn();
  // 模块在运行中被切换（别的页面或 CLI 改的），同步导航
  if (Array.isArray(s.modules)) {
    const key = s.modules.join(',');
    if (key !== state.modules.join(',')) {
      state.modules = s.modules.slice();
      loadModules().catch(() => {});
    }
  }
}

// ---------- 串口 ----------
async function loadPorts(probe = false) {
  const sel = $('portSel');
  if (!sel) return;
  sel.innerHTML = '<option value="">检测中…</option>';
  try {
    const d = await api(`/api/discover?probe=${probe}`);
    const items = d.serial || [];
    if (!items.length) { sel.innerHTML = '<option value="">未发现串口</option>'; return; }
    sel.innerHTML = items.map((it) => {
      const fps = (typeof it.fps === 'number' && it.fps >= 0) ? ` · ${it.fps}fps` : '';
      const desc = (it.desc || '').replace(/\(COM\d+\)/g, '').trim();
      return `<option value="${it.device}">${it.device}${fps} · ${esc(desc)}</option>`;
    }).join('');
    const cur = d.current && d.current.port;
    if (cur) sel.value = cur;
  } catch (e) {
    sel.innerHTML = '<option value="">发现失败</option>';
    toast('串口发现失败：' + e.message, 'err');
  }
}

// 连接按钮：未连接显示「连接」，已连接显示「断开」，过程中显示「连接中…」
let connecting = false;
function renderConnectBtn() {
  const btn = $('btnConnect');
  if (!btn) return;
  const running = !!(state.status && state.status.running);
  if (connecting) {
    btn.textContent = '连接中…';
    btn.disabled = true;
    btn.className = 'primary';
  } else if (running) {
    btn.textContent = '断开';
    btn.disabled = false;
    btn.className = 'danger';
  } else {
    btn.textContent = '连接';
    btn.disabled = false;
    btn.className = 'primary';
  }
  const sel = $('portSel'), baud = $('baudSel'), probe = $('btnProbe');
  if (sel) sel.disabled = running;
  if (baud) baud.disabled = running;
  if (probe) probe.disabled = running;
  // 没连接时串口控件必须留着（否则没法选口），连接后才允许按设置收起
  document.body.classList.toggle('link-off', !running);
}

async function doConnect() {
  const running = !!(state.status && state.status.running);
  const btn = $('btnConnect');
  if (running) {
    btn.disabled = true;
    btn.textContent = '断开中…';
    try {
      await api('/api/link/disconnect', { method: 'POST' });
      toast('已断开，串口已释放');
    } catch (e) {
      toast('断开失败：' + e.message, 'err');
    } finally {
      btn.disabled = false;
      renderConnectBtn();
    }
    return;
  }
  const port = $('portSel').value;
  const baud = Number($('baudSel').value);
  if (!port) { toast('未选择串口', 'err'); return; }
  connecting = true;
  renderConnectBtn();
  try {
    await api('/api/link/connect', { method: 'POST', body: { port, baud } });
    toast(`已连接 ${port}@${baud}`);
  } catch (e) {
    toast('连接失败：' + e.message, 'err');
  } finally {
    connecting = false;
    renderConnectBtn();
  }
}

// ---------- 链路诊断弹层 ----------
// 顶栏灯点一下就把「串口 / 帧率 / 数据龄 / 校验 / 分发端口 / 最后错误」摊开，
// 并给重连 / 探测两个动作：台架排查不用先翻页面再翻面板。
export function openLinkDiag() {
  closeModal('linkDiag');
  const s = state.status || {};
  const u = s.udp || {};
  const h = linkHealth();
  const rows = [
    ['串口', `${s.port || '—'} @ ${s.baud || '—'}`],
    ['运行模式', s.mode === 'dbg' ? 'DBG 调试' : '遥测'],
    ['实时帧率', `${num(s.fps, 1)} fps（均值 ${num(s.fps_avg, 1)}）`],
    ['数据龄', s.last_rx_age_ms == null ? '—' : num(s.last_rx_age_ms, 1) + ' ms'],
    ['累计帧 / 校验失败', `${s.frames_total ?? '—'} / ${s.bad_total ?? '—'}`],
    ['UDP 分发', `本机 ${u.local ?? '—'} · 助手 ${u.assistant ?? '—'} · 广播 ${u.broadcast ?? '—'}`],
    ['回程命令口', `${u.cmd ?? '—'}（已写 ${s.cmd_written ?? 0} 次）`],
  ];
  const m = document.createElement('div');
  m.className = 'modal';
  m.id = 'linkDiag';
  m.innerHTML = `<div class="modal-card">
    <div class="hd"><span class="dot ${h.cls}"></span><h3>链路诊断 · ${esc(h.txt)}</h3>
      <div class="spacer"></div><button class="mini" data-x>✕</button></div>
    <div class="bd">
      ${rows.map(([k, v]) => `<div class="kv"><span>${k}</span><b>${esc(v)}</b></div>`).join('')}
      ${s.last_error ? `<div class="alert warn" style="margin-top:10px">${esc(s.last_error)}</div>` : ''}
      <div class="toolbar" style="margin:12px 0 0">
        <button class="primary" data-act="reconnect">重新连接串口</button>
        <button class="ghost" data-act="probe">重新探测串口</button>
        <button class="ghost" data-act="goto">打开链路面板</button>
      </div>
      <div class="hint" style="margin-top:8px">灯绿＝串口在出数；黄＝已连但停滞（查数传/DBG 模式）；红＝未连或服务停。</div>
    </div></div>`;
  document.body.appendChild(m);
  m.addEventListener('click', async (ev) => {
    if (ev.target === m || ev.target.closest('[data-x]')) { closeModal('linkDiag'); return; }
    const b = ev.target.closest('button[data-act]');
    if (!b) return;
    if (b.dataset.act === 'reconnect') {
      closeModal('linkDiag');
      const port = $('portSel')?.value || s.port;
      const baud = Number($('baudSel')?.value || s.baud || 921600);
      try {
        await api('/api/link/connect', { method: 'POST', body: { port, baud } });
        toast(`已重连 ${port}@${baud}`);
      } catch (e) { toast('重连失败：' + e.message, 'err'); }
    } else if (b.dataset.act === 'probe') {
      loadPorts(true);
      toast('正在探测串口…');
    } else if (b.dataset.act === 'goto') {
      closeModal('linkDiag');
      showView('overview');
    }
  });
}

// ---------- 通用弹层关闭 ----------
export function closeModal(id) {
  document.getElementById(id)?.remove();
}

// ---------- 命令面板（Ctrl+K） ----------
// 所有跨页动作收进一个可搜索入口：切页 / 主题 / 缩放 / 连接 / 录制 / 诊断。
// 键盘全程可用：↑↓ 选、Enter 执行、Esc 关；鼠标点也行。
const PALETTE_KEY = 'linkhub.palette.recent';
function paletteCommands() {
  const cmds = [];
  for (const v of VIEWS) {
    if (v.need && !state.modules.includes(v.need)) continue;
    cmds.push({ name: `前往：${v.name}`, kw: v.id, group: '页面', fn: () => showView(v.id) });
  }
  cmds.push(
    { name: '主题：深色', kw: 'dark theme', group: '界面', fn: () => applyTheme('dark') },
    { name: '主题：浅色', kw: 'light theme', group: '界面', fn: () => applyTheme('light') },
    { name: '主题：跟随系统', kw: 'auto theme', group: '界面', fn: () => applyTheme('auto') },
    { name: '界面放大 5%', kw: 'zoom +', group: '界面', fn: () => setUiScale(getUiScale() + 0.05) },
    { name: '界面缩小 5%', kw: 'zoom -', group: '界面', fn: () => setUiScale(getUiScale() - 0.05) },
    { name: '界面缩放重置 100%', kw: 'zoom 0', group: '界面', fn: () => setUiScale(1) },
    { name: '恢复本页默认布局', kw: 'reset layout', group: '界面', fn: () => { resetLayoutSafe(); } },
    { name: '用系统浏览器打开本页', kw: 'browser external', group: '界面', fn: () => openExternal(location.href) },
    { name: '链路诊断', kw: 'link doctor diag', group: '链路', fn: () => openLinkDiag() },
    { name: '重新探测串口', kw: 'probe serial', group: '链路', fn: () => loadPorts(true) },
    { name: '连接 / 断开串口', kw: 'connect disconnect', group: '链路', fn: () => doConnect() },
    { name: '快捷键帮助', kw: 'help keys ?', group: '帮助', fn: () => openHelp() },
    { name: '重看新手引导', kw: 'onboarding guide', group: '帮助', fn: () => openOnboard(true) },
  );
  if (state.modules.includes('record')) {
    cmds.push(
      { name: '开始录制 CSV', kw: 'record start', group: '记录', fn: () => recordCtl('start') },
      { name: '停止录制', kw: 'record stop', group: '记录', fn: () => recordCtl('stop') },
      { name: '停止回放', kw: 'replay stop', group: '记录', fn: () => recordCtl('replay_stop') },
    );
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
    await api('/api/record/' + act, { method: 'POST' });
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
  closePalette();
  const wrap = document.createElement('div');
  wrap.className = 'modal palette-modal';
  wrap.id = 'palette';
  wrap.innerHTML = `<div class="palette-card">
    <input id="palInput" type="text" placeholder="输入命令或页面名…（↑↓ 选择，Enter 执行，Esc 关闭）" autocomplete="off">
    <div class="pal-list" id="palList"></div>
    <div class="pal-foot">Ctrl+K 开关 · 共 <b id="palCount">0</b> 条</div>
  </div>`;
  document.body.appendChild(wrap);
  const input = wrap.querySelector('#palInput');
  const list = wrap.querySelector('#palList');
  const all = paletteCommands();
  palState = { items: all, sel: 0 };
  const paint = () => {
    const q = input.value.trim().toLowerCase();
    const items = q ? all.filter((c) => (c.name + ' ' + c.kw).toLowerCase().includes(q)) : all;
    palState.items = items;
    palState.sel = Math.min(palState.sel, Math.max(0, items.length - 1));
    setText(wrap.querySelector('#palCount'), String(items.length));
    let html = '';
    let group = '';
    items.forEach((c, i) => {
      if (c.group !== group) { group = c.group; html += `<div class="pal-group">${esc(group)}</div>`; }
      html += `<button class="pal-item ${i === palState.sel ? 'sel' : ''}" data-i="${i}">${esc(c.name)}</button>`;
    });
    if (!items.length) html = '<div class="empty">没有匹配的命令</div>';
    list.innerHTML = html;
    list.querySelector('.pal-item.sel')?.scrollIntoView({ block: 'nearest' });
  };
  const run = (i) => {
    const c = palState.items[i];
    closePalette();
    if (c) c.fn();
  };
  input.addEventListener('input', () => { palState.sel = 0; paint(); });
  input.addEventListener('keydown', (ev) => {
    if (ev.key === 'ArrowDown') { ev.preventDefault(); palState.sel = Math.min(palState.sel + 1, palState.items.length - 1); paint(); }
    else if (ev.key === 'ArrowUp') { ev.preventDefault(); palState.sel = Math.max(palState.sel - 1, 0); paint(); }
    else if (ev.key === 'Enter') { ev.preventDefault(); run(palState.sel); }
    else if (ev.key === 'Escape') { ev.preventDefault(); closePalette(); }
  });
  list.addEventListener('click', (ev) => {
    const b = ev.target.closest('.pal-item');
    if (b) run(Number(b.dataset.i));
  });
  wrap.addEventListener('pointerdown', (ev) => { if (ev.target === wrap) closePalette(); });
  paint();
  input.focus();
}
export function closePalette() {
  document.getElementById('palette')?.remove();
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
  const m = document.createElement('div');
  m.className = 'modal';
  m.id = 'helpModal';
  m.innerHTML = `<div class="modal-card">
    <div class="hd"><h3>快捷键与手势</h3><div class="spacer"></div><button class="mini" data-x>✕</button></div>
    <div class="bd"><table class="help-table"><tbody>
      ${rows.map(([k, v]) => `<tr><td><kbd>${esc(k)}</kbd></td><td>${esc(v)}</td></tr>`).join('')}
    </tbody></table></div></div>`;
  document.body.appendChild(m);
  m.addEventListener('click', (ev) => {
    if (ev.target === m || ev.target.closest('[data-x]')) closeModal('helpModal');
  });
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
  const m = document.createElement('div');
  m.className = 'modal';
  m.id = 'onboard';
  m.innerHTML = `<div class="modal-card">
    <div class="hd"><h3>欢迎用 LinkHub</h3><div class="spacer"></div><button class="mini" data-x>✕</button></div>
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
  document.body.appendChild(m);
  m.addEventListener('click', (ev) => {
    if (ev.target === m || ev.target.closest('[data-x]') || ev.target.closest('[data-act=ok]')) {
      try { localStorage.setItem(ONBOARD_KEY, '1'); } catch (e) { /* 隐私模式 */ }
      closeModal('onboard');
      if (ev.target.closest('[data-act=keys]')) openHelp();
      return;
    }
    if (ev.target.closest('[data-act=keys]')) {
      try { localStorage.setItem(ONBOARD_KEY, '1'); } catch (e) { /* 隐私模式 */ }
      closeModal('onboard');
      openHelp();
    }
  });
}

// ---------- 启动 ----------
async function boot() {
  const urlTheme = (new URLSearchParams(location.search).get('theme') || '').toLowerCase();
  let saved = 'dark';
  if (['dark', 'light', 'auto'].includes(urlTheme)) saved = urlTheme;
  else { try { saved = localStorage.getItem(THEME_KEY) || 'dark'; } catch (e) { /* 忽略 */ } }
  applyTheme(saved);
  loadUiPrefs();

  const onThemeClick = (ev) => {
    const b = ev.target.closest('button[data-mode]');
    if (b) applyTheme(b.dataset.mode);
  };
  $('themeSeg').addEventListener('click', onThemeClick);
  $('themeSegSide').addEventListener('click', onThemeClick);
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => {
    let m = 'dark';
    try { m = localStorage.getItem(THEME_KEY) || 'dark'; } catch (e) { /* 忽略 */ }
    if (m === 'auto') applyTheme('auto');
  });
  $('btnMenu').addEventListener('click', openDrawer);
  $('scrim').addEventListener('click', closeDrawer);
  $('btnProbe').addEventListener('click', () => loadPorts(true));
  $('btnConnect').addEventListener('click', doConnect);

  // 全局缩放快捷键 Ctrl+Alt+= / - / 0：不占用浏览器自身的 Ctrl+± 缩放
  // 步进 5%：细粒度调节，配合面板网格 72 列 × 15px 的细步进
  window.addEventListener('keydown', (ev) => {
    if (!ev.ctrlKey || !ev.altKey) return;
    if (ev.key === '=' || ev.key === '+') { ev.preventDefault(); setUiScale(getUiScale() + 0.05); }
    else if (ev.key === '-' || ev.key === '_') { ev.preventDefault(); setUiScale(getUiScale() - 0.05); }
    else if (ev.key === '0') { ev.preventDefault(); setUiScale(1); }
  });

  // 命令面板 / 切页 / 帮助 / Esc：输入框里不抢键（除 Esc 与 Ctrl+K）
  window.addEventListener('keydown', (ev) => {
    const inField = ev.target.closest && ev.target.closest('input,select,textarea');
    if (ev.key === 'Escape') {
      if (document.getElementById('palette')) { closePalette(); return; }
      if (document.getElementById('helpModal')) { closeModal('helpModal'); return; }
      if (document.getElementById('linkDiag')) { closeModal('linkDiag'); return; }
      if (document.getElementById('onboard')) { closeModal('onboard'); return; }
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

  // 数值单击即复制：框选之外再给一条最短复制路径。
  // 正在框选（已有选区）时不触发，避免把"想选中"误判成"想复制"。
  document.addEventListener('click', async (ev) => {
    if (ev.target.closest('button,input,select,a')) return;
    if ((getSelection() || '').toString()) return;
    const el = ev.target.closest('.metric b,.kv b,.ang b,.state-chip b,.tl-item b');
    if (!el) return;
    const text = el.textContent.trim();
    if (!text || text === '—') return;
    try {
      await navigator.clipboard.writeText(text);
      toast(`已复制 ${text}`);
    } catch (e) {
      // 剪贴板 API 不可用（非安全上下文等）时退回选区 + execCommand
      const r = document.createRange();
      r.selectNodeContents(el);
      const s = getSelection();
      s.removeAllRanges(); s.addRange(r);
      try { document.execCommand('copy'); toast(`已复制 ${text}`); }
      catch (e2) { toast('复制失败，请手动框选', 'err'); }
      s.removeAllRanges();
    }
  });

  try { await loadModules(); } catch (e) { toast('模块清单读取失败：' + e.message, 'err'); }
  try {
    const { syncRemoteWidgets } = await import('./registry.js');
    await syncRemoteWidgets();
  } catch (e) { /* 插件面板发现失败不影响内置面板 */ }
  try {
    const { pullLayouts } = await import('./layout.js');
    await pullLayouts();
  } catch (e) { /* 布局同步失败用本地/默认 */ }
  startWS();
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
