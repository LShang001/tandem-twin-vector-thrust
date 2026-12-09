// 示波器引擎：LinkHub 实时波形面板的专业级升级。
// 数据：ctx.onTick 的 10Hz 快照累积本地环形缓冲（掉线兜底），
//       /api/analysis/series 高密度缓冲做首屏回填与周期增量（姿态 ~97Hz，避免折线台阶）。
//       后端 /api/history 实测只有 n 参数、仅 6 个字段，不适合全通道回填，故不用。
// 渲染：rAF 连续重绘，与数据轮询解耦；document.hidden 停绘；网格层离屏缓存。
// 垂直：每通道 auto（可见 min/max + 8% 边距）或手动 V/div（1-2-5 步进）+ 偏移拖拽 + AC 耦合。
// 水平：时基档位 + 滚轮连续缩放 + 拖拽平移 + 双击复位；RUN/HOLD/SINGLE。
// 触发：源/电平/沿/Auto-Normal-Single；触发点竖标记；Normal 未触发冻结画面显示「等待触发」。
// 显示：叠加/分轨；10×8 graticule（分轨每带 10×2）；数字荧光余晖按数据年龄分级透明度。
// 测量：min/max/mean/RMS/峰峰值/过零法估计频率，textContent 增量写。
// 光标：十字光标读数 + Shift 选区 Δt/Δv/min/max，复用 charts.js 的 installCrosshair/xhOverlay。
// 导出：PNG 快照（toBlob）与可见窗口 CSV（通道×时间宽表）。
// 数学：A−B 与 d/dt 派生通道，参与显示与测量。状态持久化 localStorage 键 linkhub.scope。
// 坐标：全局 CSS zoom 存在，指针屏幕坐标一律除 getUiScale() 换算回画布 CSS 像素。
import { esc, num, api, setText, getUiScale, currentTheme } from './core.js';
import { fitCanvas, palette, installCrosshair, xhOverlay } from './charts.js';

// ---------- 通道表 ----------
const CHANNELS = [
  { key: 'roll_deg', label: '横滚', unit: '°', group: '姿态' },
  { key: 'pitch_deg', label: '俯仰', unit: '°', group: '姿态' },
  { key: 'heading_deg', label: '航向', unit: '°', group: '姿态' },
  { key: 'alt_fu_m', label: '融合高度', unit: 'm', group: '位置' },
  { key: 'alt_bar_m', label: '气压高度', unit: 'm', group: '位置' },
  { key: 'rel_n_m', label: '北向位移', unit: 'm', group: '位置' },
  { key: 'rel_e_m', label: '东向位移', unit: 'm', group: '位置' },
  { key: 'vel_up_ms', label: '升降速度', unit: 'm/s', group: '速度' },
  { key: 'vel_n_ms', label: '北向速度', unit: 'm/s', group: '速度' },
  { key: 'vel_e_ms', label: '东向速度', unit: 'm/s', group: '速度' },
  { key: 'gyro_x_dps', label: '陀螺 X', unit: '°/s', group: 'IMU' },
  { key: 'gyro_y_dps', label: '陀螺 Y', unit: '°/s', group: 'IMU' },
  { key: 'gyro_z_dps', label: '陀螺 Z', unit: '°/s', group: 'IMU' },
  { key: 'acc_x_ms2', label: '加速度 X', unit: 'm/s²', group: 'IMU' },
  { key: 'acc_y_ms2', label: '加速度 Y', unit: 'm/s²', group: 'IMU' },
  { key: 'acc_z_ms2', label: '加速度 Z', unit: 'm/s²', group: 'IMU' },
  { key: 'bat_voltage_v', label: '电池电压', unit: 'V', group: '电源' },
  { key: 'bat_current_a', label: '电池电流', unit: 'A', group: '电源' },
  { key: 'p1_mpa', label: 'P1 压力', unit: 'MPa', group: '电源' },
  { key: 'p2_mpa', label: 'P2 压力', unit: 'MPa', group: '电源' },
  { key: 'mag_norm_ut', label: '磁模长', unit: 'µT', group: '磁' },
  { key: 'mag_x_ut', label: '磁 X', unit: 'µT', group: '磁' },
  { key: 'mag_y_ut', label: '磁 Y', unit: 'µT', group: '磁' },
  { key: 'mag_z_ut', label: '磁 Z', unit: 'µT', group: '磁' },
  { key: 'temp_c', label: '温度', unit: '°C', group: '磁' },
  { key: 'tvc_upper_deg', label: '上摆角', unit: '°', group: '执行器' },
  { key: 'tvc_lower_deg', label: '下摆角', unit: '°', group: '执行器' },
  { key: 'motor_front_pct', label: '前电机', unit: '%', group: '执行器' },
  { key: 'motor_rear_pct', label: '后电机', unit: '%', group: '执行器' },
];
// 12 色通道palette：叠加/分轨、desk 色标、轴标签、测量行共用同一颜色
const COLORS = ['#22d3ee', '#22c55e', '#f59e0b', '#ef4444', '#3b82f6', '#a78bfa',
  '#f472b6', '#34d399', '#fbbf24', '#60a5fa', '#fb7185', '#4ade80'];
// 浅色一套：与 COLORS 同序同色相的深色，白底上曲线/色标/读数才可辨
const COLORS_LIGHT = ['#0e7490', '#15803d', '#b45309', '#dc2626', '#2563eb', '#7c3aed',
  '#be185d', '#0f766e', '#a16207', '#0369a1', '#be123c', '#4d7c0f'];
const TIMEBASES = [0.5, 1, 2, 5, 10, 30, 60, 120];   // 全窗时基档位（秒）
const SPAN_MIN = 0.2, SPAN_MAX = 600;               // 滚轮连续缩放边界
const MAX_KEEP = 20000;                             // 每通道本地缓冲上限（与后端一致）
const HD_MS = 2000;                                 // 高密度增量补数据节奏
const MEAS_MS = 250;                                // 测量行 DOM 写入节流
const VDIVS = [];                                   // 1-2-5 步进垂直档位
for (let e = -3; e <= 4; e++) for (const m of [1, 2, 5]) VDIVS.push(m * Math.pow(10, e));
const STORE_KEY = 'linkhub.scope';
const TRIG_PRE = 0.5;                               // SINGLE/Normal 触发前保留 50% 窗口

const nowSec = () => Date.now() / 1000;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

/** 升序时序里第一个 t >= target 的下标 */
function lowerBound(arr, target) {
  let lo = 0, hi = arr.length;
  while (lo < hi) { const mid = (lo + hi) >> 1; if (arr[mid].t < target) lo = mid + 1; else hi = mid; }
  return lo;
}

/** 数值紧凑格式（轴标签/徽章用），按量级切小数位 */
function fmtNum(v) {
  const a = Math.abs(v);
  if (!Number.isFinite(v)) return '—';
  if (a >= 10000) return (v / 1000).toFixed(0) + 'k';
  if (a >= 1000) return (v / 1000).toFixed(1) + 'k';
  if (a >= 100) return v.toFixed(0);
  if (a >= 10) return v.toFixed(1);
  if (a >= 1) return v.toFixed(2);
  if (a === 0) return '0';
  if (a >= 0.01) return v.toFixed(3);
  return v.toExponential(1);
}
/** 时间刻度格式：亚秒毫秒、秒、分钟 */
function fmtTime(sec) {
  const a = Math.abs(sec);
  if (a < 1) return Math.round(sec * 1000) + 'ms';
  if (a < 60) return (a < 10 ? sec.toFixed(1) : Math.round(sec)) + 's';
  return (sec / 60).toFixed(a % 60 < 1 ? 0 : 1) + 'min';
}
function fmtVdiv(v) { return fmtNum(v) + '/div'; }

/** 展平 telemetry：后端是 {功能码: {字段: 值}} 两层，取所有数值字段 */
function flattenTele(tele) {
  const out = {};
  if (!tele) return out;
  for (const f of Object.values(tele)) {
    if (!f || typeof f !== 'object') continue;
    for (const [k, v] of Object.entries(f)) {
      if (typeof v === 'number' && Number.isFinite(v)) out[k] = v;
    }
  }
  return out;
}

/** 下载 blob：a[download] 触发，验收可断言 createObjectURL/click */
function download(blob, name) {
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url; a.download = name;
  document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 8000);
}
function stamp() {
  const d = new Date(), p = (n) => String(n).padStart(2, '0');
  return `${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}-${p(d.getHours())}${p(d.getMinutes())}${p(d.getSeconds())}`;
}

// ==================== 挂载 ====================
export function mountScope(el, ctx) {
  // ---------- 状态 ----------
  const S = {
    mode: 'overlay',          // overlay 叠加 | split 分轨
    span: 10,                 // 时基（全窗秒）
    tEnd: null,               // null = 跟随实时；数值 = 冻结右端
    run: 'run',               // run | hold
    persist: true,            // 数字荧光余晖
    trig: { src: 'roll_deg', level: 0, edge: 'rise', mode: 'auto' },
    armed: false,             // SINGLE 已武装
    lastTrig: null,           // 最近触发时刻（竖标记）
    waitTrig: false,          // Normal/Single 等待触发
    chans: [],                // {key,on,vert('auto'|数值),offset,ac,math}
  };
  const known = new Map(CHANNELS.map((c) => [c.key, { ...c }]));
  const buf = new Map();      // key -> [{t,v}] 升序环形缓冲（截断式）
  const lastHd = new Map();   // key -> 最近一次高密度合并的时间戳
  let alive = true, raf = 0, hdTimer = 0, backfillTimer = 0;
  let lastErr = '', lastPull = 0, lastMeas = 0;
  let bufVersion = 0;         // 数据变更计数（数学通道缓存失效用）
  let needed = new Set();     // 订阅键集合：显示通道 + 数学源 + 触发源
  let xh = null;              // charts.js 十字光标状态
  let gridCache = null, gridKey = '';
  const perf = { samples: [], p95: 0, p50: 0, n: 0, lastReport: 0 };

  // ---------- 持久化恢复 ----------
  function defaultChans() {
    return ['roll_deg', 'pitch_deg', 'heading_deg'].map((k) =>
      ({ key: k, on: true, vert: 'auto', offset: 0, ac: false, math: null }));
  }
  function restore() {
    let p = null;
    try { p = JSON.parse(localStorage.getItem(STORE_KEY) || 'null'); } catch (e) { p = null; }
    S.chans = defaultChans();
    if (!p || typeof p !== 'object') return;
    if (p.mode === 'split' || p.mode === 'overlay') S.mode = p.mode;
    if (Number.isFinite(p.span)) S.span = clamp(p.span, SPAN_MIN, SPAN_MAX);
    if (typeof p.persist === 'boolean') S.persist = p.persist;
    if (p.trig && typeof p.trig === 'object') {
      const t = p.trig;
      if (typeof t.src === 'string') S.trig.src = t.src;
      if (Number.isFinite(t.level)) S.trig.level = t.level;
      if (t.edge === 'rise' || t.edge === 'fall') S.trig.edge = t.edge;
      if (['auto', 'normal', 'single'].includes(t.mode)) S.trig.mode = t.mode;
    }
    if (Array.isArray(p.chans) && p.chans.length) {
      const list = [];
      for (const c of p.chans) {
        if (!c || typeof c.key !== 'string') continue;
        if (c.math && (c.math.type === 'sub' || c.math.type === 'diff')) {
          const a = c.math.a, b = c.math.b;
          if (typeof a !== 'string') continue;
          if (c.math.type === 'sub' && typeof b !== 'string') continue;
          list.push({ key: c.key, on: c.on !== false, vert: c.vert === 'auto' || !Number.isFinite(c.vert) ? 'auto' : c.vert, offset: Number(c.offset) || 0, ac: !!c.ac, math: { type: c.math.type, a, b } });
          continue;
        }
        if (!known.has(c.key)) continue;
        list.push({ key: c.key, on: c.on !== false, vert: c.vert === 'auto' || !Number.isFinite(c.vert) ? 'auto' : c.vert, offset: Number(c.offset) || 0, ac: !!c.ac, math: null });
      }
      if (list.length) S.chans = list;
    }
  }
  let saveTimer = 0;
  function save() {
    clearTimeout(saveTimer);
    saveTimer = setTimeout(() => {
      try {
        localStorage.setItem(STORE_KEY, JSON.stringify({
          mode: S.mode, span: S.span, persist: S.persist, trig: S.trig,
          chans: S.chans.map((c) => ({ key: c.key, on: c.on, vert: c.vert, offset: c.offset, ac: c.ac, math: c.math })),
        }));
      } catch (e) { /* 隐私模式忽略 */ }
    }, 200);
  }
  restore();

  // ---------- DOM 骨架（只建一次） ----------
  el.innerHTML = `
    <div class="scope-root">
      <div class="scope-top" data-k="top">
        <div class="seg sc-seg" data-k="mode">
          <button data-m="overlay" title="所有通道共用一个绘图区">叠加</button>
          <button data-m="split" title="每通道一条独立水平带">分轨</button>
        </div>
        <div class="seg sc-seg sc-tb" data-k="tb">
          ${TIMEBASES.map((s) => `<button data-s="${s}" title="全窗 ${s} 秒">${s < 1 ? s + 's' : s + 's'}</button>`).join('')}
        </div>
        <button class="sc-btn sc-run" data-k="run" title="连续采集刷新">RUN</button>
        <button class="sc-btn sc-hold" data-k="hold" title="冻结画面，数据继续记录">HOLD</button>
        <button class="sc-btn sc-single" data-k="single" title="单次捕获：触发后冻结，保留触发前 50% 窗口">SINGLE</button>
        <button class="sc-btn" data-k="trig" title="触发设置">⚡触发</button>
        <button class="sc-btn sc-persist" data-k="persist" title="数字荧光余晖：新亮旧暗">余晖</button>
        <button class="sc-btn" data-k="png" title="导出 PNG 快照">PNG</button>
        <button class="sc-btn" data-k="csv" title="导出可见窗口 CSV（通道×时间）">CSV</button>
      </div>
      <div class="scope-desk" data-k="desk"></div>
      <div class="scope-stage" data-k="stage">
        <canvas class="scope-cv" data-k="cv" title="滚轮缩放 · 拖拽平移 · 双击复位 · Alt+拖拽调垂直偏移 · Shift+拖拽选区测量"></canvas>
        <div class="scope-flag" data-k="flag" hidden></div>
      </div>
      <div class="scope-meas" data-k="meas"></div>
      <div class="sc-pop" data-k="pop" hidden></div>
    </div>`;
  const root = el.querySelector('.scope-root');
  const top = el.querySelector('[data-k=top]');
  const desk = el.querySelector('[data-k=desk]');
  const stage = el.querySelector('[data-k=stage]');
  const cv = el.querySelector('[data-k=cv]');
  const flag = el.querySelector('[data-k=flag]');
  const meas = el.querySelector('[data-k=meas]');
  const pop = el.querySelector('[data-k=pop]');
  const meta = (k) => known.get(k) || { key: k, label: k, unit: '', group: '其他' };
  const colorOf = (i) => (currentTheme() === 'light' ? COLORS_LIGHT : COLORS)[i % COLORS.length];
  const visChans = () => S.chans.filter((c) => c.on);

  // ---------- 订阅键集合 ----------
  function syncNeeded() {
    const set = new Set();
    for (const c of S.chans) {
      if (c.math) { set.add(c.math.a); if (c.math.b) set.add(c.math.b); }
      else set.add(c.key);
    }
    if (S.trig.src) set.add(S.trig.src);
    needed = set;
  }

  // ---------- 数据层 ----------
  function trim(k) {
    const arr = buf.get(k);
    if (arr && arr.length > MAX_KEEP) arr.splice(0, arr.length - MAX_KEEP);
  }
  /** 写入一个采样点；触发源在此做沿检测 */
  function pushPoint(k, t, v) {
    if (!Number.isFinite(v)) return;
    let arr = buf.get(k);
    if (!arr) { arr = []; buf.set(k, arr); }
    const prev = arr.length ? arr[arr.length - 1] : null;
    if (prev && t <= prev.t) return;        // 时间必须前进（乱序丢弃）
    arr.push({ t, v });
    bufVersion++;
    if (arr.length > MAX_KEEP) arr.splice(0, arr.length - MAX_KEEP);
    if (k === S.trig.src && prev) detectTrigger(prev.v, v, t);
  }
  /** 沿触发检测：上升 prev<level<=now，下降 prev>level>=now */
  function detectTrigger(prevV, nowV, t) {
    if (S.run !== 'run') return;
    const { level, edge, mode } = S.trig;
    const hit = edge === 'rise' ? (prevV < level && nowV >= level) : (prevV > level && nowV <= level);
    if (!hit) return;
    // 触发抑制：距上次触发不足 30% 窗口忽略，避免高频信号每点都触发
    if (S.lastTrig !== null && t - S.lastTrig < S.span * 0.3) return;
    S.lastTrig = t;
    if (mode === 'single' && S.armed) {
      S.armed = false; S.waitTrig = false;
      S.tEnd = t + S.span * (1 - TRIG_PRE);   // 触发点居中，保留前 50%
      S.run = 'hold';
      syncRunBtns();
    } else if (mode === 'normal') {
      S.waitTrig = false;
      S.tEnd = t + S.span * (1 - TRIG_PRE);
    }
    // auto：只记触发时刻供竖标记，视口照常跟随实时
  }

  /** 首屏/换通道/扩窗回填：高密度缓冲整段替换 */
  async function backfill() {
    if (!alive) return;
    syncNeeded();
    const keys = [...needed];
    if (!keys.length) return;
    lastPull = nowSec();
    try {
      const n = Math.max(600, Math.min(MAX_KEEP, Math.ceil(S.span * 130) + 300));
      const r = await api(`/api/analysis/series?channels=${encodeURIComponent(keys.join(','))}&n=${n}`);
      if (!alive) return;
      if (r && r.ok && r.series) {
        for (const k of keys) {
          const pts = (r.series[k] || []).map((p) => ({ t: p[0], v: p[1] }));
          if (pts.length) { buf.set(k, pts); lastHd.set(k, pts[pts.length - 1].t); }
        }
        bufVersion++; lastErr = '';
      } else if (r && r.error) lastErr = r.error;
    } catch (e) { lastErr = '取历史数据失败：' + (e.message || e); }
  }
  /** 周期增量：只合并比 lastHd 新的点，与本地 tick 点归并保持升序 */
  async function hdPull() {
    if (!alive) return;
    if (document.hidden) { scheduleHd(); return; }
    syncNeeded();
    const keys = [...needed];
    try {
      const r = await api(`/api/analysis/series?channels=${encodeURIComponent(keys.join(','))}&n=800`);
      if (!alive) return;
      if (r && r.ok && r.series) {
        for (const k of keys) {
          const raw = r.series[k];
          if (!raw || !raw.length) continue;
          const lh = lastHd.get(k) ?? -Infinity;
          const fresh = raw.filter((p) => p[0] > lh).map((p) => ({ t: p[0], v: p[1] }));
          if (!fresh.length) continue;
          let arr = buf.get(k);
          if (!arr) { arr = []; buf.set(k, arr); }
          const idx = lowerBound(arr, lh);
          const tail = arr.splice(idx);          // 本地 tick 点（可能比高密度新）
          const merged = [];
          let i = 0, j = 0;
          while (i < tail.length && j < fresh.length) {
            if (tail[i].t < fresh[j].t) merged.push(tail[i++]);
            else if (tail[i].t > fresh[j].t) merged.push(fresh[j++]);
            else { merged.push(fresh[j++]); i++; }   // 同时刻高密度优先
          }
          while (i < tail.length) merged.push(tail[i++]);
          while (j < fresh.length) merged.push(fresh[j++]);
          arr.push(...merged);
          lastHd.set(k, fresh[fresh.length - 1].t);
          trim(k);
        }
        bufVersion++; lastErr = '';
      }
    } catch (e) { /* 增量失败不打断：本地 tick 仍在累积 */ }
    scheduleHd();
  }
  function scheduleHd() { if (alive) { clearTimeout(hdTimer); hdTimer = setTimeout(hdPull, HD_MS); } }

  // ---------- 数学通道 ----------
  const mathCache = new Map();   // key -> {ver, tMin, tMax, data}
  function mathData(ch, tMin, tMax) {
    const ck = `${ch.key}|${tMin.toFixed(3)}|${tMax.toFixed(3)}|${bufVersion}`;
    const hit = mathCache.get(ch.key);
    if (hit && hit.ck === ck) return hit.data;
    const A = buf.get(ch.math.a) || [];
    const out = [];
    const i0 = lowerBound(A, tMin), i1 = lowerBound(A, tMax);
    if (ch.math.type === 'diff') {
      // 中心差分 d/dt：(v[i+1]-v[i-1])/(t[i+1]-t[i-1])，端点用单侧
      for (let i = i0; i < i1; i++) {
        const a = A[Math.max(i0, i - 1)], b = A[Math.min(i1 - 1, i + 1)];
        const dt = b.t - a.t;
        if (dt > 1e-9) out.push({ t: A[i].t, v: (b.v - a.v) / dt });
      }
    } else {
      // A−B：以 A 的时间为基，B 线性插值（容差外跳过）
      const B = buf.get(ch.math.b) || [];
      const tol = Math.max(0.1, (tMax - tMin) / 100);
      for (let i = i0; i < i1; i++) {
        const t = A[i].t;
        const j = lowerBound(B, t);
        let bv = null;
        if (j < B.length && Math.abs(B[j].t - t) <= tol) bv = B[j].v;
        else if (j > 0 && Math.abs(B[j - 1].t - t) <= tol) bv = B[j - 1].v;
        else if (j > 0 && j < B.length && B[j].t - B[j - 1].t <= tol * 4) {
          const f = (t - B[j - 1].t) / (B[j].t - B[j - 1].t);
          bv = B[j - 1].v + f * (B[j].v - B[j - 1].v);
        }
        if (bv !== null) out.push({ t, v: A[i].v - bv });
      }
    }
    mathCache.set(ch.key, { ck, data: out });
    return out;
  }
  function chanData(ch, tMin, tMax) {
    if (ch.math) return mathData(ch, tMin, tMax);
    return buf.get(ch.key) || [];
  }
  function chanMeta(ch) {
    if (!ch.math) return meta(ch.key);
    const a = meta(ch.math.a);
    if (ch.math.type === 'diff') return { key: ch.key, label: `d(${a.label})/dt`, unit: a.unit ? a.unit + '/s' : '', group: '数学' };
    const b = meta(ch.math.b);
    return { key: ch.key, label: `${a.label}−${b.label}`, unit: a.unit === b.unit ? a.unit : '', group: '数学' };
  }

  // ---------- 可见窗口统计（单遍：min/max/mean/RMS/过零计数） ----------
  function statsOf(data, tMin, tMax) {
    const i0 = lowerBound(data, tMin), i1 = lowerBound(data, tMax);
    const n = i1 - i0;
    if (n < 1) return null;
    let mn = Infinity, mx = -Infinity, sum = 0, sumsq = 0, cross = 0, prev = null;
    for (let i = i0; i < i1; i++) {
      const v = data[i].v;
      if (v < mn) mn = v;
      if (v > mx) mx = v;
      sum += v; sumsq += v * v;
    }
    const mean = sum / n;
    for (let i = i0; i < i1; i++) {
      const v = data[i].v;
      if (prev !== null && prev < mean && v >= mean) cross++;
      prev = v;
    }
    const T = data[i1 - 1].t - data[i0].t;
    return { i0, i1, n, min: mn, max: mx, mean, rms: Math.sqrt(Math.max(0, sumsq / n)), pp: mx - mn, freq: cross >= 2 && T > 1e-6 ? cross / T : null, tFirst: data[i0].t, tLast: data[i1 - 1].t };
  }
  /** 垂直量程：auto = 可见 min/max + 8% 边距 + 偏移；手动 = offset ± 4×V/div。AC 先减均值 */
  function rangeOf(ch, st) {
    let lo, hi;
    if (!st) { lo = -1; hi = 1; }
    else {
      const dMin = ch.ac ? st.min - st.mean : st.min;
      const dMax = ch.ac ? st.max - st.mean : st.max;
      if (ch.vert === 'auto') {
        const half = Math.max((dMax - dMin) / 2 * 1.08, 1e-6);
        const center = (dMin + dMax) / 2 + ch.offset;
        lo = center - half; hi = center + half;
        if (hi - lo < 1e-9) { const m = Math.abs(center) || 1; lo = center - m * 0.5; hi = center + m * 0.5; }
      } else {
        lo = ch.offset - 4 * ch.vert; hi = ch.offset + 4 * ch.vert;
      }
    }
    return { lo, hi };
  }

  // ---------- 网格层（离屏缓存，几何不变不重绘） ----------
  function drawGrid(g, w, h, x0, y0, pw, ph, bands, pal) {
    const c = g.c;
    c.clearRect(0, 0, w, h);
    c.lineWidth = 1;
    const vLine = (x, y1, y2, strong) => {
      c.strokeStyle = strong ? pal.axis : pal.grid;
      c.beginPath(); c.moveTo(Math.round(x) + 0.5, y1); c.lineTo(Math.round(x) + 0.5, y2); c.stroke();
    };
    const hLine = (y, x1, x2, strong) => {
      c.strokeStyle = strong ? pal.axis : pal.grid;
      c.beginPath(); c.moveTo(x1, Math.round(y) + 0.5); c.lineTo(x2, Math.round(y) + 0.5); c.stroke();
    };
    if (bands.length <= 1) {
      // 叠加：整区 10×8 div，中心轴加亮
      for (let i = 0; i <= 10; i++) vLine(x0 + pw * i / 10, y0, y0 + ph, i === 5);
      for (let j = 0; j <= 8; j++) hLine(y0 + ph * j / 8, x0, x0 + pw, j === 4);
    } else {
      // 分轨：每带 10 水平 div × 2 垂直 div，带中心线加亮
      for (const b of bands) {
        for (let i = 0; i <= 10; i++) vLine(x0 + pw * i / 10, b.y, b.y + b.h, i === 5);
        for (let j = 0; j <= 2; j++) hLine(b.y + b.h * j / 2, x0, x0 + pw, j === 1);
      }
    }
    // 外框
    c.strokeStyle = pal.axis;
    c.strokeRect(Math.round(x0) + 0.5, Math.round(y0) + 0.5, Math.round(pw), Math.round(ph));
  }

  // ---------- 抽稀：每像素列最多 min/max 两点 ----------
  function buildPts(data, i0, i1, tMin, span, x0, pw, yOf) {
    const n = i1 - i0;
    const pts = [];
    if (n <= pw * 2) {
      for (let i = i0; i < i1; i++) pts.push([x0 + (data[i].t - tMin) / span * pw, yOf(data[i].v)]);
      return pts;
    }
    // 密集：按列聚合 min/max，交替竖条保留尖峰
    const colMn = new Float64Array(pw).fill(Infinity);
    const colMx = new Float64Array(pw).fill(-Infinity);
    const colX = new Float64Array(pw).fill(NaN);
    for (let i = i0; i < i1; i++) {
      const col = clamp(Math.floor((data[i].t - tMin) / span * pw), 0, pw - 1);
      const y = yOf(data[i].v);
      if (y < colMn[col]) colMn[col] = y;
      if (y > colMx[col]) colMx[col] = y;
      if (Number.isNaN(colX[col])) colX[col] = x0 + (data[i].t - tMin) / span * pw;
    }
    for (let col = 0; col < pw; col++) {
      if (Number.isNaN(colX[col])) continue;
      pts.push([colX[col], colMn[col]], [colX[col], colMx[col]]);
    }
    return pts;
  }
  function strokePts(c, pts, color, alpha, width) {
    if (pts.length < 2) return;
    c.globalAlpha = alpha;
    c.strokeStyle = color;
    c.lineWidth = width;
    c.lineJoin = 'round'; c.lineCap = 'round';
    c.beginPath();
    c.moveTo(pts[0][0], pts[0][1]);
    for (let i = 1; i < pts.length; i++) c.lineTo(pts[i][0], pts[i][1]);
    c.stroke();
    c.globalAlpha = 1;
  }

  // ---------- 主绘制 ----------
  const PAD_L = 8, PAD_R = 54, PAD_T = 10, PAD_B = 20;
  function draw() {
    const t0 = performance.now();
    const { c, w, h } = fitCanvas(cv);
    const pal = palette();
    const x0 = PAD_L, y0 = PAD_T;
    const pw = Math.max(20, w - PAD_L - PAD_R), ph = Math.max(20, h - PAD_T - PAD_B);
    const tMax = S.tEnd ?? nowSec();
    const tMin = tMax - S.span;
    const span = S.span;
    const xOf = (t) => x0 + (t - tMin) / span * pw;
    const vis = visChans();

    // 每通道数据 + 统计 + 量程
    const items = [];
    for (let i = 0; i < vis.length; i++) {
      const ch = vis[i];
      const data = chanData(ch, tMin, tMax);
      const st = statsOf(data, tMin, tMax);
      const r = rangeOf(ch, st);
      const m = chanMeta(ch);
      items.push({ ch, data, st, r, m, color: colorOf(S.chans.indexOf(ch)), mean: st ? st.mean : 0 });
    }
    // 分轨带几何
    const gap = 3;
    const bands = [];
    if (S.mode === 'split' && items.length) {
      const bh = Math.max(14, (ph - gap * (items.length - 1)) / items.length);
      for (let i = 0; i < items.length; i++) bands.push({ y: y0 + i * (bh + gap), h: bh });
    }
    // 网格缓存
    const gk = `${w}x${h}|${document.documentElement.dataset.theme}|${S.mode}|${bands.length}`;
    if (!gridCache || gridKey !== gk) {
      gridKey = gk;
      if (!gridCache) gridCache = document.createElement('canvas');
      const dpr = window.devicePixelRatio || 1;
      gridCache.width = Math.round(w * dpr); gridCache.height = Math.round(h * dpr);
      const g = gridCache.getContext('2d');
      g.setTransform(dpr, 0, 0, dpr, 0, 0);
      drawGrid({ c: g }, w, h, x0, y0, pw, ph, bands, pal);
    }
    c.clearRect(0, 0, w, h);
    c.drawImage(gridCache, 0, 0, w, h);

    // 空数据提示
    if (!items.length || items.every((it) => !it.st)) {
      c.fillStyle = pal.dim;
      c.font = '12px "Segoe UI",sans-serif';
      c.fillText(lastErr || '等待数据…', x0 + 8, y0 + ph / 2);
    }

    // 逐通道曲线
    for (let i = 0; i < items.length; i++) {
      const it = items[i];
      if (!it.st) continue;
      const band = bands[i];
      const by0 = band ? band.y : y0, bh = band ? band.h : ph;
      const { lo, hi } = it.r;
      const yOf = (v) => by0 + bh - ((it.ch.ac ? v - it.mean : v) - lo) / Math.max(1e-9, hi - lo) * bh;
      const pts = buildPts(it.data, it.st.i0, it.st.i1, tMin, span, x0, pw, yOf);
      if (S.persist && pts.length > 12) {
        // 数字荧光：按年龄分 6 段，新亮旧暗
        const K = 6, per = Math.ceil(pts.length / K);
        for (let s = 0; s < K; s++) {
          const a = s * per, b = Math.min(pts.length, a + per + 1);
          if (b - a < 2) continue;
          strokePts(c, pts.slice(a, b), it.color,
            pal.persistFloor + (1 - pal.persistFloor) * (s + 1) / K, 1.5);
        }
      } else {
        strokePts(c, pts, it.color, 1, 1.5);
      }
      // 实时端点标记
      if (S.tEnd === null && it.st.tLast >= tMin && it.st.tLast <= tMax) {
        const ex = xOf(it.st.tLast), ey = yOf(it.data[it.st.i1 - 1].v);
        c.fillStyle = it.color;
        c.beginPath(); c.arc(ex, ey, 2.2, 0, Math.PI * 2); c.fill();
      }
    }

    // 触发点竖标记
    if (S.lastTrig !== null && S.lastTrig >= tMin && S.lastTrig <= tMax) {
      const tx = xOf(S.lastTrig);
      c.strokeStyle = pal.trig; c.lineWidth = 1.2;
      c.setLineDash([5, 4]);
      c.beginPath(); c.moveTo(tx, y0); c.lineTo(tx, y0 + ph); c.stroke();
      c.setLineDash([]);
      c.fillStyle = pal.trig;
      c.font = '600 10px "Cascadia Mono",Consolas,monospace';
      c.fillText('T', clamp(tx + 3, x0, x0 + pw - 10), y0 + 10);
    }

    // 时间刻度：相对触发点（在窗内）或窗口起点，每 2 div 一标
    const ref = (S.lastTrig !== null && S.lastTrig >= tMin && S.lastTrig <= tMax) ? S.lastTrig : tMin;
    c.font = '9.5px "Cascadia Mono",Consolas,monospace';
    c.fillStyle = pal.dim;
    for (let i = 0; i <= 10; i += 2) {
      const t = tMin + span * i / 10;
      const label = (t - ref >= 0 ? '+' : '') + fmtTime(t - ref);
      c.textAlign = i === 0 ? 'left' : i === 10 ? 'right' : 'center';
      c.fillText(label, x0 + pw * i / 10, h - 6);
    }
    c.textAlign = 'left';
    // 右端绝对时刻（离开实时时）
    if (S.tEnd !== null) {
      c.fillStyle = pal.fg;
      c.textAlign = 'right';
      c.fillText(new Date(tMax * 1000).toLocaleTimeString(), x0 + pw, y0 - 1);
      c.textAlign = 'left';
    }

    // 垂直刻度：按当前模式标各通道量程，颜色与通道一致
    c.font = '9px "Cascadia Mono",Consolas,monospace';
    for (let i = 0; i < items.length; i++) {
      const it = items[i];
      const band = bands[i];
      c.fillStyle = it.color;
      if (band) {
        c.fillText(fmtNum(it.r.hi), x0 + pw + 5, band.y + 9);
        c.fillText(fmtNum(it.r.lo), x0 + pw + 5, band.y + band.h - 2);
        if (band.h > 30) c.fillText(it.m.unit || '', x0 + pw + 5, band.y + band.h / 2 + 3);
      } else {
        // 叠加：右侧按通道分段标 hi/lo；通道多时单行紧凑
        const segH = ph / items.length;
        const sy = y0 + i * segH;
        if (items.length <= 6) {
          c.fillText(fmtNum(it.r.hi), x0 + pw + 5, sy + 9);
          c.fillText(fmtNum(it.r.lo), x0 + pw + 5, sy + segH - 2);
          if (segH > 34) c.fillText(it.m.unit || '', x0 + pw + 5, sy + segH / 2 + 3);
        } else {
          c.fillText(`${fmtNum(it.r.hi)}…${fmtNum(it.r.lo)}`, x0 + pw + 5, sy + segH / 2 + 3);
        }
      }
    }

    // 十字光标/选区覆盖层（复用 charts.js）：分轨用虚拟量程把 y 映射进各自带
    if (xh) {
      const ranges = new Map();
      for (let i = 0; i < items.length; i++) {
        const it = items[i], band = bands[i];
        if (band) {
          const { lo, hi } = it.r;
          const spanR = Math.max(1e-9, hi - lo);
          const vlo = lo - spanR * (y0 + ph - band.y - band.h) / band.h;
          ranges.set(it.ch.key, { lo: vlo, hi: vlo + spanR * ph / band.h });
        } else ranges.set(it.ch.key, it.r);
      }
      xh.geom = {
        x0, y0, pw, ph, w, h, tMin, tMax, span,
        live: S.tEnd === null,
        series: items.map((it) => ({ key: it.ch.key, label: it.m.label, unit: it.m.unit, color: it.color, data: it.data })),
        ranges,
      };
      xhOverlay(xh, c, pal);
    }

    // 状态旗标 + 视口外露（验收可读）
    const flagTxt = S.run === 'hold' ? 'HOLD' : S.waitTrig ? '等待触发' : '';
    flag.hidden = !flagTxt;
    setText(flag, flagTxt);
    flag.classList.toggle('hold', S.run === 'hold');
    cv.dataset.span = S.span.toFixed(2);
    cv.dataset.live = S.tEnd === null ? '1' : '0';
    cv.dataset.mode = S.mode;
    cv.dataset.run = S.run;

    // 测量行（节流写 DOM）
    const now = performance.now();
    if (now - lastMeas > MEAS_MS) { lastMeas = now; updateMeas(items); }

    // 帧耗时自测
    const dt = performance.now() - t0;
    perf.samples.push(dt);
    if (perf.samples.length > 600) perf.samples.shift();
    perf.n++; perf.last = dt;
    if (now - perf.lastReport > 5000 && perf.samples.length > 60) {
      perf.lastReport = now;
      const sorted = [...perf.samples].sort((a, b) => a - b);
      perf.p95 = sorted[Math.floor(sorted.length * 0.95)];
      perf.p50 = sorted[Math.floor(sorted.length * 0.5)];
      console.info(`[scope] 帧耗时 p95=${perf.p95.toFixed(2)}ms p50=${perf.p50.toFixed(2)}ms 样本=${sorted.length} 通道=${items.length}`);
    }
  }

  // ---------- 测量行 ----------
  let measSig = '';
  const measRows = new Map();
  function updateMeas(items) {
    const sig = items.map((it) => it.ch.key).join('|');
    if (sig !== measSig) {
      measSig = sig; measRows.clear(); meas.innerHTML = '';
      for (const it of items) {
        const d = document.createElement('div');
        d.className = 'sc-m';
        d.style.setProperty('--sc', it.color);
        d.innerHTML = `<i class="sc-dot"></i><span class="sc-mn">${esc(it.m.label)}</span>` +
          ['min', 'max', 'mean', 'rms', 'pp', 'freq'].map((k) =>
            `<span class="sc-mv">${k}<b data-m="${k}">—</b></span>`).join('');
        meas.appendChild(d);
        const row = { el: d };
        for (const k of ['min', 'max', 'mean', 'rms', 'pp', 'freq']) row[k] = d.querySelector(`[data-m=${k}]`);
        measRows.set(it.ch.key, row);
      }
    }
    for (const it of items) {
      const row = measRows.get(it.ch.key);
      if (!row) continue;
      const st = it.st;
      const ac = it.ch.ac, mean = st ? st.mean : 0;
      setText(row.min, st ? fmtNum(ac ? st.min - mean : st.min) : '—');
      setText(row.max, st ? fmtNum(ac ? st.max - mean : st.max) : '—');
      setText(row.mean, st ? fmtNum(ac ? 0 : st.mean) : '—');
      setText(row.rms, st ? fmtNum(ac ? Math.sqrt(Math.max(0, st.rms * st.rms - mean * mean)) : st.rms) : '—');
      setText(row.pp, st ? fmtNum(st.pp) : '—');
      setText(row.freq, st && st.freq !== null ? st.freq.toFixed(2) + 'Hz' : '—');
    }
  }

  // ---------- 通道 desk ----------
  function rebuildDesk() {
    desk.innerHTML = '';
    S.chans.forEach((ch, i) => {
      const m = chanMeta(ch);
      const chip = document.createElement('div');
      chip.className = 'sc-chip' + (ch.on ? '' : ' off');
      chip.dataset.key = ch.key;
      chip.style.setProperty('--sc', colorOf(i));
      chip.title = `${m.label}（${ch.key}）· 点击开关 · 上下拖拽调垂直偏移 · 点徽章设量程`;
      const badgeTxt = ch.vert === 'auto' ? 'AUTO' : fmtVdiv(ch.vert);
      chip.innerHTML = `<i class="sc-dot"></i><span class="sc-name">${esc(m.label)}</span>` +
        `<button class="sc-badge" data-k="badge">${esc(badgeTxt)}</button>` +
        (ch.ac ? '<span class="sc-ac">AC</span>' : '');
      desk.appendChild(chip);
    });
    const add = document.createElement('button');
    add.className = 'sc-btn sc-add'; add.dataset.k = 'add'; add.textContent = '＋通道';
    desk.appendChild(add);
    const math = document.createElement('button');
    math.className = 'sc-btn sc-math'; math.dataset.k = 'math'; math.textContent = 'ƒ 数学';
    desk.appendChild(math);
    syncNeeded();
  }
  function refreshBadges() {
    for (const ch of S.chans) {
      const chip = desk.querySelector(`.sc-chip[data-key="${CSS.escape(ch.key)}"]`);
      if (!chip) continue;
      chip.classList.toggle('off', !ch.on);
      const b = chip.querySelector('[data-k=badge]');
      setText(b, ch.vert === 'auto' ? 'AUTO' : fmtVdiv(ch.vert));
      let ac = chip.querySelector('.sc-ac');
      if (ch.ac && !ac) { ac = document.createElement('span'); ac.className = 'sc-ac'; ac.textContent = 'AC'; chip.appendChild(ac); }
      if (!ch.ac && ac) ac.remove();
    }
  }

  // ---------- 弹出层（量程设置 / 触发 / 通道选择 / 数学） ----------
  let popAnchor = null;
  function openPop(anchor, html) {
    popAnchor = anchor;
    pop.innerHTML = html;
    pop.hidden = false;
    const z = getUiScale();
    const rr = root.getBoundingClientRect(), ar = anchor.getBoundingClientRect();
    let left = (ar.left - rr.left) / z, top = (ar.bottom - rr.top) / z + 4;
    pop.style.left = '0px'; pop.style.top = '0px';
    const pw2 = pop.offsetWidth, ph2 = pop.offsetHeight;
    left = clamp(left, 4, Math.max(4, rr.width / z - pw2 - 4));
    if (top + ph2 > rr.height / z - 4) top = Math.max(4, (ar.top - rr.top) / z - ph2 - 4);
    pop.style.left = left + 'px'; pop.style.top = top + 'px';
  }
  function closePop() { pop.hidden = true; pop.innerHTML = ''; popAnchor = null; }

  function openVertPop(ch, anchor) {
    const isAuto = ch.vert === 'auto';
    openPop(anchor, `
      <div class="sc-ph">垂直 · ${esc(chanMeta(ch).label)}</div>
      <div class="sc-row">
        <button class="sc-btn ${isAuto ? 'on' : ''}" data-a="auto">AUTO</button>
        <button class="sc-btn" data-a="vdn">−</button>
        <b class="sc-vd">${isAuto ? '自动' : fmtVdiv(ch.vert)}</b>
        <button class="sc-btn" data-a="vdp">＋</button>
      </div>
      <div class="sc-row">
        <button class="sc-btn ${ch.ac ? 'on' : ''}" data-a="ac">AC 耦合</button>
        <button class="sc-btn" data-a="off0">偏移归零</button>
      </div>
      ${ch.math ? '<div class="sc-row"><button class="sc-btn sc-del" data-a="del">删除数学通道</button></div>' : ''}`);
    pop.onclick = (ev) => {
      const b = ev.target.closest('[data-a]');
      if (!b) return;
      const a = b.dataset.a;
      if (a === 'auto') ch.vert = 'auto';
      else if (a === 'vdp' || a === 'vdn') {
        // auto → 手动：先按当前自动量程的 1/8 吸附到最近 1-2-5 档，再步进
        if (ch.vert === 'auto') {
          const tMax = S.tEnd ?? nowSec(), tMin = tMax - S.span;
          const st = statsOf(chanData(ch, tMin, tMax), tMin, tMax);
          const r = rangeOf(ch, st);
          const target = Math.max(1e-3, (r.hi - r.lo) / 8);
          let best = 0;
          for (let i = 1; i < VDIVS.length; i++) if (Math.abs(VDIVS[i] - target) < Math.abs(VDIVS[best] - target)) best = i;
          ch.vert = VDIVS[best];
        }
        let idx = VDIVS.findIndex((v) => Math.abs(v - ch.vert) < v * 1e-6);
        if (idx < 0) idx = VDIVS.findIndex((v) => v >= ch.vert);
        idx = clamp(idx + (a === 'vdp' ? 1 : -1), 0, VDIVS.length - 1);
        ch.vert = VDIVS[idx];
      } else if (a === 'ac') ch.ac = !ch.ac;
      else if (a === 'off0') ch.offset = 0;
      else if (a === 'del') { S.chans = S.chans.filter((c) => c !== ch); rebuildDesk(); closePop(); save(); backfill(); return; }
      refreshBadges(); save();
      openVertPop(ch, anchor);   // 重建以反映新状态
    };
  }
  function openTrigPop(anchor) {
    const srcs = [...needed].filter((k) => known.has(k) || buf.has(k));
    const allKeys = [...new Set([...known.keys(), ...buf.keys()])];
    openPop(anchor, `
      <div class="sc-ph">触发</div>
      <div class="sc-row"><span>源</span>
        <select data-a="src">${allKeys.map((k) => `<option value="${esc(k)}" ${k === S.trig.src ? 'selected' : ''}>${esc(meta(k).label)}</option>`).join('')}</select>
      </div>
      <div class="sc-row"><span>电平</span><input type="number" step="any" data-a="level" value="${S.trig.level}"></div>
      <div class="sc-row"><span>沿</span>
        <div class="seg sc-seg">
          <button data-a="rise" class="${S.trig.edge === 'rise' ? 'on' : ''}">上升</button>
          <button data-a="fall" class="${S.trig.edge === 'fall' ? 'on' : ''}">下降</button>
        </div>
      </div>
      <div class="sc-row"><span>模式</span>
        <div class="seg sc-seg">
          ${['auto', 'normal', 'single'].map((m) => `<button data-a="m_${m}" class="${S.trig.mode === m ? 'on' : ''}">${m === 'auto' ? 'Auto' : m === 'normal' ? 'Normal' : 'Single'}</button>`).join('')}
        </div>
      </div>
      <div class="sc-hint">Auto 自由运行；Normal 触发才刷新；Single 触发一次即 HOLD。</div>`);
    pop.onchange = (ev) => {
      const t = ev.target;
      if (t.dataset.a === 'src') { S.trig.src = t.value; syncNeeded(); save(); }
      if (t.dataset.a === 'level') { S.trig.level = Number(t.value) || 0; save(); }
    };
    pop.onclick = (ev) => {
      const b = ev.target.closest('[data-a]');
      if (!b || b.tagName === 'SELECT' || b.tagName === 'INPUT') return;
      const a = b.dataset.a;
      if (a === 'rise' || a === 'fall') S.trig.edge = a;
      else if (a.startsWith('m_')) {
        S.trig.mode = a.slice(2);
        if (S.trig.mode === 'single') { S.armed = true; S.waitTrig = true; if (S.tEnd === null) S.tEnd = nowSec(); }
        if (S.trig.mode === 'normal') { S.waitTrig = true; if (S.tEnd === null) S.tEnd = nowSec(); }
        if (S.trig.mode === 'auto') { S.waitTrig = false; S.armed = false; if (S.run === 'run') S.tEnd = null; }
      }
      save(); syncRunBtns(); openTrigPop(anchor);
    };
  }
  function openPicker(anchor) {
    const groups = {};
    for (const [k, m] of known) (groups[m.group] = groups[m.group] || []).push(m);
    const picked = new Set(S.chans.filter((c) => !c.math).map((c) => c.key));
    openPop(anchor, `
      <div class="sc-ph">添加通道</div>
      <div class="sc-pick">${Object.entries(groups).map(([g, list]) =>
        `<div class="sc-pg">${esc(g)}</div>` + list.map((m) =>
          `<button class="sc-pi ${picked.has(m.key) ? 'on' : ''}" data-k="${esc(m.key)}">${esc(m.label)}</button>`).join('')).join('')}
      </div>`);
    pop.onclick = (ev) => {
      const b = ev.target.closest('[data-k]');
      if (!b) return;
      const k = b.dataset.k;
      const exist = S.chans.find((c) => c.key === k && !c.math);
      if (exist) { exist.on = !exist.on; }
      else S.chans.push({ key: k, on: true, vert: 'auto', offset: 0, ac: false, math: null });
      rebuildDesk(); save(); backfill(); openPicker(anchor);
    };
  }
  function openMathPop(anchor) {
    const keys = [...known.keys()].filter((k) => buf.has(k) || needed.has(k));
    const opts = keys.map((k) => `<option value="${esc(k)}">${esc(meta(k).label)}</option>`).join('');
    openPop(anchor, `
      <div class="sc-ph">数学通道</div>
      <div class="sc-row"><span>类型</span>
        <div class="seg sc-seg">
          <button data-a="t_sub" class="on">A−B</button>
          <button data-a="t_diff">d/dt</button>
        </div>
      </div>
      <div class="sc-row"><span>A</span><select data-a="ma">${opts}</select></div>
      <div class="sc-row" data-r="b"><span>B</span><select data-a="mb">${opts}</select></div>
      <div class="sc-row"><button class="sc-btn on" data-a="add">添加</button></div>`);
    let type = 'sub';
    const bRow = pop.querySelector('[data-r=b]');
    pop.onclick = (ev) => {
      const b = ev.target.closest('[data-a]');
      if (!b) return;
      const a = b.dataset.a;
      if (a === 't_sub' || a === 't_diff') {
        type = a.slice(2);
        pop.querySelector('[data-a=t_sub]').classList.toggle('on', type === 'sub');
        pop.querySelector('[data-a=t_diff]').classList.toggle('on', type === 'diff');
        bRow.style.display = type === 'sub' ? '' : 'none';
      } else if (a === 'add') {
        const ma = pop.querySelector('[data-a=ma]').value;
        const mb = pop.querySelector('[data-a=mb]').value;
        if (type === 'sub' && ma === mb) { ctx.toast('A−B 需要两个不同通道'); return; }
        const key = type === 'sub' ? `M:sub:${ma}:${mb}` : `M:diff:${ma}`;
        if (S.chans.some((c) => c.key === key)) { ctx.toast('该数学通道已存在'); return; }
        S.chans.push({ key, on: true, vert: 'auto', offset: 0, ac: false, math: { type, a: ma, b: type === 'sub' ? mb : null } });
        rebuildDesk(); save(); closePop();
      }
    };
  }

  // ---------- 工具条事件 ----------
  function syncTb() {
    top.querySelectorAll('[data-k=tb] button').forEach((b) =>
      b.classList.toggle('on', Number(b.dataset.s) === S.span && S.tEnd === null));
  }
  function syncMode() {
    top.querySelectorAll('[data-k=mode] button').forEach((b) =>
      b.classList.toggle('on', b.dataset.m === S.mode));
  }
  function syncRunBtns() {
    top.querySelector('[data-k=run]').classList.toggle('on', S.run === 'run');
    top.querySelector('[data-k=hold]').classList.toggle('on', S.run === 'hold');
    top.querySelector('[data-k=single]').classList.toggle('on', S.trig.mode === 'single' && S.armed);
    top.querySelector('[data-k=persist]').classList.toggle('on', S.persist);
  }
  function setRun(run) {
    S.run = run;
    if (run === 'hold') { if (S.tEnd === null) S.tEnd = nowSec(); }
    else {
      if (S.trig.mode === 'auto') { S.tEnd = null; S.waitTrig = false; }
      else if (S.trig.mode === 'single') { S.armed = true; S.waitTrig = true; if (S.tEnd === null) S.tEnd = nowSec(); }
      else { S.waitTrig = true; if (S.tEnd === null) S.tEnd = nowSec(); }
    }
    syncRunBtns(); save();
  }
  top.addEventListener('click', (ev) => {
    const b = ev.target.closest('button');
    if (!b) return;
    const k = b.dataset.k, m = b.dataset.m, s = b.dataset.s;
    if (m) { S.mode = m; syncMode(); save(); return; }
    if (s !== undefined && b.closest('[data-k=tb]')) {
      S.span = Number(s);
      if (S.run === 'run' && S.trig.mode === 'auto') S.tEnd = null;
      syncTb(); save(); backfill(); return;
    }
    if (k === 'run') setRun('run');
    else if (k === 'hold') setRun('hold');
    else if (k === 'single') {
      S.trig.mode = 'single'; S.armed = true; S.waitTrig = true; S.run = 'run';
      if (S.tEnd === null) S.tEnd = nowSec();
      syncRunBtns(); save();
    } else if (k === 'trig') openTrigPop(b);
    else if (k === 'persist') { S.persist = !S.persist; syncRunBtns(); save(); }
    else if (k === 'png') exportPng();
    else if (k === 'csv') exportCsv();
  });

  // ---------- desk 事件：点击开关 / 徽章设置 / 拖拽偏移 ----------
  let chipDrag = null;
  desk.addEventListener('pointerdown', (ev) => {
    const chip = ev.target.closest('.sc-chip');
    if (!chip || ev.target.closest('[data-k=badge]')) return;
    const ch = S.chans.find((c) => c.key === chip.dataset.key);
    if (!ch) return;
    chip.setPointerCapture(ev.pointerId);
    chipDrag = { ch, id: ev.pointerId, y0: ev.clientY, off0: ch.offset, moved: false };
  });
  desk.addEventListener('pointermove', (ev) => {
    if (!chipDrag || ev.pointerId !== chipDrag.id) return;
    const z = getUiScale();
    const dy = (ev.clientY - chipDrag.y0) / z;
    if (Math.abs(dy) > 4) chipDrag.moved = true;
    if (chipDrag.moved) {
      // 拖拽向下 = 曲线向下 = 偏移减小；按当前量程换算
      const data = chanData(chipDrag.ch, (S.tEnd ?? nowSec()) - S.span, S.tEnd ?? nowSec());
      const st = statsOf(data, (S.tEnd ?? nowSec()) - S.span, S.tEnd ?? nowSec());
      const r = rangeOf(chipDrag.ch, st);
      const hpx = Math.max(40, cv.clientHeight - PAD_T - PAD_B);
      chipDrag.ch.offset = chipDrag.off0 - dy / hpx * (r.hi - r.lo);
      refreshBadges();
    }
  });
  const chipUp = (ev) => {
    if (!chipDrag || ev.pointerId !== chipDrag.id) return;
    const d = chipDrag; chipDrag = null;
    if (!d.moved && ev.type === 'pointerup') {
      d.ch.on = !d.ch.on;
      refreshBadges(); syncNeeded(); save();
      if (d.ch.on) backfill();
    } else if (d.moved) save();
  };
  desk.addEventListener('pointerup', chipUp);
  desk.addEventListener('pointercancel', chipUp);
  desk.addEventListener('click', (ev) => {
    const badge = ev.target.closest('[data-k=badge]');
    if (badge) {
      const chip = badge.closest('.sc-chip');
      const ch = S.chans.find((c) => c.key === chip.dataset.key);
      if (ch) openVertPop(ch, badge);
      return;
    }
    const add = ev.target.closest('[data-k=add]');
    if (add) { openPicker(add); return; }
    const math = ev.target.closest('[data-k=math]');
    if (math) openMathPop(math);
  });

  // ---------- 画布交互：平移 / 捏合 / 滚轮 / 双击 / Alt 偏移 ----------
  const plotW = () => Math.max(20, cv.clientWidth - PAD_L - PAD_R);
  function zoomAt(frac, factor) {
    const tMax = S.tEnd ?? nowSec();
    const anchor = tMax - S.span + frac * S.span;
    const span = clamp(S.span * factor, SPAN_MIN, SPAN_MAX);
    S.span = span;
    const end = anchor + (1 - frac) * span;
    if (S.run === 'run' && S.trig.mode === 'auto') S.tEnd = end > nowSec() - 0.15 ? null : end;
    else S.tEnd = end;
    syncTb(); save();
    if (span > S.span * 1.0 && nowSec() - lastPull > 2) backfill();
  }
  cv.addEventListener('wheel', (ev) => {
    ev.preventDefault();
    const z = getUiScale();
    const r = cv.getBoundingClientRect();
    const frac = clamp((ev.clientX - r.left) / z - PAD_L, 0, plotW()) / plotW();
    zoomAt(frac, Math.exp(ev.deltaY * 0.0016));
  }, { passive: false });

  const pts = new Map();
  let panBase = null, pinchBase = null, altDrag = null;
  cv.addEventListener('pointerdown', (ev) => {
    if (ev.altKey) {
      // Alt+拖拽：调指针下最近曲线的垂直偏移
      const z = getUiScale();
      const r = cv.getBoundingClientRect();
      const px = (ev.clientX - r.left) / z, py = (ev.clientY - r.top) / z;
      const tMax = S.tEnd ?? nowSec(), tMin = tMax - S.span;
      const vis = visChans();
      let best = null, bestDy = Infinity;
      const ph = Math.max(20, cv.clientHeight - PAD_T - PAD_B);
      vis.forEach((ch, i) => {
        const data = chanData(ch, tMin, tMax);
        const st = statsOf(data, tMin, tMax);
        if (!st) return;
        const rr = rangeOf(ch, st);
        const j = lowerBound(data, tMin + (px - PAD_L) / plotW() * S.span);
        const p = data[clamp(j, st.i0, st.i1 - 1)];
        if (!p) return;
        const bandH = S.mode === 'split' ? ph / vis.length : ph;
        const by0 = S.mode === 'split' ? PAD_T + i * bandH : PAD_T;
        const y = by0 + bandH - ((ch.ac ? p.v - st.mean : p.v) - rr.lo) / Math.max(1e-9, rr.hi - rr.lo) * bandH;
        const dy = Math.abs(y - py);
        if (dy < bestDy) { bestDy = dy; best = { ch, r: rr, bandH }; }
      });
      if (best) {
        cv.setPointerCapture(ev.pointerId);
        altDrag = { id: ev.pointerId, y0: ev.clientY, off0: best.ch.offset, ch: best.ch, r: best.r, bandH: best.bandH };
      }
      return;
    }
    cv.setPointerCapture(ev.pointerId);
    pts.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
    if (pts.size === 1) {
      panBase = { x: ev.clientX, end: S.tEnd ?? nowSec(), span: S.span };
      cv.classList.add('panning');
    } else if (pts.size === 2) {
      const [a, b] = [...pts.values()];
      const z = getUiScale();
      const r = cv.getBoundingClientRect();
      pinchBase = {
        dist: Math.max(8, Math.hypot(a.x - b.x, a.y - b.y)),
        span: S.span,
        frac: clamp(((a.x + b.x) / 2 - r.left) / z - PAD_L, 0, plotW()) / plotW(),
        end: S.tEnd ?? nowSec(),
      };
      panBase = null;
    }
  });
  cv.addEventListener('pointermove', (ev) => {
    const z = getUiScale();
    if (altDrag && ev.pointerId === altDrag.id) {
      const dy = (ev.clientY - altDrag.y0) / z;
      altDrag.ch.offset = altDrag.off0 - dy / altDrag.bandH * (altDrag.r.hi - altDrag.r.lo);
      return;
    }
    if (!pts.has(ev.pointerId)) return;
    pts.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
    if (pts.size === 2 && pinchBase) {
      const [a, b] = [...pts.values()];
      const dist = Math.max(8, Math.hypot(a.x - b.x, a.y - b.y));
      const anchor = pinchBase.end - pinchBase.span + pinchBase.frac * pinchBase.span;
      const span = clamp(pinchBase.span * pinchBase.dist / dist, SPAN_MIN, SPAN_MAX);
      S.span = span;
      const end = anchor + (1 - pinchBase.frac) * span;
      if (S.run === 'run' && S.trig.mode === 'auto') S.tEnd = end > nowSec() - 0.15 ? null : end;
      else S.tEnd = end;
      syncTb();
    } else if (pts.size === 1 && panBase) {
      const dt = (ev.clientX - panBase.x) / z / plotW() * panBase.span;
      const end = panBase.end - dt;
      if (S.run === 'run' && S.trig.mode === 'auto') S.tEnd = end > nowSec() - 0.15 ? null : end;
      else S.tEnd = end;
    }
  });
  const dropPoint = (ev) => {
    if (altDrag && ev.pointerId === altDrag.id) { altDrag = null; save(); return; }
    pts.delete(ev.pointerId);
    if (pts.size < 2) pinchBase = null;
    if (pts.size === 1) { const [p] = [...pts.values()]; panBase = { x: p.x, end: S.tEnd ?? nowSec(), span: S.span }; }
    if (!pts.size) { panBase = null; cv.classList.remove('panning'); save(); }
  };
  cv.addEventListener('pointerup', dropPoint);
  cv.addEventListener('pointercancel', dropPoint);
  cv.addEventListener('dblclick', () => {
    S.span = 10; S.tEnd = null;
    if (S.run === 'hold') S.run = 'run';
    S.waitTrig = false;
    syncTb(); syncRunBtns(); save(); backfill();
  });

  // ---------- 导出 ----------
  function exportPng() {
    cv.toBlob((blob) => { if (blob) download(blob, `scope-${stamp()}.png`); }, 'image/png');
  }
  function exportCsv() {
    const tMax = S.tEnd ?? nowSec(), tMin = tMax - S.span;
    const vis = visChans();
    if (!vis.length) { ctx.toast('没有可见通道'); return; }
    const datas = vis.map((ch) => ({ ch, m: chanMeta(ch), data: chanData(ch, tMin, tMax) }));
    const base = datas[0].data;
    const i0 = lowerBound(base, tMin), i1 = lowerBound(base, tMax);
    const tol = Math.max(0.05, S.span / 500);
    const lines = ['time_s,' + datas.map((d) => d.ch.key).join(',')];
    for (let i = i0; i < i1; i++) {
      const t = base[i].t;
      const row = [t.toFixed(3)];
      for (let d = 0; d < datas.length; d++) {
        if (d === 0) { row.push(base[i].v); continue; }
        const arr = datas[d].data;
        const j = lowerBound(arr, t);
        let v = null;
        if (j < arr.length && Math.abs(arr[j].t - t) <= tol) v = arr[j].v;
        else if (j > 0 && Math.abs(arr[j - 1].t - t) <= tol) v = arr[j - 1].v;
        row.push(v === null ? '' : v);
      }
      lines.push(row.join(','));
    }
    download(new Blob([lines.join('\n')], { type: 'text/csv' }), `scope-${stamp()}.csv`);
  }

  // ---------- 弹出层关闭 ----------
  document.addEventListener('pointerdown', (ev) => {
    if (pop.hidden) return;
    if (pop.contains(ev.target) || (popAnchor && popAnchor.contains(ev.target))) return;
    closePop();
  }, true);
  document.addEventListener('keydown', (ev) => { if (ev.key === 'Escape' && !pop.hidden) closePop(); });

  // ---------- tick 订阅 ----------
  const offTick = ctx.onTick((msg) => {
    if (!alive) return;
    const flat = flattenTele(msg.telemetry);
    const t = nowSec();
    // 动态发现新通道：desk 候选与订阅同步扩展
    let discovered = false;
    for (const k of Object.keys(flat)) {
      if (!known.has(k)) { known.set(k, { key: k, label: k, unit: '', group: '其他' }); discovered = true; }
    }
    for (const k of needed) {
      if (k in flat) pushPoint(k, t, flat[k]);
    }
    if (discovered && !pop.hidden && popAnchor && popAnchor.dataset.k === 'add') openPicker(popAnchor);
    // 缓冲跨度不足时补回填（节流）
    if (nowSec() - lastPull > 3) {
      let bufSpan = 0;
      for (const k of needed) {
        const arr = buf.get(k);
        if (arr && arr.length > 1) bufSpan = Math.max(bufSpan, arr[arr.length - 1].t - arr[0].t);
      }
      if (bufSpan < S.span * 0.8) backfill();
    }
  });

  // ---------- rAF 渲染循环 ----------
  function frame() {
    if (!alive) return;
    raf = requestAnimationFrame(frame);
    if (document.hidden) return;
    draw();
    syncTb();
  }

  // ---------- 验收/调试钩子 ----------
  window.__linkhubScope = {
    S, buf, pushPoint, backfill,
    perf: () => ({ p95: perf.p95, p50: perf.p50, n: perf.n, last: perf.last }),
    stats: () => {
      const tMax = S.tEnd ?? nowSec(), tMin = tMax - S.span;
      return visChans().map((ch) => ({ key: ch.key, st: statsOf(chanData(ch, tMin, tMax), tMin, tMax) }));
    },
  };

  // ---------- 主题切换：desk 色标与测量行通道色跟随调色板 ----------
  // 只更新 --sc 自定义属性，不重建 DOM（曲线/网格每帧自取 palette，无需在此处理）
  const onTheme = () => {
    desk.querySelectorAll('.sc-chip').forEach((chip) => {
      const i = S.chans.findIndex((c) => c.key === chip.dataset.key);
      if (i >= 0) chip.style.setProperty('--sc', colorOf(i));
    });
    for (const [key, row] of measRows) {
      const i = S.chans.findIndex((c) => c.key === key);
      if (i >= 0) row.el.style.setProperty('--sc', colorOf(i));
    }
  };
  window.addEventListener('theme', onTheme);

  // ---------- 启动 ----------
  xh = installCrosshair(cv);
  rebuildDesk();
  syncMode(); syncTb(); syncRunBtns();
  if (S.trig.mode !== 'auto') { S.waitTrig = true; S.tEnd = nowSec(); }
  frame();
  backfill();
  scheduleHd();

  return () => {
    alive = false;
    offTick();
    window.removeEventListener('theme', onTheme);
    clearTimeout(hdTimer); clearTimeout(backfillTimer); clearTimeout(saveTimer);
    cancelAnimationFrame(raf);
    closePop();
    if (window.__linkhubScope && window.__linkhubScope.S === S) delete window.__linkhubScope;
  };
}

export default { mountScope };