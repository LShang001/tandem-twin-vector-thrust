/** @file charts.js  @module LinkHub/图表
 * @brief 绘制折线、面积、频谱及柱状图。 @details 根据像素倍率与界面缩放适配画布。
 * @frame 画布坐标  @units 像素 */

import { currentTheme, getUiScale, serverNow } from './core.js';

/**
 * 画布适配：物理像素 = CSS 像素 × 设备像素比 × 全局界面缩放（根元素 CSS zoom 不计入 devicePixelRatio）。
 * 面板隐藏或尚未布局时 clientWidth 为 0：不改画布，返回 w=h=0，调用方据此跳过绘制。
 */
export function fitCanvas(canvas) {
  const k = (window.devicePixelRatio || 1) * (getUiScale() || 1);
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  const c = canvas.getContext('2d');
  if (!w || !h) return { c, w: 0, h: 0, k };
  if (canvas.width !== Math.round(w * k) || canvas.height !== Math.round(h * k)) {
    canvas.width = Math.round(w * k);
    canvas.height = Math.round(h * k);
  }
  c.setTransform(k, 0, 0, k, 0, 0);
  return { c, w, h, k };
}

/**
 * 某功能码最近一帧的服务端时刻（秒）= 本拍服务端时间 − 该帧距今毫秒。
 * 用作采样时间戳：同一帧在多拍里重复出现时时间戳不变，调用方按「时间必须前进」去重。
 * 后端尚未下发 ages 时退回本拍时间。
 */
export function frameTime(state, func) {
  const logTime = state?.tele?.replay?.t_ms;
  if (state?.status?.replay?.on && Number.isFinite(logTime)) return logTime / 1000;
  const ts = state && Number.isFinite(state.tickTs) ? state.tickTs : serverNow();
  const age = state && state.ages ? state.ages[String(func)] : undefined;
  return Number.isFinite(age) ? ts - age / 1000 : ts;
}

/**
 * 面板过期标记：根元素切换 .is-stale（样式由 css 定义），并显示/隐藏一枚「数据过期」角标。
 * 角标用 textContent 写入，状态没变不碰 DOM。
 * @param el    面板根元素（mount 传入的 el）
 * @param stale 是否过期
 * @param text  角标文字（默认「数据过期」）
 */
export function markStale(el, stale, text = '数据过期') {
  if (!el) return;
  if (el.classList.contains('is-stale') !== !!stale) el.classList.toggle('is-stale', !!stale);
  let tag = el.__staleTag;
  if (!tag) {
    tag = document.createElement('span');
    tag.className = 'stale-tag';
    tag.setAttribute('role', 'status');
    const base = 'pointer-events:none;font:600 10.5px "Segoe UI",sans-serif;padding:1px 6px;'
      + 'border-radius:5px;background:rgba(245,158,11,.18);color:var(--warn,#f59e0b);white-space:nowrap;';
    tag.hidden = true;
    // 角标放进标题栏（工作台卡片的 .hd、独立窗的标题行），不压住内容区的读数和按钮
    const head = el.closest('.wcard')?.querySelector(':scope > .hd > h3')
      || (el.id === 'body' ? document.getElementById('ttl') : null);
    if (head) {
      tag.style.cssText = base + 'margin-left:8px;align-self:center;';
      head.after(tag);
    } else {
      tag.style.cssText = base + 'position:absolute;right:6px;bottom:6px;z-index:30;';
      if (getComputedStyle(el).position === 'static') el.style.position = 'relative';
      el.appendChild(tag);
    }
    el.__staleTag = tag;
    el.classList.add('has-stale-tag');   // 有自带角标，样式层不再叠加 ::after 徽标
  }
  if (tag.textContent !== text) tag.textContent = text;
  if (tag.hidden !== !stale) tag.hidden = !stale;
}

/**
 * 断线阈值：窗口内相邻采样间隔中位数的 5 倍（下限 0.25 s）。
 * 间隔超过阈值视为数据缺口，折线在此断开，不把掉数据画成一条直线。
 */
export function gapLimit(data, i0, i1) {
  const n = i1 - i0;
  if (n < 3) return Infinity;
  const step = Math.max(1, Math.floor(n / 64));
  const dts = [];
  for (let i = i0 + 1; i < i1; i += step) dts.push(data[i].t - data[i - 1].t);
  dts.sort((a, b) => a - b);
  return Math.max(0.25, 5 * dts[dts.length >> 1]);
}

function cssVar(name, fallback) {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  return v || fallback;
}

let _palCache = null, _palTheme = '';
export function palette() {
  const light = currentTheme() === 'light';
  const key = light ? 'light' : 'dark';
  if (_palCache && _palTheme === key) return _palCache;
  _palTheme = key;
  // dim/fg 对比度对各自底色约 4.7:1 以上
  _palCache = light ? {
    grid: 'rgba(20,40,70,.12)', axis: 'rgba(14,116,144,.45)',
    fg: 'rgba(22,35,58,.72)', dim: 'rgba(22,35,58,.65)',
    fillAlpha: '30', persistFloor: 0.30, trig: '#b45309',
  } : {
    grid: 'rgba(255,255,255,.05)', axis: 'rgba(34,211,238,.30)',
    fg: 'rgba(233,238,251,.55)', dim: 'rgba(233,238,251,.50)',
    fillAlpha: '42', persistFloor: 0.18, trig: '#f59e0b',
  };
  return _palCache;
}

// 个别调用方（imu.js）把 'var(--cyan)' 传给 getPropertyValue 恒得空串，
// 回退到深色主题亮色常量；浅色下把这些回退亮色映射为同色相深色，
// 保证浅底曲线可辨。仅调色补偿，不改数据与调用方契约。
const LIGHT_FALLBACK = {
  '#22d3ee': '#0e7490', '#22c55e': '#15803d', '#f59e0b': '#b45309',
  '#ef4444': '#dc2626', '#3b82f6': '#2563eb', '#a78bfa': '#7c3aed',
};
function seriesColor(color) {
  return currentTheme() === 'light' ? (LIGHT_FALLBACK[color] || color) : color;
}

/**
 * 多通道时序曲线按绝对时间分桶，按真实时刻绘制极值。
 * @param canvas 目标画布
 * @param series [{key, color, data:[{t,v}]}]  data 按时间升序
 * @param opts   { window, tMin, tMax, unit, empty, area, smooth, crosshair, shared }
 *               crosshair=false 关闭十字光标读数与选区测量（默认开启）；
 *               shared=true 所有通道共用一套量程（指令与反馈比对用，误差在图上可见）
 *               时间一律为服务端秒；未给 tMax 时取 serverNow()
 */
export function drawLines(canvas, series, opts = {}) {
  const { c, w, h } = fitCanvas(canvas);
  if (!w || !h) return;   // 面板隐藏或未布局：不画
  const pal = palette();
  // 十字光标/选区测量交互状态（每画布惰性安装一次）；opts.crosshair=false 可关闭
  const xh = opts.crosshair === false ? null : installCrosshair(canvas);
  c.clearRect(0, 0, w, h);

  // 右侧留出来放 y 轴数值；底部留给时间刻度
  const padR = opts.compact ? 39 : 46, padL = 8, padT = opts.compact ? 7 : 12, padB = 18;
  const pw = Math.max(12, w - padL - padR);
  const ph = Math.max(12, h - padT - padB);
  const x0 = padL, y0 = padT;

  // 共用网格路径，一次描边。
  c.save();
  c.strokeStyle = pal.grid;
  c.lineWidth = 1;
  c.beginPath();
  for (let i = 0; i <= 4; i++) {
    const y = Math.round(y0 + ph * i / 4) + .5;
    c.moveTo(x0, y); c.lineTo(x0 + pw, y);
  }
  for (let i = 0; i <= 2; i++) {
    const x = Math.round(x0 + pw * i / 2) + .5;
    c.moveTo(x, y0); c.lineTo(x, y0 + ph);
  }
  c.stroke();
  c.restore();

  const all = series.filter((s) => s.data && s.data.length >= 2)
    .map((s) => ({ ...s, color: seriesColor(s.color) }));
  if (!all.length) {
    c.fillStyle = pal.dim;
    c.font = '13px "Segoe UI",sans-serif';
    c.fillText(opts.empty ?? '等待数据…', x0 + 6, y0 + ph / 2);
    // 无数据帧：几何失效，收起读数框与选区框
    if (xh) { xh.geom = null; xhHideTip(xh); xhHideSel(xh); }
    return;
  }

  const win = opts.window || 60;
  const tMax = opts.tMax ?? serverNow();
  const winMin = tMax - win;
  // 数据还没攒够一个窗口时，时间轴收缩到数据起点，避免左边一大片空白
  let dataStart = Infinity;
  for (const s of all) {
    for (const p of s.data) { if (p.t < dataStart) { dataStart = p.t; break; } }
  }
  // 显式 tMin 优先（曲线缩放/平移时由调用方给定视口），否则收缩到数据起点
  const tMin = Number.isFinite(opts.tMin) ? opts.tMin
    : Math.max(winMin, Number.isFinite(dataStart) ? dataStart : winMin);
  const span = Math.max(1e-6, tMax - tMin);

  // 时间刻度：左中右三点，按窗口长度选单位（缩到 1s 以内用毫秒）
  const xOf = (t) => x0 + (t - tMin) / span * pw;
  const shown = Math.max(0.001, tMax - tMin);
  const tickOf = (sec) => (sec >= 60 ? `${(sec / 60).toFixed(sec % 60 ? 1 : 0)}min`
    : sec >= 10 ? `${Math.round(sec)}s`
    : sec >= 1 ? `${sec.toFixed(1)}s` : `${Math.round(sec * 1000)}ms`);
  c.fillStyle = pal.dim;
  c.font = '11px "Cascadia Mono",Consolas,monospace';
  c.textAlign = 'left';
  if (pw >= 58) c.fillText('-' + tickOf(shown), x0, h - 4);
  c.textAlign = 'center';
  if (pw >= 134) c.fillText('-' + tickOf(shown / 2), x0 + pw / 2, h - 4);
  c.textAlign = 'right';
  // 平移离开实时后右端不再是"现在"，标视口右端的绝对时刻
  const live = opts.replay || !Number.isFinite(opts.tMax) || opts.tMax > serverNow() - 1;
  c.fillText(opts.replay ? '回放' : live ? '现在' : new Date(tMax * 1000).toLocaleTimeString(), x0 + pw, h - 4);

  // 量程：默认每通道各自铺满高度。
  // 共用一套量程时，航向 106° 这种大范围和横滚 0.06° 会被压成一条直线，
  // 曲线形状完全看不出来；y 轴数值按第一条通道标，图例各自显示当前值。
  // opts.shared=true（指令/反馈比对）时所有通道共用一套量程，跟踪误差直接可见。
  const ranges = new Map();
  const extent = (s) => {
    const d = s.data;
    const loI = s.start = xhLowerBound(d, tMin);
    const endI = s.end = xhLowerBound(d, tMax, true);
    let lo = Infinity, hi = -Infinity;
    for (let i = loI; i < endI; i++) {
      const v = d[i].v;
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
    return [lo, hi];
  };
  const finish = (lo, hi) => {
    if (!Number.isFinite(lo)) { lo = -1; hi = 1; }
    if (hi - lo < 1e-9) { const m = Math.abs(hi) || 1; lo = hi - m * 0.5; hi = hi + m * 0.5; }
    const pad = (hi - lo) * 0.14;
    return { lo: lo - pad, hi: hi + pad };
  };
  if (opts.shared) {
    let lo = Infinity, hi = -Infinity;
    for (const s of all) { const [a, b] = extent(s); lo = Math.min(lo, a); hi = Math.max(hi, b); }
    const r = finish(lo, hi);
    for (const s of all) ranges.set(s.key, r);
  } else {
    for (const s of all) { const [a, b] = extent(s); ranges.set(s.key, finish(a, b)); }
  }

  const pr = ranges.get(all[0].key);

  // 各自量程时 y 轴只能代表第一条，标数值会误导；
  // 只画单条或共用量程时才标刻度，其余靠图例里的当前值读数。
  if (all.length === 1 || opts.shared) {
    c.textAlign = 'left';
    const fracs = ph >= 78 ? [0, 0.5, 1] : [0, 1];
    for (const f of fracs) {
      const v = pr.hi - (pr.hi - pr.lo) * f;
      const yPos = y0 + ph * f;
      // 最底刻度略微上抬避开底部时间文字，保持清晰不重叠
      const ly = f === 1 ? Math.min(y0 + ph - 2, yPos + 3) : Math.max(y0 + 8, yPos + 3);
      c.fillStyle = pal.dim;
      c.fillText(axisNum(v), x0 + pw + 6, ly);
    }
    c.fillStyle = pal.dim;
    c.font = '10px "Cascadia Mono",Consolas,monospace';
    if (!opts.compact && ph >= 45) c.fillText(all[0].unit || all[0].key, x0 + pw + 6, y0 - 3, padR - 7);
  } else {
    c.fillStyle = pal.dim;
    c.font = '10px "Cascadia Mono",Consolas,monospace';
    c.fillText('归一', x0 + pw + 6, y0 + 8);
  }

  // 按绝对时间分桶。帧间仅平移原始极值，避免像素列边界随滑窗一起抖动。
  const scaleX = pw / span;
  for (const s of all) {
    if (s.start >= s.end) continue;
    const range = ranges.get(s.key);
    const scaleY = ph / Math.max(1e-9, range.hi - range.lo);
    const yOf = v => y0 + ph - (v - range.lo) * scaleY;
    strokeSeries(c, s, xOf, yOf, scaleX, opts.smooth !== false);
    const last = s.data[s.end - 1];
    c.fillStyle = s.color;
    c.beginPath(); c.arc(xOf(last.t), yOf(last.v), 2.5, 0, Math.PI * 2); c.fill();
  }
  // 十字光标读数与选区测量覆盖层：在曲线之后绘制，不改动上面任何原有绘制输出
  if (xh) {
    xh.geom = { x0, y0, pw, ph, w, h, tMin, tMax, span, live, series: all, ranges };
    xhOverlay(xh, c, pal);
  }
  c.textAlign = 'left';
}

/** 绘制折线时保留每个时间桶内的首末点及极值。平滑只作用于显示，端点和局部极值原样保留。 */
function strokeSeries(c, series, xOf, yOf, scale, smooth) {
  const { data, start, end, color, dashed } = series;
  const gap = gapLimit(data, start, end);
  const dense = end - start > 1.6 * (data[end - 1].t - data[start].t) * scale;
  c.beginPath();
  c.strokeStyle = color;
  c.lineWidth = 1.5;
  c.lineJoin = 'round';
  c.lineCap = 'round';
  if (dashed) c.setLineDash([6, 4]);
  function point(i) {
    const current = data[i];
    let value = current.v;
    if (smooth && !dashed && i > start && i + 1 < end) {
      const a = data[i-1], b = data[i+1];
      if (current.t-a.t <= gap && b.t-current.t <= gap && (value-a.v)*(b.v-value) > 0) {
        value = (a.v + 2*value + b.v) / 4;
      }
    }
    c.lineTo(xOf(current.t), yOf(value));
  }
  for (let i = start; i < end;) {
    const first = i;
    if (first === start || data[first].t - data[first-1].t > gap) {
      c.moveTo(xOf(data[first].t), yOf(data[first].v));
      if (first + 1 === end || data[first+1].t - data[first].t > gap) {
        c.lineTo(xOf(data[first].t) + .01, yOf(data[first].v));
      }
    } else point(first);
    i++;
    if (!dense) continue;
    const bucket = Math.floor(data[first].t * scale);
    let low = first, high = first;
    while (i < end && Math.floor(data[i].t * scale) === bucket && data[i].t-data[i-1].t <= gap) {
      if (data[i].v < data[low].v) low = i;
      if (data[i].v > data[high].v) high = i;
      i++;
    }
    if (low > high) [low, high] = [high, low];
    if (low > first) point(low);
    if (high > low) point(high);
    if (i - 1 > high) point(i - 1);
  }
  c.stroke();
  if (dashed) c.setLineDash([]);
}

/** 刻度数值：按量级切换小数位，避免出现 0.30000000000000004 */
function axisNum(v) {
  const a = Math.abs(v);
  if (a >= 1000) return (v / 1000).toFixed(a >= 10000 ? 0 : 1) + 'k';
  if (a >= 100) return v.toFixed(0);
  if (a >= 10) return v.toFixed(1);
  if (a >= 1) return v.toFixed(2);
  if (a === 0) return '0';
  return v.toFixed(3);
}

/**
 * 画频谱（频率轴，纵轴 dB）。
 * 线性纵轴会把比主峰低 20 dB 的小峰压成贴底的直线，这里改 10·log10(PSD/峰值)，
 * 下限 opts.floorDb（默认 −60 dB），并标频率刻度与 dB 刻度。
 * @param spec 单条 { freqs:[...], psd:[...] }，或多条 { series:[{name,color,freqs,psd}] }
 */
export function drawSpectrum(canvas, spec, opts = {}) {
  const { c, w, h } = fitCanvas(canvas);
  if (!w || !h) return;
  const pal = palette();
  c.clearRect(0, 0, w, h);
  const list = Array.isArray(spec?.series) ? spec.series
    : [{ name: opts.label || '', color: opts.color, freqs: spec?.freqs || [], psd: spec?.psd || [] }];
  const valid = list.filter((s) => (s.freqs || []).length >= 2);
  const padL = 36, padR = 8, padT = 16, padB = 16;
  const pw = Math.max(20, w - padL - padR), ph = Math.max(20, h - padT - padB);
  if (!valid.length) {
    c.fillStyle = pal.dim;
    c.font = '13px "Segoe UI",sans-serif';
    c.fillText(opts.empty || '等待数据…', 10, h / 2);
    return;
  }
  const floorDb = Number.isFinite(opts.floorDb) ? opts.floorDb : -60;
  let fMax = 0, pMax = 0;
  for (const s of valid) {
    fMax = Math.max(fMax, s.freqs[s.freqs.length - 1]);
    for (const p of s.psd) if (p > pMax) pMax = p;
  }
  if (!(fMax > 0)) fMax = 1;
  if (!(pMax > 0)) pMax = 1;
  const xOf = (f) => padL + f / fMax * pw;
  const yOf = (p) => {
    const db = p > 0 ? Math.max(floorDb, 10 * Math.log10(p / pMax)) : floorDb;
    return padT + (db / floorDb) * ph;
  };
  // 网格：dB 每 10 dB 一条横线，频率按 1-2-5 步进竖线
  c.strokeStyle = pal.grid; c.lineWidth = 1;
  c.fillStyle = pal.dim;
  c.font = '10px "Cascadia Mono",Consolas,monospace';
  c.textAlign = 'right';
  for (let db = 0; db >= floorDb; db -= 10) {
    const y = Math.round(padT + (db / floorDb) * ph) + 0.5;
    c.beginPath(); c.moveTo(padL, y); c.lineTo(padL + pw, y); c.stroke();
    if (ph >= 60 || db % 20 === 0) c.fillText(`${db}`, padL - 4, y + 3);
  }
  c.fillText('dB', padL - 4, padT - 5);
  let fStep = 1;
  for (const m of [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500]) { fStep = m; if (fMax / m <= Math.max(2, pw / 70)) break; }
  c.textAlign = 'center';
  for (let f = 0; f <= fMax + 1e-9; f += fStep) {
    const x = Math.round(xOf(f)) + 0.5;
    c.beginPath(); c.moveTo(x, padT); c.lineTo(x, padT + ph); c.stroke();
    const label = fStep < 1 ? f.toFixed(1) : String(Math.round(f));
    c.fillText(label, Math.min(Math.max(x, padL + 8), padL + pw - 10), h - 4);
  }
  c.textAlign = 'right';
  c.fillText('Hz', padL + pw, padT - 5);
  c.textAlign = 'left';
  const defaults = [cssVar('--cyan', '#22d3ee'), cssVar('--ok', '#22c55e'), cssVar('--warn', '#f59e0b'), cssVar('--bad', '#ef4444')];
  valid.forEach((s, k) => {
    const color = s.color || defaults[k % defaults.length];
    if (valid.length === 1) {
      // 单条：面积填充补体量
      c.beginPath();
      c.moveTo(xOf(s.freqs[0]), padT + ph);
      s.freqs.forEach((f, i) => c.lineTo(xOf(f), yOf(s.psd[i])));
      c.lineTo(xOf(s.freqs[s.freqs.length - 1]), padT + ph);
      c.closePath();
      const grad = c.createLinearGradient(0, padT, 0, padT + ph);
      grad.addColorStop(0, color + '55');
      grad.addColorStop(1, color + '08');
      c.fillStyle = grad; c.fill();
    }
    c.beginPath();
    c.strokeStyle = color; c.lineWidth = 1.6;
    s.freqs.forEach((f, i) => { const x = xOf(f), y = yOf(s.psd[i]); i ? c.lineTo(x, y) : c.moveTo(x, y); });
    c.stroke();
  });
  // 峰值标注
  (opts.peaks || []).slice(0, 3).forEach((pk) => {
    const x = xOf(pk.freq_hz);
    if (x > padL + pw) return;
    c.strokeStyle = pal.axis; c.lineWidth = 1;
    c.setLineDash([3, 3]);
    c.beginPath(); c.moveTo(x, padT); c.lineTo(x, padT + ph); c.stroke();
    c.setLineDash([]);
    c.fillStyle = pal.fg;
    c.font = '11px "Cascadia Mono",Consolas,monospace';
    c.fillText(`${pk.freq_hz.toFixed(1)}Hz`, Math.min(x + 4, padL + pw - 46), padT + 12);
  });
  // 多条时画图例（左上角）
  if (valid.length > 1) {
    c.font = '10.5px "Cascadia Mono",Consolas,monospace';
    let lx = padL + 6;
    valid.forEach((s, k) => {
      const color = s.color || defaults[k % defaults.length];
      const label = s.name || `#${k + 1}`;
      c.fillStyle = color;
      c.fillRect(lx, padT + 4, 10, 3);
      c.fillText(label, lx + 13, padT + 9);
      lx += 13 + c.measureText(label).width + 12;
    });
  }
}

/**
 * 画横向条形（帧分布等）。
 * @param items [{label, value, color}]
 */
export function drawBars(canvas, items, opts = {}) {
  const { c, w, h } = fitCanvas(canvas);
  if (!w || !h) return;
  const pal = palette();
  c.clearRect(0, 0, w, h);
  if (!items.length) {
    c.fillStyle = pal.dim;
    c.font = '13px "Segoe UI",sans-serif';
    c.fillText(opts.empty || '等待数据…', 10, h / 2);
    return;
  }
  const max = Math.max(...items.map((x) => x.value), 1);
  const rowH = Math.min(22, h / items.length);
  c.font = '12px "Segoe UI",sans-serif';
  items.forEach((it, i) => {
    const y = i * rowH + rowH / 2;
    c.fillStyle = pal.fg;
    c.fillText(it.label, 0, y + 4);
    const x0 = opts.labelW || 120;
    const full = Math.max(0, w - x0 - 54);
    const bw = full * (it.value / max);
    // 底槽（满量程浅色）+ 实际值实色条
    c.fillStyle = (it.color || cssVar('--blue', '#3b82f6')) + '22';
    c.fillRect(x0, y - 4, full, 8);
    c.fillStyle = it.color || cssVar('--cyan', '#22d3ee');
    c.fillRect(x0, y - 4, bw, 8);
    c.fillStyle = pal.dim;
    c.font = '11px "Cascadia Mono",Consolas,monospace';
    c.fillText(String(it.value), x0 + bw + 6, y + 4);
    c.font = '11px "Segoe UI",sans-serif';
  });
}

// ==================== 十字光标读数 + 选区测量 ====================
// 挂在 drawLines 上的交互覆盖层：
//   鼠标悬停 → 竖直十字线 + 水平线跟随最近数据点 + 读数框（时间/各通道当前值）；
//   Shift+拖拽 → 选区测量（Δt、每通道 Δv/min/max），松开冻结，单击空白或 Esc 清除；
//   触摸长按 300ms → 十字线模式随指移动，抬起保留读数 2s；单指平移保持面板原行为。
// 事件监听全部注册在 document 捕获阶段，先于面板自身的 pointer 监听执行：
// Shift 选区拦截事件让面板的平移逻辑收不到；普通拖拽/滚轮/双击一律不拦截，
// 面板原有缩放/平移/rAF 行为完全不变。读数框与信息框 DOM 骨架只建一次，
// 数值用 textContent 缓存写入（内容没变零 DOM 写入），不每帧 innerHTML 重建。

const xhStates = new WeakMap();   // canvas -> 交互状态（随画布回收，不泄漏）
let xhInstalled = false;          // 全局捕获监听只装一次
let xhActive = null;              // 最近交互的图，Esc 清除它的选区与十字线

/** 事件屏幕坐标 → 画布 CSS 坐标（全局 CSS zoom 时 rect 与 clientWidth 比值即缩放比） */
function xhPos(canvas, ev) {
  const r = canvas.getBoundingClientRect();
  const k = canvas.clientWidth > 0 ? r.width / canvas.clientWidth : 1;
  return { x: (ev.clientX - r.left) / k, y: (ev.clientY - r.top) / k };
}

/** 缓存写文本：内容没变就不碰 DOM */
function xhText(node, s) {
  if (node.__xhLast !== s) { node.__xhLast = s; node.textContent = s; }
}

/** 带符号数值（Δv 用），量级小数位沿用 axisNum */
function xhSigned(v) { return (v >= 0 ? '+' : '') + axisNum(v); }

/** 绝对时刻 HH:MM:SS.mmm（平移离开实时后读数与 x 轴右端口径一致） */
function xhClock(t) {
  const d = new Date(t * 1000);
  const p2 = (n) => String(n).padStart(2, '0');
  return `${p2(d.getHours())}:${p2(d.getMinutes())}:${p2(d.getSeconds())}.${String(d.getMilliseconds()).padStart(3, '0')}`;
}

/** 二分：升序时序里离 t 最近的点 */
function xhNearest(data, t) {
  if (!data || !data.length) return null;   // 空通道（尚无数据）不参与吸附
  let lo = 0, hi = data.length - 1;
  if (t <= data[0].t) return data[0];
  if (t >= data[hi].t) return data[hi];
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (data[mid].t < t) lo = mid; else hi = mid;
  }
  return t - data[lo].t <= data[hi].t - t ? data[lo] : data[hi];
}

/** 二分：第一个时间 >= t 的下标（选区端点定位用） */
function xhLowerBound(data, t, inclusive = false) {
  let lo = 0, hi = data.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (data[mid].t < t || (inclusive && data[mid].t === t)) lo = mid + 1; else hi = mid;
  }
  return lo;
}

/** 每画布惰性安装交互状态；画布级只挂 pointerleave/contextmenu，不与面板监听冲突。
 * 导出供示波器引擎（scope.js）复用同一套十字光标/选区测量能力。 */
export function installCrosshair(canvas) {
  let st = xhStates.get(canvas);
  if (st) return st;
  st = {
    canvas, geom: null,
    hover: null,        // 十字线锚点 {x,y}（画布 CSS 像素）
    dragging: null,     // 进行中的 Shift 选区 {id,x1,x2}
    sel: null,          // 冻结选区 {t1,t2,dt,rows}：时间坐标 + 松开时刻的测量快照
    touch: null,        // 触摸长按检测 {id,x0,y0,timer,cross}
    holdUntil: 0,       // 触摸抬起后读数保留截止时间
    downInfo: null,     // 普通按下记录，用于「单击清除选区」判定
    tip: null, tipTime: null, tipRows: null, tipSig: '',
    selBox: null, selTitle: null, selRows: null, selSig: '',
  };
  xhStates.set(canvas, st);
  // 鼠标离开画布收起十字线（边界事件不冒泡，直接挂画布上）
  canvas.addEventListener('pointerleave', (ev) => {
    if (ev.pointerType !== 'touch' && !st.dragging) { st.hover = null; xhHideTip(st); }
  });
  // 触摸长按 / 选区拖拽时压制系统右键菜单
  canvas.addEventListener('contextmenu', (ev) => {
    if ((st.touch && st.touch.cross) || st.dragging) ev.preventDefault();
  });
  xhInstallGlobal();
  return st;
}

function xhInstallGlobal() {
  if (xhInstalled) return;
  xhInstalled = true;
  document.addEventListener('pointerdown', xhDown, true);
  document.addEventListener('pointermove', xhMove, true);
  document.addEventListener('pointerup', xhUp, true);
  document.addEventListener('pointercancel', xhUp, true);
  document.addEventListener('keydown', xhKey, true);
}

function xhDown(ev) {
  const st = xhStates.get(ev.target);
  if (!st) return;
  xhActive = st;
  const p = xhPos(st.canvas, ev);
  if (ev.pointerType === 'touch') {
    // 单指平移保持面板原行为：只做长按检测，不拦截。
    // 第二指到来（捏合缩放）取消长按并退出十字线模式。
    if (st.touch) {
      clearTimeout(st.touch.timer);
      st.touch = null; st.hover = null; xhHideTip(st);
    }
    st.touch = {
      id: ev.pointerId, x0: p.x, y0: p.y, cross: false,
      timer: setTimeout(() => xhTouchEnter(st, ev.pointerId), 300),
    };
    return;
  }
  if (ev.shiftKey) {
    // Shift+拖拽 = 选区测量：捕获阶段拦截，面板的平移监听收不到这次按下
    ev.stopPropagation();
    ev.preventDefault();
    st.canvas.setPointerCapture(ev.pointerId);
    st.dragging = { id: ev.pointerId, x1: p.x, x2: p.x };
    st.hover = null; xhHideTip(st);
    st.sel = null; xhHideSel(st);   // 新选区替代旧选区
  } else {
    // 普通按下不拦截（面板平移照常），只记录起点供抬起时判定单击
    st.downInfo = { id: ev.pointerId, x: p.x, y: p.y, t: performance.now() };
  }
}

/** 长按 300ms 到期：进入十字线模式，并通知面板结束本次平移 */
function xhTouchEnter(st, id) {
  const tc = st.touch;
  if (!tc || tc.id !== id) return;
  tc.cross = true;
  // 合成 pointercancel 让面板的 dropPoint 清掉 panBase（真实指针捕获不受影响）；
  // 合成事件 isTrusted=false，我们自己的处理器会跳过它。
  st.canvas.dispatchEvent(new PointerEvent('pointercancel', {
    pointerId: id, bubbles: true, cancelable: true, pointerType: 'touch',
  }));
  st.hover = { x: tc.x0, y: tc.y0 };
  st.holdUntil = 0;
}

function xhMove(ev) {
  const st = xhStates.get(ev.target);
  if (!st) return;
  const p = xhPos(st.canvas, ev);
  if (st.dragging && ev.pointerId === st.dragging.id) {
    ev.stopPropagation();   // 选区拖拽期间面板同样收不到 move
    const g = st.geom;
    st.dragging.x2 = g ? Math.max(g.x0, Math.min(g.x0 + g.pw, p.x)) : p.x;
    return;
  }
  if (ev.pointerType === 'touch') {
    const tc = st.touch;
    if (!tc || tc.id !== ev.pointerId) return;
    if (!tc.cross) {
      // 300ms 内位移超过 8px 视为普通平移，取消长按（不拦截，面板照常平移）
      if (tc.timer && Math.hypot(p.x - tc.x0, p.y - tc.y0) > 8) {
        clearTimeout(tc.timer); tc.timer = 0;
      }
    } else {
      st.hover = p;         // 十字线模式：读数随手指移动
      st.holdUntil = 0;
    }
    return;
  }
  // 鼠标/笔：悬停显示十字线；按住拖拽（面板平移）期间收起，避免干扰
  if (ev.buttons === 0) {
    st.hover = p;
  } else {
    st.hover = null; xhHideTip(st);
  }
}

function xhUp(ev) {
  if (!ev.isTrusted) return;   // 跳过合成事件（长按通知用的 pointercancel）
  const st = xhStates.get(ev.target);
  if (!st) return;
  const p = xhPos(st.canvas, ev);
  if (st.dragging && ev.pointerId === st.dragging.id) {
    ev.stopPropagation();
    const drag = st.dragging;
    st.dragging = null;
    if (ev.type === 'pointercancel') { xhHideSel(st); return; }
    const xa = Math.min(drag.x1, drag.x2), xb = Math.max(drag.x1, drag.x2);
    if (xb - xa >= 3) xhFreeze(st, xa, xb);   // 有效选区：冻结测量快照
    st.hover = p;                            // 松开后恢复悬停读数
    return;
  }
  if (ev.pointerType === 'touch' && st.touch && st.touch.id === ev.pointerId) {
    clearTimeout(st.touch.timer);
    const wasCross = st.touch.cross;
    st.touch = null;
    if (wasCross) st.holdUntil = performance.now() + 2000;   // 抬起保留读数 2s
    return;   // 不拦截：面板 dropPoint 正常清理
  }
  // 普通单击（位移 <4px 且 <500ms）清除冻结选区；拖拽平移不清除
  const d = st.downInfo;
  if (d && ev.pointerId === d.id) {
    if (st.sel && Math.hypot(p.x - d.x, p.y - d.y) < 4 && performance.now() - d.t < 500) {
      st.sel = null; xhHideSel(st);
    }
    st.downInfo = null;
  }
}

function xhKey(ev) {
  if (ev.key !== 'Escape' || !xhActive) return;
  const st = xhActive;
  if (st.touch) { clearTimeout(st.touch.timer); st.touch = null; }
  st.dragging = null; st.sel = null; st.hover = null; st.holdUntil = 0;
  xhHideTip(st); xhHideSel(st);
}

/** 松开选区：像素 → 时间坐标，并按当前缓冲数据快照每通道 Δv/min/max */
function xhFreeze(st, xa, xb) {
  const g = st.geom;
  if (!g) return;
  const t1 = g.tMin + (xa - g.x0) / g.pw * g.span;
  const t2 = g.tMin + (xb - g.x0) / g.pw * g.span;
  const rows = g.series.map((s) => {
    const d = s.data;
    const i1 = xhLowerBound(d, t1);
    let i2 = xhLowerBound(d, t2);
    if (i2 < d.length && d[i2].t === t2) i2++;
    i2--;   // 最后一个 <= t2 的点
    const base = { key: s.key, label: s.label || s.key, unit: s.unit || '', color: s.color };
    if (i1 > i2 || i1 >= d.length) return { ...base, n: 0, dv: null, mn: null, mx: null };
    let mn = Infinity, mx = -Infinity;
    for (let k = i1; k <= i2; k++) {
      const v = d[k].v;
      if (v < mn) mn = v;
      if (v > mx) mx = v;
    }
    return { ...base, n: i2 - i1 + 1, dv: d[i2].v - d[i1].v, mn, mx };
  });
  st.sel = { t1, t2, dt: t2 - t1, rows };
  xhUpdateSel(st);
}

/** 浮层宿主必须定位：父容器 static 时只补内联 relative，不影响原布局 */
function xhHost(canvas) {
  const host = canvas.parentElement;
  if (host && getComputedStyle(host).position === 'static') host.style.position = 'relative';
  return host;
}

function xhBoxStyle(box) {
  box.style.cssText = 'position:absolute;left:0;top:0;z-index:40;pointer-events:none;display:none;' +
    'padding:5px 8px;border-radius:7px;white-space:nowrap;' +
    'font:10.5px/1.6 "Cascadia Mono",Consolas,monospace;' +
    'box-shadow:0 3px 14px rgba(0,0,0,.35);';
}

/** 主题色只在切换时写一次 */
function xhThemeBox(box) {
  const theme = currentTheme();
  if (box.__xhTheme === theme) return;
  box.__xhTheme = theme;
  const light = theme === 'light';
  box.style.background = light ? 'rgba(255,255,255,.96)' : 'rgba(9,14,26,.94)';
  box.style.border = '1px solid ' + (light ? 'rgba(22,50,90,.20)' : 'rgba(255,255,255,.16)');
  box.style.color = cssVar('--text', light ? '#16233a' : '#e9eefb');
}

function xhEnsureTip(st) {
  if (st.tip) return;
  const host = xhHost(st.canvas);
  if (!host) return;
  const tip = document.createElement('div');
  xhBoxStyle(tip);
  tip.dataset.xh = 'tip';   // 验收/调试锚点
  st.tipTime = document.createElement('div');
  st.tipTime.style.cssText = 'opacity:.75;margin-bottom:2px;';
  tip.appendChild(st.tipTime);
  host.appendChild(tip);
  st.tip = tip;
  st.tipRows = new Map();
}

function xhEnsureSel(st) {
  if (st.selBox) return;
  const host = xhHost(st.canvas);
  if (!host) return;
  const box = document.createElement('div');
  xhBoxStyle(box);
  box.dataset.xh = 'sel';   // 验收/调试锚点
  st.selTitle = document.createElement('div');
  st.selTitle.style.cssText = 'font-weight:600;margin-bottom:2px;';
  box.appendChild(st.selTitle);
  host.appendChild(box);
  st.selBox = box;
  st.selRows = new Map();
}

function xhHideTip(st) { if (st.tip) st.tip.style.display = 'none'; }
function xhHideSel(st) { if (st.selBox) st.selBox.style.display = 'none'; }

/** 读数框：序列集合变化才重建行，每帧只缓存写数值 */
function xhUpdateTip(st, g, snapT, picks) {
  xhEnsureTip(st);
  if (!st.tip) return;
  xhThemeBox(st.tip);
  const sig = g.series.map((s) => s.key).join('|');
  if (st.tipSig !== sig) {
    st.tipSig = sig;
    for (const [, row] of st.tipRows) row.el.remove();
    st.tipRows.clear();
    for (const s of g.series) {
      const el = document.createElement('div');
      el.style.cssText = 'display:flex;align-items:center;gap:5px;';
      const dot = document.createElement('i');
      dot.style.cssText = 'width:7px;height:7px;border-radius:2px;flex:none;';
      const name = document.createElement('span');
      name.style.cssText = 'opacity:.8;';
      const val = document.createElement('b');
      val.style.cssText = 'margin-left:auto;font-weight:600;padding-left:8px;';
      const unit = document.createElement('em');
      unit.style.cssText = 'font-style:normal;opacity:.6;font-size:9px;';
      el.append(dot, name, val, unit);
      st.tip.appendChild(el);
      st.tipRows.set(s.key, { el, dot, name, val, unit });
    }
  }
  // 时间口径与 x 轴一致：实时跟随显示相对窗口起点秒，平移冻结后显示绝对时刻
  xhText(st.tipTime, g.live ? `窗口起点 +${(snapT - g.tMin).toFixed(2)} s` : `时刻 ${xhClock(snapT)}`);
  for (const s of g.series) {
    const row = st.tipRows.get(s.key);
    if (!row) continue;
    const p = picks.get(s.key);
    if (row.dot.__xhBg !== s.color) { row.dot.__xhBg = s.color; row.dot.style.background = s.color; }
    xhText(row.name, s.label || s.key);
    xhText(row.val, p ? axisNum(p.v) : '—');
    xhText(row.unit, s.unit || '');
  }
  st.tip.style.display = 'block';
}

/** 选区信息框：内容只在冻结时更新一次 */
function xhUpdateSel(st) {
  xhEnsureSel(st);
  if (!st.selBox || !st.sel) return;
  xhThemeBox(st.selBox);
  const sel = st.sel;
  xhText(st.selTitle, `选区测量  Δt ${sel.dt.toFixed(3)} s`);
  const sig = sel.rows.map((r) => r.key).join('|');
  if (st.selSig !== sig) {
    st.selSig = sig;
    for (const [, row] of st.selRows) row.el.remove();
    st.selRows.clear();
    for (const r of sel.rows) {
      const el = document.createElement('div');
      el.style.cssText = 'display:flex;align-items:center;gap:5px;';
      const dot = document.createElement('i');
      dot.style.cssText = 'width:7px;height:7px;border-radius:2px;flex:none;';
      const name = document.createElement('span');
      name.style.cssText = 'opacity:.8;';
      const dv = document.createElement('b');
      dv.style.cssText = 'font-weight:600;padding-left:6px;';
      const mn = document.createElement('span');
      mn.style.cssText = 'opacity:.7;padding-left:6px;';
      const mx = document.createElement('span');
      mx.style.cssText = 'opacity:.7;padding-left:6px;';
      const unit = document.createElement('em');
      unit.style.cssText = 'font-style:normal;opacity:.6;font-size:9px;';
      el.append(dot, name, dv, mn, mx, unit);
      st.selBox.appendChild(el);
      st.selRows.set(r.key, { el, dot, name, dv, mn, mx, unit });
    }
  }
  for (const r of sel.rows) {
    const row = st.selRows.get(r.key);
    if (!row) continue;
    if (row.dot.__xhBg !== r.color) { row.dot.__xhBg = r.color; row.dot.style.background = r.color; }
    xhText(row.name, r.label);
    xhText(row.dv, r.n ? 'Δ ' + xhSigned(r.dv) : 'Δ —');
    xhText(row.mn, r.n ? 'min ' + axisNum(r.mn) : 'min —');
    xhText(row.mx, r.n ? 'max ' + axisNum(r.mx) : 'max —');
    xhText(row.unit, r.unit);
  }
  st.selBox.style.display = 'block';
}

/** 画布与宿主容器的偏移（CSS 像素，含全局 zoom 换算），浮层定位用 */
function xhOrigin(st) {
  const cv = st.canvas, host = cv.parentElement;
  const hr = host.getBoundingClientRect(), cr = cv.getBoundingClientRect();
  const k = cv.clientWidth > 0 ? cr.width / cv.clientWidth : 1;
  return { ox: (cr.left - hr.left) / k, oy: (cr.top - hr.top) / k };
}

/** 选区信息框固定画布左上角 */
function xhPlaceSel(st) {
  if (!st.selBox || st.selBox.style.display === 'none') return;
  const { ox, oy } = xhOrigin(st);
  st.selBox.style.left = (ox + 4) + 'px';
  st.selBox.style.top = (oy + 4) + 'px';
}

/** 读数框跟随光标：靠边翻转，且与左上角选区信息框避重叠 */
function xhPlaceTip(st, g) {
  const tip = st.tip;
  const { ox, oy } = xhOrigin(st);
  const bw = tip.offsetWidth, bh = tip.offsetHeight;
  const px = st.hover.x, py = st.hover.y;
  let x = px + 14, y = py + 14;
  if (x + bw > g.w - 2) x = px - 14 - bw;
  if (y + bh > g.h - 2) y = g.h - 2 - bh;
  x = Math.max(2, x); y = Math.max(2, y);
  if (st.selBox && st.selBox.style.display !== 'none') {
    const sw = st.selBox.offsetWidth, sh = st.selBox.offsetHeight;
    // 信息框占据 (4,4,sw,sh)，留 4px 间隙做矩形相交判定
    const hit = (xx, yy) => xx < sw + 8 && xx + bw > 4 && yy < sh + 8 && yy + bh > 4;
    if (hit(x, y)) {
      y = sh + 12;   // 先试信息框正下方
      if (y + bh > g.h - 2 || hit(x, y)) {
        x = sw + 12; // 放不下再挪到信息框右侧
        y = Math.max(2, Math.min(py + 14, g.h - bh - 2));
      }
    }
  }
  tip.style.left = (ox + x) + 'px';
  tip.style.top = (oy + y) + 'px';
}

/** 每帧覆盖层：选区矩形 + 十字线 + 数据点标记 + DOM 读数（随 drawLines 的 rAF，无独立循环）。
 * 导出供示波器引擎复用：调用方按 drawLines 的 geom 约定构造几何即可。 */
export function xhOverlay(st, c, pal) {
  const g = st.geom;
  if (!g) { xhHideTip(st); xhHideSel(st); return; }
  // 触摸抬起后的读数保留到期
  if (st.holdUntil && performance.now() > st.holdUntil) { st.holdUntil = 0; st.hover = null; }
  const xOf = (t) => g.x0 + (t - g.tMin) / g.span * g.pw;
  const yOf = (v, r) => g.y0 + g.ph - (v - r.lo) / Math.max(1e-9, r.hi - r.lo) * g.ph;
  const light = currentTheme() === 'light';

  // ---- 选区矩形：拖拽中用像素，冻结后按时间坐标随窗口滚动 ----
  let xa = null, xb = null, dt = 0;
  if (st.dragging) {
    xa = Math.min(st.dragging.x1, st.dragging.x2);
    xb = Math.max(st.dragging.x1, st.dragging.x2);
    dt = (xb - xa) / g.pw * g.span;
  } else if (st.sel) {
    const a = xOf(st.sel.t1), b = xOf(st.sel.t2);
    if (b >= g.x0 && a <= g.x0 + g.pw) {   // 与窗口有交集才画，裁剪到绘图区
      xa = Math.max(g.x0, a); xb = Math.min(g.x0 + g.pw, b);
      dt = st.sel.dt;
    }
  }
  if (xa !== null && xb - xa >= 1) {
    c.fillStyle = light ? 'rgba(14,116,144,.10)' : 'rgba(34,211,238,.10)';
    c.fillRect(xa, g.y0, xb - xa, g.ph);
    c.strokeStyle = pal.axis;
    c.lineWidth = 1;
    c.setLineDash([4, 3]);
    c.beginPath();
    c.moveTo(xa + 0.5, g.y0); c.lineTo(xa + 0.5, g.y0 + g.ph);
    c.moveTo(xb - 0.5, g.y0); c.lineTo(xb - 0.5, g.y0 + g.ph);
    c.stroke();
    c.setLineDash([]);
    // Δt 标签标在选区顶部中央，窄选区时夹在绘图区内避免裁切
    c.fillStyle = pal.fg;
    c.font = '10px "Cascadia Mono",Consolas,monospace';
    c.textAlign = 'center';
    c.fillText(`Δt ${dt.toFixed(3)}s`,
      Math.max(g.x0 + 26, Math.min(g.x0 + g.pw - 26, (xa + xb) / 2)), g.y0 + 10);
    c.textAlign = 'left';
  }

  // ---- 十字线：竖线吸附最近数据点时刻，水平线跟随首通道（与 y 轴口径一致） ----
  if (st.hover) {
    const hx = Math.max(g.x0, Math.min(g.x0 + g.pw, st.hover.x));
    const tH = g.tMin + (hx - g.x0) / g.pw * g.span;
    // 首条有数据的通道定十字线；全部为空时收起读数框
    const s0 = g.series.find((s) => s.data && s.data.length);
    const p0 = s0 ? xhNearest(s0.data, tH) : null;
    if (!p0) { xhHideTip(st); if (st.sel) xhPlaceSel(st); return; }
    const sx = xOf(p0.t);
    const sy = yOf(p0.v, g.ranges.get(s0.key));
    c.strokeStyle = pal.fg;
    c.lineWidth = 1;
    c.setLineDash([3, 3]);
    c.beginPath();
    c.moveTo(sx + 0.5, g.y0); c.lineTo(sx + 0.5, g.y0 + g.ph);
    c.moveTo(g.x0, sy + 0.5); c.lineTo(g.x0 + g.pw, sy + 0.5);
    c.stroke();
    c.setLineDash([]);
    // 每通道最近点标记 + 读数
    const picks = new Map();
    for (const s of g.series) {
      const p = xhNearest(s.data, tH);
      picks.set(s.key, p);
      if (!p) continue;
      const px = xOf(p.t), py = yOf(p.v, g.ranges.get(s.key));
      c.fillStyle = s.color;
      c.beginPath(); c.arc(px, py, 3, 0, Math.PI * 2); c.fill();
      c.strokeStyle = light ? 'rgba(255,255,255,.9)' : 'rgba(6,9,17,.9)';
      c.lineWidth = 1;
      c.stroke();
    }
    xhUpdateTip(st, g, p0.t, picks);
    xhPlaceTip(st, g);
  } else {
    xhHideTip(st);
  }
  // 选区信息框位置随画布尺寸/滚动更新（内容只在冻结时写）
  if (st.sel) xhPlaceSel(st);
}
