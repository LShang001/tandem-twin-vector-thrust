// 画布绘制公共件：按 devicePixelRatio 适配尺寸、折线/面积图、柱状图。

import { currentTheme } from './core.js';

export function fitCanvas(canvas) {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth || 600;
  const h = canvas.clientHeight || 120;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const c = canvas.getContext('2d');
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { c, w, h };
}

function cssVar(name, fallback) {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  return v || fallback;
}

export function palette() {
  const light = currentTheme() === 'light';
  return light ? {
    grid: 'rgba(20,40,70,.10)', axis: 'rgba(14,116,144,.45)',
    fg: 'rgba(22,35,58,.55)', dim: 'rgba(22,35,58,.35)',
    fillAlpha: '30',
  } : {
    grid: 'rgba(255,255,255,.05)', axis: 'rgba(34,211,238,.30)',
    fg: 'rgba(233,238,251,.55)', dim: 'rgba(233,238,251,.30)',
    fillAlpha: '42',
  };
}

/**
 * 画多通道时序曲线（专业版）：坐标轴刻度、网格、单调三次平滑、按像素列抽稀保尖峰。
 * @param canvas 目标画布
 * @param series [{key, color, data:[{t,v}]}]  data 按时间升序
 * @param opts   { window, tMin, tMax, unit, empty, area }
 */
export function drawLines(canvas, series, opts = {}) {
  const { c, w, h } = fitCanvas(canvas);
  const pal = palette();
  c.clearRect(0, 0, w, h);

  // 右侧留出来放 y 轴数值；底部留给时间刻度
  const padR = 46, padL = 8, padT = 12, padB = 18;
  const pw = Math.max(12, w - padL - padR);
  const ph = Math.max(12, h - padT - padB);
  const x0 = padL, y0 = padT;

  // 背景网格：水平 4 段 + 垂直 3 段，虚线低对比，不抢曲线
  c.save();
  c.strokeStyle = pal.grid;
  c.lineWidth = 1;
  c.setLineDash([2, 4]);
  for (let i = 0; i <= 4; i++) {
    const y = Math.round(y0 + ph * i / 4) + 0.5;
    c.beginPath(); c.moveTo(x0, y); c.lineTo(x0 + pw, y); c.stroke();
  }
  for (let i = 0; i <= 3; i++) {
    const x = Math.round(x0 + pw * i / 3) + 0.5;
    c.beginPath(); c.moveTo(x, y0); c.lineTo(x, y0 + ph); c.stroke();
  }
  c.restore();

  const all = series.filter((s) => s.data && s.data.length >= 2);
  if (!all.length) {
    c.fillStyle = pal.dim;
    c.font = '12px "Segoe UI",sans-serif';
    c.fillText(opts.empty || '等待数据…', x0 + 6, y0 + ph / 2);
    return;
  }

  const win = opts.window || 60;
  const tMax = opts.tMax ?? Date.now() / 1000;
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
  c.font = '10px "Cascadia Mono",Consolas,monospace';
  c.textAlign = 'left';
  c.fillText('-' + tickOf(shown), x0, h - 4);
  c.textAlign = 'center';
  c.fillText('-' + tickOf(shown / 2), x0 + pw / 2, h - 4);
  c.textAlign = 'right';
  // 平移离开实时后右端不再是"现在"，标视口右端的绝对时刻
  const live = !Number.isFinite(opts.tMax) || opts.tMax > Date.now() / 1000 - 1;
  c.fillText(live ? '现在' : new Date(tMax * 1000).toLocaleTimeString(), x0 + pw, h - 4);

  // 量程：每通道各自铺满高度。
  // 共用一套量程时，航向 106° 这种大范围和横滚 0.06° 会被压成一条直线，
  // 曲线形状完全看不出来；y 轴数值按第一条通道标，图例各自显示当前值。
  const ranges = new Map();
  for (const s of all) {
    let lo = Infinity, hi = -Infinity;
    for (const p of s.data) {
      if (p.t < tMin || p.t > tMax) continue;
      if (p.v < lo) lo = p.v;
      if (p.v > hi) hi = p.v;
    }
    if (!Number.isFinite(lo)) { lo = -1; hi = 1; }
    if (hi - lo < 1e-9) { const m = Math.abs(hi) || 1; lo = hi - m * 0.5; hi = hi + m * 0.5; }
    const pad = (hi - lo) * 0.14;
    ranges.set(s.key, { lo: lo - pad, hi: hi + pad });
  }

  const pr = ranges.get(all[0].key);
  const yOfIn = (v, r) => y0 + ph - (v - r.lo) / Math.max(1e-9, r.hi - r.lo) * ph;

  // 多通道时每条线各自量程，y 轴只能代表第一条，标数值会误导；
  // 只画单条时才标刻度，多条靠图例里的当前值读数。
  if (all.length === 1) {
    c.textAlign = 'left';
    for (let i = 0; i <= 4; i += 2) {
      const v = pr.hi - (pr.hi - pr.lo) * i / 4;
      c.fillStyle = pal.dim;
      c.fillText(axisNum(v), x0 + pw + 6, y0 + ph * i / 4 + 3);
    }
    c.fillStyle = pal.dim;
    c.font = '9.5px "Cascadia Mono",Consolas,monospace';
    c.fillText(all[0].unit || all[0].key, x0 + pw + 6, y0 + 8);
  } else {
    c.fillStyle = pal.dim;
    c.font = '9.5px "Cascadia Mono",Consolas,monospace';
    c.fillText('归一', x0 + pw + 6, y0 + 8);
  }

  // 逐通道绘制
  const solo = all.length === 1;
  for (const s of all) {
    const r = ranges.get(s.key);
    const pts = [];
    for (const p of s.data) {
      if (p.t < tMin || p.t > tMax) continue;
      pts.push([xOf(p.t), yOfIn(p.v, r)]);
    }
    if (pts.length < 2) continue;
    const { line: raw, band } = decimate(pts, pw);
    // 平滑放在按列聚合之后：原始数据 550Hz 时，按点数滚动只覆盖几毫秒，等于没做；
    // 按像素列平滑一列约 70ms，两三列才有肉眼可见的顺滑
    const dec = opts.smooth === false ? raw : smoothCols(raw);

    // 抖动包络带：每列的最小/最大值围成的浅色区域。
    // 只画中线会让高频噪声变成锯齿竖线，只画包络又看不到趋势，两者一起画才既有形状又不丢信息。
    if (band) {
      c.beginPath();
      c.moveTo(band.lo[0][0], band.lo[0][1]);
      for (let i = 1; i < band.lo.length; i++) c.lineTo(band.lo[i][0], band.lo[i][1]);
      for (let i = band.hi.length - 1; i >= 0; i--) c.lineTo(band.hi[i][0], band.hi[i][1]);
      c.closePath();
      c.fillStyle = s.color + '22';
      c.fill();
    } else if (solo) {
      // 单通道且点稀疏时用渐变面积补足体量
      c.beginPath();
      c.moveTo(dec[0][0], y0 + ph);
      monoPath(c, dec);
      c.lineTo(dec[dec.length - 1][0], y0 + ph);
      c.closePath();
      const grad = c.createLinearGradient(0, y0, 0, y0 + ph);
      grad.addColorStop(0, s.color + pal.fillAlpha);
      grad.addColorStop(1, s.color + '00');
      c.fillStyle = grad;
      c.fill();
    }

    // 曲线：外发光 + 主线，两层描边做出精细的亮度层次
    c.lineJoin = 'round';
    c.lineCap = 'round';
    c.strokeStyle = s.color + '33';
    c.lineWidth = 3.4;
    c.beginPath();
    monoPath(c, dec);
    c.stroke();
    c.strokeStyle = s.color;
    c.lineWidth = 1.5;
    c.beginPath();
    monoPath(c, dec);
    c.stroke();

    // 端点：光晕 + 实心点，一眼看到最新值落在哪
    const end = dec[dec.length - 1];
    c.fillStyle = s.color + '33';
    c.beginPath(); c.arc(end[0], end[1], 5.5, 0, Math.PI * 2); c.fill();
    c.fillStyle = s.color;
    c.beginPath(); c.arc(end[0], end[1], 2.4, 0, Math.PI * 2); c.fill();
  }
  c.textAlign = 'left';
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
 * 按像素列做 5 点加权平滑（核 [1,2,3,2,1]/9），边界按可用权重归一。
 * 固件上报的姿态量只有 0.01° 精度，重复采样后同一档值连成台阶，跳档时
 * 看起来就是一排锯齿。按列平滑能把台阶揉顺，趋势和跳变位置不变；
 * 需要看原始跳变时在面板上关掉平滑。
 */
function smoothCols(line) {
  const n = line.length;
  if (n < 5) return line;
  const out = new Array(n);
  out[0] = line[0];
  out[n - 1] = line[n - 1];
  for (let i = 1; i < n - 1; i++) {
    let s = 0, w = 0;
    for (let k = -2; k <= 2; k++) {
      const j = i + k;
      if (j < 0 || j >= n) continue;
      const ww = 3 - Math.abs(k);
      s += line[j][1] * ww;
      w += ww;
    }
    out[i] = [line[i][0], s / w];
  }
  return out;
}

/**
 * 按像素列聚合：每列给出均值（画线）和最小/最大（画抖动包络）。
 * 直接隔点采样会把尖峰抹平，只取极值又会把噪声画成一道道竖线，
 * 均值 + 包络两者兼顾：曲线顺，抖动范围也看得到。
 */
function decimate(pts, pw) {
  const budget = Math.max(8, Math.round(pw * 1.6));
  if (pts.length <= budget) return { line: pts, band: null };
  const line = [], lo = [], hi = [];
  const per = pts.length / pw;
  let i = 0;
  let widest = 0;
  for (let col = 0; col < pw; col++) {
    const end = Math.min(pts.length, Math.round((col + 1) * per));
    if (i >= end) continue;
    let mn = Infinity, mx = -Infinity, sum = 0, n = 0;
    for (let k = i; k < end; k++) {
      const y = pts[k][1];
      if (y < mn) mn = y;
      if (y > mx) mx = y;
      sum += y; n++;
    }
    const x = pts[i][0];
    line.push([x, sum / n]);
    lo.push([x, mn]);
    hi.push([x, mx]);
    if (mx - mn > widest) widest = mx - mn;
    i = end;
  }
  // 抖动幅度不到 2px 就不画包络，免得白糊一片
  return { line, band: widest >= 2 ? { lo, hi } : null };
}

/**
 * 单调三次插值（Fritsch–Carlson）追加到当前路径。
 * 比 Catmull-Rom 好在不会过冲：遥测信号里出现过冲会凭空造出
 * 数据里没有的峰值，看起来平滑但读数是假的。
 */
function monoPath(c, pts) {
  const n = pts.length;
  c.moveTo(pts[0][0], pts[0][1]);
  if (n === 2) { c.lineTo(pts[1][0], pts[1][1]); return; }
  const dx = new Array(n - 1), m = new Array(n - 1);
  for (let i = 0; i < n - 1; i++) {
    dx[i] = pts[i + 1][0] - pts[i][0];
    m[i] = dx[i] > 1e-9 ? (pts[i + 1][1] - pts[i][1]) / dx[i] : 0;
  }
  const t = new Array(n);
  t[0] = m[0];
  t[n - 1] = m[n - 2];
  for (let i = 1; i < n - 1; i++) {
    if (m[i - 1] * m[i] <= 0) { t[i] = 0; continue; }   // 极值点处切线取零，防止过冲
    const w1 = 2 * dx[i] + dx[i - 1];
    const w2 = dx[i] + 2 * dx[i - 1];
    t[i] = (w1 + w2) / (w1 / m[i - 1] + w2 / m[i]);
  }
  for (let i = 0; i < n - 1; i++) {
    const h3 = dx[i] / 3;
    c.bezierCurveTo(pts[i][0] + h3, pts[i][1] + t[i] * h3,
      pts[i + 1][0] - h3, pts[i + 1][1] - t[i + 1] * h3,
      pts[i + 1][0], pts[i + 1][1]);
  }
}

/**
 * 画频谱（频率轴）。
 * @param spec { freqs:[...], psd:[...] }
 */
export function drawSpectrum(canvas, spec, opts = {}) {
  const { c, w, h } = fitCanvas(canvas);
  const pal = palette();
  c.clearRect(0, 0, w, h);
  c.strokeStyle = pal.grid; c.lineWidth = 1;
  for (let i = 1; i < 4; i++) {
    const y = h * i / 4;
    c.beginPath(); c.moveTo(0, y); c.lineTo(w, y); c.stroke();
  }
  const fr = spec?.freqs || [];
  const ps = spec?.psd || [];
  if (fr.length < 2) {
    c.fillStyle = pal.dim;
    c.font = '12px "Segoe UI",sans-serif';
    c.fillText(opts.empty || '等待数据…', 10, h / 2);
    return;
  }
  const fMax = fr[fr.length - 1];
  let pMax = Math.max(...ps);
  if (pMax <= 0) pMax = 1;
  const color = opts.color || cssVar('--cyan', '#22d3ee');
  c.beginPath();
  c.moveTo(0, h);
  fr.forEach((f, i) => {
    const x = f / fMax * w;
    const y = h - (ps[i] / pMax) * (h - 8);
    c.lineTo(x, y);
  });
  c.lineTo(w, h);
  c.closePath();
  const grad = c.createLinearGradient(0, 0, 0, h);
  grad.addColorStop(0, color + '55');
  grad.addColorStop(1, color + '08');
  c.fillStyle = grad; c.fill();
  c.beginPath();
  c.strokeStyle = color; c.lineWidth = 1.6;
  fr.forEach((f, i) => {
    const x = f / fMax * w;
    const y = h - (ps[i] / pMax) * (h - 8);
    i ? c.lineTo(x, y) : c.moveTo(x, y);
  });
  c.stroke();
  // 峰值标注
  (opts.peaks || []).slice(0, 3).forEach((pk) => {
    const x = pk.freq_hz / fMax * w;
    if (x > w) return;
    c.strokeStyle = pal.axis; c.lineWidth = 1;
    c.setLineDash([3, 3]);
    c.beginPath(); c.moveTo(x, 0); c.lineTo(x, h); c.stroke();
    c.setLineDash([]);
    c.fillStyle = pal.fg;
    c.font = '10px "Cascadia Mono",Consolas,monospace';
    c.fillText(`${pk.freq_hz.toFixed(1)}Hz`, Math.min(x + 4, w - 46), 12);
  });
  c.fillStyle = pal.dim;
  c.font = '10px "Cascadia Mono",Consolas,monospace';
  c.fillText('0', 2, h - 3);
  c.fillText(`${fMax.toFixed(1)} Hz`, w - 52, h - 3);
}

/**
 * 画横向条形（帧分布等）。
 * @param items [{label, value, color}]
 */
export function drawBars(canvas, items, opts = {}) {
  const { c, w, h } = fitCanvas(canvas);
  const pal = palette();
  c.clearRect(0, 0, w, h);
  if (!items.length) {
    c.fillStyle = pal.dim;
    c.font = '12px "Segoe UI",sans-serif';
    c.fillText(opts.empty || '等待数据…', 10, h / 2);
    return;
  }
  const max = Math.max(...items.map((x) => x.value), 1);
  const rowH = Math.min(22, h / items.length);
  c.font = '11px "Segoe UI",sans-serif';
  items.forEach((it, i) => {
    const y = i * rowH + rowH / 2;
    c.fillStyle = pal.fg;
    c.fillText(it.label, 0, y + 4);
    const x0 = opts.labelW || 120;
    const bw = (w - x0 - 54) * (it.value / max);
    c.fillStyle = (it.color || cssVar('--blue', '#3b82f6')) + '33';
    c.fillRect(x0, y - 4, bw, 8);
    c.fillStyle = it.color || cssVar('--cyan', '#22d3ee');
    c.fillRect(x0, y - 4, bw, 8);
    c.fillStyle = pal.dim;
    c.font = '10px "Cascadia Mono",Consolas,monospace';
    c.fillText(String(it.value), x0 + bw + 6, y + 4);
    c.font = '11px "Segoe UI",sans-serif';
  });
}
