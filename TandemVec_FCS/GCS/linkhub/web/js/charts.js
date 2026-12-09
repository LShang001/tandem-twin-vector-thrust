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
 * 画多通道折线（带面积与端点）。
 * @param canvas 目标画布
 * @param series [{key, color, data:[{t,v}]}]  data 按时间升序
 * @param opts   { window: 显示最近多少秒, bands: 频带高亮 }
 */
export function drawLines(canvas, series, opts = {}) {
  const { c, w, h } = fitCanvas(canvas);
  const pal = palette();
  c.clearRect(0, 0, w, h);
  c.strokeStyle = pal.grid;
  c.lineWidth = 1;
  for (let i = 1; i < 4; i++) {
    const y = h * i / 4;
    c.beginPath(); c.moveTo(0, y); c.lineTo(w, y); c.stroke();
  }
  const all = series.filter((s) => s.data && s.data.length >= 2);
  if (!all.length) {
    c.fillStyle = pal.dim;
    c.font = '12px "Segoe UI",sans-serif';
    c.fillText(opts.empty || '等待数据…', 10, h / 2);
    return;
  }
  const tMax = opts.tMax ?? Math.max(...all.map((s) => s.data[s.data.length - 1].t));
  const winMin = opts.tMin ?? (tMax - (opts.window || 60));
  // 数据还没攒够一个窗口时，把时间轴收缩到数据起点，避免大片留白
  const firstT = Math.min(...all.map((s) => s.data[0].t));
  const tMin = Math.max(winMin, firstT);
  for (const s of all) {
    const pts = s.data.filter((p) => p.t >= tMin && p.t <= tMax);
    if (pts.length < 2) continue;
    let lo = Math.min(...pts.map((p) => p.v));
    let hi = Math.max(...pts.map((p) => p.v));
    if (hi - lo < 1e-9) { hi = lo + 1; lo -= 1; }
    const pad = (hi - lo) * 0.16;
    lo -= pad; hi += pad;
    const xOf = (t) => (t - tMin) / Math.max(1e-6, tMax - tMin) * w;
    const yOf = (v) => h - (v - lo) / (hi - lo) * h;
    const grad = c.createLinearGradient(0, 0, 0, h);
    grad.addColorStop(0, s.color + pal.fillAlpha);
    grad.addColorStop(1, s.color + '00');
    c.beginPath();
    pts.forEach((p, i) => { i ? c.lineTo(xOf(p.t), yOf(p.v)) : c.moveTo(xOf(p.t), yOf(p.v)); });
    c.lineTo(xOf(pts[pts.length - 1].t), h);
    c.lineTo(xOf(pts[0].t), h);
    c.closePath();
    c.fillStyle = grad; c.fill();
    c.beginPath();
    c.strokeStyle = s.color; c.lineWidth = 1.8;
    pts.forEach((p, i) => { i ? c.lineTo(xOf(p.t), yOf(p.v)) : c.moveTo(xOf(p.t), yOf(p.v)); });
    c.stroke();
    const last = pts[pts.length - 1];
    c.fillStyle = s.color;
    c.beginPath(); c.arc(xOf(last.t), yOf(last.v), 2.6, 0, Math.PI * 2); c.fill();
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
