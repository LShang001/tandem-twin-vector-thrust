/** @file wave-panel.js @module LinkHub/遥测
 * @brief IMU、指令与反馈的共用显示时钟和历史加载。
 * @details 单次取样、按视口绘制，后台停订阅。回放定位后重新取定位点以前的实际样本。
 * @frame 记录时间或服务端接收时间 @units s、ms
 */
import { createWaveStream, mergeSamples, wheelPixels } from './wave-stream.js';
import { isStale, setText } from './core.js';

export function mountWavePanel(el, ctx, { keys, windows, span, save, draw, readouts }) {
  const buf = Object.fromEntries(keys.map(key => [key, []]));
  const stream = createWaveStream(ctx, () => pull(true));
  const win = el.querySelector('[data-k=win]');
  const state = ctx.state;
  let alive = true, visible = true, source, epoch = 0, frame = 0;
  let lastPaint = -Infinity, lastRead = -Infinity, lastPull = -Infinity;
  let busy = false, dirty = true, historyNeeded = true, timer = 0;
  let latest = -Infinity, colors = null;
  const refresh = () => {
    dirty = true;
    if (alive && visible && !document.hidden && !frame) frame = requestAnimationFrame(render);
  };
  const replay = () => state.status?.replay?.on;
  function read(key, code) {
    const row = buf[key].at(-1);
    const snap = replay() ? state.tele?.replay : state.tele?.[code];
    if (replay()) return stream.streaming ? row?.v ?? snap?.[key] : snap?.[key] ?? row?.v;
    const age = state.ages?.[code];
    if (row && stream.streaming && stream.now() - row.t <= 2 &&
        (!Number.isFinite(age) || row.t >= state.tickTs - age / 1000)) return row.v;
    return isStale(code) ? undefined : snap?.[key];
  }
  function ingest(batch) {
    for (const key of keys) {
      const rows = batch[key];
      if (!rows?.length) continue;
      const points = mergeSamples(buf[key], rows);
      buf[key] = points;
      if (points.length) latest = Math.max(latest, points.at(-1).t);
    }
  }
  async function pull(history) {
    historyNeeded ||= history;
    if (!alive || !visible || document.hidden || busy) return;
    if (!historyNeeded && (stream.streaming || state.status?.replay?.paused || state.status?.replay?.finished)) return;
    const token = epoch, full = historyNeeded;
    busy = true;
    historyNeeded = false;
    lastPull = performance.now();
    const n = full ? Math.min(20000, Math.ceil(span * 240) + 100) : 600;
    const since = !full && Number.isFinite(latest) ? `&since=${latest-.25}` : '';
    try {
      const result = await ctx.api(`/api/analysis/series?channels=${keys.join(',')}&n=${n}${since}`,
        {signal:AbortSignal.timeout(5000)});
      if (alive && token === epoch && result?.series && stream.matches(result)) {
        ingest(result.series);
        refresh();
      }
    } catch { /* 短时离线仍可读快照 */ }
    finally {
      busy = false;
      if (historyNeeded) pull(true);
    }
  }
  function sync() {
    const status = state.status;
    const id = JSON.stringify([status?.wave_gen, status?.port, status?.protocol, status?.replay?.id, replay()]);
    if (source !== id) {
      source = id;
      epoch++;
      latest = -Infinity;
      for (const key of keys) buf[key] = [];
      stream.clear();
      pull(true);
      refresh();
    }
    if (document.hidden) return;
    readouts(buf, read, replay(), true);
    if (!visible) return;
    if (!frame && (stream.streaming || !status?.replay?.finished && !status?.replay?.paused)) refresh();
  }
  function render(ts) {
    frame = 0;
    if (!alive || !visible || document.hidden) return;
    const batch = stream.take();
    if (batch) ingest(batch);
    const now = stream.now();
    const stopped = state.status?.replay?.paused || state.status?.replay?.finished;
    if (ts - lastRead >= 30 || dirty) {
      readouts(buf, read, replay(), ts - lastRead >= 250);
      lastRead = ts;
    }
    if (ts - lastPull >= 220) pull(false);
    if (dirty || (!stopped && (batch || ts - lastPaint >= 15))) {
      if (!colors) {
        const css = getComputedStyle(document.documentElement);
        colors = Object.fromEntries(['--cyan','--ok','--warn','--blue','--bad','--muted'].map(k=>[k,css.getPropertyValue(k).trim()]));
      }
      draw(buf, {window:span, tMax:now, tMin:now-span, replay:!!replay(), compact:true}, colors);
      dirty = false;
      lastPaint = ts;
    }
    if (!stopped && now - latest < Math.max(span, 2.5)) frame = requestAnimationFrame(render);
  }
  function setSpan(value) {
    if (value > span) {
      clearTimeout(timer);
      timer = setTimeout(()=>pull(true), 130);
    }
    span = value;
    setText(win, span + ' s');
    el.querySelectorAll('canvas').forEach(canvas => {canvas.dataset.window = span;});
    save(span);
    refresh();
  }
  win.onclick = () => setSpan(windows.find(value => value > span) || windows[0]);
  const grid = el.querySelector('.imu-grid,.tgt-grid');
  grid.addEventListener('wheel', event => {
    if (!event.target.closest('canvas')) return;
    event.preventDefault();
    const value = span * Math.exp(wheelPixels(event) * .0015);
    setSpan(Math.max(1, Math.min(60, Math.round(value * 10) / 10)));
  }, {passive:false});
  for (const type of ['pointermove','pointerleave','pointerup','wheel','click']) grid.addEventListener(type, refresh);
  const theme = () => { colors = null; refresh(); };
  window.addEventListener('theme', theme);
  const io = new IntersectionObserver(([entry]) => {
    visible = entry.isIntersecting;
    stream.visible(visible);
    if (visible) refresh();
  });
  el.querySelector('[data-k=smooth]')?.addEventListener('click', refresh);
  const resize = new ResizeObserver(refresh);
  resize.observe(grid);
  io.observe(el);
  const off = ctx.onTick(sync);
  stream.channels(keys);
  setText(win, span + ' s');
  sync();
  return () => {
    alive = false;
    off(); stream.destroy(); io.disconnect(); resize.disconnect();
    cancelAnimationFrame(frame); clearTimeout(timer);
    window.removeEventListener('theme', theme);
  };
}
