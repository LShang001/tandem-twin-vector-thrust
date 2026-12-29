/** @file wave-stream.js @module LinkHub/实时波形
 * @brief 只接收当前面板需要的采样，在绘制前一次取完，避免再等待一帧。
 * @details 历史请求和增量共享服务端时间与代号。切源、跳转、隐身时丢弃待绘的旧增量。
 * @frame 地面接收或记录时间轴 @units 秒
 */
import { setWaveChannels, serverNow } from './core.js';

export function createWaveStream(ctx, onGap) {
  const state = ctx.state || {};
  let keys = new Set();
  let pending = Object.create(null);
  let size = 0, lastAt = -Infinity, tail = -Infinity;
  let visible = true;
  let generation = state.status?.wave_gen;

  function clear() {
    pending = Object.create(null);
    size = 0;
    lastAt = tail = -Infinity;
    generation = state.status?.wave_gen;
  }
  function receive(msg) {
    if (msg.replay !== !!state.status?.replay?.on || !matches(msg)) return;
    if (msg.gen != null) {
      if (generation != null && generation !== msg.gen) clear();
      generation = msg.gen;
    }
    if (msg.reset) onGap();
    for (const {k, r} of msg.f) {
      for (let col = 0; col < k.length; col++) {
        const name = k[col];
        if (!keys.has(name)) continue;
        const points = pending[name] ||= [];
        for (const row of r) {
          points.push([row[0], row[col + 1]]);
          tail = Math.max(tail, row[0]);
          size++;
        }
      }
    }
    if (size > 32000) {
      clear();
      onGap();
    } else if (size) lastAt = performance.now();
  }
  function matches(msg) {
    return msg.gen == null || state.status?.wave_gen == null || msg.gen === state.status.wave_gen;
  }
  function reconnect() {
    clear();
    if (visible && !document.hidden) onGap();
  }
  window.addEventListener('linkhub:reconnected', reconnect);
  document.addEventListener('visibilitychange', reconnect);
  return {
    matches, clear,
    channels(names) {
      keys = new Set(names);
      if (visible) setWaveChannels(receive, keys);
    },
    visible(on) {
      if (visible === on) return;
      visible = on;
      setWaveChannels(receive, on ? keys : null);
      reconnect();
    },
    take() {
      if (state.status?.wave_gen != null && generation !== state.status.wave_gen) clear();
      if (!size) return null;
      const batch = pending;
      pending = Object.create(null);
      size = 0;
      return batch;
    },
    get streaming() { return performance.now() - lastAt < 450; },
    now() {
      const replay = state.status?.replay;
      if (!replay?.on) return Math.max(serverNow(), tail);
      const t = state.tele?.replay?.t_ms;
      const base = Number.isFinite(t) ? t / 1000 : 0;
      if (replay.paused || replay.finished || !replay.speed) return base;
      const time = Math.max(base, tail);
      const anchor = tail >= base ? lastAt : state.tickRecvAt;
      const elapsed = Math.max(0, performance.now() - anchor);
      const end = (replay.start_ms + replay.duration_ms) / 1000;
      // 只推进时间轴，读数、触发和导出使用采样点本身。
      return Math.min(Number.isFinite(end) ? end : Infinity, time + Math.min(elapsed, 100) * replay.speed / 1000);
    },
    destroy() {
      setWaveChannels(receive, null);
      document.removeEventListener('visibilitychange', reconnect);
      window.removeEventListener('linkhub:reconnected', reconnect);
      clear();
    },
  };
}

/** 两路使用同一时标。相等保留原对象，迟到历史按时间插入，连续流原地追加。 */
export function mergeSamples(data, rows, pair = false, limit = 20000) {
  if (!rows?.length) return data;
  const stamp = pair ? p => p[0] : p => p.t;
  const point = pair ? row => row : row => ({t: row[0], v: row[1]});
  const first = rows[0][0];
  let index = data.length;
  if (index && first <= stamp(data[index - 1])) {
    let lo = 0, hi = index;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (stamp(data[mid]) < first) lo = mid + 1;
      else hi = mid;
    }
    index = lo;
  }
  // 仅发生中间插入时复制。完全重叠的对账包直接复用原缓冲。
  let out = data;
  const count = data.length;
  let previous = -Infinity;
  for (const row of rows) {
    const t = row[0];
    if (!Number.isFinite(t) || !Number.isFinite(row[1]) || t <= previous) continue;
    previous = t;
    while (index < count && stamp(data[index]) < t) {
      if (out !== data) out.push(data[index]);
      index++;
    }
    if (index < count && stamp(data[index]) === t) continue;
    if (index < count && out === data) out = data.slice(0, index);
    out.push(point(row));
  }
  if (out !== data) while (index < count) out.push(data[index++]);
  if (out.length > limit * 1.15) out.splice(0, out.length - limit);
  return out;
}

/** 兼容滚轮、触控板和按行/页报告增量的输入设备。 */
export function wheelPixels(event) {
  const unit = event.deltaMode === 1 ? 16 : event.deltaMode === 2 ? 240 : 1;
  return Math.max(-480, Math.min(480, (event.deltaY || event.deltaX || 0) * unit));
}
