/** @file target.js @module LinkHub/分析
 * @brief 对比目标与实际读数。 @details 使用相同量程绘制两组时间序列。
 * @frame 服务端时间轴 @units 秒，幅值随通道 */
// 数据：曲线走 /api/analysis/series 原始采样（0x0A 目标姿态 50 Hz、0x03 姿态 100 Hz），
//   每 300 ms 增量拉取，不按 10 Hz tick 抽取快照（避免混叠）。时间轴一律服务端秒。
// 显示：指令与反馈共用一套量程（shared），固定跟踪误差在图上直接可见。
// 过期：目标或反馈所属帧过期时，该格读数显示「—」并标「数据过期」。
import { num, isStale, serverNow } from '../core.js';
import { drawLines, markStale } from '../charts.js';

const PAIRS = [
  { cmd: 'target_roll_deg', fb: 'roll_deg', cf: 10, ff: 3, label: '横滚', unit: '°', color: '--cyan', big: 5 },
  { cmd: 'target_pitch_deg', fb: 'pitch_deg', cf: 10, ff: 3, label: '俯仰', unit: '°', color: '--ok', big: 5 },
  { cmd: 'target_vz_ms', fb: 'vel_up_ms', cf: 11, ff: 7, label: '升降速度', unit: 'm/s', color: '--warn', big: 1 },
];
const WIN_S = 20;
const KEEP_S = 22;
const PULL_MS = 300;
const RATE = 120;        // 估算点数用的采样率上限

export default {
  id: 'target', name: '目标与实际', group: '监控', need: 'monitor', w: 5, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="tgt-grid">
        ${PAIRS.map((p) => `
          <div class="tgt-cell" data-cell="${p.fb}">
            <div class="tgt-top">
              <small>${p.label}</small>
              <span class="tgt-vals">
                <span>目标 <b data-k="c_${p.cmd}">—</b></span>
                <span>实际 <b data-k="f_${p.fb}">—</b></span>
                <span>误差 <b data-k="e_${p.fb}" class="err">—</b></span>
              </span>
            </div>
            <canvas class="chart" style="height:74px" data-c="${p.fb}"></canvas>
          </div>`).join('')}
      </div>`;
    const buf = {};
    PAIRS.forEach((p) => { buf[p.cmd] = []; buf[p.fb] = []; });
    const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
    let alive = true, timer = 0, lastPull = 0;

    const draw = () => {
      const now = serverNow();
      PAIRS.forEach((p) => {
        const cv = el.querySelector(`canvas[data-c="${p.fb}"]`);
        if (!cv) return;
        drawLines(cv, [
          { key: 'cmd', label: '目标', unit: p.unit, color: css('--dim') || '#586684', data: buf[p.cmd] },
          { key: 'fb', label: '实际', unit: p.unit, color: css(p.color) || '#22d3ee', data: buf[p.fb] },
        ], { window: WIN_S, tMax: now, tMin: now - WIN_S, shared: true });
      });
    };
    /** 合并增量：只收晚于末点的样本，按时间批量裁剪 */
    const merge = (key, raw) => {
      if (!Array.isArray(raw)) return;
      const arr = buf[key];
      let tail = arr.length ? arr[arr.length - 1].t : -Infinity;
      for (const [t, v] of raw) {
        if (t > tail && Number.isFinite(v)) { arr.push({ t, v }); tail = t; }
      }
      const cut = serverNow() - KEEP_S;
      let i = 0;
      while (i < arr.length && arr[i].t < cut) i++;
      if (i) arr.splice(0, i);
    };
    const keys = PAIRS.flatMap((p) => [p.cmd, p.fb]);
    const pull = async () => {
      if (!alive) return;
      if (!document.hidden) {
        const now = serverNow();
        const since = lastPull ? Math.min(KEEP_S, now - lastPull) : KEEP_S;
        const n = Math.max(60, Math.ceil(since * RATE) + 40);
        try {
          const r = await ctx.api(`/api/analysis/series?channels=${keys.join(',')}&n=${n}`);
          if (!alive) return;
          if (r && r.series) { keys.forEach((k) => merge(k, r.series[k])); lastPull = now; }
        } catch (e) { /* 分析端点不可用：曲线保持现状，读数照常 */ }
        draw();
      }
      if (alive) timer = setTimeout(pull, PULL_MS);
    };

    const render = () => {
      const t = ctx.state.tele || {};
      PAIRS.forEach((p) => {
        const cFrame = t[String(p.cf)] || {}, fFrame = t[String(p.ff)] || {};
        const cStale = isStale(p.cf), fStale = isStale(p.ff);
        const c = cStale ? undefined : cFrame[p.cmd];
        const f = fStale ? undefined : fFrame[p.fb];
        const ec = el.querySelector(`[data-k="c_${p.cmd}"]`);
        const ef = el.querySelector(`[data-k="f_${p.fb}"]`);
        const ee = el.querySelector(`[data-k="e_${p.fb}"]`);
        if (ec) ec.textContent = Number.isFinite(c) ? `${num(c, 2)}${p.unit}` : '—';
        if (ef) ef.textContent = Number.isFinite(f) ? `${num(f, 2)}${p.unit}` : '—';
        if (ee) {
          if (Number.isFinite(c) && Number.isFinite(f)) {
            const e = f - c;
            ee.textContent = `${e >= 0 ? '+' : ''}${num(e, 2)}${p.unit}`;
            ee.classList.toggle('big', Math.abs(e) > p.big);
          } else { ee.textContent = '—'; ee.classList.remove('big'); }
        }
        // 曾收到过但已过期才标记；从未收到的保持「—」
        const seen = p.cmd in cFrame || p.fb in fFrame;
        markStale(el.querySelector(`[data-cell="${p.fb}"]`), seen && (cStale || fStale));
      });
    };
    const off = ctx.onTick(render);
    const onResize = () => draw();
    window.addEventListener('resize', onResize);
    const staleTimer = setInterval(() => { if (!document.hidden) render(); }, 1000);
    render();
    draw();
    pull();
    return () => {
      alive = false;
      clearTimeout(timer);
      clearInterval(staleTimer);
      off();
      window.removeEventListener('resize', onResize);
    };
  },
};
