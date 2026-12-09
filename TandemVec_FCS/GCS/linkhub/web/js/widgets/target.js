// 面板：目标 vs 实际（姿态与速度的跟踪误差——调参时最关心的量）
import { num } from '../core.js';
import { drawLines } from '../charts.js';

const PAIRS = [
  { cmd: 'target_roll_deg', fb: 'roll_deg', label: '横滚', unit: '°', color: 'var(--cyan)' },
  { cmd: 'target_pitch_deg', fb: 'pitch_deg', label: '俯仰', unit: '°', color: 'var(--ok)' },
  { cmd: 'target_vz_ms', fb: 'vel_up_ms', label: '升降速度', unit: 'm/s', color: 'var(--warn)' },
];

export default {
  id: 'target', name: '目标与实际', group: '监控', need: 'monitor', w: 5, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="tgt-grid">
        ${PAIRS.map((p) => `
          <div class="tgt-cell">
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
    PAIRS.forEach((p) => { buf[p.fb] = { cmd: [], fb: [] }; });
    const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();

    const draw = () => {
      const now = Date.now() / 1000;
      PAIRS.forEach((p) => {
        const cv = el.querySelector(`canvas[data-c="${p.fb}"]`);
        if (!cv) return;
        drawLines(cv, [
          { key: 'cmd', color: css('--dim') || '#586684', data: buf[p.fb].cmd },
          { key: 'fb', color: css(p.color) || '#22d3ee', data: buf[p.fb].fb },
        ], { window: 20, tMax: now, tMin: now - 20 });
      });
    };

    const off = ctx.onTick(() => {
      const t = ctx.state.tele || {};
      const flat = {};
      for (const f of Object.values(t)) if (f && typeof f === 'object') Object.assign(flat, f);
      const now = Date.now() / 1000;
      PAIRS.forEach((p) => {
        const c = flat[p.cmd], f = flat[p.fb];
        const ec = el.querySelector(`[data-k="c_${p.cmd}"]`);
        const ef = el.querySelector(`[data-k="f_${p.fb}"]`);
        const ee = el.querySelector(`[data-k="e_${p.fb}"]`);
        if (c !== undefined && ec) ec.textContent = `${num(c, 2)}${p.unit}`;
        if (f !== undefined && ef) ef.textContent = `${num(f, 2)}${p.unit}`;
        if (c !== undefined && f !== undefined && ee) {
          const e = f - c;
          ee.textContent = `${e >= 0 ? '+' : ''}${num(e, 2)}${p.unit}`;
          ee.classList.toggle('big', Math.abs(e) > Math.abs(p.unit === '°' ? 5 : 1));
        }
        if (c !== undefined) buf[p.fb].cmd.push({ t: now, v: c });
        if (f !== undefined) buf[p.fb].fb.push({ t: now, v: f });
        ['cmd', 'fb'].forEach((k) => {
          while (buf[p.fb][k].length && buf[p.fb][k][0].t < now - 22) buf[p.fb][k].shift();
        });
      });
      draw();
    });
    const onResize = () => draw();
    window.addEventListener('resize', onResize);
    const timer = setInterval(draw, 300);
    draw();
    return () => { off(); clearInterval(timer); window.removeEventListener('resize', onResize); };
  },
};
