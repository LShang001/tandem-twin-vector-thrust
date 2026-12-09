// 面板：实时曲线（通道可选，支持多通道叠加）
import { drawLines } from '../charts.js';

const CHANNELS = [
  { key: 'roll_deg', label: '横滚', group: '姿态' },
  { key: 'pitch_deg', label: '俯仰', group: '姿态' },
  { key: 'heading_deg', label: '航向', group: '姿态' },
  { key: 'alt_fu_m', label: '融合高度', group: '位置' },
  { key: 'alt_bar_m', label: '气压高度', group: '位置' },
  { key: 'vel_up_ms', label: '升降速度', group: '速度' },
  { key: 'vel_n_ms', label: '北向速度', group: '速度' },
  { key: 'vel_e_ms', label: '东向速度', group: '速度' },
  { key: 'gyro_x_dps', label: '陀螺 X', group: 'IMU' },
  { key: 'gyro_y_dps', label: '陀螺 Y', group: 'IMU' },
  { key: 'gyro_z_dps', label: '陀螺 Z', group: 'IMU' },
  { key: 'acc_x_ms2', label: '加速度 X', group: 'IMU' },
  { key: 'acc_y_ms2', label: '加速度 Y', group: 'IMU' },
  { key: 'acc_z_ms2', label: '加速度 Z', group: 'IMU' },
  { key: 'bat_voltage_v', label: '电池电压', group: '电源' },
  { key: 'p1_mpa', label: 'P1 压力', group: '电源' },
  { key: 'p2_mpa', label: 'P2 压力', group: '电源' },
  { key: 'mag_norm_ut', label: '磁模长', group: '磁' },
];
const COLORS = ['var(--cyan)', 'var(--ok)', 'var(--warn)', 'var(--bad)', 'var(--blue)'];
const WINDOW_S = 60;

export default {
  id: 'trend', name: '实时曲线', group: '监控', need: 'monitor', w: 5, h: 3,
  mount(el, ctx) {
    let picked = [];
    try { picked = JSON.parse(localStorage.getItem('linkhub.trend') || 'null') || []; }
    catch (e) { picked = []; }
    if (!picked.length) picked = ['roll_deg', 'pitch_deg', 'heading_deg'];

    const groups = {};
    CHANNELS.forEach((c) => { (groups[c.group] = groups[c.group] || []).push(c); });
    const opts = Object.entries(groups).map(([g, list]) =>
      `<optgroup label="${g}">${list.map((c) =>
        `<option value="${c.key}" ${picked.includes(c.key) ? 'selected' : ''}>${c.label}</option>`)
        .join('')}</optgroup>`).join('');

    el.innerHTML = `
      <div class="toolbar" style="margin-bottom:8px">
        <select multiple size="1" data-k="sel" style="flex:1;min-width:150px">${opts}</select>
        <div class="seg" data-k="win">
          <button data-s="15">15s</button><button data-s="60" class="on">60s</button>
          <button data-s="300">5min</button>
        </div>
      </div>
      <canvas class="chart" style="height:calc(100% - 44px)"></canvas>`;
    const sel = el.querySelector('[data-k=sel]');
    const cv = el.querySelector('canvas');
    let win = 60;
    const buf = {};
    const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();

    const draw = () => {
      const now = Date.now() / 1000;
      const series = picked.map((k, i) => ({
        key: k, color: css(COLORS[i % COLORS.length]) || '#22d3ee',
        data: buf[k] || [],
      }));
      drawLines(cv, series, { window: win, tMax: now, tMin: now - win });
    };

    const off = ctx.onTick(() => {
      const t = ctx.state.tele || {};
      const now = Date.now() / 1000;
      const flat = {};
      for (const f of Object.values(t)) {
        if (f && typeof f === 'object') Object.assign(flat, f);
      }
      picked.forEach((k) => {
        const v = flat[k];
        if (v === undefined || !Number.isFinite(v)) return;
        (buf[k] = buf[k] || []).push({ t: now, v });
        const cut = now - 320;
        while (buf[k].length && buf[k][0].t < cut) buf[k].shift();
      });
      draw();
    });

    sel.addEventListener('change', () => {
      picked = Array.from(sel.selectedOptions).map((o) => o.value).slice(0, 5);
      try { localStorage.setItem('linkhub.trend', JSON.stringify(picked)); }
      catch (e) { /* 忽略 */ }
      draw();
    });
    el.querySelector('[data-k=win]').addEventListener('click', (ev) => {
      const b = ev.target.closest('button[data-s]');
      if (!b) return;
      win = Number(b.dataset.s);
      el.querySelectorAll('[data-k=win] button').forEach((x) => x.classList.toggle('on', x === b));
      draw();
    });
    const onResize = () => draw();
    window.addEventListener('resize', onResize);
    const timer = setInterval(draw, 500);
    draw();
    return () => { off(); clearInterval(timer); window.removeEventListener('resize', onResize); };
  },
};
