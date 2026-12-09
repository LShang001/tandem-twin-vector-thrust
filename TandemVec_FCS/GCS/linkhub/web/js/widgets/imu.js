// 面板：IMU 六轴（三轴陀螺 + 三轴加速度，实时小图 + 数值）
import { num } from '../core.js';
import { drawLines } from '../charts.js';

const AXES = [
  { key: 'gyro_x_dps', label: '陀螺 X', unit: '°/s', color: 'var(--cyan)' },
  { key: 'gyro_y_dps', label: '陀螺 Y', unit: '°/s', color: 'var(--ok)' },
  { key: 'gyro_z_dps', label: '陀螺 Z', unit: '°/s', color: 'var(--warn)' },
  { key: 'acc_x_ms2', label: '加速度 X', unit: 'm/s²', color: 'var(--cyan)' },
  { key: 'acc_y_ms2', label: '加速度 Y', unit: 'm/s²', color: 'var(--ok)' },
  { key: 'acc_z_ms2', label: '加速度 Z', unit: 'm/s²', color: 'var(--warn)' },
];

export default {
  id: 'imu', name: 'IMU 六轴', group: '监控', need: 'monitor', w: 4, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="imu-grid">
        ${AXES.map((a) => `
          <div class="imu-cell">
            <div class="imu-top"><small>${a.label}</small><b data-k="${a.key}">—</b></div>
            <canvas class="chart" style="height:64px" data-c="${a.key}"></canvas>
          </div>`).join('')}
      </div>`;
    const buf = {};
    AXES.forEach((a) => { buf[a.key] = []; });
    const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
    const draw = () => {
      const now = Date.now() / 1000;
      AXES.forEach((a) => {
        const cv = el.querySelector(`canvas[data-c="${a.key}"]`);
        if (!cv) return;
        drawLines(cv, [{ key: a.key, color: css(a.color) || '#22d3ee', data: buf[a.key] }],
          { window: 10, tMax: now, tMin: now - 10, empty: '' });
      });
    };
    const off = ctx.onTick(() => {
      const imu = (ctx.state.tele || {})['1'] || {};
      const now = Date.now() / 1000;
      AXES.forEach((a) => {
        const v = imu[a.key];
        const b = el.querySelector(`[data-k="${a.key}"]`);
        if (v === undefined) { if (b) b.textContent = '—'; return; }
        if (b) b.innerHTML = `${num(v, 2)}<i>${a.unit}</i>`;
        buf[a.key].push({ t: now, v });
        while (buf[a.key].length && buf[a.key][0].t < now - 12) buf[a.key].shift();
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
