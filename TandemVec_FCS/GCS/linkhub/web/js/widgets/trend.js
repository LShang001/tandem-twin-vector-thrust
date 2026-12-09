// 面板：实时曲线
// 数据取后端每帧记录的高密度时序缓冲（约 550 点/秒），不是 10Hz 的推送快照，
// 所以波形是连续曲线而不是折线台阶。窗口越长轮询越稀，省带宽。
import { esc, num, api } from '../core.js';
import { drawLines } from '../charts.js';

// 通道表：key / 中文名 / 单位 / 分组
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
];
const COLORS = ['--cyan', '--ok', '--warn', '--bad', '--blue'];
const WINDOWS = [['15', '15 秒'], ['60', '60 秒'], ['300', '5 分钟']];
// 每个窗口取多少点：够铺满画布像素即可，再多只是浪费带宽
const POINTS = { 15: 2600, 60: 5000, 300: 9000 };
const PERIOD = { 15: 220, 60: 300, 300: 500 };

export default {
  id: 'trend', name: '实时曲线', group: '监控', need: 'monitor', w: 5, h: 3,
  mount(el, ctx) {
    let picked = [];
    try { picked = JSON.parse(localStorage.getItem('linkhub.trend') || 'null') || []; }
    catch (e) { picked = []; }
    if (!Array.isArray(picked) || !picked.length) {
      picked = ['roll_deg', 'pitch_deg', 'heading_deg'];
    }
    let win = 60;
    let smooth = true;     // 显示平滑：揉顺 0.01° 量化台阶，原始数据不变
    try {
      const s = localStorage.getItem('linkhub.trend.smooth');
      if (s !== null) smooth = s === '1';
    } catch (e) { /* 忽略 */ }
    let buf = {};          // 通道 -> [{t, v}]
    let alive = true;
    let timer = 0;
    let lastErr = '';

    // 布局：顶行（图例 + 平滑 + 时间窗）/ 画布（弹性高度）/ 底行（通道标签，单行横滑）。
    // 右下角不放电控件，留给触屏的缩放旋钮。
    el.innerHTML = `
      <div class="trend-root">
        <div class="trend-top">
          <div class="trend-legend" data-k="legend"></div>
          <button class="ghost trend-smooth ${smooth ? 'on' : ''}" data-k="smooth"
            title="平滑只影响显示，不影响采集到的原始数据">平滑</button>
          <div class="seg" data-k="win">
            ${WINDOWS.map(([s, t]) =>
              `<button data-s="${s}" class="${Number(s) === win ? 'on' : ''}">${t}</button>`).join('')}
          </div>
        </div>
        <canvas class="chart"></canvas>
        <div class="trend-bar">
          <div class="trend-chips" data-k="chips"></div>
        </div>
      </div>`;
    const legend = el.querySelector('[data-k=legend]');
    const chips = el.querySelector('[data-k=chips]');
    const cv = el.querySelector('canvas');
    const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();

    const meta = (key) => CHANNELS.find((c) => c.key === key)
      || { key, label: key, unit: '', group: '其他' };

    // 图例：色块 + 中文名 + 当前值 + 单位（一眼看出这条线是什么数据）
    function renderLegend() {
      legend.innerHTML = picked.map((k, i) => {
        const m = meta(k);
        const arr = buf[k];
        const v = arr && arr.length ? arr[arr.length - 1].v : null;
        return `<div class="tl-item">
          <i style="background:var(${COLORS[i % COLORS.length]})"></i>
          <span class="tl-name">${esc(m.label)}</span>
          <b>${v === null || !Number.isFinite(v) ? '—' : num(v, 2)}${m.unit ? `<em>${esc(m.unit)}</em>` : ''}</b>
        </div>`;
      }).join('');
    }

    // 通道标签：点击切换；按分组排
    function renderChips() {
      const groups = {};
      CHANNELS.forEach((c) => { (groups[c.group] = groups[c.group] || []).push(c); });
      chips.innerHTML = Object.entries(groups).map(([g, list]) =>
        `<span class="tc-group">${esc(g)}</span>` + list.map((c) =>
          `<button class="tc ${picked.includes(c.key) ? 'on' : ''}" data-k="${c.key}"
            title="${esc(c.key)}">${esc(c.label)}</button>`).join('')).join('');
    }

    const draw = () => {
      const now = Date.now() / 1000;
      const series = picked.map((k, i) => {
        const m = meta(k);
        return {
          key: k, unit: m.unit,
          color: css(COLORS[i % COLORS.length]) || '#22d3ee',
          data: buf[k] || [],
        };
      });
      drawLines(cv, series, {
        window: win, tMax: now, tMin: now - win, smooth,
        empty: lastErr || '等待数据…',
      });
      renderLegend();
    };

    // 拉一次历史点。后端返回 {series: {通道: [[t,v],...]}}
    async function pull() {
      if (!alive) return;
      if (document.hidden) { schedule(); return; }   // 页面在后台就不请求，省带宽
      try {
        const names = picked.join(',');
        const r = await api(`/api/analysis/series?channels=${encodeURIComponent(names)}&n=${POINTS[win] || 3000}`);
        if (!alive) return;
        if (r && r.ok && r.series) {
          const next = {};
          for (const k of picked) {
            const rows = r.series[k] || [];
            next[k] = rows.map((p) => ({ t: p[0], v: p[1] }));
          }
          buf = next;
          lastErr = '';
        } else if (r && r.error) {
          lastErr = r.error;
        }
      } catch (e) {
        lastErr = '取历史数据失败：' + (e.message || e);
      }
      if (!alive) return;
      draw();
      schedule();
    }
    function schedule() {
      if (!alive) return;
      clearTimeout(timer);
      timer = setTimeout(pull, PERIOD[win] || 300);
    }

    chips.addEventListener('click', (ev) => {
      const b = ev.target.closest('button.tc');
      if (!b) return;
      const k = b.dataset.k;
      if (picked.includes(k)) {
        if (picked.length === 1) return;   // 至少留一条
        picked = picked.filter((x) => x !== k);
      } else {
        if (picked.length >= 5) { ctx.toast('最多同时显示 5 条曲线'); return; }
        picked = [...picked, k];
      }
      try { localStorage.setItem('linkhub.trend', JSON.stringify(picked)); }
      catch (e) { /* 忽略 */ }
      renderChips();
      buf = {};            // 换了通道集合，旧缓存立刻作废
      pull();
    });
    el.querySelector('[data-k=win]').addEventListener('click', (ev) => {
      const b = ev.target.closest('button[data-s]');
      if (!b) return;
      win = Number(b.dataset.s);
      el.querySelectorAll('[data-k=win] button').forEach((x) => x.classList.toggle('on', x === b));
      pull();
    });
    el.querySelector('[data-k=smooth]').addEventListener('click', (ev) => {
      const b = ev.currentTarget;
      smooth = !smooth;
      b.classList.toggle('on', smooth);
      try { localStorage.setItem('linkhub.trend.smooth', smooth ? '1' : '0'); }
      catch (e) { /* 忽略 */ }
      draw();
    });
    // 面板尺寸变了就重画（用 ResizeObserver，窗口缩放和面板拖拽都能覆盖）
    const ro = new ResizeObserver(() => draw());
    ro.observe(cv);

    renderChips();
    draw();
    pull();
    return () => {
      alive = false;
      clearTimeout(timer);
      ro.disconnect();
    };
  },
};