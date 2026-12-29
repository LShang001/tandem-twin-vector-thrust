/** @file imu.js @module LinkHub/遥测
 * @brief 显示惯性测量数据。 @details 组合原始采样小图与实时快照读数。
 * @frame 遥测坐标系 @units 时间轴为秒 */
// 数据：小图走 /api/analysis/series 高密度原始采样（0x01 约 100 Hz），每 300 ms 增量拉取；
//   不再按 10 Hz tick 抽取快照，避免振动频率折叠成低频假波形（混叠）。
//   数值读数仍取 tick 快照。时间轴一律服务端秒。0x01 帧过期时面板去色并标「数据过期」。
import { num, setText, isStale, serverNow } from '../core.js';
import { drawLines, markStale } from '../charts.js';

const AXES = [
  { key: 'gyro_x_dps', label: '陀螺 X', unit: '°/s', color: '--cyan' },
  { key: 'gyro_y_dps', label: '陀螺 Y', unit: '°/s', color: '--ok' },
  { key: 'gyro_z_dps', label: '陀螺 Z', unit: '°/s', color: '--warn' },
  { key: 'acc_x_ms2', label: '加速度 X', unit: 'm/s²', color: '--blue' },
  { key: 'acc_y_ms2', label: '加速度 Y', unit: 'm/s²', color: '--ok' },
  { key: 'acc_z_ms2', label: '加速度 Z', unit: 'm/s²', color: '--bad' },
];
const WIN_S = 10;        // 小图时窗
const KEEP_S = 12;       // 缓冲保留时长
const PULL_MS = 300;     // 增量拉取节奏
const RATE = 220;        // 估算点数用的采样率上限（0x01 当前 100 Hz，调试版可到 200 Hz）

export default {
  id: 'imu', name: 'IMU 六轴', group: '监控', need: 'monitor', w: 4, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="imu-grid">
        ${AXES.map((a) => `
          <div class="imu-cell">
            <div class="imu-top"><small>${a.label}</small><b data-k="${a.key}"><span>—</span><i>${a.unit}</i></b></div>
            <canvas class="chart" data-c="${a.key}"></canvas>
          </div>`).join('')}
      </div>`;
    const buf = {};
    AXES.forEach((a) => { buf[a.key] = []; });
    const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
    const canvases = {};
    AXES.forEach((a) => { canvases[a.key] = el.querySelector(`canvas[data-c="${a.key}"]`); });
    const values = new Map(AXES.map(a => [a.key, el.querySelector(`[data-k="${a.key}"] span`)]));
    let alive = true, timer = 0, lastPull = null, source = null, generation = 0;
    const clock = () => {
      const stamp = ctx.state.tele?.replay?.t_ms;
      return source !== null && Number.isFinite(stamp) ? Math.round(stamp) / 1000 : serverNow();
    };

    const draw = () => {
      const now = clock();
      AXES.forEach((a) => {
        const cv = canvases[a.key];
        if (!cv) return;
        drawLines(cv, [{ key: a.key, color: css(a.color) || '#22d3ee', data: buf[a.key] }],
          { compact: true, smooth: false, window: WIN_S, tMax: now, tMin: now - WIN_S, empty: '' });
      });
    };
    /** 合并增量：只收晚于末点的样本；按时间批量裁掉 KEEP_S 以前的（一次 splice，不逐点 shift） */
    const merge = (key, raw) => {
      if (!Array.isArray(raw)) return;
      const arr = buf[key];
      let tail = arr.length ? arr[arr.length - 1].t : -Infinity;
      for (const [t, v] of raw) {
        if (Number.isFinite(t) && t > tail && Number.isFinite(v)) { arr.push({ t, v }); tail = t; }
      }
      const cut = clock() - KEEP_S;
      let i = 0;
      while (i < arr.length && arr[i].t < cut) i++;
      if (i) arr.splice(0, i);
    };
    const pull = async () => {
      if (!alive) return;
      if (!document.hidden) {
        const now = clock(), requestGeneration = generation;
        const since = lastPull === null ? KEEP_S : Math.min(KEEP_S, Math.max(0, now - lastPull));
        const n = Math.max(60, Math.ceil(since * RATE) + 40);
        try {
          const r = await ctx.api(`/api/analysis/series?channels=${AXES.map((a) => a.key).join(',')}&n=${n}`);
          if (!alive) return;
          if (requestGeneration === generation && r && r.series) {
            AXES.forEach((a) => merge(a.key, r.series[a.key]));
            lastPull = now;
          }
        } catch (e) { /* 分析端点不可用：小图保持现状，读数照常 */ }
        draw();
      }
      if (alive) timer = setTimeout(pull, PULL_MS);
    };

    const render = () => {
      const tele = ctx.state.tele || {};
      const replay = ctx.state.status?.replay;
      const nextSource = replay?.on ? replay.id ?? 'replay' : null;
      if (source !== nextSource) {
        // 丢弃旧来源的历史和仍在途的请求，不能把实时时钟与记录时钟混绘。
        source = nextSource; generation++; lastPull = null;
        AXES.forEach(a => { buf[a.key].length = 0; });
        draw();
      }
      const imu = (replay?.on ? tele.replay : tele['1']) || {};
      const stale = !replay?.on && !!tele['1'] && isStale(1);
      markStale(el, stale);
      AXES.forEach(a => {
        const v = imu[a.key];
        setText(values.get(a.key), stale || !Number.isFinite(v) ? '—' : num(v, 2));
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
