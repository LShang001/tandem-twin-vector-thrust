/** @file imu.js @module LinkHub/遥测
 * @brief 显示惯性测量数据。 @details 六轴实时波形与当前读数，支持时窗与平滑切换。
 * @frame 遥测坐标系 @units 时间轴为秒 */
// 数据：优先消费 wave_sub WS 事件流（毫秒级到达），后台 HTTP 对账补漏；无 WS 流时退回 HTTP 增量轮询。
// 渲染：rAF 随屏幕刷新率连续滚动，避免 300 ms 一跳的阶梯感；数值读数跟随帧到达更新。
import { num, setText, isStale } from '../core.js';
import { drawLines, markStale } from '../charts.js';
import { mountWavePanel } from '../wave-panel.js';

const AXES = [
  { key: 'gyro_x_dps', label: '陀螺 X', unit: '°/s', color: '--cyan' },
  { key: 'gyro_y_dps', label: '陀螺 Y', unit: '°/s', color: '--ok' },
  { key: 'gyro_z_dps', label: '陀螺 Z', unit: '°/s', color: '--warn' },
  { key: 'acc_x_ms2', label: '加速度 X', unit: 'm/s²', color: '--blue' },
  { key: 'acc_y_ms2', label: '加速度 Y', unit: 'm/s²', color: '--ok' },
  { key: 'acc_z_ms2', label: '加速度 Z', unit: 'm/s²', color: '--bad' },
];

export default {
  id: 'imu', name: 'IMU 六轴', group: '监控', need: 'monitor', w: 4, h: 3,
  mount(el, ctx) {
    const storeKey = 'linkhub.imu.view';
    let winS = 5, smooth = true;
    try {
      const saved = JSON.parse(localStorage.getItem(storeKey) || 'null');
      if (Number.isFinite(saved?.win) && saved.win >= 1 && saved.win <= 60) winS = saved.win;
      if (saved && typeof saved.smooth === 'boolean') smooth = saved.smooth;
    } catch (e) {}
    const savePref = () => { try { localStorage.setItem(storeKey, JSON.stringify({ win: winS, smooth })); } catch (e) {} };

    el.innerHTML = `
      <div class="imu-wrap">
        <div class="imu-bar">
          <span class="hint" data-k="rate" style="font-size:11px">— Hz</span>
          <span style="flex:1"></span>
          <button class="mini" data-k="win" title="切换时间窗（2/5/10/30 秒），也可在小图上滚轮缩放">10s</button>
          <button class="mini" data-k="smooth" title="开启平滑抑制量化锯齿，关闭显示原始采样">平滑</button>
        </div>
        <div class="imu-grid">
          ${AXES.map((a) => `
            <div class="imu-cell" data-cell="${a.key}" title="${a.label} · 滚轮缩放时间窗">
              <div class="imu-top"><small>${a.label}</small><b data-k="${a.key}"><span>—</span><i>${a.unit}</i></b></div>
              <canvas class="chart" data-c="${a.key}"></canvas>
            </div>`).join('')}
        </div>
      </div>`;
    const axes = AXES.map(a => ({...a,
      canvas: el.querySelector(`canvas[data-c="${a.key}"]`),
      value: el.querySelector(`[data-k="${a.key}"] span`),
    }));
    const rate = el.querySelector('[data-k=rate]');
    const smoothBtn = el.querySelector('[data-k=smooth]');
    const syncButton = () => {
      setText(smoothBtn, smooth ? '平滑' : '原始');
      smoothBtn.setAttribute('aria-pressed',String(smooth));
    };
    syncButton();
    smoothBtn.onclick = () => {
      smooth = !smooth;
      syncButton();savePref();
    };
    return mountWavePanel(el, ctx, {
      keys: AXES.map(a=>a.key), span:winS, windows:[2, 5, 10, 30],
      save(span) { winS = span; savePref(); },
      readouts(buf, read, replay, flags) {
        for (const axis of axes) setText(axis.value, num(read(axis.key, 1), 2));
        if (!flags) return;
        const stale = !replay && !!ctx.state.tele?.[1] && isStale(1);
        markStale(el, stale);
        const data = buf.gyro_x_dps;
        const n = Math.min(data.length - 1, 200);
        const seconds = n > 0 ? data.at(-1).t - data.at(-1-n).t : 0;
        const hz = !stale && seconds > .1 ? Math.round(n / seconds) : '—';
        setText(rate, `${replay ? '记录' : '接收'} ${hz} Hz`);
      },
      draw(buf, options, colors) {
        for (const a of axes) {
          drawLines(a.canvas, [{key:a.key, label:a.label, unit:a.unit, color:colors[a.color], data:buf[a.key]}],
            {...options, smooth, empty:options.replay ? '该记录无此通道' : '等待数据'});
        }
      },
    });
  },
};
