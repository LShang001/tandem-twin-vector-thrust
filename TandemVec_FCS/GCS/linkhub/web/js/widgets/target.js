/** @file target.js @module LinkHub/分析
 * @brief 对比目标与实际读数。 @details 使用相同量程绘制两组时间序列，支持指令与实际误差跟踪。
 * @frame 服务端时间轴或回放记录时间轴 @units 秒，幅值随通道 */
// 数据：优先消费 WS wave 事件流，HTTP 兜底增量拉取；实时与回放使用一致的时钟（回放用记录时标）。
// 显示：指令与反馈共用一套量程（shared），跟踪误差在图上直接可见。
import { num, setText, isStale } from '../core.js';
import { drawLines, markStale } from '../charts.js';
import { mountWavePanel } from '../wave-panel.js';

const PAIRS = [
  { cmd: 'target_roll_deg', fb: 'roll_deg', cf: 10, ff: 3, label: '横滚', unit: '°', color: '--cyan', big: 5 },
  { cmd: 'target_pitch_deg', fb: 'pitch_deg', cf: 10, ff: 3, label: '俯仰', unit: '°', color: '--ok', big: 5 },
  { cmd: 'target_vz_ms', fb: 'vel_up_ms', cf: 11, ff: 7, label: '升降速度', unit: 'm/s', color: '--warn', big: 1 },
];

export default {
  id: 'target', name: '目标与实际', group: '监控', need: 'monitor', w: 5, h: 3,
  mount(el, ctx) {
    let winS = 20;
    try {
      const w = Number(JSON.parse(localStorage.getItem('linkhub.target.win') || '20'));
      if (w >= 1 && w <= 60) winS = w;
    } catch (e) {}
    el.innerHTML = `
      <div class="tgt-wrap">
        <div class="tgt-bar">
          <span class="hint" style="font-size:11px">虚线目标 · 实线反馈</span>
          <span style="flex:1"></span>
          <button class="mini" data-k="win" title="切换时间窗（5/10/20/40 秒）">${winS}s</button>
        </div>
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
              <canvas class="chart" data-c="${p.fb}"></canvas>
            </div>`).join('')}
        </div>
      </div>`;
    const cells = PAIRS.map(pair => {
      const cell = el.querySelector(`[data-cell="${pair.fb}"]`);
      const [target, actual, error] = cell.querySelectorAll('b');
      return { ...pair, cell, target, actual, error, canvas: cell.querySelector('canvas') };
    });
    return mountWavePanel(el, ctx, {
      keys: PAIRS.flatMap(p => [p.cmd, p.fb]), span: winS, windows: [5, 10, 20, 40],
      save(span) {
        try { localStorage.setItem('linkhub.target.win', JSON.stringify(span)); } catch { /* 仅此窗口 */ }
      },
      readouts(buf, read, replay, flags) {
        for (const p of cells) {
          const cmd = read(p.cmd, p.cf), fb = read(p.fb, p.ff);
          const delta = fb - cmd;
          const format = v => Number.isFinite(v) ? num(v,2) + p.unit : '—';
          setText(p.target, format(cmd));
          setText(p.actual, format(fb));
          setText(p.error, (delta >= 0 ? '+' : '') + format(delta));
          p.error.classList.toggle('big', Math.abs(delta) > p.big);
          if (flags) markStale(p.cell, !replay && !!ctx.state.tele?.[p.ff] && isStale(p.ff));
        }
      },
      draw(buf, options, colors) {
        for (const p of cells) {
          drawLines(p.canvas, [
            {key:p.cmd, label:'目标', unit:p.unit, color:colors['--muted'], dashed:true, data:buf[p.cmd]},
            {key:p.fb, label:'实际', unit:p.unit, color:colors[p.color], data:buf[p.fb]},
          ], {...options, shared:true, smooth:false});
        }
      },
    });
  },
};
