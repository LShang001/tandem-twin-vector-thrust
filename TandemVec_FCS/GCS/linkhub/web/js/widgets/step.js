/** @file step.js @module LinkHub/分析
 * @brief 阶跃响应面板。 @details 展示上升时间、超调、稳态误差与振动数据。
 * @frame 采样时间轴 @units 随指标 */
import { esc, num } from '../core.js';
import { drawLines } from '../charts.js';

export default {
  id: 'step', name: '阶跃响应', group: '分析', need: 'analysis', w: 6, h: 3,
  mount(el, ctx) {
    let channels = [];
    el.innerHTML = `
      <div class="toolbar">
        <select data-k="cmd" title="指令通道" style="min-width:130px"></select>
        <select data-k="fb" title="反馈通道" style="min-width:130px"></select>
        <button class="primary" data-act="run">分析</button>
        <span class="hint" data-k="st"></span>
      </div>
      <canvas class="chart" style="height:calc(100% - 150px)"></canvas>
      <div class="step-res" data-k="res"></div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const cv = el.querySelector('canvas');
    const st = q('st');

    const run = async () => {
      const cmd = q('cmd').value, fb = q('fb').value;
      if (!cmd || !fb) { st.textContent = '先选指令与反馈通道'; return; }
      st.textContent = '分析中…';
      try {
        const d = await ctx.api(
          `/api/analysis/step?cmd_ch=${encodeURIComponent(cmd)}&fb_ch=${encodeURIComponent(fb)}`);
        const waves = d.waves || {};
        const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
        const toPts = (arr) => (arr || [])
          .filter(([t, v]) => Number.isFinite(t) && Number.isFinite(v)).map(([t, v]) => ({ t, v }));
        const cmdPts = toPts(waves[cmd]), fbPts = toPts(waves[fb]);
        // 时间窗取波形自身的起止（服务端时间戳），不按「现在往前 60 s」截：阶跃在更早时也能画出来
        let t0 = Infinity, t1 = -Infinity;
        for (const p of [cmdPts[0], fbPts[0]]) if (p) t0 = Math.min(t0, p.t);
        for (const p of [cmdPts.at(-1), fbPts.at(-1)]) if (p) t1 = Math.max(t1, p.t);
        const range = Number.isFinite(t0) && t1 > t0 ? { tMin: t0, tMax: t1, window: t1 - t0 } : {};
        // 指令与反馈共用量程：超调与稳态误差在图上直接可见
        drawLines(cv, [
          { key: 'cmd', label: '指令', color: css('--dim') || '#586684', data: cmdPts },
          { key: 'fb', label: '反馈', color: css('--cyan') || '#22d3ee', data: fbPts },
        ], { empty: '无波形', shared: true, ...range });
        const steps = d.steps || [];
        const m = d.metrics || d.summary || {};
        const vib = d.vibration;
        let html = '';
        if (!steps.length) {
          html = '<div class="alert info">未检测到阶跃：确认指令通道有方波，且反馈通道跟随</div>';
        } else {
          const s0 = steps[0];
          const g = (k) => (s0[k] !== undefined ? num(s0[k], 3) : '—');
          html += `<div class="metrics" style="grid-template-columns:repeat(4,minmax(0,1fr))">
            <div class="metric"><small>阶跃数</small><b>${steps.length}</b></div>
            <div class="metric"><small>上升时间</small><b>${g('rise_time_s')}<i>s</i></b></div>
            <div class="metric"><small>超调</small><b>${g('overshoot_pct')}<i>%</i></b></div>
            <div class="metric"><small>稳态误差</small><b>${g('steady_error')}</b></div>
          </div>`;
          if (steps.length > 1) {
            html += '<div class="hint" style="margin-top:6px">共 ' + steps.length
              + ' 个阶跃，表中为第 1 个；完整列表见 API 返回</div>';
          }
        }
        if (vib) {
          html += `<div class="alert warn" style="margin-top:8px">
            <b>振动候选 ${num(vib.freq_hz, 1)} Hz</b>
            <span>${esc(vib.hint || '')}</span></div>`;
        }
        q('res').innerHTML = html;
        st.textContent = m.ok === false ? (m.reason || '') : '完成';
      } catch (e) { st.textContent = e.message; }
    };

    (async () => {
      try {
        const d = await ctx.api('/api/analysis/channels?min_len=20');
        channels = d.channels || [];
        const opts = channels.map((c) =>
          `<option value="${esc(c.name)}">${esc(c.name)}（${c.n}）</option>`).join('');
        q('cmd').innerHTML = opts || '<option value="">无通道</option>';
        q('fb').innerHTML = opts || '<option value="">无通道</option>';
        const has = (n) => channels.some((c) => c.name === n);
        if (has('target_roll_deg')) q('cmd').value = 'target_roll_deg';
        if (has('roll_deg')) q('fb').value = 'roll_deg';
        st.textContent = channels.length ? '选指令/反馈通道后点分析' : '样本不足';
      } catch (e) { st.textContent = e.message; }
    })();

    el.addEventListener('click', (ev) => {
      if (ev.target.closest('button[data-act=run]')) run();
    });
    return () => {};
  },
};
