// 面板：阶跃响应分析（上升时间/超调/稳态误差 + 振动诊断）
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
        drawLines(cv, [
          { key: 'cmd', color: css('--dim') || '#586684',
            data: (waves[cmd] || []).map(([t, v]) => ({ t, v })) },
          { key: 'fb', color: css('--cyan') || '#22d3ee',
            data: (waves[fb] || []).map(([t, v]) => ({ t, v })) },
        ], { empty: '无波形' });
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
