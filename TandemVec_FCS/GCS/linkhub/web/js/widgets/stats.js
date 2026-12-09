// 面板：选区统计（RMS/峰峰值/均值/标准差/峰因素 + 主频与频带）
import { esc, num } from '../core.js';

export default {
  id: 'stats', name: '选区统计', group: '分析', need: 'analysis', w: 6, h: 2,
  mount(el, ctx) {
    let channels = [];
    el.innerHTML = `
      <div class="toolbar">
        <select data-k="ch" style="min-width:150px"></select>
        <input type="text" data-k="t0" placeholder="起点 Unix 秒（留空=全部）" style="max-width:190px">
        <input type="text" data-k="t1" placeholder="终点 Unix 秒" style="max-width:170px">
        <button class="primary" data-act="run">统计</button>
        <span class="hint" data-k="st"></span>
      </div>
      <div class="metrics" style="grid-template-columns:repeat(4,minmax(0,1fr))" data-k="res">
        <div class="hint" style="grid-column:1/-1">选通道后点统计</div>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const st = q('st');

    const run = async () => {
      const ch = q('ch').value;
      if (!ch) { st.textContent = '先选通道'; return; }
      const p = new URLSearchParams({ channel: ch });
      if (q('t0').value) p.set('t0', q('t0').value);
      if (q('t1').value) p.set('t1', q('t1').value);
      st.textContent = '统计中…';
      try {
        const d = await ctx.api(`/api/analysis/stats?${p}`);
        const cell = (label, v, unit = '') =>
          `<div class="metric"><small>${label}</small><b>${v}${unit ? `<i>${unit}</i>` : ''}</b></div>`;
        let html = cell('样本数', d.n ?? '—')
          + cell('时长', num(d.duration_s, 2), 's')
          + cell('RMS', num(d.rms, 4))
          + cell('峰峰值', num(d.peak_to_peak, 4))
          + cell('均值', num(d.mean, 4))
          + cell('标准差', num(d.std, 5))
          + cell('峰因素', num(d.crest_factor, 2))
          + cell('主频', d.main_freq_hz === null || d.main_freq_hz === undefined
            ? '低频主导' : num(d.main_freq_hz, 2), d.main_freq_hz ? 'Hz' : '');
        q('res').innerHTML = html;
        st.textContent = d.main_freq_note || `区间 ${num(d.t0, 1)} – ${num(d.t1, 1)}`;
      } catch (e) { st.textContent = e.message; }
    };

    (async () => {
      try {
        const d = await ctx.api('/api/analysis/channels?min_len=4');
        channels = d.channels || [];
        q('ch').innerHTML = channels.map((c) =>
          `<option value="${esc(c.name)}">${esc(c.name)}（${c.n}）</option>`).join('')
          || '<option value="">无通道</option>';
        st.textContent = channels.length ? `${channels.length} 个通道` : '样本不足';
      } catch (e) { st.textContent = e.message; }
    })();
    el.addEventListener('click', (ev) => {
      if (ev.target.closest('button[data-act=run]')) run();
    });
    return () => {};
  },
};
