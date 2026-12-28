/** @file stats.js @module LinkHub/分析
 * @brief 选区统计面板。 @details 展示均方根、峰峰值、均值、标准差和主频。
 * @frame 采样时间轴 @units 随通道，频率为赫兹 */
import { esc, num, serverNow } from '../core.js';

export default {
  id: 'stats', name: '选区统计', group: '分析', need: 'analysis', w: 6, h: 2,
  mount(el, ctx) {
    let channels = [];
    el.innerHTML = `
      <div class="toolbar">
        <select data-k="ch" style="min-width:150px"></select>
        <select data-k="win" title="统计区间：相对服务端当前时刻">
          <option value="">全部缓冲</option>
          <option value="5">最近 5 s</option><option value="10" selected>最近 10 s</option>
          <option value="30">最近 30 s</option><option value="60">最近 60 s</option>
          <option value="300">最近 5 min</option><option value="custom">自定义…</option>
        </select>
        <input type="text" data-k="t0" placeholder="起点：秒前 或 HH:MM:SS" style="max-width:170px" hidden>
        <input type="text" data-k="t1" placeholder="终点：秒前 或 HH:MM:SS（空=现在）" style="max-width:200px" hidden>
        <button class="primary" data-act="run">统计</button>
        <span class="hint" data-k="st"></span>
      </div>
      <div class="metrics" style="grid-template-columns:repeat(4,minmax(0,1fr))" data-k="res">
        <div class="hint" style="grid-column:1/-1">选通道后点统计</div>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const st = q('st');

    // 时刻输入解析为服务端 Unix 秒：纯数字 = 多少秒前；HH:MM[:SS] = 今天该时刻（本地时区）；
    // 大于 1e9 的数字按 Unix 秒原样使用（兼容旧用法）。无法解析返回 NaN。
    const parseT = (s, now) => {
      s = String(s || '').trim();
      if (!s) return null;
      if (/^\d+(\.\d+)?$/.test(s)) { const v = Number(s); return v > 1e9 ? v : now - v; }
      const m = s.match(/^(\d{1,2}):(\d{2})(?::(\d{2}(?:\.\d+)?))?$/);
      if (!m) return NaN;
      const d = new Date(now * 1000);
      d.setHours(Number(m[1]), Number(m[2]), 0, 0);
      return d.getTime() / 1000 + Number(m[3] || 0);
    };
    q('win').addEventListener('change', () => {
      const custom = q('win').value === 'custom';
      q('t0').hidden = !custom; q('t1').hidden = !custom;
    });
    const run = async () => {
      const ch = q('ch').value;
      if (!ch) { st.textContent = '先选通道'; return; }
      const p = new URLSearchParams({ channel: ch });
      const replay = ctx.state.status?.replay?.on;
      const now = replay ? ctx.state.tele?.replay?.t_ms / 1000 : serverNow();
      if (!Number.isFinite(now)) { st.textContent = '等待读取日志时标'; return; }
      const win = q('win').value;
      if (win === 'custom') {
        const t0 = parseT(q('t0').value, now), t1 = parseT(q('t1').value, now);
        if (Number.isNaN(t0) || Number.isNaN(t1)) { st.textContent = '时刻格式：秒前（如 30）或 HH:MM:SS'; return; }
        if (t0 !== null) p.set('t0', t0.toFixed(3));
        if (t1 !== null) p.set('t1', t1.toFixed(3));
        if (t0 !== null && t1 !== null && t1 <= t0) { st.textContent = '终点须晚于起点'; return; }
      } else if (win) {
        p.set('t0', (now - Number(win)).toFixed(3));
        p.set('t1', now.toFixed(3));
      }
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
        const clock = (t) => Number.isFinite(t) ? (replay ? t.toFixed(3) + ' s' : new Date(t * 1000).toLocaleTimeString()) : '—';
        st.textContent = d.main_freq_note || `区间 ${clock(d.t0)} – ${clock(d.t1)}`;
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
