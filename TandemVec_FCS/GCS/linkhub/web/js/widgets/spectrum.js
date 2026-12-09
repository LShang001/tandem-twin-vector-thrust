// 面板：频谱分析（单通道 / 多通道共模对比）
import { esc, num } from '../core.js';
import { drawSpectrum } from '../charts.js';

export default {
  id: 'spectrum', name: '频谱分析', group: '分析', need: 'analysis', w: 6, h: 3,
  mount(el, ctx) {
    let channels = [];
    el.innerHTML = `
      <div class="toolbar">
        <select data-k="ch" style="min-width:150px"></select>
        <select data-k="nper">
          <option value="128">窗长 128</option><option value="256" selected>窗长 256</option>
          <option value="512">窗长 512</option><option value="1024">窗长 1024</option>
        </select>
        <button class="primary" data-act="run">计算</button>
        <button class="ghost" data-act="multi">多通道共模对比</button>
        <span class="hint" data-k="st"></span>
      </div>
      <canvas class="chart" style="height:calc(100% - 88px)"></canvas>
      <div class="kv-row" data-k="info" style="margin-top:6px"></div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const cv = el.querySelector('canvas');
    const st = q('st');

    const info = (d) => {
      const b = d.bands || {};
      q('info').innerHTML = `
        <div class="kv"><span>采样率</span><b>${num(d.fs, 2)} Hz</b></div>
        <div class="kv"><span>分辨率</span><b>${num(d.resolution_hz, 3)} Hz</b></div>
        <div class="kv"><span>&lt;1 Hz 能量</span><b>${num(b.low_lt1hz_pct, 1)}%</b></div>
        <div class="kv"><span>1–10 Hz</span><b>${num(b.mid_1_10hz_pct, 1)}%</b></div>
        <div class="kv"><span>&gt;10 Hz</span><b>${num(b.high_gt10hz_pct, 1)}%</b></div>`;
    };

    const run = async () => {
      const ch = q('ch').value;
      if (!ch) { st.textContent = '先选通道'; return; }
      st.textContent = '计算中…';
      try {
        const d = await ctx.api(
          `/api/analysis/spectrum?channel=${encodeURIComponent(ch)}&nperseg=${q('nper').value}`);
        drawSpectrum(cv, d, { peaks: d.peaks || [] });
        info(d);
        st.textContent = `${ch}：${d.n || ''} 点`;
      } catch (e) { st.textContent = e.message; }
    };

    const multi = async () => {
      const picks = channels.slice(0, 4).map((c) => c.name);
      if (picks.length < 2) { st.textContent = '通道不足'; return; }
      st.textContent = '多通道计算中…';
      try {
        const d = await ctx.api(
          `/api/analysis/spectrum_multi?channels=${encodeURIComponent(picks.join(','))}`
          + `&nperseg=${q('nper').value}`);
        const names = Object.keys(d.channels || d.series || {});
        const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
        const colors = ['--cyan', '--ok', '--warn', '--bad'].map((c) => css(c));
        // 多通道叠加：逐条画（drawSpectrum 只吃单条，这里手动叠加）
        const dpr = window.devicePixelRatio || 1;
        const w = cv.clientWidth, h = cv.clientHeight;
        cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
        const c = cv.getContext('2d');
        c.setTransform(dpr, 0, 0, dpr, 0, 0);
        c.clearRect(0, 0, w, h);
        const list = d.channels || d.series || {};
        const fr = (Object.values(list)[0] || {}).freqs || [];
        if (!fr.length) { st.textContent = '无数据'; return; }
        const fMax = fr[fr.length - 1];
        const pMax = Math.max(...Object.values(list).flatMap((s) => s.psd || [1]), 1);
        Object.entries(list).forEach(([name, s], i) => {
          c.beginPath();
          (s.freqs || []).forEach((f, k) => {
            const x = f / fMax * w, y = h - ((s.psd || [])[k] / pMax) * (h - 8);
            k ? c.lineTo(x, y) : c.moveTo(x, y);
          });
          c.strokeStyle = colors[i % colors.length]; c.lineWidth = 1.6;
          c.stroke();
        });
        st.textContent = `共模对比：${names.join(' / ')}`;
        q('info').innerHTML = `<div class="hint">多通道叠加：三条曲线在同一频率出现峰 = 共模（结构/供电问题）；
          只在单条出现 = 该轴特有</div>`;
      } catch (e) { st.textContent = e.message; }
    };

    (async () => {
      try {
        const d = await ctx.api('/api/analysis/channels?min_len=64');
        channels = d.channels || [];
        q('ch').innerHTML = channels.map((c) =>
          `<option value="${esc(c.name)}">${esc(c.name)}（${c.n}）</option>`).join('')
          || '<option value="">无通道</option>';
        st.textContent = channels.length ? `${channels.length} 个通道可用` : '样本不足，等数据积累';
      } catch (e) { st.textContent = e.message; }
    })();

    el.addEventListener('click', (ev) => {
      const b = ev.target.closest('button[data-act]');
      if (!b) return;
      if (b.dataset.act === 'run') run();
      else if (b.dataset.act === 'multi') multi();
    });
    const onResize = () => {};
    window.addEventListener('resize', onResize);
    return () => window.removeEventListener('resize', onResize);
  },
};
