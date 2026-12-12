/** @file spectrum.js @module LinkHub/分析
 * @brief 频谱分析面板。 @details 绘制单通道频谱或多通道对比结果。
 * @frame 频率轴 @units 赫兹 */
import { esc, num } from '../core.js';
import { drawSpectrum } from '../charts.js';

export default {
  id: 'spectrum', name: '频谱分析', group: '分析', need: 'analysis', w: 6, h: 3,
  mount(el, ctx) {
    let channels = [];
    let lastSpec = null, lastOpts = {};   // 最后一次结果：尺寸变化时重绘用
    el.innerHTML = `
      <div class="toolbar">
        <select data-k="ch" style="min-width:150px"></select>
        <select data-k="nper">
          <option value="128">窗长 128</option><option value="256" selected>窗长 256</option>
          <option value="512">窗长 512</option><option value="1024">窗长 1024</option>
        </select>
        <button class="primary" data-act="run">计算</button>
        <select data-k="multi" multiple size="1" title="按住 Ctrl 多选 2–4 个通道做共模对比" style="min-width:150px;max-height:28px"></select>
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
        lastSpec = d; lastOpts = { peaks: d.peaks || [], label: ch };
        drawSpectrum(cv, lastSpec, lastOpts);
        info(d);
        st.textContent = `${ch}：${d.n || ''} 点`;
      } catch (e) { st.textContent = e.message; }
    };

    // 多通道：用户在多选框里选 2–4 个通道；未多选时取「单通道」下拉的当前通道 + 同组（同前缀）通道
    const pickMulti = () => {
      const sel = [...q('multi').selectedOptions].map((o) => o.value).filter(Boolean);
      if (sel.length >= 2) return sel.slice(0, 4);
      const cur = q('ch').value;
      if (!cur) return [];
      const stem = cur.replace(/_[xyz]_/, '_?_');
      const same = channels.map((c) => c.name).filter((n) => n !== cur && n.replace(/_[xyz]_/, '_?_') === stem);
      return [cur, ...same].slice(0, 4);
    };
    const multi = async () => {
      const picks = pickMulti();
      if (picks.length < 2) { st.textContent = '请在多选框里选 2–4 个通道（Ctrl+单击）'; return; }
      st.textContent = '多通道计算中…';
      try {
        const d = await ctx.api(
          `/api/analysis/spectrum_multi?channels=${encodeURIComponent(picks.join(','))}`
          + `&nperseg=${q('nper').value}`);
        const list = d.channels || d.series || {};
        const series = Object.entries(list).map(([name, s]) => ({ name, freqs: s.freqs || [], psd: s.psd || [] }));
        if (!series.some((s) => s.freqs.length >= 2)) { st.textContent = '无数据'; drawSpectrum(cv, { series: [] }); return; }
        // 叠加画 dB 谱 + 图例（drawSpectrum 多条模式）
        lastSpec = { series }; lastOpts = {};
        drawSpectrum(cv, lastSpec, lastOpts);
        st.textContent = `共模对比：${series.map((s) => s.name).join(' / ')}`;
        q('info').innerHTML = `<div class="hint">多条曲线在同一频率出现峰 = 共模（结构/供电问题）；
          只在单条出现 = 该通道特有。纵轴为相对最高峰的 dB。</div>`;
      } catch (e) { st.textContent = e.message; }
    };

    (async () => {
      try {
        const d = await ctx.api('/api/analysis/channels?min_len=64');
        channels = d.channels || [];
        const opts = channels.map((c) =>
          `<option value="${esc(c.name)}">${esc(c.name)}（${c.n}）</option>`).join('');
        q('ch').innerHTML = opts || '<option value="">无通道</option>';
        q('multi').innerHTML = opts;
        st.textContent = channels.length ? `${channels.length} 个通道可用` : '样本不足，等数据积累';
      } catch (e) { st.textContent = e.message; }
    })();

    el.addEventListener('click', (ev) => {
      const b = ev.target.closest('button[data-act]');
      if (!b) return;
      if (b.dataset.act === 'run') run();
      else if (b.dataset.act === 'multi') multi();
    });
    // 面板尺寸变化时用最后一次结果重绘（不重新请求）
    const ro = new ResizeObserver(() => { if (lastSpec) drawSpectrum(cv, lastSpec, lastOpts); });
    ro.observe(cv);
    return () => ro.disconnect();
  },
};
