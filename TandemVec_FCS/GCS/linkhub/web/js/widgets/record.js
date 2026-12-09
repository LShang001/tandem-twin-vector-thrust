// 面板：记录与回放（CSV 录制、文件列表、上传、tlog/CSV 回放与倍速）
import { esc } from '../core.js';

export default {
  id: 'record', name: '记录与回放', group: '分析', need: 'record', w: 6, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="toolbar">
        <input type="text" data-k="fn" placeholder="文件名（留空=时间戳）" style="max-width:200px">
        <button class="primary" data-act="rec">开始录制</button>
        <button class="ghost" data-act="stop">停止</button>
        <label class="mini" style="cursor:pointer">上传日志
          <input type="file" data-k="up" accept=".csv,.tlog,.bin,.log" hidden></label>
        <span class="hint" data-k="st"></span>
      </div>
      <div class="toolbar">
        <select data-k="spd" style="max-width:130px">
          <option value="0">最快（灌数据）</option>
          <option value="0.5" selected>0.5×</option>
          <option value="1">1×（原始）</option>
          <option value="2">2×</option>
        </select>
        <button class="ghost" data-act="replay">回放所选</button>
        <button class="ghost" data-act="rstop">停止回放</button>
      </div>
      <div class="table-wrap" style="max-height:calc(100% - 96px)">
        <table><thead><tr><th>文件</th><th>大小</th><th>操作</th></tr></thead>
        <tbody data-k="rows"><tr><td colspan="3" class="hint">读取中…</td></tr></tbody></table>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const st = q('st');
    let files = [];

    const refresh = async () => {
      try {
        const d = await ctx.api('/api/record/list');
        files = d.files || [];
        const rec = d.state || {}, rep = d.replay || {};
        st.textContent = (rec.on ? `录制中：${rec.file}` : '未录制')
          + (rep.on ? ` · 回放中 ${rep.speed}×` : '');
        q('rows').innerHTML = files.length ? files.map((f) => {
          const name = typeof f === 'string' ? f : f.name;
          const size = typeof f === 'string' ? '' : `${((f.size || 0) / 1024).toFixed(0)} KB`;
          return `<tr><td class="mono">${esc(name)}</td><td class="mono hint">${size}</td>
            <td><button class="mini" data-play="${esc(name)}">回放</button>
            <a class="mini" href="/download/${encodeURIComponent(name)}" download>下载</a></td></tr>`;
        }).join('') : '<tr><td colspan="3" class="hint">还没有录制文件</td></tr>';
      } catch (e) { st.textContent = e.message; }
    };

    el.addEventListener('click', async (ev) => {
      const play = ev.target.closest('[data-play]');
      if (play) {
        try {
          await ctx.api('/api/record/replay', {
            method: 'POST',
            body: { file: play.dataset.play, speed: Number(q('spd').value) },
          });
          ctx.toast(`开始回放 ${play.dataset.play}`);
          refresh();
        } catch (e) { ctx.toast(e.message, 'err'); }
        return;
      }
      const b = ev.target.closest('button[data-act]');
      if (!b) return;
      const act = b.dataset.act;
      try {
        if (act === 'rec') {
          await ctx.api('/api/record/start', { method: 'POST', body: { file: q('fn').value } });
          ctx.toast('开始录制');
        } else if (act === 'stop') {
          await ctx.api('/api/record/stop', { method: 'POST' });
          ctx.toast('已停止录制');
        } else if (act === 'replay') {
          const first = files[0];
          if (!first) { ctx.toast('没有可回放的文件', 'err'); return; }
          const name = typeof first === 'string' ? first : first.name;
          await ctx.api('/api/record/replay', {
            method: 'POST', body: { file: name, speed: Number(q('spd').value) },
          });
          ctx.toast(`回放 ${name}`);
        } else if (act === 'rstop') {
          await ctx.api('/api/record/replay_stop', { method: 'POST' });
          ctx.toast('已停止回放');
        }
        refresh();
      } catch (e) { ctx.toast(e.message, 'err'); }
    });

    q('up').addEventListener('change', async () => {
      const f = q('up').files[0];
      if (!f) return;
      const fd = new FormData();
      fd.append('file', f);
      st.textContent = '上传中…';
      try {
        const r = await fetch('/api/record/upload', { method: 'POST', body: fd });
        const d = await r.json();
        if (!d.ok) throw new Error(d.error || '上传失败');
        ctx.toast(`已上传 ${d.name}（${(d.bytes / 1024).toFixed(0)} KB）`);
        refresh();
      } catch (e) { st.textContent = e.message; }
    });

    refresh();
    const timer = setInterval(refresh, 3000);
    return () => clearInterval(timer);
  },
};
