/** @file widgets/record.js @module LinkHub/记录
 * @brief 录制和回放面板。 @details 按架次读取板载日志，上传并回放 CSV、ULog 和 tlog。
 * @frame 随记录 @units 回放速度为倍率 */
import { esc, put, authHeaders, openPairDialog, openExternal } from '../core.js';

export default {
  id: 'record', name: '记录与回放', group: '分析', need: 'record', w: 6, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="toolbar">
        <input type="text" data-k="fn" placeholder="文件名（留空=时间戳）" style="max-width:200px" aria-label="录制文件名">
        <button class="primary" data-act="rec">开始录制</button>
        <button class="ghost" data-act="stop">停止</button>
        <label class="mini" style="cursor:pointer">上传日志
          <input type="file" data-k="up" accept=".ulg,.csv,.tlog,.bin,.log" hidden></label>
        <button class="ghost" data-act="board">板载日志</button>
        <span class="hint" data-k="st"></span>
      </div>
      <div class="toolbar">
        <select data-k="spd" style="max-width:130px" aria-label="回放倍速">
          <option value="0">最快（灌数据）</option>
          <option value="0.5" selected>0.5×</option>
          <option value="1">1×（原始）</option>
          <option value="2">2×</option>
        </select>
        <button class="ghost" data-act="replay">回放所选</button>
        <button class="ghost" data-act="rstop">停止回放</button>
        <button class="ghost" data-act="quality" title="检查选中 ULog 的完整性、时标与缺帧">日志质量</button>
        <button class="ghost" data-act="pi" hidden>交给天枢分析</button>
      </div>
      <div class="toolbar rec-review">
        <input type="search" data-k="filter" aria-label="筛选记录" placeholder="筛选文件名">
        <select data-k="against" aria-label="对照记录 B"></select>
        <button class="ghost" data-k="review" disabled title="独立查看选中的 CSV，不改变当前录制或回放">空间复盘</button>
      </div>
      <div class="table-wrap rec-list">
        <table><thead><tr><th scope="col"><span class="sr-only">选择</span></th><th>文件</th><th>大小</th><th>操作</th></tr></thead>
        <tbody data-k="rows"><tr><td colspan="4" class="hint">读取中…</td></tr></tbody></table>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const st = q('st');
    el.querySelector('[data-act=pi]').hidden=!ctx.state.modules.includes('agent');
    let files = [];
    let selected = '';       // 当前选中的文件名；默认最新一份
    let loading = false;
    let alive = true;
    const nameOf = (f) => (typeof f === 'string' ? f : f.name);
    let active = '';
    const eligible = name => /\.csv$/i.test(name) && name.toLowerCase() !== active;
    function updateActions() {
      const other = q('against').value;
      const choices = files.map(nameOf).filter(n => eligible(n) && n !== selected);
      put(q('against'), '<option value="">不对比</option>' + choices.map(n =>
        `<option value="${esc(n)}">B · ${esc(n)}</option>`).join(''));
      q('against').value = choices.includes(other) ? other : '';
      q('review').disabled = !eligible(selected);
      q('against').disabled = q('review').disabled || !choices.length;
      q('review').textContent = q('against').value ? '双记录复盘' : '空间复盘';
    }
    function renderFiles() {
      const filter = q('filter').value.trim().toLowerCase();
      const shown = files.filter(f => nameOf(f).toLowerCase().includes(filter));
      if (!shown.some(f => nameOf(f) === selected)) {
        selected = nameOf(shown.find(f => eligible(nameOf(f))) ?? shown[0] ?? '');
      }
      put(q('rows'), shown.length ? shown.map(f => {
        const name = nameOf(f), writing = name.toLowerCase() === active;
        const size = typeof f === 'string' ? '' : `${((f.size || 0) / 1024).toFixed(0)} KB`;
        return `<tr><td><input type="radio" name="rec-pick" value="${esc(name)}" ${name === selected ? 'checked' : ''}
            aria-label="选择 ${esc(name)}"></td>
          <td class="mono">${esc(name)}${writing ? ' · 录制中' : ''}</td><td class="mono hint">${esc(size)}</td>
          <td><button class="mini" data-play="${esc(name)}">回放</button>
          <a class="mini" href="/download/${encodeURIComponent(name)}" download>下载</a></td></tr>`;
      }).join('') : `<tr><td colspan="4" class="hint">${filter ? '没有匹配的记录' : '还没有录制文件'}</td></tr>`);
      updateActions();
    }
    q('filter').addEventListener('input', renderFiles);
    q('against').addEventListener('change', updateActions);
    q('review').addEventListener('click', () => {
      if (!eligible(selected)) return;
      const args = new URLSearchParams({a:selected});
      if (q('against').value) args.set('b', q('against').value);
      openExternal(new URL('/review.html#' + args, location.href).href);
    });

    const refresh = async () => {
      // 上一次请求未返回时跳过，慢链路上不叠加并发
      if (loading || !alive) return;
      loading = true;
      try {
        const d = await ctx.api('/api/record/list');
        if (!alive) return;
        files = d.files || [];
        const rec = d.state || {}, rep = d.replay || {};
        active = rec.on ? String(rec.file ?? '').split(/[\\/]/).at(-1).toLowerCase() : '';
        st.textContent = (rec.on ? `录制中：${rec.file}` : '未录制')
          + (rep.finished ? ' · 回放结束，可查看分析' : rep.on ? ` · 回放中 ${rep.speed}×` : '');
        renderFiles();
      } catch (e) { if (alive) st.textContent = e.message; }
      finally { loading = false; }
    };
    const replay = async (name) => {
      const result = await ctx.api('/api/record/replay', {
        method: 'POST', body: { file: name, speed: Number(q('spd').value) },
      });
      ctx.toast(result.complete === 0 ? '回放部分记录，存在缺帧或未收尾' : `开始回放 ${name}`);
    };

    el.addEventListener('change', (ev) => {
      const pick = ev.target.closest('input[name="rec-pick"]');
      if (pick) { selected = pick.value; updateActions(); }
    });
    el.addEventListener('click', async (ev) => {
      const play = ev.target.closest('[data-play]');
      if (play) {
        try { await replay(play.dataset.play); refresh(); }
        catch (e) { ctx.toast(e.message, 'err'); }
        return;
      }
      const b = ev.target.closest('button[data-act]');
      if (!b) return;
      const act = b.dataset.act;
      try {
        if (act === 'pi') {
          if (!selected) { ctx.toast('请先选择一份记录','err');return; }
          const { askPi } = await import('../assistant/launch.js');
          askPi('分析记录 A 的采样质量、姿态与原始输出。区分可确认的问题与需要复测的现象。',[selected],['records','analysis']);
          return;
        }
        if (act === 'quality') {
          if (!/\.ulg$/i.test(selected)) { ctx.toast('请先选择 .ulg 文件', 'err'); return; }
          const { openLogQuality } = await import('./log-quality.js');
          if (alive) openLogQuality(ctx, selected);
          return;
        }
        if (act === 'board') {
          const { openBoardLogs } = await import('./board-logs.js');
          if (alive) openBoardLogs(ctx, refresh, replay);
          return;
        } else if (act === 'rec') {
          await ctx.api('/api/record/start', { method: 'POST', body: { file: q('fn').value } });
          ctx.toast('开始录制');
        } else if (act === 'stop') {
          await ctx.api('/api/record/stop', { method: 'POST' });
          ctx.toast('已停止录制');
        } else if (act === 'replay') {
          if (!selected) { ctx.toast('没有可回放的文件', 'err'); return; }
          await replay(selected);
        } else if (act === 'rstop') {
          await ctx.api('/api/record/replay_stop', { method: 'POST' });
          ctx.toast('已停止回放');
        }
        refresh();
      } catch (e) { ctx.toast(e.message, 'err'); }
    });

    q('up').addEventListener('change', async () => {
      const input = q('up');
      const f = input.files[0];
      if (!f) return;
      const fd = new FormData();
      fd.append('file', f);
      st.textContent = '上传中…';
      try {
        // 上传不走 api()（FormData 不能 JSON 序列化），需手动带上配对码头
        const r = await fetch('/api/record/upload', { method: 'POST', body: fd, headers: authHeaders() });
        let d = {};
        try { d = await r.json(); } catch (e) { /* 非 JSON 响应 */ }
        if (r.status === 403 && d.need_code) {
          ctx.toast('上传需要配对码', 'err', { label: '填写', fn: () => openPairDialog() });
          throw new Error(d.error || '需要配对码');
        }
        if (!r.ok || !d.ok) throw new Error(d.error || d.detail || `上传失败（HTTP ${r.status}）`);
        ctx.toast(d.complete === false ? '已恢复部分板载日志，存在缺帧或未收尾' : `已上传 ${d.name}（${(d.bytes / 1024).toFixed(0)} KB）`);
        q('filter').value = '';
        selected = d.name || selected;
        refresh();
      } catch (e) {
        st.textContent = e.message;
      } finally {
        // 清空选择：失败后再选同一个文件也能重新触发 change
        input.value = '';
      }
    });

    refresh();
    const timer = setInterval(refresh, 3000);
    return () => { alive = false; clearInterval(timer); };
  },
};
