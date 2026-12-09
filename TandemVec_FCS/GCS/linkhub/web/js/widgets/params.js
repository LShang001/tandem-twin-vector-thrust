// 面板：参数读写（分组树 + 搜索 + 包线显示 + 写后读回）
import { esc, num } from '../core.js';

export default {
  id: 'params', name: '参数读写', group: '配置', need: 'params', w: 12, h: 4,
  mount(el, ctx) {
    let list = [];
    const values = {};
    el.innerHTML = `
      <div class="toolbar">
        <input type="text" data-k="q" placeholder="搜索参数名或分组，如 att_roll / gps / 姿态">
        <select data-k="grp"><option value="">全部分组</option></select>
        <button data-act="scan40">读前 40 项</button>
        <button data-act="scanall">读全部</button>
        <button class="ghost" data-act="restore">恢复默认</button>
        <button class="ghost" data-act="save">保存请求</button>
        <span class="hint" data-k="st"></span>
      </div>
      <div class="table-wrap" style="max-height:calc(100% - 52px)">
        <table><thead><tr>
          <th>ID</th><th>名称</th><th>分组</th><th>值</th><th>包线</th><th>写入</th>
        </tr></thead><tbody data-k="rows">
          <tr><td colspan="6" class="hint">点「读前 40 项」或「读全部」载入参数值</td></tr>
        </tbody></table>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const st = q('st');

    const fmt = (v) => (v === undefined ? '—' : (Number.isFinite(v) ? v.toFixed(4) : String(v)));
    const render = () => {
      const kw = (q('q').value || '').trim().toLowerCase();
      const grp = q('grp').value;
      const rows = list.filter((p) =>
        (!grp || p.group === grp)
        && (!kw || p.name.toLowerCase().includes(kw) || (p.group || '').toLowerCase().includes(kw)));
      if (!rows.length) {
        q('rows').innerHTML = '<tr><td colspan="6" class="hint">无匹配参数</td></tr>';
        return;
      }
      q('rows').innerHTML = rows.slice(0, 400).map((p) => {
        const v = values[p.id];
        const range = (p.min !== null && p.min !== undefined && p.max !== null && p.max !== undefined)
          ? `[${p.min}, ${p.max}]` : '—';
        return `<tr class="prow" data-id="${p.id}">
          <td class="mono">${p.id}</td>
          <td class="mono">${esc(p.name)}</td>
          <td class="hint">${esc(p.group || '')}</td>
          <td class="mono">${fmt(v)}</td>
          <td class="mono hint">${esc(range)}</td>
          <td><input type="number" step="any" value="${v === undefined ? '' : v}" data-pid="${p.id}">
            <button data-set="${p.id}">写</button></td></tr>`;
      }).join('');
    };

    const scan = async (start, end) => {
      st.textContent = '读取中…';
      try {
        const d = await ctx.api(`/api/params/scan?start=${start}&end=${end}`);
        (d.params || []).forEach((p) => { values[p.id] = p.value; });
        st.textContent = `已读 ${d.read}/${d.requested}`;
        render();
      } catch (e) { st.textContent = '读取失败：' + e.message; }
    };

    (async () => {
      try {
        const d = await ctx.api('/api/params');
        list = d.params || [];
        const groups = d.groups || [...new Set(list.map((p) => p.group).filter(Boolean))];
        q('grp').innerHTML = '<option value="">全部分组</option>'
          + groups.map((g) => `<option value="${esc(g)}">${esc(g)}</option>`).join('');
        st.textContent = `共 ${list.length} 项参数`;
        render();
      } catch (e) { st.textContent = '参数表读取失败：' + e.message; }
    })();

    q('q').addEventListener('input', render);
    q('grp').addEventListener('change', render);
    el.addEventListener('click', async (ev) => {
      const b = ev.target.closest('button[data-act]');
      if (b) {
        const act = b.dataset.act;
        if (act === 'scan40') await scan(0, 40);
        else if (act === 'scanall') await scan(0, list.length || 193);
        else if (act === 'restore') {
          if (!confirm('恢复出厂默认参数？当前 RAM 里的参数会被覆盖。')) return;
          try { await ctx.api('/api/params/restore', { method: 'POST' }); ctx.toast('已发恢复默认请求'); }
          catch (e) { ctx.toast(e.message, 'err'); }
        } else if (act === 'save') {
          try {
            const d = await ctx.api('/api/params/save', { method: 'POST' });
            ctx.toast(d.note || '已发送');
          } catch (e) { ctx.toast(e.message, 'err'); }
        }
        return;
      }
      const setBtn = ev.target.closest('button[data-set]');
      if (setBtn) {
        const pid = Number(setBtn.dataset.set);
        const input = el.querySelector(`input[data-pid="${pid}"]`);
        setBtn.disabled = true;
        try {
          const d = await ctx.api(`/api/param/${pid}`, {
            method: 'POST', body: { value: Number(input.value) },
          });
          values[pid] = d.value;
          render();
          ctx.toast(`参数 ${d.name} = ${d.value}（已读回确认）`);
        } catch (e) { ctx.toast('写入失败：' + e.message, 'err'); }
        finally { setBtn.disabled = false; }
        return;
      }
      const row = ev.target.closest('tr[data-id]');
      if (!row || ev.target.tagName === 'INPUT') return;
      try {
        const d = await ctx.api(`/api/param/${row.dataset.id}`);
        values[d.id] = d.value;
        render();
      } catch (e) { ctx.toast('读取失败：' + e.message, 'err'); }
    });
    return () => {};
  },
};
