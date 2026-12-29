/** @file widgets/params.js @module LinkHub/配置
 * @brief 参数读写面板。 @details 展示分组、搜索、取值范围和读回结果。
 * @frame N/A @units 随参数定义 */
import { esc, askConfirm } from '../core.js';

export default {
  id: 'params', name: '参数读写', group: '配置', need: 'params', w: 12, h: 4,
  mount(el, ctx) {
    let list = [];
    const values = {};
    // 输入框里还没写入的草稿：表格重建时按参数 ID 回填，避免其他行的输入被冲掉
    const drafts = {};
    el.innerHTML = `
      <div class="toolbar">
        <input type="text" data-k="q" placeholder="搜索参数名或分组，如 att_roll / gps / 姿态">
        <select data-k="grp"><option value="">全部分组</option></select>
        <button data-act="scan40">读前 40 项</button>
        <button data-act="scanall">读全部</button>
        <button class="ghost" data-act="restore">恢复默认</button>
        <button class="ghost" data-act="save">保存到 Flash</button>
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
      // 保留当前焦点所在输入框，重建后恢复焦点与光标，读回时不打断正在输入的值
      const focused = el.querySelector('input[data-pid]:focus')?.dataset.pid;
      q('rows').innerHTML = rows.slice(0, 400).map((p) => {
        const v = values[p.id];
        const pid = esc(p.id);
        const draft = drafts[p.id] ?? (v === undefined ? '' : v);
        return `<tr class="prow" data-id="${pid}">
          <td class="mono">${pid}</td>
          <td class="mono">${esc(p.name)}</td>
          <td class="hint">${esc(p.group || '')}</td>
          <td class="mono">${esc(fmt(v))}</td>
          <td class="mono hint">${esc(rangeText(p))}</td>
          <td><input type="number" step="any" value="${esc(draft)}" data-pid="${pid}" aria-label="${esc(p.name)} 新值">
            <button data-set="${pid}" ${metaReadonly(p) ? 'disabled title="积分使能由运行期按模式自动接管，只读"' : ''}>写</button>
            <button class="ghost" data-get="${pid}" title="从飞控读回当前值">读</button></td></tr>`;
      }).join('');
      if (focused !== undefined) el.querySelector(`input[data-pid="${CSS.escape(focused)}"]`)?.focus();
    };
    // 包线可能以字符串下发，统一转数字；null 或空串视为无包线
    const bound = (x) => (x === null || x === undefined || x === '' ? NaN : Number(x));
    const hasRange = (p) => Number.isFinite(bound(p.min)) && Number.isFinite(bound(p.max));
    const metaReadonly = (p) => p.name.endsWith('.enabled');
    const rangeText = (p) => (hasRange(p) ? `[${p.min}, ${p.max}]` : '—');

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
        else if (act === 'scanall') {
          // 条数以服务端参数表为准，不写死固件参数个数
          if (!list.length) { st.textContent = '参数表尚未载入，无法确定总数'; return; }
          await scan(0, list.length);
        } else if (act === 'restore') {
          if (!await askConfirm('恢复出厂默认参数？当前 RAM 里的参数会被覆盖。',
            { okText: '恢复默认', danger: true })) return;
          try {
            st.textContent = '正在恢复默认并读回…';
            const d = await ctx.api('/api/params/restore', { method: 'POST' });
            (d.sampled || []).forEach((x) => { values[x.id] = x.value; });
            render();
            st.textContent = '已在 RAM 恢复默认（未写 Flash）';
            ctx.toast(d.note || '已恢复默认（RAM）');
          }
          catch (e) { ctx.toast(e.message, 'err'); }
        } else if (act === 'save') {
          if (!await askConfirm('将当前 RAM 参数写入飞控内部 Flash（bank2 扇区 0）？保存期间会短暂暂停遥测并擦写 Flash（约 1–4 秒），必须保持上锁和断动力。',
            { okText: '写入 Flash', title: '保存参数到 Flash' })) return;
          try {
            st.textContent = '正在写入内部 Flash 并做读回校验（约 1–4 秒）…';
            const d = await ctx.api('/api/params/save', { method: 'POST', signal: AbortSignal.timeout(20000) });
            st.textContent = d.persisted ? '已写入 Flash 并校验通过' : (d.reason || '未确认持久化');
            ctx.toast(d.note || d.reason || (d.persisted ? '已持久化' : '未持久化'), d.persisted ? 'ok' : 'err');
          } catch (e) { ctx.toast(e.message, 'err'); }
        }
        return;
      }
      const setBtn = ev.target.closest('button[data-set]');
      if (setBtn) {
        const pid = Number(setBtn.dataset.set);
        const input = el.querySelector(`input[data-pid="${pid}"]`);
        const meta = list.find((p) => Number(p.id) === pid) || { name: String(pid) };
        // 写入前校验：空值、非有限值和包线外的值一律不发给飞控
        const raw = (input?.value ?? '').trim();
        const value = Number(raw);
        if (!raw || !Number.isFinite(value)) {
          ctx.toast(`「${meta.name}」请输入有效数字`, 'err');
          input?.focus();
          return;
        }
        if (hasRange(meta) && (value < bound(meta.min) || value > bound(meta.max))) {
          ctx.toast(`「${meta.name}」超出包线 ${rangeText(meta)}，未写入`, 'err');
          input?.focus();
          return;
        }
        if (meta.is_float === false && !Number.isInteger(value)) {
          ctx.toast(`「${meta.name}」是整数参数，不能输入小数`, 'err');
          return;
        }
        const old = values[pid];
        const ok = await askConfirm(
          `写入参数「${meta.name}」：${old === undefined ? '（未读）' : fmt(old)} → ${value}。写入后下一拍生效。`,
          { okText: '写入', title: '确认写入参数' });
        if (!ok) return;
        setBtn.disabled = true;
        try {
          const d = await ctx.api(`/api/param/${pid}`, { method: 'POST', body: { value } });
          if (d.value !== undefined && d.value !== null) values[pid] = d.value;
          if (d.ok) delete drafts[pid];
          render();
          if (d.ok && d.verified) ctx.toast(`参数 ${d.name} = ${d.value}（已写入 RAM 并独立读回确认）`);
          else {
            st.textContent = d.reason || '参数未确认生效';
            ctx.toast(d.reason || '参数写入未通过读回校验', 'err');
          }
        } catch (e) { ctx.toast('写入失败：' + e.message, 'err'); }
        finally { setBtn.disabled = false; }
        return;
      }
      // 单行读回只走「读」按钮，点击表格空白处不再触发飞控通信
      const getBtn = ev.target.closest('button[data-get]');
      if (!getBtn) return;
      getBtn.disabled = true;
      try {
        const d = await ctx.api(`/api/param/${Number(getBtn.dataset.get)}`);
        values[d.id] = d.value;
        render();
      } catch (e) { ctx.toast('读取失败：' + e.message, 'err'); }
      finally { getBtn.disabled = false; }
    });
    el.addEventListener('input', (ev) => {
      const input = ev.target.closest('input[data-pid]');
      if (input) drafts[input.dataset.pid] = input.value;
    });
    return () => {};
  },
};
