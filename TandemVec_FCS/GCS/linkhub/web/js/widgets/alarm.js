/** @file alarm.js @module LinkHub/事件
 * @brief 展示活动告警。 @details 将最近事件与按需查询的历史记录分开显示。
 * @frame N/A @units 条 */
// WebSocket 每拍只带最近 50 条事件和 events_total 总数；完整历史按需走 GET /api/alarms。
import { esc, put, setText, hasLiveStatus, setStale } from '../core.js';

export default {
  id: 'alarm', name: '报警', group: '监控', need: 'alarm', w: 3, h: 2,
  mount(el, ctx) {
    el.innerHTML = `
      <div data-k="active"></div>
      <div class="toolbar" style="margin:8px 0">
        <span class="hint" data-k="n">暂无事件</span>
        <div class="spacer"></div>
        <button class="ghost" data-act="all" aria-pressed="false">完整历史</button>
        <button class="ghost" data-act="clear">清空事件</button>
      </div>
      <div class="table-wrap" style="max-height:calc(100% - 110px)">
        <table><thead><tr><th>时间</th><th>级别</th><th>内容</th></tr></thead>
        <tbody data-k="rows"></tbody></table>
      </div>`;
    const active = el.querySelector('[data-k=active]');
    const rows = el.querySelector('[data-k=rows]');
    const n = el.querySelector('[data-k=n]');
    const allBtn = el.querySelector('[data-act=all]');
    const fmt = (ts) => new Date((ts || 0) * 1000).toLocaleTimeString();
    // full：完整历史模式下显示 /api/alarms 拉到的全部事件，并在事件总数变化时重新拉取
    let full = null;
    let fullTotal = -1;
    let requestedTotal = -1;
    let loading = false;
    let alive = true;

    const rowsHtml = (events) => events.map((e) => `<tr>
        <td class="mono">${esc(fmt(e.ts))}</td>
        <td>${e.level === 'crit' ? '严重' : '警告'}</td>
        <td>${esc(e.title || e.key || '')} ${esc(e.detail || '')}</td></tr>`).join('')
      || '<tr><td colspan="3" class="hint">暂无事件</td></tr>';
    const totalOf = (a) => (Number.isFinite(a?.events_total) ? a.events_total : (a?.events || []).length);

    const loadFull = async () => {
      if (loading) return;
      loading = true;
      try {
        const d = await ctx.api('/api/alarms');
        if (!alive || full === null) return;
        full = d.events || [];
        fullTotal = totalOf(d);
        render();
      } catch (e) { if (alive) ctx.toast('报警历史读取失败：' + e.message, 'err'); }
      finally { loading = false; }
    };

    const render = () => {
      setStale(el, !hasLiveStatus());
      const a = ctx.state.alarms;
      if (!a) { put(active, '<div class="hint">报警模块未启用</div>'); return; }
      const act = a.active || [];
      put(active, act.length
        ? act.map((x) => `<div class="alert ${x.level === 'crit' ? 'bad' : 'warn'}"
            style="margin-bottom:6px"><b>${esc(x.title || x.key)}</b>
            <span>${esc(x.note || '')}</span></div>`).join('')
        : '<div class="alert ok">无活动告警</div>');
      const total = totalOf(a);
      const recent = a.events || [];
      if (full !== null) {
        // 有新事件就补拉一次；按「已为哪个总数请求过」去重，两边计数口径不一致时也不会每拍都请求
        if (total !== fullTotal && total !== requestedTotal) { requestedTotal = total; loadFull(); }
        setText(n, `事件 ${total} 条 · 显示全部`);
        put(rows, rowsHtml(full.slice().reverse()));
        return;
      }
      setText(n, total
        ? (total > recent.length ? `事件 ${total} 条 · 显示最近 ${recent.length} 条` : `事件 ${total} 条`)
        : '暂无事件');
      put(rows, rowsHtml(recent.slice().reverse()));
    };

    const off = ctx.onTick(render);
    window.addEventListener('linkavailability', render);
    el.querySelector('[data-act=clear]').addEventListener('click', async () => {
      try {
        await ctx.api('/api/alarms/clear', { method: 'POST' });
        ctx.toast('事件已清空');
        if (full !== null) { full = []; fullTotal = 0; render(); }
      } catch (e) { ctx.toast(e.message, 'err'); }
    });
    allBtn.addEventListener('click', () => {
      const on = full === null;
      full = on ? [] : null;
      fullTotal = -1;
      requestedTotal = totalOf(ctx.state.alarms);
      allBtn.setAttribute('aria-pressed', String(on));
      allBtn.textContent = on ? '仅看最近' : '完整历史';
      if (on) loadFull(); else render();
    });
    render();
    return () => {
      alive = false;
      off();
      window.removeEventListener('linkavailability', render);
    };
  },
};
