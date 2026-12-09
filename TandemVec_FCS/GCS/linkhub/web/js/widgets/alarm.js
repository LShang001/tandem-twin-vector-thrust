// 面板：报警与事件（规则阈值 + 活动告警 + 事件历史）
import { esc } from '../core.js';

export default {
  id: 'alarm', name: '报警', group: '监控', need: 'alarm', w: 3, h: 2,
  mount(el, ctx) {
    el.innerHTML = `
      <div data-k="active"></div>
      <div class="toolbar" style="margin:8px 0">
        <span class="hint" data-k="n">暂无事件</span>
        <div class="spacer"></div>
        <button class="ghost" data-act="clear">清空事件</button>
      </div>
      <div class="table-wrap" style="max-height:calc(100% - 110px)">
        <table><thead><tr><th>时间</th><th>级别</th><th>内容</th></tr></thead>
        <tbody data-k="rows"></tbody></table>
      </div>`;
    const active = el.querySelector('[data-k=active]');
    const rows = el.querySelector('[data-k=rows]');
    const n = el.querySelector('[data-k=n]');
    const fmt = (ts) => new Date((ts || 0) * 1000).toLocaleTimeString();
    const render = () => {
      const a = ctx.state.alarms;
      if (!a) { active.innerHTML = '<div class="hint">报警模块未启用</div>'; return; }
      const act = a.active || [];
      active.innerHTML = act.length
        ? act.map((x) => `<div class="alert ${x.level === 'crit' ? 'bad' : 'warn'}"
            style="margin-bottom:6px"><b>${esc(x.title || x.key)}</b>
            <span>${esc(x.note || '')}</span></div>`).join('')
        : '<div class="alert ok">无活动告警</div>';
      const evs = (a.events || []).slice().reverse().slice(0, 60);
      n.textContent = evs.length ? `事件 ${(a.events || []).length} 条` : '暂无事件';
      rows.innerHTML = evs.map((e) => `<tr>
        <td class="mono">${fmt(e.ts)}</td>
        <td>${e.level === 'crit' ? '严重' : '警告'}</td>
        <td>${esc(e.title || e.key || '')} ${esc(e.detail || '')}</td></tr>`).join('')
        || '<tr><td colspan="3" class="hint">暂无事件</td></tr>';
    };
    const off = ctx.onTick(render);
    el.querySelector('[data-act=clear]').addEventListener('click', async () => {
      try { await ctx.api('/api/alarms/clear', { method: 'POST' }); ctx.toast('事件已清空'); }
      catch (e) { ctx.toast(e.message, 'err'); }
    });
    render();
    return () => off();
  },
};
