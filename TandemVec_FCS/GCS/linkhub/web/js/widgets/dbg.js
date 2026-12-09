// 面板：DBG 文本控制台（health / tasks / imuraw / param save 等固件命令）
import { esc } from '../core.js';

const QUICK = ['health', 'tasks', 'imuraw', 'navprof', 'feature', 'ver', 'flash stat',
  'flash findseg', 'param save', 'param load', 'param erase'];

export default {
  id: 'dbg', name: 'DBG 控制台', group: '维护', need: 'diag', w: 6, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="toolbar">
        <button class="primary" data-act="enter">进入 DBG</button>
        <button class="ghost" data-act="exit">退出 DBG</button>
        <button class="ghost" data-act="clear">清屏</button>
        <span class="hint" data-k="st"></span>
      </div>
      <div class="toolbar" style="margin-bottom:6px">
        ${QUICK.map((c) => `<button class="mini" data-cmd="${esc(c)}">${esc(c)}</button>`).join('')}
      </div>
      <div class="toolbar">
        <input type="text" data-k="line" placeholder="输入 DBG 命令后回车" style="flex:1">
        <button data-act="send">发送</button>
      </div>
      <div class="log" data-k="log" style="height:calc(100% - 130px)"></div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const logEl = q('log');
    const st = q('st');

    const render = () => {
      const mode = (ctx.state.status || {}).mode;
      st.textContent = mode === 'dbg' ? 'DBG 模式（固件已停发遥测）' : '遥测模式';
      st.classList.toggle('bad', mode === 'dbg');
      const lines = ctx.state.dbg || [];
      logEl.innerHTML = lines.map((l) => `<div>${esc(l)}</div>`).join('')
        || '<div class="hint">进入 DBG 后这里显示固件输出</div>';
      logEl.scrollTop = logEl.scrollHeight;
    };

    const send = async (line) => {
      if (!line) return;
      try {
        await ctx.api('/api/dbg/cmd', { method: 'POST', body: { line } });
      } catch (e) { ctx.toast(e.message, 'err'); }
    };

    el.addEventListener('click', async (ev) => {
      const c = ev.target.closest('[data-cmd]');
      if (c) { await send(c.dataset.cmd); return; }
      const b = ev.target.closest('button[data-act]');
      if (!b) return;
      try {
        if (b.dataset.act === 'enter') {
          await ctx.api('/api/dbg/enter', { method: 'POST' });
          ctx.toast('已进入 DBG（遥测暂停）');
        } else if (b.dataset.act === 'exit') {
          await ctx.api('/api/dbg/exit', { method: 'POST' });
          ctx.toast('已退出 DBG');
        } else if (b.dataset.act === 'clear') {
          await ctx.api('/api/dbg/clear', { method: 'POST' });
        } else if (b.dataset.act === 'send') {
          await send(q('line').value.trim());
          q('line').value = '';
        }
      } catch (e) { ctx.toast(e.message, 'err'); }
    });
    q('line').addEventListener('keydown', (ev) => {
      if (ev.key === 'Enter') {
        send(q('line').value.trim());
        q('line').value = '';
      }
    });

    const off = ctx.onTick(render);
    render();
    return () => off();
  },
};
