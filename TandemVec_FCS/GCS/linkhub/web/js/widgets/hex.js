// 面板：原始字节监听（hex + ASCII 转储，排障用）
import { esc } from '../core.js';

export default {
  id: 'hex', name: '原始字节监听', group: '维护', need: 'diag', w: 6, h: 2,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="toolbar">
        <button class="primary" data-act="on">开始监听</button>
        <button class="ghost" data-act="off">停止</button>
        <button class="ghost" data-act="clear">清空</button>
        <span class="hint" data-k="st">未监听</span>
      </div>
      <div class="log" data-k="log" style="height:calc(100% - 48px)"></div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const logEl = q('log');
    const st = q('st');
    let on = false;
    let timer = null;
    const lines = [];

    const pull = async () => {
      if (!on) return;
      try {
        const d = await ctx.api('/api/hex/take?max_bytes=512');
        if (d.n) {
          lines.push(`<div><b>${d.n}B</b> ${esc(d.hex)}</div><div class="hint">${esc(d.ascii)}</div>`);
          while (lines.length > 80) lines.shift();
          logEl.innerHTML = lines.join('');
          logEl.scrollTop = logEl.scrollHeight;
        }
      } catch (e) { st.textContent = e.message; }
    };

    el.addEventListener('click', async (ev) => {
      const b = ev.target.closest('button[data-act]');
      if (!b) return;
      const act = b.dataset.act;
      try {
        if (act === 'on') {
          await ctx.api('/api/hex/on', { method: 'POST' });
          on = true;
          st.textContent = '监听中';
          timer = setInterval(pull, 400);
        } else if (act === 'off') {
          await ctx.api('/api/hex/off', { method: 'POST' });
          on = false;
          clearInterval(timer);
          st.textContent = '已停止';
        } else {
          lines.length = 0;
          logEl.innerHTML = '';
        }
      } catch (e) { st.textContent = e.message; }
    });
    logEl.innerHTML = '<div class="hint">开始监听后显示串口原始字节：'
      + 'AB 开头 = AnoCom 帧；可打印文本 = DBG 输出；乱码 = 波特率不对</div>';
    return () => { on = false; clearInterval(timer); };
  },
};
