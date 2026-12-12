/** @file hex.js @module LinkHub/维护
 * @brief 原始字节监听。 @details 对照显示十六进制和 ASCII 文本。
 * @frame N/A @units 字节 */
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
    let pulling = false;
    const lines = [];

    const stopTimer = () => { clearInterval(timer); timer = null; };
    const pull = async () => {
      // 上一次请求未返回时跳过本拍，慢链路上不会堆积并发请求
      if (!on || pulling) return;
      pulling = true;
      try {
        const d = await ctx.api('/api/hex/take?max_bytes=512');
        if (on && d.n) {
          lines.push(`<div><b>${esc(d.n)}B</b> ${esc(d.hex)}</div><div class="hint">${esc(d.ascii)}</div>`);
          while (lines.length > 80) lines.shift();
          const atBottom = logEl.scrollHeight - logEl.scrollTop - logEl.clientHeight < 24;
          logEl.innerHTML = lines.join('');
          if (atBottom) logEl.scrollTop = logEl.scrollHeight;
        }
      } catch (e) { st.textContent = e.message; }
      finally { pulling = false; }
    };

    el.addEventListener('click', async (ev) => {
      const b = ev.target.closest('button[data-act]');
      if (!b) return;
      const act = b.dataset.act;
      try {
        if (act === 'on') {
          if (on) return;     // 重复点击不再叠加定时器
          await ctx.api('/api/hex/on', { method: 'POST' });
          on = true;
          st.textContent = '监听中';
          stopTimer();
          timer = setInterval(pull, 400);
        } else if (act === 'off') {
          on = false;
          stopTimer();
          await ctx.api('/api/hex/off', { method: 'POST' });
          st.textContent = '已停止';
        } else {
          lines.length = 0;
          logEl.innerHTML = '';
        }
      } catch (e) { st.textContent = e.message; }
    });
    logEl.innerHTML = '<div class="hint">开始监听后显示串口原始字节：'
      + 'AB 开头 = AnoCom 帧；可打印文本 = DBG 输出；乱码 = 波特率不对</div>';
    return () => {
      const wasOn = on;
      on = false;
      stopTimer();
      // 关面板或切页时通知服务端停止抓字节；失败不影响卸载
      if (wasOn) ctx.api('/api/hex/off', { method: 'POST' }).catch(() => {});
    };
  },
};
