/** @file dbg.js @module LinkHub/维护
 * @brief 调试文本控制台。 @details 提供快捷命令和操作确认。
 * @frame N/A @units 随文本 */
import { esc, askConfirm } from '../core.js';

const QUICK = ['health', 'tasks', 'imuraw', 'navprof', 'feature', 'ver', 'flash stat',
  'flash findseg', 'param save', 'param load', 'param erase'];
// 会改写飞控 Flash 或 RAM 参数的命令：发送前必须二次确认
const DANGER = {
  'param erase': '清除飞控 Flash 里保存的参数，下次上电回到固件默认值。',
  'param save': '把当前 RAM 里的参数写入飞控 Flash，覆盖已保存的参数。',
  'param load': '从 Flash 重新加载参数，覆盖 RAM 里尚未保存的修改。',
};
const MAX_LINES = 2000;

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
        ${QUICK.map((c) => `<button class="mini${DANGER[c] ? ' danger' : ''}" data-cmd="${esc(c)}">${esc(c)}</button>`).join('')}
      </div>
      <div class="toolbar">
        <input type="text" data-k="line" placeholder="输入 DBG 命令后回车" style="flex:1" aria-label="DBG 命令">
        <button data-act="send">发送</button>
      </div>
      <div class="log" data-k="log" style="height:calc(100% - 130px)" role="log" aria-live="off"></div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const logEl = q('log');
    const st = q('st');
    // 服务端每拍只带最近 60 行。这里自己维护完整的已显示行，只把新增部分追加到 DOM：
    // 不重建节点，框选和向上翻看都不会被 10 Hz 的刷新打断。
    let shown = [];
    let empty = true;
    let lastMode = null;

    const showEmpty = () => {
      logEl.replaceChildren();
      const hint = document.createElement('div');
      hint.className = 'hint';
      hint.textContent = '进入 DBG 后这里显示固件输出';
      logEl.appendChild(hint);
      empty = true;
    };
    // 在新快照里找到与已显示末尾对齐的位置，返回需要追加的行
    const newLines = (lines) => {
      if (!shown.length) return lines;
      for (let k = Math.min(lines.length, shown.length); k > 0; k--) {
        let match = true;
        for (let i = 0; i < k; i++) {
          if (lines[i] !== shown[shown.length - k + i]) { match = false; break; }
        }
        if (match) return lines.slice(k);
      }
      return lines;    // 对不上（缓冲被清空或跳行）就整段当新内容
    };

    const render = () => {
      const mode = (ctx.state.status || {}).mode;
      if (mode !== lastMode) {
        lastMode = mode;
        st.textContent = mode === 'dbg' ? 'DBG 模式（固件已停发遥测）' : '遥测模式';
        st.classList.toggle('bad', mode === 'dbg');
      }
      const lines = ctx.state.dbg || [];
      if (!lines.length) {
        if (!empty && !shown.length) showEmpty();
        return;
      }
      const add = newLines(lines);
      if (!add.length) return;
      // 只有用户停在底部附近时才自动滚到底，向上翻看历史时不抢滚动位置
      const atBottom = logEl.scrollHeight - logEl.scrollTop - logEl.clientHeight < 24;
      if (empty) { logEl.replaceChildren(); empty = false; }
      const frag = document.createDocumentFragment();
      for (const line of add) {
        const div = document.createElement('div');
        div.textContent = line;
        frag.appendChild(div);
      }
      logEl.appendChild(frag);
      shown = shown.concat(add);
      const extra = shown.length - MAX_LINES;
      if (extra > 0) {
        shown = shown.slice(extra);
        for (let i = 0; i < extra && logEl.firstChild; i++) logEl.firstChild.remove();
      }
      if (atBottom) logEl.scrollTop = logEl.scrollHeight;
    };

    const send = async (line) => {
      if (!line) return;
      const danger = DANGER[line.trim().toLowerCase().replace(/\s+/g, ' ')];
      if (danger && !await askConfirm(`${line}：${danger}`, { okText: '发送', danger: true, title: '确认发送 DBG 命令' })) return;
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
          shown = [];
          showEmpty();
        } else if (b.dataset.act === 'send') {
          const line = q('line').value.trim();
          q('line').value = '';
          await send(line);
        }
      } catch (e) { ctx.toast(e.message, 'err'); }
    });
    q('line').addEventListener('keydown', (ev) => {
      // 输入法组字过程中的回车用于上屏，不发送半截拼音
      if (ev.key !== 'Enter' || ev.isComposing || ev.keyCode === 229) return;
      ev.preventDefault();
      const line = q('line').value.trim();
      q('line').value = '';
      send(line);
    });

    showEmpty();
    const off = ctx.onTick(render);
    render();
    return () => off();
  },
};
