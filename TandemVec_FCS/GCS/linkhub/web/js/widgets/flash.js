/** @file flash.js @module LinkHub/记录
 * @brief 显示记录分段与统计。 @details 管理分片导出和解码进度。
 * @frame N/A @units 等待时间为毫秒 */
import { esc } from '../core.js';

// 统计与分段结果来自 DBG 文本输出：只读发命令之后新增的行，等固件安静一段时间再收尾
const QUIET_MS = 700;
const WAIT_MAX_MS = 6000;

export default {
  id: 'flash', name: '黑匣子', group: '维护', need: 'diag', w: 6, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="toolbar">
        <button data-act="stat">统计</button>
        <button data-act="flights">板载日志</button>
        <button data-act="seg">最新飞行段</button>
        <input type="number" data-k="start" value="0" min="0" style="max-width:90px" title="起始页" aria-label="起始页">
        <input type="number" data-k="count" value="512" min="1" style="max-width:90px" title="页数" aria-label="页数">
        <button class="primary" data-act="export">导出解码</button>
        <span class="hint" data-k="st"></span>
      </div>
      <div class="log" data-k="log" style="height:calc(100% - 96px)"></div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const logEl = q('log');
    const st = q('st');
    let busy = false;
    let alive = true;

    const show = (lines) => {
      logEl.innerHTML = lines.map((l) => `<div>${esc(l)}</div>`).join('');
      logEl.scrollTop = logEl.scrollHeight;
    };
    const setBusy = (on) => {
      busy = on;
      el.querySelectorAll('button[data-act]').forEach((b) => { b.disabled = on; });
    };

    // 服务端 DBG 缓冲是滚动窗口：记下发命令前的末尾几行，之后只取它们之后的新行
    const tail = () => (ctx.state.dbg || []).slice(-8);
    const afterMark = (mark) => {
      const lines = ctx.state.dbg || [];
      if (!mark.length) return lines;
      for (let i = lines.length - mark.length; i >= 0; i--) {
        if (mark.every((l, j) => lines[i + j] === l)) return lines.slice(i + mark.length);
      }
      return lines;
    };
    const collect = (mark) => new Promise((resolve) => {
      const t0 = performance.now();
      let lastLen = -1, lastChange = t0;
      const step = () => {
        if (!alive) { resolve([]); return; }
        const fresh = afterMark(mark);
        const now = performance.now();
        if (fresh.length !== lastLen) { lastLen = fresh.length; lastChange = now; }
        if ((fresh.length && now - lastChange >= QUIET_MS) || now - t0 >= WAIT_MAX_MS) {
          resolve(fresh);
          return;
        }
        setTimeout(step, 150);
      };
      step();
    });

    el.addEventListener('click', async (ev) => {
      const b = ev.target.closest('button[data-act]');
      if (!b || busy) return;
      const act = b.dataset.act;
      setBusy(true);
      try {
        if (act === 'flights') {
          const { openBoardLogs } = await import('./board-logs.js');
          if (alive) openBoardLogs(ctx);
        } else if (act === 'stat' || act === 'seg') {
          st.textContent = '等待固件响应…';
          const mark = tail();
          await ctx.api(act === 'stat' ? '/api/flash/stat' : '/api/flash/findseg',
            { method: 'POST' });
          const lines = await collect(mark);
          if (!alive) return;
          show(lines.length ? lines : ['（固件未返回新输出，检查 DBG 模式与串口）']);
          st.textContent = lines.length ? `完成：${lines.length} 行` : '无响应';
        } else if (act === 'export') {
          const start = Math.max(0, Math.floor(Number(q('start').value) || 0));
          const count = Math.max(1, Math.floor(Number(q('count').value) || 1));
          st.textContent = '分片导出中（每片 16 页，失败重试 3 次）…';
          const d = await ctx.api(`/api/flash/export?start=${start}&count=${count}`, { method: 'POST' });
          const cols = d.columns || [];
          const rows = d.rows || [];
          const segs = d.segments || [];
          show([
            `导出 ${d.pages} 页，解码 ${d.row_count} 行（预览 ${rows.length} 行，步长 ${d.sample_step}）`,
            `列：${cols.join(', ')}`,
            `飞行段：${segs.length} 个`
            + (segs.length ? ' → ' + segs.map((s) => `#${s.num}(${s.frames}帧)`).join(' ') : ''),
            '',
            '前 5 行预览：',
            ...rows.slice(0, 5).map((r) => r.join('\t')),
          ]);
          st.textContent = `完成：${d.row_count} 行`;
        }
      } catch (e) { st.textContent = e.message; }
      finally { if (alive) setBusy(false); }
    });
    show(['「板载日志」按架次下载 ULog 或 CSV。按页导出仅用于预览。']);
    return () => { alive = false; };
  },
};
