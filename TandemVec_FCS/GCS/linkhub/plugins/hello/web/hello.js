/** @file hello.js  @module LinkHub/示例插件
 * @brief 展示快照计数。 @details 调用插件扩展接口并显示响应。
 * @frame N/A  @units 次 */
import { setText, toast } from '../../../js/core.js';

export default {
  id: 'hello', name: '示例插件', group: '系统', need: null, w: 3, h: 1.5,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="kv"><span>插件 tick</span><b data-k="tick">—</b></div>
      <div class="kv"><span>echo 回执</span><b data-k="echo">—</b></div>
      <div class="kv"><span>sum 回执</span><b data-k="sum">—</b></div>
      <div class="toolbar" style="margin-top:8px">
        <button class="mini" data-act="echo">调 echo</button>
        <button class="mini" data-act="sum">调 sum(2+3)</button>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    let ticks = 0;
    const off = ctx.onTick(() => { ticks++; setText(q('tick'), String(ticks)); });
    el.addEventListener('click', async (ev) => {
      const b = ev.target.closest('button[data-act]');
      if (!b) return;
      try {
        if (b.dataset.act === 'echo') {
          const r = await ctx.api('/api/ext/hello/echo');
          setText(q('echo'), `pong=${r.pong} tick=${r.tick}`);
        } else {
          const r = await ctx.api('/api/ext/hello/sum', {
            method: 'POST', body: { a: 2, b: 3 } });
          setText(q('sum'), String(r.sum));
        }
      } catch (e) { toast('插件接口失败：' + e.message, 'err'); }
    });
    return () => off();
  },
};