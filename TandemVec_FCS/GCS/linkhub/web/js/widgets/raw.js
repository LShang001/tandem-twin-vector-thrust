// 面板：原始帧发送（手工构造 AnoCom 帧，调协议时用）
import { esc } from '../core.js';

const PRESETS = [
  { name: '读参数个数', hex: 'AB 05 FF E0 03 01 00 00 00 93 76' },
  { name: '读设备信息', hex: 'AB 05 FF E0 05 00 00 00 00 00 9B 9F' },
];

export default {
  id: 'raw', name: '原始帧发送', group: '系统', need: null, w: 6, h: 2,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="toolbar">
        ${PRESETS.map((p) => `<button class="mini" data-hex="${esc(p.hex)}">${esc(p.name)}</button>`).join('')}
        <button class="primary" data-act="send">发送</button>
        <span class="hint" data-k="st"></span>
      </div>
      <textarea class="hexbox" data-k="hex" rows="3"
        placeholder="完整帧十六进制，如：AB 05 FF E0 03 01 00 00 00 93 76"></textarea>
      <div class="toolbar" style="margin-top:6px">
        <input type="text" data-k="func" placeholder="功能码（十六进制，如 E0）" style="max-width:150px">
        <input type="text" data-k="payload" placeholder="负载十六进制，如 01 00 00 00" style="flex:1">
        <button class="ghost" data-act="build">按功能码构造</button>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const st = q('st');

    el.addEventListener('click', async (ev) => {
      const h = ev.target.closest('[data-hex]');
      if (h) { q('hex').value = h.dataset.hex; return; }
      const b = ev.target.closest('button[data-act]');
      if (!b) return;
      if (b.dataset.act === 'send') {
        const hex = q('hex').value.trim();
        if (!hex) { st.textContent = '先填帧内容'; return; }
        try {
          const d = await ctx.api('/api/raw', { method: 'POST', body: { hex } });
          st.textContent = `已发 ${d.sent} 字节`;
        } catch (e) { st.textContent = e.message; }
      } else {
        const f = parseInt(q('func').value.trim() || '0', 16);
        const payload = q('payload').value.trim();
        if (!Number.isFinite(f)) { st.textContent = '功能码格式错误'; return; }
        try {
          const d = await ctx.api('/api/send', {
            method: 'POST', body: { func: f, payload_hex: payload },
          });
          q('hex').value = d.frame;
          st.textContent = '已构造并发送';
        } catch (e) { st.textContent = e.message; }
      }
    });
    return () => {};
  },
};
