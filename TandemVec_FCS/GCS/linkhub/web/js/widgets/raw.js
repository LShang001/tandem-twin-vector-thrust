/** @file raw.js @module LinkHub/维护
 * @brief 原始帧面板。 @details 展示预设和手工输入的十六进制帧。
 * @frame N/A @units 字节 */
import { esc, askConfirm } from '../core.js';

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
        <button class="primary" data-act="send">发送整帧</button>
        <span class="hint" data-k="st"></span>
      </div>
      <textarea class="hexbox" data-k="hex" rows="3" aria-label="整帧十六进制"
        placeholder="完整帧十六进制，如：AB 05 FF E0 03 01 00 00 00 93 76"></textarea>
      <div class="toolbar" style="margin-top:6px">
        <input type="text" data-k="func" placeholder="功能码（必填，十六进制，如 E0）" style="max-width:190px" aria-label="功能码">
        <input type="text" data-k="payload" placeholder="负载十六进制，如 01 00 00 00" style="flex:1" aria-label="负载">
        <button class="ghost" data-act="build">按功能码构造并发送</button>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const st = q('st');
    const HEX = /^[0-9a-f\s]*$/i;

    el.addEventListener('click', async (ev) => {
      const h = ev.target.closest('[data-hex]');
      if (h) { q('hex').value = h.dataset.hex; return; }
      const b = ev.target.closest('button[data-act]');
      if (!b) return;
      if (b.dataset.act === 'send') {
        const hex = q('hex').value.trim();
        if (!hex) { st.textContent = '先填帧内容'; return; }
        if (!HEX.test(hex)) { st.textContent = '帧内容只能包含十六进制字符和空格'; return; }
        try {
          const d = await ctx.api('/api/raw', { method: 'POST', body: { hex } });
          st.textContent = `已发 ${d.sent} 字节`;
        } catch (e) { st.textContent = e.message; }
        return;
      }
      // 功能码必须显式填写：空串不再按 0x00 处理
      const funcText = q('func').value.trim().replace(/^0x/i, '');
      if (!/^[0-9a-f]{1,2}$/i.test(funcText)) { st.textContent = '功能码须为 1–2 位十六进制，如 E0'; return; }
      const f = parseInt(funcText, 16);
      const payload = q('payload').value.trim();
      if (!HEX.test(payload)) { st.textContent = '负载只能包含十六进制字符和空格'; return; }
      // 服务端会按功能码组帧并立即写串口：发之前明确告诉用户
      const label = '0x' + f.toString(16).toUpperCase().padStart(2, '0');
      if (!await askConfirm(`将按功能码 ${label} 组帧并立即发送到飞控串口。`, { okText: '发送' })) return;
      try {
        const d = await ctx.api('/api/send', {
          method: 'POST', body: { func: f, payload_hex: payload },
        });
        q('hex').value = d.frame;
        st.textContent = `已构造并发送 ${label}`;
      } catch (e) { st.textContent = e.message; }
    });
    return () => {};
  },
};
