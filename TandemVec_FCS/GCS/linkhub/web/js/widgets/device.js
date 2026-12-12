/** @file device.js @module LinkHub/维护
 * @brief 展示设备信息。 @details 显示设备名称、硬件和固件版本。
 * @frame N/A @units N/A */
import { esc } from '../core.js';

export default {
  id: 'device', name: '设备信息', group: '维护', need: 'diag', w: 4, h: 2,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="toolbar">
        <button class="primary" data-act="read">读取设备信息</button>
        <span class="hint" data-k="st"></span>
      </div>
      <div data-k="body"><div class="hint">点按钮向固件请求 0xE3 设备信息帧</div></div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    el.addEventListener('click', async (ev) => {
      if (!ev.target.closest('button[data-act=read]')) return;
      q('st').textContent = '读取中…';
      try {
        const d = await ctx.api('/api/device_info');
        q('body').innerHTML = `
          <div class="kv"><span>设备名</span><b>${esc(d.dev_name || '—')}</b></div>
          <div class="kv"><span>设备 ID</span><b>${d.dev_id ?? '—'}</b></div>
          <div class="kv"><span>硬件版本</span><b>${d.hw_ver ?? '—'}</b></div>
          <div class="kv"><span>固件版本</span><b>${d.sw_ver ?? '—'}</b></div>
          <div class="kv"><span>Bootloader</span><b>${d.bl_ver ?? '—'}</b></div>
          <div class="kv"><span>协议版本</span><b>${d.pt_ver ?? '—'}</b></div>`;
        q('st').textContent = '完成';
      } catch (e) { q('st').textContent = e.message; }
    });
    return () => {};
  },
};
