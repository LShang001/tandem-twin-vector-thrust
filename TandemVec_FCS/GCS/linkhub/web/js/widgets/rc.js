// 面板：遥控输入（10 通道条形图 + 解锁/模式通道高亮）
// 数据源：0x40 遥控帧（1000-2000 us，0 = 无通信）
import { esc } from '../core.js';

// 通道语义按手册：THR/YAW/ROL/PIT/AUX1-6
const CH = [
  { k: 'rc1', name: '油门 THR', role: '' },
  { k: 'rc2', name: '偏航 YAW', role: '' },
  { k: 'rc3', name: '横滚 ROL', role: '' },
  { k: 'rc4', name: '俯仰 PIT', role: '' },
  { k: 'rc5', name: 'AUX1 解锁', role: 'arm' },
  { k: 'rc6', name: 'AUX2 推进', role: 'thr' },
  { k: 'rc7', name: 'AUX3 模式', role: 'mode' },
  { k: 'rc8', name: 'AUX4 手动舵', role: '' },
  { k: 'rc9', name: 'AUX5', role: '' },
  { k: 'rc10', name: 'AUX6', role: '' },
];

export default {
  id: 'rc', name: '遥控输入', group: '监控', need: 'monitor', w: 4, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="rc-wrap">
        ${CH.map((c) => `
          <div class="rc-row ${c.role ? 'role-' + c.role : ''}" data-k="${c.k}">
            <small>${esc(c.name)}</small>
            <span class="rc-bar"><i></i><em class="mid"></em></span>
            <b>—</b>
          </div>`).join('')}
        <div class="hint" style="margin-top:6px" data-k="note"></div>
      </div>`;
    const rows = {};
    el.querySelectorAll('.rc-row').forEach((r) => { rows[r.dataset.k] = r; });
    const note = el.querySelector('[data-k=note]');

    const render = () => {
      const rc = (ctx.state.tele || {})['64'] || {};
      let lost = 0;
      CH.forEach((c) => {
        const row = rows[c.k];
        const v = rc[c.k];
        const bar = row.querySelector('i');
        const val = row.querySelector('b');
        if (v === undefined || v === 0) {
          bar.style.width = '0%';
          val.textContent = '无信号';
          row.classList.add('lost');
          if (v === 0) lost++;
          return;
        }
        row.classList.remove('lost');
        const frac = Math.max(0, Math.min(1, (v - 1000) / 1000));
        bar.style.width = `${frac * 100}%`;
        val.textContent = String(v);
        // 高位解锁（CH5 > 1500 解锁）
        if (c.role === 'arm') row.classList.toggle('active', v > 1500);
        else if (c.role === 'thr') row.classList.toggle('active', v > 1500);
        else if (c.role === 'mode') row.classList.toggle('active', v > 1500);
      });
      note.textContent = lost ? `${lost} 个通道无信号（0 = 接收机未连接）` : '全部通道有信号';
      note.classList.toggle('bad', lost > 0);
    };
    const off = ctx.onTick(render);
    render();
    return () => off();
  },
};
