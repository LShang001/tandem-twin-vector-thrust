/** @file rc.js @module LinkHub/遥测
 * @brief 遥控输入面板。 @details 用条形图展示通道读数并区分无信号状态。
 * @frame N/A @units 微秒 */
// 数据源：0x40 遥控帧（1000-2000 us，0 = 无通信）。
// ★ 固件 CRSF 读数 999 表示该通道无信号（项目约定），与 0 同样按「无信号」显示；
//   ELRS 正常行程为 988–2012，988 等低于 1000 的值仍是有效读数，只有恰好 999 视为无信号。
// 过期：0x40 帧过期时整面板标「数据过期」，读数不再当实时值高亮。
import { esc, funcAge, displayFrame, displayStale } from '../core.js';
import { markStale } from '../charts.js';

const NO_SIGNAL = new Set([0, 999]);

// 本机固件按 raw_rc_values 的物理编号直接下发，见 flight_control.cpp 的 process_control_inputs。
// 两种协议与 HIL 都按 CH1–4 横滚、俯仰、油门、偏航显示，不能按手册示例重排数值。
const CH = [
  { k: 'rc1', name: 'CH1 横滚', role: '' },
  { k: 'rc2', name: 'CH2 俯仰', role: '' },
  { k: 'rc3', name: 'CH3 油门', role: 'thr' },
  { k: 'rc4', name: 'CH4 偏航', role: '' },
  { k: 'rc5', name: 'CH5 解锁', role: 'arm' },
  { k: 'rc6', name: 'CH6 开关', role: 'thr' },
  { k: 'rc7', name: 'CH7 模式', role: 'mode' },
  { k: 'rc8', name: 'CH8 手动舵', role: '' },
  { k: 'rc9', name: 'CH9 姿态', role: '' },
  { k: 'rc10', name: 'CH10 任务', role: '' },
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
      const hil = ctx.state.status?.hil?.mode || ctx.state.status?.replay?.hil;
      const frame = displayFrame(64);
      const stale = !!frame && displayStale(64);
      markStale(el, stale);
      const rc = frame && !stale ? frame : {};
      let lost = 0, missing = 0;
      CH.forEach((c) => {
        const row = rows[c.k];
        const v = rc[c.k];
        const bar = row.querySelector('i');
        const val = row.querySelector('b');
        const absent = !Number.isFinite(v);
        row.classList.toggle('rc-missing', absent);
        if (absent || (hil ? v===0 || v===65535 : NO_SIGNAL.has(v))) {
          bar.style.width = '0%';
          val.textContent = absent ? '—' : `无信号${v === 999 ? '（999）' : ''}`;
          row.classList.toggle('lost', !absent);
          row.classList.remove('active');
          if (absent) missing++; else lost++;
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
      const age = funcAge(64);
      note.textContent = hil && !Number.isFinite(rc.rc3) ? '等待新遥控通道' : !frame ? '等待遥控帧（0x40）'
        : stale ? (Number.isFinite(age) ? `上次更新于 ${(age/1000).toFixed(1)} 秒前` : '遥控帧更新时间未知')
        : [lost && `${lost} 个通道无信号`, missing && `${missing} 个通道缺少读数`].filter(Boolean).join(' · ') || (hil ? (hil==='auto'?'模拟遥控 · Serial8':'实体遥控 · Serial1') : '全部通道有信号');
      note.classList.toggle('bad', lost > 0);
      note.title = lost ? '0 = 接收机未连接，999 = 该通道无信号' : '';
    };
    const off = ctx.onTick(render);
    const staleTimer = setInterval(() => { if (!document.hidden) render(); }, 1000);
    render();
    return () => { off(); clearInterval(staleTimer); };
  },
};
