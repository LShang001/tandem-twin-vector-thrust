// 面板：电源与压力（电池电压/电流 + 氧压 P1/P2）
// ★ 本工程约定：0x0D 的 fc_voltage/fc_current 实际是 P1/P2 氧压，不是电池数据。
import { num } from '../core.js';

export default {
  id: 'power', name: '电源与压力', group: '监控', need: 'monitor', w: 4, h: 2,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="metrics" style="grid-template-columns:repeat(5,minmax(0,1fr))">
        <div class="metric"><small>电池电压</small><b data-k="v">—</b></div>
        <div class="metric"><small>电池电流</small><b data-k="i">—</b></div>
        <div class="metric"><small>功率</small><b data-k="pw">—</b></div>
        <div class="metric acc"><small>P1 氧压</small><b data-k="p1">—</b></div>
        <div class="metric acc"><small>P2 氧压</small><b data-k="p2">—</b></div>
      </div>
      <div class="hint" style="margin-top:8px" data-k="ps"></div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const off = ctx.onTick(() => {
      const d = (ctx.state.tele || {})['13'] || {};
      const v = d.bat_voltage_v;
      // 0 V = 没接电池采样（固件未接电流/电压采样时就是 0），不能当欠压告警
      const noSample = v === undefined || v < 0.5;
      q('v').innerHTML = noSample ? '未接' : num(v, 2) + '<i>V</i>';
      q('i').innerHTML = num(d.bat_current_a, 2) + '<i>A</i>';
      // 功率只在电压/电流都有采样时才有意义
      const pw = noSample ? undefined : v * (d.bat_current_a || 0);
      q('pw').innerHTML = pw === undefined ? '—' : num(pw, 1) + '<i>W</i>';
      q('p1').innerHTML = num(d.p1_mpa, 2) + '<i>MPa</i>';
      q('p2').innerHTML = num(d.p2_mpa, 2) + '<i>MPa</i>';
      q('ps').textContent = d.power_state === undefined ? ''
        : `电源状态字 0x${Number(d.power_state).toString(16).toUpperCase()}`;
      // 与报警引擎同阈值：<11.1 V 标黄、<10.5 V 标红
      q('v').style.color = noSample ? 'var(--dim)'
        : (v < 10.5 ? 'var(--bad)' : (v < 11.1 ? 'var(--warn)' : ''));
    });
    return () => off();
  },
};
