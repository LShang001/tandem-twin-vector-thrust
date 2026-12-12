/** @file power.js @module LinkHub/遥测
 * @brief 展示供电和压力。 @details 区分缺测、过期与有效电池读数。
 * @frame N/A @units 电压为伏，电流为安 */
// ★ 本工程约定：0x0D 的 fc_voltage/fc_current 实际是 P1/P2 氧压，不是电池数据。
// 缺测：电压 <0.5 V = 没接电池采样，电压、电流、功率都显示「未接」/「—」，不把 0 A 当成有效读数。
// 过期：0x0D 帧过期时读数显示「—」并标「数据过期」。
import { num, put, isStale } from '../core.js';
import { markStale } from '../charts.js';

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
    const fin = Number.isFinite;
    const render = () => {
      const tele = ctx.state.tele || {};
      const stale = !!tele['13'] && isStale(13);
      markStale(el, stale);
      const d = !stale && tele['13'] ? tele['13'] : {};
      const v = d.bat_voltage_v;
      const has = fin(v);
      // 0 V = 没接电池采样（固件未接电流/电压采样时就是 0），不能当欠压告警
      const noSample = has && v < 0.5;
      put(q('v'), !has ? '—' : noSample ? '未接' : num(v, 2) + '<i>V</i>');
      put(q('i'), !has || !fin(d.bat_current_a) ? '—' : noSample ? '未接' : num(d.bat_current_a, 2) + '<i>A</i>');
      // 功率只在电压/电流都有采样时才有意义
      const pw = has && !noSample && fin(d.bat_current_a) ? v * d.bat_current_a : undefined;
      put(q('pw'), pw === undefined ? '—' : num(pw, 1) + '<i>W</i>');
      put(q('p1'), fin(d.p1_mpa) ? num(d.p1_mpa, 2) + '<i>MPa</i>' : '—');
      put(q('p2'), fin(d.p2_mpa) ? num(d.p2_mpa, 2) + '<i>MPa</i>' : '—');
      q('ps').textContent = d.power_state === undefined ? ''
        : `电源状态字 0x${Number(d.power_state).toString(16).toUpperCase()}`;
      // 与报警引擎同阈值：<11.1 V 标黄、<10.5 V 标红
      q('v').style.color = !has || noSample ? 'var(--dim)'
        : (v < 10.5 ? 'var(--bad)' : (v < 11.1 ? 'var(--warn)' : ''));
    };
    const off = ctx.onTick(render);
    const staleTimer = setInterval(() => { if (!document.hidden) render(); }, 1000);
    render();
    return () => { off(); clearInterval(staleTimer); };
  },
};
