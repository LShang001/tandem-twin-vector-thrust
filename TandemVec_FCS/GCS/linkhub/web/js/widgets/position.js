// 面板：位置与速度
import { num } from '../core.js';

export default {
  id: 'position', name: '位置与速度', group: '监控', need: 'monitor', w: 5, h: 2,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="metrics">
        <div class="metric"><small>高度</small><b data-k="alt">—</b></div>
        <div class="metric"><small>升降速度</small><b data-k="vz">—</b></div>
        <div class="metric acc"><small>水平速度</small><b data-k="vh">—</b></div>
        <div class="metric"><small>北向 N</small><b data-k="vn">—</b></div>
        <div class="metric"><small>东向 E</small><b data-k="ve">—</b></div>
        <div class="metric"><small>相对位移 N/E/U</small><b data-k="pos" style="font-size:14px">—</b></div>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const off = ctx.onTick(() => {
      const t = ctx.state.tele || {};
      const alt = t['5'] || {}, vel = t['7'] || {}, pos = t['8'] || {};
      const altM = (alt.alt_fu_m && Math.abs(alt.alt_fu_m) > 1e-6) ? alt.alt_fu_m : alt.alt_bar_m;
      q('alt').innerHTML = num(altM, 2) + '<i>m</i>';
      q('vz').innerHTML = num(vel.vel_up_ms, 2) + '<i>m/s</i>';
      q('vh').innerHTML = num(Math.hypot(vel.vel_n_ms || 0, vel.vel_e_ms || 0), 2) + '<i>m/s</i>';
      q('vn').innerHTML = num(vel.vel_n_ms, 2) + '<i>m/s</i>';
      q('ve').innerHTML = num(vel.vel_e_ms, 2) + '<i>m/s</i>';
      q('pos').textContent = `${num(pos.rel_n_m, 2)} / ${num(pos.rel_e_m, 2)} / ${num(pos.rel_h_m, 2)}`;
    });
    return () => off();
  },
};
