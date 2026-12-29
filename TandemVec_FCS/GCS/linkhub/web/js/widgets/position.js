/** @file position.js @module LinkHub/遥测
 * @brief 展示位置与速度。 @details 分别处理高度、位置、速度数据的时效性。
 * @frame 沿用遥测定义 @units 米、米每秒 */
// 缺测与有效零分开：融合高度为 0 是有效读数（地面），只有缺测（非有限）才退回气压高度；
// 各帧（0x05 高度 / 0x07 速度 / 0x08 位置）过期时对应读数显示「—」，面板标「数据过期」。
import { num, put, displayFrame, displayStale } from '../core.js';
import { markStale } from '../charts.js';

export default {
  id: 'position', name: '位置与速度', group: '监控', need: 'monitor', w: 5, h: 2,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="metrics">
        <div class="metric"><small data-k="altLabel">高度</small><b data-k="alt">—</b></div>
        <div class="metric"><small>升降速度</small><b data-k="vz">—</b></div>
        <div class="metric acc"><small>水平速度</small><b data-k="vh">—</b></div>
        <div class="metric"><small>北向 N</small><b data-k="vn">—</b></div>
        <div class="metric"><small>东向 E</small><b data-k="ve">—</b></div>
        <div class="metric"><small>相对位移 N/E/U</small><b data-k="pos" style="font-size:14px">—</b></div>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const fin = Number.isFinite;
    const render = () => {
      const alt = !displayStale(5) && displayFrame(5) ? displayFrame(5) : {};
      const vel = !displayStale(7) && displayFrame(7) ? displayFrame(7) : {};
      const pos = !displayStale(8) && displayFrame(8) ? displayFrame(8) : {};
      const anyStale = (displayFrame(5) && displayStale(5)) || (displayFrame(7) && displayStale(7)) || (displayFrame(8) && displayStale(8));
      markStale(el, !!anyStale);
      const fused = fin(alt.alt_fu_m);
      const altM = fused ? alt.alt_fu_m : alt.alt_bar_m;
      q('altLabel').textContent = fused || !fin(alt.alt_bar_m) ? '高度' : '高度（气压）';
      put(q('alt'), fin(altM) ? num(altM, 2) + '<i>m</i>' : '—');
      put(q('vz'), fin(vel.vel_up_ms) ? num(vel.vel_up_ms, 2) + '<i>m/s</i>' : '—');
      const hasH = fin(vel.vel_n_ms) && fin(vel.vel_e_ms);
      put(q('vh'), hasH ? num(Math.hypot(vel.vel_n_ms, vel.vel_e_ms), 2) + '<i>m/s</i>' : '—');
      put(q('vn'), fin(vel.vel_n_ms) ? num(vel.vel_n_ms, 2) + '<i>m/s</i>' : '—');
      put(q('ve'), fin(vel.vel_e_ms) ? num(vel.vel_e_ms, 2) + '<i>m/s</i>' : '—');
      q('pos').textContent = `${num(pos.rel_n_m, 2)} / ${num(pos.rel_e_m, 2)} / ${num(pos.rel_h_m, 2)}`;
    };
    const off = ctx.onTick(render);
    const staleTimer = setInterval(() => { if (!document.hidden) render(); }, 1000);
    render();
    return () => { off(); clearInterval(staleTimer); };
  },
};
