/** @file oxygen.js @module LinkHub/液体火箭
 * @brief 仅在手动添加此面板时解释 0x0D 的 P1、P2 氧压扩展字段。
 * @frame N/A @units MPa */
import { num, put, isStale } from '../core.js';
import { markStale } from '../charts.js';

export default {
  id: 'oxygen', name: '氧压 · 液体火箭', group: '液体火箭', need: 'monitor', w: 4, h: 1.4,
  mount(el, ctx) {
    el.innerHTML = `<div class="metrics" style="grid-template-columns:repeat(2,minmax(0,1fr))">
      <div class="metric"><small>P1 氧压</small><b>—</b></div>
      <div class="metric"><small>P2 氧压</small><b>—</b></div>
    </div>`;
    const values = el.querySelectorAll('b');
    const render = () => {
      const { tele, status } = ctx.state;
      const replay = status?.replay?.on;
      const stale = !replay && !!tele?.[13] && isStale(13);
      markStale(el, stale);
      const frame = replay ? tele.replay : tele?.[13];
      values.forEach((node, i) => {
        const v = frame?.[`p${i + 1}_mpa`];
        put(node, !stale && Number.isFinite(v) ? num(v, 2) + '<i>MPa</i>' : '—');
      });
    };
    render();
    return ctx.onTick(render);
  },
};
