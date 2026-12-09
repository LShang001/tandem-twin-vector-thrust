// 面板：帧类型分布（一眼看出固件在发什么、哪个帧丢了）
import { drawBars } from '../charts.js';

export default {
  id: 'funcs', name: '帧类型分布', group: '监控', need: 'monitor', w: 3, h: 2,
  mount(el, ctx) {
    el.innerHTML = '<canvas style="width:100%;height:100%;display:block"></canvas>';
    const cv = el.querySelector('canvas');
    const draw = () => {
      const entries = Object.entries(ctx.state.funcs || {});
      entries.sort((a, b) => (b[1].count || 0) - (a[1].count || 0));
      drawBars(cv, entries.slice(0, 14).map(([k, v]) => ({
        label: `0x${Number(k).toString(16).toUpperCase().padStart(2, '0')} ${v.name || ''}`,
        value: v.count || 0,
      })), { labelW: 150 });
    };
    const off = ctx.onTick(draw);
    const onResize = () => draw();
    window.addEventListener('resize', onResize);
    draw();
    return () => { off(); window.removeEventListener('resize', onResize); };
  },
};
