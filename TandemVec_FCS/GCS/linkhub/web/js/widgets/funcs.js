/**
 * @file funcs.js
 * @module LinkHub/遥测帧分布
 * @brief 绘制已收到的帧类型及计数。
 * @details 工作台中沿实际帧类型数量调整图高，独立面板随窗口。
 * @frame N/A
 * @units 帧数、CSS px。
 */
import { drawBars } from '../charts.js';

export default {
  id: 'funcs', name: '帧类型分布', group: '监控', need: 'monitor', w: 3, h: 2,
  mount(el, ctx) {
    el.innerHTML = '<canvas style="width:100%;height:100%;display:block"></canvas>';
    const cv = el.querySelector('canvas');
    const draw = () => {
      const items = Object.entries(ctx.state.funcs || {})
        .sort((a, b) => (b[1].count || 0) - (a[1].count || 0)).slice(0, 14);
      if (el.classList.contains('intrinsic-content')) {
        const height = Math.max(44, items.length * 19) + 'px';
        if (cv.style.height !== height) cv.style.height = height;
      }
      drawBars(cv, items.map(([k, v]) => ({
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
