// 面板：姿态（3D 火箭 + 三轴角度）
import { num } from '../core.js';
import { createAttitude } from '../att3d.js';

export default {
  id: 'attitude', name: '姿态', group: '监控', need: 'monitor', w: 4, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="att-wrap">
        <canvas class="att3d" style="width:100%;height:calc(100% - 86px);display:block"></canvas>
      </div>
      <div class="att-angles">
        <div class="ang"><small>ROLL 横滚</small><b data-k="roll">—</b></div>
        <div class="ang"><small>PITCH 俯仰</small><b data-k="pitch">—</b></div>
        <div class="ang"><small>YAW 航向</small><b data-k="yaw">—</b></div>
      </div>`;
    const cv = el.querySelector('canvas');
    const view = createAttitude(cv);
    const set = (k, v) => { el.querySelector(`[data-k=${k}]`).innerHTML = v; };
    const render = () => {
      const att = (ctx.state.tele || {})['3'] || {};
      const mode = (ctx.state.tele || {})['6'] || {};
      view.draw(att, !!mode.unlocked);
      set('roll', num(att.roll_deg, 2) + '<i>°</i>');
      set('pitch', num(att.pitch_deg, 2) + '<i>°</i>');
      set('yaw', num(att.heading_deg, 2) + '<i>°</i>');
    };
    const off = ctx.onTick(render);
    const timer = setInterval(render, 120);   // 羽流闪烁需要持续重绘
    const onResize = () => view.resize();
    window.addEventListener('resize', onResize);
    render();
    return () => { off(); clearInterval(timer); window.removeEventListener('resize', onResize); };
  },
};
