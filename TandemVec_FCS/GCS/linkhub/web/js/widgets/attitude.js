// 面板：姿态（3D 火箭 + 三轴角度 + 视角预设）
// 3D 视图吃真实油门/差速/高度：羽流长度、喷管亮度差、接触阴影都随遥测动。
import { num, put } from '../core.js';
import { createAttitude } from '../att3d.js';

export default {
  id: 'attitude', name: '姿态', group: '监控', need: 'monitor', w: 4, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="att-wrap">
        <canvas class="att3d" style="width:100%;flex:1;min-height:120px;display:block"></canvas>
        <div class="att-views">
          <button class="mini" data-view="iso">等轴</button>
          <button class="mini" data-view="front">前</button>
          <button class="mini" data-view="side">侧</button>
          <button class="mini" data-view="top">顶</button>
        </div>
      </div>
      <div class="att-angles">
        <div class="ang"><small>ROLL 横滚</small><b data-k="roll">—</b></div>
        <div class="ang"><small>PITCH 俯仰</small><b data-k="pitch">—</b></div>
        <div class="ang"><small>YAW 航向</small><b data-k="yaw">—</b></div>
      </div>`;
    const cv = el.querySelector('canvas');
    const view = createAttitude(cv);
    const set = (k, v) => { put(el.querySelector(`[data-k=${k}]`), v); };
    const render = () => {
      const t = ctx.state.tele || {};
      const att = t['3'] || {};
      const mode = t['6'] || {};
      // 油门 = 执行器百分比通道均值；差速 = 最大最小差（归一）
      const act = t['241'] || {};
      const pcts = Object.entries(act)
        .filter(([k, v]) => /_pct$/.test(k) && typeof v === 'number')
        .map(([, v]) => v);
      const thr = pcts.length ? pcts.reduce((a, b) => a + b, 0) / pcts.length / 100 : 0;
      const diff = pcts.length > 1 ? (Math.max(...pcts) - Math.min(...pcts)) / 100 : 0;
      const altF = t['5'] || {};
      const alt = Number(altF.alt_fu_m ?? altF.alt_bar_m ?? 0) || 0;
      view.draw(att, !!mode.unlocked, { thr, diff, alt });
      set('roll', num(att.roll_deg, 2) + '<i>°</i>');
      set('pitch', num(att.pitch_deg, 2) + '<i>°</i>');
      set('yaw', num(att.heading_deg, 2) + '<i>°</i>');
    };
    el.addEventListener('click', (ev) => {
      const b = ev.target.closest('button[data-view]');
      if (b) view.setView(b.dataset.view);
    });
    const off = ctx.onTick(render);
    const onResize = () => view.resize();
    window.addEventListener('resize', onResize);
    render();
    return () => { off(); window.removeEventListener('resize', onResize); };
  },
};