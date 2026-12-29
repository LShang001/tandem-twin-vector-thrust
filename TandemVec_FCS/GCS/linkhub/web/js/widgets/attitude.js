/** @file attitude.js @module LinkHub/遥测
 * @brief 展示姿态与角度。 @details 关联三维视图和标准视角预设。
 * @frame 沿用姿态遥测 @units 度 */
import { num, put, displayFrame, displayStale } from '../core.js';
import { createAttitude } from '../att3d.js';
import { markStale } from '../charts.js';

export default {
  id: 'attitude', name: '姿态', group: '监控', need: 'monitor', w: 4, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="att-wrap">
        <div class="att-toolbar">
          <span class="att-model-label">VTVL · NED</span>
          <div class="att-views" role="group" aria-label="三维模型视角">
            <button class="mini on" data-view="iso" aria-pressed="true" title="恢复等轴视角">等轴</button>
            <button class="mini" data-view="front" aria-pressed="false" title="正面观察">前视</button>
            <button class="mini" data-view="side" aria-pressed="false" title="侧向观察">侧视</button>
            <button class="mini" data-view="top" aria-pressed="false" title="俯视机体">顶视</button>
          </div>
        </div>
        <canvas class="att3d" role="img" aria-label="垂直起降火箭姿态，地面网格与北 N、东 E、下 D 导航方向"></canvas>
      </div>
      <div class="att-angles">
        <div class="ang"><small>ROLL 横滚</small><b data-k="roll">—</b></div>
        <div class="ang"><small>PITCH 俯仰</small><b data-k="pitch">—</b></div>
        <div class="ang"><small>YAW 航向</small><b data-k="yaw">—</b></div>
      </div>`;
    const cv = el.querySelector('canvas');
    const buttons = [...el.querySelectorAll('button[data-view]')];
    const view = createAttitude(cv, (name) => {
      buttons.forEach((button) => {
        const selected = button.dataset.view === name;
        button.classList.toggle('on', selected);
        button.setAttribute('aria-pressed', String(selected));
      });
    });
    const set = (k, v) => { put(el.querySelector(`[data-k=${k}]`), v); };
    const render = () => {
      const t = ctx.state.tele || {};
      const att = displayFrame(3) || {};
      const mode = displayFrame(6) || {};
      // 姿态帧（0x03）过期：模型半透明并标「数据过期」，读数保留最后值但面板去色
      const stale = displayStale(3);
      markStale(el, stale && att.roll_deg !== undefined);
      // 油门取执行器百分比通道均值，只用于渲染尾焰；执行器帧过期时不画尾焰
      const act = ctx.state.status?.replay?.on || displayStale(241) ? {} : (t['241'] || {});
      const pcts = Object.entries(act)
        .filter(([k, v]) => /_pct$/.test(k) && Number.isFinite(v))
        .map(([, v]) => v);
      const thr = pcts.length ? pcts.reduce((a, b) => a + b, 0) / pcts.length / 100 : 0;
      view.draw(att, !displayStale(6) && (mode.unlocked === true || mode.unlocked === 1), { thr, stale });
      set('roll', num(att.roll_deg, 2) + '<i>°</i>');
      set('pitch', num(att.pitch_deg, 2) + '<i>°</i>');
      set('yaw', num(att.heading_deg, 2) + '<i>°</i>');
    };
    const onViewClick = (ev) => {
      const button = ev.target.closest('button[data-view]');
      if (button) view.setView(button.dataset.view);
    };
    el.addEventListener('click', onViewClick);
    const off = ctx.onTick(render);
    const onResize = () => view.resize();
    window.addEventListener('resize', onResize);
    // WebSocket 断开时不再有 tick：每秒复查一次过期状态，让「数据过期」能显示出来
    const staleTimer = setInterval(() => { if (!document.hidden) render(); }, 1000);
    render();
    return () => {
      off();
      clearInterval(staleTimer);
      el.removeEventListener('click', onViewClick);
      window.removeEventListener('resize', onResize);
      view.destroy();
    };
  },
};
