/** @file velvec.js @module LinkHub/遥测
 * @brief 俯视速度罗盘。 @details 对照显示实际速度与目标速度。
 * @frame 北向上、东向右 @units 米每秒、度 */
// 坐标：北向上、东向右（NED 水平分量），航向北 0 东 90；符号约定见 MOD-002 §0。
// 缺测与有效零分开：速度（0x07）、目标速度（0x0B）、航向（0x03）缺测或过期时不画对应矢量/机头线，
// 读数显示「—」，不按 0 处理。
import { fitCanvas, markStale } from '../charts.js';
import { put, displayFrame, displayStale } from '../core.js';

export default {
  id: 'velvec', name: '速度矢量', group: '监控', need: 'monitor', w: 4, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <canvas style="width:100%;height:calc(100% - 58px);display:block"></canvas>
      <div class="metrics" style="grid-template-columns:repeat(4,minmax(0,1fr));margin-top:6px">
        <div class="metric"><small>地速</small><b data-k="gs">—</b></div>
        <div class="metric"><small>航迹角</small><b data-k="trk">—</b></div>
        <div class="metric"><small>升降</small><b data-k="vz">—</b></div>
        <div class="metric"><small>目标地速</small><b data-k="tgs">—</b></div>
      </div>`;
    const cv = el.querySelector('canvas');
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const fin = Number.isFinite;

    function draw() {
      const vel = !displayStale(7) && displayFrame(7) ? displayFrame(7) : {};
      const tv = !displayStale(11) && displayFrame(11) ? displayFrame(11) : {};
      const att = !displayStale(3) && displayFrame(3) ? displayFrame(3) : {};
      markStale(el, !!displayFrame(7) && displayStale(7));
      const hasV = fin(vel.vel_n_ms) && fin(vel.vel_e_ms);
      const hasT = fin(tv.target_vx_ms) && fin(tv.target_vy_ms);
      const vn = hasV ? vel.vel_n_ms : 0, ve = hasV ? vel.vel_e_ms : 0;
      const tn = hasT ? tv.target_vx_ms : 0, te = hasT ? tv.target_vy_ms : 0;
      const gs = hasV ? Math.hypot(vn, ve) : null;
      const tgs = hasT ? Math.hypot(tn, te) : null;
      const trk = gs !== null && gs > 0.05 ? (Math.atan2(ve, vn) * 180 / Math.PI + 360) % 360 : null;
      const yaw = fin(att.heading_deg) ? att.heading_deg : null;

      put(q('gs'), gs === null ? '—' : gs.toFixed(2) + '<i>m/s</i>');
      put(q('trk'), trk === null ? '—' : trk.toFixed(0) + '<i>°</i>');
      put(q('vz'), fin(vel.vel_up_ms) ? vel.vel_up_ms.toFixed(2) + '<i>m/s</i>' : '—');
      put(q('tgs'), tgs === null ? '—' : tgs.toFixed(2) + '<i>m/s</i>');

      const { c, w, h } = fitCanvas(cv);
      if (!w || !h) return;
      const cs = getComputedStyle(document.documentElement);
      const col = (n, fb) => cs.getPropertyValue(n).trim() || fb;
      const light = document.documentElement.dataset.theme === 'light';

      c.clearRect(0, 0, w, h);
      const cx = w / 2, cy = h / 2;
      const R = Math.min(w, h) * 0.44;
      // 罗盘
      c.strokeStyle = light ? 'rgba(20,40,70,.38)' : 'rgba(255,255,255,.12)';
      c.lineWidth = 1;
      [0.33, 0.66, 1].forEach((f) => {
        c.beginPath(); c.arc(cx, cy, R * f, 0, Math.PI * 2); c.stroke();
      });
      for (let a = 0; a < 360; a += 30) {
        const ang = a * Math.PI / 180;
        c.beginPath();
        c.moveTo(cx + Math.sin(ang) * R * 0.92, cy - Math.cos(ang) * R * 0.92);
        c.lineTo(cx + Math.sin(ang) * R, cy - Math.cos(ang) * R);
        c.stroke();
      }
      c.fillStyle = light ? 'rgba(20,40,70,.6)' : 'rgba(233,238,251,.6)';
      c.font = '11px "Cascadia Mono",Consolas,monospace';
      c.textAlign = 'center';
      [['N', 0], ['E', 90], ['S', 180], ['W', 270]].forEach(([s, a]) => {
        const ang = a * Math.PI / 180;
        c.fillText(s, cx + Math.sin(ang) * R * 1.1, cy - Math.cos(ang) * R * 1.1 + 4);
      });
      // 机头方向（航向缺测时不画，不假定朝北）
      if (yaw !== null) {
        const ya = yaw * Math.PI / 180;
        c.strokeStyle = col('--warn', '#f59e0b');
        c.lineWidth = 2;
        c.beginPath();
        c.moveTo(cx, cy);
        c.lineTo(cx + Math.sin(ya) * R * 0.3, cy - Math.cos(ya) * R * 0.3);
        c.stroke();
      }

      // 速度矢量（北向上）
      const maxV = Math.max(2, gs || 0, tgs || 0) * 1.15;
      const toPx = (v) => (v / maxV) * R * 0.9;
      const vec = (n, e, color, dashed) => {
        const x = cx + toPx(e), y = cy - toPx(n);
        c.strokeStyle = color; c.lineWidth = 2.4;
        if (dashed) c.setLineDash([5, 4]);
        c.beginPath(); c.moveTo(cx, cy); c.lineTo(x, y); c.stroke();
        c.setLineDash([]);
        c.fillStyle = color;
        c.beginPath(); c.arc(x, y, 4, 0, Math.PI * 2); c.fill();
      };
      if (tgs !== null && tgs > 0.05) vec(tn, te, col('--warn', '#f59e0b'), true);
      if (gs !== null && gs > 0.05) vec(vn, ve, col('--cyan', '#22d3ee'), false);
      if (!hasV) {
        c.fillStyle = light ? 'rgba(20,40,70,.6)' : 'rgba(233,238,251,.6)';
        c.font = '12px "Segoe UI",sans-serif';
        c.fillText(displayFrame(7) ? '速度数据过期' : '等待速度帧（0x07）', cx, cy + R * 0.55);
      }
      c.textAlign = 'left';
    }

    const off = ctx.onTick(draw);
    const onResize = () => draw();
    window.addEventListener('resize', onResize);
    // 拖动面板改尺寸立即重绘；断链无 tick 时每秒复查过期
    const ro = new ResizeObserver(() => draw());
    ro.observe(cv);
    const staleTimer = setInterval(() => { if (!document.hidden) draw(); }, 1000);
    draw();
    return () => { off(); ro.disconnect(); clearInterval(staleTimer); window.removeEventListener('resize', onResize); };
  },
};
