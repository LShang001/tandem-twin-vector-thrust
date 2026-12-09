// 面板：速度矢量（俯视罗盘 + 实际/目标速度矢量对比）
import { fitCanvas } from '../charts.js';
import { put } from '../core.js';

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

    function draw() {
      const { c, w, h } = fitCanvas(cv);
      const cs = getComputedStyle(document.documentElement);
      const col = (n, fb) => cs.getPropertyValue(n).trim() || fb;
      const light = document.documentElement.dataset.theme === 'light';
      const t = ctx.state.tele || {};
      const vel = t['7'] || {}, tv = t['11'] || {}, att = t['3'] || {};
      const vn = vel.vel_n_ms || 0, ve = vel.vel_e_ms || 0;
      const tn = tv.target_vx_ms || 0, te = tv.target_vy_ms || 0;
      const gs = Math.hypot(vn, ve), tgs = Math.hypot(tn, te);
      const trk = gs > 0.05 ? (Math.atan2(ve, vn) * 180 / Math.PI + 360) % 360 : null;
      const yaw = att.heading_deg || 0;

      c.clearRect(0, 0, w, h);
      const cx = w / 2, cy = h / 2;
      const R = Math.min(w, h) * 0.44;
      // 罗盘
      c.strokeStyle = light ? 'rgba(20,40,70,.25)' : 'rgba(255,255,255,.12)';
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
      // 机头方向
      const ya = yaw * Math.PI / 180;
      c.strokeStyle = col('--warn', '#f59e0b');
      c.lineWidth = 2;
      c.beginPath();
      c.moveTo(cx, cy);
      c.lineTo(cx + Math.sin(ya) * R * 0.3, cy - Math.cos(ya) * R * 0.3);
      c.stroke();

      // 速度矢量（北向上）
      const maxV = Math.max(2, gs, tgs) * 1.15;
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
      if (tgs > 0.05) vec(tn, te, col('--warn', '#f59e0b'), true);
      if (gs > 0.05) vec(vn, ve, col('--cyan', '#22d3ee'), false);

      put(q('gs'), gs.toFixed(2) + '<i>m/s</i>');
      put(q('trk'), trk === null ? '—' : trk.toFixed(0) + '<i>°</i>');
      put(q('vz'), (vel.vel_up_ms || 0).toFixed(2) + '<i>m/s</i>');
      put(q('tgs'), tgs.toFixed(2) + '<i>m/s</i>');
    }

    const off = ctx.onTick(draw);
    const onResize = () => draw();
    window.addEventListener('resize', onResize);
    draw();
    return () => { off(); window.removeEventListener('resize', onResize); };
  },
};
