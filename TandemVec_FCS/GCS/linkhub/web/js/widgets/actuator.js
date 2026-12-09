// 面板：执行器输出（纵列双发核心——上下摆角、前后电机、差速、饱和告警）
// 数据源：0xF1 执行器帧 + 0x21 姿态控制输出
import { num, esc } from '../core.js';

const VANE_LIMIT = 15;   // 摆角机械限位 ±15°（models/aircraft-model.json）

export default {
  id: 'actuator', name: '执行器输出', group: '监控', need: 'monitor', w: 5, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="act-wrap">
        <canvas class="act-gauge" style="width:100%;height:150px;display:block"></canvas>
        <div class="act-rows">
          <div class="act-row"><small>上摆 δf</small>
            <span class="act-bar"><i data-k="df"></i><em class="mid"></em></span>
            <b data-k="dfv">—</b></div>
          <div class="act-row"><small>下摆 δt</small>
            <span class="act-bar"><i data-k="dt"></i><em class="mid"></em></span>
            <b data-k="dtv">—</b></div>
          <div class="act-row"><small>前电机</small>
            <span class="act-bar pct"><i data-k="m1"></i></span>
            <b data-k="m1v">—</b></div>
          <div class="act-row"><small>后电机</small>
            <span class="act-bar pct"><i data-k="m2"></i></span>
            <b data-k="m2v">—</b></div>
          <div class="act-row"><small>差速 Δω</small>
            <span class="act-bar"><i data-k="dw"></i><em class="mid"></em></span>
            <b data-k="dwv">—</b></div>
        </div>
        <div class="act-sat">
          <span class="sat-chip" data-k="s1">δf 饱和</span>
          <span class="sat-chip" data-k="s2">δt 饱和</span>
          <span class="sat-chip" data-k="s3">Δω 饱和</span>
        </div>
        <div class="act-ctrl">
          <div class="kv"><span>控制滚转</span><b data-k="cr">—</b></div>
          <div class="kv"><span>控制俯仰</span><b data-k="cp">—</b></div>
          <div class="kv"><span>控制偏航</span><b data-k="cy">—</b></div>
          <div class="kv"><span>控制油门</span><b data-k="ct">—</b></div>
        </div>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const cv = el.querySelector('canvas');

    // 摆角表：双轴摆角可视化（左右两片摆面，绕轴偏转）
    function drawGauge(a) {
      const dpr = window.devicePixelRatio || 1;
      const w = cv.clientWidth || 400, h = cv.clientHeight || 150;
      if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) {
        cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
      }
      const c = cv.getContext('2d');
      c.setTransform(dpr, 0, 0, dpr, 0, 0);
      c.clearRect(0, 0, w, h);
      const cs = getComputedStyle(document.documentElement);
      const col = (n, fb) => cs.getPropertyValue(n).trim() || fb;
      const fg = col('--muted', '#7f8dab'), dim = col('--dim', '#586684');
      const cy = h * 0.52, cx = w / 2;
      const R = Math.min(w * 0.42, h * 0.42);
      // 机体（俯视：上摆在机头、下摆在机尾）
      c.strokeStyle = dim; c.lineWidth = 1;
      c.beginPath(); c.moveTo(cx, cy - R); c.lineTo(cx, cy + R); c.stroke();
      c.fillStyle = dim;
      c.font = '10px "Cascadia Mono",Consolas,monospace';
      c.fillText('机头', cx + 6, cy - R + 10);
      c.fillText('机尾', cx + 6, cy + R - 2);
      // 两片摆面
      const draw = (y, ang, label, color) => {
        const a = ang * Math.PI / 180;
        const len = R * 0.62;
        const x0 = cx - len * Math.cos(a), y0 = y - len * Math.sin(a);
        const x1 = cx + len * Math.cos(a), y1 = y + len * Math.sin(a);
        c.strokeStyle = color; c.lineWidth = 3; c.lineCap = 'round';
        c.beginPath(); c.moveTo(x0, y0); c.lineTo(x1, y1); c.stroke();
        c.lineCap = 'butt';
        // 限位弧
        c.strokeStyle = dim; c.lineWidth = 1;
        const lim = VANE_LIMIT * Math.PI / 180;
        c.beginPath(); c.arc(cx, y, len, -lim, lim); c.stroke();
        c.beginPath(); c.arc(cx, y, len, Math.PI - lim, Math.PI + lim); c.stroke();
        c.fillStyle = fg;
        c.fillText(`${label} ${ang >= 0 ? '+' : ''}${ang.toFixed(1)}°`, 8, y + 4);
      };
      draw(cy - R * 0.34, a.tvc_upper_deg || 0, '上摆', col('--cyan', '#22d3ee'));
      draw(cy + R * 0.34, a.tvc_lower_deg || 0, '下摆', col('--ok', '#22c55e'));
    }

    const setBar = (k, frac) => {
      const el2 = q(k);
      el2.style.width = `${Math.max(0, Math.min(1, frac)) * 100}%`;
    };
    const setMid = (k, frac) => {
      // 双向条：frac∈[-1,1]，从中点向两侧
      const el2 = q(k);
      const w = Math.abs(frac) * 50;
      el2.style.width = `${w}%`;
      el2.style.left = frac >= 0 ? '50%' : `${50 - w}%`;
    };

    const render = () => {
      const t = ctx.state.tele || {};
      const a = t['241'] || {};   // 0xF1
      const c = t['33'] || {};    // 0x21
      drawGauge(a);
      const df = a.tvc_upper_deg ?? 0, dt = a.tvc_lower_deg ?? 0;
      setMid('df', df / VANE_LIMIT);
      setMid('dt', dt / VANE_LIMIT);
      q('dfv').textContent = `${df >= 0 ? '+' : ''}${num(df, 1)}°`;
      q('dtv').textContent = `${dt >= 0 ? '+' : ''}${num(dt, 1)}°`;
      const m1 = a.motor_front_pct ?? 0, m2 = a.motor_rear_pct ?? 0;
      setBar('m1', m1 / 100); setBar('m2', m2 / 100);
      q('m1v').textContent = `${num(m1, 1)}%`;
      q('m2v').textContent = `${num(m2, 1)}%`;
      const dw = a.dw ?? 0;
      setMid('dw', dw);
      q('dwv').textContent = num(dw, 3);
      q('s1').classList.toggle('on', !!a.sat_df);
      q('s2').classList.toggle('on', !!a.sat_dt);
      q('s3').classList.toggle('on', !!a.sat_dw);
      q('cr').textContent = `${num(c.ctrl_roll_dps2, 1)} °/s²`;
      q('cp').textContent = `${num(c.ctrl_pitch_dps2, 1)} °/s²`;
      q('cy').textContent = `${num(c.ctrl_yaw_dps2, 1)} °/s²`;
      q('ct').textContent = `${num(c.ctrl_thr_pct, 1)} %`;
    };
    const off = ctx.onTick(render);
    const onResize = () => render();
    window.addEventListener('resize', onResize);
    render();
    return () => { off(); window.removeEventListener('resize', onResize); };
  },
};
