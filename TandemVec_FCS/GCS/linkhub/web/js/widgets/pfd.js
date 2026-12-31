/**
 * @file pfd.js
 * @module LinkHub/遥测面板
 * @brief 将姿态和速度高度读数绘制到主飞行显示器。
 * @details 从实时快照或回放取样，姿态缺测时显示等待状态，其他读数独立判断缺测。
 * @theory N/A
 * @frame 使用解码后的欧拉角和北向、东向、向上速度；Canvas Y 轴向下。
 * @units 角度 deg，速度 m/s，高度 m。
 */
import { altitude } from '../altitude.js';
import { hasCurrentTelemetry, isStale } from '../core.js';
import { fitCanvas, markStale } from '../charts.js';

export default {
  id: 'pfd', name: '主飞行显示器', group: '监控', need: 'monitor', w: 6, h: 3,
  mount(el, ctx) {
    el.classList.add('pfd-body');
    el.innerHTML = '<canvas style="width:100%;height:100%;display:block"></canvas>'
      + '<div class="pfd-empty" role="status" hidden><b>等待姿态数据</b><span>收到有效姿态帧后显示飞行仪表</span></div>';
    const cv = el.querySelector('canvas');
    const empty = el.querySelector('.pfd-empty');

    function draw() {
      const t = ctx.state.tele || {};
      const replay = ctx.state.status?.replay?.on;
      const sample = t.replay || {};
      // 实时：每类帧单独判过期（0x03 姿态 / 0x05 高度 / 0x07 速度），过期的读数不再当实时值显示
      const attStale = !replay && isStale(3);
      const att = replay ? sample : (attStale ? {} : t['3'] || {});
      const alt = replay ? sample : (isStale(5) ? {} : t['5'] || {});
      const vel = replay ? sample : (isStale(7) ? {} : t['7'] || {});
      const { roll_deg: roll, pitch_deg: pitch } = att;
      const yaw = att.heading_deg ?? att.yaw_deg;
      const ok = hasCurrentTelemetry() && Number.isFinite(roll) && Number.isFinite(pitch);
      empty.hidden = ok;
      // 曾收到过姿态但已过期：空态文字改为「数据过期」并给面板去色
      const wasSeen = !replay && t['3'] && Number.isFinite(t['3'].roll_deg);
      const title = empty.querySelector('b');
      const tip = empty.querySelector('span');
      const expired = attStale && wasSeen;
      if (title) title.textContent = expired ? '数据过期' : '等待姿态数据';
      if (tip) tip.textContent = expired ? '姿态帧（0x03）超过 2 秒未更新' : '收到有效姿态帧后显示飞行仪表';
      markStale(el, expired, '数据过期');
      cv.style.visibility = empty.hidden ? 'visible' : 'hidden';
      if (!empty.hidden) return;
      const { c, w, h } = fitCanvas(cv);
      if (w < 140 || h < 60) return;
      const cs = getComputedStyle(document.documentElement);
      const col = (n, fb) => cs.getPropertyValue(n).trim() || fb;
      const light = document.documentElement.dataset.theme === 'light';
      const vspd = vel.vel_up_ms;
      const {value:altM, source:altSource} = altitude(alt);
      const gs = Number.isFinite(vel.vel_n_ms) && Number.isFinite(vel.vel_e_ms)
        ? Math.hypot(vel.vel_n_ms, vel.vel_e_ms) : null;

      c.clearRect(0, 0, w, h);
      const tapeW = Math.max(46, w * 0.13);
      const hdgH = Math.max(30, h * 0.15);
      const cx = w / 2, cy = hdgH + (h - hdgH) / 2;
      const R = Math.min(w - tapeW * 2 - 16, h - hdgH - 12) * 0.48;

      // ---------- 地平仪（圆形视窗） ----------
      c.save();
      c.beginPath();
      c.arc(cx, cy, R, 0, Math.PI * 2);
      c.clip();
      c.translate(cx, cy);
      c.rotate(-roll * Math.PI / 180);
      const ppd = R / 22;                     // 每度像素
      const off = pitch * ppd;
      const sky = c.createLinearGradient(0, -R * 3, 0, off);
      sky.addColorStop(0, light ? '#9cc4ee' : '#123a63');
      sky.addColorStop(1, light ? '#cfe3f8' : '#1f5a94');
      c.fillStyle = sky;
      c.fillRect(-R * 4, -R * 4 + off, R * 8, R * 4);
      const gnd = c.createLinearGradient(0, off, 0, R * 3);
      // 浅色地面带提亮为沙色：原深棕底上深棕刻度只有 ~2.3:1，看不清
      gnd.addColorStop(0, light ? '#c4ad8c' : '#4a3a28');
      gnd.addColorStop(1, light ? '#b39c7d' : '#2a2016');
      c.fillStyle = gnd;
      c.fillRect(-R * 4, off, R * 8, R * 4);
      c.strokeStyle = light ? '#3b2f1f' : '#e8eefc';
      c.lineWidth = 2;
      c.beginPath(); c.moveTo(-R * 4, off); c.lineTo(R * 4, off); c.stroke();
      c.lineWidth = 1.2;
      c.font = `${Math.max(9, R * 0.09)}px "Cascadia Mono",Consolas,monospace`;
      c.fillStyle = light ? '#3b2f1f' : '#e8eefc';
      c.textAlign = 'center';
      for (let d = -90; d <= 90; d += 5) {
        if (d === 0) continue;
        const y = off - d * ppd;
        if (Math.abs(y) > R * 1.2) continue;
        const major = d % 10 === 0;
        const len = major ? R * 0.26 : R * 0.13;
        c.beginPath(); c.moveTo(-len, y); c.lineTo(len, y); c.stroke();
        if (major) {
          c.fillText(String(Math.abs(d)), -len - R * 0.1, y + 3);
          c.fillText(String(Math.abs(d)), len + R * 0.1, y + 3);
        }
      }
      c.restore();
      // 视窗描边
      c.strokeStyle = light ? 'rgba(20,40,70,.35)' : 'rgba(255,255,255,.22)';
      c.lineWidth = 1.6;
      c.beginPath(); c.arc(cx, cy, R, 0, Math.PI * 2); c.stroke();

      // ---------- 横滚刻度弧 ----------
      c.save();
      c.translate(cx, cy);
      c.strokeStyle = light ? 'rgba(20,40,70,.55)' : 'rgba(233,238,251,.65)';
      c.fillStyle = c.strokeStyle;
      c.lineWidth = 1.4;
      const ticks = [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60];
      ticks.forEach((a) => {
        const ang = (a - 90) * Math.PI / 180;
        const r0 = R * 0.94, r1 = R * (a % 30 === 0 ? 1.02 : 0.98);
        c.beginPath();
        c.moveTo(Math.cos(ang) * r0, Math.sin(ang) * r0);
        c.lineTo(Math.cos(ang) * r1, Math.sin(ang) * r1);
        c.stroke();
      });
      // 横滚指针
      const ra = (roll - 90) * Math.PI / 180;
      c.fillStyle = col('--warn', '#f59e0b');
      c.beginPath();
      c.moveTo(Math.cos(ra) * R * 0.93, Math.sin(ra) * R * 0.93);
      c.lineTo(Math.cos(ra - 0.05) * R * 0.83, Math.sin(ra - 0.05) * R * 0.83);
      c.lineTo(Math.cos(ra + 0.05) * R * 0.83, Math.sin(ra + 0.05) * R * 0.83);
      c.closePath(); c.fill();
      c.restore();

      // ---------- 机体符号（固定） ----------
      c.strokeStyle = col('--warn', '#f59e0b');
      c.lineWidth = 3; c.lineCap = 'round';
      const aw = R * 0.42, ah = R * 0.07;
      c.beginPath();
      c.moveTo(cx - aw, cy); c.lineTo(cx - aw * 0.35, cy); c.lineTo(cx - aw * 0.35, cy + ah);
      c.moveTo(cx + aw, cy); c.lineTo(cx + aw * 0.35, cy); c.lineTo(cx + aw * 0.35, cy + ah);
      c.stroke();
      c.fillStyle = col('--warn', '#f59e0b');
      c.beginPath(); c.arc(cx, cy, 3, 0, Math.PI * 2); c.fill();
      c.lineCap = 'butt';

      // ---------- 航向带 ----------
      const hdY = hdgH * 0.5;
      c.save();
      c.beginPath(); c.rect(tapeW, 0, w - tapeW * 2, hdgH); c.clip();
      const hpp = (w - tapeW * 2) / 90;      // 每度像素
      c.strokeStyle = light ? 'rgba(20,40,70,.7)' : 'rgba(233,238,251,.7)';
      c.fillStyle = c.strokeStyle;
      c.lineWidth = 1.2;
      c.font = `${Math.min(13, Math.max(9, hdgH * 0.34))}px "Cascadia Mono",Consolas,monospace`;
      c.textAlign = 'center';
      const bw = Math.max(58, hdgH * 2.2);   // 读数框宽度，刻度要避开它
      for (let d = -180; d <= 540; d += 5) {
        if (!Number.isFinite(yaw)) break;
        const x = cx + (d - yaw) * hpp;
        if (x < tapeW + 6 || x > w - tapeW - 6) continue;
        if (Math.abs(x - cx) < bw / 2 + 14) continue;   // 避开读数框
        const dd = ((d % 360) + 360) % 360;
        const major = dd % 10 === 0;
        c.beginPath();
        c.moveTo(x, hdgH - (major ? hdgH * 0.30 : hdgH * 0.16));
        c.lineTo(x, hdgH);
        c.stroke();
        if (dd % 30 === 0) {
          const nm = { 0: 'N', 90: 'E', 180: 'S', 270: 'W' }[dd];
          const label = nm || String(dd);
          const tw = c.measureText(label).width;
          // 标签整体必须在带内，否则会被裁成半截
          if (x - tw / 2 > tapeW + 4 && x + tw / 2 < w - tapeW - 4) {
            c.fillText(label, x, hdgH * 0.46);
          }
        }
      }
      c.restore();
      // 航向读数框
      c.fillStyle = light ? '#ffffff' : '#0b1220';
      c.strokeStyle = col('--cyan', '#22d3ee');
      c.lineWidth = 1.4;
      const bh = hdgH * 0.66;
      c.beginPath();
      if (c.roundRect) c.roundRect(cx - bw / 2, hdgH - bh - 2, bw, bh, 5);
      else c.rect(cx - bw / 2, hdgH - bh - 2, bw, bh);
      c.fill(); c.stroke();
      c.fillStyle = col('--cyan', '#22d3ee');
      c.font = `600 ${Math.max(11, hdgH * 0.46)}px "Cascadia Mono",Consolas,monospace`;
      c.textAlign = 'center';
      const heading = Number.isFinite(yaw) ? (((yaw % 360) + 360) % 360).toFixed(0) + '°' : '—';
      c.fillText(heading, cx, hdgH - bh * 0.26 - 2);
      void hdY;

      // ---------- 速度带（左）/ 高度带（右） ----------
      const tape = (x, w2, val, step, major, label, color) => {
        const y0 = hdgH + 6, y1 = h - 6, hh = y1 - y0;
        c.fillStyle = light ? 'rgba(255,255,255,.82)' : 'rgba(10,16,28,.82)';
        c.fillRect(x, y0, w2, hh);
        c.save();
        c.beginPath(); c.rect(x, y0, w2, hh); c.clip();
        const ppx = hh / (step * 12);
        const mid = y0 + hh / 2;
        c.strokeStyle = light ? 'rgba(20,40,70,.68)' : 'rgba(233,238,251,.6)';
        c.fillStyle = c.strokeStyle;
        c.lineWidth = 1;
        c.font = `${Math.min(13, Math.max(9, w2 * 0.24))}px "Cascadia Mono",Consolas,monospace`;
        c.textAlign = 'right';
        const bh2 = Math.max(20, hh * 0.12);
        const start = Number.isFinite(val) ? Math.floor((val - step * 6) / step) * step : Infinity;
        for (let v = start; v <= val + step * 6; v += step) {
          const y = mid - (v - val) * ppx;
          const isMajor = Math.abs(v / major - Math.round(v / major)) < 1e-6;
          c.beginPath();
          c.moveTo(x + w2 - (isMajor ? w2 * 0.34 : w2 * 0.18), y);
          c.lineTo(x + w2, y);
          c.stroke();
          // 标签避开当前值读数框与顶部标题
          if (isMajor && Math.abs(y - mid) > bh2 * 0.9 && y > y0 + 22 && y < y1 - 6) {
            c.fillText(String(v), x + w2 - w2 * 0.4, y + 3);
          }
        }
        c.restore();
        // 当前值框
        c.fillStyle = light ? '#ffffff' : '#0b1220';
        c.strokeStyle = color; c.lineWidth = 1.4;
        c.beginPath();
        if (c.roundRect) c.roundRect(x + 2, mid - bh2 / 2, w2 - 4, bh2, 5);
        else c.rect(x + 2, mid - bh2 / 2, w2 - 4, bh2);
        c.fill(); c.stroke();
        c.fillStyle = color;
        c.font = `600 ${Math.min(18, Math.max(10, w2 * 0.28))}px "Cascadia Mono",Consolas,monospace`;
        c.textAlign = 'center';
        c.fillText(Number.isFinite(val) ? val.toFixed(1) : '—', x + w2 / 2, mid + 4);
        c.fillStyle = light ? 'rgba(20,40,70,.7)' : 'rgba(233,238,251,.62)';
        c.font = `${Math.min(12, Math.max(9, w2 * 0.22))}px "Segoe UI",sans-serif`;
        c.textAlign = 'center';
        c.fillText(label, x + w2 / 2, y0 + 13);
      };
      tape(0, tapeW, gs, 0.5, 2, '地速 m/s', col('--cyan', '#22d3ee'));
      tape(w - tapeW, tapeW, altM, 1, 5, altSource==='bar'?'气压 m':'高度 m', col('--ok', '#22c55e'));
      if (!Number.isFinite(vspd) || w < 320) return;

      // 升降速度指示（高度带旁的小箭头条）
      const vx = w - tapeW - 10, vy0 = hdgH + 10, vh = h - hdgH - 20;
      c.strokeStyle = light ? 'rgba(20,40,70,.45)' : 'rgba(233,238,251,.42)';
      c.lineWidth = 1;
      c.beginPath(); c.moveTo(vx, vy0); c.lineTo(vx, vy0 + vh); c.stroke();
      const vm = Math.max(-5, Math.min(5, vspd));
      const vy = vy0 + vh / 2 - (vm / 5) * (vh / 2);
      c.fillStyle = Math.abs(vspd) > 2 ? col('--warn', '#f59e0b') : col('--ok', '#22c55e');
      c.beginPath();
      c.moveTo(vx - 7, vy); c.lineTo(vx, vy - 5); c.lineTo(vx, vy + 5);
      c.closePath(); c.fill();
      c.font = `${Math.max(9, tapeW * 0.22)}px "Cascadia Mono",Consolas,monospace`;
      c.textAlign = 'right';
      c.fillText(`${vspd >= 0 ? '+' : ''}${vspd.toFixed(1)}`, vx - 9, vy + 3);
    }

    const off = ctx.onTick(draw);
    window.addEventListener('resize', draw);
    window.addEventListener('theme', draw);
    window.addEventListener('linkavailability', draw);
    // 拖动面板改尺寸时立即重绘（不等下一拍）；断链无 tick 时每秒复查过期
    const ro = new ResizeObserver(() => draw());
    ro.observe(el);
    const staleTimer = setInterval(() => { if (!document.hidden) draw(); }, 1000);
    draw();
    return () => {
      off();
      ro.disconnect();
      clearInterval(staleTimer);
      window.removeEventListener('resize', draw);
      window.removeEventListener('theme', draw);
      window.removeEventListener('linkavailability', draw);
    };
  },
};
