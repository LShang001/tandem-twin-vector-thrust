// 姿态 3D：垂直起降火箭（纯 Canvas 2D，无外部依赖）。
// 机体坐标 NED：x 前 / y 右 / z 下；箭体轴沿 -z 向上。

import { currentTheme } from './core.js';
import { fitCanvas } from './charts.js';

function rotBody(roll, pitch, yaw) {
  const r = roll * Math.PI / 180, p = pitch * Math.PI / 180, y = yaw * Math.PI / 180;
  const cr = Math.cos(r), sr = Math.sin(r);
  const cp = Math.cos(p), sp = Math.sin(p);
  const cy = Math.cos(y), sy = Math.sin(y);
  return [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
}
function mul(m, v) {
  return [
    m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
    m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
    m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
  ];
}
function norm3(v) {
  const l = Math.hypot(v[0], v[1], v[2]) || 1;
  return [v[0] / l, v[1] / l, v[2] / l];
}

// 回转体母线 profile: [z, r, kind]；相邻两点之间生成一段圆台面
const ROCKET = (() => {
  const seg = 28, TAU = Math.PI * 2;
  const profile = [
    [-2.05, 0.000, 'tip'],
    [-1.96, 0.095, 'nose'],
    [-1.80, 0.190, 'nose'],
    [-1.60, 0.262, 'nose'],
    [-1.40, 0.305, 'nose'],
    [-1.22, 0.320, 'nose'],
    [-1.22, 0.320, 'band'],
    [-1.08, 0.320, 'band'],
    [-1.08, 0.320, 'body'],
    [0.06, 0.320, 'body'],
    [0.06, 0.326, 'glow'],
    [0.17, 0.326, 'glow'],
    [0.17, 0.320, 'body2'],
    [0.62, 0.320, 'body2'],
    [0.62, 0.332, 'inter'],
    [0.80, 0.332, 'inter'],
    [0.80, 0.320, 'stage2'],
    [1.34, 0.320, 'stage2'],
    [1.34, 0.312, 'tail'],
    [1.62, 0.250, 'tail'],
    [1.62, 0.200, 'nozzle'],
    [1.92, 0.265, 'nozzle'],
    [1.92, 0.225, 'mouthIn'],
    [1.70, 0.170, 'mouthIn'],
    [1.70, 0.000, 'throat'],
  ];
  const faces = [];
  for (let k = 0; k < profile.length - 1; k++) {
    const [z1, r1, kind] = profile[k];
    const [z2, r2] = profile[k + 1];
    const dz = z2 - z1, dr = r2 - r1;
    const nr = Math.abs(dz) || 1e-6, nz = -dr;
    for (let i = 0; i < seg; i++) {
      const a0 = i / seg * TAU, a1 = (i + 1) / seg * TAU, am = (a0 + a1) / 2;
      const p0 = [Math.cos(a0) * r1, Math.sin(a0) * r1, z1];
      const p1 = [Math.cos(a1) * r1, Math.sin(a1) * r1, z1];
      const p2 = [Math.cos(a1) * r2, Math.sin(a1) * r2, z2];
      const p3 = [Math.cos(a0) * r2, Math.sin(a0) * r2, z2];
      const pts = r1 < 1e-6 ? [p0, p2, p3] : (r2 < 1e-6 ? [p0, p1, p2] : [p0, p1, p2, p3]);
      faces.push({ pts, kind, seg: i, n: norm3([Math.cos(am) * nr, Math.sin(am) * nr, nz]) });
    }
  }
  const fins = [];
  for (const [sx, sy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
    fins.push({
      pts: [[sx * 0.30, sy * 0.30, 1.32], [sx * 0.74, sy * 0.74, 1.62],
        [sx * 0.74, sy * 0.74, 1.86], [sx * 0.30, sy * 0.30, 1.60]],
      kind: 'fin',
    });
  }
  const gridFins = [];
  for (const [sx, sy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
    gridFins.push({
      pts: [[sx * 0.31, sy * 0.31, -0.42], [sx * 0.66, sy * 0.66, -0.42],
        [sx * 0.66, sy * 0.66, -0.04], [sx * 0.31, sy * 0.31, -0.04]],
      kind: 'gridfin',
    });
  }
  const legs = [];
  for (const [sx, sy] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
    const d = Math.SQRT1_2;
    legs.push({ a: [sx * d * 0.30, sy * d * 0.30, 1.24], b: [sx * d * 0.78, sy * d * 0.78, 2.02] });
    legs.push({ a: [sx * d * 0.26, sy * d * 0.26, 1.58], b: [sx * d * 0.56, sy * d * 0.56, 2.00] });
    legs.push({ a: [sx * d * 0.72, sy * d * 0.72, 2.02], b: [sx * d * 0.88, sy * d * 0.88, 2.02], pad: true });
  }
  return { faces, fins, gridFins, legs, tipZ: -2.05, nozZ: 1.92 };
})();

function pal() {
  const light = currentTheme() === 'light';
  return light ? {
    bg0: '#eef3fb', bg1: '#e7eef9', bg2: '#dfe9f7',
    star: 0, grid: 'rgba(30,60,100,.16)', gridAxis: 'rgba(14,116,144,.45)',
    bodyBase: [126, 142, 168], darkBase: [58, 68, 88],
    glowRGB: [14, 116, 144], glowRGBCss: 'rgba(14,116,144,.85)',
    seam: 'rgba(20,40,70,.22)', legStroke: 'rgba(52,66,90,.9)',
    readoutBg: 'rgba(255,255,255,.72)',
    edge: 'rgba(40,60,90,.38)', shade: [0.72, 0.55],
    shadow: 'rgba(20,40,70,.20)', compass: 'rgba(20,40,70,.18)',
    fg: 'rgba(22,35,58,.55)', accent: '#b45309', rim: 'rgba(14,116,144,.35)',
  } : {
    bg0: '#070b14', bg1: '#0a1220', bg2: '#0b1526',
    star: 0.45, grid: 'rgba(120,150,190,.10)', gridAxis: 'rgba(34,211,238,.30)',
    bodyBase: [196, 208, 226], darkBase: [38, 46, 62],
    glowRGB: [34, 211, 238], glowRGBCss: 'rgba(34,211,238,.9)',
    seam: 'rgba(255,255,255,.16)', legStroke: 'rgba(186,202,224,.92)',
    readoutBg: 'rgba(8,14,24,.72)',
    edge: 'rgba(10,16,28,.6)', shade: [0.34, 0.66],
    shadow: 'rgba(0,0,0,.55)', compass: 'rgba(255,255,255,.12)',
    fg: 'rgba(233,238,251,.55)', accent: '#f59e0b', rim: 'rgba(34,211,238,.28)',
  };
}

function drawStars(c, w, h, alpha) {
  if (alpha <= 0) return;
  let s = 20261209;
  const rnd = () => (s = (s * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff;
  for (let i = 0; i < 110; i++) {
    const x = rnd() * w, y = rnd() * h * 0.6, r = rnd() * 1.1 + 0.22;
    const a = rnd() * alpha + 0.08;
    c.fillStyle = `rgba(176,205,255,${a.toFixed(3)})`;
    c.beginPath(); c.arc(x, y, r, 0, Math.PI * 2); c.fill();
  }
}

/**
 * 创建姿态视图。
 * @returns {{draw(att, armed):void, resize():void}}
 */
export function createAttitude(canvas) {
  let last = { roll: 0, pitch: 0, yaw: 0, armed: false };

  function draw(att = {}, armed = false) {
    last = { roll: att.roll_deg || 0, pitch: att.pitch_deg || 0,
      yaw: att.heading_deg || 0, armed };
    const { c, w, h } = fitCanvas(canvas);
    const p = pal();
    c.clearRect(0, 0, w, h);
    const bg = c.createLinearGradient(0, 0, 0, h);
    bg.addColorStop(0, p.bg0); bg.addColorStop(0.55, p.bg1); bg.addColorStop(1, p.bg2);
    c.fillStyle = bg; c.fillRect(0, 0, w, h);
    drawStars(c, w, h, p.star);

    const Rm = rotBody(last.roll, last.pitch, last.yaw);
    const cx = w / 2, cy = h * 0.48;
    const scale = Math.min(w * 0.30, h * 0.20);
    const az = -38 * Math.PI / 180, el = 22 * Math.PI / 180;
    const ca = Math.cos(az), sa = Math.sin(az), ce = Math.cos(el), se = Math.sin(el);

    function project(world) {
      const x = world[0], y = world[1], z = -world[2];
      const x1 = x * ca - y * sa, y1 = x * sa + y * ca;
      const sy = y1 * se + z * ce, depth = y1 * ce - z * se;
      return [cx + x1 * scale, cy - sy * scale, depth];
    }
    function paintPoly(pts, fill, stroke, lw = 0.7) {
      c.beginPath();
      pts.forEach((pt, i) => (i ? c.lineTo(pt[0], pt[1]) : c.moveTo(pt[0], pt[1])));
      c.closePath();
      if (fill) { c.fillStyle = fill; c.fill(); }
      if (stroke) { c.strokeStyle = stroke; c.lineWidth = lw; c.stroke(); }
    }
    function ring(r, z, stroke, lw = 1, dash = null) {
      c.beginPath();
      for (let i = 0; i <= 64; i++) {
        const a = i / 64 * Math.PI * 2;
        const pt = project([Math.cos(a) * r, Math.sin(a) * r, z]);
        i ? c.lineTo(pt[0], pt[1]) : c.moveTo(pt[0], pt[1]);
      }
      c.strokeStyle = stroke; c.lineWidth = lw;
      if (dash) c.setLineDash(dash);
      c.stroke();
      if (dash) c.setLineDash([]);
    }

    // 全息底座
    const R0 = 2.55;
    const sh = project([0, 0, 0]);
    const shR = R0 * scale;
    const sg = c.createRadialGradient(sh[0], sh[1], 1, sh[0], sh[1], shR * 1.25);
    sg.addColorStop(0, p.shadow); sg.addColorStop(1, 'rgba(0,0,0,0)');
    c.save();
    c.translate(sh[0], sh[1]); c.scale(1, 0.4);
    c.fillStyle = sg;
    c.beginPath(); c.arc(0, 0, shR * 1.25, 0, Math.PI * 2); c.fill();
    c.restore();
    for (const r of [0.75, 1.5, 2.25]) ring(r, 0, p.grid, 1);
    ring(R0, 0, p.gridAxis, 1.4);
    ring(R0 + 0.16, 0, p.grid, 1, [3, 5]);
    for (let k = 0; k < 12; k++) {
      const a = k / 12 * Math.PI * 2;
      const p0 = project([Math.cos(a) * 0.75, Math.sin(a) * 0.75, 0]);
      const p1 = project([Math.cos(a) * R0, Math.sin(a) * R0, 0]);
      const p2 = project([Math.cos(a) * (R0 + 0.2), Math.sin(a) * (R0 + 0.2), 0]);
      c.strokeStyle = k % 3 === 0 ? p.gridAxis : p.grid;
      c.lineWidth = k % 3 === 0 ? 1.2 : 1;
      c.beginPath(); c.moveTo(p0[0], p0[1]); c.lineTo(p1[0], p1[1]); c.stroke();
      c.strokeStyle = p.gridAxis; c.lineWidth = 1.6;
      c.beginPath(); c.moveTo(p1[0], p1[1]); c.lineTo(p2[0], p2[1]); c.stroke();
    }
    c.font = '10px "Cascadia Mono",Consolas,monospace';
    c.fillStyle = p.fg;
    [['N', 0], ['E', 90], ['S', 180], ['W', 270]].forEach(([s, deg]) => {
      const a = deg * Math.PI / 180;
      const pt = project([Math.cos(a) * (R0 + 0.42), Math.sin(a) * (R0 + 0.42), 0]);
      c.fillText(s, pt[0] - 3, pt[1] + 3);
    });

    const light = norm3([-0.40, -0.50, -0.77]);
    const viewDir = norm3([-Math.sin(az) * Math.cos(el), -Math.cos(az) * Math.cos(el), Math.sin(el)]);

    // 羽流
    const now = performance.now() / 1000;
    const flick = 0.92 + 0.08 * Math.sin(now * 31) * Math.sin(now * 17);
    const power = (last.armed ? 1.0 : 0.28) * flick;
    const noz = project([0, 0, ROCKET.nozZ]);
    const plumeEnd = project([0, 0, ROCKET.nozZ + 1.5 + power * 0.9]);
    if (plumeEnd[1] > h - 8) plumeEnd[1] = h - 8;
    const pw = 0.27 * scale;
    const pg = c.createLinearGradient(noz[0], noz[1], plumeEnd[0], plumeEnd[1]);
    pg.addColorStop(0, `rgba(255,246,214,${(0.95 * power).toFixed(3)})`);
    pg.addColorStop(0.18, `rgba(255,178,84,${(0.80 * power).toFixed(3)})`);
    pg.addColorStop(0.55, `rgba(120,190,255,${(0.38 * power).toFixed(3)})`);
    pg.addColorStop(1, 'rgba(60,120,255,0)');
    c.beginPath();
    c.moveTo(noz[0] - pw, noz[1]);
    c.lineTo(noz[0] + pw, noz[1]);
    c.lineTo(plumeEnd[0] + pw * 0.15, plumeEnd[1]);
    c.lineTo(plumeEnd[0] - pw * 0.15, plumeEnd[1]);
    c.closePath();
    c.fillStyle = pg; c.fill();
    const hg = c.createRadialGradient(noz[0], noz[1], 1, noz[0], noz[1], pw * 2.6);
    hg.addColorStop(0, `rgba(255,214,150,${(0.55 * power).toFixed(3)})`);
    hg.addColorStop(1, 'rgba(255,150,60,0)');
    c.fillStyle = hg;
    c.beginPath(); c.arc(noz[0], noz[1], pw * 2.6, 0, Math.PI * 2); c.fill();

    // 面片按深度排序
    const items = [];
    function pushFace(pts, n, kind, extra) {
      const wp = pts.map((pt) => mul(Rm, pt));
      const wn = norm3(mul(Rm, n));
      let sx = 0, sy = 0, sz = 0;
      for (const pt of wp) { sx += pt[0]; sy += pt[1]; sz += pt[2]; }
      const inv = 1 / wp.length;
      const center = project([sx * inv, sy * inv, sz * inv]);
      const facing = wn[0] * viewDir[0] + wn[1] * viewDir[1] + wn[2] * viewDir[2];
      const lam = Math.max(0, -(wn[0] * light[0] + wn[1] * light[1] + wn[2] * light[2]));
      items.push({ depth: center[2], facing, pts: wp.map(project), kind, lam, ...(extra || {}) });
    }
    for (const f of ROCKET.faces) pushFace(f.pts, f.n, f.kind, { seg: f.seg });
    for (const f of ROCKET.fins) pushFace(f.pts, [0.001, 0, 1], 'fin');
    for (const f of ROCKET.gridFins) pushFace(f.pts, [0.001, 0, 1], 'gridfin');
    items.sort((a, b) => a.depth - b.depth);

    const B = p.bodyBase, D = p.darkBase;
    for (const it of items) {
      let base = B, emissive = 0;
      switch (it.kind) {
        case 'tip': base = [28, 34, 48]; break;
        case 'nose': base = B.map((v) => Math.min(255, v + 16)); break;
        case 'band': base = D; break;
        case 'glow': base = p.glowRGB; emissive = 1; break;
        case 'body2': base = B.map((v) => Math.round(v * 0.93)); break;
        case 'inter': base = [58, 68, 88]; break;
        case 'stage2': base = B.map((v) => Math.round(v * 0.84)); break;
        case 'tail': base = [44, 52, 68]; break;
        case 'nozzle': base = [74, 82, 98]; break;
        case 'mouthIn': base = [120, 62, 34]; break;
        case 'throat': base = [255, 206, 140]; emissive = 0.8; break;
        case 'fin': base = [34, 42, 58]; break;
        case 'gridfin': base = [52, 62, 82]; break;
      }
      const shade = emissive ? 1 : (p.shade[0] + (p.shade[1] * it.lam) / 0.66);
      const col = base.map((v) => Math.round(Math.min(255, v * shade)));
      let edge = it.facing > 0 ? p.edge : 'rgba(0,0,0,0)';
      if (it.kind === 'glow') edge = p.glowRGBCss;
      if (it.kind === 'fin' || it.kind === 'gridfin') edge = p.rim;
      paintPoly(it.pts, `rgb(${col[0]},${col[1]},${col[2]})`, edge, it.kind === 'glow' ? 1 : 0.6);
      if ((it.kind === 'body' || it.kind === 'body2' || it.kind === 'stage2')
        && it.seg % 4 === 0 && it.pts.length === 4) {
        c.strokeStyle = p.seam; c.lineWidth = 0.8;
        c.beginPath(); c.moveTo(it.pts[3][0], it.pts[3][1]); c.lineTo(it.pts[0][0], it.pts[0][1]);
        c.stroke();
      }
      if (it.kind === 'gridfin' && it.pts.length === 4) {
        c.strokeStyle = p.rim; c.lineWidth = 0.7;
        for (let q = 1; q < 4; q++) {
          const f = q / 4;
          const ax = it.pts[0][0] + (it.pts[1][0] - it.pts[0][0]) * f;
          const ay = it.pts[0][1] + (it.pts[1][1] - it.pts[0][1]) * f;
          const bx = it.pts[3][0] + (it.pts[2][0] - it.pts[3][0]) * f;
          const by = it.pts[3][1] + (it.pts[2][1] - it.pts[3][1]) * f;
          c.beginPath(); c.moveTo(ax, ay); c.lineTo(bx, by); c.stroke();
        }
      }
      if (it.kind === 'glow') {
        c.strokeStyle = p.glowRGBCss; c.globalAlpha = 0.35; c.lineWidth = 3.2;
        c.beginPath();
        c.moveTo(it.pts[0][0], it.pts[0][1]); c.lineTo(it.pts[3][0], it.pts[3][1]);
        c.stroke();
        c.globalAlpha = 1;
      }
    }

    // 着陆腿
    for (const L of ROCKET.legs) {
      const pa = project(mul(Rm, L.a)), pb = project(mul(Rm, L.b));
      c.strokeStyle = p.legStroke; c.lineWidth = L.pad ? 4.2 : 2.4;
      c.lineCap = 'round';
      c.beginPath(); c.moveTo(pa[0], pa[1]); c.lineTo(pb[0], pb[1]); c.stroke();
      c.strokeStyle = p.rim; c.lineWidth = 0.8;
      c.beginPath(); c.moveTo(pa[0], pa[1]); c.lineTo(pb[0], pb[1]); c.stroke();
      c.lineCap = 'butt';
    }

    // 舷窗
    const win = project(mul(Rm, [0.215, 0, -1.48]));
    const wg = c.createRadialGradient(win[0], win[1], 0.5, win[0], win[1], 9);
    wg.addColorStop(0, p.glowRGBCss);
    wg.addColorStop(1, 'rgba(0,0,0,0)');
    c.fillStyle = wg;
    c.beginPath(); c.arc(win[0], win[1], 9, 0, Math.PI * 2); c.fill();
    c.fillStyle = '#eaf6ff';
    c.beginPath(); c.arc(win[0], win[1], 2.1, 0, Math.PI * 2); c.fill();

    // 机头方向
    const tip = project(mul(Rm, [0, 0, ROCKET.tipZ]));
    const fwd = project(mul(Rm, [0.95, 0, ROCKET.tipZ]));
    c.strokeStyle = p.accent; c.lineWidth = 1.5;
    c.beginPath(); c.moveTo(tip[0], tip[1]); c.lineTo(fwd[0], fwd[1]); c.stroke();
    c.fillStyle = p.accent;
    c.beginPath(); c.arc(fwd[0], fwd[1], 2.4, 0, Math.PI * 2); c.fill();

    // 航向环
    const rx = w - 44, ry = h - 42, rr = 22;
    c.strokeStyle = p.compass; c.lineWidth = 1;
    c.beginPath(); c.arc(rx, ry, rr, 0, Math.PI * 2); c.stroke();
    const rAng = last.yaw * Math.PI / 180;
    c.strokeStyle = p.accent; c.lineWidth = 2;
    c.beginPath(); c.moveTo(rx, ry);
    c.lineTo(rx + Math.sin(rAng) * rr * 0.8, ry - Math.cos(rAng) * rr * 0.8);
    c.stroke();
    c.fillStyle = p.fg;
    c.font = '10px "Cascadia Mono",Consolas,monospace';
    c.fillText('N', rx - 3, ry - rr - 3);

    // 读数（带底衬，避免被羽流压住）
    c.font = '11px "Cascadia Mono",Consolas,monospace';
    const rd = [`R ${last.roll.toFixed(1)}°`, `P ${last.pitch.toFixed(1)}°`, `Y ${last.yaw.toFixed(1)}°`];
    const bw = 3 * 78 + 16, bh = 20, bx = 10, by = h - bh - 8;
    c.fillStyle = p.readoutBg;
    c.beginPath();
    if (c.roundRect) c.roundRect(bx, by, bw, bh, 8); else c.rect(bx, by, bw, bh);
    c.fill();
    c.fillStyle = p.fg;
    rd.forEach((s, i) => c.fillText(s, bx + 10 + i * 78, by + 14));
  }

  return { draw, resize: () => draw({ roll_deg: last.roll, pitch_deg: last.pitch,
    heading_deg: last.yaw }, last.armed) };
}
