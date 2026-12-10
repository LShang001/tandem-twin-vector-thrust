// 姿态 3D：垂直起降火箭（纯 Canvas 2D，无外部依赖）。
// 机体坐标 NED：x 前 / y 右 / z 下；箭体轴沿 -z 向上。
// 高级化：轨道相机（惯性/easing/预设视角）、金属渐变面片、俯仰梯、
// 航向刻度带、导航灯、推力羽流随油门、接触软阴影随高度。

import { currentTheme, getUiScale } from './core.js';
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
    [1.62, 0.286, 'tail'],
    // 尾部收口成平板：双喷管单独成几何，纵列双发要一眼看出是两个发动机
    [1.63, 0.286, 'tailplate'],
    [1.63, 0.000, 'tailplate'],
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
      kind: 'fin', sx, sy,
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

// 纵列双发的两个喷管：沿机身纵轴（世界 Y）前后各一个，锥形收口 + 唇口外翻
const NOZZLES = [
  { cy: -0.185, r0: 0.105, r1: 0.150 },
  { cy: 0.185, r0: 0.105, r1: 0.150 },
].map((n) => {
  const seg = 12, TAU = Math.PI * 2;
  const faces = [];
  const z0 = 1.60, z1 = 1.90;             // 喉部 → 出口
  for (let i = 0; i < seg; i++) {
    const a0 = i / seg * TAU, a1 = (i + 1) / seg * TAU, am = (a0 + a1) / 2;
    const at = (a, r) => [Math.cos(a) * r, n.cy + Math.sin(a) * r, 0];
    const p0 = at(a0, n.r0), p1 = at(a1, n.r0);
    const q0 = at(a0, n.r1), q1 = at(a1, n.r1);
    faces.push({
      pts: [[p0[0], p0[1], z0], [p1[0], p1[1], z0], [q1[0], q1[1], z1], [q0[0], q0[1], z1]],
      n: norm3([Math.cos(am), Math.sin(am), 0.55]), seg: i,
    });
  }
  // 出口内腔（暗色，透视能看到一点）
  const ring = [];
  for (let i = 0; i < seg; i++) {
    const a = i / seg * TAU;
    ring.push([Math.cos(a) * n.r1, n.cy + Math.sin(a) * n.r1, z1]);
  }
  return { ...n, faces, ring, z0, z1 };
});

// 级间分离环：纵列两级的分界，用一圈亮环点出来
const STAGE_RING = { z: 0.71, r: 0.334 };

// 预设视角：等轴 / 前 / 侧 / 顶（az 方位角、el 仰角，度）
const VIEWS = {
  iso: { az: -38, el: 22 },
  front: { az: 0, el: 6 },
  side: { az: -90, el: 6 },
  top: { az: -38, el: 78 },
};

function pal() {
  const light = currentTheme() === 'light';
  return light ? {
    bg0: '#f2f6fc', bg1: '#e9f0fa', bg2: '#dce7f5',
    star: 0, grid: 'rgba(30,60,100,.16)', gridAxis: 'rgba(14,116,144,.45)',
    bodyBase: [126, 142, 168], darkBase: [58, 68, 88],
    glowRGB: [14, 116, 144], glowRGBCss: 'rgba(14,116,144,.85)',
    seam: 'rgba(20,40,70,.22)', legStroke: 'rgba(52,66,90,.9)',
    readoutBg: 'rgba(255,255,255,.78)',
    edge: 'rgba(40,60,90,.38)', shade: [0.72, 0.55],
    shadow: 'rgba(20,40,70,.20)', compass: 'rgba(20,40,70,.30)',
    fg: 'rgba(22,35,58,.68)', accent: '#b45309', rim: 'rgba(14,116,144,.35)',
    ladder: 'rgba(22,35,58,.52)', tape: 'rgba(255,255,255,.66)',
    // 级间亮环 / 地面主环加亮 / 高光条：小面板里 .1 alpha 的线圈几乎看不见
    stageRing: 'rgba(14,116,144,.82)', gridStrong: 'rgba(14,116,144,.26)',
    specular: 'rgba(255,255,255,.55)',
    // 浅色暗角用蓝灰低 alpha：黑色 .28 会在白底上抹出一块脏灰弧
    vignette: 'rgba(30,50,80,.10)',
    hi: 1.28, lo: 0.62,
  } : {
    bg0: '#05080f', bg1: '#0a1220', bg2: '#0c1728',
    star: 0.55, grid: 'rgba(120,150,190,.13)', gridAxis: 'rgba(34,211,238,.38)',
    bodyBase: [206, 217, 233], darkBase: [40, 48, 66],
    glowRGB: [34, 211, 238], glowRGBCss: 'rgba(34,211,238,.9)',
    seam: 'rgba(255,255,255,.18)', legStroke: 'rgba(198,212,232,.95)',
    readoutBg: 'rgba(8,14,24,.78)',
    edge: 'rgba(10,16,28,.62)', shade: [0.30, 0.70],
    shadow: 'rgba(0,0,0,.60)', compass: 'rgba(255,255,255,.24)',
    fg: 'rgba(233,238,251,.66)', accent: '#f59e0b', rim: 'rgba(34,211,238,.34)',
    ladder: 'rgba(233,238,251,.46)', tape: 'rgba(8,14,24,.66)',
    stageRing: 'rgba(170,244,255,.92)', gridStrong: 'rgba(34,211,238,.30)',
    specular: 'rgba(255,255,255,.70)',
    vignette: 'rgba(0,0,0,.30)',
    hi: 1.46, lo: 0.40,
  };
}

function drawStars(c, w, h, alpha) {
  if (alpha <= 0) return;
  let s = 20261209;
  const rnd = () => (s = (s * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff;
  // 少而精：原来 110 颗在小面板里糊成噪点；改成 62 颗底星 + 6 颗带十字光芒的亮星
  for (let i = 0; i < 62; i++) {
    const x = rnd() * w, y = rnd() * h * 0.62, r = rnd() * 0.85 + 0.2;
    const a = rnd() * alpha + 0.06;
    c.fillStyle = `rgba(176,205,255,${a.toFixed(3)})`;
    c.beginPath(); c.arc(x, y, r, 0, Math.PI * 2); c.fill();
  }
  for (let i = 0; i < 6; i++) {
    const x = rnd() * w, y = rnd() * h * 0.5, r = 1.1 + rnd() * 0.7;
    const a = (alpha * 0.9).toFixed(3);
    const g = c.createRadialGradient(x, y, 0, x, y, r * 4.2);
    g.addColorStop(0, `rgba(216,234,255,${a})`);
    g.addColorStop(1, 'rgba(160,200,255,0)');
    c.fillStyle = g;
    c.beginPath(); c.arc(x, y, r * 4.2, 0, Math.PI * 2); c.fill();
    c.strokeStyle = `rgba(216,234,255,${(alpha * 0.5).toFixed(3)})`;
    c.lineWidth = 0.8;
    c.beginPath();
    c.moveTo(x - r * 3.2, y); c.lineTo(x + r * 3.2, y);
    c.moveTo(x, y - r * 3.2); c.lineTo(x, y + r * 3.2);
    c.stroke();
  }
}

/**
 * 创建姿态视图。
 * @param {HTMLCanvasElement} canvas 目标画布
 * @returns {{draw(att, armed, extra):void, resize():void, setView(name):void}}
 *   extra: {thr:0..1 油门, diff:0..1 差速, alt:m 高度}（缺省按 armed 估）
 */
export function createAttitude(canvas) {
  let last = { roll: 0, pitch: 0, yaw: 0, armed: false, thr: 0, diff: 0, alt: 0 };
  // 相机：目标值 + 当前值分离 → easing；拖拽给角速度 → 惯性衰减
  const cam = { az: VIEWS.iso.az, el: VIEWS.iso.el, tAz: VIEWS.iso.az, tEl: VIEWS.iso.el,
    zoom: 1, tZoom: 1, vaz: 0, vel: 0 };
  let drag = null;

  const onDown = (ev) => {
    drag = { x: ev.clientX, y: ev.clientY, t: performance.now() };
    cam.vaz = 0; cam.vel = 0;
    canvas.setPointerCapture?.(ev.pointerId);
  };
  const onMove = (ev) => {
    if (!drag) return;
    const k = 0.35 / getUiScale();
    const dx = (ev.clientX - drag.x) * k, dy = (ev.clientY - drag.y) * k;
    cam.tAz += dx; cam.tEl = Math.max(-8, Math.min(85, cam.tEl + dy));
    const dt = Math.max(8, performance.now() - drag.t);
    cam.vaz = dx / dt * 16; cam.vel = dy / dt * 16;
    drag = { x: ev.clientX, y: ev.clientY, t: performance.now() };
  };
  const onUp = () => { drag = null; };
  const onWheel = (ev) => {
    ev.preventDefault();
    cam.tZoom = Math.max(0.45, Math.min(2.6, cam.tZoom * (ev.deltaY > 0 ? 0.9 : 1.1)));
  };
  const onDbl = () => { cam.tAz = VIEWS.iso.az; cam.tEl = VIEWS.iso.el; cam.tZoom = 1; };
  canvas.addEventListener('pointerdown', onDown);
  canvas.addEventListener('pointermove', onMove);
  canvas.addEventListener('pointerup', onUp);
  canvas.addEventListener('pointercancel', onUp);
  canvas.addEventListener('wheel', onWheel, { passive: false });
  canvas.addEventListener('dblclick', onDbl);
  canvas.style.touchAction = 'none';
  canvas.style.cursor = 'grab';

  function draw(att = {}, armed = false, extra = {}) {
    last = {
      roll: att.roll_deg || 0, pitch: att.pitch_deg || 0,
      yaw: att.heading_deg || 0, armed,
      thr: Number.isFinite(extra.thr) ? extra.thr : (armed ? 0.6 : 0),
      diff: Number.isFinite(extra.diff) ? extra.diff : 0,
      alt: Number.isFinite(extra.alt) ? extra.alt : 0,
    };
    // 相机 easing + 惯性
    if (!drag) {
      cam.tAz += cam.vaz; cam.tEl = Math.max(-8, Math.min(85, cam.tEl + cam.vel));
      cam.vaz *= 0.92; cam.vel *= 0.92;
      if (Math.abs(cam.vaz) < 0.01) cam.vaz = 0;
      if (Math.abs(cam.vel) < 0.01) cam.vel = 0;
    }
    cam.az += (cam.tAz - cam.az) * 0.18;
    cam.el += (cam.tEl - cam.el) * 0.18;
    cam.zoom += (cam.tZoom - cam.zoom) * 0.18;

    const { c, w, h } = fitCanvas(canvas);
    const p = pal();
    c.clearRect(0, 0, w, h);
    const bg = c.createLinearGradient(0, 0, 0, h);
    bg.addColorStop(0, p.bg0); bg.addColorStop(0.55, p.bg1); bg.addColorStop(1, p.bg2);
    c.fillStyle = bg; c.fillRect(0, 0, w, h);
    drawStars(c, w, h, p.star);
    // 地平雾带 + 暗角：空间层次
    const fog = c.createLinearGradient(0, h * 0.52, 0, h * 0.78);
    fog.addColorStop(0, 'rgba(0,0,0,0)');
    fog.addColorStop(0.5, p.star ? 'rgba(70,110,170,.10)' : 'rgba(120,150,190,.14)');
    fog.addColorStop(1, 'rgba(0,0,0,0)');
    c.fillStyle = fog; c.fillRect(0, h * 0.52, w, h * 0.26);
    const vig = c.createRadialGradient(w / 2, h / 2, Math.min(w, h) * 0.35,
      w / 2, h / 2, Math.max(w, h) * 0.75);
    vig.addColorStop(0, 'rgba(0,0,0,0)'); vig.addColorStop(1, p.vignette);
    c.fillStyle = vig; c.fillRect(0, 0, w, h);

    const Rm = rotBody(last.roll, last.pitch, last.yaw);
    const cx = w / 2, cy = h * 0.47;
    // 按箭体全长反算缩放：-2.05…+1.94 共约 4 单位，必须整段落在画布内，
    // 否则喷管会被顶出画面、和底部读数条挤在一起（之前 h*0.265 就溢出 5%）。
    const MODEL_LEN = 4.0;
    const scale = Math.min(w * 0.34, (h * 0.88) / MODEL_LEN) * 0.97 * cam.zoom;
    const az = cam.az * Math.PI / 180, el = cam.el * Math.PI / 180;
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

    // 紧凑档：面板矮（<150px）时砍掉一半辅助元素，把画面让给箭体。
    // 原来 4 圈全息环 + 12 根辐条 + 七道俯仰梯 + 底栏在这个高度里把主体遮成一条。
    const compact = h < 150;

    // 俯仰梯 + 地平线（屏幕空间，随 roll 旋转 / pitch 平移）
    c.save();
    c.translate(cx, cy);
    c.rotate(-last.roll * Math.PI / 180);
    const pitchPx = last.pitch * scale * 0.012;
    c.strokeStyle = p.ladder; c.lineWidth = 1;
    c.font = '9px "Cascadia Mono",Consolas,monospace';
    c.fillStyle = p.ladder;
    const ladderDegs = compact ? [-10, 0, 10] : [-30, -20, -10, 0, 10, 20, 30];
    for (const deg of ladderDegs) {
      const y = pitchPx - deg * scale * 0.012;
      if (Math.abs(y) > h * 0.42) continue;
      const half = deg === 0
        ? (compact ? w * 0.24 : w * 0.34)
        : (compact ? w * 0.065 : w * 0.10);
      c.beginPath();
      c.moveTo(-half, y); c.lineTo(-half * 0.35, y);
      c.moveTo(half * 0.35, y); c.lineTo(half, y);
      c.stroke();
      if (deg !== 0 && !compact) {
        c.fillText(String(Math.abs(deg)), -half - 16, y + 3);
        c.fillText(String(Math.abs(deg)), half + 5, y + 3);
      }
    }
    c.restore();

    // 全息底座 + 接触软阴影（随高度变淡变大）
    const R0 = 2.2;
    const sh = project([0, 0, 0]);
    const altK = Math.max(0, Math.min(1, last.alt / 12));
    const shR = R0 * scale * (1 + altK * 0.5);
    const shA = (1 - altK * 0.7);
    c.save();
    c.globalAlpha = shA;
    c.translate(sh[0], sh[1]); c.scale(1, 0.4);
    // 渐变须在变换后的用户空间建：变换前用世界坐标建渐变，fill 时中心被
    // 再平移一次，软阴影会偏到画布右缘抹出一块脏灰弧（浅色底尤其明显）
    const sg = c.createRadialGradient(0, 0, 1, 0, 0, shR * 1.25);
    sg.addColorStop(0, p.shadow); sg.addColorStop(1, 'rgba(0,0,0,0)');
    c.fillStyle = sg;
    c.beginPath(); c.arc(0, 0, shR * 1.25, 0, Math.PI * 2); c.fill();
    c.restore();
    // 紧凑档定义在上面（俯仰梯也用），这里不再重复
    for (const r of compact ? [1.15] : [0.75, 1.5, 2.25]) ring(r, 0, p.grid, 1);
    ring(R0, 0, p.gridAxis, compact ? 1.2 : 1.4);
    if (!compact) ring(R0 + 0.16, 0, p.grid, 1, [3, 5]);
    const spokes = compact ? 4 : 12;
    for (let k = 0; k < spokes; k++) {
      const a = k / spokes * Math.PI * 2;
      const rIn = compact ? 1.15 : 0.75;
      const p0 = project([Math.cos(a) * rIn, Math.sin(a) * rIn, 0]);
      const p1 = project([Math.cos(a) * R0, Math.sin(a) * R0, 0]);
      const p2 = project([Math.cos(a) * (R0 + 0.2), Math.sin(a) * (R0 + 0.2), 0]);
      c.strokeStyle = k % 3 === 0 ? p.gridAxis : p.grid;
      c.lineWidth = k % 3 === 0 ? 1.2 : 1;
      c.beginPath(); c.moveTo(p0[0], p0[1]); c.lineTo(p1[0], p1[1]); c.stroke();
      if (!compact) {
        c.strokeStyle = p.gridAxis; c.lineWidth = 1.6;
        c.beginPath(); c.moveTo(p1[0], p1[1]); c.lineTo(p2[0], p2[1]); c.stroke();
      }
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

    // 羽流：两个喷管各一条，亮度随油门、前后差随差速（纵列双发要能看出两股）
    const now = performance.now() / 1000;
    const flick = 0.92 + 0.08 * Math.sin(now * 31) * Math.sin(now * 17);
    const basePower = Math.max(0, Math.min(1, last.thr)) * flick;
    const pw = 0.13 * scale;
    if (basePower > 0.02) {
      NOZZLES.forEach((nz, idx) => {
        // diff > 0 时后喷管更亮，< 0 时前喷管更亮
        const bias = 1 + (idx === 0 ? -1 : 1) * last.diff * 0.45;
        const power = Math.max(0, Math.min(1, basePower * bias));
        if (power <= 0.02) return;
        const noz = project([0, nz.cy, nz.z1]);
        const end = project([0, nz.cy, nz.z1 + 0.4 + power * 1.5]);
        if (end[1] > h - 10) end[1] = h - 10;
        const pg = c.createLinearGradient(noz[0], noz[1], end[0], end[1]);
        pg.addColorStop(0, `rgba(255,246,214,${(0.95 * power).toFixed(3)})`);
        pg.addColorStop(0.18, `rgba(255,178,84,${(0.78 * power).toFixed(3)})`);
        pg.addColorStop(0.55, `rgba(120,190,255,${(0.34 * power).toFixed(3)})`);
        pg.addColorStop(1, 'rgba(60,120,255,0)');
        c.beginPath();
        c.moveTo(noz[0] - pw, noz[1]);
        c.lineTo(noz[0] + pw, noz[1]);
        c.lineTo(end[0] + pw * 0.2, end[1]);
        c.lineTo(end[0] - pw * 0.2, end[1]);
        c.closePath();
        c.fillStyle = pg; c.fill();
        // 内芯亮核
        c.beginPath();
        c.moveTo(noz[0] - pw * 0.34, noz[1]);
        c.lineTo(noz[0] + pw * 0.34, noz[1]);
        c.lineTo(end[0], end[1] - (end[1] - noz[1]) * 0.45);
        c.closePath();
        c.fillStyle = `rgba(255,252,240,${(0.72 * power).toFixed(3)})`; c.fill();
        const hg = c.createRadialGradient(noz[0], noz[1], 1, noz[0], noz[1], pw * 2.4);
        hg.addColorStop(0, `rgba(255,214,150,${(0.5 * power).toFixed(3)})`);
        hg.addColorStop(1, 'rgba(255,150,60,0)');
        c.fillStyle = hg;
        c.beginPath(); c.arc(noz[0], noz[1], pw * 2.4, 0, Math.PI * 2); c.fill();
      });
    }

    // 面片按深度排序
    const items = [];
    function pushFace(pts, n, kind, extra2) {
      const wp = pts.map((pt) => mul(Rm, pt));
      const wn = norm3(mul(Rm, n));
      let sx = 0, sy = 0, sz = 0;
      for (const pt of wp) { sx += pt[0]; sy += pt[1]; sz += pt[2]; }
      const inv = 1 / wp.length;
      const center = project([sx * inv, sy * inv, sz * inv]);
      const facing = wn[0] * viewDir[0] + wn[1] * viewDir[1] + wn[2] * viewDir[2];
      const lam = Math.max(0, -(wn[0] * light[0] + wn[1] * light[1] + wn[2] * light[2]));
      items.push({ depth: center[2], facing, pts: wp.map(project), kind, lam, ...(extra2 || {}) });
    }
    for (const f of ROCKET.faces) pushFace(f.pts, f.n, f.kind, { seg: f.seg });
    // 双喷管：纵列双发的前后两台发动机，各一套锥面
    for (const nz of NOZZLES) for (const f of nz.faces) pushFace(f.pts, f.n, 'nozzle', {});
    for (const f of ROCKET.fins) pushFace(f.pts, [0.001, 0, 1], 'fin', { sx: f.sx, sy: f.sy });
    for (const f of ROCKET.gridFins) pushFace(f.pts, [0.001, 0, 1], 'gridfin');
    items.sort((a, b) => a.depth - b.depth);

    const B = p.bodyBase, D = p.darkBase;
    const METAL = new Set(['nose', 'body', 'body2', 'stage2', 'inter', 'tail']);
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
      let fill = `rgb(${col[0]},${col[1]},${col[2]})`;
      // 金属渐变：沿面片对角按光照方向三段（高光/中调/暗部），回转体才有
      if (METAL.has(it.kind) && it.pts.length === 4) {
        const [a0, , b0] = [it.pts[0], it.pts[1], it.pts[2]];
        const g = c.createLinearGradient(a0[0], a0[1], b0[0], b0[1]);
        const hi = col.map((v) => Math.round(Math.min(255, v * p.hi)));
        const lo = col.map((v) => Math.round(v * p.lo));
        const t = Math.max(0, Math.min(1, it.lam / 0.66));
        g.addColorStop(0, `rgb(${hi[0]},${hi[1]},${hi[2]})`);
        g.addColorStop(Math.max(0.15, Math.min(0.85, 1 - t)), fill);
        g.addColorStop(1, `rgb(${lo[0]},${lo[1]},${lo[2]})`);
        fill = g;
      }
      let edge = it.facing > 0 ? p.edge : 'rgba(0,0,0,0)';
      if (it.kind === 'glow') edge = p.glowRGBCss;
      if (it.kind === 'fin' || it.kind === 'gridfin') edge = p.rim;
      paintPoly(it.pts, fill, edge, it.kind === 'glow' ? 1 : 0.6);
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

    // 喷管出口内腔：暗色开口 + 燃烧室余晖（余晖随油门，关车时不该发亮）
    const heat = 0.22 + 0.78 * basePower;
    for (const nz of NOZZLES) {
      const pts = nz.ring.map((pt) => project(mul(Rm, pt)));
      paintPoly(pts, 'rgba(10,13,20,.92)', p.rim, 0.7);
      const ctr = project(mul(Rm, [0, nz.cy, nz.z1]));
      const hg2 = c.createRadialGradient(ctr[0], ctr[1], 0.4, ctr[0], ctr[1], 5.5);
      hg2.addColorStop(0, `rgba(255,186,110,${(0.5 * heat).toFixed(3)})`);
      hg2.addColorStop(1, 'rgba(255,140,60,0)');
      c.fillStyle = hg2;
      c.beginPath(); c.arc(ctr[0], ctr[1], 5.5, 0, Math.PI * 2); c.fill();
    }

    // 级间分离环：纵列两级的分界，压住接缝、让"两段"看得出来
    ring(STAGE_RING.r, STAGE_RING.z, p.stageRing, compact ? 1.4 : 2.0);

    // 着陆腿（紧凑档放细放淡：底部本来就挤，粗白线会和喷管糊成一团）
    c.globalAlpha = compact ? 0.78 : 1;
    for (const L of ROCKET.legs) {
      const pa = project(mul(Rm, L.a)), pb = project(mul(Rm, L.b));
      c.strokeStyle = p.legStroke;
      c.lineWidth = L.pad ? (compact ? 2.6 : 4.2) : (compact ? 1.5 : 2.4);
      c.lineCap = 'round';
      c.beginPath(); c.moveTo(pa[0], pa[1]); c.lineTo(pb[0], pb[1]); c.stroke();
      if (!compact) {
        c.strokeStyle = p.rim; c.lineWidth = 0.8;
        c.beginPath(); c.moveTo(pa[0], pa[1]); c.lineTo(pb[0], pb[1]); c.stroke();
      }
      c.lineCap = 'butt';
    }
    c.globalAlpha = 1;

    // 导航灯：左红右绿 1Hz + 机顶白 strobe（双闪），克制辉光
    const blink = (now % 1) < 0.12;
    const strobe = (now % 1.4) < 0.06 || ((now + 0.18) % 1.4) < 0.06;
    function lamp(world, rgb, on, r = 2.2) {
      if (!on) return;
      const pt = project(mul(Rm, world));
      const g = c.createRadialGradient(pt[0], pt[1], 0.3, pt[0], pt[1], r * 4);
      g.addColorStop(0, `rgba(${rgb},.85)`); g.addColorStop(1, `rgba(${rgb},0)`);
      c.fillStyle = g;
      c.beginPath(); c.arc(pt[0], pt[1], r * 4, 0, Math.PI * 2); c.fill();
      c.fillStyle = `rgba(${rgb},1)`;
      c.beginPath(); c.arc(pt[0], pt[1], r, 0, Math.PI * 2); c.fill();
    }
    lamp([-0.74, 0, 1.74], '255,70,70', blink);
    lamp([0.74, 0, 1.74], '70,255,120', blink);
    lamp([0, 0, ROCKET.tipZ], '240,248,255', strobe, 1.8);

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

    // 航向刻度带（顶部居中，随 yaw 滚动）；紧凑档收窄压薄，只留 30° 主刻度
    const tapeW = Math.min(w * (compact ? 0.52 : 0.62), 340);
    const tapeH = compact ? 15 : 22;
    const tx = cx - tapeW / 2, ty = compact ? 4 : 8;
    c.save();
    c.globalAlpha = compact ? 0.82 : 1;
    c.fillStyle = p.tape;
    c.beginPath();
    if (c.roundRect) c.roundRect(tx, ty, tapeW, tapeH, compact ? 5 : 7); else c.rect(tx, ty, tapeW, tapeH);
    c.fill();
    c.restore();
    c.save();
    c.beginPath(); c.rect(tx, ty, tapeW, tapeH); c.clip();
    c.font = `${compact ? 8 : 9}px "Cascadia Mono",Consolas,monospace`;
    const pxPerDeg = tapeW / (compact ? 60 : 90);
    for (let d = -60; d <= 60; d += compact ? 10 : 5) {
      const deg = ((Math.round(last.yaw / 5) * 5 + d) % 360 + 360) % 360;
      const xx = cx + (((deg - last.yaw + 540) % 360) - 180) * pxPerDeg;
      if (xx < tx - 10 || xx > tx + tapeW + 10) continue;
      const major = deg % 30 === 0;
      if (compact && !major) continue;
      c.strokeStyle = p.fg; c.lineWidth = major ? 1.2 : 0.7;
      c.beginPath();
      c.moveTo(xx, ty + tapeH - (compact ? 6 : (major ? 8 : 4)));
      c.lineTo(xx, ty + tapeH); c.stroke();
      if (major) {
        const lbl = { 0: 'N', 90: 'E', 180: 'S', 270: 'W' }[deg] || String(deg / 10).padStart(2, '0');
        c.fillStyle = p.fg;
        c.fillText(lbl, xx - 5, ty + (compact ? 8 : 10));
      }
    }
    c.restore();
    c.strokeStyle = p.accent; c.lineWidth = 1.6;
    c.beginPath(); c.moveTo(cx, ty + tapeH); c.lineTo(cx, ty + tapeH + 5); c.stroke();

    // 航向环（右下；紧凑档不画，读数里已有 Y，小面板里它是纯遮挡）
    if (!compact) {
      const rx = w - 44, ry = h - 42, rr = 22;
      c.strokeStyle = p.compass; c.lineWidth = 1;
      c.beginPath(); c.arc(rx, ry, rr, 0, Math.PI * 2); c.stroke();
      // 刻度短线：让罗盘不只是一个圈
      for (let k = 0; k < 12; k++) {
        const a = k / 12 * Math.PI * 2;
        const r1 = k % 3 === 0 ? rr * 0.78 : rr * 0.88;
        c.beginPath();
        c.moveTo(rx + Math.sin(a) * r1, ry - Math.cos(a) * r1);
        c.lineTo(rx + Math.sin(a) * rr, ry - Math.cos(a) * rr);
        c.stroke();
      }
      const rAng = last.yaw * Math.PI / 180;
      c.strokeStyle = p.accent; c.lineWidth = 2;
      c.beginPath(); c.moveTo(rx, ry);
      c.lineTo(rx + Math.sin(rAng) * rr * 0.8, ry - Math.cos(rAng) * rr * 0.8);
      c.stroke();
      c.fillStyle = p.fg;
      c.font = '10px "Cascadia Mono",Consolas,monospace';
      c.fillText('N', rx - 3, ry - rr - 3);
    }

    // 读数：紧凑档折成左下 2×2 小贴块——单行横贯会压在箭体下段（浅色白底尤其醒目）
    const fs = compact ? 9.5 : 11;
    c.font = `${fs}px "Cascadia Mono",Consolas,monospace`;
    const rd = [`R ${last.roll.toFixed(1)}°`, `P ${last.pitch.toFixed(1)}°`,
      `Y ${last.yaw.toFixed(1)}°`, `T ${(last.thr * 100).toFixed(0)}%`];
    if (compact) {
      const bw = 116, bh = 30, bx = 6, by = h - bh - 5;
      c.fillStyle = p.readoutBg;
      c.beginPath();
      if (c.roundRect) c.roundRect(bx, by, bw, bh, 6); else c.rect(bx, by, bw, bh);
      c.fill();
      c.fillStyle = p.fg;
      rd.forEach((s, i) => c.fillText(s, bx + 7 + (i % 2) * 56, by + 12 + Math.floor(i / 2) * 12));
    } else {
      const step = 66, pad = 10;
      const bw = rd.length * step + pad * 2, bh = 20, bx = 8, by = h - bh - 6;
      c.fillStyle = p.readoutBg;
      c.beginPath();
      if (c.roundRect) c.roundRect(bx, by, bw, bh, 8); else c.rect(bx, by, bw, bh);
      c.fill();
      c.fillStyle = p.fg;
      rd.forEach((s, i) => c.fillText(s, bx + pad + i * step, by + 14));
    }
  }

  return {
    draw,
    resize: () => draw({ roll_deg: last.roll, pitch_deg: last.pitch,
      heading_deg: last.yaw }, last.armed,
    { thr: last.thr, diff: last.diff, alt: last.alt }),
    setView(name) {
      const v = VIEWS[name] || VIEWS.iso;
      cam.tAz = v.az; cam.tEl = v.el; cam.vaz = 0; cam.vel = 0;
    },
  };
}