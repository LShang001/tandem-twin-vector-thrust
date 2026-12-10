/**
 * @file att3d.js
 * @module LinkHub/姿态渲染
 * @brief 绘制 VTVL 火箭示意并响应轨道相机操作。
 * @details 将遥测姿态应用到固定模型，按相机深度排序后投影至画布。
 * @theory 姿态投影 @ref MOD-002 §0.2
 * @frame 网格采用模型系，投影前转换到遥测机体系和 NED 惯性系。
 * @units 姿态输入为度，模型尺度为无量纲示意值。
 */
import { currentTheme, getUiScale } from './core.js';
import { fitCanvas } from './charts.js';

const DEG = Math.PI / 180;
const VIEWS = {
  iso: { az: -42, el: 18 },
  front: { az: 90, el: 0 },
  side: { az: 0, el: 0 },
  top: { az: -42, el: 90 },
};

function attitudeMatrix(roll, pitch, yaw) {
  const r = roll * DEG, p = pitch * DEG, y = yaw * DEG;
  const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p);
  const cy = Math.cos(y), sy = Math.sin(y);
  return [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
}

function transform(m, v) {
  return [
    m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
    m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
    m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
  ];
}

function unit(v) {
  const n = Math.hypot(...v) || 1;
  return v.map((x) => x / n);
}

const NOZZLE_X = -1.09;
const NOZZLE_RADIUS = 0.153;

function shell(profile, offsetY = 0, offsetZ = 0, sides = 48) {
  const faces = [];
  const vertex = (x, radius, angle) =>
    [x, offsetY + radius * Math.cos(angle), offsetZ + radius * Math.sin(angle)];
  for (let s = 0; s < profile.length - 1; s++) {
    const [x0, r0, material] = profile[s];
    const [x1, r1] = profile[s + 1];
    for (let i = 0; i < sides; i++) {
      const a0 = i / sides * Math.PI * 2, a1 = (i + 1) / sides * Math.PI * 2;
      const angle = (a0 + a1) / 2;
      faces.push({
        pts: [vertex(x0, r0, a0), vertex(x0, r0, a1), vertex(x1, r1, a1), vertex(x1, r1, a0)],
        n: unit([r1 - r0, (x0 - x1) * Math.cos(angle), (x0 - x1) * Math.sin(angle)]),
        material: typeof material === 'function' ? material(i) : material,
      });
    }
  }
  return faces;
}

function strut(a, b, radius, material) {
  const axis = unit(b.map((value, i) => value - a[i]));
  const u = unit([0, -axis[2], axis[1]]);
  const v = [axis[1] * u[2] - axis[2] * u[1], -axis[0] * u[2], axis[0] * u[1]];
  const radial = (angle) => u.map((value, i) => value * Math.cos(angle) + v[i] * Math.sin(angle));
  const at = (point, direction) => point.map((value, i) => value + radius * direction[i]);
  const faces = [];
  for (let i = 0; i < 10; i++) {
    const start = i * Math.PI / 5;
    const d0 = radial(start), d1 = radial(start + Math.PI / 5);
    faces.push({ pts: [at(a, d0), at(a, d1), at(b, d1), at(b, d0)],
      n: radial(start + Math.PI / 10), material });
  }
  return faces;
}

function makeLander() {
  const faces = shell([
    [1.19, 0, 'cap'], [1.18, 0.12, 'cap'], [1.13, 0.24, 'ceramic'],
    [1.03, 0.36, 'ceramic'], [0.89, 0.43, 'ceramic'],
    [0.78, 0.454, i => i % 12 < 5 ? 'glass' : 'ceramic'],
    [0.62, 0.464, 'trim'], [0.59, 0.467, 'accent'],
    [0.56, 0.466, 'ceramic'], [-0.39, 0.47, 'trim'],
    [-0.42, 0.483, 'skirt'], [-0.59, 0.50, 'skirt'],
    [-0.77, 0.48, 'trim'], [-0.83, 0.43, 'skirt'],
    [-0.86, 0.18, 'skirt'],
    [-0.91, 0.112, 'bell'], [-1.055, NOZZLE_RADIUS, 'trim'],
    [NOZZLE_X, NOZZLE_RADIUS, 'mouth'], [NOZZLE_X, 0, 'mouth'],
  ]);
  for (let i = 0; i < 4; i++) {
    const angle = i * Math.PI / 2 + Math.PI / 4;
    const y = Math.cos(angle), z = Math.sin(angle);
    const foot = [-1.19, y * 0.72, z * 0.72];
    faces.push(
      ...strut([-0.53, y * 0.46, z * 0.46], foot, 0.043, 'gear'),
      ...strut([-0.79, y * 0.42, z * 0.42], foot, 0.024, 'trim'),
      ...shell([[-1.16, 0, 'gear'], [-1.18, 0.095, 'gear'], [-1.23, 0.095, 'trim'],
        [-1.24, 0, 'trim']], foot[1], foot[2], 16),
    );
  }
  return faces;
}

const LANDER = makeLander();
const MATERIALS = {
  cap: [221, 232, 241], ceramic: [199, 216, 232], glass: [40, 79, 111],
  accent: [56, 193, 202], trim: [69, 91, 113], skirt: [92, 113, 134],
  bell: [88, 99, 113], mouth: [20, 27, 36], gear: [170, 193, 211],
};

function palette() {
  if (currentTheme() === 'light') {
    return {
      top: '#f8fafd', bottom: '#e2ebf5',
      halo: 'rgba(255,255,255,.86)', fade: 'rgba(255,255,255,0)', guide: 'rgba(55,80,107,.23)',
    };
  }
  return {
    top: '#111c2b', bottom: '#080f1a',
    halo: 'rgba(75,120,156,.22)', fade: 'rgba(75,120,156,0)', guide: 'rgba(164,192,215,.21)',
  };
}

/** 创建 VTVL 火箭姿态示意和轨道相机。 */
export function createAttitude(canvas, onViewChange = () => {}) {
  let last = { roll: 0, pitch: 0, yaw: 0, throttle: 0 };
  let activeView = 'iso';
  let drag = null;
  let frame = 0;
  const camera = { ...VIEWS.iso, targetAz: VIEWS.iso.az, targetEl: VIEWS.iso.el,
    zoom: 1, targetZoom: 1, azVelocity: 0, elVelocity: 0 };

  const down = (ev) => {
    if (drag || ev.button !== 0) return;
    drag = { id: ev.pointerId, x: ev.clientX, y: ev.clientY, time: performance.now() };
    camera.azVelocity = 0;
    camera.elVelocity = 0;
    canvas.setPointerCapture?.(ev.pointerId);
  };
  const move = (ev) => {
    if (drag?.id !== ev.pointerId) return;
    const sensitivity = 0.42 / getUiScale();
    const dx = (ev.clientX - drag.x) * sensitivity;
    const dy = (ev.clientY - drag.y) * sensitivity;
    camera.targetAz += dx;
    camera.targetEl = Math.max(-5, Math.min(90, camera.targetEl + dy));
    const elapsed = Math.max(8, performance.now() - drag.time);
    camera.azVelocity = Math.max(-5, Math.min(5, dx / elapsed * 16));
    camera.elVelocity = Math.max(-4, Math.min(4, dy / elapsed * 16));
    drag = { id: ev.pointerId, x: ev.clientX, y: ev.clientY, time: performance.now() };
    selectView('custom');
    schedule();
  };
  const up = (ev) => {
    if (drag?.id !== ev.pointerId) return;
    if (ev.type !== 'pointerup' || performance.now() - drag.time > 95) {
      camera.azVelocity = 0;
      camera.elVelocity = 0;
    }
    drag = null;
    schedule();
  };
  const wheel = (ev) => {
    ev.preventDefault();
    camera.targetZoom = Math.max(0.72, Math.min(1.8,
      camera.targetZoom * (ev.deltaY > 0 ? 0.92 : 1.08)));
    selectView('custom');
    schedule();
  };
  const reset = () => setView('iso');
  canvas.addEventListener('pointerdown', down);
  canvas.addEventListener('pointermove', move);
  canvas.addEventListener('pointerup', up);
  canvas.addEventListener('pointercancel', up);
  canvas.addEventListener('lostpointercapture', up);
  canvas.addEventListener('wheel', wheel, { passive: false });
  canvas.addEventListener('dblclick', reset);
  canvas.style.touchAction = 'none';
  canvas.style.cursor = 'grab';

  function selectView(name) {
    if (activeView === name) return;
    activeView = name;
    onViewChange(name);
  }

  function setView(name) {
    const preset = VIEWS[name];
    if (!preset) return;
    camera.targetAz = camera.az + ((preset.az - camera.az) % 360 + 540) % 360 - 180;
    camera.targetEl = preset.el;
    camera.targetZoom = 1;
    camera.azVelocity = 0;
    camera.elVelocity = 0;
    selectView(name);
    schedule();
  }

  function draw(att = {}, armed = false, extra = {}) {
    const next = {
      roll: Number.isFinite(att.roll_deg) ? att.roll_deg : 0,
      pitch: Number.isFinite(att.pitch_deg) ? att.pitch_deg : 0,
      yaw: Number.isFinite(att.heading_deg) ? att.heading_deg : 0,
      throttle: armed && Number.isFinite(extra.thr) ? Math.max(0, Math.min(1, extra.thr)) : 0,
    };
    if (Object.keys(next).some((key) => next[key] !== last[key])) {
      last = next;
      schedule();
    }
  }

  function schedule() {
    if (!frame) frame = requestAnimationFrame(render);
  }

  function render() {
    frame = 0;
    if (!drag) {
      camera.targetAz += camera.azVelocity;
      camera.targetEl = Math.max(-5, Math.min(90, camera.targetEl + camera.elVelocity));
      camera.azVelocity *= 0.91;
      camera.elVelocity *= 0.91;
      if (Math.abs(camera.azVelocity) < 0.01) camera.azVelocity = 0;
      if (Math.abs(camera.elVelocity) < 0.01) camera.elVelocity = 0;
    }
    for (const [key, target, threshold] of [
      ['az', camera.targetAz, 0.04], ['el', camera.targetEl, 0.04], ['zoom', camera.targetZoom, 0.001],
    ]) {
      const delta = target - camera[key];
      camera[key] = Math.abs(delta) < threshold ? target : camera[key] + delta * 0.24;
      if (camera[key] !== target) schedule();
    }
    if (!drag && (camera.azVelocity || camera.elVelocity)) schedule();

    const { c, w, h } = fitCanvas(canvas);
    const colors = palette();
    c.clearRect(0, 0, w, h);
    const background = c.createLinearGradient(0, 0, 0, h);
    background.addColorStop(0, colors.top);
    background.addColorStop(1, colors.bottom);
    c.fillStyle = background;
    c.fillRect(0, 0, w, h);
    const glow = c.createRadialGradient(w * 0.5, h * 0.48, 0, w * 0.5, h * 0.48, Math.min(w, h) * 0.75);
    glow.addColorStop(0, colors.halo);
    glow.addColorStop(1, colors.fade);
    c.fillStyle = glow;
    c.fillRect(0, 0, w, h);

    const cx = w * 0.5, cy = h * 0.46;
    const scale = Math.min(w * 0.34, h * 0.29) * camera.zoom;
    const az = camera.az * DEG, el = camera.el * DEG;
    const ca = Math.cos(az), sa = Math.sin(az), ce = Math.cos(el), se = Math.sin(el);
    const project = (point) => {
      const [x, y, z] = point;
      const horizontal = x * ca - y * sa;
      const depthAxis = x * sa + y * ca;
      return [cx + horizontal * scale, cy + (depthAxis * se + z * ce) * scale,
        depthAxis * ce - z * se];
    };
    const bodyRotation = attitudeMatrix(last.roll, last.pitch, last.yaw);
    const toWorld = (point) => {
      const installed = [point[2], point[1], -point[0]];
      return transform(bodyRotation, installed);
    };
    c.strokeStyle = colors.guide;
    c.lineWidth = 1;
    for (const side of [-1, 1]) {
      const edge = cx + side * Math.min(w * 0.43, scale * 1.08);
      c.beginPath();
      c.moveTo(edge, cy - 4); c.lineTo(edge, cy + 4);
      c.moveTo(edge, cy); c.lineTo(edge - side * 12, cy);
      c.stroke();
    }

    const projected = [];
    for (const face of LANDER) {
      const normal = toWorld(face.n);
      const depthAxis = normal[0] * sa + normal[1] * ca;
      const facing = depthAxis * ce - normal[2] * se;
      if (facing <= 0) continue;
      const right = normal[0] * ca - normal[1] * sa;
      const down = depthAxis * se + normal[2] * ce;
      const keyLight = Math.max(0, -0.53 * right - 0.60 * down + 0.60 * facing);
      const rimLight = Math.max(0, 0.87 * right - 0.40 * down + 0.21 * facing);
      const shade = 0.52 + 0.54 * keyLight + 0.24 * rimLight;
      const points = face.pts.map((point) => project(toWorld(point)));
      const depth = points.reduce((sum, point) => sum + point[2], 0) / points.length;
      projected.push({ points, depth, rgb: MATERIALS[face.material].map((v) => Math.min(255, Math.round(v * shade))) });
    }

    // 尾焰是随油门变化的显示效果，尺寸使用画布的示意比例。
    const throttle = last.throttle;
    const exhaust = project(toWorld([NOZZLE_X, 0, 0]));
    if (throttle > 0.025) {
      const flameEnd = project(toWorld([NOZZLE_X - (0.14 + throttle * 0.42), 0, 0]));
      const width = scale * (0.065 + throttle * 0.035);
      const flame = c.createLinearGradient(exhaust[0], exhaust[1], flameEnd[0], flameEnd[1]);
      flame.addColorStop(0, `rgba(255,245,205,${(0.94 * throttle).toFixed(3)})`);
      flame.addColorStop(0.18, `rgba(255,173,82,${(0.76 * throttle).toFixed(3)})`);
      flame.addColorStop(0.58, `rgba(93,170,255,${(0.38 * throttle).toFixed(3)})`);
      flame.addColorStop(1, 'rgba(52,124,255,0)');
      const axisX = flameEnd[0] - exhaust[0], axisY = flameEnd[1] - exhaust[1];
      const length = Math.hypot(axisX, axisY) || 1;
      const nx = -axisY / length * width, ny = axisX / length * width;
      if (length > 1) {
        c.beginPath();
        c.moveTo(exhaust[0] + nx, exhaust[1] + ny);
        c.quadraticCurveTo(flameEnd[0] + nx * 0.78, flameEnd[1] + ny * 0.78, flameEnd[0], flameEnd[1]);
        c.quadraticCurveTo(flameEnd[0] - nx * 0.78, flameEnd[1] - ny * 0.78, exhaust[0] - nx, exhaust[1] - ny);
        c.closePath();
        c.fillStyle = flame;
        c.fill();
      }
    }

    // 落架和喷口参与相同的深度排序，转动时由箭体自然遮挡。
    c.lineWidth = 0.7;
    for (const { points, rgb } of projected.sort((a, b) => a.depth - b.depth)) {
      c.beginPath();
      points.forEach(([x, y], i) => i ? c.lineTo(x, y) : c.moveTo(x, y));
      c.closePath();
      c.fillStyle = c.strokeStyle = `rgb(${rgb.join(',')})`;
      c.stroke();
      c.fill();
    }
  }

  const sizeObserver = new ResizeObserver(schedule);
  sizeObserver.observe(canvas);
  window.addEventListener('theme', schedule);
  schedule();
  return {
    draw,
    resize: schedule,
    setView,
    destroy() {
      cancelAnimationFrame(frame);
      sizeObserver.disconnect();
      window.removeEventListener('theme', schedule);
      canvas.removeEventListener('pointerdown', down);
      canvas.removeEventListener('pointermove', move);
      canvas.removeEventListener('pointerup', up);
      canvas.removeEventListener('pointercancel', up);
      canvas.removeEventListener('lostpointercapture', up);
      canvas.removeEventListener('wheel', wheel);
      canvas.removeEventListener('dblclick', reset);
    },
  };
}
