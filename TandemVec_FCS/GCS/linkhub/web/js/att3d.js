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

export function attitudeMatrix(roll, pitch, yaw) {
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

const NOZZLE_X = -1.47;
const NOZZLE_RADIUS = 0.145;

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

function surfacePanel(top, bottom, radius, angle, halfWidth, material, taper = 1) {
  // 面板沿外壳圆周细分，斜边与外壳共享深度排序。
  const faces = [];
  const at = (x, a) => [x, radius * Math.cos(a), radius * Math.sin(a)];
  const segments = 6;
  for (let i = 0; i < segments; i++) {
    const start = (2 * i / segments - 1) * halfWidth;
    const end = (2 * (i + 1) / segments - 1) * halfWidth;
    const a = angle + (start + end) / 2;
    faces.push({
      pts: [at(top, angle + start * taper), at(top, angle + end * taper),
        at(bottom, angle + end), at(bottom, angle + start)],
      n: [0, Math.cos(a), Math.sin(a)],
      material,
    });
  }
  return faces;
}

function makeLander() {
  const faces = shell([
    [1.55, 0, 'cap'], [1.54, 0.11, 'cap'], [1.50, 0.19, 'trim'],
    [1.47, 0.224, 'ceramic'], [1.37, 0.325, 'ceramic'], [1.23, 0.409, 'ceramic'],
    [1.13, 0.441, 'ceramic'], [1.06, 0.458, 'trim'], [1.03, 0.462, 'windowBand'],
    [0.78, 0.462, 'trim'], [0.75, 0.468, 'titanium'], [0.715, 0.471, 'ceramic'],
    [0.65, 0.48, 'seam'], [0.629, 0.48, 'ceramic'], [0.05, 0.48, 'seam'],
    [0.026, 0.48, 'ceramic'], [-0.49, 0.48, 'trim'], [-0.52, 0.487, 'accent'],
    [-0.548, 0.487, 'trim'], [-0.58, 0.49, 'skirt'], [-0.99, 0.49, 'trim'],
    [-1.022, 0.491, 'titanium'], [-1.067, 0.47, 'skirt'], [-1.16, 0.38, 'trim'],
    [-1.20, 0.184, 'seam'], [-1.23, 0.154, 'titanium'], [-1.27, 0.108, 'bell'],
    [-1.36, 0.113, 'bell'], [-1.436, NOZZLE_RADIUS, 'titanium'],
    [NOZZLE_X, NOZZLE_RADIUS, 'rim'], [NOZZLE_X, 0.109, 'mouth'],
    [-1.405, 0.075, 'mouth'], [-1.395, 0, 'mouth'],
  ], 0, 0, 64);
  for (let i = 0; i < 4; i++) {
    const angle = i * Math.PI / 2 + Math.PI / 4;
    const y = Math.cos(angle), z = Math.sin(angle);
    const at = (x, radius) => [x, y * radius, z * radius];
    const mount = at(-0.78, 0.482);
    const knee = at(-1.07, 0.62);
    const foot = at(-1.52, 0.79);
    faces.push(
      ...surfacePanel(1.002, 0.8, 0.468, angle, 0.48, 'seam', 0.72),
      ...surfacePanel(0.973, 0.833, 0.474, angle, 0.415, 'glass', 0.76),
      ...surfacePanel(0.967, 0.939, 0.477, angle, 0.28, 'reflection', 0.92),
      ...surfacePanel(0.56, 0.112, 0.487, angle + 0.37, 0.20, 'seam', 0.38),
      ...surfacePanel(0.535, 0.145, 0.493, angle + 0.37, 0.16, 'armor', 0.44),
      ...surfacePanel(0.485, 0.21, 0.498, angle + 0.30, 0.033, 'accent', 0.4),
      ...surfacePanel(-0.08, -0.38, 0.488, angle + 0.45, 0.23, 'armor', 1.15),
      ...surfacePanel(-0.65, -0.925, 0.5, angle + 0.48, 0.25, 'seam', 1.1),
      ...strut(mount, knee, 0.057, 'trim'),
      ...strut(at(-0.83, 0.511), knee, 0.032, 'titanium'),
      ...strut(knee, foot, 0.043, 'gear'),
      ...strut(at(-1.13, 0.38), at(-1.40, 0.75), 0.027, 'trim'),
      ...shell([[-1.015, 0, 'gear'], [-1.04, 0.059, 'titanium'],
        [-1.101, 0.057, 'trim'], [-1.122, 0, 'trim']], knee[1], knee[2], 12),
      ...shell([[-1.48, 0, 'gear'], [-1.515, 0.079, 'gear'], [-1.531, 0.102, 'rim'],
        [-1.565, 0.102, 'seam'], [-1.575, 0, 'seam']], foot[1], foot[2], 16),
    );
    for (let slot = 0; slot < 4; slot++) {
      const top = -0.675 - slot * 0.06;
      faces.push(...surfacePanel(top, top - 0.017, 0.505, angle + 0.48, 0.19, 'titanium'));
    }
  }
  return faces;
}

const LANDER = makeLander();
const MATERIALS = {
  cap: [234, 241, 248], ceramic: [190, 208, 224], windowBand: [35, 51, 67],
  glass: [44, 125, 169], reflection: [110, 191, 219], accent: [60, 229, 214],
  trim: [73, 92, 115], seam: [39, 53, 69], titanium: [139, 154, 176],
  armor: [113, 143, 168], skirt: [87, 108, 132], bell: [105, 103, 118],
  rim: [164, 144, 130], mouth: [22, 24, 34], gear: [161, 180, 197],
};

/** @brief AR 和画布共用安装方向与模型面片，避免两个渲染器的模型逐渐分叉。 */
function installed([x,y,z]) { return [z,y,-x]; }
export function visitLanderFaces(visit) {
  for (const face of LANDER) visit(face.pts.map(installed), installed(face.n), MATERIALS[face.material]);
}

// 两个窗口共用网格、模型安装方向、材质、遮挡和光照。
// @formula p_NED = R(roll,pitch,yaw) S p_model。@ref MOD-002 §0.2
export function drawLander(c, pose, project, ca, sa, ce, se, scale, throttle = 0) {
  const bodyRotation = attitudeMatrix(pose.roll, pose.pitch, pose.yaw);
  const toWorld = (point) => transform(bodyRotation, installed(point));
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
    const shade = face.material === 'accent'
      ? 0.84 + 0.28 * keyLight
      : 0.44 + 0.64 * keyLight + 0.32 * rimLight;
    const points = face.pts.map((point) => project(toWorld(point)));
    const depth = points.reduce((sum, point) => sum + point[2], 0) / points.length;
    projected.push({ points, depth, color: shadeColor(face.material, shade) });
  }

  // 尾焰是随油门变化的显示效果，尺寸使用画布的示意比例。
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
  c.lineWidth = 0.42;
  for (const { points, color } of projected.sort((a, b) => a.depth - b.depth)) {
    c.beginPath();
    points.forEach(([x, y], i) => i ? c.lineTo(x, y) : c.moveTo(x, y));
    c.closePath();
    c.fillStyle = c.strokeStyle = color;
    c.stroke();
    c.fill();
  }
}

// 材质明暗色字符串缓存：明暗量化到 1/64 档，同材质同档复用同一字符串，
// 避免每帧对约 3000 个面各拼一次 rgb() 字符串。
const SHADE_STEPS = 64;
const shadeCache = new Map();
function shadeColor(material, shade) {
  const q = Math.round(shade * SHADE_STEPS);
  const key = material + '|' + q;
  let s = shadeCache.get(key);
  if (!s) {
    const f = q / SHADE_STEPS;
    s = `rgb(${MATERIALS[material].map((v) => Math.min(255, Math.round(v * f))).join(',')})`;
    shadeCache.set(key, s);
  }
  return s;
}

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
  let last = { roll: 0, pitch: 0, yaw: 0, throttle: 0, note: '等待姿态' };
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
    // 触屏是抓住模型转动，屏幕位移与相机方位角的增量方向相反。
    const horizontal = ev.pointerType === 'touch' ? -sensitivity : sensitivity;
    const dx = (ev.clientX - drag.x) * horizontal;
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

  /**
   * 更新姿态。缺测（roll/pitch 非有限）或 extra.stale 为真时模型半透明并标「等待姿态」/「数据过期」，
   * 不把缺测画成水平姿态；航向缺测时沿用上一次的航向。
   */
  function draw(att = {}, armed = false, extra = {}) {
    const have = Number.isFinite(att.roll_deg) && Number.isFinite(att.pitch_deg);
    const next = {
      roll: have ? att.roll_deg : last.roll,
      pitch: have ? att.pitch_deg : last.pitch,
      yaw: Number.isFinite(att.heading_deg) ? att.heading_deg : last.yaw,
      throttle: have && !extra.stale && armed && Number.isFinite(extra.thr) ? Math.max(0, Math.min(1, extra.thr)) : 0,
      note: !have ? '等待姿态' : extra.stale ? '数据过期' : '',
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
    if (!w || !h) return;   // 面板隐藏/未布局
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

    const cx = w * 0.5, cy = h * 0.47;
    // 默认取景包含全姿态的落架轮廓与最大尾焰，用户缩放仍可查看局部。
    const scale = Math.min(w / 4.3, h / 4.0) * camera.zoom;
    const az = camera.az * DEG, el = camera.el * DEG;
    const ca = Math.cos(az), sa = Math.sin(az), ce = Math.cos(el), se = Math.sin(el);
    const project = (point) => {
      const [x, y, z] = point;
      const horizontal = x * ca - y * sa;
      const depthAxis = x * sa + y * ca;
      return [cx + horizontal * scale, cy + (depthAxis * se + z * ce) * scale,
        depthAxis * ce - z * se];
    };
    c.strokeStyle = colors.guide;
    c.lineWidth = 1;
    // N/E 平面固定在导航系。只应用相机投影，与箭体姿态解耦。@ref MOD-002 §0
    const floor = 1.5;
    for (let i = -3; i <= 3; i++) {
      const t = i * 0.5;
      for (const [a, b] of [[[t,-1.5,floor],[t,1.5,floor]], [[-1.5,t,floor],[1.5,t,floor]]]) {
        const from = project(a), to = project(b);
        c.beginPath(); c.moveTo(from[0], from[1]); c.lineTo(to[0], to[1]); c.stroke();
      }
    }

    // 缺测/过期：模型半透明，并在画面中央标注，避免把缺测读成水平姿态
    if (last.note) c.globalAlpha = 0.28;
    drawLander(c, last, project, ca, sa, ce, se, scale, last.throttle);
    c.globalAlpha = 1;
    if (last.note) {
      c.save();
      c.font = '600 13px "Segoe UI",sans-serif';
      c.textAlign = 'center';
      c.fillStyle = currentTheme() === 'light' ? 'rgba(22,35,58,.78)' : 'rgba(233,238,251,.82)';
      c.fillText(last.note, w / 2, 20);
      c.restore();
    }
    // 角标取同一投影下的世界单位矢量；端视时用点/叉表示朝向与背向观察者。
    const originX = 35, originY = h - 32;
    c.save();
    c.font = '600 10px Consolas, monospace';
    c.textAlign = 'center';
    c.textBaseline = 'middle';
    c.lineWidth = 1.6;
    const light = currentTheme() === 'light';
    for (const [label, vector, color] of [
      ['N', [1,0,0], light ? '#06715d' : '#59d6bc'],
      ['E', [0,1,0], light ? '#805000' : '#f3bd64'],
      ['D', [0,0,1], light ? '#305a9d' : '#8fb8ff'],
    ]) {
      const [x, y, depth] = project(vector);
      const dx = (x - cx) / scale, dy = (y - cy) / scale;
      c.strokeStyle = c.fillStyle = color;
      if (Math.hypot(dx, dy) < 0.15) {
        c.fillText(depth > 0 ? '⊙' : '⊗', originX, originY);
        c.fillText(label, originX - 9, originY - 7);
      } else {
        c.beginPath(); c.moveTo(originX, originY); c.lineTo(originX + dx * 20, originY + dy * 20); c.stroke();
        c.fillText(label, originX + dx * 26, originY + dy * 26);
      }
    }
    c.restore();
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
