/** @file trail3d.js @module LinkHub/遥测
 * @brief 显示三维轨迹。 @details 使用二维画布绘制透视投影。
 * @frame 相对位置，向上为正 @units 米 */
// 数据源（键名以 GCS/server/anocom.py 解码表为准）：
//   位置偏移帧 func 8：rel_n_m / rel_e_m / rel_h_m（米，固件已把向下取反，rel_h 向上为正）
//   速度帧     func 7：vel_n_ms / vel_e_ms / vel_up_ms（米/秒，向上为正）
//   姿态帧     func 3：roll_deg / pitch_deg / heading_deg（度，北 0 东 90）
// 首屏回填：/api/analysis/series 取位置通道历史（/api/history 只采样姿态/高度/速度，
//   没有位置键，见 linkhub/core.py _hist_loop），/api/history 补 yaw/alt 兜底。
//   页面从后台回到前台时按同一接口补齐后台期间的轨迹。
// 时间：一律服务端秒。实时点时间 = 帧的服务端时刻（本拍 ts − 帧龄），同一帧在多拍里重复出现
//   时时间不前进被丢弃（位置帧停发时不会用同一坐标冲掉历史）。相邻点间隔 > GAP_S 视为缺口：
//   轨迹带断开，累计航程不把缺口按直线距离计入。
// 渲染：rAF 与 10Hz tick 解耦（tick 只写数据置脏标记），document.hidden 停绘，
//   HUD 用 setText 增量写；指针坐标除以 getUiScale() 换算全局 CSS zoom。
// 质感升级（对标专业飞行仿真 / NASA GTM 可视化，工程纪实）：
//   轨迹带 = Catmull-Rom 平滑 + 带宽随地速 + 高度冷→暖渐变 + 年龄淡出 + 头部辉光/航向锥；
//   地面 = 主/次双层网格 + 距离雾 + home 平台（同心圆+十字）+ 量程环文字；
//   角落 N/E/D 轴 gizmo 随相机旋转 + 高度色标 legend；
//   相机 = 轨道拖拽惯性衰减 + 滚轮 easing + 双击复位 + 预设视角；DPR 抗锯齿。
// 性能：屏幕距抽稀 + 分段 Path2D/渐变缓存，静止帧只 fill 缓存；2000 点 rAF p95 < 6ms。

import { num, setText, getUiScale, displayEpoch, displayFrame, displayStale, serverNow } from '../core.js';
import { fitCanvas, frameTime, markStale } from '../charts.js';
import { drawLander } from '../att3d.js';

const CAP = 2400;          // 轨迹环形缓冲容量（≥2000 点）
const FADE_S = 60;         // 年龄淡出窗口：距最新点超过 60s 的段淡到最低透明度
const MIN_ALPHA = 0.25;    // 最旧轨迹段的保底透明度（浅色背景下仍可辨）
const MIN_R = 4;           // 最小量程半径（米）：静止时网格不至于缩成一点
const DEC_PX = 0.7;        // 屏幕抽稀阈值：相邻保留点屏幕距小于此值则合并
const SUB = 3;             // Catmull-Rom 每段细分数（平滑折线为曲线）
const SEG = 72;            // 轨迹带分段长度（平滑点数/段）：分段缓存 Path2D 与渐变
const GAP_S = 3;           // 相邻点间隔超过此值视为数据缺口（位置帧 ≥10 Hz，正常间隔 ≤0.1 s）
const FIT_HYST = 0.15;     // 自动取景迟滞：包围球中心/半径变化超过当前半径的 15% 才更新相机

// 独立窗口 widget.html 由 lead 统一加 <link>；主界面 index.html 同理。
// 这里运行时兜底：页面还没引用 widgets.css 就补一条，已存在则跳过（不重复注入）。
function ensureWidgetsCss() {
  if (document.querySelector('link[href$="widgets.css"]')) return;
  const l = document.createElement('link');
  l.rel = 'stylesheet';
  l.href = 'css/widgets.css';
  document.head.appendChild(l);
}

// 定长环形缓冲：写满后覆盖最旧点，forEach 按从旧到新遍历
class Ring {
  constructor(cap) { this.cap = cap; this.buf = new Array(cap); this.head = 0; this.len = 0; }
  push(p) {
    this.buf[this.head] = p;
    this.head = (this.head + 1) % this.cap;
    if (this.len < this.cap) this.len++;
  }
  last() { return this.len ? this.buf[(this.head - 1 + this.cap) % this.cap] : null; }
  forEach(fn) {
    const start = (this.head - this.len + this.cap) % this.cap;
    for (let i = 0; i < this.len; i++) fn(this.buf[(start + i) % this.cap], i);
  }
}

// 视角预设（az = 相机方位角：北 0 东 90；el = 仰角）：
// 顶视 N 上 E 右；前视 = 相机在南朝北看；侧视 = 相机在东朝西看；等轴 = 东南上方俯视。
const VIEWS = {
  top: { az: 180, el: 89.5 },
  front: { az: 180, el: 8 },
  side: { az: 90, el: 8 },
  iso: { az: 135, el: 30 },
};

// 主题调色板：深浅两套，取自 app.css 同源色感。
// 网格/雾用 RGB 分量字符串，便于按距离动态调 alpha（距离雾）。
function pal(light) {
  return light ? {
    bg0: '#f4f7fc', bg1: '#e7eef8', bg2: '#dfe8f4',
    gridMinor: '30,64,110', gridMajor: '14,116,144',
    minorA: 0.10, majorA: 0.26, axisA: 0.42,
    ring: 'rgba(22,50,90,.26)', ringTxt: 'rgba(22,50,90,.65)',
    axisN: '#0e7490', axisE: '#b45309', axisD: '#5a6b86',
    home: '#16233a', homeTxt: 'rgba(22,35,58,.75)', homeRing: 'rgba(14,116,144,.35)',
    drop: 'rgba(22,50,90,.30)', mark: '#0e7490', markEdge: '#ffffff',
    hdg: '#b45309', fg: 'rgba(22,35,58,.68)',
    gizmoBg: 'rgba(255,255,255,.66)', gizmoLine: 'rgba(22,50,90,.16)',
    legendTxt: 'rgba(22,35,58,.68)', trailL: 42, trailS: 78,
  } : {
    bg0: '#070b14', bg1: '#0a1220', bg2: '#0c1626',
    gridMinor: '120,150,190', gridMajor: '34,211,238',
    minorA: 0.09, majorA: 0.22, axisA: 0.34,
    ring: 'rgba(120,150,190,.22)', ringTxt: 'rgba(233,238,251,.5)',
    axisN: '#22d3ee', axisE: '#f59e0b', axisD: '#7f8dab',
    home: '#e9eefb', homeTxt: 'rgba(233,238,251,.72)', homeRing: 'rgba(34,211,238,.32)',
    drop: 'rgba(120,150,190,.35)', mark: '#22d3ee', markEdge: '#070b14',
    hdg: '#f59e0b', fg: 'rgba(233,238,251,.55)',
    gizmoBg: 'rgba(8,14,24,.62)', gizmoLine: 'rgba(120,150,190,.20)',
    legendTxt: 'rgba(233,238,251,.55)', trailL: 62, trailS: 85,
  };
}

// 高度冷→暖着色：蓝(220°) → 红(0°)，u ∈ [0,1]
function heightColor(u, light) {
  const hue = 220 - 220 * Math.max(0, Math.min(1, u));
  return `hsl(${hue.toFixed(0)},${light ? 78 : 85}%,${light ? 42 : 62}%)`;
}

// 网格间距按量程自适应：1/5/10/50m 起步，大量程继续 100/500/1000
function gridStep(R) {
  for (const s of [1, 5, 10, 50, 100, 500, 1000, 5000]) {
    if (R / s <= 8) return s;
  }
  return 10000;
}

// Catmull-Rom 样条：由 p0..p3 四个控制点求 p1→p2 之间 t 处的插值点。
// 均匀参数化，张力 0.5（标准 Catmull-Rom），保证 C1 连续、过样本点。
function catmull(p0, p1, p2, p3, t) {
  const t2 = t * t, t3 = t2 * t;
  return 0.5 * ((2 * p1) + (-p0 + p2) * t
    + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2
    + (-p0 + 3 * p1 - 3 * p2 + p3) * t3);
}

export default {
  id: 'trail3d', name: '三维轨迹', group: '监控', need: 'monitor', w: 4, h: 2.2,
  mount(el, ctx) {
    ensureWidgetsCss();
    el.innerHTML = `
      <div class="t3d-wrap">
        <div class="t3d-bar">
          <div class="seg t3d-views">
            <button data-v="top" title="顶视（N 上 E 右）">顶</button>
            <button data-v="front" title="前视（自南朝北）">前</button>
            <button data-v="side" title="侧视（自东朝西）">侧</button>
            <button data-v="iso" class="on" title="等轴测">等轴</button>
          </div>
          <button class="mini t3d-fit on" data-act="fit" title="自动把轨迹与 home 收进视野">自动取景</button>
          <button class="mini t3d-model on" data-act="model" aria-pressed="true" title="显示或隐藏当前姿态的 VTVL 火箭模型">6DOF</button>
          <div class="spacer"></div>
          <span class="t3d-hint">拖拽旋转 · 滚轮缩放 · 双击复位</span>
        </div>
        <div class="t3d-stage">
          <canvas class="t3d-cv"></canvas>
          <div class="t3d-empty" hidden>
            <div class="t3d-empty-ico" aria-hidden="true">
              <svg viewBox="0 0 48 48" width="40" height="40" fill="none"
                stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round">
                <path d="M6 34l10-6 8 4 10-12 8 5" opacity=".85"/>
                <circle cx="16" cy="28" r="2.2"/><circle cx="24" cy="32" r="2.2"/>
                <circle cx="34" cy="20" r="2.2"/>
                <path d="M8 40h32" opacity=".4"/>
              </svg>
            </div>
            <b>未收到位置帧（func 8）</b>
            <small>网格已就绪 · 等待遥测链路的位置偏移帧</small>
            <small class="t3d-empty-sub">链路正常时请确认固件在发 0x08 帧</small>
          </div>
        </div>
        <div class="t3d-hud">
          <span>水平距离 <b data-k="dist">—</b></span>
          <span>高度 <b data-k="alt">—</b></span>
          <span>累计航程 <b data-k="path">—</b></span>
          <span>地速 <b data-k="gs">—</b></span>
          <span class="t3d-rpy" title="横滚 / 俯仰 / 航向">R/P/Y <b data-k="att">— / — / —</b></span>
          <span>点数 <b data-k="n">0</b></span>
        </div>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const cv = el.querySelector('.t3d-cv');
    const stage = el.querySelector('.t3d-stage');
    const emptyEl = el.querySelector('.t3d-empty');
    const fitBtn = el.querySelector('[data-act=fit]');
    const modelBtn = el.querySelector('[data-act=model]');
    const viewBtns = [...el.querySelectorAll('.t3d-views button')];
    let modelVisible = true;

    // ---------- 状态 ----------
    const ring = new Ring(CAP);
    let pathLen = 0;             // 累计航程（米，会话级：旧点被覆盖也不回退）
    let lastVel = null;          // 最近速度帧（地速 HUD）
    let dirty = true;
    let backfillDone = false;
    const pendingRealtime = [];  // 回填完成前先攒实时点，完成后按时间序合并
    // 相机：az/el 当前角，tAz/tEl 预设目标（easing），vaz/vel 拖拽惯性速度，
    // zoom 当前缩放，tZoom 滚轮目标（easing）。autoFit 时 R/target 随包围球。
    const view = { az: VIEWS.iso.az, el: VIEWS.iso.el, zoom: 1, tZoom: 1,
      tAz: null, tEl: null, vaz: 0, vel: 0, autoFit: true, tx: 0, ty: 0, tz: 0, R: 10 };

    // ---------- 数据入口 ----------
    let ringVer = 0;             // 轨迹数据版本（包围盒缓存失效用）
    /** 写入轨迹点；时间必须前进（同一帧重复/乱序丢弃）。返回是否写入 */
    function pushPoint(p) {
      const prev = ring.last();
      if (prev && !(p.t > prev.t)) return false;
      if (prev) {
        const dt = p.t - prev.t;
        p.gap = dt > GAP_S;
        if (p.gap) {
          // 数据缺口：不计航程、不估地速
          p.gs = 0;
        } else {
          const dn = p.n - prev.n, de = p.e - prev.e, dh = p.h - prev.h;
          pathLen += Math.hypot(dn, de, dh);
          // 地速（水平）：供轨迹带宽随地速变化；dt 过小不估速，沿用前值
          p.gs = dt > 1e-3 ? Math.hypot(dn, de) / dt : (prev.gs || 0);
        }
      } else {
        p.gs = 0; p.gap = false;
      }
      ring.push(p);
      ringVer++;
      return true;
    }
    let lastH = null;            // 最近有效高度：rel_h_m 缺测时沿用，不当作贴地 0
    let epoch = displayEpoch(), loading = 0;
    function ingest() {
      if (epoch !== displayEpoch()) {
        epoch = displayEpoch();
        backfillDone = false;
        dirty = true;
        ring.head = ring.len = pathLen = 0;
        ringVer++;
        lastVel = lastH = null;
        pendingRealtime.length = 0;
        backfill();
      }

      const pos = displayFrame(8), vel = displayFrame(7), att = displayFrame(3);
      lastVel = vel && !displayStale(7) ? vel : null;
      if (!pos || displayStale(8) || !Number.isFinite(pos.rel_n_m) || !Number.isFinite(pos.rel_e_m)) return;
      const attOk = att && !displayStale(3);
      if (Number.isFinite(pos.rel_h_m)) lastH = pos.rel_h_m;
      if (lastH === null) return;   // 从未收到有效高度：不画贴地假轨迹
      const p = {
        t: frameTime(ctx.state, 8),
        n: pos.rel_n_m, e: pos.rel_e_m,
        h: lastH,
        roll: attOk && Number.isFinite(att.roll_deg) ? att.roll_deg : null,
        pitch: attOk && Number.isFinite(att.pitch_deg) ? att.pitch_deg : null,
        hdg: attOk && Number.isFinite(att.heading_deg ?? att.yaw_deg) ? (att.heading_deg ?? att.yaw_deg) : null,
      };
      if (!backfillDone) {
        if (!pendingRealtime.length || p.t > pendingRealtime[pendingRealtime.length - 1].t) pendingRealtime.push(p);
        return;
      }
      if (pushPoint(p)) dirty = true;
    }

    // 首屏回填：位置与姿态通道走 /api/analysis/series（monitor 门禁），
    // /api/history 的姿态/高度在 series 缺对应通道时按时间戳兜底。
    // n 为取最近多少个点；从后台回到前台时按缺口时长放大 n 补齐（只收晚于现有末点的）。
    let alive = true;
    async function backfill(n = 2000) {
      const request = ++loading;
      let series = null, hist = null;
      try {
        const d = await ctx.api(`/api/analysis/series?channels=rel_n_m,rel_e_m,rel_h_m,roll_deg,pitch_deg,heading_deg&n=${n}`);
        if (d.gen != null && epoch != null && epoch !== d.gen) return;
        series = d.series || null;
      } catch (e) { /* 端点不可用则只走实时 */ }
      try {
        const d = await ctx.api(`/api/history?n=${Math.min(6000, Math.ceil(n * 0.6))}`);
        hist = d.history || null;
      } catch (e) { /* 忽略 */ }
      if (!alive || request !== loading) return;
      // 在有序 [[t,v],...] 里找离 t 最近的值（容差 0.25s，超差不借用）
      const near = (arr, t) => {
        if (!arr || !arr.length) return null;
        let lo = 0, hi = arr.length - 1;
        while (lo < hi) {
          const mid = (lo + hi) >> 1;
          if (arr[mid][0] < t) lo = mid + 1; else hi = mid;
        }
        let best = arr[lo];
        if (lo > 0 && Math.abs(arr[lo - 1][0] - t) < Math.abs(best[0] - t)) best = arr[lo - 1];
        return Math.abs(best[0] - t) <= 0.25 ? best[1] : null;
      };
      // history 按 ts 升序：二分找最近行（容差 0.25 s），O(log n)
      const histNear = (key, t) => {
        if (!hist || !hist.length) return null;
        let lo = 0, hi = hist.length - 1;
        while (lo < hi) {
          const mid = (lo + hi) >> 1;
          if (hist[mid].ts < t) lo = mid + 1; else hi = mid;
        }
        let best = null, bd = 0.25;
        for (const i of [lo - 1, lo, lo + 1]) {
          const row = hist[i];
          if (!row) continue;
          const d = Math.abs(row.ts - t);
          if (d <= bd && Number.isFinite(row[key])) { bd = d; best = row[key]; }
        }
        return best;
      };
      const ns = series && series.rel_n_m;
      if (ns && ns.length) {
        const es = series.rel_e_m, hs = series.rel_h_m;
        const rs = series.roll_deg, ps = series.pitch_deg, ys = series.heading_deg;
        for (const [t, n] of ns) {
          if (!Number.isFinite(n)) continue;
          const e = near(es, t);
          if (e === null) continue;
          let h = near(hs, t);
          if (h === null) h = histNear('alt', t);
          if (Number.isFinite(h)) lastH = h; else h = lastH;
          if (h === null) continue;   // 无有效高度：不当作贴地 0
          let roll = near(rs, t);
          if (roll === null) roll = histNear('roll', t);
          let pitch = near(ps, t);
          if (pitch === null) pitch = histNear('pitch', t);
          let hdg = near(ys, t);
          if (hdg === null) hdg = histNear('yaw', t);
          pushPoint({ t, n, e, h, roll, pitch, hdg });   // 早于现有末点的自动丢弃
        }
      }
      // 合并回填期间攒下的实时点（同为服务端时间，pushPoint 只收晚于末尾的）
      for (const p of pendingRealtime) pushPoint(p);
      pendingRealtime.length = 0;
      backfillDone = true;
      dirty = true;
    }

    // 后台期间 tick 被丢弃：回到前台时按缺口时长补拉（位置帧按 ≤20 Hz 估点数）
    let hiddenAt = 0;
    const onVisGap = () => {
      if (document.hidden) { hiddenAt = serverNow(); return; }
      if (!hiddenAt || !backfillDone) return;
      const gapS = serverNow() - hiddenAt;
      hiddenAt = 0;
      if (gapS > 1) {
        // 补拉期间新到的实时点先暂存，补拉完成后再按时间序合并，否则补回的旧点会被「时间必须前进」丢弃
        backfillDone = false;
        backfill(Math.min(20000, Math.ceil(gapS * 20) + 200));
      }
    };
    document.addEventListener('visibilitychange', onVisGap);

    // ---------- 投影 ----------
    // 世界坐标 (x=E, y=N, z=U) 米；相机在方位 az、仰角 el 处绕 target 轨道。
    // 透视：focal/(focal+depth)，focal 取 3.2R 的弱透视，避免近处夸张变形。
    function makeProj(w, h) {
      const azr = view.az * Math.PI / 180, elr = view.el * Math.PI / 180;
      const ca = Math.cos(azr), sa = Math.sin(azr);
      const ce = Math.cos(elr), se = Math.sin(elr);
      const pxPerM = Math.min(w, h) * 0.42 / view.R * view.zoom;
      const focal = view.R * 3.2;
      const cx = w / 2, cy = h * 0.52;
      return (x, y, z) => {
        const dx = x - view.tx, dy = y - view.ty, dz = z - view.tz;
        const x1 = -dx * ca + dy * sa;      // 屏幕右
        const y1 = -dx * sa - dy * ca;      // 水平深度（离相机越远越大）
        const sy = y1 * se + dz * ce;       // 屏幕上
        const depth = y1 * ce - dz * se;
        const k = focal / (focal + depth);
        return [cx + x1 * k * pxPerM, cy - sy * k * pxPerM, depth];
      };
    }

    // 自动取景：把轨迹与 home 原点收进包围球，目标取包围盒中心。
    // 包围盒按数据版本缓存（相机旋转/缩放帧不重算）；相机目标带迟滞，
    // 中心或半径变化不足当前半径的 FIT_HYST 时保持不动，避免飞行中每帧换 camKey 触发全量重投影。
    let fitVer = -1, fitBox = null;
    function autoFit() {
      if (fitVer !== ringVer) {
        let minN = 0, maxN = 0, minE = 0, maxE = 0, minH = 0, maxH = 0;
        ring.forEach((p) => {
          if (p.n < minN) minN = p.n; if (p.n > maxN) maxN = p.n;
          if (p.e < minE) minE = p.e; if (p.e > maxE) maxE = p.e;
          if (p.h < minH) minH = p.h; if (p.h > maxH) maxH = p.h;
        });
        const tx = (minE + maxE) / 2, ty = (minN + maxN) / 2, tz = (minH + maxH) / 2;
        let r = 0;
        for (const [x, y, z] of [[minE, minN, minH], [maxE, maxN, maxH],
          [minE, maxN, minH], [maxE, minN, maxH], [0, 0, 0]]) {
          r = Math.max(r, Math.hypot(x - tx, y - ty, z - tz));
        }
        fitBox = { tx, ty, tz, R: Math.max(MIN_R, r * 1.18) };
        fitVer = ringVer;
      }
      const b = fitBox;
      const moved = Math.hypot(b.tx - view.tx, b.ty - view.ty, b.tz - view.tz);
      const grow = b.R > view.R;                         // 轨迹出界：立即放大（带余量）
      const shrink = b.R < view.R * (1 - 2 * FIT_HYST);  // 明显变小才收缩
      if (grow || shrink || moved > view.R * FIT_HYST) {
        view.tx = b.tx; view.ty = b.ty; view.tz = b.tz;
        view.R = grow ? b.R * (1 + FIT_HYST) : b.R;
      }
    }

    // ---------- 轨迹带几何缓存 ----------
    // camKey 标识相机+画布状态；变化则全量重投影。数据追加只重投影新点。
    // 抽稀后的样本经 Catmull-Rom 细分成平滑点，再按 SEG 分段构建 Path2D  ribbon
    // 与高度渐变；无脏帧直接 fill 缓存，不重建几何（分段缓存）。
    const cache = { camKey: '', builtLen: 0, builtHead: -1, proj: [], segs: [],
      hmin: 0, hmax: 1 };

    function buildTrail(proj, light, c) {
      const n = ring.len;
      const camKey = [cv.width, cv.height, view.az.toFixed(3), view.el.toFixed(3), view.zoom.toFixed(4),
        view.tx.toFixed(3), view.ty.toFixed(3), view.tz.toFixed(3), view.R.toFixed(3)].join('|');
      const camChanged = camKey !== cache.camKey;
      const overwritten = n === CAP && ring.head !== cache.builtHead;
      // 投影：相机变化或环形覆盖 → 全量；否则只补新点
      if (camChanged || overwritten || cache.builtLen === 0) {
        cache.proj = [];
        ring.forEach((p) => { cache.proj.push({ s: proj(p.e, p.n, p.h), p }); });
      } else if (n > cache.builtLen) {
        const start = (ring.head - (n - cache.builtLen) + CAP) % CAP;
        for (let i = 0; i < n - cache.builtLen; i++) {
          const p = ring.buf[(start + i) % CAP];
          cache.proj.push({ s: proj(p.e, p.n, p.h), p });
        }
      }
      cache.camKey = camKey; cache.builtLen = n; cache.builtHead = ring.head;

      // 屏幕抽稀：保留与上一保留点屏幕距 ≥ DEC_PX 的点，末点必留
      // 缺口后的首点（p.gap）与缺口前的末点必留，作为断开边界
      const dec = [];
      for (let i = 0; i < cache.proj.length; i++) {
        const it = cache.proj[i];
        const next = cache.proj[i + 1];
        if (!dec.length || i === cache.proj.length - 1 || it.p.gap || (next && next.p.gap)) { dec.push(it); continue; }
        const ls = dec[dec.length - 1].s;
        if (Math.hypot(it.s[0] - ls[0], it.s[1] - ls[1]) >= DEC_PX) dec.push(it);
      }
      if (dec.length < 2) { cache.segs = []; return; }

      // 高度量程（着色归一化）
      let hmin = Infinity, hmax = -Infinity;
      for (const it of dec) { if (it.p.h < hmin) hmin = it.p.h; if (it.p.h > hmax) hmax = it.p.h; }
      const span = Math.max(2, hmax - hmin);
      cache.hmin = hmin; cache.hmax = hmax;

      // 按数据缺口切成若干连续段，每段单独做 Catmull-Rom 细分与 ribbon，缺口处不连线
      const runs = [];
      let runStart = 0;
      for (let i = 1; i <= dec.length; i++) {
        if (i === dec.length || dec[i].p.gap) { runs.push([runStart, i]); runStart = i; }
      }
      const lastIt = dec[dec.length - 1];
      const tNew = lastIt.p.t;
      const segs = [];
      for (const [r0, r1] of runs) {
        if (r1 - r0 < 2) continue;
        // Catmull-Rom 细分：屏幕坐标 + 高度/地速/时间线性插值（端点钳在本段内）
        const sm = [];
        const at = (i) => dec[Math.max(r0, Math.min(r1 - 1, i))];
        for (let i = r0; i < r1 - 1; i++) {
          const p0 = at(i - 1), p1 = at(i), p2 = at(i + 1), p3 = at(i + 2);
          for (let j = 0; j < SUB; j++) {
            const t = j / SUB;
            sm.push({
              x: catmull(p0.s[0], p1.s[0], p2.s[0], p3.s[0], t),
              y: catmull(p0.s[1], p1.s[1], p2.s[1], p3.s[1], t),
              h: p1.p.h + (p2.p.h - p1.p.h) * t,
              gs: p1.p.gs + (p2.p.gs - p1.p.gs) * t,
              t: p1.p.t + (p2.p.t - p1.p.t) * t,
            });
          }
        }
        const endIt = dec[r1 - 1];
        sm.push({ x: endIt.s[0], y: endIt.s[1], h: endIt.p.h, gs: endIt.p.gs, t: endIt.p.t });
        buildRibbon(sm, segs, c, light, hmin, span, tNew);
      }
      cache.segs = segs;
    }

    /** 一段连续平滑点 → 按 SEG 分块的 ribbon Path2D + 高度渐变 + 年龄透明度 */
    function buildRibbon(sm, segs, c, light, hmin, span, tNew) {
      for (let i0 = 0; i0 < sm.length - 1; i0 += SEG) {
        const i1 = Math.min(sm.length - 1, i0 + SEG);
        const path = new Path2D();
        const left = [], right = [];
        for (let i = i0; i <= i1; i++) {
          const a = sm[Math.max(i0, i - 1)], b = sm[Math.min(i1, i + 1)];
          let dx = b.x - a.x, dy = b.y - a.y;
          const dl = Math.hypot(dx, dy) || 1;
          dx /= dl; dy /= dl;
          // 带宽随地速：2px 起步，地速越大越宽（半宽封顶 4px）
          const hw = Math.min(4, (2.0 + Math.min(sm[i].gs, 12) * 0.5) * 0.5);
          const nx = -dy * hw, ny = dx * hw;
          left.push([sm[i].x + nx, sm[i].y + ny]);
          right.push([sm[i].x - nx, sm[i].y - ny]);
        }
        path.moveTo(left[0][0], left[0][1]);
        for (let i = 1; i < left.length; i++) path.lineTo(left[i][0], left[i][1]);
        for (let i = right.length - 1; i >= 0; i--) path.lineTo(right[i][0], right[i][1]);
        path.closePath();
        // 高度冷→暖渐变（沿段首→段尾；段退化时用纯色）
        const s0 = sm[i0], s1 = sm[i1];
        let fill;
        if (Math.hypot(s1.x - s0.x, s1.y - s0.y) > 1.5) {
          const g = c.createLinearGradient(s0.x, s0.y, s1.x, s1.y);
          const um = (sm[(i0 + i1) >> 1].h - hmin) / span;
          g.addColorStop(0, heightColor((s0.h - hmin) / span, light));
          g.addColorStop(0.5, heightColor(um, light));
          g.addColorStop(1, heightColor((s1.h - hmin) / span, light));
          fill = g;
        } else {
          fill = heightColor((s0.h - hmin) / span, light);
        }
        const age = Math.max(0, tNew - s1.t);
        segs.push({ path, fill, alpha: MIN_ALPHA + (1 - MIN_ALPHA) * Math.max(0, 1 - age / FADE_S) });
      }
    }

    // ---------- 绘制 ----------
    function draw() {
      const { c, w, h } = fitCanvas(cv);
      if (w < 20 || h < 20) return;
      const light = ctx.theme() === 'light';
      const p = pal(light);
      if (view.autoFit) autoFit();
      const proj = makeProj(w, h);
      const R = view.R;
      const step = gridStep(R);
      const major = step * 5;
      const extent = Math.ceil(R * 1.3 / step) * step;

      // 背景：三段渐变（深色夜航灰蓝 / 浅色晨雾白）
      const bg = c.createLinearGradient(0, 0, 0, h);
      bg.addColorStop(0, p.bg0); bg.addColorStop(0.6, p.bg1); bg.addColorStop(1, p.bg2);
      c.fillStyle = bg; c.fillRect(0, 0, w, h);

      // 地面双层网格 + 距离雾：次网格 step、主网格 major，alpha 随离中心距离衰减
      c.lineWidth = 1;
      for (let i = -extent; i <= extent; i += step) {
        const isMajor = (i % major === 0);
        const isAxis = (i === 0);
        const fog = Math.max(0.04, 1 - Math.pow(Math.abs(i) / extent, 1.7));
        const rgb = isAxis || isMajor ? p.gridMajor : p.gridMinor;
        const baseA = isAxis ? p.axisA : (isMajor ? p.majorA : p.minorA);
        c.strokeStyle = `rgba(${rgb},${(baseA * fog).toFixed(3)})`;
        c.lineWidth = isAxis ? 1.4 : (isMajor ? 1.1 : 1);
        let a = proj(i, -extent, 0), b = proj(i, extent, 0);
        c.beginPath(); c.moveTo(a[0], a[1]); c.lineTo(b[0], b[1]); c.stroke();
        a = proj(-extent, i, 0); b = proj(extent, i, 0);
        c.beginPath(); c.moveTo(a[0], a[1]); c.lineTo(b[0], b[1]); c.stroke();
      }

      // 量程环（同心圆 + 半径标注）
      c.font = '10px "Cascadia Mono",Consolas,monospace';
      const rings = [];
      for (let r = step * 2; r <= extent && rings.length < 3; r += step * 2) rings.push(r);
      if (!rings.length) rings.push(extent);
      for (const r of rings) {
        c.strokeStyle = p.ring; c.lineWidth = 1;
        c.beginPath();
        for (let i = 0; i <= 64; i++) {
          const a = i / 64 * Math.PI * 2;
          const pt = proj(Math.cos(a) * r, Math.sin(a) * r, 0);
          i ? c.lineTo(pt[0], pt[1]) : c.moveTo(pt[0], pt[1]);
        }
        c.stroke();
        const lp = proj(r * Math.SQRT1_2, r * Math.SQRT1_2, 0);
        c.fillStyle = p.ringTxt;
        c.fillText(`${r}m`, lp[0] + 3, lp[1] - 3);
      }

      // home 平台标记：同心椭圆（地面圆按仰角压扁）+ 十字 + HOME，像起飞坪
      const o = proj(0, 0, 0);
      const pxPerM = Math.min(w, h) * 0.42 / R * view.zoom;
      const hr = Math.max(7, Math.min(28, step * pxPerM * 0.4));
      const flat = Math.max(0.12, Math.sin(view.el * Math.PI / 180));
      c.strokeStyle = p.homeRing; c.lineWidth = 1;
      for (const rr of [hr, hr * 0.6]) {
        c.beginPath(); c.ellipse(o[0], o[1], rr, rr * flat, 0, 0, Math.PI * 2); c.stroke();
      }
      c.strokeStyle = p.home; c.lineWidth = 1.4;
      c.beginPath();
      c.moveTo(o[0] - hr * 0.45, o[1]); c.lineTo(o[0] - hr * 0.16, o[1]);
      c.moveTo(o[0] + hr * 0.16, o[1]); c.lineTo(o[0] + hr * 0.45, o[1]);
      c.moveTo(o[0], o[1] - hr * 0.45); c.lineTo(o[0], o[1] - hr * 0.16);
      c.moveTo(o[0], o[1] + hr * 0.16); c.lineTo(o[0], o[1] + hr * 0.45);
      c.stroke();
      c.fillStyle = p.homeTxt;
      c.font = '9.5px "Cascadia Mono",Consolas,monospace';
      c.fillText('HOME', o[0] + hr * 0.5, o[1] + hr * 0.5 + 4);

      // 轨迹带：分段缓存 fill（年龄淡出按段 alpha）
      const last = ring.last();
      if (ring.len > 1 && last) {
        buildTrail(proj, light, c);
        for (const sg of cache.segs) {
          c.globalAlpha = sg.alpha;
          c.fillStyle = sg.fill;
          c.fill(sg.path);
        }
        c.globalAlpha = 1;
      } else {
        cache.segs = []; cache.builtLen = ring.len;
      }

      // 当前位置：高度参考虚线 + 地面投影 + 头部辉光点 + 航向锥
      if (last) {
        const s = proj(last.e, last.n, last.h);
        const hasModel = modelVisible && [last.roll, last.pitch, last.hdg].every(Number.isFinite);
        const g = proj(last.e, last.n, 0);
        c.strokeStyle = p.drop; c.lineWidth = 1; c.setLineDash([3, 4]);
        c.beginPath(); c.moveTo(s[0], s[1]); c.lineTo(g[0], g[1]); c.stroke();
        c.setLineDash([]);
        c.fillStyle = p.drop;
        c.beginPath(); c.ellipse(g[0], g[1], 5, 2.4, 0, 0, Math.PI * 2); c.fill();
        if (hasModel) {
          drawRocket(c, s, last, w, h);
        } else if (Number.isFinite(last.hdg)) {
          // 模型隐藏时保留航向锥，轨迹方向仍可读。
          const L = Math.max(1.5, R * 0.09);
          const hr2 = last.hdg * Math.PI / 180;
          const tip = proj(last.e + Math.sin(hr2) * L, last.n + Math.cos(hr2) * L, last.h);
          const dx = tip[0] - s[0], dy = tip[1] - s[1];
          const dl = Math.hypot(dx, dy) || 1;
          const ux = dx / dl, uy = dy / dl, nx = -uy, ny = ux;
          const bw = Math.min(7, dl * 0.28);
          c.fillStyle = p.hdg; c.globalAlpha = 0.20;
          c.beginPath();
          c.moveTo(tip[0], tip[1]);
          c.lineTo(s[0] + nx * bw, s[1] + ny * bw);
          c.lineTo(s[0] - nx * bw, s[1] - ny * bw);
          c.closePath(); c.fill();
          c.globalAlpha = 0.75; c.strokeStyle = p.hdg; c.lineWidth = 1.4;
          c.beginPath(); c.moveTo(s[0], s[1]); c.lineTo(tip[0], tip[1]); c.stroke();
          c.globalAlpha = 1;
        }
        if (!hasModel) {
          // 纯轨迹模式使用圆点作为当前点标记。
          const hg = c.createRadialGradient(s[0], s[1], 0.5, s[0], s[1], 11);
          hg.addColorStop(0, p.mark); hg.addColorStop(1, 'rgba(0,0,0,0)');
          c.globalAlpha = 0.35; c.fillStyle = hg;
          c.beginPath(); c.arc(s[0], s[1], 11, 0, Math.PI * 2); c.fill();
          c.globalAlpha = 1;
          c.fillStyle = p.mark; c.strokeStyle = p.markEdge; c.lineWidth = 1.6;
          c.beginPath(); c.arc(s[0], s[1], 4.2, 0, Math.PI * 2); c.fill(); c.stroke();
        }
      }

      // 角落轴 gizmo：N/E/D 随相机旋转（正交投影单位向量）
      drawGizmo(c, w, h, p);
      // 高度色标 legend（有轨迹时显示）
      if (ring.len > 1) drawLegend(c, w, h, p, light);

      // 空态覆盖层显隐（网格照画）
      emptyEl.hidden = ring.len > 0;
      // 位置帧（0x08）曾收到但已过期：面板去色并标「数据过期」
      const pos = displayFrame(8);
      markStale(el.querySelector('.t3d-wrap') || el, !!pos && displayStale(8));

      // HUD：textContent 增量写；速度缺测（任一分量非有限）显示「—」，不按 0 算
      setText(q('dist'), last ? num(Math.hypot(last.n, last.e), 2) + ' m' : '—');
      setText(q('alt'), last ? num(last.h, 2) + ' m' : '—');
      setText(q('path'), ring.len ? num(pathLen, 1) + ' m' : '—');
      setText(q('gs'), lastVel && Number.isFinite(lastVel.vel_n_ms) && Number.isFinite(lastVel.vel_e_ms)
        ? num(Math.hypot(lastVel.vel_n_ms, lastVel.vel_e_ms), 2) + ' m/s' : '—');
      setText(q('att'), last && [last.roll, last.pitch, last.hdg].every(Number.isFinite)
        ? `${num(last.roll, 1)}° / ${num(last.pitch, 1)}° / ${num(last.hdg, 1)}°` : last ? '等待姿态' : '—');
      setText(q('n'), String(ring.len));
    }

    // 轨迹点使用米制透视投影。附在点上的箭体按像素取景，使远近量程下均可辨认。
    function drawRocket(c, center, pose, w, h) {
      const scale = Math.min(84, Math.max(40, Math.min(w, h) * 0.14)) / 3.125;
      const az = (90 - view.az) * Math.PI / 180, el = view.el * Math.PI / 180;
      const ca = Math.cos(az), sa = Math.sin(az), ce = Math.cos(el), se = Math.sin(el);
      // NED 单位向量在轨迹相机的右、下、朝观察者三个方向的分量。@ref MOD-002 §0
      const project = ([north, east, down]) => {
        const toward = north * sa + east * ca;
        return [center[0] + scale * (north * ca - east * sa),
          center[1] + scale * (toward * se + down * ce), toward * ce - down * se];
      };
      drawLander(c, { roll: pose.roll, pitch: pose.pitch, yaw: pose.hdg },
        project, ca, sa, ce, se, scale);
    }

    // N/E/D 轴 gizmo（左下角）：与主相机同 az/el 的正交投影，随拖拽旋转
    function drawGizmo(c, w, h, p) {
      const gx = 36, gy = h - 36, L = 19;
      const azr = view.az * Math.PI / 180, elr = view.el * Math.PI / 180;
      const ca = Math.cos(azr), sa = Math.sin(azr), ce = Math.cos(elr), se = Math.sin(elr);
      // 世界 (E,N,U) → 屏幕方向（y 向下）
      const dir = (x, y, z) => {
        const x1 = -x * ca + y * sa, y1 = -x * sa - y * ca;
        return [x1, -(y1 * se + z * ce)];
      };
      c.fillStyle = p.gizmoBg;
      c.beginPath(); c.arc(gx, gy, L + 9, 0, Math.PI * 2); c.fill();
      c.strokeStyle = p.gizmoLine; c.lineWidth = 1;
      c.beginPath(); c.arc(gx, gy, L + 9, 0, Math.PI * 2); c.stroke();
      const axes = [
        { v: dir(0, 1, 0), label: 'N', col: p.axisN },
        { v: dir(1, 0, 0), label: 'E', col: p.axisE },
        { v: dir(0, 0, -1), label: 'D', col: p.axisD },
      ];
      c.font = '600 9px "Cascadia Mono",Consolas,monospace';
      for (const ax of axes) {
        const ex = gx + ax.v[0] * L, ey = gy + ax.v[1] * L;
        c.strokeStyle = ax.col; c.lineWidth = 1.6;
        c.beginPath(); c.moveTo(gx, gy); c.lineTo(ex, ey); c.stroke();
        c.fillStyle = ax.col;
        c.beginPath(); c.arc(ex, ey, 2, 0, Math.PI * 2); c.fill();
        c.fillText(ax.label, ex + ax.v[0] * 5 - 3, ey + ax.v[1] * 5 + 3);
      }
    }

    // 高度色标 legend（右上角）：冷→暖竖条 + 高低程标注
    function drawLegend(c, w, h, p, light) {
      const lx = w - 22, ly = 16, lh = 62, lw = 8;
      const g = c.createLinearGradient(0, ly + lh, 0, ly);
      g.addColorStop(0, heightColor(0, light));
      g.addColorStop(0.5, heightColor(0.5, light));
      g.addColorStop(1, heightColor(1, light));
      c.fillStyle = g;
      c.beginPath();
      if (c.roundRect) c.roundRect(lx, ly, lw, lh, 3); else c.rect(lx, ly, lw, lh);
      c.fill();
      c.strokeStyle = p.gizmoLine; c.lineWidth = 1; c.stroke();
      c.fillStyle = p.legendTxt;
      c.font = '9px "Cascadia Mono",Consolas,monospace';
      c.textAlign = 'right';
      c.fillText(num(cache.hmax, 0) + 'm', lx - 4, ly + 8);
      c.fillText(num(cache.hmin, 0) + 'm', lx - 4, ly + lh);
      c.textAlign = 'left';
    }

    // ---------- 相机步进：惯性衰减 + 滚轮/预设 easing ----------
    function stepCamera() {
      let moving = false;
      const dragging = pointers.size > 0;
      if (!dragging) {
        // 拖拽惯性：速度指数衰减
        if (Math.abs(view.vaz) > 0.005 || Math.abs(view.vel) > 0.005) {
          view.az += view.vaz; view.el = clampEl(view.el + view.vel);
          view.vaz *= 0.90; view.vel *= 0.90;
          moving = true;
        } else { view.vaz = 0; view.vel = 0; }
        // 预设视角 easing
        if (view.tAz !== null) {
          const daz = view.tAz - view.az, del = view.tEl - view.el;
          if (Math.abs(daz) > 0.05 || Math.abs(del) > 0.05) {
            view.az += daz * 0.18; view.el += del * 0.18;
            moving = true;
          } else { view.az = view.tAz; view.el = view.tEl; view.tAz = null; view.tEl = null; }
        }
      }
      // 滚轮缩放 easing
      if (Math.abs(view.tZoom - view.zoom) > 0.0005) {
        view.zoom += (view.tZoom - view.zoom) * 0.16;
        moving = true;
      } else { view.zoom = view.tZoom; }
      return moving;
    }

    // ---------- rAF 循环：与 tick 解耦，hidden 停绘 ----------
    let raf = 0;
    function loop() {
      raf = requestAnimationFrame(loop);
      if (document.hidden) return;
      const moving = stepCamera();
      if (!dirty && !moving) return;
      dirty = false;
      try { draw(); } catch (e) { console.error(e); }
    }
    raf = requestAnimationFrame(loop);
    const onVis = () => { if (!document.hidden) dirty = true; };
    document.addEventListener('visibilitychange', onVis);

    // ---------- 交互 ----------
    const pointers = new Map();   // pointerId -> {x,y}
    let pinchD0 = 0, pinchZ0 = 1;
    const clampEl = (v) => Math.max(3, Math.min(89.5, v));
    const clampZoom = (v) => Math.max(0.15, Math.min(40, v));
    let lastMoveT = 0, lastDx = 0, lastDy = 0;

    function onDown(ev) {
      if (ev.button !== undefined && ev.button !== 0 && ev.pointerType === 'mouse') return;
      cv.setPointerCapture(ev.pointerId);
      pointers.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
      view.tAz = null; view.tEl = null;   // 拖拽打断预设 easing
      view.vaz = 0; view.vel = 0;
      if (pointers.size === 2) {
        const [a, b] = [...pointers.values()];
        pinchD0 = Math.hypot(a.x - b.x, a.y - b.y) || 1;
        pinchZ0 = view.tZoom;
      }
      ev.preventDefault();
    }
    function onMove(ev) {
      const prev = pointers.get(ev.pointerId);
      if (!prev) return;
      const z = getUiScale();   // 指针是视觉像素，布局是 zoom 后 CSS 像素
      const dx = (ev.clientX - prev.x) / z, dy = (ev.clientY - prev.y) / z;
      pointers.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
      if (pointers.size === 1) {
        // 单指 / 鼠标拖拽：轨道旋转（与 OrbitControls 同向）
        view.az -= dx * 0.35;
        view.el = clampEl(view.el + dy * 0.3);
        lastDx = -dx * 0.35; lastDy = dy * 0.3; lastMoveT = performance.now();
        dirty = true;
      } else if (pointers.size === 2) {
        // 双指捏合：缩放
        const [a, b] = [...pointers.values()];
        const d = Math.hypot(a.x - b.x, a.y - b.y) || 1;
        view.tZoom = clampZoom(pinchZ0 * d / pinchD0);
        dirty = true;
      }
    }
    function onUp(ev) {
      pointers.delete(ev.pointerId);
      // 释放时把最近拖拽速度转为惯性（60ms 内的移动才算有效甩动）
      if (pointers.size === 0 && performance.now() - lastMoveT < 60) {
        view.vaz = lastDx; view.vel = lastDy;
      }
      try { cv.releasePointerCapture(ev.pointerId); } catch (e) { /* 忽略 */ }
    }
    function onWheel(ev) {
      ev.preventDefault();
      view.tZoom = clampZoom(view.tZoom * Math.exp(-ev.deltaY * 0.0012));
      dirty = true;
    }
    function setView(name) {
      const v = VIEWS[name];
      if (!v) return;
      view.tAz = v.az; view.tEl = v.el;
      view.vaz = 0; view.vel = 0;
      viewBtns.forEach((b) => b.classList.toggle('on', b.dataset.v === name));
      dirty = true;
    }
    function resetView() {
      view.tAz = VIEWS.iso.az; view.tEl = VIEWS.iso.el;
      view.vaz = 0; view.vel = 0;
      view.tZoom = 1; view.autoFit = true;
      fitBtn.classList.add('on');
      viewBtns.forEach((b) => b.classList.toggle('on', b.dataset.v === 'iso'));
      dirty = true;
    }
    cv.addEventListener('pointerdown', onDown);
    cv.addEventListener('pointermove', onMove);
    cv.addEventListener('pointerup', onUp);
    cv.addEventListener('pointercancel', onUp);
    cv.addEventListener('wheel', onWheel, { passive: false });
    cv.addEventListener('dblclick', resetView);

    const onBar = (ev) => {
      const vb = ev.target.closest('.t3d-views button');
      if (vb) { setView(vb.dataset.v); return; }
      if (ev.target.closest('[data-act=fit]')) {
        view.autoFit = !view.autoFit;
        fitBtn.classList.toggle('on', view.autoFit);
        dirty = true;
        return;
      }
      if (ev.target.closest('[data-act=model]')) {
        modelVisible = !modelVisible;
        modelBtn.classList.toggle('on', modelVisible);
        modelBtn.setAttribute('aria-pressed', String(modelVisible));
        dirty = true;
      }
    };
    el.querySelector('.t3d-bar').addEventListener('click', onBar);

    // 面板拖拽缩放 / 窗口变化 / 主题切换都只置脏，下一帧统一重绘
    const ro = new ResizeObserver(() => { dirty = true; });
    ro.observe(stage);
    const onWinResize = () => { dirty = true; };
    window.addEventListener('resize', onWinResize);
    const onTheme = () => { dirty = true; };
    window.addEventListener('theme', onTheme);

    const off = ctx.onTick(ingest);
    // 断链时没有 tick：每秒置脏一次，让「数据过期」标记能显示出来
    const staleTimer = setInterval(() => { dirty = true; }, 1000);
    backfill();
    draw();

    return () => {
      alive = false;
      off();
      clearInterval(staleTimer);
      cancelAnimationFrame(raf);
      document.removeEventListener('visibilitychange', onVis);
      document.removeEventListener('visibilitychange', onVisGap);
      ro.disconnect();
      window.removeEventListener('resize', onWinResize);
      window.removeEventListener('theme', onTheme);
      cv.removeEventListener('pointerdown', onDown);
      cv.removeEventListener('pointermove', onMove);
      cv.removeEventListener('pointerup', onUp);
      cv.removeEventListener('pointercancel', onUp);
      cv.removeEventListener('wheel', onWheel);
      cv.removeEventListener('dblclick', resetView);
    };
  },
};
