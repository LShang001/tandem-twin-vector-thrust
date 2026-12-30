/** @file scope.js  @module LinkHub/波形
 * @brief 绘制实时波形。 @details 将历史采样增量与快照缓冲交给独立渲染循环。
 * @frame 服务端时间轴  @units 秒，幅值随通道 */
// 数据：默认由 WebSocket wave_sub 事件驱动高频流供数（毫秒级到达），/api/analysis/series 做首屏预热与低频补漏；
//       无 wave 流（旧服务/外部 mock）时自动回退到周期 HTTP 增量拉取，ctx.onTick 快照兜底即时读数。
//       后端 /api/history 实测只有 n 参数、仅 6 个字段，不适合全通道回填，故不用。
// 渲染：rAF 与数据到达合批；有新数据/交互才重绘，跟随显示器原生刷新率；
//       document.hidden 或画布滚出视口（IntersectionObserver）时暂停；网格层离屏缓存。
// 时间：一律服务端秒（serverNow / 帧时间戳 / series 的 t），与 /api/analysis/series 同一时钟。
// 缺口：相邻采样间隔超过中位间隔 5 倍处折线断开，不把掉数据画成直线。
// 垂直：首次适配后保持量程，可手动重新适配、选择 V/div、拖动偏移或启用 AC 耦合。
// 水平：时基档位 + 滚轮连续缩放 + 拖拽平移 + 双击复位；RUN/HOLD/SINGLE。
// 触发：源/电平/沿/Auto-Normal-Single；触发点竖标记；Normal 未触发冻结画面显示「等待触发」。
// 显示：叠加/分轨；10×8 graticule（分轨每带 10×2）；数字荧光余晖按数据年龄分级透明度。
// 测量：min/max/mean/RMS/峰峰值/过零法估计频率，textContent 增量写。
// 光标：十字光标读数 + Shift 选区 Δt/Δv/min/max，复用 charts.js 的 installCrosshair/xhOverlay。
// 导出：PNG 快照（toBlob）与可见窗口 CSV（通道×时间宽表）。
// 数学：A−B 与 d/dt 派生通道，参与显示与测量。状态持久化 localStorage 键 linkhub.scope。
// 坐标：全局 CSS zoom 存在，指针屏幕坐标一律除 getUiScale() 换算回画布 CSS 像素。
import { esc, api, setText, getUiScale, currentTheme, serverNow, isStale } from './core.js';
import { fitCanvas, palette, installCrosshair, xhOverlay, frameTime, gapLimit } from './charts.js';
import { createWaveStream, mergeSamples, wheelPixels } from './wave-stream.js';

// ---------- 通道表 ----------
const CHANNELS = [
  { key: 'roll_deg', label: '横滚', unit: '°', group: '姿态' },
  { key: 'pitch_deg', label: '俯仰', unit: '°', group: '姿态' },
  { key: 'heading_deg', label: '航向', unit: '°', group: '姿态' },
  { key: 'alt_fu_m', label: '融合高度', unit: 'm', group: '位置' },
  { key: 'alt_bar_m', label: '气压高度', unit: 'm', group: '位置' },
  { key: 'rel_n_m', label: '北向位移', unit: 'm', group: '位置' },
  { key: 'rel_e_m', label: '东向位移', unit: 'm', group: '位置' },
  { key: 'vel_up_ms', label: '升降速度', unit: 'm/s', group: '速度' },
  { key: 'vel_n_ms', label: '北向速度', unit: 'm/s', group: '速度' },
  { key: 'vel_e_ms', label: '东向速度', unit: 'm/s', group: '速度' },
  { key: 'gyro_x_dps', label: '陀螺 X', unit: '°/s', group: 'IMU' },
  { key: 'gyro_y_dps', label: '陀螺 Y', unit: '°/s', group: 'IMU' },
  { key: 'gyro_z_dps', label: '陀螺 Z', unit: '°/s', group: 'IMU' },
  { key: 'acc_x_ms2', label: '加速度 X', unit: 'm/s²', group: 'IMU' },
  { key: 'acc_y_ms2', label: '加速度 Y', unit: 'm/s²', group: 'IMU' },
  { key: 'acc_z_ms2', label: '加速度 Z', unit: 'm/s²', group: 'IMU' },
  { key: 'bat_voltage_v', label: '电池电压', unit: 'V', group: '电源' },
  { key: 'bat_current_a', label: '电池电流', unit: 'A', group: '电源' },
  { key: 'p1_mpa', label: 'P1 氧压', unit: 'MPa', group: '液体火箭' },
  { key: 'p2_mpa', label: 'P2 氧压', unit: 'MPa', group: '液体火箭' },
  { key: 'mag_norm_ut', label: '磁模长', unit: 'µT', group: '磁' },
  { key: 'mag_x_ut', label: '磁 X', unit: 'µT', group: '磁' },
  { key: 'mag_y_ut', label: '磁 Y', unit: 'µT', group: '磁' },
  { key: 'mag_z_ut', label: '磁 Z', unit: 'µT', group: '磁' },
  { key: 'temp_c', label: '温度', unit: '°C', group: '磁' },
  ...[1, 2, 3, 4, 7].map(i => ({ key: `pwm${i}_us`, label: `OUT ${i}`, unit: 'µs', group: '板载 PWM' })),
  { key: 'tvc_upper_deg', label: '角度 1', unit: '°', group: '遥测指令' },
  { key: 'tvc_lower_deg', label: '角度 2', unit: '°', group: '遥测指令' },
  { key: 'motor_front_pct', label: '输出 3', unit: '%', group: '遥测指令' },
  { key: 'motor_rear_pct', label: '输出 4', unit: '%', group: '遥测指令' },
];
// F7、任务 CSV 按需发现。只恢复已选择的通道，不让普通遥测面板常驻整套任务字段。
const TASK_CHANNELS = new Map();
function taskColumn(key, label, unit = '', group = '任务飞行') {
  TASK_CHANNELS.set(key, { key, label, unit, group });
}
for (const [field, label, unit] of [
  ['phase','任务阶段'],['reason','退出原因'],['index','航点序号'],['count','航点数'],['result','指令结果'],
  ['home_status','起飞点状态'],['rtl','返航阶段'],['rtl_step','返航段序号'],['rtl_count','返航段数'],
  ['home_distance','距起飞点','m'],['launch_alt','相对起飞高度','m'],['heading_deg','任务机头航向','°'],
]) {
  taskColumn('mission_' + field, label, unit);
  if (!['heading_deg','count','result'].includes(field)) {
    taskColumn(['home_distance','launch_alt'].includes(field) ? field + '_m' : field, label, unit, '任务轨迹');
  }
}
for (const [axis, label] of [['n','北'],['e','东'],['up','上']]) {
  const suffix = axis + '_m';
  for (const [field, title] of [['position','导航'],['target','位置目标'],['home','起飞点'],['destination','航段终点']]) {
    taskColumn('mission_' + field + '_' + suffix, title + ' · ' + label, 'm', '任务位置');
    if (field !== 'destination') taskColumn((field === 'position' ? '' : field + '_') + suffix,
      title + ' · ' + label, 'm', '任务轨迹');
  }
  taskColumn('truth_' + axis + '_m', '模型 · ' + label, 'm', '仿真真值');
  taskColumn('truth_launch_' + axis + '_m', '相对起飞点 · ' + label, 'm', '仿真真值');
}
for(const [key,label,unit] of [
  ['truth_h_m','高度真值','m'],['truth_n_m','北向真值','m'],['truth_e_m','东向真值','m'],
  ['truth_roll_deg','横滚真值','°'],['truth_pitch_deg','俯仰真值','°'],['truth_yaw_deg','航向真值','°'],
  ['truth_vn_ms','北速真值','m/s'],['truth_ve_ms','东速真值','m/s'],['truth_vd_ms','地速真值（向下）','m/s'],
  ['roll_deg','摆座横滚','°'],['pitch_deg','摆座俯仰','°'],['rotor1_pct','转子 1','%'],['rotor2_pct','转子 2','%'],
  ['rc_age_ms','遥控帧龄','ms'],['rx_drop','注入丢弃','帧'],['rc_frames','遥控帧数','帧'],['imu_gap_s','IMU 缺样','s'],
  ...[1,2,3,4].map(i=>[`out${i}_pct`,`虚拟 OUT ${i}`,'%']),
]) taskColumn('hil_'+key,label,unit,'HIL 台架');
const isHeading = key => key === 'heading_deg' || key === 'mission_heading_deg' || key === 'hil_truth_yaw_deg';
// 12 色通道palette：叠加/分轨、desk 色标、轴标签、测量行共用同一颜色
const COLORS = ['#22d3ee', '#22c55e', '#f59e0b', '#ef4444', '#3b82f6', '#a78bfa',
  '#f472b6', '#34d399', '#fbbf24', '#60a5fa', '#fb7185', '#4ade80'];
// 浅色一套：与 COLORS 同序同色相的深色，白底上曲线/色标/读数才可辨
const COLORS_LIGHT = ['#0e7490', '#15803d', '#b45309', '#dc2626', '#2563eb', '#7c3aed',
  '#be185d', '#0f766e', '#a16207', '#0369a1', '#be123c', '#4d7c0f'];
const TIMEBASES = [0.5, 1, 2, 5, 10, 30, 60, 120];   // 全窗时基档位（秒）
const SPAN_MIN = 0.2, SPAN_MAX = 600;               // 滚轮连续缩放边界
const MAX_KEEP = 20000;                             // 每通道本地缓冲上限（与后端一致）
const TRIM_AT = Math.round(MAX_KEEP * 1.25);        // 超过 1.25 倍上限才批量裁剪：摊销 O(1)，不逐点 splice
const HD_MS = 180;                                 // 无 WS 流时的 HTTP 增量兜底间隔
const STREAM_SYNC_MS = 2500;                       // 流式运行时的后台低频对账间隔
const MEAS_MS = 250;                                // 统计表（RMS/频率等）计算与 DOM 写入节流
const HD_RATE = 220;                                // 包含 200 Hz 板载记录和时标抖动余量
const VDIVS = [];                                   // 1-2-5 步进垂直档位
for (let e = -3; e <= 4; e++) for (const m of [1, 2, 5]) VDIVS.push(m * Math.pow(10, e));
const STORE_KEY = 'linkhub.scope';
const TRIG_PRE = 0.5;                               // SINGLE/Normal 触发前保留 50% 窗口

const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

/** 升序时序里第一个 t >= target 的下标 */
function lowerBound(arr, target) {
  let lo = 0, hi = arr.length;
  while (lo < hi) { const mid = (lo + hi) >> 1; if (arr[mid].t < target) lo = mid + 1; else hi = mid; }
  return lo;
}
// 回放时右端正好是最后一帧，统计、读数与导出都要包含这一帧。
function rightBound(arr, time) {
  const i = lowerBound(arr, time);
  // 允许浮点秒往返的一个最低有效位。旧版毫秒舍入只在旧回放时钟处补偿。
  return i < arr.length && arr[i].t - time <= Math.abs(time) * Number.EPSILON ? i + 1 : i;
}


/** 数值紧凑格式（轴标签/徽章用），按量级切小数位 */
function fmtNum(v) {
  const a = Math.abs(v);
  if (!Number.isFinite(v)) return '—';
  if (a >= 10000) return (v / 1000).toFixed(0) + 'k';
  if (a >= 1000) return (v / 1000).toFixed(1) + 'k';
  if (a >= 100) return v.toFixed(0);
  if (a >= 10) return v.toFixed(1);
  if (a >= 1) return v.toFixed(2);
  if (a === 0) return '0';
  if (a >= 0.01) return v.toFixed(3);
  return v.toExponential(1);
}
/** 时间刻度格式：亚秒毫秒、秒、分钟 */
function fmtTime(sec) {
  const a = Math.abs(sec);
  if (a < 1) return Math.round(sec * 1000) + 'ms';
  if (a < 60) return (a < 10 ? sec.toFixed(1) : Math.round(sec)) + 's';
  return (sec / 60).toFixed(a % 60 < 1 ? 0 : 1) + 'min';
}
function fmtVdiv(v) { return fmtNum(v) + '/div'; }

/**
 * 展平 telemetry：后端是 {功能码: {字段: 值}} 两层，取所有数值字段并记下所属功能码。
 * 跳过回放快照 replay（回放数据由 /api/analysis/series 按记录时间戳提供，
 * 与实时帧同名字段混在一起时谁覆盖谁取决于遍历顺序）。
 */
function flattenTele(tele) {
  const out = {};
  if (!tele) return out;
  for (const [func, f] of Object.entries(tele)) {
    if (func === 'replay' || !f || typeof f !== 'object') continue;
    for (const [k, v] of Object.entries(f)) {
      if (typeof v === 'number' && Number.isFinite(v)) out[k] = { v, func };
    }
  }
  return out;
}

/** 航向解卷绕：相邻差超过 180° 时累加 ±360°，消除 ±180° 处的跳变 */
function unwrapDeg(src) {
  const out = new Array(src.length);
  let off = 0;
  for (let i = 0; i < src.length; i++) {
    if (i) {
      const d = src[i].v - src[i - 1].v;
      if (d > 180) off -= 360; else if (d < -180) off += 360;
    }
    out[i] = { t: src[i].t, v: src[i].v + off };
  }
  return out;
}

/** 下载 blob：a[download] 触发，验收可断言 createObjectURL/click */
function download(blob, name) {
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url; a.download = name;
  document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 8000);
}
function stamp() {
  const d = new Date(), p = (n) => String(n).padStart(2, '0');
  return `${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}-${p(d.getHours())}${p(d.getMinutes())}${p(d.getSeconds())}`;
}

// ==================== 挂载 ====================
export function mountScope(el, ctx) {
  // ---------- 状态 ----------
  const S = {
    mode: 'overlay',          // overlay 叠加 | split 分轨
    span: 10,                 // 时基（全窗秒）
    tEnd: null,               // null = 跟随实时；数值 = 冻结右端
    run: 'run',               // run | hold
    persist: false,           // 数字荧光余晖（默认关闭以保证主曲线清晰，可在工具条开启）
    trig: { src: 'roll_deg', level: 0, edge: 'rise', mode: 'auto' },
    armed: false,             // SINGLE 已武装
    lastTrig: null,           // 最近触发时刻（竖标记）
    waitTrig: false,          // Normal/Single 等待触发
    chans: [],                // {key,on,vert('auto'|数值),offset,ac,unwrap,math}
  };
  const known = new Map(CHANNELS.map((c) => [c.key, { ...c }]));
  let taskCsv = false;
  function channel(key, group) {
    // 普通 CSV 也会出现 phase、index，只在识别出整组任务轨迹列时赋予这些列任务含义。
    const task = (taskCsv || key.startsWith('mission_') || key.startsWith('hil_')) && TASK_CHANNELS.get(key);
    return task || {key, label:key, unit:'', group};
  }
  function discover(key, group) {
    if (known.has(key)) return false;
    known.set(key, channel(key, group));
    return true;
  }
  // key -> [{t,v}] 升序缓冲。超过 TRIM_AT 才一次性裁到 MAX_KEEP（摊销 O(1)），
  // 读侧仍是普通数组，二分与下标访问不变。
  const buf = new Map();
  // 手动冻结保留独立的数组视图；采样点插入后不可变。单次触发仍要等后半窗到齐。
  let frozen = null;
  const displayBuffer = key => (S.run === 'hold' && frozen ? frozen : buf).get(key) || [];
  let replayId = null, replayStopped = false;
  const stream = createWaveStream(ctx, () => backfill());
  const nowSec = () => {
    const time = stream.now();
    return replayId !== null && generation == null ? Math.max(time, Math.round(time*1000)/1000) : time;
  };
  let generation = ctx.state?.status?.wave_gen;
  let epoch = 0;
  const lastHd = new Map();   // key -> 最近一次高密度合并的时间戳
  const funcOf = new Map();   // key -> 所属功能码（过期判定用）
  // 快照只用于及时显示当前值，不提前推进高密度曲线的尾点。
  const latest = new Map();
  let alive = true, raf = 0, hdTimer = 0, backfillTimer = 0;
  let lastErr = '', lastPull = 0, lastSyncPerf = 0, lastMeas = 0;
  let bufVersion = 0;         // 数据变更计数（数学通道缓存失效用）
  let drawnVersion = -1;      // 上次绘制时的数据版本
  let drawnEnd, drawnSpan;    // 上次绘制时的视窗右端与时基（undefined 保证首帧必画）
  let dirty = true;           // 交互/布局/主题变化置脏
  let lastDraw = -Infinity;
  let onScreen = true;        // IntersectionObserver：画布是否在视口内
  let hiddenAt = 0;           // 页面转入后台的服务端时刻（回到前台补拉用）
  let needed = new Set();     // 订阅键集合：显示通道 + 数学源 + 触发源
  let xh = null;              // charts.js 十字光标状态
  let gridCache = null, gridKey = '';
  const perf = { samples: [], p95: 0, p50: 0, n: 0, lastReport: 0 };

  // ---------- 持久化恢复 ----------
  function defaultChans() {
    return ['roll_deg', 'pitch_deg', 'heading_deg'].map((k) =>
      ({ key: k, on: true, vert: 'auto', offset: 0, ac: false, unwrap: k === 'heading_deg', math: null }));
  }
  function restore() {
    let p = null;
    try { p = JSON.parse(localStorage.getItem(STORE_KEY) || 'null'); } catch (e) { p = null; }
    S.chans = defaultChans();
    if (!p || typeof p !== 'object') return;
    if (p.mode === 'split' || p.mode === 'overlay') S.mode = p.mode;
    if (Number.isFinite(p.span)) S.span = clamp(p.span, SPAN_MIN, SPAN_MAX);
    if (typeof p.persist === 'boolean') S.persist = p.persist;
    if (p.trig && typeof p.trig === 'object') {
      const t = p.trig;
      if (typeof t.src === 'string') S.trig.src = t.src;
      if (Number.isFinite(t.level)) S.trig.level = t.level;
      if (t.edge === 'rise' || t.edge === 'fall') S.trig.edge = t.edge;
      if (['auto', 'normal', 'single'].includes(t.mode)) S.trig.mode = t.mode;
    }
    if (Array.isArray(p.chans) && p.chans.length) {
      const list = [];
      for (const c of p.chans) {
        if (!c || typeof c.key !== 'string') continue;
        if (c.math && (c.math.type === 'sub' || c.math.type === 'diff')) {
          const a = c.math.a, b = c.math.b;
          if (typeof a !== 'string') continue;
          if (c.math.type === 'sub' && typeof b !== 'string') continue;
          list.push({ key: c.key, on: c.on !== false, vert: c.vert === 'auto' || !Number.isFinite(c.vert) ? 'auto' : c.vert, offset: Number(c.offset) || 0, ac: !!c.ac, unwrap: false, math: { type: c.math.type, a, b } });
          continue;
        }
        if (!known.has(c.key) && TASK_CHANNELS.has(c.key)) discover(c.key, '回放');
        if (!known.has(c.key)) continue;
        const unwrap = typeof c.unwrap === 'boolean' ? c.unwrap : isHeading(c.key);
        list.push({ key: c.key, on: c.on !== false, vert: c.vert === 'auto' || !Number.isFinite(c.vert) ? 'auto' : c.vert, offset: Number(c.offset) || 0, ac: !!c.ac, unwrap, math: null });
      }
      if (list.length) S.chans = list;
    }
  }
  let saveTimer = 0;
  function saveNow() {
    if (!saveTimer) return;
    clearTimeout(saveTimer); saveTimer = 0;
    try {
      localStorage.setItem(STORE_KEY, JSON.stringify({
        mode: S.mode, span: S.span, persist: S.persist, trig: S.trig,
        chans: S.chans.map((c) => ({ key: c.key, on: c.on, vert: c.vert, offset: c.offset, ac: c.ac, unwrap: !!c.unwrap, math: c.math })),
      }));
    } catch (e) { /* 隐私模式忽略 */ }
  }
  function save() {
    clearTimeout(saveTimer);
    saveTimer = setTimeout(saveNow, 200);
  }
  window.addEventListener('pagehide', saveNow);
  restore();

  // ---------- DOM 骨架（只建一次） ----------
  el.innerHTML = `
    <div class="scope-root">
      <div class="scope-top" data-k="top">
        <span class="sc-source" data-k="source" role="status">等待数据</span>
        <button class="sc-btn sc-run" data-k="run" title="恢复刷新，跟随当前数据">运行</button>
        <button class="sc-btn sc-hold" data-k="hold" title="冻结视窗，后台继续采集">冻结</button>
        <button class="sc-btn" data-k="fit" title="按当前窗口适配全部可见通道，重置垂直偏移">适配</button>
        <div class="seg sc-seg" data-k="mode">
          <button data-m="overlay" title="所有通道共用一个绘图区">叠加</button>
          <button data-m="split" title="每通道一条独立水平带">分轨</button>
        </div>
        <div class="seg sc-seg sc-tb" data-k="tb">
          ${TIMEBASES.map(s => `<button data-s="${s}" title="全窗 ${s} 秒">${s}s</button>`).join('')}
        </div>
        <select class="sc-span" data-k="span" aria-label="波形时间窗">
          <option disabled value="">自定义</option>
          ${TIMEBASES.map(s => `<option value="${s}">${s} s</option>`).join('')}
        </select>
        <button class="sc-btn sc-single" data-k="single" title="单次捕获：触发后冻结，保留触发前 50% 窗口">单次</button>
        <button class="sc-btn" data-k="trig" title="触发设置">⚡触发</button>
        <button class="sc-btn sc-persist" data-k="persist" title="数字荧光余晖：新亮旧暗">余晖</button>
        <button class="sc-btn" data-k="export" title="导出波形图或当前窗口数据" aria-haspopup="true">导出</button>
      </div>
      <div class="scope-desk" data-k="desk"></div>
      <div class="scope-stage" data-k="stage">
        <canvas class="scope-cv" data-k="cv" title="底部横轴滚轮缩放时基/拖拽平移 · 右侧纵轴滚轮调V/div/拖拽平移 · 双击轴复位 · 通道标签滚轮调V/div"></canvas>
        <div class="scope-flag" data-k="flag" hidden></div>
      </div>
      <div class="scope-meas" data-k="meas" role="table" aria-label="当前窗口统计"></div>
      <div class="sc-pop" data-k="pop" hidden></div>
    </div>`;
  const root = el.querySelector('.scope-root');
  const top = el.querySelector('[data-k=top]');
  const sourceTag = top.querySelector('[data-k=source]');
  const chips = new Map();
  const desk = el.querySelector('[data-k=desk]');
  const stage = el.querySelector('[data-k=stage]');
  const cv = el.querySelector('[data-k=cv]');
  const flag = el.querySelector('[data-k=flag]');
  const meas = el.querySelector('[data-k=meas]');
  const pop = el.querySelector('[data-k=pop]');
  const meta = (k) => known.get(k) || { key: k, label: k, unit: '', group: '其他' };
  const colorOf = (i) => (currentTheme() === 'light' ? COLORS_LIGHT : COLORS)[i % COLORS.length];
  // 聚焦仅改变绘图集合，保留订阅、原有开关和量程，不写入用户布局。
  let focus = null;
  const visChans = () => {
    if (focus && (!focus.on || !S.chans.includes(focus))) focus = null;
    return focus ? [focus] : S.chans.filter(c => c.on);
  };
  meas.addEventListener('click', ev => {
    const button = ev.target.closest('[data-focus]');
    if (!button) return;
    const ch = S.chans.find(c => c.on && c.key === button.dataset.focus);
    if (!ch) return;
    focus = focus === ch ? null : ch;
    for (const [key, chip] of chips) chip.el.classList.toggle('sc-muted', !!focus && key !== focus);
    dirty = true;
  });

  // ---------- 订阅键集合 ----------
  function syncNeeded() {
    const set = new Set();
    for (const c of S.chans) {
      if (c.math) { set.add(c.math.a); if (c.math.b) set.add(c.math.b); }
      else set.add(c.key);
    }
    if (S.trig.src) set.add(S.trig.src);
    needed = set;
    stream.channels(set);
    // 不再订阅的通道释放缓冲与派生缓存（删掉的通道/数学通道不再占内存）
    for (const k of [...buf.keys()]) {
      if (!set.has(k)) { buf.delete(k); lastHd.delete(k); unwrapCache.delete(k); }
    }
    const chanKeys = new Set(S.chans.map((c) => c.key));
    for (const k of [...mathCache.keys()]) if (!chanKeys.has(k)) mathCache.delete(k);
  }

  // ---------- 数据层 ----------
  /** 写入一个采样点；触发源在此做沿检测 */
  function pushPoint(k, t, v, live = true) {
    if (!Number.isFinite(t) || !Number.isFinite(v)) return;
    let arr = buf.get(k);
    if (!arr) { arr = []; buf.set(k, arr); }
    const prev = arr.length ? arr[arr.length - 1] : null;
    if (prev && t <= prev.t) return;        // 时间必须前进（乱序/同一帧重复丢弃）
    arr.push({ t, v });
    bufVersion++;
    if (arr.length > TRIM_AT) arr.splice(0, arr.length - MAX_KEEP);
    if (live && k === S.trig.src && prev) detectTrigger(prev.v, v, t);
  }
  /** 沿触发检测：上升 prev<level<=now，下降 prev>level>=now */
  function detectTrigger(prevV, nowV, t) {
    if (S.run !== 'run') return;
    const { level, edge, mode } = S.trig;
    const hit = edge === 'rise' ? (prevV < level && nowV >= level) : (prevV > level && nowV <= level);
    if (!hit) return;
    // 触发抑制：距上次触发不足 30% 窗口忽略，避免高频信号每点都触发
    if (S.lastTrig !== null && t - S.lastTrig < S.span * 0.3) return;
    S.lastTrig = t;
    if (mode === 'single' && S.armed) {
      S.armed = false; S.waitTrig = false;
      S.tEnd = t + S.span * (1 - TRIG_PRE);   // 触发点居中，保留前 50%
      S.run = 'hold';
      syncRunBtns();
    } else if (mode === 'normal') {
      S.waitTrig = false;
      S.tEnd = t + S.span * (1 - TRIG_PRE);
    }
    // auto：只记触发时刻供竖标记，视口照常跟随实时
  }

  function ingest(k, raw, history) {
    if (!raw?.length || !needed.has(k)) return;
    const before = buf.get(k) || [];
    const prev = before.at(-1);
    const points = mergeSamples(before, raw);
    const tail = points.at(-1);
    if (!tail || (points === before && prev === tail)) return;
    if (points !== before) {
      unwrapCache.delete(k);
      statCache.delete(k);
      if (!frozen) dirty = true;
    }
    buf.set(k, points);
    lastHd.set(k, tail.t);
    bufVersion++;
    if (!history && k === S.trig.src && S.run === 'run') {
      // 只对本次追加的尾部检查触发，保留首包中的真实边沿。
      const start = prev ? lowerBound(points, prev.t) + 1 : 1;
      for (let i = start; i < points.length; i++) {
        detectTrigger(points[i - 1].v, points[i].v, points[i].t);
      }
    }
  }
  async function pullSeries(history) {
    if (!alive) return;
    syncNeeded();
    const keys = [...needed];
    if (!keys.length) return;
    // 回填：按时窗与后台缺口估算点数；增量：按距最旧一条通道上次合并的时长估算，
    // 页面从后台回来时自动放大，补齐后台期间的数据。
    let n;
    let since = null;
    const now = nowSec();
    if (history) {
      const gapS = hiddenAt ? Math.max(0, now - hiddenAt) : 0;
      n = Math.max(600, Math.min(MAX_KEEP, Math.ceil((S.span + gapS) * HD_RATE) + 300));
    } else {
      let oldest = now;
      for (const k of keys) oldest = Math.min(oldest, lastHd.get(k) ?? now - 6);
      // 某通道在服务端已停更时 lastHd 会越来越旧：增量最多按 30 s 估算，长缺口交给 backfill
      oldest = Math.max(oldest, now - 30);
      // 单次增量点数设合理上限，防止单个低频/断流通道把全通道拉取撑大到数万点
      n = Math.max(160, Math.min(2400, Math.ceil((now - oldest) * HD_RATE) + 120));
      // 服务端按 since 从缓冲尾部向前取，追平后每次只复制新点；ingest 仍按时间戳去重
      since = Math.max(oldest - 0.25, now - 12);
    }
    const source = epoch;
    try {
      const q = since === null ? '' : `&since=${since.toFixed(3)}`;
      const r = await api(`/api/analysis/series?channels=${encodeURIComponent(keys.join(','))}&n=${n}${q}`);
      if (!alive || epoch !== source || !stream.matches(r)) return;
      if (r?.ok && r.series) {
        for (const k of keys) ingest(k, r.series[k], history);
        lastErr = '';
      } else if (r?.error) lastErr = r.error;
    } catch (e) { if (alive) lastErr = e.message; }
  }
  function backfill() {
    lastPull = nowSec();
    lastSyncPerf = performance.now();
    return pullSeries(true);
  }
  async function hdPull() {
    const replay = ctx.state?.status?.replay;
    if (!document.hidden && onScreen && !replay?.paused && !replay?.finished) {
      // WS 流式供数活跃时，HTTP 只做低频对账补漏（不推进流末点，只补齐可能丢失的样本）；流停止时自动全速接管。
      if (!stream.streaming) await pullSeries(false);
      else if (performance.now() - lastSyncPerf > STREAM_SYNC_MS) {
        lastSyncPerf = performance.now();
        await pullSeries(false);
      }
    }
    scheduleHd();
  }
  function scheduleHd() {
    if (alive) {
      clearTimeout(hdTimer);
      hdTimer = setTimeout(hdPull, stream && stream.streaming ? 400 : HD_MS);
    }
  }

  // ---------- 数学通道 ----------
  const mathCache = new Map();   // key -> {ver, tMin, tMax, data}
  function mathData(ch, tMin, tMax) {
    const ck = `${ch.key}|${tMin.toFixed(3)}|${tMax.toFixed(3)}|${bufVersion}`;
    const hit = mathCache.get(ch.key);
    if (hit && hit.ck === ck) return hit.data;
    const A = displayBuffer(ch.math.a);
    const out = [];
    const i0 = lowerBound(A, tMin), i1 = rightBound(A, tMax);
    if (ch.math.type === 'diff') {
      // 使用缓冲区中的相邻点，右侧样本就绪才显示中心差分。视口边界不参与计算。
      for (let i = Math.max(1, i0); i < Math.min(i1, A.length - 1); i++) {
        const a = A[i - 1], b = A[i + 1], dt = b.t - a.t;
        if (dt > 1e-9) out.push({ t: A[i].t, v: (b.v - a.v) / dt });
      }
    } else {
      // 以 A 的采样时刻线性插值 B。等到右端点到齐，避免后来改写差值。
      const B = displayBuffer(ch.math.b);
      const tol = Math.max(0.1, (tMax - tMin) / 100);
      for (let i = i0; i < i1; i++) {
        const t = A[i].t, j = lowerBound(B, t), right = B[j], left = B[j - 1];
        if (!right) break;
        if (right.t === t) out.push({ t, v: A[i].v - right.v });
        else if (left && right.t - left.t <= tol * 4) {
          const f = (t - left.t) / (right.t - left.t);
          out.push({ t, v: A[i].v - (left.v + f * (right.v - left.v)) });
        }
      }
    }
    mathCache.set(ch.key, { ck, data: out });
    return out;
  }
  // 航向解卷绕缓存：缓冲头部不变时只对新增点增量解卷绕；裁剪后（头部对象变化）整体重算
  const unwrapCache = new Map();   // key -> {head, n, out}
  function unwrapped(key, src) {
    if (!src.length) return src;
    let c = unwrapCache.get(key);
    if (!c || c.head !== src[0] || src.length < c.n) {
      c = { head: src[0], n: src.length, out: unwrapDeg(src) };
      unwrapCache.set(key, c);
      return c.out;
    }
    for (let i = c.n; i < src.length; i++) {
      const last = c.out[i - 1];
      const d = src[i].v - src[i - 1].v;
      const off = last.v - src[i - 1].v + (d > 180 ? -360 : d < -180 ? 360 : 0);
      c.out.push({ t: src[i].t, v: src[i].v + off });
    }
    c.n = src.length;
    return c.out;
  }
  function chanData(ch, tMin, tMax) {
    if (ch.math) return mathData(ch, tMin, tMax);
    const src = displayBuffer(ch.key);
    return ch.unwrap ? unwrapped(ch.key, src) : src;
  }
  function chanMeta(ch) {
    if (!ch.math) return meta(ch.key);
    const a = meta(ch.math.a);
    if (ch.math.type === 'diff') return { key: ch.key, label: `d(${a.label})/dt`, unit: a.unit ? a.unit + '/s' : '', group: '数学' };
    const b = meta(ch.math.b);
    return { key: ch.key, label: `${a.label}−${b.label}`, unit: a.unit === b.unit ? a.unit : '', group: '数学' };
  }

  // ---------- 可见窗口统计（单遍：min/max/mean/RMS/过零计数） ----------
  function statsOf(data, tMin, tMax) {
    const i0 = lowerBound(data, tMin), i1 = rightBound(data, tMax);
    const n = i1 - i0;
    if (n < 1) return null;
    let mn = Infinity, mx = -Infinity, sum = 0, sumsq = 0, cross = 0, prev = null;
    for (let i = i0; i < i1; i++) {
      const v = data[i].v;
      if (v < mn) mn = v;
      if (v > mx) mx = v;
      sum += v; sumsq += v * v;
    }
    const mean = sum / n;
    for (let i = i0; i < i1; i++) {
      const v = data[i].v;
      if (prev !== null && prev < mean && v >= mean) cross++;
      prev = v;
    }
    const T = data[i1 - 1].t - data[i0].t;
    return { i0, i1, n, min: mn, max: mx, mean, rms: Math.sqrt(Math.max(0, sumsq / n)), pp: mx - mn, freq: cross >= 2 && T > 1e-6 ? cross / T : null, tFirst: data[i0].t, tLast: data[i1 - 1].t };
  }
  // 首次定标后固定增益与零点。用户可按当前数据重新适配，超量程仍保留原始值。
  const scales = new WeakMap();
  function rangeOf(ch, st) {
    let scale = scales.get(ch);
    if (st && !scale) {
      const baseline = ch.ac ? st.mean : 0;
      const middle = (st.min + st.max) / 2 - baseline;
      const half = Math.max((st.max - st.min) * 0.6, Math.abs(middle) * 0.02, 1);
      const div = VDIVS.find(v => v * 4 >= half) || half / 4;
      scale = { middle, half: div * 4, baseline };
      scales.set(ch, scale);
    }
    const center = ch.offset + (ch.vert === 'auto' ? scale?.middle || 0 : 0);
    const half = ch.vert === 'auto' ? scale?.half || 1 : 4 * ch.vert;
    return { lo: center - half, hi: center + half };
  }

  // ---------- 网格层（离屏缓存，几何不变不重绘） ----------
  function drawGrid(g, w, h, x0, y0, pw, ph, bands, pal) {
    const c = g.c;
    c.clearRect(0, 0, w, h);
    c.lineWidth = 1;
    const vLine = (x, y1, y2, strong) => {
      c.strokeStyle = strong ? pal.axis : pal.grid;
      c.beginPath(); c.moveTo(Math.round(x) + 0.5, y1); c.lineTo(Math.round(x) + 0.5, y2); c.stroke();
    };
    const hLine = (y, x1, x2, strong) => {
      c.strokeStyle = strong ? pal.axis : pal.grid;
      c.beginPath(); c.moveTo(x1, Math.round(y) + 0.5); c.lineTo(x2, Math.round(y) + 0.5); c.stroke();
    };
    if (bands.length <= 1) {
      // 叠加：整区 10×8 div，中心轴加亮
      for (let i = 0; i <= 10; i++) vLine(x0 + pw * i / 10, y0, y0 + ph, i === 5);
      for (let j = 0; j <= 8; j++) hLine(y0 + ph * j / 8, x0, x0 + pw, j === 4);
    } else {
      // 分轨：每带 10 水平 div × 2 垂直 div，带中心线加亮
      for (const b of bands) {
        for (let i = 0; i <= 10; i++) vLine(x0 + pw * i / 10, b.y, b.y + b.h, i === 5);
        for (let j = 0; j <= 2; j++) hLine(b.y + b.h * j / 2, x0, x0 + pw, j === 1);
      }
    }
    // 外框
    c.strokeStyle = pal.axis;
    c.strokeRect(Math.round(x0) + 0.5, Math.round(y0) + 0.5, Math.round(pw), Math.round(ph));
  }

  // ---------- 抽稀：每像素列最多 first/min/max/last 四点 ----------
  // 输出扁平数组 [x0,y0,x1,y1,...]，NaN 对表示断线（数据缺口）；
  // 复用 ptsBuf，桶内极值用标量维护，每帧不新建 Set / 子数组。
  let ptsBuf = new Float64Array(4096);
  function buildPts(data, i0, i1, tMin, span, x0, pw, yOf) {
    let n = 0;
    // 每个样本至多占一个点和一个断点，缺口较多时也不能越界写入。
    const need = (i1 - i0) * 4 + 2;
    if (ptsBuf.length < need) ptsBuf = new Float64Array(Math.max(need, ptsBuf.length * 2));
    const P = ptsBuf;
    const push = (i) => { P[n++] = x0 + (data[i].t - tMin) / span * pw; P[n++] = yOf(data[i].v); };
    const brk = () => { if (n && !Number.isNaN(P[n - 1])) { P[n++] = NaN; P[n++] = NaN; } };
    const gap = gapLimit(data, i0, i1);
    // 用固定时间原点划桶，保留极值的原始时刻和先后次序；窗口移动只影响投影。
    let bucket, first = -1, low = -1, high = -1, last = -1;
    const emit = () => {
      if (last - first < 4) { for (let i = first; i <= last; i++) push(i); return; }
      // first/low/high/last 按下标升序去重输出（最多 4 个，手写排序）
      let a = first, b = Math.min(low, high), c2 = Math.max(low, high), d = last;
      push(a);
      if (b !== a) push(b);
      if (c2 !== b && c2 !== a) push(c2);
      if (d !== c2 && d !== b && d !== a) push(d);
    };
    for (let i = i0; i < i1; i++) {
      if (i > i0 && data[i].t - data[i - 1].t > gap) {
        if (bucket !== undefined) emit();
        brk();
        bucket = undefined;
      }
      const id = Math.floor(data[i].t * (pw / span));
      if (id !== bucket) {
        if (bucket !== undefined) emit();
        first = low = high = i;
        bucket = id;
      }
      if (data[i].v < data[low].v) low = i;
      if (data[i].v > data[high].v) high = i;
      last = i;
    }
    if (bucket !== undefined) emit();
    return { P, n: n >> 1 };
  }
  /** 描点区间 [a,b)（点下标），NaN 处抬笔 */
  function strokePts(c, pts, a, b, color, alpha, width) {
    if (b <= a) return;
    const P = pts.P;
    c.globalAlpha = alpha;
    c.strokeStyle = color;
    c.lineWidth = width;
    c.lineJoin = 'round'; c.lineCap = 'round';
    c.beginPath();
    let pen = false;
    for (let i = a; i < b; i++) {
      const x = P[2 * i], y = P[2 * i + 1];
      if (Number.isNaN(x)) { pen = false; continue; }
      if (pen) c.lineTo(x, y); else {
        c.moveTo(x, y); pen = true;
        // 圆头极短线保留孤立采样，不跨缺口连线。
        if (i + 1 >= pts.n || Number.isNaN(P[2 * i + 2])) c.lineTo(x + 0.01, y);
      }
    }
    c.stroke();
    c.globalAlpha = 1;
  }

  // ---------- 主绘制 ----------
  const PAD_L = 8, PAD_R = 58, PAD_T = 12, PAD_B = 22;
  // 统计缓存：min/max/mean/RMS/频率属于重计算，250 ms 更新一次即可；
  // 折线绘制只需每帧二分查边界索引，避免高刷新率下对数万点做全量循环统计。
  const statCache = new Map();
  function statsCached(key, data, tMin, tMax, nowMs, force) {
    const hit = statCache.get(key);
    const win = S.span;
    if (!force && hit?.st && nowMs - hit.at < MEAS_MS && Math.abs(hit.tMin - tMin) < win * .08) {
      const st = hit.st;
      const left = lowerBound(data, tMin), right = rightBound(data, tMax);
      if (right > left) {
        st.i0 = left;
        st.i1 = right;
        st.tLast = data[right - 1].t;
        st.tFirst = data[left].t;
        return st;
      }
    }
    const st = statsOf(data, tMin, tMax);
    statCache.set(key, { st, at: nowMs, tMin });
    return st;
  }

  function draw() {
    const t0 = performance.now();
    const tMax = S.tEnd ?? nowSec();
    const tMin = tMax - S.span;
    const span = S.span;
    const vis = visChans();

    // 每通道数据 + 统计 + 量程
    const items = [];
    // 暂停或播完后不会再靠下一个实时帧追平统计。首轮数据、单步和迟到的历史回填应同帧更新。
    const finalStats = replayStopped && bufVersion !== drawnVersion;
    const nowNeedsStats = finalStats || t0 - lastMeas >= MEAS_MS;
    for (let i = 0; i < vis.length; i++) {
      const ch = vis[i];
      const data = chanData(ch, tMin, tMax);
      const needScale = ch.vert === 'auto' && !scales.has(ch);
      const st = statsCached(ch.key, data, tMin, tMax, t0, needScale || S.tEnd !== drawnEnd || S.span !== drawnSpan || nowNeedsStats);
      const r = rangeOf(ch, st);
      const m = chanMeta(ch);
      const mean = scales.get(ch)?.baseline || 0;
      const live = S.tEnd === null && replayId === null;
      const sources = ch.math ? [ch.math.a, ch.math.b].filter(Boolean) : [ch.key];
      const stale = live && sources.some(key => {
        const f = funcOf.get(key), last = buf.get(key)?.at(-1);
        const stamp = Math.max(last?.t ?? -Infinity, latest.get(key)?.t ?? -Infinity);
        return (f !== undefined && isStale(f)) || (Number.isFinite(stamp) && tMax - stamp > 2);
      });
      let current = st ? data[st.i1 - 1].v : null;
      const snap = live && !ch.math && latest.get(ch.key);
      const useSnap = snap && snap.t > (st?.tLast ?? -Infinity) && snap.t <= tMax && snap.t >= tMin;
      if (useSnap) {
        current = snap.v;
        if (ch.unwrap && st) current += 360 * Math.round((data[st.i1 - 1].v - current) / 360);
      }
      const clipped = !!st && (st.max - mean > r.hi || st.min - mean < r.lo);
      items.push({ ch, data, st, r, m, color: colorOf(S.chans.indexOf(ch)), mean, current, useSnap,
        stale: stale || (live && !useSnap && !!st && tMax - st.tLast > 2), clipped });
    }
    // 先稳定统计行数再量取画布（统计表行高固定，文本增量写不重排），避免首帧统计表撑高导致画布高度突变、曲线跳动。
    const now = performance.now();
    updateChips(items);
    if (items.some(it => it.st && !chips.get(it.ch)?.hasScale)) refreshBadges();
    if (dirty || nowNeedsStats || S.tEnd !== drawnEnd || S.span !== drawnSpan || (S.tEnd !== null && bufVersion !== drawnVersion)) {
      lastMeas = now; updateMeas(items);
    }
    const { c, w, h, k: pxScale } = fitCanvas(cv);
    if (!w || !h) return;
    const pal = palette();
    const x0 = PAD_L, y0 = PAD_T;
    const pw = Math.max(20, w - PAD_L - PAD_R), ph = Math.max(20, h - PAD_T - PAD_B);
    const xOf = (t) => x0 + (t - tMin) / span * pw;
    // 分轨带几何
    const bands = [];
    if (S.mode === 'split' && items.length) {
      const gap = Math.min(3, ph / (items.length * 5));
      const bh = (ph - gap * (items.length - 1)) / items.length;
      for (let i = 0; i < items.length; i++) bands.push({ y: y0 + i * (bh + gap), h: bh });
    }
    lastBandGeom = bands.length ? bands : [{ y: y0, h: ph }];
    // 网格缓存
    // 网格缓存键含像素比（设备像素比 × 界面缩放）：拖到另一块屏或调缩放后重建，不发虚
    const gk = `${w}x${h}|${pxScale}|${document.documentElement.dataset.theme}|${S.mode}|${bands.length}`;
    if (!gridCache || gridKey !== gk) {
      gridKey = gk;
      if (!gridCache) gridCache = document.createElement('canvas');
      gridCache.width = Math.round(w * pxScale); gridCache.height = Math.round(h * pxScale);
      const g = gridCache.getContext('2d');
      g.setTransform(pxScale, 0, 0, pxScale, 0, 0);
      drawGrid({ c: g }, w, h, x0, y0, pw, ph, bands, pal);
    }
    c.clearRect(0, 0, w, h);
    c.drawImage(gridCache, 0, 0, w, h);

    // 空数据提示
    if (!items.length || items.every((it) => !it.st)) {
      c.fillStyle = pal.dim;
      c.font = '13px "Segoe UI",sans-serif';
      c.fillText(lastErr || '等待数据…', x0 + 8, y0 + ph / 2);
    }

    // 逐通道曲线
    for (let i = 0; i < items.length; i++) {
      const it = items[i];
      if (!it.st) continue;
      const band = bands[i];
      const by0 = band ? band.y : y0, bh = band ? band.h : ph;
      const { lo, hi } = it.r;
      const yOf = (v) => by0 + bh - ((it.ch.ac ? v - it.mean : v) - lo) / Math.max(1e-9, hi - lo) * bh;
      const pts = buildPts(it.data, it.st.i0, it.st.i1, tMin, span, x0, pw, yOf);
      c.save();
      c.beginPath(); c.rect(x0, by0, pw, bh); c.clip();
      if (S.persist && pts.n > 12) {
        // 数字荧光：按年龄分 6 段，新亮旧暗（下标区间，不切子数组）
        const K = 6, per = Math.ceil(pts.n / K);
        for (let s = 0; s < K; s++) {
          const a = s * per, b = Math.min(pts.n, a + per + 1);
          if (b - a < 2) continue;
          strokePts(c, pts, a, b, it.color,
            pal.persistFloor + (1 - pal.persistFloor) * (s + 1) / K, 1.5);
        }
      } else {
        strokePts(c, pts, 0, pts.n, it.color, 1, 1.5);
      }
      // 实时端点标记
      if (!it.stale && S.tEnd === null && it.st.tLast >= tMin && it.st.tLast <= tMax) {
        const ex = xOf(it.st.tLast), ey = yOf(it.data[it.st.i1 - 1].v);
        c.fillStyle = it.color;
        c.beginPath(); c.arc(ex, ey, 2.2, 0, Math.PI * 2); c.fill();
      }
      c.restore();
    }

    // 触发点竖标记
    if (S.lastTrig !== null && S.lastTrig >= tMin && S.lastTrig <= tMax) {
      const tx = xOf(S.lastTrig);
      c.strokeStyle = pal.trig; c.lineWidth = 1.2;
      c.setLineDash([5, 4]);
      c.beginPath(); c.moveTo(tx, y0); c.lineTo(tx, y0 + ph); c.stroke();
      c.setLineDash([]);
      c.fillStyle = pal.trig;
      c.font = '600 10.5px "Cascadia Mono",Consolas,monospace';
      c.fillText('T', clamp(tx + 3, x0, x0 + pw - 10), y0 + 10);
    }

    // 自由滚动以右端为 0；触发捕获以触发时刻为 0。
    const ref = S.trig.mode !== 'auto' && S.lastTrig !== null ? S.lastTrig : tMax;
    c.font = '11px Consolas,monospace';
    c.fillStyle = pal.dim;
    const tickCount = pw >= 350 ? 5 : pw >= 130 ? 2 : 1;
    for (let i = 0; i <= tickCount; i++) {
      const delta = tMin - ref + span * i / tickCount;
      const label = Math.abs(delta) < 0.0005 ? '0 s' : fmtTime(delta);
      c.textAlign = i === 0 ? 'left' : i === tickCount ? 'right' : 'center';
      c.fillText(label, x0 + pw * i / tickCount, h - 6);
    }
    c.textAlign = 'left';
    // 叠加时右轴对应第一条可见通道；分轨时每条曲线有自己的刻度。
    c.font = '11px Consolas,monospace';
    for (let i = 0; i < (bands.length || Math.min(1, items.length)); i++) {
      const it = items[i];
      const top = bands[i]?.y ?? y0, height = bands[i]?.h ?? ph;
      if (height < 18) continue;
      c.fillStyle = it.color;
      const x = x0 + pw + 5;
      if (!bands.length) c.fillText(it.m.label + ' ' + it.m.unit, x, 10, PAD_R - 6);
      // 1-2-5 标准刻度：按满量程选出整倍数刻度，替代非整数等分小数，工程读数更直观。
      const rangeV = Math.max(1e-9, it.r.hi - it.r.lo);
      const rawStep = rangeV / (height >= 105 ? 4 : height >= 50 ? 2 : 1);
      const mag = Math.pow(10, Math.floor(Math.log10(rawStep)));
      const norm = rawStep / mag;
      const niceStep = (norm <= 1 ? 1 : norm <= 2 ? 2 : norm <= 5 ? 5 : 10) * mag;
      const firstTick = Math.ceil(it.r.lo / niceStep - 1e-9) * niceStep;
      c.font = '11px "Cascadia Mono",Consolas,monospace';
      for (let v = firstTick, guard = 0; v <= it.r.hi + niceStep * 1e-6 && guard < 12; v += niceStep, guard++) {
        const value = Math.abs(v) < niceStep * 1e-6 ? 0 : v;
        const y = top + height - (value - it.r.lo) / rangeV * height;
        if (y < top + 8 || y > top + height - 1) continue;
        c.strokeStyle = it.color;
        c.globalAlpha = 0.65;
        c.beginPath(); c.moveTo(x - 4, y); c.lineTo(x, y); c.stroke();
        c.globalAlpha = 1;
        c.fillStyle = it.color;
        c.fillText(fmtNum(value), x, y, PAD_R - 6);
      }
    }

    // 十字光标/选区覆盖层（复用 charts.js）：分轨用虚拟量程把 y 映射进各自带
    if (xh) {
      const ranges = new Map();
      for (let i = 0; i < items.length; i++) {
        const it = items[i], band = bands[i];
        if (band) {
          const { lo, hi } = it.r;
          const spanR = Math.max(1e-9, hi - lo);
          const vlo = lo - spanR * (y0 + ph - band.y - band.h) / band.h;
          ranges.set(it.ch.key, { lo: vlo + it.mean, hi: vlo + spanR * ph / band.h + it.mean });
        } else ranges.set(it.ch.key, { lo: it.r.lo + it.mean, hi: it.r.hi + it.mean });
      }
      xh.geom = {
        x0, y0, pw, ph, w, h, tMin, tMax, span,
        live: S.tEnd === null,
        // 空通道（尚无数据）不进十字光标：否则读数吸附时对空数组取 data[0] 抛异常
        series: items.filter((it) => it.data.length)
          .map((it) => ({ key: it.ch.key, label: it.m.label, unit: it.m.unit, color: it.color, data: it.data })),
        ranges,
      };
      xhOverlay(xh, c, pal);
    }

    // 状态旗标 + 视口外露（验收可读）
    const staleCount = items.filter(it => it.stale).length;
    const fresh = items.filter(it => it.current !== null && !it.stale).length;
    const clipped = items.filter(it => it.clipped).length;
    const source = replayId !== null ? '回放' : S.tEnd !== null ? '历史' : '实时';
    const label = S.run === 'hold' ? '冻结' : S.waitTrig ? '等待触发' : focus ? `${source}单路` : source;
    setText(sourceTag, `${label} · ${fresh}/${items.length}`);
    const status = staleCount || !fresh ? 'warn' : source === '实时' && label === source ? 'live' : 'past';
    if (sourceTag.dataset.state !== status) sourceTag.dataset.state = status;
    const tip = `${source} · 窗口内有效通道 / 可见通道 · ${fmtTime(span)}`;
    if (sourceTag.title !== tip) sourceTag.title = tip;
    root.classList.toggle('is-stale', staleCount > 0 && !fresh);
    const flagTxt = S.run === 'hold' ? '冻结 · ' + new Date(tMax * 1000).toLocaleTimeString()
      : S.waitTrig ? '等待触发'
      : staleCount ? `${staleCount} 路过期`
      : clipped ? `${clipped} 路超量程` : '';
    if (flag.hidden !== !flagTxt) flag.hidden = !flagTxt;
    setText(flag, flagTxt);
    flag.classList.toggle('hold', S.run === 'hold');
    if (S.span !== drawnSpan) cv.dataset.span = S.span.toFixed(2);
    if (S.tEnd !== drawnEnd) cv.dataset.live = S.tEnd === null ? '1' : '0';
    if (cv.dataset.mode !== S.mode) cv.dataset.mode = S.mode;
    if (cv.dataset.run !== S.run) cv.dataset.run = S.run;

    // 帧耗时自测
    const dt = performance.now() - t0;
    // 帧耗时环形记录 600 个，覆盖最旧，不 shift
    if (perf.samples.length < 600) perf.samples.push(dt); else perf.samples[perf.n % 600] = dt;
    perf.n++; perf.last = dt;
    drawnVersion = bufVersion; drawnEnd = S.tEnd; drawnSpan = S.span;
    dirty = false; lastDraw = performance.now();
    if (now - perf.lastReport > 5000 && perf.samples.length > 60) {
      perf.lastReport = now;
      const sorted = [...perf.samples].sort((a, b) => a - b);
      perf.p95 = sorted[Math.floor(sorted.length * 0.95)];
      perf.p50 = sorted[Math.floor(sorted.length * 0.5)];
      console.info(`[scope] 帧耗时 p95=${perf.p95.toFixed(2)}ms p50=${perf.p50.toFixed(2)}ms 样本=${sorted.length} 通道=${items.length}`);
    }
  }

  // ---------- 测量行 ----------
  let measSig = '';
  const measRows = new Map();
  function updateMeas(items) {
    const sig = (focus ? 'solo:' : '') + items.map(it => it.ch.key + ':' + it.color).join('|');
    if (sig !== measSig) {
      measSig = sig; measRows.clear();
      const fields = {min:'最小',max:'最大',mean:'均值',rms:'RMS',pp:'峰峰值',freq:'频率'};
      meas.innerHTML = items.length ? `<div class="sc-m sc-head" role="row"><span role="columnheader">通道</span>` +
        Object.values(fields).map(label => `<span role="columnheader">${label}</span>`).join('') + '</div>' : '';
      for (const it of items) {
        const d = document.createElement('div');
        d.className = 'sc-m'; d.setAttribute('role', 'row');
        d.style.setProperty('--sc', it.color);
        d.innerHTML = `<span role="rowheader" class="sc-mn"><button data-focus="${esc(it.ch.key)}" aria-pressed="${focus === it.ch}"
          title="${focus ? '恢复全部曲线' : '单独查看'} · ${esc(it.m.label)} ${esc(it.m.unit)}"><i class="sc-dot"></i>${esc(it.m.label)} ${esc(it.m.unit)}</button></span>` +
          Object.keys(fields).map(k => `<b role="cell" data-m="${k}">—</b>`).join('');
        meas.appendChild(d);
        const row = { el: d };
        for (const k of Object.keys(fields)) row[k] = d.querySelector(`[data-m=${k}]`);
        measRows.set(it.ch.key, row);
      }
    }
    for (const it of items) {
      const row = measRows.get(it.ch.key);
      if (!row) continue;
      const st = it.st;
      const ac = it.ch.ac, mean = it.mean;
      setText(row.min, st ? fmtNum(ac ? st.min - mean : st.min) : '—');
      setText(row.max, st ? fmtNum(ac ? st.max - mean : st.max) : '—');
      setText(row.mean, st ? fmtNum(st.mean - mean) : '—');
      const chip = chips.get(it.ch);
      if (chip) row.el.classList.toggle('sc-old', it.stale);
      setText(row.rms, st ? fmtNum(ac ? Math.sqrt(Math.max(0, st.rms * st.rms - 2 * mean * st.mean + mean * mean)) : st.rms) : '—');
      setText(row.pp, st ? fmtNum(st.pp) : '—');
      setText(row.freq, st && st.freq !== null ? st.freq.toFixed(2) + 'Hz' : '—');
    }
  }

  /** 每次绘制调用：只更新通道标签上的实时数值与状态徽标（O(通道数)，DOM 差异写） */
  function updateChips(items) {
    for (const it of items) {
      const chip = chips.get(it.ch);
      if (!chip) continue;
      const ac = it.ch.ac, mean = it.mean;
      const value = it.current === null ? null : it.current - (ac ? mean : 0);
      const state = it.stale ? 'stale' : value === null ? 'empty' : it.clipped ? 'clip' : 'ok';
      const text = it.stale ? '已过期' : value === null ? '暂无' : `${fmtNum(value)}${it.m.unit}`;
      if (chip.el.dataset.state !== state) chip.el.dataset.state = state;
      setText(chip.value, text);
      const tip = value === null ? '当前窗口没有样本'
        : `${it.stale ? '上次' : it.useSnap ? '最新' : '窗末'} ${value} ${it.m.unit} · 滚轮调整每格量程`;
      if (chip.value.title !== tip) chip.value.title = tip;
    }
  }

  // ---------- 通道 desk ----------
  function rebuildDesk() {
    focus = null;
    desk.innerHTML = '';
    chips.clear();
    S.chans.forEach((ch, i) => {
      const m = chanMeta(ch);
      const chip = document.createElement('div');
      chip.className = 'sc-chip' + (ch.on ? '' : ' off');
      chip.dataset.key = ch.key;
      chip.style.setProperty('--sc', colorOf(i));
      chip.title = `${m.label}（${ch.key}）· 点击开关 · 上下拖拽调垂直偏移 · 点徽章设量程`;
      const badgeTxt = ch.vert === 'auto' ? '定标' : fmtVdiv(ch.vert);
      chip.innerHTML = `<i class="sc-dot"></i><span class="sc-name">${esc(m.label)}</span>` +
        `<b class="sc-value">暂无</b>` +
        `<button class="sc-badge" data-k="badge">${esc(badgeTxt)}</button>` +
        (ch.ac ? '<span class="sc-ac">AC</span>' : '');
      desk.appendChild(chip);
      chips.set(ch, { el: chip, value: chip.querySelector('.sc-value') });
    });
    const add = document.createElement('button');
    add.className = 'sc-btn sc-add'; add.dataset.k = 'add'; add.textContent = '＋通道';
    desk.appendChild(add);
    const math = document.createElement('button');
    math.className = 'sc-btn sc-math'; math.dataset.k = 'math'; math.textContent = 'ƒ 数学';
    desk.appendChild(math);
    syncNeeded();
  }
  function refreshBadges() {
    for (const ch of S.chans) {
      const chip = desk.querySelector(`.sc-chip[data-key="${CSS.escape(ch.key)}"]`);
      if (!chip) continue;
      chip.classList.toggle('off', !ch.on);
      const b = chip.querySelector('[data-k=badge]');
      if (chips.has(ch)) chips.get(ch).hasScale = scales.has(ch) || ch.vert !== 'auto';
      if (ch.vert === 'auto') {
        const sc = scales.get(ch);
        setText(b, sc ? fmtVdiv(sc.half / 4) : '定标');
      } else setText(b, fmtVdiv(ch.vert));
      let ac = chip.querySelector('.sc-ac');
      if (ch.ac && !ac) { ac = document.createElement('span'); ac.className = 'sc-ac'; ac.textContent = 'AC'; chip.appendChild(ac); }
      if (!ch.ac && ac) ac.remove();
    }
  }

  // ---------- 弹出层（量程设置 / 触发 / 通道选择 / 数学） ----------
  let popAnchor = null;
  function openPop(anchor, html) {
    popAnchor = anchor;
    pop.innerHTML = html;
    pop.hidden = false;
    const z = getUiScale();
    const rr = root.getBoundingClientRect(), ar = anchor.getBoundingClientRect();
    let left = (ar.left - rr.left) / z, top = (ar.bottom - rr.top) / z + 4;
    pop.style.left = '0px'; pop.style.top = '0px';
    const pw2 = pop.offsetWidth, ph2 = pop.offsetHeight;
    left = clamp(left, 4, Math.max(4, rr.width / z - pw2 - 4));
    if (top + ph2 > rr.height / z - 4) top = Math.max(4, (ar.top - rr.top) / z - ph2 - 4);
    pop.style.left = left + 'px'; pop.style.top = top + 'px';
  }
  function closePop() { pop.hidden = true; pop.innerHTML = ''; popAnchor = null; }

  function openVertPop(ch, anchor) {
    const isAuto = ch.vert === 'auto';
    openPop(anchor, `
      <div class="sc-ph">垂直 · ${esc(chanMeta(ch).label)}</div>
      <div class="sc-row">
        <button class="sc-btn ${isAuto ? 'on' : ''}" data-a="auto">适配量程</button>
        <button class="sc-btn" data-a="vdn">−</button>
        <b class="sc-vd">${isAuto ? '固定量程' : fmtVdiv(ch.vert)}</b>
        <button class="sc-btn" data-a="vdp">＋</button>
      </div>
      <div class="sc-row">
        <button class="sc-btn ${ch.ac ? 'on' : ''}" data-a="ac">AC 耦合</button>
        <button class="sc-btn" data-a="off0">偏移归零</button>
      </div>
      ${!ch.math && meta(ch.key).unit === '°' ? `<div class="sc-row"><button class="sc-btn ${ch.unwrap ? 'on' : ''}" data-a="unwrap" title="相邻点跳变超过 180° 时累加 ±360°，消除 ±180° 处的跳变">角度解卷绕</button></div>` : ''}
      ${ch.math ? '<div class="sc-row"><button class="sc-btn sc-del" data-a="del">删除数学通道</button></div>' : ''}`);
    pop.onclick = (ev) => {
      const b = ev.target.closest('[data-a]');
      if (!b) return;
      const a = b.dataset.a;
      if (a === 'auto') { ch.vert = 'auto'; ch.offset = 0; scales.delete(ch); }
      else if (a === 'vdp' || a === 'vdn') {
        stepVdiv(ch, a === 'vdp' ? 1 : -1);
      } else if (a === 'ac') { ch.ac = !ch.ac; scales.delete(ch); }
      else if (a === 'unwrap') { ch.unwrap = !ch.unwrap; scales.delete(ch); unwrapCache.delete(ch.key); }
      else if (a === 'off0') ch.offset = 0;
      else if (a === 'del') { S.chans = S.chans.filter((c) => c !== ch); rebuildDesk(); closePop(); save(); backfill(); dirty = true; return; }
      refreshBadges(); save(); dirty = true;
      openVertPop(ch, anchor);   // 重建以反映新状态
    };
  }
  function openTrigPop(anchor) {
    const srcs = [...needed].filter((k) => known.has(k) || buf.has(k));
    const allKeys = [...new Set([...known.keys(), ...buf.keys()])];
    openPop(anchor, `
      <div class="sc-ph">触发</div>
      <div class="sc-row"><span>源</span>
        <select data-a="src">${allKeys.map((k) => `<option value="${esc(k)}" ${k === S.trig.src ? 'selected' : ''}>${esc(meta(k).label)}</option>`).join('')}</select>
      </div>
      <div class="sc-row"><span>电平</span><input type="number" step="any" data-a="level" value="${S.trig.level}"></div>
      <div class="sc-row"><span>沿</span>
        <div class="seg sc-seg">
          <button data-a="rise" class="${S.trig.edge === 'rise' ? 'on' : ''}">上升</button>
          <button data-a="fall" class="${S.trig.edge === 'fall' ? 'on' : ''}">下降</button>
        </div>
      </div>
      <div class="sc-row"><span>模式</span>
        <div class="seg sc-seg">
          ${['auto', 'normal', 'single'].map((m) => `<button data-a="m_${m}" class="${S.trig.mode === m ? 'on' : ''}">${m === 'auto' ? 'Auto' : m === 'normal' ? 'Normal' : 'Single'}</button>`).join('')}
        </div>
      </div>
      <div class="sc-hint">Auto 自由运行；Normal 触发才刷新；Single 触发一次即 HOLD。</div>`);
    pop.onchange = (ev) => {
      const t = ev.target;
      if (t.dataset.a === 'src') { S.trig.src = t.value; syncNeeded(); save(); }
      if (t.dataset.a === 'level') { S.trig.level = Number(t.value) || 0; save(); }
    };
    pop.onclick = (ev) => {
      const b = ev.target.closest('[data-a]');
      if (!b || b.tagName === 'SELECT' || b.tagName === 'INPUT') return;
      const a = b.dataset.a;
      if (a === 'rise' || a === 'fall') S.trig.edge = a;
      else if (a.startsWith('m_')) {
        S.trig.mode = a.slice(2);
        if (S.trig.mode === 'single') { S.armed = true; S.waitTrig = true; if (S.tEnd === null) S.tEnd = nowSec(); }
        if (S.trig.mode === 'normal') { S.waitTrig = true; if (S.tEnd === null) S.tEnd = nowSec(); }
        if (S.trig.mode === 'auto') { S.waitTrig = false; S.armed = false; if (S.run === 'run') S.tEnd = null; }
      }
      save(); syncRunBtns(); openTrigPop(anchor);
    };
  }
  function openPicker(anchor) {
    const scroll = pop.querySelector('.sc-pick')?.scrollTop || 0;
    const groups = {};
    for (const m of known.values()) (groups[m.group] = groups[m.group] || []).push(m);
    const picked = new Set(S.chans.filter((c) => !c.math && c.on).map((c) => c.key));
    openPop(anchor, `
      <div class="sc-ph">添加通道</div>
      <div class="sc-pick">${Object.entries(groups).map(([g, list]) =>
        `<div class="sc-pg">${esc(g)}</div>` + list.map((m) =>
          `<button class="sc-pi ${picked.has(m.key) ? 'on' : ''}" data-k="${esc(m.key)}">${esc(m.label)}</button>`).join('')).join('')}
      </div>`);
    pop.querySelector('.sc-pick').scrollTop = scroll;
    pop.onclick = (ev) => {
      const b = ev.target.closest('[data-k]');
      if (!b) return;
      const k = b.dataset.k;
      const exist = S.chans.find((c) => c.key === k && !c.math);
      if (exist) { exist.on = !exist.on; }
      else S.chans.push({ key: k, on: true, vert: 'auto', offset: 0, ac: false, unwrap: isHeading(k), math: null });
      rebuildDesk(); save(); backfill(); openPicker(desk.querySelector('.sc-add'));
    };
  }
  function openMathPop(anchor) {
    const keys = [...known.keys()].filter((k) => buf.has(k) || needed.has(k));
    const opts = keys.map((k) => `<option value="${esc(k)}">${esc(meta(k).label)}</option>`).join('');
    openPop(anchor, `
      <div class="sc-ph">数学通道</div>
      <div class="sc-row"><span>类型</span>
        <div class="seg sc-seg">
          <button data-a="t_sub" class="on">A−B</button>
          <button data-a="t_diff">d/dt</button>
        </div>
      </div>
      <div class="sc-row"><span>A</span><select data-a="ma">${opts}</select></div>
      <div class="sc-row" data-r="b"><span>B</span><select data-a="mb">${opts}</select></div>
      <div class="sc-row"><button class="sc-btn on" data-a="add">添加</button></div>`);
    let type = 'sub';
    const bRow = pop.querySelector('[data-r=b]');
    pop.onclick = (ev) => {
      const b = ev.target.closest('[data-a]');
      if (!b) return;
      const a = b.dataset.a;
      if (a === 't_sub' || a === 't_diff') {
        type = a.slice(2);
        pop.querySelector('[data-a=t_sub]').classList.toggle('on', type === 'sub');
        pop.querySelector('[data-a=t_diff]').classList.toggle('on', type === 'diff');
        bRow.style.display = type === 'sub' ? '' : 'none';
      } else if (a === 'add') {
        const ma = pop.querySelector('[data-a=ma]').value;
        const mb = pop.querySelector('[data-a=mb]').value;
        if (type === 'sub' && ma === mb) { ctx.toast('A−B 需要两个不同通道'); return; }
        const key = type === 'sub' ? `M:sub:${ma}:${mb}` : `M:diff:${ma}`;
        if (S.chans.some((c) => c.key === key)) { ctx.toast('该数学通道已存在'); return; }
        S.chans.push({ key, on: true, vert: 'auto', offset: 0, ac: false, unwrap: false, math: { type, a: ma, b: type === 'sub' ? mb : null } });
        rebuildDesk(); save(); closePop();
      }
    };
  }

  // ---------- 工具条事件 ----------
  const spanSelect = top.querySelector('[data-k=span]');
  spanSelect.addEventListener('change', () => {
    const preset = top.querySelector(`[data-s="${spanSelect.value}"]`);
    if (preset) preset.click();
  });
  function syncTb() {
    const value = TIMEBASES.includes(S.span) ? String(S.span) : '';
    if (spanSelect.value !== value) spanSelect.value = value;
    if (!value) setText(spanSelect.options[0], fmtTime(S.span));
    for (const b of top.querySelectorAll('[data-k=tb] button')) {
      b.classList.toggle('on', Number(b.dataset.s) === S.span);
    }
  }
  function syncMode() {
    top.querySelectorAll('[data-k=mode] button').forEach((b) =>
      b.classList.toggle('on', b.dataset.m === S.mode));
  }
  function syncRunBtns() {
    top.querySelector('[data-k=run]').classList.toggle('on', S.run === 'run');
    top.querySelector('[data-k=hold]').classList.toggle('on', S.run === 'hold');
    top.querySelector('[data-k=single]').classList.toggle('on', S.trig.mode === 'single' && S.armed);
    top.querySelector('[data-k=persist]').classList.toggle('on', S.persist);
  }
  function setRun(run) {
    S.run = run;
    if (run === 'hold') {
      if (S.tEnd === null) S.tEnd = nowSec();
      if (!frozen) frozen = new Map([...buf].map(([k, points]) => [k, points.slice()]));
    } else {
      frozen = null;
      if (S.trig.mode === 'auto') { S.tEnd = null; S.waitTrig = false; }
      else if (S.trig.mode === 'single') { S.armed = true; S.waitTrig = true; if (S.tEnd === null) S.tEnd = nowSec(); }
      else { S.waitTrig = true; if (S.tEnd === null) S.tEnd = nowSec(); }
    }
    syncRunBtns(); save();
  }
  top.addEventListener('click', (ev) => {
    const b = ev.target.closest('button');
    if (!b) return;
    const k = b.dataset.k, m = b.dataset.m, s = b.dataset.s;
    if (m) { S.mode = m; syncMode(); save(); return; }
    if (s !== undefined && b.closest('[data-k=tb]')) {
      S.span = Number(s);
      if (S.run === 'run' && S.trig.mode === 'auto') S.tEnd = null;
      syncTb(); save(); backfill(); return;
    }
    if (k === 'fit') {
      for (const ch of visChans()) { ch.vert = 'auto'; ch.offset = 0; scales.delete(ch); }
      refreshBadges(); save(); dirty = true;
    } else if (k === 'run') setRun('run');
    else if (k === 'hold') setRun('hold');
    else if (k === 'single') {
      frozen = null;
      S.trig.mode = 'single'; S.armed = true; S.waitTrig = true; S.run = 'run';
      if (S.tEnd === null) S.tEnd = nowSec();
      syncRunBtns(); save();
    } else if (k === 'trig') openTrigPop(b);
    else if (k === 'persist') { S.persist = !S.persist; syncRunBtns(); save(); }
    else if (k === 'export') {
      openPop(b, `<div class="sc-row"><button class="sc-btn" data-k="png">PNG 快照</button>
        <button class="sc-btn" data-k="csv">CSV 数据</button></div>`);
      pop.onclick = event => {
        const type = event.target.closest('button')?.dataset.k;
        if (!type) return;
        closePop();
        if (type === 'png') exportPng();
        if (type === 'csv') exportCsv();
      };
    }
  });

  // ---------- desk 事件：点击开关 / 徽章设置 / 拖拽偏移 ----------
  let chipDrag = null;
  desk.addEventListener('pointerdown', (ev) => {
    const chip = ev.target.closest('.sc-chip');
    if (!chip || ev.target.closest('[data-k=badge]')) return;
    const ch = S.chans.find((c) => c.key === chip.dataset.key);
    if (!ch) return;
    chip.setPointerCapture(ev.pointerId);
    chipDrag = { ch, id: ev.pointerId, y0: ev.clientY, off0: ch.offset, moved: false };
  });
  desk.addEventListener('pointermove', (ev) => {
    if (!chipDrag || ev.pointerId !== chipDrag.id) return;
    const z = getUiScale();
    const dy = (ev.clientY - chipDrag.y0) / z;
    if (Math.abs(dy) > 4) chipDrag.moved = true;
    if (chipDrag.moved) {
      // 拖拽向下 = 曲线向下 = 偏移减小；按当前量程换算
      const data = chanData(chipDrag.ch, (S.tEnd ?? nowSec()) - S.span, S.tEnd ?? nowSec());
      const st = statsOf(data, (S.tEnd ?? nowSec()) - S.span, S.tEnd ?? nowSec());
      const r = rangeOf(chipDrag.ch, st);
      const hpx = Math.max(40, cv.clientHeight - PAD_T - PAD_B);
      chipDrag.ch.offset = chipDrag.off0 - dy / hpx * (r.hi - r.lo);
      refreshBadges();
    }
  });
  const chipUp = (ev) => {
    if (!chipDrag || ev.pointerId !== chipDrag.id) return;
    const d = chipDrag; chipDrag = null;
    if (!d.moved && ev.type === 'pointerup') {
      focus = null; d.ch.on = !d.ch.on;
      for (const chip of chips.values()) chip.el.classList.remove('sc-muted');
      refreshBadges(); syncNeeded(); save();
      if (d.ch.on) backfill();
    } else if (d.moved) save();
  };
  desk.addEventListener('pointerup', chipUp);
  desk.addEventListener('pointercancel', chipUp);
  desk.addEventListener('click', (ev) => {
    const badge = ev.target.closest('[data-k=badge]');
    if (badge) {
      const chip = badge.closest('.sc-chip');
      const ch = S.chans.find((c) => c.key === chip.dataset.key);
      if (ch) openVertPop(ch, badge);
      return;
    }
    const add = ev.target.closest('[data-k=add]');
    if (add) { openPicker(add); return; }
    const math = ev.target.closest('[data-k=math]');
    if (math) openMathPop(math);
  });

  // ---------- 画布交互：平移 / 捏合 / 滚轮 / 双击 / Alt 偏移 ----------
  const plotW = () => Math.max(20, cv.clientWidth - PAD_L - PAD_R);
  function requestHistory(span) {
    if (span <= S.span) return;
    clearTimeout(backfillTimer);
    backfillTimer = setTimeout(() => { if (alive && !document.hidden && onScreen) backfill(); }, 160);
  }
  function zoomAt(frac, factor) {
    const tMax = S.tEnd ?? nowSec();
    const anchor = tMax - S.span + frac * S.span;
    const span = clamp(S.span * factor, SPAN_MIN, SPAN_MAX);
    requestHistory(span);
    S.span = span;
    const end = anchor + (1 - frac) * span;
    if (S.run === 'run' && S.trig.mode === 'auto') S.tEnd = end > nowSec() - 0.15 ? null : end;
    else S.tEnd = end;
    syncTb(); save();
  }
  /** 依据鼠标在画布中的位置区分：底部横轴 / 右侧纵轴 / 绘图区内部 */
  function zoneOf(clientX, clientY) {
    const r = cv.getBoundingClientRect();
    const px = (clientX - r.left) * cv.clientWidth / r.width;
    const py = (clientY - r.top) * cv.clientHeight / r.height;
    const x0 = PAD_L, y0 = PAD_T;
    const pw = plotW();
    const ph = Math.max(20, cv.clientHeight - PAD_T - PAD_B);
    if (py >= y0 + ph) return { zone: 'x', px, py, x0, y0, pw, ph };
    if (px >= x0 + pw) return { zone: 'y', px, py, x0, y0, pw, ph };
    return { zone: 'plot', px, py, x0, y0, pw, ph };
  }

  /** 分轨模式按鼠标纵坐标找所在轨道通道；叠加模式优先用聚焦通道，否则返回全部可见通道 */
  function verticalTargets(py, bandGeom) {
    const vis = visChans();
    if (S.mode === 'split') {
      for (let i = 0; i < bandGeom.length; i++) {
        const b = bandGeom[i];
        if (py >= b.y - 2 && py <= b.y + b.h + 2 && vis[i]) return [vis[i]];
      }
      return vis.length ? [vis[vis.length - 1]] : [];
    }
    if (focus && focus.on) return [focus];
    return vis;
  }

  /** 把某通道的 V/div 沿 1-2-5 档位步进 direction（-1 放大波形/减小V/div，+1 缩小波形/增大V/div） */
  function stepVdiv(ch, direction, steps = 1, fraction = .5) {
    const range = rangeOf(ch, null);
    let cur = ch.vert;
    if (cur === 'auto') {
      const tMax = S.tEnd ?? nowSec(), tMin = tMax - S.span;
      const st = statsOf(chanData(ch, tMin, tMax), tMin, tMax);
      const r = rangeOf(ch, st);
      cur = Math.max(1e-4, (r.hi - r.lo) / 8);
    }
    let best = 0, bestRel = Infinity;
    for (let i = 0; i < VDIVS.length; i++) {
      const rel = Math.abs(Math.log(VDIVS[i] / cur));
      if (rel < bestRel) { bestRel = rel; best = i; }
    }
    const idx = clamp(best + direction * Math.max(1, Math.min(4, steps)), 0, VDIVS.length - 1);
    ch.vert = VDIVS[idx];
    // @formula 锚点值 = lo + 比例 × 量程。换档后反算中心，保持指针下的值不动。
    // @ref rangeOf 纵轴从下到上取 0..1。
    const anchor = range.lo + fraction * (range.hi - range.lo);
    ch.offset = anchor + (.5 - fraction) * ch.vert * 8;
  }

  let wheelYAcc = 0, lastWheel = 0, lastTrack = null;
  cv.addEventListener('wheel', (ev) => {
    const delta = wheelPixels(ev);
    if (!delta) return;
    ev.preventDefault();
    const { zone, px, py, pw } = zoneOf(ev.clientX, ev.clientY);
    if (zone === 'y' || (zone === 'plot' && ev.ctrlKey)) {
      const targets = verticalTargets(py, lastBandGeom);
      if (!targets.length) return;
      const now = performance.now();
      if (now - lastWheel > 180 || lastTrack !== targets[0] || delta * wheelYAcc < 0) wheelYAcc = 0;
      lastTrack = targets[0];
      lastWheel = now;
      wheelYAcc += delta;
      if (Math.abs(wheelYAcc) < 16) return;
      const band = lastBandGeom[S.mode === 'split' ? visChans().indexOf(targets[0]) : 0];
      const fraction = band ? clamp(1 - (py - band.y) / band.h, 0, 1) : .5;
      for (const ch of targets) stepVdiv(ch, Math.sign(wheelYAcc), 1, fraction);
      wheelYAcc = 0;
      refreshBadges(); save(); dirty = true;
      return;
    }
    zoomAt(clamp((px - PAD_L) / pw, 0, 1), Math.exp(delta * .0015));
  }, { passive: false });

  let lastBandGeom = [];

  const pts = new Map();
  let panBase = null, pinchBase = null, altDrag = null, axisYDrag = null;
  cv.addEventListener('pointerdown', (ev) => {
    const zZone = zoneOf(ev.clientX, ev.clientY);
    // 右侧纵轴按住拖拽：直接平移目标通道的垂直偏移（与滚轮缩放配套）
    if (zZone.zone === 'y' && ev.button === 0 && !ev.shiftKey && !ev.altKey) {
      const targets = verticalTargets(zZone.py, lastBandGeom);
      if (!targets.length) return;
      cv.setPointerCapture(ev.pointerId);
      axisYDrag = {
        id: ev.pointerId, y0: ev.clientY, x0: ev.clientX,
        items: targets.map(ch => ({ ch, off0: ch.offset, fullSpan: currentRangeSpan(ch) })),
      };
      cv.style.cursor = 'ns-resize';
      return;
    }
    if (ev.altKey) {
      // Alt+拖拽：调指针下最近曲线的垂直偏移
      const z = getUiScale();
      const r = cv.getBoundingClientRect();
      const px = (ev.clientX - r.left) / z, py = (ev.clientY - r.top) / z;
      const tMax = S.tEnd ?? nowSec(), tMin = tMax - S.span;
      const vis = visChans();
      let best = null, bestDy = Infinity;
      const ph = Math.max(20, cv.clientHeight - PAD_T - PAD_B);
      vis.forEach((ch, i) => {
        const data = chanData(ch, tMin, tMax);
        const st = statsOf(data, tMin, tMax);
        if (!st) return;
        const rr = rangeOf(ch, st);
        const j = lowerBound(data, tMin + (px - PAD_L) / plotW() * S.span);
        const p = data[clamp(j, st.i0, st.i1 - 1)];
        if (!p) return;
        const bandH = S.mode === 'split' ? ph / vis.length : ph;
        const by0 = S.mode === 'split' ? PAD_T + i * bandH : PAD_T;
        const y = by0 + bandH - ((ch.ac ? p.v - (scales.get(ch)?.baseline || 0) : p.v) - rr.lo) / Math.max(1e-9, rr.hi - rr.lo) * bandH;
        const dy = Math.abs(y - py);
        if (dy < bestDy) { bestDy = dy; best = { ch, r: rr, bandH }; }
      });
      if (best) {
        cv.setPointerCapture(ev.pointerId);
        altDrag = { id: ev.pointerId, y0: ev.clientY, off0: best.ch.offset, ch: best.ch, r: best.r, bandH: best.bandH };
      }
      return;
    }
    cv.setPointerCapture(ev.pointerId);
    pts.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
    if (pts.size === 1) {
      panBase = { x: ev.clientX, end: S.tEnd ?? nowSec(), span: S.span };
      cv.classList.add('panning');
    } else if (pts.size === 2) {
      const [a, b] = [...pts.values()];
      const z = getUiScale();
      const r = cv.getBoundingClientRect();
      pinchBase = {
        dist: Math.max(8, Math.hypot(a.x - b.x, a.y - b.y)),
        span: S.span,
        frac: clamp(((a.x + b.x) / 2 - r.left) / z - PAD_L, 0, plotW()) / plotW(),
        end: S.tEnd ?? nowSec(),
      };
      panBase = null;
    }
  });
  function currentRangeSpan(ch) {
    const tMax = S.tEnd ?? nowSec(), tMin = tMax - S.span;
    const st = statsOf(chanData(ch, tMin, tMax), tMin, tMax);
    const r = rangeOf(ch, st);
    return Math.max(1e-6, r.hi - r.lo);
  }

  cv.addEventListener('pointermove', (ev) => {
    const z = getUiScale();
    if (axisYDrag && ev.pointerId === axisYDrag.id) {
      const dy = (ev.clientY - axisYDrag.y0) / z;
      const bh = Math.max(20, (cv.clientHeight - PAD_T - PAD_B) / Math.max(1, S.mode === 'split' ? visChans().length : 1));
      for (const it of axisYDrag.items) {
        // 拖动方向与曲线一致：鼠标往下，曲线下移（量程中心增大）
        it.ch.offset = it.off0 + dy / bh * it.fullSpan;
      }
      refreshBadges(); dirty = true;
      return;
    }
    if (!pts.size && !altDrag && !axisYDrag) {
      const zz = zoneOf(ev.clientX, ev.clientY);
      cv.style.cursor = zz.zone === 'x' ? 'ew-resize' : zz.zone === 'y' ? 'ns-resize' : 'grab';
    }
    if (altDrag && ev.pointerId === altDrag.id) {
      const dy = (ev.clientY - altDrag.y0) / z;
      altDrag.ch.offset = altDrag.off0 - dy / altDrag.bandH * (altDrag.r.hi - altDrag.r.lo);
      return;
    }
    if (!pts.has(ev.pointerId)) return;
    pts.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
    if (pts.size === 2 && pinchBase) {
      const [a, b] = [...pts.values()];
      const dist = Math.max(8, Math.hypot(a.x - b.x, a.y - b.y));
      const anchor = pinchBase.end - pinchBase.span + pinchBase.frac * pinchBase.span;
      const span = clamp(pinchBase.span * pinchBase.dist / dist, SPAN_MIN, SPAN_MAX);
      requestHistory(span);
      S.span = span;
      const end = anchor + (1 - pinchBase.frac) * span;
      if (S.run === 'run' && S.trig.mode === 'auto') S.tEnd = end > nowSec() - 0.15 ? null : end;
      else S.tEnd = end;
      syncTb();
    } else if (pts.size === 1 && panBase) {
      const dt = (ev.clientX - panBase.x) / z / plotW() * panBase.span;
      const end = panBase.end - dt;
      if (S.run === 'run' && S.trig.mode === 'auto') S.tEnd = end > nowSec() - 0.15 ? null : end;
      else S.tEnd = end;
    }
  });
  const dropPoint = (ev) => {
    if (axisYDrag && ev.pointerId === axisYDrag.id) {
      axisYDrag = null; save(); dirty = true;
      cv.style.cursor = 'ns-resize';
      return;
    }
    if (altDrag && ev.pointerId === altDrag.id) { altDrag = null; save(); return; }
    pts.delete(ev.pointerId);
    if (pts.size < 2) pinchBase = null;
    if (pts.size === 1) { const [p] = [...pts.values()]; panBase = { x: p.x, end: S.tEnd ?? nowSec(), span: S.span }; }
    if (!pts.size) { panBase = null; cv.classList.remove('panning'); save(); }
  };
  cv.addEventListener('pointerup', dropPoint);
  cv.addEventListener('pointercancel', dropPoint);
  cv.addEventListener('dblclick', (ev) => {
    const zz = zoneOf(ev.clientX, ev.clientY);
    if (zz.zone === 'x') {
      // 双击横轴：回到实时跟随（保留当前时基）
      frozen = null;
      S.tEnd = null;
      if (S.run === 'hold') S.run = 'run';
      S.waitTrig = false;
      dirty = true; syncRunBtns(); save(); backfill();
      return;
    }
    if (zz.zone === 'y') {
      // 双击纵轴：目标通道恢复自动定标与零偏移
      const targets = verticalTargets(zz.py, lastBandGeom);
      for (const ch of targets) { ch.vert = 'auto'; ch.offset = 0; scales.delete(ch); statCache.clear(); }
      refreshBadges(); save(); dirty = true;
      return;
    }
    frozen = null;
    S.span = 10; S.tEnd = null;
    if (S.run === 'hold') S.run = 'run';
    S.waitTrig = false;
    statCache.clear();
    syncTb(); syncRunBtns(); save(); backfill();
  });

  // 在通道标签上直接滚轮也能调整该通道 V/div
  desk.addEventListener('wheel', (ev) => {
    const chip = ev.target.closest('.sc-chip');
    if (!chip) return;
    const ch = S.chans.find(c => c.key === chip.dataset.key);
    if (!ch) return;
    ev.preventDefault();
    const delta = wheelPixels(ev);
    if (delta) stepVdiv(ch, Math.sign(delta));
    refreshBadges(); save(); dirty = true;
  }, { passive: false });

  // ---------- 导出 ----------
  function exportPng() {
    cv.toBlob((blob) => { if (blob) download(blob, `scope-${stamp()}.png`); }, 'image/png');
  }
  function exportCsv() {
    const tMax = S.tEnd ?? nowSec(), tMin = tMax - S.span;
    const vis = visChans();
    if (!vis.length) { ctx.toast('没有可见通道'); return; }
    const datas = vis.map((ch) => ({ ch, m: chanMeta(ch), data: chanData(ch, tMin, tMax) }));
    const base = datas[0].data;
    const i0 = lowerBound(base, tMin), i1 = rightBound(base, tMax);
    const tol = Math.max(0.05, S.span / 500);
    const lines = ['time_s,' + datas.map((d) => d.ch.key).join(',')];
    for (let i = i0; i < i1; i++) {
      const t = base[i].t;
      const row = [t.toFixed(3)];
      for (let d = 0; d < datas.length; d++) {
        if (d === 0) { row.push(base[i].v); continue; }
        const arr = datas[d].data;
        const j = lowerBound(arr, t);
        let v = null;
        if (j < arr.length && Math.abs(arr[j].t - t) <= tol) v = arr[j].v;
        else if (j > 0 && Math.abs(arr[j - 1].t - t) <= tol) v = arr[j - 1].v;
        row.push(v === null ? '' : v);
      }
      lines.push(row.join(','));
    }
    download(new Blob([lines.join('\n')], { type: 'text/csv' }), `scope-${stamp()}.csv`);
  }

  // ---------- 弹出层关闭（document 监听具名，卸载时移除，避免闭包持有缓冲泄漏） ----------
  const onDocDown = (ev) => {
    if (pop.hidden) return;
    if (pop.contains(ev.target) || (popAnchor && popAnchor.contains(ev.target))) return;
    closePop();
  };
  const onDocKey = (ev) => { if (ev.key === 'Escape' && !pop.hidden) closePop(); };
  document.addEventListener('pointerdown', onDocDown, true);
  document.addEventListener('keydown', onDocKey);

  // ---------- 重绘触发：面板内任何交互都置脏（十字光标悬停、拖拽、滚轮、按钮） ----------
  const markDirty = () => { dirty = true; };
  for (const type of ['pointerdown', 'pointermove', 'pointerup', 'pointercancel', 'pointerleave', 'wheel', 'click', 'change'])
    root.addEventListener(type, markDirty, { capture: true, passive: true });
  const onKeyDirty = () => { dirty = true; };   // Esc 清除十字光标/选区
  document.addEventListener('keydown', onKeyDirty);

  // ---------- 后台/前台：后台期间 tick 被丢弃，回来时按缺口时长补拉 ----------
  const onVis = () => {
    if (document.hidden) { hiddenAt = nowSec(); return; }
    dirty = true;
    hiddenAt = 0;
  };
  document.addEventListener('visibilitychange', onVis);

  // ---------- 画布滚出视口时暂停绘制与高密度拉取 ----------
  let io = null;
  if (typeof IntersectionObserver === 'function') {
    io = new IntersectionObserver((entries) => {
      const vis = entries.some((e) => e.isIntersecting);
      if (vis && !onScreen) { dirty = true; }
      onScreen = vis;
      stream.visible(vis);
    });
    io.observe(cv);
  }
  const ro = new ResizeObserver(() => { dirty = true; });
  ro.observe(stage);

  // ---------- tick 订阅 ----------
  const offTick = ctx.onTick((msg) => {
    if (!alive) return;
    const replay = msg.status?.replay;
    const source = replay?.on ? replay.id ?? 'replay' : null;
    const stopped = !!(replay?.on && (replay.paused || replay.finished));
    if (stopped !== replayStopped) {
      replayStopped = stopped;
      if (stopped) lastMeas = -Infinity;
      dirty = true;
    }
    const row = msg.telemetry?.replay || {};
    const isTask = !!replay?.on && ('phase' in row && 'target_n_m' in row && 'target_e_m' in row && 'n_m' in row ||
      source === replayId && taskCsv); // 同一轨迹的空白行不撤掉标签
    if (isTask !== taskCsv) {
      taskCsv = isTask;
      for (const k of known.keys()) {
        if (TASK_CHANNELS.has(k) && !k.startsWith('mission_')) known.set(k, channel(k, '回放'));
      }
      if (S.chans.some(ch => TASK_CHANNELS.has(ch.key) && !ch.key.startsWith('mission_'))) {
        measSig = ''; rebuildDesk(); dirty = true;
      }
      if (!pop.hidden && popAnchor?.dataset.k === 'add') openPicker(desk.querySelector('.sc-add'));
    }
    if (source !== replayId || generation !== msg.status?.wave_gen) {
      replayId = source;
      generation = msg.status?.wave_gen;
      epoch++;
      stream.clear();
      statCache.clear();
      frozen = null;
      buf.clear();
      lastHd.clear();
      unwrapCache.clear();
      funcOf.clear(); latest.clear(); mathCache.clear();
      for (const ch of S.chans) scales.delete(ch);
      S.lastTrig = null;
      lastMeas = -Infinity;
      S.tEnd = S.run === 'hold' ? nowSec() : null;
      bufVersion += 1;
      dirty = true;
      backfill();
    }
    if (replay?.on) {
      let changed = false;
      for (const k of Object.keys(row)) {
        if (discover(k, '回放')) changed = true;
      }
      if (changed && !pop.hidden && popAnchor?.dataset.k === 'add') openPicker(desk.querySelector('.sc-add'));
      return;
    }
    const flat = flattenTele(msg.telemetry);
    // 动态发现新通道：desk 候选与订阅同步扩展
    let discovered = false;
    for (const k of Object.keys(flat)) {
      if (discover(k, '其他')) discovered = true;
      funcOf.set(k, flat[k].func);
    }
    // 实时兜底点：时间戳 = 该帧的服务端时刻（本拍 ts − 帧龄），同一帧重复出现时被「时间必须前进」丢弃。
    // 高密度序列 1.2 s 内有更新时不写，避免两路时间戳交错。
    const ts = ctx.state.tickTs ?? nowSec();
    for (const k of needed) {
      if (!(k in flat)) continue;
      const f = flat[k].func;
      if (isStale(f)) continue;   // 过期帧不再当新样本写入
      const t = frameTime(ctx.state, f);
      if (t > (latest.get(k)?.t ?? -Infinity)) latest.set(k, { t, v: flat[k].v });
      if (generation != null || ts - (lastHd.get(k) ?? -Infinity) <= 1.2) continue;
      pushPoint(k, t, flat[k].v);
    }
    if (discovered && !pop.hidden && popAnchor && popAnchor.dataset.k === 'add') openPicker(popAnchor);
    // 缓冲跨度不足时补回填（节流）
    if (nowSec() - lastPull > 3) {
      let bufSpan = 0;
      for (const k of needed) {
        const arr = buf.get(k);
        if (arr && arr.length > 1) bufSpan = Math.max(bufSpan, arr[arr.length - 1].t - arr[0].t);
      }
      if (bufSpan < S.span * 0.8) backfill();
    }
  });

  // ---------- rAF 渲染循环 ----------
  // 只在以下情况重绘：数据版本变化、交互/布局/主题置脏、或实时跟随时间轴需要前移。
  function frame(ts = performance.now()) {
    if (!alive) return;
    raf = requestAnimationFrame(frame);
    if (document.hidden || !onScreen) return;
    const batch = stream.take();
    if (batch) for (const [key, rows] of Object.entries(batch)) ingest(key, rows, false);
    const viewChanged = S.tEnd !== drawnEnd || S.span !== drawnSpan;
    if (!dirty && !viewChanged && !xh?.dragging) {
      if (frozen) return;
      if (S.tEnd !== null && drawnVersion === bufVersion) return;
      const replay = ctx.state?.status?.replay;
      if (drawnVersion === bufVersion && (replay?.paused || replay?.finished)) return;
      if (drawnVersion === bufVersion && ts - lastDraw < 12) return;
      if (drawnVersion === bufVersion && !S.tEnd && !stream.streaming &&
          nowSec() - (ctx.state?.tickTs || 0) > 2.2 && ts - lastDraw < 250) return;
    }
    draw();
    if (viewChanged) syncTb();
  }

  // ---------- 验收/调试钩子 ----------
  window.__linkhubScope = {
    S, buf, pushPoint, backfill,
    stream: () => ({ streaming: stream?.streaming ?? false }),
    perf: () => ({ p95: perf.p95, p50: perf.p50, n: perf.n, last: perf.last }),
    stats: () => {
      const tMax = S.tEnd ?? nowSec(), tMin = tMax - S.span;
      return visChans().map((ch) => ({ key: ch.key, st: statsOf(chanData(ch, tMin, tMax), tMin, tMax) }));
    },
  };

  // ---------- 主题切换：desk 色标与测量行通道色跟随调色板 ----------
  // 只更新 --sc 自定义属性，不重建 DOM（曲线/网格每帧自取 palette，无需在此处理）
  const onTheme = () => {
    dirty = true;
    desk.querySelectorAll('.sc-chip').forEach((chip) => {
      const i = S.chans.findIndex((c) => c.key === chip.dataset.key);
      if (i >= 0) chip.style.setProperty('--sc', colorOf(i));
    });
    for (const [key, row] of measRows) {
      const i = S.chans.findIndex((c) => c.key === key);
      if (i >= 0) row.el.style.setProperty('--sc', colorOf(i));
    }
  };
  window.addEventListener('theme', onTheme);

  // ---------- 启动 ----------
  xh = installCrosshair(cv);
  rebuildDesk();
  syncMode(); syncTb(); syncRunBtns();
  if (S.trig.mode !== 'auto') { S.waitTrig = true; S.tEnd = nowSec(); }
  frame();
  backfill();
  scheduleHd();

  return () => {
    alive = false;
    offTick();
    window.removeEventListener('theme', onTheme);
    document.removeEventListener('pointerdown', onDocDown, true);
    document.removeEventListener('keydown', onDocKey);
    document.removeEventListener('keydown', onKeyDirty);
    document.removeEventListener('visibilitychange', onVis);
    io?.disconnect();
    ro.disconnect();
    clearTimeout(hdTimer); clearTimeout(backfillTimer);
    window.removeEventListener('pagehide', saveNow);
    saveNow();
    stream.destroy();
    statCache.clear();
    cancelAnimationFrame(raf);
    closePop();
    buf.clear(); mathCache.clear(); unwrapCache.clear();
    if (window.__linkhubScope && window.__linkhubScope.S === S) delete window.__linkhubScope;
  };
}

export default { mountScope };
