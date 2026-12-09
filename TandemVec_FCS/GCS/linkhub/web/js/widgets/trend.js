// 面板：实时曲线
// 数据取后端每帧记录的高密度时序缓冲，不是 10Hz 的推送快照。
// 渲染走 requestAnimationFrame 连续重绘：轮询只负责补数据（约 8Hz），
// 时间轴每帧推进，曲线是平滑滚动而不是每隔几百毫秒跳一格。
// 视口支持滚轮/双指缩放、单指/鼠标拖拽平移、双击回实时。
import { esc, num, api, setText } from '../core.js';
import { drawLines } from '../charts.js';

// 通道表：key / 中文名 / 单位 / 分组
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
  { key: 'p1_mpa', label: 'P1 压力', unit: 'MPa', group: '电源' },
  { key: 'p2_mpa', label: 'P2 压力', unit: 'MPa', group: '电源' },
  { key: 'mag_norm_ut', label: '磁模长', unit: 'µT', group: '磁' },
  { key: 'mag_x_ut', label: '磁 X', unit: 'µT', group: '磁' },
  { key: 'mag_y_ut', label: '磁 Y', unit: 'µT', group: '磁' },
  { key: 'mag_z_ut', label: '磁 Z', unit: 'µT', group: '磁' },
  { key: 'temp_c', label: '温度', unit: '°C', group: '磁' },
];
const COLORS = ['--cyan', '--ok', '--warn', '--bad', '--blue'];
const WINDOWS = [['15', '15 秒'], ['60', '60 秒'], ['300', '5 分钟']];
const SPAN_MIN = 0.5, SPAN_MAX = 600;   // 缩放边界：0.5s ~ 10min
const POLL_MS = 120;                    // 补数据节奏；丝滑靠 rAF 不靠它

export default {
  id: 'trend', name: '实时曲线', group: '监控', need: 'monitor', w: 5, h: 3,
  mount(el, ctx) {
    let picked = [];
    try { picked = JSON.parse(localStorage.getItem('linkhub.trend') || 'null') || []; }
    catch (e) { picked = []; }
    if (!Array.isArray(picked) || !picked.length) {
      picked = ['roll_deg', 'pitch_deg', 'heading_deg'];
    }
    let win = 60;
    let smooth = true;     // 显示平滑：揉顺 0.01° 量化台阶，原始数据不变
    try {
      const s = localStorage.getItem('linkhub.trend.smooth');
      if (s !== null) smooth = s === '1';
    } catch (e) { /* 忽略 */ }
    let buf = {};          // 通道 -> [{t, v}]
    let alive = true;
    let timer = 0;
    let raf = 0;
    let lastErr = '';
    // 视口：span 秒宽；tEnd=null 表示跟随实时，平移后冻结在某个时刻
    const view = { span: win, tEnd: null };

    // 布局：顶行（图例 + 平滑 + 时间窗 + 缩放）/ 画布 / 底行（通道标签单行横滑）
    el.innerHTML = `
      <div class="trend-root">
        <div class="trend-top">
          <div class="trend-legend" data-k="legend"></div>
          <button class="ghost trend-smooth ${smooth ? 'on' : ''}" data-k="smooth"
            title="平滑只影响显示，不影响采集到的原始数据">平滑</button>
          <div class="seg" data-k="win">
            ${WINDOWS.map(([s, t]) =>
              `<button data-s="${s}" class="${Number(s) === win ? 'on' : ''}">${t}</button>`).join('')}
          </div>
          <button class="mini" data-k="zo" title="缩小时间轴（看更长）">−</button>
          <button class="mini" data-k="zi" title="放大时间轴（看更细）">＋</button>
          <button class="mini trend-live" data-k="live" title="回到实时滚动">实时</button>
        </div>
        <canvas class="chart" title="滚轮/双指缩放，拖拽平移，双击回实时"></canvas>
        <div class="trend-bar">
          <div class="trend-chips" data-k="chips"></div>
        </div>
      </div>`;
    const legend = el.querySelector('[data-k=legend]');
    const chips = el.querySelector('[data-k=chips]');
    const liveBtn = el.querySelector('[data-k=live]');
    const cv = el.querySelector('canvas');
    const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
    const meta = (key) => CHANNELS.find((c) => c.key === key)
      || { key, label: key, unit: '', group: '其他' };
    const nowSec = () => Date.now() / 1000;
    const clampSpan = (s) => Math.max(SPAN_MIN, Math.min(SPAN_MAX, s));

    // 图例骨架只建一次，tick/帧里只写数值文字
    function buildLegend() {
      legend.innerHTML = picked.map((k, i) => {
        const m = meta(k);
        return `<div class="tl-item">
          <i style="background:var(${COLORS[i % COLORS.length]})"></i>
          <span class="tl-name">${esc(m.label)}</span>
          <b><span data-v="${esc(k)}">—</span>${m.unit ? `<em>${esc(m.unit)}</em>` : ''}</b>
        </div>`;
      }).join('');
    }
    function updateLegend() {
      for (const k of picked) {
        const arr = buf[k];
        const v = arr && arr.length ? arr[arr.length - 1].v : null;
        setText(legend.querySelector(`[data-v="${k}"]`),
          v === null || !Number.isFinite(v) ? '—' : num(v, 2));
      }
    }

    // 通道标签：点击切换；按分组排
    function renderChips() {
      const groups = {};
      CHANNELS.forEach((c) => { (groups[c.group] = groups[c.group] || []).push(c); });
      chips.innerHTML = Object.entries(groups).map(([g, list]) =>
        `<span class="tc-group">${esc(g)}</span>` + list.map((c) =>
          `<button class="tc ${picked.includes(c.key) ? 'on' : ''}" data-k="${c.key}"
            title="${esc(c.key)}">${esc(c.label)}</button>`).join('')).join('');
    }

    const series = () => picked.map((k, i) => ({
      key: k, unit: meta(k).unit,
      color: css(COLORS[i % COLORS.length]) || '#22d3ee',
      data: buf[k] || [],
    }));

    // 每帧重绘：时间轴连续推进，轮询间隙曲线也在平滑滚动
    const frame = () => {
      if (!alive) return;
      raf = requestAnimationFrame(frame);
      if (document.hidden) return;
      const tMax = view.tEnd ?? nowSec();
      drawLines(cv, series(), {
        window: view.span, tMin: tMax - view.span, tMax, smooth,
        empty: lastErr || '等待数据…',
      });
      updateLegend();
      liveBtn.classList.toggle('on', view.tEnd !== null);
      // 视口状态外露：验收脚本与开发者工具可直接读当前跨度/是否实时
      cv.dataset.span = view.span.toFixed(2);
      cv.dataset.live = view.tEnd === null ? '1' : '0';
    };

    // 拉一次历史点。后端返回 {series: {通道: [[t,v],...]}}；点数随视口宽度自适应
    async function pull() {
      if (!alive) return;
      if (document.hidden) { schedule(); return; }   // 页面在后台就不请求，省带宽
      try {
        const names = picked.join(',');
        const n = Math.max(600, Math.min(20000, Math.ceil(view.span * 130)));
        const r = await api(`/api/analysis/series?channels=${encodeURIComponent(names)}&n=${n}`);
        if (!alive) return;
        if (r && r.ok && r.series) {
          const next = {};
          for (const k of picked) {
            next[k] = (r.series[k] || []).map((p) => ({ t: p[0], v: p[1] }));
          }
          buf = next;
          lastErr = '';
        } else if (r && r.error) {
          lastErr = r.error;
        }
      } catch (e) {
        lastErr = '取历史数据失败：' + (e.message || e);
      }
      schedule();
    }
    function schedule() {
      if (!alive) return;
      clearTimeout(timer);
      timer = setTimeout(pull, POLL_MS);
    }

    // ---------- 缩放 / 平移 ----------
    const plotW = () => Math.max(12, cv.clientWidth - 54);
    // 以视口内 frac(0~1) 处的时刻为锚点缩放，锚点下的波形不跳
    function zoomAt(frac, factor, anchorEnd) {
      const tMax = anchorEnd ?? view.tEnd ?? nowSec();
      const tMin = tMax - view.span;
      const anchor = tMin + frac * view.span;
      const span = clampSpan(view.span * factor);
      const end = anchor + (1 - frac) * span;
      view.span = span;
      // 缩放后右端仍贴着实时就继续跟随，否则冻结
      view.tEnd = end > nowSec() - 0.15 ? null : end;
      syncWinSeg();
    }
    function syncWinSeg() {
      el.querySelectorAll('[data-k=win] button').forEach((x) =>
        x.classList.toggle('on', Number(x.dataset.s) === view.span && view.tEnd === null));
    }
    cv.addEventListener('wheel', (ev) => {
      ev.preventDefault();
      const r = cv.getBoundingClientRect();
      const frac = Math.max(0, Math.min(1, (ev.clientX - r.left - 8) / plotW()));
      zoomAt(frac, Math.exp(ev.deltaY * 0.0016));
    }, { passive: false });

    // 指针：单指/鼠标拖拽平移，双指捏合缩放
    const pts = new Map();
    let panBase = null, pinchBase = null;
    cv.addEventListener('pointerdown', (ev) => {
      cv.setPointerCapture(ev.pointerId);
      pts.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
      if (pts.size === 1) {
        panBase = { x: ev.clientX, end: view.tEnd ?? nowSec(), span: view.span };
        cv.classList.add('panning');
      } else if (pts.size === 2) {
        const [a, b] = [...pts.values()];
        const r = cv.getBoundingClientRect();
        pinchBase = {
          dist: Math.max(8, Math.hypot(a.x - b.x, a.y - b.y)),
          span: view.span,
          frac: Math.max(0, Math.min(1, ((a.x + b.x) / 2 - r.left - 8) / plotW())),
          end: view.tEnd ?? nowSec(),
        };
        panBase = null;
      }
    });
    cv.addEventListener('pointermove', (ev) => {
      if (!pts.has(ev.pointerId)) return;
      pts.set(ev.pointerId, { x: ev.clientX, y: ev.clientY });
      if (pts.size === 2 && pinchBase) {
        const [a, b] = [...pts.values()];
        const dist = Math.max(8, Math.hypot(a.x - b.x, a.y - b.y));
        const tMin = pinchBase.end - pinchBase.span;
        const anchor = tMin + pinchBase.frac * pinchBase.span;
        const span = clampSpan(pinchBase.span * pinchBase.dist / dist);
        view.span = span;
        const end = anchor + (1 - pinchBase.frac) * span;
        view.tEnd = end > nowSec() - 0.15 ? null : end;
        syncWinSeg();
      } else if (pts.size === 1 && panBase) {
        const dt = (ev.clientX - panBase.x) / plotW() * panBase.span;
        const end = panBase.end - dt;
        view.tEnd = end > nowSec() - 0.15 ? null : end;
      }
    });
    const dropPoint = (ev) => {
      pts.delete(ev.pointerId);
      if (pts.size < 2) pinchBase = null;
      if (pts.size === 1) {
        const [p] = [...pts.values()];
        panBase = { x: p.x, end: view.tEnd ?? nowSec(), span: view.span };
      }
      if (!pts.size) { panBase = null; cv.classList.remove('panning'); }
    };
    cv.addEventListener('pointerup', dropPoint);
    cv.addEventListener('pointercancel', dropPoint);
    cv.addEventListener('dblclick', () => {
      view.tEnd = null; view.span = win; syncWinSeg(); pull();
    });
    el.querySelector('[data-k=zi]').addEventListener('click', () => zoomAt(1, 1 / 1.4));
    el.querySelector('[data-k=zo]').addEventListener('click', () => zoomAt(1, 1.4));
    liveBtn.addEventListener('click', () => { view.tEnd = null; syncWinSeg(); });

    chips.addEventListener('click', (ev) => {
      const b = ev.target.closest('button.tc');
      if (!b) return;
      const k = b.dataset.k;
      if (picked.includes(k)) {
        if (picked.length === 1) return;   // 至少留一条
        picked = picked.filter((x) => x !== k);
      } else {
        if (picked.length >= 5) { ctx.toast('最多同时显示 5 条曲线'); return; }
        picked = [...picked, k];
      }
      try { localStorage.setItem('linkhub.trend', JSON.stringify(picked)); }
      catch (e) { /* 忽略 */ }
      renderChips();
      buildLegend();
      buf = {};            // 换了通道集合，旧缓存立刻作废
      pull();
    });
    el.querySelector('[data-k=win]').addEventListener('click', (ev) => {
      const b = ev.target.closest('button[data-s]');
      if (!b) return;
      win = Number(b.dataset.s);
      view.span = win;
      view.tEnd = null;
      syncWinSeg();
      pull();
    });
    el.querySelector('[data-k=smooth]').addEventListener('click', (ev) => {
      const b = ev.currentTarget;
      smooth = !smooth;
      b.classList.toggle('on', smooth);
      try { localStorage.setItem('linkhub.trend.smooth', smooth ? '1' : '0'); }
      catch (e) { /* 忽略 */ }
    });

    renderChips();
    buildLegend();
    frame();
    pull();
    return () => {
      alive = false;
      clearTimeout(timer);
      cancelAnimationFrame(raf);
    };
  },
};
