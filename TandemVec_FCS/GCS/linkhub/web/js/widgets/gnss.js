/** @file gnss.js @module LinkHub/遥测
 * @brief 展示定位状态。 @details 分别显示定位类型和精度字段。
 * @frame 沿用接收机定义 @units 米、米每秒 */
// 字段语义（约定 §6，固件 communication.cpp 实测来源）：
//   gps_fix 0/1 无定位、2 2D、3 3D、4 DGPS、5 RTK 浮点、6 RTK 固定（与 MAVLink GPS_FIX_TYPE 同构）；
//   gps_sacc 是速度精度 m/s（不是位置精度）；gps_vacc 垂直位置精度 m，UBX 来源恒为 0 = 未提供；
//   gps_pdop 位置精度因子（无量纲）。
import { num, displayFrame, displayStale } from '../core.js';
import { markStale } from '../charts.js';

/** fix 文本与配色（map.js 同一套语义） */
export function fixInfo(fix) {
  if (!Number.isFinite(fix)) return { txt: '无定位', cls: 'no' };
  if (fix === 6) return { txt: 'RTK 固定', cls: 'rtk' };
  if (fix === 5) return { txt: 'RTK 浮点', cls: 'rtk' };
  if (fix === 4) return { txt: 'DGPS', cls: 'ok' };
  if (fix === 3) return { txt: '3D 定位', cls: 'ok' };
  if (fix === 2) return { txt: '2D 定位', cls: 'd2' };
  if (fix > 6) return { txt: `fix=${fix}`, cls: 'd2' };
  return { txt: fix === 0 || fix === 1 ? '无定位' : `无定位 fix=${fix}`, cls: 'no' };
}

export default {
  id: 'gnss', name: 'GNSS 定位', group: '监控', need: 'monitor', w: 3, h: 2,
  mount(el, ctx) {
    // fix 状态、卫星数、PDOP 并成一行：高度紧张，地图坐标占两行就够
    el.innerHTML = `
      <div class="gnss-head">
        <span class="fix no" data-k="fix">无定位</span>
        <span class="gnss-num"><b data-k="sats">—</b><small>星</small></span>
        <span class="gnss-num" title="位置精度因子，越小越好"><b data-k="pdop">—</b><small>PDOP</small></span>
      </div>
      <div class="kv-grid">
        <div class="kv"><span>纬度</span><b data-k="lat">—</b></div>
        <div class="kv"><span>经度</span><b data-k="lon">—</b></div>
        <div class="kv"><span>海拔</span><b data-k="alt">—</b></div>
        <div class="kv" title="速度精度 m/s / 垂直位置精度 m"><span>速度精度 / 垂直精度</span><b data-k="acc">—</b></div>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const render = () => {
      const g = displayFrame(48);
      const has = g && typeof g === 'object';
      const stale = has && displayStale(48);
      markStale(el, stale);
      const d = has ? g : {};
      const fix = Number.isFinite(d.gps_fix) ? d.gps_fix : null;
      const fi = fixInfo(fix);
      const b = q('fix');
      const cls = 'fix ' + fi.cls;
      if (b.className !== cls) b.className = cls;
      b.textContent = has ? fi.txt : '未收到';
      q('sats').textContent = Number.isFinite(d.gps_sats) ? String(d.gps_sats) : '—';
      // 0,0 是「未定位」占位，不是有效坐标；fix<2 时坐标不显示
      const located = fix !== null && fix >= 2 && (d.gps_lat !== 0 || d.gps_lon !== 0);
      q('lat').textContent = located && Number.isFinite(d.gps_lat) ? d.gps_lat.toFixed(7) : '—';
      q('lon').textContent = located && Number.isFinite(d.gps_lon) ? d.gps_lon.toFixed(7) : '—';
      q('alt').textContent = located && Number.isFinite(d.gps_alt_m) ? num(d.gps_alt_m, 2) + ' m' : '—';
      // PDOP 为 0 表示未提供（不是完美精度）
      q('pdop').textContent = Number.isFinite(d.gps_pdop) && d.gps_pdop > 0 ? num(d.gps_pdop, 1) : '—';
      // 速度精度 m/s；垂直精度为 0 = 未提供，显示「—」
      const sacc = Number.isFinite(d.gps_sacc) && d.gps_sacc > 0 ? num(d.gps_sacc, 1) + ' m/s' : '—';
      const vacc = Number.isFinite(d.gps_vacc) && d.gps_vacc > 0 ? num(d.gps_vacc, 1) + ' m' : '—';
      q('acc').textContent = has ? `${sacc} / ${vacc}` : '—';
    };
    const off = ctx.onTick(render);
    // 断链时没有 tick：每秒复查一次过期
    const timer = setInterval(() => { if (!document.hidden) render(); }, 1000);
    render();
    return () => { off(); clearInterval(timer); };
  },
};
