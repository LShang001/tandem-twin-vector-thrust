// 面板：GNSS 定位状态
import { num } from '../core.js';

export default {
  id: 'gnss', name: 'GNSS 定位', group: '监控', need: 'monitor', w: 3, h: 2,
  mount(el, ctx) {
    // fix 状态、卫星数、PDOP 并成一行：高度紧张，地图坐标占两行就够
    el.innerHTML = `
      <div class="gnss-head">
        <span class="fix no" data-k="fix">无定位</span>
        <span class="gnss-num"><b data-k="sats">0</b><small>星</small></span>
        <span class="gnss-num"><b data-k="pdop">—</b><small>PDOP</small></span>
      </div>
      <div class="kv-grid">
        <div class="kv"><span>纬度</span><b data-k="lat">—</b></div>
        <div class="kv"><span>经度</span><b data-k="lon">—</b></div>
        <div class="kv"><span>海拔</span><b data-k="alt">—</b></div>
        <div class="kv"><span>精度 S/V</span><b data-k="acc">—</b></div>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const off = ctx.onTick(() => {
      const g = (ctx.state.tele || {})['48'] || {};
      const fix = g.gps_fix ?? 0;
      const b = q('fix');
      if (fix >= 6) { b.className = 'fix rtk'; b.textContent = fix === 6 ? 'RTK 固定' : 'RTK 浮点'; }
      else if (fix >= 3) { b.className = 'fix ok'; b.textContent = fix === 4 ? 'DGPS' : '3D 定位'; }
      else if (fix === 2) { b.className = 'fix d2'; b.textContent = '2D 定位'; }
      else { b.className = 'fix no'; b.textContent = fix === 0 ? '无定位' : `无定位 fix=${fix}`; }
      q('sats').textContent = g.gps_sats ?? 0;
      q('lat').textContent = g.gps_lat ? g.gps_lat.toFixed(7) : '—';
      q('lon').textContent = g.gps_lon ? g.gps_lon.toFixed(7) : '—';
      q('alt').textContent = g.gps_alt_m !== undefined ? num(g.gps_alt_m, 2) + ' m' : '—';
      q('pdop').textContent = num(g.gps_pdop, 1);
      // 速度精度 / 垂直精度合成一格：两位数字并排，省一行高度
      const h2 = (g.gps_sacc === undefined && g.gps_vacc === undefined) ? '—'
        : `${num(g.gps_sacc, 1)} / ${num(g.gps_vacc, 1)}`;
      q('acc').textContent = h2;
    });
    return () => off();
  },
};
