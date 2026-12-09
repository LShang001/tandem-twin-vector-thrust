// 面板：飞行状态（飞行最核心的状态位——模式/解锁/融合/健康）
import { num, esc } from '../core.js';

const MODE_NAMES = ['手动 MANUAL', '定点 AUTO_POS', '定高 AUTO_ALT', '引导 GUIDED'];

function chip(label, value, level) {
  const cls = level === 'ok' ? 'ok' : level === 'warn' ? 'warn' : level === 'bad' ? 'bad' : 'info';
  return `<div class="state-chip ${cls}"><small>${esc(label)}</small><b>${esc(value)}</b></div>`;
}

export default {
  id: 'flightstate', name: '飞行状态', group: '监控', need: 'monitor', w: 6, h: 2,
  mount(el, ctx) {
    el.innerHTML = '<div class="state-grid" data-k="g"></div>';
    const g = el.querySelector('[data-k=g]');
    const render = () => {
      const t = ctx.state.tele || {};
      const mode = t['6'] || {};
      const att = t['3'] || {};
      const alt = t['5'] || {};
      const mag = t['2'] || {};
      const imu = t['244'] || {};   // 0xF4
      const diag = t['245'] || {};  // 0xF5
      const armed = !!mode.unlocked;
      const fm = mode.flight_mode;
      const modeTxt = fm === undefined ? '—' : (MODE_NAMES[fm] ?? `#${fm}`);
      const items = [
        chip('飞行模式', modeTxt, fm === undefined ? '' : (fm === 0 ? '' : 'ok')),
        chip('解锁', armed ? '已解锁' : '锁定', armed ? 'warn' : 'ok'),
        chip('姿态融合', att.fusion_sta === undefined ? '—'
          : (att.deta100_online ? 'DETA100' : `sta ${att.fusion_sta}`),
          att.fusion_sta === undefined ? '' : 'ok'),
        chip('高度源', alt.alt_sta === undefined ? '—' : `sta ${alt.alt_sta}`,
          alt.alt_sta === undefined ? '' : 'ok'),
        chip('磁力计', mag.mag_present === undefined ? '—'
          : (mag.mag_cal_valid ? (mag.mag_data_fresh ? '标定·新鲜' : '标定·陈旧')
            : '未标定'),
          mag.mag_present === undefined ? ''
            : (mag.mag_cal_valid && mag.mag_data_fresh ? 'ok' : 'warn')),
        chip('磁融合', mag.mag_fused_recent === undefined ? '—'
          : (mag.mag_fused_recent ? '本帧有融合' : '本帧无'),
          mag.mag_fused_recent === undefined ? '' : (mag.mag_fused_recent ? 'ok' : 'warn')),
        chip('IMU 采样率', imu.imu_rate_hz === undefined ? '未上报'
          : `${num(imu.imu_rate_hz, 0)} Hz`, imu.imu_rate_hz === undefined ? '' : 'ok'),
        chip('IMU 环丢帧', imu.imu_ring_drop === undefined ? '未上报'
          : num(imu.imu_ring_drop, 0), imu.imu_ring_drop ? 'bad' : 'ok'),
        chip('导航间隔', diag.nav_gap_ms === undefined ? '未上报'
          : `${num(diag.nav_gap_ms, 1)} ms`,
          diag.nav_gap_ms === undefined ? '' : (diag.nav_gap_ms > 10 ? 'warn' : 'ok')),
        chip('遥测丢帧', diag.ano_skip === undefined ? '未上报' : num(diag.ano_skip, 0),
          diag.ano_skip ? 'warn' : 'ok'),
      ];
      g.innerHTML = items.join('');
    };
    const off = ctx.onTick(render);
    render();
    return () => off();
  },
};
