// 面板：飞行状态（飞行最核心的状态位——模式/解锁/融合/健康）
// 10 个状态格骨架只建一次，tick 只改文字与级别类名，不重建节点。
import { num, setText } from '../core.js';

const MODE_NAMES = ['手动 MANUAL', '定点 AUTO_POS', '定高 AUTO_ALT', '引导 GUIDED'];
const LABELS = ['飞行模式', '解锁', '姿态融合', '高度源', '磁力计', '磁融合',
  'IMU 采样率', 'IMU 环丢帧', '导航间隔', '遥测丢帧'];

export default {
  id: 'flightstate', name: '飞行状态', group: '监控', need: 'monitor', w: 6, h: 2,
  mount(el, ctx) {
    el.innerHTML = '<div class="state-grid">' + LABELS.map((label, i) =>
      `<div class="state-chip info" data-k="${i}"><small>${label}</small><b>—</b></div>`).join('')
      + '</div>';
    const chips = [...el.querySelectorAll('.state-chip')];
    const set = (i, value, level) => {
      const c = chips[i];
      setText(c.querySelector('b'), value);
      const cls = 'state-chip ' + (level === 'ok' ? 'ok' : level === 'warn' ? 'warn'
        : level === 'bad' ? 'bad' : 'info');
      if (c.className !== cls) c.className = cls;
    };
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
      set(0, fm === undefined ? '—' : (MODE_NAMES[fm] ?? `#${fm}`),
        fm === undefined ? '' : (fm === 0 ? '' : 'ok'));
      set(1, armed ? '已解锁' : '锁定', armed ? 'warn' : 'ok');
      set(2, att.fusion_sta === undefined ? '—'
        : (att.deta100_online ? 'DETA100' : `sta ${att.fusion_sta}`),
        att.fusion_sta === undefined ? '' : 'ok');
      set(3, alt.alt_sta === undefined ? '—' : `sta ${alt.alt_sta}`,
        alt.alt_sta === undefined ? '' : 'ok');
      set(4, mag.mag_present === undefined ? '—'
        : (mag.mag_cal_valid ? (mag.mag_data_fresh ? '标定·新鲜' : '标定·陈旧') : '未标定'),
        mag.mag_present === undefined ? ''
          : (mag.mag_cal_valid && mag.mag_data_fresh ? 'ok' : 'warn'));
      set(5, mag.mag_fused_recent === undefined ? '—'
        : (mag.mag_fused_recent ? '本帧有融合' : '本帧无'),
        mag.mag_fused_recent === undefined ? '' : (mag.mag_fused_recent ? 'ok' : 'warn'));
      set(6, imu.imu_rate_hz === undefined ? '未上报' : `${num(imu.imu_rate_hz, 0)} Hz`,
        imu.imu_rate_hz === undefined ? '' : 'ok');
      set(7, imu.imu_ring_drop === undefined ? '未上报' : num(imu.imu_ring_drop, 0),
        imu.imu_ring_drop ? 'bad' : 'ok');
      set(8, diag.nav_gap_ms === undefined ? '未上报' : `${num(diag.nav_gap_ms, 1)} ms`,
        diag.nav_gap_ms === undefined ? '' : (diag.nav_gap_ms > 10 ? 'warn' : 'ok'));
      set(9, diag.ano_skip === undefined ? '未上报' : num(diag.ano_skip, 0),
        diag.ano_skip ? 'warn' : 'ok');
      // 0xF4(IMU 健康)/0xF5(链路诊断) 只有诊断构建才发；实飞流里没有源帧时
      // 对应状态位直接隐藏，不拿"未上报"占位（实测 /api/functions 无 244/245）
      const hide = (i, absent) => { chips[i].style.display = absent ? 'none' : ''; };
      hide(6, !t['244']); hide(7, !t['244']);
      hide(8, !t['245']); hide(9, !t['245']);
    };
    const off = ctx.onTick(render);
    render();
    return () => off();
  },
};
