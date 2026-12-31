/**
 * @file flightstate.js
 * @module LinkHub/遥测面板
 * @brief 显示飞行模式、解锁和传感器状态。
 * @details 从实时快照或回放数据更新状态格，缺测字段显示占位或按来源隐藏。
 * @theory N/A
 * @frame N/A
 * @units 采样率 Hz，导航间隔 ms。
 */
import { hasCurrentTelemetry, num, setText, isStale } from '../core.js';
import { markStale } from '../charts.js';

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
      const replay = ctx.state.status?.replay?.on;
      const sample = ctx.state.tele?.replay;
      const current = hasCurrentTelemetry();
      const t = current && !replay ? ctx.state.tele : {};
      // 每类帧单独判过期：过期的状态位按缺测处理（显示「—」），不把旧值当实时状态
      const fresh = (f) => (t[String(f)] && !isStale(f) ? t[String(f)] : {});
      const mode = current && replay ? sample || {} : fresh(6);
      const hil = ctx.state.status?.hil || ctx.state.status?.replay?.hil;
      const h = replay ? mode : fresh(134);
      const att = replay ? mode : fresh(3);
      const alt = replay ? mode : fresh(5);
      const mag = replay ? mode : fresh(2);
      const imu = replay ? mode : fresh(244);   // 0xF4
      const diag = replay ? mode : fresh(245);  // 0xF5
      const staleFuncs = [6, 3, 5, 2].filter((f) => t[String(f)] && isStale(f));
      markStale(el, !replay && staleFuncs.length > 0,
        '数据过期 · ' + staleFuncs.map((f) => '0x' + f.toString(16).toUpperCase().padStart(2, '0')).join(' '));
      const raw = mode.unlocked ?? (replay ? mode.armed : undefined);
      const armed = raw === 1 || raw === 'True' ? true : raw === 0 || raw === 'False' ? false : raw;
      const fm = mode.flight_mode;
      const modeName = replay && 'armed' in mode ? null : MODE_NAMES[fm];
      set(0, fm === undefined || fm === 255 ? '—' : (modeName ?? `#${fm}`),
        fm === undefined || fm === 0 || fm === 255 ? '' : 'ok');
      set(1, typeof armed !== 'boolean' ? '—' : armed ? (hil?'虚拟解锁':'已解锁') : '锁定',
        typeof armed !== 'boolean' ? '' : armed ? 'warn' : 'ok');
      // fusion_sta 位域（固件 communication.cpp）：bit7=DETA100 在线、bit6=数据源为 DETA100、
      // 低 6 位=nav_system_initialized（0 = 融合未初始化，标黄，不能显示绿色）
      const fs = hil && h.hil_valid!=null ? (h.hil_valid & 2 ? 1 : 0) : att.fusion_sta;
      const navInit = Number.isFinite(fs) ? (fs & 0x3f) : null;
      const srcDeta = Number.isFinite(fs) && (fs & 0x40) !== 0;
      set(2, fs === undefined ? '—'
        : navInit === 0 ? (srcDeta ? 'DETA100 · 未初始化' : '未初始化')
        : (srcDeta || att.deta100_online ? 'DETA100' : '内置 EKF'),
        fs === undefined ? '' : navInit === 0 ? 'warn' : 'ok');
      // ALT_STA bit1 表示相对高度有效，包含假原点气压相对融合。仅提示复核，不推断实际离地。
      // ArmGatePlan.h 的 0.5 m 门限属于空中解锁恢复判据，不能当作地面实测证据。
      if (hil) {
        set(3, Number.isFinite(alt.alt_fu_m)?'飞控融合':Number.isFinite(alt.alt_bar_m)?'模拟气压':'—', 'ok');
      } else if (alt.alt_sta === undefined) {
        set(3, '—', '');
      } else {
        const as = alt.alt_sta;
        const bOk = (as & 1) !== 0, fOk = (as & 2) !== 0, bSus = (as & 4) !== 0;
        const checkHeight = armed === false && fOk && Number.isFinite(alt.alt_fu_m) && Math.abs(alt.alt_fu_m) > 0.5;
        set(3, bSus ? (bOk ? '气压疑似漂移' : '气压异常')
                    : checkHeight ? '上锁·核对高度'
                    : bOk ? (fOk ? '气压+融合' : '气压·未锚定') : '气压无数据',
          !bOk ? 'bad' : (bSus || !fOk || checkHeight ? 'warn' : 'ok'));
      }
      set(4, hil ? (mag.mag_data_fresh?'模拟 · 新鲜':'—') : mag.mag_present === undefined ? '—'
        : (mag.mag_cal_valid ? (mag.mag_data_fresh ? '标定·新鲜' : '标定·陈旧') : '未标定'),
        mag.mag_present === undefined ? ''
          : ((hil || mag.mag_cal_valid) && mag.mag_data_fresh ? 'ok' : 'warn'));
      set(5, mag.mag_fused_recent === undefined ? '—'
        : (mag.mag_fused_recent ? '本帧有融合' : '本帧无'),
        mag.mag_fused_recent === undefined ? '' : (mag.mag_fused_recent ? 'ok' : 'warn'));
      set(6, imu.imu_rate_hz === undefined ? '未上报' : `${num(imu.imu_rate_hz, 0)} Hz`,
        imu.imu_rate_hz === undefined ? '' : 'ok');
      set(7, imu.imu_ring_drop === undefined ? '未上报' : num(imu.imu_ring_drop, 0),
        imu.imu_ring_drop === undefined ? '' : imu.imu_ring_drop ? 'bad' : 'ok');
      set(8, diag.nav_gap_ms === undefined ? '未上报' : `${num(diag.nav_gap_ms, 1)} ms`,
        diag.nav_gap_ms === undefined ? '' : (diag.nav_gap_ms > 10 ? 'warn' : 'ok'));
      set(9, diag.ano_skip === undefined ? '未上报' : num(diag.ano_skip, 0),
        diag.ano_skip === undefined ? '' : diag.ano_skip ? 'warn' : 'ok');
      // 0xF4(IMU 健康)/0xF5(链路诊断) 只有诊断构建才发；实飞流里没有源帧时
      // 对应状态位直接隐藏，不拿"未上报"占位（实测 /api/functions 无 244/245）
      const hide = (i, absent) => { chips[i].style.display = absent ? 'none' : ''; };
      hide(6, imu.imu_rate_hz===undefined); hide(7, imu.imu_ring_drop===undefined);
      hide(8, !t['245']); hide(9, !t['245']);
    };
    const off = ctx.onTick(render);
    window.addEventListener('linkavailability', render);
    // 断链无 tick 时每秒复查一次过期
    const staleTimer = setInterval(() => { if (!document.hidden) render(); }, 1000);
    render();
    return () => { off(); clearInterval(staleTimer); window.removeEventListener('linkavailability', render); };
  },
};
