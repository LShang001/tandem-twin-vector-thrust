/** @file telemetry.js @module LinkHub/实时 AR
 * @brief 从 LinkHub 最新快照构建只读仪表。 @details 单独检查各帧时间，数据过期后不保留最后的数值。
 * @frame 与主飞行显示器一致，速度向上为正 @units 秒、毫秒、度、米、米每秒、伏 */
import { state, linkHealth, funcAge, hasLiveStatus } from '../core.js';
import { fixInfo } from '../widgets/gnss.js';

const finite = Number.isFinite;
const modes = ['手动', '定点', '定高', '引导'];
import { channels, imuSeries, clearImu } from './imu-series.js';
const tracks = { alt: [], up: [], path: [] };
let previous = '', lastTick = null, lastHeightSource = '';

// 仅用于观察最近十秒的变化趋势。连续多拍重复同一帧时不新增点，缺测处断开。
function append(points, t, value) {
  if (!finite(t) || !finite(value) || t <= (points.at(-1)?.t ?? -Infinity)) return;
  points.push({ t, value });
  while (points.length > 140 || points[0].t < t - 10) points.shift();
}

export function snapshot(showImu=true) {
  const s = state.status || {}, health = linkHealth(), now = performance.now();
  const age = finite(s.last_rx_age_ms) && state.tickRecvAt !== null
    ? Math.max(0, s.last_rx_age_ms) + now - state.tickRecvAt : null;
  const replay = hasLiveStatus() && s.replay?.on;
  const valid = !replay && !!health.telemetry && age !== null && age <= 1500 && s.link_state !== 'stalled' && s.link_state !== 'down';
  const source = valid ? `${s.protocol}/${s.port}/${s.reconnects}` : '';
  if (source !== previous || state.tickTs < lastTick || state.tickTs - lastTick > 1.5) {
    tracks.alt.length = tracks.up.length = tracks.path.length = 0;
    clearImu();
  }
  previous = source;
  lastTick = state.tickTs;
  const expired = [];
  function frame(id, label) {
    if (!valid || !state.tele[id]) return {};
    const ms = funcAge(id);
    if (!finite(ms) || ms < 0 || ms > 2000) { expired.push(label); return {}; }
    return state.tele[id];
  }
  const att = frame(3, '姿态'), h = frame(5, '高度'), v = frame(7, '速度');
  const power = frame(13, '电源'), gps = frame(48, '定位'), mode = frame(6, '模式');
  const alt = finite(h.alt_fu_m) ? h.alt_fu_m : h.alt_bar_m;
  const up = v.vel_up_ms;
  const ground = finite(v.vel_n_ms) && finite(v.vel_e_ms) ? Math.hypot(v.vel_n_ms, v.vel_e_ms) : null;
  const yaw = att.heading_deg ?? att.yaw_deg;
  const heading = finite(yaw) ? (Math.round(yaw) % 360 + 360) % 360 : null;
  const battery = finite(power.bat_voltage_v) && power.bat_voltage_v >= .5 ? power.bat_voltage_v : null;
  const sampleTime = id => state.tickTs - state.ages[id] / 1000;
  const heightSource=finite(h.alt_fu_m)?'fu':'bar';
  if(lastHeightSource!==heightSource)tracks.alt.length=0;
  lastHeightSource=heightSource;
  if (finite(alt)) append(tracks.alt, sampleTime(5), alt);
  if (finite(up)) append(tracks.up, sampleTime(7), up);
  const pos=frame(8,'位置'), imu=frame(1,'IMU');
  const position=[pos.rel_n_m,pos.rel_e_m,pos.rel_h_m];
  const gyro=channels.gyro.map(k=>imu[k]), acc=channels.acc.map(k=>imu[k]);
  const time=state.tickTs+(now-state.tickRecvAt)/1000;
  const waves=imuSeries(source,time,showImu&&[...gyro,...acc].some(finite));
  // 平面图只用位置帧，北向上、东向右。缺测不补点，避免在原点画假轨迹。
  const path=tracks.path, t=sampleTime(8);
  if(finite(position[0])&&finite(position[1])&&finite(t)&&t>(path.at(-1)?.t??-Infinity)){
    path.push({t,n:position[0],e:position[1],h:position[2]});
  }
  while(path.length&&(path.length>240||path[0].t<time-20))path.shift();
  const count = [alt, up, ground, att.roll_deg, att.pitch_deg, heading, battery, gps.gps_fix, gps.gps_sats, mode.flight_mode,...position,...gyro,...acc].filter(finite).length;
  const live = valid && count > 0;
  const status = replay ? '回放中 · 暂停实时显示' : !health.telemetry ? health.txt : !valid ? '数据停滞'
    : !live ? (expired.length ? '数据过期' : '等待遥测') : expired.length ? '部分过期' : '实时在线';
  const alarms = valid && Array.isArray(state.alarms?.active) ? state.alarms.active : [];
  const alarm = alarms.find(a => a.level === 'crit') || alarms[0];
  const notice = alarm ? `${alarm.level === 'crit' ? '严重' : '警告'} · ${alarm.title || alarm.key || '活动告警'}${alarms.length > 1 ? `  +${alarms.length - 1}` : ''}`
    : expired.length ? `${expired.join(' / ')}过期` : '';
  return { live, status, notice, critical:alarm?.level === 'crit', age:hasLiveStatus() && !replay ? age : null,
    fps:valid ? s.fps : null, recording:hasLiveStatus() && s.record?.on, protocol:String(s.protocol || '').toUpperCase(),
    time, tracks, alt, up, ground, heading, yaw, position, gyro, acc, waves,
    poseSkew:finite(state.ages[3])&&finite(state.ages[8])?Math.abs(state.ages[3]-state.ages[8]):Infinity,
    north:v.vel_n_ms, east:v.vel_e_ms, pdop:gps.gps_pdop > 0 ? gps.gps_pdop : null,
    alarmCount:valid && Array.isArray(state.alarms?.active) ? alarms.length : null,
    heightLabel:finite(alt) && !finite(h.alt_fu_m) ? '气压高度' : '融合高度',
    roll:att.roll_deg, pitch:att.pitch_deg, battery, current:battery === null ? null : power.bat_current_a,
    fix:finite(gps.gps_fix) ? fixInfo(gps.gps_fix).txt : '—', sats:gps.gps_sats,
    mode:finite(mode.flight_mode) && mode.flight_mode !== 255 ? modes[mode.flight_mode] ?? `#${mode.flight_mode}` : '—' };
}
