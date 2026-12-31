/** @file data.mjs @module LinkHub/孪生观测
 * @brief 从实时快照、闭环跟踪或本地存档读取同一时标的飞行数据。
 * @details 缺测保留 null，过期和跨来源位置不参与轨迹、误差或线性插值。
 * @frame 存档系机体到北东下，显示高度向上。@units s、m、m/s、deg @ref MOD-002 §0 */
export const finite = Number.isFinite;
export const vehicles = {tandem:'纵列双发', coaxial:'共轴双桨', edf:'单涵道'};
const deg = 180 / Math.PI;
const neg = x => finite(x) ? -x : null;
const vector = (...values) => values.some(finite) ? values.map(x => finite(x) ? x : null) : null;

/** @formula Rz(ψ) Ry(θ) Rx(φ) = R(q)，输入已是存档系姿态。@ref MOD-002 §0、§3 */
export function angles(w, x, y, z) {
  const norm = Math.hypot(w,x,y,z);
  if (![w,x,y,z].every(finite) || norm < 1e-6) return null;
  w /= norm; x /= norm; y /= norm; z /= norm;
  const s = Math.max(-1, Math.min(1, 2*(w*y-z*x)));
  if (Math.abs(s) > 1-1e-10) return [2*Math.atan2(x,w)*deg, Math.sign(s)*90, 0];
  return [Math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))*deg, Math.asin(s)*deg,
          Math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))*deg];
}

/** @brief 原有 AnoCom 和 MAVLink 快照共用字段，保留回放身份。 */
export function telemetry(tick, vehicle) {
  const {status:s} = tick;
  let {ts, ages, telemetry:values} = tick;
  const replay = s?.replay?.on;
  // 同一推送还可能含实机缓存。只允许回放行自身的字段和原始时标进入回放轨迹。
  if (replay) {
    const row = values?.replay;
    if (!finite(row?.t_ms)) return null;
    ts = row.t_ms/1000;
    ages = {3:0,4:0,5:0,7:0,8:0,134:0,241:0};
    values = Object.fromEntries(Object.keys(ages).map(id => [id,row]));
  }
  if (!finite(ts) || !ages || !values || (!replay && (!s?.running || ['down','stalled'].includes(s.link_state)
      || !finite(s.last_rx_age_ms) || s.last_rx_age_ms > 1500))) return null;
  const fresh = id => values[id] && finite(ages[id]) && ages[id] >= 0 && ages[id] <= 1500;
  const get = id => fresh(id) ? values[id] : {};
  const bench = replay?s.replay.hil:s?.hil?.mode;
  const hil=get(134);
  if(bench && (!finite(hil.hil_time_ms) || (!finite(hil.hil_valid) && !hil.hil_legacy)))return null;
  const a = get(3), q = get(4), p = get(8), v = get(7), drive = get(241);
  const euler = [a.roll_deg, a.pitch_deg, a.heading_deg ?? a.yaw_deg];
  const attId = euler.every(finite) ? 3 : 4;
  const heightId = finite(p.rel_h_m) ? 8 : 5;
  // 轨迹的相对高度只能来自位置帧或有效融合高度，不能用气压高度替代位置基准。
  const h = get(5);
  const fused = h.alt_sta == null || (Number.isInteger(h.alt_sta) && (h.alt_sta & 2));
  const altitude = heightId===8 ? p.rel_h_m : fused ? h.alt_fu_m : null;
  const xyz = vector(p.rel_n_m, p.rel_e_m, neg(altitude));
  const rpy = attId === 3 ? euler : angles(q.qw,q.qx,q.qy,q.qz);
  if (!xyz && !rpy && !bench) return null;
  const ids = [rpy && attId, xyz && heightId, finite(p.rel_n_m) && 8].filter(Boolean);
  const newest = bench?ages[134]:Math.min(...ids.map(id => ages[id]));
  const synced = id => fresh(id) && ages[id] - newest <= 500;
  const estimate = {
    p: xyz && vector(synced(8) ? xyz[0] : null, synced(8) ? xyz[1] : null, synced(heightId) ? xyz[2] : null),
    rpy: synced(attId) ? rpy : null,
    v: synced(7) ? vector(v.vel_n_ms,v.vel_e_ms,neg(v.vel_up_ms)) : null,
  };
  const frame = {t:ts-newest/1000, vehicle, estimate};
  if (bench) {
    // 单镜像共轴机的同拍观测，估计未初始化时只绘模型真值，绝不从上一个飞行源补点。
    frame.t=hil.hil_time_ms/1000;
    frame.vehicle='coaxial';
    if(hil.hil_legacy?!rpy:!(hil.hil_valid&2))frame.estimate=null;
    frame.truth={p:vector(hil.hil_truth_n_m,hil.hil_truth_e_m,neg(hil.hil_truth_h_m)),
      v:vector(hil.hil_truth_vn_ms,hil.hil_truth_ve_ms,hil.hil_truth_vd_ms),
      rpy:vector(hil.hil_truth_roll_deg,hil.hil_truth_pitch_deg,hil.hil_truth_yaw_deg)};
    if(!frame.truth.p && !frame.truth.rpy)return null;
    frame.act={motor1_pct:hil.hil_rotor1_pct,motor2_pct:hil.hil_rotor2_pct,roll_deg:hil.hil_roll_deg,pitch_deg:hil.hil_pitch_deg};
    const source=(bench==='auto'?'自动':'真遥控')+' HIL'+(replay?' · 回放':'');
    return {frame,source,replay:!!replay,session:source+'/'+(replay?s.replay.id:s.hil.session),age:newest};
  }
  if (synced(241) && vehicle === 'tandem' && [drive.motor_front_pct,drive.motor_rear_pct,drive.tvc_upper_deg,drive.tvc_lower_deg].some(finite)) frame.act = {
    front_pct:drive.motor_front_pct, rear_pct:drive.motor_rear_pct,
    upper_deg:drive.tvc_upper_deg, lower_deg:drive.tvc_lower_deg,
  };
  const source = replay ? `回放 · ${s.replay.file || s.replay.path || '地面站'}` : `${s.protocol || ''} · ${s.port || '遥测'}`;
  return {frame, source, replay:!!replay, session:`${source}/${s.replay?.id}/${s.reconnects}/${vehicle}`, age:newest};
}

/** @brief 标量通道表供曲线、即时读数、逐帧差值和全段统计复用。 */
export const metrics = {
  alt: ['相对高度', 'm', p => neg(p?.p?.[2])],
  speed: ['地速', 'm/s', p => p?.v?.slice(0,2).every(finite) ? Math.hypot(...p.v.slice(0,2)) : null],
  up: ['升降速度', 'm/s', p => neg(p?.v?.[2])],
  roll: ['滚转', '°', p => p?.rpy?.[0]], pitch: ['俯仰', '°', p => p?.rpy?.[1]], yaw: ['航向', '°', p => p?.rpy?.[2]],
  n: ['北向位置', 'm', p => p?.p?.[0]], e: ['东向位置', 'm', p => p?.p?.[1]],
};

/** @formula 同一时标三轴欧氏距离，只有两组三轴齐全时才有定义。@ref MOD-002 §0 */
export function distance(a,b) {
  if (!a?.p?.every(finite) || !b?.p?.every(finite)) return null;
  return Math.hypot(...a.p.map((x,i)=>x-b.p[i]));
}

/** @brief 只有单条时序的通道，不归入真值或估计的图例。 */
export const channels = {
  tracking:['三维跟踪偏差','m',f=>distance(f?.truth,f?.reference)],
  navigation:['三维估计偏差','m',f=>distance(f?.truth,f?.estimate)],
  front:['前电机','%',f=>f?.act?.motor1_pct ?? f?.act?.front_pct],rear:['尾电机','%',f=>f?.act?.motor2_pct ?? f?.act?.rear_pct],
  upper:['上摆角','°',f=>f?.act?.roll_deg ?? f?.act?.upper_deg],lower:['下摆角','°',f=>f?.act?.pitch_deg ?? f?.act?.lower_deg],
  thrust:['双发推力和','N',f=>f?.physics?.thrust_n],pressure:['动压','Pa',f=>f?.physics?.q_pa],
};

/** @formula e = 估计 − 真值，角差取 [-180°, 180°)，RMSE = √(Σe²/n)。@ref MOD-002 §0 */
export function error(frame, key, tracking=false) {
  const [,unit,read] = metrics[key];
  const truth = read(tracking ? frame?.reference : frame?.truth);
  const estimate = read(tracking ? frame?.truth : frame?.estimate);
  if (!finite(truth) || !finite(estimate)) return null;
  const delta = estimate-truth;
  return unit === '°' ? delta - 360*Math.floor((delta+180)/360) : delta;
}

export function stats(frames, key, tracking=false) {
  let count = 0, sum = 0, peak = 0;
  for (const frame of frames) {
    const e = Object.hasOwn(channels,key) ? channels[key][2](frame) : error(frame, key, tracking);
    if (!finite(e)) continue;
    count++; sum += e*e; peak = Math.max(peak, Math.abs(e));
  }
  return count ? {count, rms:Math.sqrt(sum/count), peak} : null;
}

/** @brief 返回光标左侧最近实测样本的下标。回放与逐帧检视共用，无虚构中间观测。 */
export function indexAt(frames, t) {
  let lo=0, hi=frames.length;
  while (lo < hi) {
    const mid = (lo+hi) >>> 1;
    if (frames[mid].t <= t) lo=mid+1; else hi=mid;
  }
  return Math.max(0, lo-1);
}

/** @brief 导入只接受有界数值数据。永远按离线文件处理，即使文件声称来自实时流。 */
export function validateFrames(frames) {
  if (!Array.isArray(frames) || !frames.length || frames.length > 30000) throw Error('需要 1 至 30000 个时序样本');
  let last = -1;
  for (const f of frames) {
    if (!f || !finite(f.t) || f.t < 0 || f.t > 1e10 || f.t <= last || !Object.hasOwn(vehicles, f.vehicle)
        || f.vehicle !== frames[0].vehicle || !(f.truth || f.estimate || f.reference)) throw Error('样本时标、机型或来源无效');
    last = f.t;
    for (const p of [f.truth, f.estimate, f.reference]) {
      if (p == null) continue;
      if (!p.p && !p.rpy) throw Error('缺少位置和姿态');
      for (const a of [p.p,p.rpy,p.v]) if (a != null && (!Array.isArray(a) || a.length !== 3 ||
        a.some(x => x !== null && (!finite(x) || Math.abs(x) > 1e7)))) throw Error('无效的三轴数据');
    }
    if (f.pilot != null) {
      const p=f.pilot;
      if ((p.automatic!=null && typeof p.automatic!=='boolean') || f.vehicle!=='coaxial' || !Array.isArray(p.channels) || p.channels.length!==16 ||
          !p.channels.every(x=>Number.isInteger(x) && x>=0 && x<=65535) ||
          !Array.isArray(p.commands) || p.commands.length!==4 || !p.commands.every(x=>finite(x) && x>=0 && x<=100) ||
          ![p.gate,p.mode,p.flags,p.age_ms,p.count,p.drop].every(x=>Number.isSafeInteger(x) && x>=0 && x<=0xffffffff) ||
          p.gate>5 || p.mode>3 || p.age_ms>65535 || ![p.armed,p.protocol,p.failsafe,p.ch6,p.link].every(x=>x===1||x===0) ||
          ![p.imu_hz,p.gnss_age_s].every(finite)) throw Error('遥控训练样本无效');
    }
    if (f.wind != null && (!Array.isArray(f.wind) || f.wind.length !== 3 || !f.wind.every(finite))) throw Error('无效风场');
    if (f.act != null && Object.values(f.act).some(x => x != null && (!finite(x) || Math.abs(x)>1e5))) throw Error('无效执行量');
  }
  return frames;
}

/** @brief 仅解析仓库制导桥写出的无引号数值表，按表头识别，不从文件名推断算法。
 * @formula p_NED=(r_n,r_e,−r_up)，速度同理，保留原 t_sil。@ref MOD-002 §0、guidance_bridge.py */
export function guidanceCsv(text) {
  const [header,...rows] = text.trim().split(/\r?\n/);
  const names = header.split(',').map(s => s.trim());
  const fields = ['t_sil','r_n','r_e','r_up','v_n','v_e','v_up','rref_n','rref_e','rref_up'];
  const indices = fields.map(name => names.indexOf(name));
  if (indices.includes(-1) || new Set(names).size!==names.length) throw Error('请选择制导桥输出的 CSV，需包含 t_sil、r、v 和 rref 各轴');
  if (rows.length > 30000) throw Error('单次导入最多 30000 帧');
  return validateFrames(rows.map((line,i) => {
    const parts = line.split(',');
    if (parts.length !== names.length || indices.some(k => !parts[k].trim() || !finite(Number(parts[k])))) throw Error(`第 ${i+2} 行缺失数据`);
    const [t,n,e,h,vn,ve,vu,rn,re,rh] = indices.map(k => Number(parts[k]));
    return {t,vehicle:'tandem',truth:{p:[n,e,-h],v:[vn,ve,-vu]},reference:{p:[rn,re,-rh]}};
  }));
}
