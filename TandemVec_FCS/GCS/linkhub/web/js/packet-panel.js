/** @file packet-panel.js @module LinkHub/数据包监控
 * @brief 可跨包选择的数值卡与波形，主页与工作台共用订阅。
 * @details 只存字段标识，不保存原始帧。最后一个视图卸载后取消请求。
 * @frame 接收时标 @units Hz、ms、源协议单位 */
import { api, esc, put, setText, toast } from './core.js';

const pref = 'lh-packet-pins-v1';
function loadPins() {
  let saved;
  try { saved = JSON.parse(localStorage.getItem(pref)); } catch { /* 隐私模式 */ }
  const read = (k, n) => Array.isArray(saved?.[k]) ? saved[k].filter(a => Array.isArray(a) &&
    a.length === 2 && a.every(s => typeof s === 'string')).slice(0, n) : [];
  return { values: read('values', 32), waves: read('waves', 8) };
}
export const pins = loadPins();
const listeners = new Set();
let latest, timer, active, serial = 0;
const broadcast = () => { for (const fn of listeners) fn(latest); };
const resync = e => { if (e.key === pref) { Object.assign(pins, loadPins()); if (latest) broadcast(); } };
function schedule(ms) { clearTimeout(timer); if (listeners.size) timer = setTimeout(poll, ms); }
async function poll() {
  if (active || document.hidden || !listeners.size) return;
  const epoch = serial;
  const controller = active = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 5000);
  try {
    const watch = encodeURIComponent(JSON.stringify(pins.waves));
    const data = await api('/api/packets?watch=' + watch, {signal:controller.signal});
    if (epoch === serial) {
      for (const p of data.packets) {
        if (!p.hex) for (const f of p.fields) f.unit=unitFor(f.name);
      }
      latest = data;
    }
  } catch (e) {
    if (epoch === serial) latest = { packets:[], error: e.message };
  } finally {
    clearTimeout(timeout);
    if (active === controller) active = null;
    if (epoch === serial) { schedule(240); broadcast(); }
  }
}
function visible() { if (!document.hidden) schedule(0); }
function abort() { serial++; active?.abort(); active = null; clearTimeout(timer); }
export function subscribe(fn) {
  listeners.add(fn);
  if (listeners.size === 1) {
    Object.assign(pins, loadPins());
    window.addEventListener('storage', resync);
    document.addEventListener('visibilitychange', visible);
    schedule(0);
  }
  if (latest) fn(latest);
  return () => {
    listeners.delete(fn);
    if (!listeners.size) {
      abort(); latest = null;
      window.removeEventListener('storage', resync);
      document.removeEventListener('visibilitychange', visible);
    }
  };
}
export async function clearPackets(generation) {
  abort();
  try {
    await api('/api/packets/clear', {method:'POST',body:{generation}});
    latest = {packets:[], total:0, bad:0}; broadcast();
  } finally { schedule(0); }
}
export function has(kind, key, name) {
  return pins[kind].some(([k, f]) => key === k && name === f);
}
export function toggle(kind, key, name) {
  if (has(kind, key, name)) pins[kind] = pins[kind].filter(([k, f]) => k !== key || f !== name);
  else {
    const max = kind === 'waves' ? 8 : 32;
    if (pins[kind].length >= max) { toast('最多选择 ' + max + ' 项，请先移除一项'); return; }
    pins[kind].push([key, name]);
  }
  try { localStorage.setItem(pref, JSON.stringify(pins)); } catch { /* 本窗口内仍然有效 */ }
  broadcast();
}
export const ageText = n => n < 1000 ? n + ' ms' : n < 60000 ? (n / 1000).toFixed(1) + ' s' : Math.floor(n / 60000) + ' min';
// 数值控件压缩小数位，整型序号与经纬度保留精度，表格原始列始终给出完整读数。
export function fmt(v, unit='') {
  if (v == null) return '—';
  if (!Number.isFinite(v) || Number.isInteger(v)) return String(v);
  return String(+v.toPrecision(unit==='°' ? 10 : 6));
}
function unitFor(name) {
  if (/^(?:vel_(?:n|e|up)|target_v[xyz]|hil_truth_v[ned])_ms$/.test(name)) return 'm/s';
  if (/^(?:gps_vel_[ned])$/.test(name)) return 'm/s';
  if (/^(gps_lat|gps_lon)$/.test(name)) return '°';
  if (/^rc\d+$/.test(name)) return 'µs';
  if (/^ctrl_(roll|pitch|yaw)$/.test(name)) return 'rad/s²';
  const suffix = name.split('_').at(-1);
  const units = {deg:'°',dps:'°/s',dps2:'°/s²',ms2:'m/s²',us:'µs',m:'m',hz:'Hz',ut:'µT',pct:'%',mpa:'MPa'};
  if (name==='bat_voltage_v') return 'V';
  if (name==='bat_current_a') return 'A';
  if (name==='temp_c') return '°C';
  if (/^(t|frame_t|hil_time|hil_rc_age|link_uptime|nav_gap)_ms$/.test(name)) return 'ms';
  return Object.hasOwn(units,suffix) ? units[suffix] : '';
}
export const numeric = f => !/^(char|text)/.test(f.type);
export const stale = (d, p) => !p || !d.running || d.mode === 'dbg' || p.age >= d.stale_ms;
export const tag = (d, p) => !p ? '等待数据' : d.paused ? '回放停驻' : stale(d,p) ? '已过期' : ageText(p.age);

// 一行一个独立纵轴，横轴共享最近 10 秒。重复落在同一像素的点保留极值。
function plot(svg, samples, now) {
  const n = samples.length;
  if (!n) { svg.replaceChildren(); return '等待采样'; }
  let lo = Infinity, hi = -Infinity;
  for (const [,v] of samples) { lo = Math.min(lo,v); hi = Math.max(hi,v); }
  const y = v => hi === lo ? 30 : 56 - (v-lo)/(hi-lo)*52;
  let path = '', last = -1, high, low, end;
  function flush() {
    if (last < 0) return;
    path += (path ? 'L' : 'M') + last + ' ' + y(low).toFixed(1);
    if (high !== low) path += 'V' + y(high).toFixed(1) + 'V' + y(end).toFixed(1);
  }
  for (const [t, v] of samples) {
    const x = Math.max(0, Math.min(600, Math.round(600+(t-now)*60)));
    if (x !== last) { flush(); last=x; high=low=v; }
    high=Math.max(high,v); low=Math.min(low,v); end=v;
  }
  flush();
  svg.innerHTML = `<path d="${path}" stroke="currentColor" stroke-width="1.8" fill="none" vector-effect="non-scaling-stroke"/><circle cx="${last}" cy="${y(end)}" r="2.5" fill="currentColor"/>`;
  return fmt(lo) + ' ～ ' + fmt(hi);
}

export function renderPins(root, kind, d) {
  const list = pins[kind], wave = kind === 'waves';
  put(root, list.map(([key,name],i) => `<article class="pk-tile" style="--pk-color:var(--${['cyan','blue','ok','warn'][i%4]})">
    <button class="pk-remove" data-remove="${i}" aria-label="移除 ${esc(name)}">×</button>
    <div class="pk-reading"><small></small><strong title="${esc(name)}">${esc(name)}</strong>
    <div><b></b> <span></span></div><footer></footer></div>
    ${wave ? '<div class="pk-chart"><svg viewBox="0 0 600 60" preserveAspectRatio="none"></svg><div><span>−10 s</span><span></span><span>现在</span></div></div>' : ''}
    </article>`).join(''));
  list.forEach(([key,name], i) => {
    const card = root.children[i], p = d.packets.find(p => p.key === key);
    const field = p?.fields.find(f => f.name === name);
    const old = stale(d,p) || !field;
    card.classList.toggle('old',old);
    const label = p ? p.code + ' · ' + p.name + ' ' + p.route : key;
    const source=card.querySelector('small'); setText(source,label); source.title=label;
    const value = fmt(field?.value, /^(lat|lon|gps_lat|gps_lon)$/.test(name)?'°':'');
    const b = card.querySelector('b');
    setText(b,value); b.title=String(field?.value ?? '—');
    b.classList.toggle('long',value.length>9);
    setText(card.querySelector('.pk-reading span'),field?.unit || '');
    setText(card.querySelector('footer'),field ? `${p.hz} Hz  ·  ${tag(d,p)}` : d.error || '等待数据');
    if (wave) {
      const range = plot(card.querySelector('svg'), d.series?.[key]?.[name] || [], d.now);
      setText(card.querySelector('.pk-chart span:nth-child(2)'),range);
    }
  });
  root.onclick = e => {
    const item = list[e.target.closest('[data-remove]')?.dataset.remove];
    if (item) toggle(kind, ...item);
  };
}

export function mountPanel(el, kind, ctx) {
  const wave = kind === 'waves';
  el.innerHTML = `<section class="pk-widget"><div class="pk-pick"><select aria-label="选择数据包字段"></select>
    <button class="mini">添加${wave?'波形':'数值'}</button></div><div class="pk-empty"></div>
    <div class="pk-${kind}"></div></section>`;
  const pick = el.querySelector('select'), btn = el.querySelector('button'), msg = el.querySelector('.pk-empty');
  btn.onclick = () => { if (pick.value) toggle(kind, ...JSON.parse(pick.value)); };
  return subscribe(d => {
    const prev = pick.value;
    const opts = [...d.packets].sort((a,b)=>a.key.localeCompare(b.key,'en',{numeric:true})).flatMap(p => p.fields.filter(f => (!wave || numeric(f)) && !has(kind,p.key,f.name))
      .map(f => `<option value="${esc(JSON.stringify([p.key,f.name]))}">${esc(p.code+' '+p.name+' · '+f.name+' '+p.route)}</option>`));
    put(pick, opts.join('') || '<option value="">暂无可添加字段</option>');
    if (pick.value !== prev && prev && [...pick.options].some(o=>o.value===prev)) pick.value = prev;
    btn.disabled = !opts.length;
    msg.hidden = !!pins[kind].length;
    setText(msg, d.error || (opts.length ? '选择字段，或在原始数据包页跨包添加' : '等待接收遥测数据'));
    renderPins(el.querySelector('.pk-'+kind),kind,d);
  });
}
