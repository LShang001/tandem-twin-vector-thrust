/** @file actuator.js @module LinkHub/遥测
 * @brief 通用输出面板。 @details 按字段名称和类型自动分组。
 * @frame 沿用遥测定义 @units 随字段 */
// 不绑定机型：从遥测里自动发现执行器通道，按数值类型分组显示。
// 三个机型（纵列双发 / 共轴双桨 / 单涵道四燃气舵）字段名不同，
// 这里只按命名约定分类，不写死任何具体字段。
//
// 数据源：0xF1 执行器帧、0x20 PWM 输出、0x21 姿态控制输出。
// 分类规则：
//   *_deg          角度（双向条，带限位参考线）
//   *_pct / *pwm*  百分比（单向条）
//   sat_*          饱和标记（告警灯）
//   其余数值        归一化/其他（双向条）

import { num, esc, isStale } from '../core.js';
import { markStale } from '../charts.js';

const SRC_FUNCS = ['241', '32', '33', '134'];   // 0xF1 / 0x20 / 0x21
// 角度条满量程：起始 15°（纵列摆角 ±15°），本会话出现更大角度时按通道自动扩到实测峰值，
// 不同机型（燃气舵等）角度量程不同也不会长期顶格。仅用于条长比例，不做校验。
const ANGLE_REF_MIN = 15;

function classify(key, v) {
  if (typeof v === 'boolean') return key.startsWith('sat_') ? 'sat' : 'flag';
  if (typeof v !== 'number') return null;
  if (/^pwm\d+_us$/.test(key)) return 'pulse';
  if (/^output\d+_raw$/.test(key)) return 'raw';
  if (/_deg$/.test(key)) return 'angle';
  if (/_pct$/.test(key) || /pwm/i.test(key)) return 'pct';
  if (/^(dw|delta)/i.test(key)) return 'norm';
  return 'other';
}

const GROUP_LABEL = {
  pulse: '板载 PWM 命令 · µs', raw: 'ULog 原始输出 · 设备单位',
  angle: '角度通道', pct: '百分比通道', norm: '归一化通道',
  other: '其他通道', sat: '饱和标记', flag: '状态位',
};

export default {
  id: 'actuator', name: '执行器输出', group: '监控', need: 'monitor', w: 5, h: 3,
  mount(el, ctx) {
    let hidden = new Set();
    try { hidden = new Set(JSON.parse(localStorage.getItem('linkhub.act.hidden') || '[]')); }
    catch (e) { hidden = new Set(); }

    el.innerHTML = `
      <div class="toolbar" style="margin-bottom:6px">
        <span class="hint" data-k="cnt">发现通道中…</span>
        <div class="spacer"></div>
        <button class="mini" data-act="pick">通道选择</button>
      </div>
      <div class="act-body two-col" data-k="body"></div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const body = q('body');
    let lastSig = '';
    let rows = {};   // key -> {row, bar, val, kind}

    // 首次发现通道后建 DOM，之后只改数值（避免每次重建导致按钮点不动）
    function rebuild(channels) {
      body.innerHTML = '';
      rows = {};
      const groups = {};
      channels.forEach((c) => { (groups[c.kind] = groups[c.kind] || []).push(c); });
      const order = ['pulse', 'raw', 'angle', 'pct', 'norm', 'other', 'sat', 'flag'];
      order.forEach((kind) => {
        const list = (groups[kind] || []).filter((c) => !hidden.has(c.key));
        if (!list.length) return;
        const sec = document.createElement('div');
        sec.className = 'act-group';
        sec.innerHTML = `<div class="act-title">${GROUP_LABEL[kind]}</div>`;
        list.forEach((c) => {
          const row = document.createElement('div');
          if (kind === 'sat' || kind === 'flag') {
            row.className = 'sat-chip';
            row.textContent = c.key;
          } else {
            row.className = 'act-row';
            row.innerHTML = `<small title="${esc(c.key)}">${esc(c.label)}</small>
              <span class="act-bar ${kind === 'pct' ? 'pct' : ''}"><i></i>
                ${kind === 'pct' ? '' : '<em class="mid"></em>'}</span>
              <b>—</b>`;
          }
          sec.appendChild(row);
          rows[c.key] = {
            kind, row,
            bar: row.querySelector('i'), val: row.querySelector('b'),
          };
        });
        body.appendChild(sec);
      });
    }

    function discover() {
      const t = ctx.state.tele || {};
      const out = [];
      const hil = ctx.state.status?.replay?.hil ? t.replay : ctx.state.status?.hil ? t[134] : null;
      if (hil) return Object.keys(hil).filter(k=>/^hil_out[1-4]_pct$/.test(k))
        .sort().map(key=>({key,kind:'pct',label:'虚拟 OUT '+key[7]}));
      if (ctx.state.status?.replay?.on) {
        for (const [key,v] of Object.entries(t.replay || {})) {
          const kind = classify(key,v);
          if (kind === 'pulse' || kind === 'raw' || /^motor_pwm[0-9]+$/.test(key)) {
            out.push({key,kind,label:'OUT ' + key.match(/\d+/)[0]});
          }
        }
        return out;
      }
      SRC_FUNCS.forEach((f) => {
        const frame = t[f];
        if (!frame || typeof frame !== 'object') return;
        Object.entries(frame).forEach(([k, v]) => {
          const kind = classify(k, v);
          if (!kind) return;
          out.push({ key: k, kind, label: /^motor_pwm[0-9]+$/.test(k) ? 'OUT ' + k.slice(9) : k.replace(/^motor_/, '').replace(/_/g, ' ') });
        });
      });
      return out;
    }

    function render() {
      const channels = discover();
      const replay = ctx.state.status?.replay?.on;
      const sig = (replay ? 'log:' : 'live:') + channels.map((c) => c.key + c.kind).join('|');
      if (sig !== lastSig) {
        lastSig = sig;
        rebuild(channels);
        q('cnt').textContent = channels.length
          ? `${channels.length} 个执行器通道` : replay ? '日志无原始输出' : '未收到执行器帧（0xF1/0x20/0x21）';
      }
      const t = ctx.state.tele || {};
      // 过期帧的字段按缺测处理，不把旧输出当实时值
      const flat = replay ? t.replay || {} : {};
      const staleSrc = replay ? [] : SRC_FUNCS.filter((f) => t[f] && isStale(Number(f)));
      if (!replay) SRC_FUNCS.forEach((f) => { if (t[f] && !staleSrc.includes(f)) Object.assign(flat, t[f]); });
      markStale(el, staleSrc.length > 0 && staleSrc.length === SRC_FUNCS.filter((f) => t[f]).length);
      Object.entries(rows).forEach(([key, r]) => {
        const v = flat[key];
        if (r.kind === 'sat' || r.kind === 'flag') {
          r.row.classList.toggle('on', v === true);
          r.row.classList.toggle('lost', v === undefined);
          return;
        }
        if (!Number.isFinite(v)) { r.val.textContent = '—'; r.bar.style.width = '0%'; return; }
        if (r.kind === 'pulse') {
          r.bar.style.width = Math.max(0, Math.min(100, (v - 500) / 20)) + '%';
          r.val.textContent = num(v, 1);
        } else if (r.kind === 'raw') {
          r.bar.parentElement.style.visibility = 'hidden';
          r.val.textContent = num(v, 2);
        } else if (r.kind === 'pct') {
          const max = key.includes('pwm') ? 10000 : 100;
          r.bar.style.width = `${Math.max(0, Math.min(1, v / max)) * 100}%`;
          r.val.textContent = key.includes('pwm') ? `${(v / 100).toFixed(1)}%` : `${num(v, 1)}%`;
        } else if (r.kind === 'angle') {
          r.ref = Math.max(r.ref || ANGLE_REF_MIN, Math.ceil(Math.abs(v)));
          r.bar.parentElement.title = `满量程 ±${r.ref}°`;
          const frac = Math.max(-1, Math.min(1, v / r.ref));
          const w = Math.abs(frac) * 50;
          r.bar.style.width = `${w}%`;
          r.bar.style.left = frac >= 0 ? '50%' : `${50 - w}%`;
          r.val.textContent = `${v >= 0 ? '+' : ''}${num(v, 1)}°`;
        } else {
          const frac = Math.max(-1, Math.min(1, v));
          const w = Math.abs(frac) * 50;
          r.bar.style.width = `${w}%`;
          r.bar.style.left = frac >= 0 ? '50%' : `${50 - w}%`;
          r.val.textContent = num(v, 3);
        }
      });
    }

    // 通道选择：勾掉不关心的通道
    el.addEventListener('click', (ev) => {
      if (!ev.target.closest('button[data-act=pick]')) return;
      const channels = discover();
      const modal = document.createElement('div');
      modal.className = 'modal';
      modal.innerHTML = `<div class="modal-card"><div class="hd">
        <h3>执行器通道</h3><div class="spacer"></div>
        <button class="mini" data-close>✕</button></div>
        <div class="bd"><div class="picker-list">
        ${channels.map((c) => `<label class="picker-item">
          <input type="checkbox" data-k="${esc(c.key)}" ${hidden.has(c.key) ? '' : 'checked'}>
          ${esc(c.key)} <span class="hint">${GROUP_LABEL[c.kind]}</span></label>`).join('')}
        </div><div class="hint" style="margin-top:10px">
          取消勾选的通道不会显示；选择会记住。</div></div></div>`;
      document.body.appendChild(modal);
      modal.addEventListener('click', (e2) => {
        if (e2.target === modal || e2.target.closest('[data-close]')) { modal.remove(); return; }
      });
      modal.addEventListener('change', (e2) => {
        const cb = e2.target.closest('input[data-k]');
        if (!cb) return;
        if (cb.checked) hidden.delete(cb.dataset.k); else hidden.add(cb.dataset.k);
        try { localStorage.setItem('linkhub.act.hidden', JSON.stringify([...hidden])); }
        catch (err) { /* 忽略 */ }
        lastSig = '';
        render();
      });
    });

    const off = ctx.onTick(render);
    // 断链无 tick 时每秒复查一次过期
    const staleTimer = setInterval(() => { if (!document.hidden) render(); }, 1000);
    render();
    return () => { off(); clearInterval(staleTimer); };
  },
};
