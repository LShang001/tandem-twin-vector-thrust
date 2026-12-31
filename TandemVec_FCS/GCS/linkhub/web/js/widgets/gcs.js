/** @file gcs.js @module LinkHub/地面站全权限操控
 * @brief 手机/桌面通用的会话、解锁与目标姿态/速度/位置/高度直接给定面板（AnoCom / MAVLink 双协议）。
 * @frame 位置/速度 NED（北、东），高度/垂速向上为正；roll/pitch deg 同遥测；偏航速率 deg/s
 * @units deg、m/s、m
 */
import { hasCurrentTelemetry, isStale } from '../core.js';
export default {
  id: 'gcs', name: '地面站全权限操控', group: '飞行', need: 'monitor', w: 12, h: 6,
  mount(el, ctx) {
    el.innerHTML = `
      <div style="display:flex;flex-direction:column;gap:8px;font-size:13px">
        <div data-g="bar" style="display:flex;flex-wrap:wrap;gap:6px;align-items:center;justify-content:space-between">
          <span data-g="stat" style="font-weight:600">读取状态中…</span>
          <div style="display:flex;gap:4px;flex-wrap:wrap">
            <button class="mini" data-g="p_anocom">协议: AnoCom</button>
            <button class="mini" data-g="p_mav">协议: MAVLink</button>
          </div>
        </div>
        <div style="display:flex;flex-wrap:wrap;gap:6px">
          <button class="mini" data-g="sess_on" style="padding:6px 10px">开启 GCS 会话</button>
          <button class="mini" data-g="sess_off">结束会话</button>
          <button class="mini" data-g="arm" style="padding:6px 10px">软件解锁</button>
          <button class="mini" data-g="disarm" style="padding:6px 10px">上锁</button>
          <button class="mini" data-g="ign_on" style="padding:6px 10px">推进允许</button>
          <button class="mini" data-g="ign_off" style="padding:6px 10px">关推进</button>
          <button class="mini" data-g="hold" style="padding:6px 10px;background:#2563eb;color:#fff">位置悬停/释放</button>
        </div>
        <div style="display:flex;flex-wrap:wrap;gap:4px">
          <button class="mini" data-tab="attitude">目标姿态</button>
          <button class="mini" data-tab="velocity">目标速度</button>
          <button class="mini" data-tab="position">目标位置</button>
          <button class="mini" data-tab="altitude">目标高度</button>
        </div>
        <div data-g="fields" style="display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:6px"></div>
        <div style="display:flex;flex-wrap:wrap;gap:6px;align-items:center">
          <button class="mini" data-g="send" style="padding:6px 12px">发送一次设定</button>
          <label style="display:flex;gap:4px;align-items:center"><input type="checkbox" data-g="auto"> 持续循环发送(12Hz，离页/关窗自动停)</label>
          <span data-g="msg" style="color:var(--muted,#888);flex:1;min-width:180px">—</span>
        </div>
      </div>`;
    const $ = k => el.querySelector('[data-g="' + k + '"]');
    const tabs = {
      attitude: [['a', '目标横滚 roll(°)', -30, 30, 0], ['b', '目标俯仰 pitch(°)', -30, 30, 0], ['c', '偏航速率(°/s)', -60, 60, 0]],
      velocity: [['a', '北向速度 vn(m/s)', -1.5, 1.5, 0], ['b', '东向速度 ve(m/s)', -1.5, 1.5, 0], ['c', '垂速 vz向上(m/s)', -1, 1, 0], ['d', '偏航速率(°/s)', -60, 60, 0]],
      position: [['a', '目标北 N(m)', -25, 25, 0], ['b', '目标东 E(m)', -25, 25, 0], ['c', '目标高度(m)', 0, 30, 5], ['d', '偏航速率(°/s)', -60, 60, 0]],
      altitude: [['a', '目标高度(m)', 0, 30, 5], ['b', '偏航速率(°/s)', -60, 60, 0]],
    };
    let curTab = 'altitude';
    const fieldVals = {};

    function drawFields() {
      const wrap = $('fields');
      wrap.innerHTML = '';
      for (const [key, label, lo, hi, def] of tabs[curTab]) {
        if (!(curTab in fieldVals) || !(key in (fieldVals[curTab] || {}))) {
          fieldVals[curTab] = fieldVals[curTab] || {};
          fieldVals[curTab][key] = def;
        }
        const val = fieldVals[curTab][key];
        const box = document.createElement('label');
        box.style.cssText = 'display:flex;flex-direction:column;gap:2px';
        box.innerHTML = '<span>' + label + '</span>';
        const row = document.createElement('div');
        row.style.cssText = 'display:flex;gap:4px;align-items:center';
        const inp = document.createElement('input');
        inp.type = 'number'; inp.step = '0.1'; inp.value = String(val);
        inp.style.cssText = 'width:70px;padding:4px';
        const rng = document.createElement('input');
        rng.type = 'range'; rng.min = String(lo); rng.max = String(hi); rng.step = '0.1'; rng.value = String(val);
        rng.style.cssText = 'flex:1;min-width:0';
        inp.oninput = () => { fieldVals[curTab][key] = Number(inp.value); rng.value = inp.value; };
        rng.oninput = () => { fieldVals[curTab][key] = Number(rng.value); inp.value = rng.value; };
        row.append(inp, rng);
        box.appendChild(row);
        wrap.appendChild(box);
      }
      el.querySelectorAll('[data-tab]').forEach(b => {
        b.style.fontWeight = b.dataset.tab === curTab ? 'bold' : 'normal';
      });
    }

    function values() {
      const v = fieldVals[curTab] || {};
      return [Number(v.a || 0), Number(v.b || 0), Number(v.c || 0), Number(v.d || 0)];
    }

    let active = false, busy = false, generation = 0;
    const live = () => el.isConnected && !document.hidden && hasCurrentTelemetry() &&
      !ctx.state.status?.replay?.on && !ctx.state.status?.hil && !isStale(6);
    function stopLoop() {
      active = false; generation++;
      if ($('auto')) $('auto').checked = false;
    }
    // 回执只能归于发起它的连接。切换协议、设备或重连时不继承上一次续租。
    function identity() {
      const s = ctx.state.status || {};
      return JSON.stringify([s.port, s.protocol, s.reconnects]);
    }
    let connection = identity();
    function checkConnection() {
      const next = identity();
      if (next === connection) return;
      connection = next;
      stopLoop();
      $('msg').textContent = '连接已变化，请重新核对飞控状态';
      $('msg').style.color = 'var(--muted)';
      paintLast(null);
    }
    function visibility() { if (document.hidden) stopLoop(); }
    async function sendCmd(cmd, a = 0, b = 0, c = 0, d = 0, silent = false) {
      checkConnection();
      if (!live()) { stopLoop(); return null; }
      const id = generation;
      try {
        const r = await ctx.api('/api/gcs/cmd', { method: 'POST', body: { cmd, a, b, c, d } });
        checkConnection();
        if (id !== generation || !live()) return null;
        if (!silent) {
          $('msg').textContent = r.command_ok
            ? ('OK · RTT ' + (r.rtt_ms ?? '?') + 'ms · 高度 ' + (r.height_m ?? '?') + 'm')
            : (r.error || r.result_text || '返回非 ok');
          $('msg').style.color = r.command_ok ? 'var(--ok,#16a34a)' : '#d97706';
        }
        if (r.session_active !== undefined) paintLast(r);
        return r;
      } catch (e) {
        checkConnection();
        if (id !== generation || !live()) return null;
        if (!silent) {
          $('msg').textContent = '指令失败: ' + (e.message || e);
          $('msg').style.color = '#dc2626';
        }
        return null;
      }
    }

    function paintLast(r) {
      if (!$('stat')) return;
      const state = live() ? ctx.state.tele?.[6]?.unlocked : undefined;
      const label = state === true ? '已解锁' : state === false ? '已上锁' : '状态未知';
      $('stat').textContent = `${ctx.state.status?.protocol || ''} · ${label} · ${active ? '本页会话在线' : '本页未续租'}` +
        (r?.ignite ? ' · 推进请求已确认' : '');
    }

    async function refresh() {
      try {
        const s = await ctx.api('/api/gcs/status');
        const st = ctx.state.status || {};
        $('stat').textContent = '链路 ' + (s.protocol || '') + ' ' + (s.connected ? '在线' : '离线') +
          (st.link_state ? ' (' + st.link_state + ')' : '') + ' · ' + (st.fps || 0) + 'fps';
        paintLast(null);
        if (s.protocol) {
          $('p_anocom').style.fontWeight = s.protocol === 'anocom' ? 'bold' : 'normal';
          $('p_mav').style.fontWeight = s.protocol === 'mavlink' ? 'bold' : 'normal';
        }
      } catch (_) {}
    }

    async function switchProto(p) {
      if (!live() || active || ctx.state.tele?.[6]?.unlocked !== false) {
        $('msg').textContent = '请确认实时上锁并结束会话后再切换协议'; return;
      }
      try {
        const st = (await ctx.api('/api/status'));
        if (!st.port) { $('msg').textContent = '当前未连接串口'; return; }
        $('msg').textContent = '正在切换 UART8 到 ' + p + '…';
        const r = await ctx.api('/api/link/connect', {
          method: 'POST', body: { port: st.port, baud: st.baud || 4000000, protocol: p },
        });
        if (r && r.ok === false) throw new Error(r.error || '切换失败');
        $('msg').textContent = '已发起协议切换：' + p + '（遥测会自动重连恢复）';
        setTimeout(refresh, 1200);
      } catch (e) {
        $('msg').textContent = '协议切换失败: ' + (e.message || e);
      }
    }

    el.querySelectorAll('[data-tab]').forEach(b => {
      b.onclick = () => { curTab = b.dataset.tab; $('auto').checked = false; drawFields(); };
    });
    $('send').onclick = () => { const v = values(); sendCmd(curTab, v[0], v[1], v[2], v[3]); };
    $('hold').onclick = () => { $('auto').checked = false; sendCmd('mode_hold'); };
    $('sess_on').onclick = async () => {
      checkConnection();
      if (active || busy || !live()) return;
      const id = ++generation; busy = true;
      const reply = await sendCmd('session_start'); busy = false;
      if (id === generation && live()) active = !!(reply?.command_ok && reply.session_active);
    };
    $('sess_off').onclick = () => { stopLoop(); sendCmd('session_stop'); };
    $('arm').onclick = async () => { await sendCmd('arm'); setTimeout(refresh, 200); };
    $('disarm').onclick = () => { $('auto').checked = false; sendCmd('disarm'); };
    $('ign_on').onclick = () => sendCmd('ignite_on');
    $('ign_off').onclick = () => sendCmd('ignite_off');
    $('p_anocom').onclick = () => switchProto('anocom');
    $('p_mav').onclick = () => switchProto('mavlink');
    $('auto').onchange = () => {
      if (!active) { $('auto').checked = false; $('msg').textContent = '请先开启会话'; }
    };
    drawFields(); refresh();
    document.addEventListener('visibilitychange', visibility);
    const timer = setInterval(() => { if (!active && el.isConnected && !document.hidden) refresh(); }, 500);
    const loopTimer = setInterval(async () => {
      checkConnection();
      if (!live()) { if (active) { stopLoop(); paintLast(null); } return; }
      if (!active || busy) return;
      const id = generation; busy = true;
      const r = await sendCmd($('auto').checked ? curTab : 'heartbeat', ...values(), true);
      busy = false;
      if (id === generation && (!r?.command_ok || !r.session_active)) {
        stopLoop(); paintLast(null); $('msg').textContent = '会话中断，已停止发送';
      }
    }, 83);
    return () => {
      stopLoop(); clearInterval(timer); clearInterval(loopTimer);
      document.removeEventListener('visibilitychange', visibility);
    };
  },
};
