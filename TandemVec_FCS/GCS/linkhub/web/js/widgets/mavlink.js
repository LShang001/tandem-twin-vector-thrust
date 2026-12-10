// 面板：MAVLink 出口（把 AnoCom 遥测翻译成 MAVLink v2 给 QGC / MP）
// 显示端口、连上的客户端、各消息发送计数；可改端口、重启出口、复制连接串。
import { esc, setText, put, copyText, toast } from '../core.js';

const MSG_HINT = {
  HEARTBEAT: '1 Hz 心跳（机型/解锁/模式）',
  SYS_STATUS: '1 Hz 电压电流',
  GPS_RAW_INT: '1 Hz 定位与卫星',
  VFR_HUD: '2 Hz 空速/地速/油门/高度',
  GLOBAL_POSITION_INT: '5 Hz 经纬度/相对高度/速度/航向',
  RC_CHANNELS: '5 Hz 遥控十通道',
  ATTITUDE: '10 Hz 姿态与角速率',
  RAW_IMU: '10 Hz 原始 IMU',
  HOME_POSITION: '10 Hz 起飞点',
};

export default {
  id: 'mavlink', name: 'MAVLink 出口', group: '系统', need: 'mavlink', w: 5, h: 2.6,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="toolbar" style="margin-bottom:6px">
        <span class="hint" data-k="state">读取中…</span>
        <div class="spacer"></div>
        <button class="mini" data-act="restart">重启出口</button>
        <button class="mini" data-act="copy">复制连接串</button>
      </div>
      <div class="kv-grid compact">
        <div class="kv"><span>监听</span><b data-k="port">—</b></div>
        <div class="kv"><span>客户端</span><b data-k="clients">—</b></div>
        <div class="kv"><span>发送 / 接收</span><b data-k="io">—</b></div>
        <div class="kv"><span>home</span><b data-k="home">—</b></div>
      </div>
      <div data-k="msgs" style="margin-top:6px"></div>
      <div data-k="err"></div>
      <div class="toolbar" style="margin-top:8px">
        <input data-k="newport" placeholder="端口" style="width:80px">
        <input data-k="targets" placeholder="固定目标 ip:port,ip:port" style="flex:1;min-width:120px">
        <button class="mini" data-act="save">保存并重启</button>
      </div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    let last = null;

    const render = async () => {
      let d;
      try { d = await ctx.api('/api/mavlink'); }
      catch (e) {
        setText(q('state'), '读取失败');
        put(q('err'), `<div class="alert bad">${esc(e.message)}</div>`);
        return;
      }
      last = d;
      const running = d.running;
      const stale = !!d.stale;
      setText(q('state'), running
        ? (stale
          ? '运行中 · 链路中断（只发心跳，其余帧停发）'
          : `运行中 · sysid ${d.sysid}/${d.compid} · ${d.rate_hz} Hz 基拍`)
        : (d.enabled ? '模块已开但出口未运行' : '模块未启用（设置 → 功能模块里打开 MAVLink 输出）'));
      setText(q('port'), `udp 0.0.0.0:${d.port}`);
      const cl = d.clients || [];
      setText(q('clients'), cl.length
        ? cl.map((c) => `${c.addr}(${c.age_s}s)`).join(' · ')
        : '等待地面站发心跳');
      setText(q('io'), `${d.tx_pkts} / ${d.rx_pkts} 包 · ${(d.tx_bytes / 1024).toFixed(1)} KB`);
      setText(q('home'), d.home
        ? `${d.home.lat.toFixed(6)}, ${d.home.lon.toFixed(6)}, ${d.home.alt_m.toFixed(1)} m`
        : '等待 3D 定位');
      const sent = d.sent || {};
      const ages = d.sent_age_s || {};
      const rows = Object.keys(MSG_HINT)
        .filter((k) => sent[k] !== undefined)
        .map((k) => `<div class="kv"><span title="${esc(MSG_HINT[k])}">${k}</span>
          <b>${sent[k]} 条${ages[k] !== undefined ? ` · ${ages[k]}s` : ''}</b></div>`)
        .join('');
      put(q('msgs'), rows || '<div class="hint">还没有发出消息</div>');
      put(q('err'), d.error
        ? `<div class="alert bad">${esc(d.error)}</div>`
        : (stale && running
          ? `<div class="alert warn">链路 ${d.link_age_ms == null ? '从未' : Math.round(d.link_age_ms / 1000) + 's 无'}新帧：地面站只会看到心跳（CRITICAL），姿态/位置已停发，避免显示过时的假数据。</div>`
          : ''));
      if (!q('newport').value) q('newport').value = d.port;
      if (!q('targets').value) q('targets').value = (d.extra_targets || []).join(',');
    };

    el.addEventListener('click', async (ev) => {
      const b = ev.target.closest('button[data-act]');
      if (!b) return;
      try {
        if (b.dataset.act === 'restart') {
          await ctx.api('/api/mavlink/restart', { method: 'POST' });
          toast('MAVLink 出口已重启');
        } else if (b.dataset.act === 'copy') {
          const port = (last && last.port) || 14550;
          const host = location.hostname && location.hostname !== 'localhost'
            ? location.hostname : '127.0.0.1';
          const ok = await copyText(`udp:${host}:${port}`);
          toast(ok ? `已复制 udp:${host}:${port}，粘进 QGC 的 UDP 连接即可` : '复制失败');
        } else if (b.dataset.act === 'save') {
          const body = {
            port: Number(q('newport').value) || 14550,
            targets: q('targets').value.trim(),
          };
          const d = await ctx.api('/api/mavlink/config', { method: 'POST', body });
          toast(d.ok ? '已保存并重启出口' : `保存失败：${d.error || ''}`, d.ok ? '' : 'err');
        }
      } catch (e) { toast('操作失败：' + e.message, 'err'); }
      render();
    });

    render();
    const t = setInterval(render, 2000);
    return () => clearInterval(t);
  },
};