/** @file wiring.js @module LinkHub/系统
 * @brief 展示外部接入方式。 @details 汇总地面站、局域网和接口连接信息。
 * @frame N/A @units N/A */
import { copyText, esc, put, setText, toast } from '../core.js';

export default {
  id: 'wiring', name: '外部接入方式', group: '系统', need: null, w: 6, h: 2,
  mount(el, ctx) {
    el.innerHTML = `<section class="wiring-mav" aria-label="MAVLink UDP">
      <div class="wiring-heading"><strong>MAVLink UDP</strong><span data-mav-state class="hint">读取中…</span></div>
      <div data-mav-details></div>
    </section><div data-wiring></div>`;
    const links = el.querySelector('[data-wiring]');
    const mavState = el.querySelector('[data-mav-state]');
    const mavDetails = el.querySelector('[data-mav-details]');
    let disposed = false;
    let timer = 0;

    const endpoint = (label, address) => `<div class="wiring-endpoint">
      <span>${label}</span><code>${esc(address)}</code>
      <button class="mini" data-copy-endpoint="${esc(address)}" aria-label="复制 ${esc(address)}">复制</button>
    </div>`;

    const refreshMavlink = async () => {
      let data;
      try { data = await ctx.api('/api/mavlink'); }
      catch (e) { /* 请求失败时清掉上次显示的连接地址 */ }
      if (disposed) return;
      if (!data) {
        setText(mavState, '读取失败');
        put(mavDetails, '<p class="hint">服务恢复后自动刷新。</p>');
      } else if (!data.running) {
        setText(mavState, data.enabled ? '出口未运行' : '未启用');
        put(mavDetails, `<p class="hint">${data.enabled
          ? `配置端口 ${esc(data.port)}。请在「MAVLink 出口」面板查看状态或重启。`
          : '在「功能模块」中开启 MAVLink 输出后显示接入地址。'}</p>`);
      } else {
        setText(mavState, `监听端口 ${data.port}`);
        const lan = (data.lan_ips || []).map((ip) => endpoint('局域网目标', `${ip}:${data.port}`)).join('');
        put(mavDetails, `
          ${endpoint('本机目标', `127.0.0.1:${data.port}`)}
          ${lan || '<p class="hint">未检测到局域网 IPv4 地址。</p>'}
          <p class="hint">QGroundControl 在通信链路中添加 UDP，将上方地址填入远端主机。LinkHub 收到客户端的 UDP 数据包后，向该客户端回发遥测。仅监听的客户端可在「MAVLink 出口」里配置固定目标。</p>`);
      }
      timer = setTimeout(refreshMavlink, 2000);
    };
    const copy = async (ev) => {
      const button = ev.target.closest('button[data-copy-endpoint]');
      if (!button) return;
      const address = button.dataset.copyEndpoint;
      const ok = await copyText(address);
      toast(ok ? `已复制 ${address}` : '复制失败', ok ? '' : 'err');
    };
    const render = () => {
      const s = ctx.state.status || {};
      const u = s.udp || {};
      const urls = s.urls || [];
      put(links, `
        <div class="kv"><span>本机 GCS</span><b>${u.local && u.cmd ? `udp:${u.local}@127.0.0.1:${u.cmd}` : '—'}</b></div>
        <div class="kv"><span>本机匿名助手</span><b>${u.assistant && u.cmd ? `监听 ${u.assistant} → 目标 127.0.0.1:${u.cmd}` : '—'}</b></div>
        <div class="kv"><span>局域网匿名助手</span><b>${u.broadcast && u.cmd ? `监听 ${u.broadcast} → 目标 本机IP:${u.cmd}` : '—'}</b></div>
        <div class="kv"><span>原始帧广播</span><b>${u.broadcast ? `255.255.255.255:${u.broadcast}` : '—'}</b></div>
        <div class="kv"><span>HTTP API</span><b>${esc(location.origin)}/api/status</b></div>
        <div class="kv"><span>能力清单</span><b>${esc(location.origin)}/api/caps</b></div>
        <div class="kv"><span>WebSocket</span><b>${esc(location.origin.replace('http', 'ws'))}/ws</b></div>
        <div class="kv"><span>Web 局域网访问</span><b>${esc(urls.filter((x) => !x.includes('127.0.0.1')).join('  ')) || (s.urls ? '（服务只监听本机）' : '—')}</b></div>`);
    };
    const off = ctx.onTick(render);
    el.addEventListener('click', copy);
    render();
    refreshMavlink();
    return () => {
      disposed = true;
      clearTimeout(timer);
      el.removeEventListener('click', copy);
      off();
    };
  },
};
