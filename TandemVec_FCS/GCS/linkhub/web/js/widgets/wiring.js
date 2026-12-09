// 面板：外部接入方式（本机 GCS / 匿名助手 / 局域网 / API 的接线说明）
import { esc } from '../core.js';

export default {
  id: 'wiring', name: '外部接入方式', group: '系统', need: null, w: 6, h: 2,
  mount(el, ctx) {
    const render = () => {
      const s = ctx.state.status || {};
      const u = s.udp || {};
      const urls = s.urls || [];
      el.innerHTML = `
        <div class="kv"><span>本机 GCS</span><b>udp:${u.local}@127.0.0.1:${u.cmd}</b></div>
        <div class="kv"><span>本机匿名助手</span><b>监听 ${u.assistant} → 目标 127.0.0.1:${u.cmd}</b></div>
        <div class="kv"><span>局域网匿名助手</span><b>监听 ${u.broadcast} → 目标 本机IP:${u.cmd}</b></div>
        <div class="kv"><span>原始帧广播</span><b>255.255.255.255:${u.broadcast}</b></div>
        <div class="kv"><span>HTTP API</span><b>${esc(location.origin)}/api/status</b></div>
        <div class="kv"><span>能力清单</span><b>${esc(location.origin)}/api/caps</b></div>
        <div class="kv"><span>WebSocket</span><b>${esc(location.origin.replace('http', 'ws'))}/ws</b></div>
        <div class="kv"><span>局域网访问</span><b>${esc(urls.filter((x) => !x.includes('127.0.0.1')).join('  ')) || '（服务只监听本机）'}</b></div>`;
    };
    const off = ctx.onTick(render);
    render();
    return () => off();
  },
};
