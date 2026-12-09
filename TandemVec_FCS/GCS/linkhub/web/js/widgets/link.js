// 面板：链路状态（串口、帧率、分发端口、接入方式）
import { num, esc } from '../core.js';

export default {
  id: 'link', name: '链路状态', group: '监控', need: null, w: 3, h: 2,
  mount(el, ctx) {
    el.innerHTML = '<div data-k="body"></div>';
    const body = el.querySelector('[data-k=body]');
    const render = () => {
      const s = ctx.state.status || {};
      const u = s.udp || {};
      const rec = s.record || {};
      const rep = s.replay || {};
      body.innerHTML = `
        <div class="kv"><span>串口</span><b>${esc(s.port || '—')} @ ${esc(s.baud || '—')}</b></div>
        <div class="kv"><span>运行模式</span><b>${s.mode === 'dbg' ? 'DBG 调试' : '遥测'}</b></div>
        <div class="kv"><span>实时/平均帧率</span><b>${num(s.fps, 1)} / ${num(s.fps_avg, 1)} fps</b></div>
        <div class="kv"><span>累计帧 / 校验失败</span><b>${s.frames_total ?? '—'} / ${s.bad_total ?? '—'}</b></div>
        <div class="kv"><span>数据龄</span><b>${s.last_rx_age_ms === null || s.last_rx_age_ms === undefined ? '—' : num(s.last_rx_age_ms, 1) + ' ms'}</b></div>
        <div class="kv"><span>UDP 分发</span><b>本机 ${u.local ?? '—'} · 助手 ${u.assistant ?? '—'} · 广播 ${u.broadcast ?? '—'}</b></div>
        <div class="kv"><span>回程命令端口</span><b>${u.cmd ?? '—'}（已写 ${s.cmd_written ?? 0} 次）</b></div>
        <div class="kv"><span>记录 / 回放</span><b>${rec.on ? '录制中' : '未录制'} · ${rep.on ? '回放中' : '实时'}</b></div>
        ${s.last_error ? `<div class="alert warn" style="margin-top:8px">${esc(s.last_error)}</div>` : ''}`;
    };
    const off = ctx.onTick(render);
    render();
    return () => off();
  },
};
