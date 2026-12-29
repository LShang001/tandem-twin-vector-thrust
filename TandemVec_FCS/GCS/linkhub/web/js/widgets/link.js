/**
 * @file link.js
 * @module LinkHub/链路状态面板
 * @brief 显示当前协议、串口状态和各路 UDP 信息。
 * @details 骨架复用，更新文本和必要的错误提示。
 * @frame N/A
 * @units 帧率 fps、数据龄 ms。
 */
// 面板：链路状态（串口、帧率、分发端口、接入方式）
// 骨架只建一次，tick 只写变化节点的文字：10Hz 整块重建 innerHTML 会闪屏、
// 打断框选、重置面板内滚动，是"页面一直在刷新"观感的来源之一。
import { replayLabel, num, esc, setText, put, copyText, toast, hasLiveStatus, setStale } from '../core.js';

const ROWS = [
  ['port', '串口'], ['mode', '运行模式'], ['state', '链路状态'],
  ['fps', '实时/平均帧率'],
  ['frames', '累计帧 / 校验失败'], ['age', '数据龄'], ['udp', 'UDP 分发'],
  ['tx', '各路发送 pkt'], ['cmd', '回程命令端口'], ['rec', '记录 / 回放'],
];

export default {
  id: 'link', name: '链路状态', group: '监控', need: null, w: 3, h: 2,
  mount(el, ctx) {
    el.innerHTML = '<div class="kv-grid compact">'
      + ROWS.map(([k, label]) =>
        `<div class="kv"><span>${label}</span><b data-k="${k}">—</b></div>`).join('')
      + '</div>'
      + '<div data-k="err"></div>'
      + '<div data-k="copy" style="margin-top:6px"></div>';
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const render = () => {
      // 与服务断开或快照停发时，下方数值是最后一拍的旧值：整块置灰并标「数据过期」
      setStale(el, !hasLiveStatus());
      const s = ctx.state.status || {};
      const u = s.udp || {};
      const rec = s.record || {};
      const rep = s.replay || {};
      setText(q('port'), `${s.port || '—'} @ ${s.baud || '—'}`);
      setText(q('mode'), s.mode === 'dbg' ? 'DBG 调试' : s.protocol === 'mavlink' ? 'MAVLink 遥测' : 'AnoCom 遥测');
      setText(q('state'), `${{ ok: '正常', stalled: '停滞', reconnecting: '重连中', down: '未连' }[s.link_state] || '—'}${s.reconnects ? ` · 重连${s.reconnects}次` : ''}`);
      setText(q('fps'), `${num(s.fps, 1)} / ${num(s.fps_avg, 1)} fps`);
      setText(q('frames'), `${s.frames_total ?? '—'} / ${s.bad_total ?? '—'}`);
      setText(q('age'), s.last_rx_age_ms == null ? '—' : num(s.last_rx_age_ms, 1) + ' ms');
      setText(q('udp'), `本机 ${u.local ?? '—'} · 助手 ${u.assistant ?? '—'} · 广播 ${u.broadcast ?? '—'}`);
      const tx = s.udp_tx || {};
      setText(q('tx'), Object.entries(tx).map(([k, v]) =>
        `${k.replace('directed:', '定向')} ${v.pkts}`).join(' · ') || '—');
      setText(q('cmd'), `${u.cmd ?? '—'}（已写 ${s.cmd_written ?? 0} 次）`);
      setText(q('rec'), `${rec.on ? '录制中' : '未录制'} · ${rep.on ? replayLabel(rep) : '实时'}`);
      put(q('err'), s.last_error
        ? `<div class="alert warn" style="margin-top:8px">${esc(s.last_error)}</div>` : '');
      // 匿名助手接入一键复制：端口顺延后不用手抄，照抄即对
      const bind = u.assistant ?? '—';
      const remote = u.cmd != null ? `127.0.0.1:${u.cmd}` : '—';
      put(q('copy'), `
        <div class="copy-row tight"><span>助手绑定端口</span><b>${esc(bind)}</b>
          <button class="mini" data-copy="bind">复制</button></div>
        <div class="copy-row tight"><span>助手远端</span><b>${esc(remote)}</b>
          <button class="mini" data-copy="remote">复制</button></div>
        <div class="copy-row tight"><span>整段配置（勾自动）</span><b>0.0.0.0 / ${esc(bind)} / ${esc(remote)}</b>
          <button class="mini" data-copy="all">复制</button></div>`);
    };
    // 复制按钮委托在容器上：put 重建按钮节点后监听仍在
    el.addEventListener('click', async (ev) => {
      const b = ev.target.closest('button[data-copy]');
      if (!b) return;
      const u = (ctx.state.status || {}).udp || {};
      const bind = String(u.assistant ?? '');
      const remote = u.cmd != null ? `127.0.0.1:${u.cmd}` : '';
      const text = b.dataset.copy === 'bind' ? bind
        : b.dataset.copy === 'remote' ? remote
        : `绑定地址 0.0.0.0\n绑定端口 ${bind}\n远端主机 127.0.0.1\n远端端口 ${u.cmd ?? ''}\n勾「自动」`;
      if (!bind && b.dataset.copy !== 'remote') { toast('端口未就绪', 'err'); return; }
      const ok = await copyText(text);
      toast(ok ? '已复制，去匿名助手粘贴' : '复制失败，请手动框选', ok ? '' : 'err');
    });
    const off = ctx.onTick(render);
    // 链路可用性变化时 tick 可能已经停了，单独订阅才能及时置灰
    window.addEventListener('linkavailability', render);
    render();
    return () => { off(); window.removeEventListener('linkavailability', render); };
  },
};
