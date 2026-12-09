// 面板：链路状态（串口、帧率、分发端口、接入方式）
// 骨架只建一次，tick 只写变化节点的文字：10Hz 整块重建 innerHTML 会闪屏、
// 打断框选、重置面板内滚动，是"页面一直在刷新"观感的来源之一。
import { num, esc, setText, put } from '../core.js';

const ROWS = [
  ['port', '串口'], ['mode', '运行模式'], ['fps', '实时/平均帧率'],
  ['frames', '累计帧 / 校验失败'], ['age', '数据龄'], ['udp', 'UDP 分发'],
  ['cmd', '回程命令端口'], ['rec', '记录 / 回放'],
];

export default {
  id: 'link', name: '链路状态', group: '监控', need: null, w: 3, h: 2,
  mount(el, ctx) {
    el.innerHTML = ROWS.map(([k, label]) =>
      `<div class="kv"><span>${label}</span><b data-k="${k}">—</b></div>`).join('')
      + '<div data-k="err"></div>';
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const render = () => {
      const s = ctx.state.status || {};
      const u = s.udp || {};
      const rec = s.record || {};
      const rep = s.replay || {};
      setText(q('port'), `${s.port || '—'} @ ${s.baud || '—'}`);
      setText(q('mode'), s.mode === 'dbg' ? 'DBG 调试' : '遥测');
      setText(q('fps'), `${num(s.fps, 1)} / ${num(s.fps_avg, 1)} fps`);
      setText(q('frames'), `${s.frames_total ?? '—'} / ${s.bad_total ?? '—'}`);
      setText(q('age'), s.last_rx_age_ms == null ? '—' : num(s.last_rx_age_ms, 1) + ' ms');
      setText(q('udp'), `本机 ${u.local ?? '—'} · 助手 ${u.assistant ?? '—'} · 广播 ${u.broadcast ?? '—'}`);
      setText(q('cmd'), `${u.cmd ?? '—'}（已写 ${s.cmd_written ?? 0} 次）`);
      setText(q('rec'), `${rec.on ? '录制中' : '未录制'} · ${rep.on ? '回放中' : '实时'}`);
      put(q('err'), s.last_error
        ? `<div class="alert warn" style="margin-top:8px">${esc(s.last_error)}</div>` : '');
    };
    const off = ctx.onTick(render);
    render();
    return () => off();
  },
};
