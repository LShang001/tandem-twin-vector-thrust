/**
 * @file link-diagnostic.js
 * @module LinkHub/链路诊断
 * @brief 渲染串口接收、帧解析及 UDP 分发证据。
 * @details 从前端状态快照更新诊断对话框，用户可主动查询本机绑定记录。
 *          UDP 计数以 LinkHub 发送端为准，接收端交付需单独核实。
 * @theory N/A
 * @frame N/A
 * @units 数据龄 ms，字节 B，帧率 fps。
 */
const OUTPUTS = [
  ['local', '本机地面站'], ['assistant', '本机匿名助手'], ['broadcast', '局域网广播'],
];

/**
 * @brief 合并「对话框关闭」与「超时」两个中止条件。
 * @details AbortSignal.any 需要 Chromium 116+ / Safari 17.4+，旧平板上退回手动转发。
 */
function anySignal(signal, timeoutMs) {
  if (typeof AbortSignal.any === 'function' && typeof AbortSignal.timeout === 'function') {
    return AbortSignal.any([signal, AbortSignal.timeout(timeoutMs)]);
  }
  const ctl = new AbortController();
  const timer = setTimeout(() => ctl.abort(), timeoutMs);
  signal.addEventListener('abort', () => { clearTimeout(timer); ctl.abort(); }, { once: true });
  return ctl.signal;
}

/** @brief 创建诊断对话框并返回由工作台调用的快照渲染函数。 */
export function mountLinkDiagnostic(ctx) {
  const { api, copyText, setText, num, state, hasLiveStatus, linkHealth } = ctx;
  const dialog = document.createElement('dialog');
  dialog.className = 'link-dialog';
  dialog.id = 'linkDiag';
  dialog.setAttribute('aria-labelledby', 'linkDiagTitle');
  dialog.innerHTML = '<header class="link-dialog-head"><h2 id="linkDiagTitle">链路诊断</h2>'
    + '<button class="ghost" data-act="close" aria-label="关闭链路诊断" autofocus>×</button></header>'
    + '<div class="link-dialog-body">'
    + '<div class="link-summary"><strong><span class="dot" aria-hidden="true"></span><span data-field="status" role="status"></span></strong>'
    + '<p data-field="summary"></p></div>'
    + '<div class="link-lanes">'
    + '<section class="link-lane"><h3>串口接收</h3><b data-field="serial"></b><p data-field="bytes"></p></section>'
    + '<section class="link-lane"><h3 data-field="parserTitle">帧解析</h3><b data-field="parser"></b><p data-field="frames"></p></section>'
    + '<section class="link-lane"><h3>UDP 回程</h3><b data-field="command"></b><p data-field="written"></p></section></div>'
    + '<section class="link-outputs"><h3>UDP 分发</h3>'
    + OUTPUTS.map(([key, label]) => '<div class="link-output"><b>' + label + '</b><span data-field="' + key
      + 'Port"></span><span data-field="' + key + 'Count"></span></div>').join('')
    + '<p class="hint" data-field="directed"></p>'
    + '<p class="hint">发送计数来自 LinkHub。接收端是否收到，请核对接收端的计数。</p></section>'
    + '<details data-field="lastError" hidden><summary>最近一次串口错误</summary><p data-field="errorText"></p></details>'
    + '<p class="hint link-result" data-field="check" role="status" hidden></p>'
    + '<p class="link-result" data-field="operation" role="status" hidden></p></div>'
    + '<footer class="link-dialog-actions">'
    + '<button class="primary" data-act="connection"></button>'
    + '<button class="ghost" data-act="disconnect">断开串口</button>'
    + '<button class="ghost" data-act="check">检查本机端口</button>'
    + '<button class="ghost" data-act="copy">复制匿名助手配置</button>'
    + '</footer>';
  const fields = Object.fromEntries([...dialog.querySelectorAll('[data-field]')].map((el) => [el.dataset.field, el]));
  const button = (action) => dialog.querySelector('[data-act="' + action + '"]');
  const write = (key, text) => setText(fields[key], text);
  const dot = dialog.querySelector('.dot');
  const returnFocus = document.activeElement;
  const abort = new AbortController();
  let checking = false;
  let checkedPorts = null;

  function render() {
    const live = hasLiveStatus();
    const s = live ? (state.status || {}) : {};
    const h = linkHealth();
    const u = s.udp || {};
    const running = !!s.running;
    const receiveAge = s.last_rx_age_ms;
    const decoding = running && s.mode !== 'dbg' && s.modules?.includes('monitor');
    const formatPort = (port) => port == null ? '—' : '端口 ' + port;
    const dotClass = 'dot ' + h.cls;
    if (dot.className !== dotClass) dot.className = dotClass;
    write('status', h.txt);
    write('summary', h.tip);
    write('serial', live && running && s.port ? s.port + ' @ ' + s.baud : live ? '未打开' : '—');
    write('bytes', running ? num(s.bytes_total, 0) + ' B 累计 · ' + (receiveAge == null ? '等待首批字节' : num(receiveAge, 0) + ' ms 数据龄') : '—');
    // 标题随当前串口输入协议变化：MAVLink 输入时解析的是 MAVLink 帧
    write('parserTitle', (s.protocol === 'mavlink' ? 'MAVLink' : 'AnoCom') + ' 帧解析');
    write('parser', !running ? '—' : s.mode === 'dbg' ? '调试期间暂停' : decoding ? num(s.fps, 0) + ' 帧/秒' : '纯中转');
    write('frames', decoding ? num(s.frames_total, 0) + ' 帧累计 · 校验失败 ' + num(s.bad_total, 0) : '—');
    write('command', formatPort(u.cmd));
    write('written', u.cmd == null ? '—' : num(s.cmd_written, 0) + ' 次累计写入');
    for (const [key] of OUTPUTS) {
      const counter = s.udp_tx?.[key];
      write(key + 'Port', key === 'broadcast' && live && s.udp && u.broadcast == null ? '已关闭' : formatPort(u[key]));
      write(key + 'Count', u[key] == null ? '—' : (counter?.pkts ?? 0) + ' 包 · 失败 ' + (counter?.err ?? 0));
    }
    const directed = (s.directed || []).filter(Boolean);
    fields.directed.hidden = !directed.length;
    write('directed', directed.map((ip) => {
      const counter = s.udp_tx?.['directed:' + ip];
      return ip + '（' + (counter?.pkts ?? 0) + ' 包 · 失败 ' + (counter?.err ?? 0) + '）';
    }).join('；'));
    fields.lastError.hidden = !s.last_error;
    write('errorText', s.last_error || '');
    if (checkedPorts !== null && checkedPorts !== JSON.stringify(u)) {
      checkedPorts = null;
      fields.check.hidden = true;
    }
    const connection = ctx.connection();
    setText(button('connection'), connection.action || (running ? '重新连接' : '选择串口'));
    button('connection').disabled = !live || connection.busy;
    button('disconnect').hidden = !running;
    button('disconnect').disabled = connection.busy;
    button('check').disabled = !live || !u.cmd || checking;
    button('copy').disabled = !live || !u.assistant || !u.cmd;
  }

  async function runConnection(reconnect) {
    fields.operation.hidden = true;
    const result = await ctx.doConnect(reconnect);
    if (!result || !dialog.open) return;
    fields.operation.className = 'link-result ' + (result.failed ? 'alert bad' : 'hint');
    write('operation', result.message);
    fields.operation.hidden = false;
  }

  button('close').addEventListener('click', () => dialog.close());
  button('connection').addEventListener('click', async () => {
    if (state.status?.running) await runConnection(true);
    else {
      dialog.addEventListener('close', ctx.selectPort, { once: true });
      dialog.close();
    }
  });
  button('disconnect').addEventListener('click', () => runConnection(false));
  button('copy').addEventListener('click', async () => {
    const u = state.status?.udp;
    if (!hasLiveStatus() || !u?.assistant || !u.cmd) return;
    const ok = await copyText(['绑定地址 0.0.0.0', '绑定端口 ' + u.assistant,
      '远端主机 127.0.0.1', '远端端口 ' + u.cmd, '勾「自动」'].join('\n'));
    write('check', ok ? '已复制本机匿名助手配置。' : '复制失败，请按上方端口手动配置。');
    fields.check.hidden = false;
    checkedPorts = JSON.stringify(u);
  });
  button('check').addEventListener('click', async () => {
    const u = state.status?.udp || {};
    const key = JSON.stringify(u);
    checking = true;
    write('check', '正在查询本机 UDP 端口占用…');
    fields.check.hidden = false;
    render();
    try {
      const d = await api('/api/link/doc', { signal: anySignal(abort.signal, 10000) });
      if (!hasLiveStatus() || key !== JSON.stringify(state.status?.udp || {})) {
        fields.check.hidden = true;
        return;
      }
      const ports = [...new Set(Object.values(u).filter(Boolean))];
      const bound = ports.flatMap((port) => (d.owners?.[port] || []).map((owner) => port + ' · ' + owner.name + ' (PID ' + owner.pid + ')'));
      write('check', bound.length ? '本机绑定记录 · ' + bound.join('；') : '暂无本机端口绑定记录。');
      checkedPorts = key;
    } catch (e) {
      if (!abort.signal.aborted) write('check', '端口检查未完成 · ' + e.message);
    } finally {
      checking = false;
      if (dialog.open) render();
    }
  });
  dialog.addEventListener('close', () => {
    abort.abort();
    dialog.remove();
    returnFocus?.focus();
  }, { once: true });

  document.body.append(dialog);
  render();
  dialog.showModal();
  return { dialog, render };
}
