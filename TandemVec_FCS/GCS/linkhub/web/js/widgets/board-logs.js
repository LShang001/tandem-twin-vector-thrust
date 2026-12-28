/** @file board-logs.js @module LinkHub/记录
 * @brief 读取架次并导出标准日志。 @details 仅显式点击后短时占用 DBG，退出后可离线回放。
 * @frame N/A @units 页、设备启动后秒数 */
export function openBoardLogs(ctx, refresh, replay) {
  const dialog = document.createElement('dialog');
  dialog.className = 'confirm-dialog';
  dialog.style.width = 'min(510px, calc(100% - 24px))';
  dialog.setAttribute('aria-label', '板载日志');
  dialog.innerHTML = `<div class="confirm-card" style="grid-template-columns:minmax(0,1fr)">
    <h2>板载日志</h2>
    <p>仅限断动力、上锁的地面操作。请先停止录制和回放，退出调试模式。读取会暂停遥测和转发，旧固件还会阻塞飞控调度。</p>
    <p>直连 USB 调试口时手选 4000000 波特率。该口平时没有遥测帧，仍可读取日志。</p>
    <div class="toolbar"><button class="primary" data-index>读取架次</button>
      <select aria-label="文件格式" data-format><option value="ulg">ULog (.ulg)</option><option value="csv">CSV (.csv)</option></select>
    </div>
    <select aria-label="选择架次" style="min-width:0;width:100%" data-list disabled><option>尚未读取</option></select>
    <progress hidden style="width:100%"></progress>
    <p role="status">选择架次后，文件将保存到 LinkHub 的记录列表。</p>
    <div class="toolbar" data-result></div>
    <div class="confirm-actions">
      <button class="ghost" data-close>关闭</button>
      <button class="primary" data-get disabled>下载到记录列表</button>
    </div></div>`;
  const q = selector => dialog.querySelector(selector);
  const list = q('[data-list]'), index = q('[data-index]'), get = q('[data-get]');
  const format = q('[data-format]'), close = q('[data-close]'), progress = q('progress');
  const status = q('[role=status]'), result = q('[data-result]');
  let flights = [], busy = false, timer, polling = false;
  function lock(active) {
    busy = active;
    index.disabled = format.disabled = active;
    get.disabled = list.disabled = active || !flights.length;
    close.textContent = active ? '取消读取' : '关闭';
    progress.hidden = !active;
    progress.removeAttribute('value');
  }
  async function poll() {
    if (polling) return;
    polling = true;
    try {
      const p = await ctx.api('/api/flash/progress');
      if (busy && p.phase === 'download') {
        status.textContent = '正在读取 · ' + p.pages + ' 页，所选块最多 ' + p.limit + ' 页';
        progress.max = p.limit;
        progress.value = p.pages;
      } else if (busy && p.phase === 'decode') status.textContent = '已退出调试模式，正在校验并转换…';
    } catch { /* 主请求负责显示失败原因。 */ }
    finally { polling = false; }
  }
  async function run(readIndex) {
    if (busy) return;
    lock(true);
    result.replaceChildren();
    status.textContent = '正在核对上锁状态和板载索引…';
    timer = setInterval(poll, 500);
    try {
      if (readIndex) {
        flights = [];
        list.replaceChildren(new Option('尚未读取'));
        const data = await ctx.api('/api/flash/flights', { method:'POST' });
        flights = data.flights;
        list.replaceChildren(...flights.map((f,i) => new Option(
          '#' + f.flight + ' · 开机后 ' + (f.start_ms/1000).toFixed(1) + ' s · ' + f.blocks + ' 块', i)));
        status.textContent = flights.length ? '共 ' + flights.length + ' 个架次，最新在前。下载时检查缺帧和结束标记。' : '没有可读取的板载架次。';
      } else {
        const {flight, generation, start_ms} = flights[list.selectedIndex];
        const data = await ctx.api('/api/flash/download', { method:'POST', body:{flight, generation, start_ms, format:format.value} });
        status.textContent = (data.complete ? '完整' : '部分记录 · 缺帧或未收尾') + ' · ' + data.rows + ' 帧 · ' + data.pages + ' 页'
          + (data.raw_pwm ? ' · 含 5 路 PWM' : ' · 旧日志无原始 PWM');
        const link = document.createElement('a');
        link.className = 'mini';
        link.href = '/download/' + encodeURIComponent(data.name);
        link.download = data.name;
        link.textContent = '另存 ' + format.value.toUpperCase();
        result.append(link);
        if (replay) {
          const play = document.createElement('button');
          play.textContent = '回放此架次';
          play.onclick = async () => {
            try { await replay(data.name); dialog.close(); }
            catch (e) { status.textContent = e.message; }
          };
          result.append(play);
        }
        refresh?.();
      }
    } catch (e) { status.textContent = e.message; }
    finally { clearInterval(timer); lock(false); }
  }
  index.onclick = () => run(true);
  get.onclick = () => run(false);
  close.onclick = async () => {
    if (!busy) { dialog.close(); return; }
    try { await ctx.api('/api/flash/cancel', { method:'POST' }); }
    catch (e) { status.textContent = e.message; }
  };
  dialog.oncancel = e => { if (busy) { e.preventDefault(); close.click(); } };
  dialog.onclose = () => { clearInterval(timer); dialog.remove(); };
  document.body.append(dialog);
  dialog.showModal();
}
