/** @file record.js @module LinkHub/记录
 * @brief 录制地面遥测，管理板载与外部记录，按原始采样时间控制回放。
 * @frame 记录起点相对时间 @units 毫秒、字节、倍速 */
import { esc, put, setText, authHeaders, openPairDialog, openExternal, replayLabel } from '../core.js';

const basename = path => String(path || '').split(/[\\/]/).at(-1);
const bytes = n => n >= 1048576 ? (n / 1048576).toFixed(1) + ' MB' : Math.ceil(n / 1024) + ' KB';
const time = ms => {
  const total = Math.round(ms || 0);
  return `${String(Math.floor(total / 60000)).padStart(2, '0')}:${(total % 60000 / 1000).toFixed(3).padStart(6, '0')}`;
};
const date = new Intl.DateTimeFormat('zh-CN',{month:'2-digit',day:'2-digit',hour:'2-digit',minute:'2-digit',hour12:false});

export default {
  id: 'record', name: '记录与回放', group: '分析', need: 'record', w: 7, h: 3,
  mount(el, ctx) {
    el.innerHTML = `<section class="rec-studio">
      <div class="rec-bar" data-k="capture">
        <select data-k="format" aria-label="遥测录制格式">
          <option value="ulg">逐帧 ULog</option><option value="csv">快照 CSV</option><option value="tlog">原帧 tlog</option>
        </select>
        <input data-k="fn" type="text" placeholder="自动按时间命名" aria-label="录制文件名" maxlength="160">
        <button data-act="rec" class="rec-start">● 开始录制</button>
        <button data-act="stop" class="danger" hidden>停止并保存</button>
        <button data-act="board">板载日志</button>
        <button data-act="import">导入</button>
        <input type="file" data-k="up" accept=".ulg,.csv,.tlog,.bin,.log" hidden>
      </div>
      <div data-k="st" class="rec-status"></div>
      <div class="rec-player" data-k="player" hidden>
        <div class="rec-heading"><b data-k="playing"></b><span data-k="progress"></span></div>
        <input type="range" data-k="seek" aria-label="回放时间轴" min="0" max="1" step="any" value="0">
        <div class="rec-bar">
          <button data-act="prev" title="上一帧" aria-label="上一帧">Ⅰ◀</button>
          <button data-act="toggle" class="primary">暂停</button>
          <button data-act="next" title="下一帧" aria-label="下一帧">▶Ⅰ</button>
          <output data-k="clock"></output>
          <button data-act="rstop">结束回放</button>
        </div>
      </div>
      <div class="rec-bar rec-library">
        <input type="search" data-k="filter" aria-label="筛选记录" placeholder="按文件名搜索">
        <select data-k="kind" aria-label="筛选文件格式"><option value="">全部格式</option><option>ULG</option><option>CSV</option><option>TLOG</option></select>
        <span class="spacer"></span>
        <select data-k="spd" aria-label="回放倍速">
          <option value="0.25">0.25×</option><option value="0.5">0.5×</option><option value="1" selected>1× 原速</option>
          <option value="2">2×</option><option value="4">4×</option><option value="8">8×</option><option value="0">整段加载</option>
        </select>
        <button data-act="replay" class="primary">回放所选</button>
      </div>
      <div class="rec-list" data-k="rows" role="radiogroup" aria-label="记录文件">读取中…</div>
      <div class="rec-bar rec-review">
        <button data-act="quality">日志质量</button><button data-act="pi" hidden>交给天枢分析</button>
        <span class="spacer"></span><select data-k="against" aria-label="对照记录 B"></select>
        <button data-k="review" disabled>空间复盘</button>
      </div>
    </section>`;
    const q = key => el.querySelector(`[data-k="${key}"]`);
    const act = key => el.querySelector(`[data-act="${key}"]`);
    const speed = q('spd'), seek = q('seek'), status = q('st'), rows = q('rows');
    let files = [], selected = '', writing = '', rep = {}, rec = {};
    let alive = true, dragging = false, busy = false, version = 0, lastRequest = 0;
    let hilSession = null;
    const eligible = name => /\.csv$/i.test(name) && name !== writing;
    const post = (name,body={}) => ctx.api('/api/record/'+name, {method:'POST',body});
    const report = error => { if (alive) ctx.toast(error.message, 'err'); };

    function updateActions() {
      const compare = q('against'), old = compare.value;
      const choices = files.map(f=>f.name).filter(name=>eligible(name) && name !== selected);
      put(compare, '<option value="">不对比</option>' + choices.map(name =>
        `<option value="${esc(name)}">B · ${esc(name)}</option>`).join(''));
      compare.value = choices.includes(old) ? old : '';
      q('review').disabled = !eligible(selected);
      compare.disabled = !eligible(selected) || !choices.length;
      setText(q('review'), compare.value ? '双记录复盘' : '空间复盘');
      act('replay').disabled = !!hilSession || busy || !selected || !!writing;
      act('quality').disabled = !/\.ulg$/i.test(selected) || selected === writing;
      act('pi').disabled = !selected || selected === writing;
    }
    function renderFiles() {
      const search = q('filter').value.trim().toLowerCase(), kind = q('kind').value;
      const shown = files.filter(f => f.name.toLowerCase().includes(search) && (!kind || f.name.toUpperCase().endsWith('.'+kind)));
      if (!shown.some(f => f.name === selected)) selected = (shown.find(f => f.name !== writing) || shown[0])?.name || '';
      const list = shown.map(({name,size,mtime}) => {
        const safe = esc(name), active = name === writing;
        const type = name.split('.').at(-1).toUpperCase();
        const stamp = mtime ? date.format(mtime * 1000) : '';
        const info = active ? '录制中' : rep.on && name === rep.file ? replayLabel(rep) : stamp;
        return `<div class="rec-item"><label>
          <input type="radio" name="rec-pick" value="${safe}" aria-label="选择 ${safe}" ${selected === name ? 'checked' : ''}>
          <span class="rec-ext" data-ext="${esc(type)}">${esc(type)}</span>
          <span class="rec-file"><b title="${safe}">${safe}</b><small>${info} · ${bytes(size || 0)}</small></span>
          </label><button class="mini" data-play="${safe}" ${writing || hilSession ? 'disabled' : ''}>回放</button>
          ${!active && /^pilot-\d{8}-\d{6}-[a-f0-9]{16}\.csv$/.test(name) ? `<button class="mini" data-pilot="${safe}">三维</button>` : ''}
          ${active ? '' : `<a class="mini" href="/download/${encodeURIComponent(name)}" download>下载</a>`}</div>`;
      }).join('');
      put(rows, list || `<div class="hint">${files.length ? '没有匹配的记录' : '开始录制遥测，或导入已有的 ULog、CSV、tlog 文件。'}</div>`);
      updateActions();
    }
    function position(value) {
      setText(q('clock'), time(value) + ' / ' + time(rep.duration_ms));
      seek.style.setProperty('--progress', (rep.duration_ms ? value/rep.duration_ms*100 : 0) + '%');
    }
    function sync(state, playback) {
      const old = writing, current = rep.id, lastHil = hilSession;
      hilSession = ctx.state.status?.hil?.session || null;
      const changed = current !== playback.id || rep.finished !== playback.finished || rep.paused !== playback.paused;
      rec = state; rep = playback;
      writing = rec.on ? basename(rec.file) : '';
      act('pi').hidden = !ctx.state.modules.includes('agent');
      const format = q('format');
      format.querySelector('option[value=tlog]').disabled = ctx.state.status?.protocol !== 'mavlink';
      format.disabled = !!writing;
      q('fn').disabled = !!writing;
      act('stop').hidden = !writing;
      act('rec').hidden = !!writing;
      act('rec').disabled = busy || !!rep.on || !ctx.state.status?.running;
      act('stop').disabled = busy;
      act('board').disabled = !!(hilSession || writing || rep.on);
      if (hilSession && format.value === 'tlog') format.value = 'ulg';
      format.querySelector('option[value=ulg]').textContent = hilSession ? 'HIL 板时 ULog' : '逐帧 ULog';
      q('capture').hidden = !!rep.on;
      q('player').hidden = !rep.on || !rep.id;
      const saved = rec.last;
      const error = rec.error || saved?.error || rep.error;
      const missing = rep.complete === 0 ? ' · 部分记录' : '';
      const skipped = rep.skipped ? ` · ${rep.skipped} 行时标无效` : '';
      let label = hilSession ? 'HIL 原频 CSV 自动保存，可另录板时 ULog。结束仿真后可回放。' : ctx.state.status?.running ? '遥测就绪' : '离线 · 可回放本地记录';
      if (saved?.file) label = `已保存 ${basename(saved.file)} · ${saved.written} 条 · ${bytes(saved.bytes)} · 丢弃 ${saved.dropped}`;
      if (writing) label = `录制中 ${writing} · ${time(rec.seconds*1000).slice(0,-4)} · ${rec.written} 条 · ${bytes(rec.bytes)} · 丢弃 ${rec.dropped}`;
      if (rep.on) label = missing || skipped ? replayLabel(rep) + missing + skipped : '';
      status.hidden = !error && !label;
      setText(status, error || label);
      status.classList.toggle('warn', !!(error || missing || skipped || rec.dropped || saved?.dropped));
      status.classList.toggle('recording', !!writing);
      if (rep.on && rep.id && Number.isFinite(rep.index)) {
        if (current !== rep.id) dragging = false;
        setText(q('playing'),rep.file);
        setText(q('progress'), `${rep.index.toLocaleString()} / ${rep.total.toLocaleString()} 帧`);
        if (!dragging) {
          seek.max = rep.duration_ms || 1;
          seek.value = rep.position_ms;
          seek.disabled = !rep.duration_ms;
          position(rep.position_ms);
        }
        if (!busy && document.activeElement!==speed && speed.value!==String(rep.speed)) speed.value=String(rep.speed);
        setText(act('toggle'), rep.finished ? '重播' : rep.paused ? '继续' : '暂停');
        act('prev').disabled = rep.index <= 1 || busy;
        act('next').disabled = rep.finished || busy;
      }
      if (old !== writing || changed || lastHil !== hilSession) renderFiles();
      act('replay').disabled = !!hilSession || busy || !selected || !!writing;
    }
    async function refresh() {
      const token = ++version;
      try {
        const d = await ctx.api('/api/record/list');
        if (!alive || token !== version) return;
        files = (d.files || []).map(f => typeof f==='string' ? {name:f} : f);
        sync(d.state || {}, d.replay || {});
        renderFiles();
      } catch (e) { if (alive) setText(status,e.message); }
    }
    function pick(name) {
      selected = name;
      q('filter').value = q('kind').value = '';
      rows.scrollTop = 0;
    }
    async function replay(name) {
      const result = await post('replay',{file:name, speed:Number(speed.value)});
      pick(name);
      sync(rec,result);
      await refresh();
    }
    async function control(values) {
      if (!rep.id || busy) return;
      busy = true;
      try {
        const result = await post('replay_control',{id:rep.id,...values});
        if (alive) sync(rec,result);
      } catch (e) { report(e); }
      finally { busy = false; dragging = false; sync(rec,rep); }
    }
    seek.oninput = () => { dragging = true; position(Number(seek.value)); };
    seek.onchange = () => { dragging = false; control({position_ms:Number(seek.value)}); };
    seek.onpointercancel = () => { dragging = false; };
    speed.onchange = () => {
      if (!rep.on) return;
      const value = Number(speed.value);
      control({speed:value, ...(value===0 ? {paused:false} : {})});
    };
    q('filter').oninput = renderFiles;
    q('kind').onchange = renderFiles;
    q('against').onchange = updateActions;
    q('review').onclick = () => {
      if (!eligible(selected)) return;
      const args = new URLSearchParams({a:selected});
      if (q('against').value) args.set('b',q('against').value);
      openExternal(new URL('/review.html#'+args,location.href).href);
    };
    el.addEventListener('change', ev => {
      const pick = ev.target.closest('input[name=rec-pick]');
      if (pick) { selected = pick.value; updateActions(); }
    });
    el.addEventListener('click', async ev => {
      const action = ev.target.closest('[data-act]')?.dataset.act;
      const pilot = ev.target.closest('[data-pilot]')?.dataset.pilot;
      if (pilot) return openExternal(new URL('/twin.html?pilotRecord='+encodeURIComponent(pilot),location.href).href);
      const play = ev.target.closest('[data-play]');
      if ((!action && !play) || busy) return;
      if (action === 'import') return q('up').click();
      if (action === 'prev' || action === 'next') return control({step:action === 'prev' ? -1 : 1});
      if (action === 'toggle') {
        if (rep.finished) return control({position_ms:0,paused:false,speed:rep.speed || 1});
        return control({paused:!rep.paused, speed:rep.speed || 1});
      }
      busy = true;
      try {
        if (play || action === 'replay') await replay(play?.dataset.play || selected);
        if (action === 'rstop') await post('replay_stop?session_id='+encodeURIComponent(rep.id));
        if (action === 'rec') {
          const res = await post('start',{file:q('fn').value,format:q('format').value});
          pick(basename(res.file));
        }
        if (action === 'stop') {
          const res = await post('stop');
          if (res.last?.file) pick(basename(res.last.file));
          if (res.last?.error) throw new Error(res.last.error);
        }
        if (action === 'pi') {
          const {askPi} = await import('../assistant/launch.js');
          askPi('分析记录 A 的采样质量、姿态与原始输出。区分可确认的问题与需要复测的现象。',[selected],['records','analysis']);
          return;
        }
        if (action === 'quality') {
          const {openLogQuality} = await import('./log-quality.js');
          if (alive) openLogQuality(ctx,selected);
          return;
        }
        if (action === 'board') {
          const {openBoardLogs} = await import('./board-logs.js');
          if (alive) openBoardLogs(ctx,refresh,replay);
          return;
        }
        await refresh();
      } catch (e) { report(e); }
      finally { busy = false; sync(rec,rep); updateActions(); }
    });
    q('up').onchange = async () => {
      const input = q('up'), file = input.files[0];
      if (!file) return;
      const fd = new FormData();
      fd.append('file',file);
      act('import').disabled = true;
      setText(act('import'),'导入中…');
      try {
        const r = await fetch('/api/record/upload',{method:'POST',body:fd,headers:authHeaders()});
        const data = await r.json();
        if (r.status === 403 && data.need_code) openPairDialog();
        if (!r.ok || !data.ok) throw new Error(data.error || '导入失败');
        pick(data.name);
        await refresh();
        ctx.toast(data.complete===false ? '已恢复部分板载日志' : '已导入 '+data.name);
      } catch (e) { report(e); }
      finally { input.value = ''; act('import').disabled = false; setText(act('import'),'导入'); }
    };
    const off = ctx.onTick(() => {
      const state = ctx.state.status;
      if (!state || busy) return;
      const changed = !!state.record?.on !== !!rec.on || state.replay?.id !== rep.id || (state.hil?.session || null)!==hilSession;
      sync(state.record || {},state.replay || {});
      if (changed && performance.now()-lastRequest>500) { lastRequest=performance.now(); refresh(); }
    });
    refresh();
    const timer = setInterval(()=>{ if (!document.hidden && !busy) refresh(); },10000);
    return () => { alive=false; off(); clearInterval(timer); };
  },
};
