/** @file packets.js @module LinkHub/原始数据包
 * @brief 分组检查接收帧，关联字段与原始字节，跨包固定数值和波形。
 * @details 冻结仅暂停当前页面显示，清空按服务端接收代号处理。
 * @frame 源协议 @units B、Hz、ms */
import { copyText, esc, openWidget, put, setText, toast } from '../core.js';
import { subscribe, pins, has, toggle, numeric, renderPins, clearPackets, fmt, stale, tag } from '../packet-panel.js';

const sources = {anocom:'AnoCom', mavlink:'MAVLink', replay:'日志回放', 'hil-auto':'自动 HIL', 'hil-pilot':'遥控 HIL'};
const labels = {roll:'滚转',pitch:'俯仰',heading:'航向',alt_fu:'融合高度',alt_bar:'气压高度',alt_add:'附加高度',
  bat_voltage:'电池电压',bat_current:'电池电流',flight_mode:'飞行模式',unlocked:'解锁标志',alt_sta:'高度状态',
  vel_n:'北向速度',vel_e:'东向速度',vel_up:'上升速度',gps_sats:'卫星数',gps_fix:'定位类型',temp:'温度',
  ctrl_thr:'油门',acc_x:'加速度 X',acc_y:'加速度 Y',acc_z:'加速度 Z',gyro_x:'角速度 X',gyro_y:'角速度 Y',gyro_z:'角速度 Z'};
const matches = (f,q) => [f.name,labels[f.name],f.type,f.unit].join(' ').toLowerCase().includes(q);
const sort = (a,b) => a.key.localeCompare(b.key,'en',{numeric:true});

export function render(container) {
  container.innerHTML = `<section class="pk-page">
    <div class="pk-top"><div><h2>原始数据包</h2><span class="pk-source"></span></div>
    <div class="pk-actions"><button class="ghost" data-op="pause" aria-pressed="false">冻结画面</button>
    <button class="ghost" data-op="clear" title="所有窗口共享此接收缓存。保留字段选择、波形工作台历史和录制文件。" disabled>清空接收缓存</button></div></div>
    <div class="pk-metrics">${['包分组','累计接收','接收速率','异常计数'].map((s,i)=>`<div>${s} <b>—</b> <small>${['组','帧','Hz','次'][i]}</small></div>`).join('')}</div>
    <div class="pk-notice" role="status" hidden></div>
    <div class="pk-pinned" hidden><div class="pk-tools"><strong>数值监控</strong><button data-op="values" class="mini">在工作台查看 ↗</button></div><div class="pk-values"></div></div>
    <div class="pk-pinned" hidden><div class="pk-tools"><strong>波形对照 · 10 秒</strong><button data-op="waves" class="mini">在工作台查看 ↗</button></div><div class="pk-waves"></div></div>
    <div class="pk-grid"><section class="pk-box pk-browser"><div class="pk-search"><input type="search" placeholder="搜索包 ID、字段、类型或单位" aria-label="搜索数据包">
    <div><select aria-label="按分组过滤"></select><select aria-label="数据包排序"><option value="code">按包 ID</option><option value="hz">按刷新率</option><option value="count">按帧数</option></select></div></div>
    <div class="pk-list"></div></section>
    <section class="pk-box pk-detail"><div class="pk-empty">等待接收遥测数据</div><div class="pk-body" hidden>
    <div class="pk-title"><h3></h3><span></span></div><div class="pk-meta"></div>
    <div class="pk-scroll"><table><thead><tr><th>偏移</th><th>字段</th><th>类型</th><th>原始值</th><th>工程值</th><th>监控</th></tr></thead><tbody></tbody></table></div>
    <div class="pk-wire"><div class="pk-tools"><strong>原始帧 · HEX</strong><button class="mini" data-op="copy">复制原帧</button></div>
    <div class="pk-bytes"></div><div class="pk-legend"><span>帧头</span><span>载荷</span><span>校验 / 签名</span></div></div>
    <div class="pk-note"></div></div></section></div>
    <div class="pk-foot">刷新率按最近 2 秒接收帧统计。异常计数按接收解析器统计，未通过校验的内容不参与字段解码。冻结只暂停画面。</div>
    </section>`;
  const page=container.firstElementChild, $=s=>page.querySelector(s), input=$('input');
  const [filter, order]=page.querySelectorAll('select');
  const list=$('.pk-list'), body=$('tbody'), wire=$('.pk-wire'), bytes=$('.pk-bytes');
  const pause=$('[data-op=pause]'), clear=$('[data-op=clear]');
  let current, pending, selected, packet, frozen=false, clearing=false, highlight=-1;
  function detail(p, q) {
    if (p?.key !== packet?.key) { highlight=-1; $('.pk-scroll').scrollTop=0; }
    packet=p;
    $('.pk-body').hidden=!p;
    $('.pk-detail .pk-empty').hidden=!!p;
    if (!p) {
      put(body,''); put(bytes,'');
      setText($('.pk-detail .pk-empty'),current.packets.length ? '没有匹配的数据包' : '连接遥测或开始回放后，这里将显示字段和读数');
      return;
    }
    setText($('.pk-title h3'),p.code+'  '+p.name);
    const status=$('.pk-title span'); status.classList.toggle('old',stale(current,p));
    setText(status,p.hz+' Hz  ·  '+tag(current,p));
    setText($('.pk-meta'),[p.protocol,p.route,p.size!=null?`整帧 ${p.size} B  /  载荷 ${p.payload} B`:'',p.fields.length+' 字段',p.count.toLocaleString()+' 帧'].filter(Boolean).join('   ·   '));
    put(body,p.fields.map((f,i)=>`<tr data-field="${i}"><td>${f.offset==null?'—':'+'+f.offset}</td>
      <td><strong>${esc(f.name)}</strong><small>${esc(Object.hasOwn(labels,f.name)?labels[f.name]:'')}</small><i>${f.offset==null?'':'+'+f.offset+' · '}${esc(f.type)}</i></td><td>${esc(f.type)}</td><td></td><td></td>
      <td><div><button class="mini" data-pin="values" title="固定数值">数值</button>${numeric(f)?'<button class="mini" data-pin="waves" title="对照波形">波形</button>':''}</div></td></tr>`).join('') || '<tr><td colspan="6">此帧无载荷</td></tr>');
    p.fields.forEach((f,i)=>{
      const tr=body.rows[i]; tr.classList.toggle('match',!!q && matches(f,q));
      setText(tr.cells[3],p.hex?String(f.raw):'—');
      setText(tr.cells[4],fmt(f.value,f.unit)+' '+f.unit);
      tr.cells[4].title=f.value==null?'无有效值':String(f.value);
      for (const btn of tr.querySelectorAll('button')) btn.setAttribute('aria-pressed',String(has(btn.dataset.pin,p.key,f.name)));
    });
    wire.hidden=!p.hex;
    if (!p.hex) put(bytes,'');
    if (p.hex) {
      const hex=p.hex.split(' ');
      put(bytes,hex.map((_,i)=>`<span class="${i<p.head?'head':i>=p.head+p.payload?'tail':''}"></span>`).join(''));
      hex.forEach((x,i)=>setText(bytes.children[i],x));
    }
    setText($('.pk-note'),!p.hex?'当前来源仅提供已解码数据，未保留原始字节。':
      '小端序 · 偏移从载荷 +0 起算。点选字段高亮对应字节。' + (p.protocol==='MAVLink 2'?' 省略的尾零仅在解码时补齐。':'') +
      (p.fields.some(f=>f.name.startsWith('byte['))?' 未定义部分按字节展示。':''));
    mark();
  }
  function mark() {
    const f=packet?.fields[highlight];
    for (const row of body.rows) row.classList.toggle('picked',!!f && row.rowIndex===highlight+1);
    if (packet?.hex) Array.from(bytes.children).forEach((el,i)=>el.classList.toggle('picked',!!f && i>=packet.head+f.offset && i<packet.head+f.offset+f.width));
  }
  function draw() {
    if (!current) return;
    const d=current, all=d.packets, q=input.value.trim().toLowerCase();
    const src=sources[d.source] || d.source || '等待接收';
    setText($('.pk-source'), [src,d.port,frozen?'画面已冻结':d.paused?'回放停驻':d.mode==='dbg'?'调试中':!d.running?'未连接':all.some(p=>!stale(d,p))?'接收中':'等待数据'].filter(Boolean).join('  /  '));
    const rate=d.rate ?? 0;
    page.querySelectorAll('.pk-metrics b').forEach((b,i)=>setText(b,[all.length,d.total,rate,d.bad][i]?.toLocaleString() ?? '—'));
    clear.disabled=clearing || !d.generation;
    const note=d.error || (d.evicted?`已淘汰 ${d.evicted} 个较早分组，仅保留最近 512 组。`:'');
    $('.pk-notice').hidden=!note;setText($('.pk-notice'),note);
    for(const k of ['values','waves']) {
      const root=$('.pk-'+k); root.parentElement.hidden=!pins[k].length; renderPins(root,k,d);
    }
    const group=filter.value;
    const groups=[...new Set(all.map(p=>p.group))].sort();
    put(filter,'<option value="">全部分组</option>'+groups.map(g=>`<option>${esc(g)}</option>`).join(''));
    if (groups.includes(group)) filter.value=group;
    const items=all.filter(p=>(!filter.value||p.group===filter.value) && (!q ||
      [p.name,p.code,p.route,p.group,p.protocol].join(' ').toLowerCase().includes(q)||p.fields.some(f=>matches(f,q))));
    items.sort(order.value==='code'?sort:(a,b)=>b[order.value]-a[order.value]||sort(a,b));
    if(!items.some(p=>p.key===selected)) selected=items[0]?.key;
    put(list,items.map(p=>`<button data-key="${esc(p.key)}"><code>${esc(p.code)}</code><span>${esc(p.name)}<small>${esc(p.group+' · '+p.route)}</small></span><span><b></b><small></small></span></button>`).join('') || '<div class="pk-empty">'+(all.length?'无匹配结果':'暂无接收记录')+'</div>');
    items.forEach((p,i)=>{
      const b=list.children[i];b.setAttribute('aria-current',String(p.key===selected));b.classList.toggle('old',stale(d,p));
      setText(b.querySelector('b'),p.hz+' Hz');setText(b.lastElementChild.lastElementChild,p.count.toLocaleString()+' 帧');
    });
    detail(items.find(p=>p.key===selected),q);
  }
  input.oninput=filter.onchange=order.onchange=draw;
  page.onclick=async e=>{
    const btn=e.target.closest('button'), row=e.target.closest('tr[data-field]');
    if (row && packet) {
      highlight=Number(row.dataset.field);mark();
      if(btn?.dataset.pin) toggle(btn.dataset.pin,packet.key,packet.fields[highlight].name);
      return;
    }
    if(!btn) return;
    const {key,op}=btn.dataset;
    if(key) { selected=key;draw();return; }
    if(op==='pause') {
      frozen=!frozen; pause.setAttribute('aria-pressed',String(frozen));setText(pause,frozen?'恢复刷新':'冻结画面');
      if(!frozen) current=pending;
      draw();
    } else if(op==='copy' && packet) toast(await copyText(packet.hex)?'原帧已复制':'复制失败，请手动选择');
    else if(op==='values'||op==='waves') openWidget('telemetry','packet-'+op);
    else if(op==='clear' && current?.generation) {
      clearing=true;clear.disabled=true;
      try { await clearPackets(current.generation);toast('接收缓存已清空，字段选择已保留'); }
      catch(err){toast(err.message,'bad');} finally {clearing=false;draw();}
    }
  };
  return subscribe(d=>{
    pending=d;
    if (!current || current.generation!==d.generation) {
      selected=undefined; highlight=-1;
      if (frozen && d.generation) {
        frozen=false; pause.setAttribute('aria-pressed','false');setText(pause,'冻结画面');
      }
    }
    if (!frozen || !current || !d.generation || d.error) current=d;
    draw();
  });
}
