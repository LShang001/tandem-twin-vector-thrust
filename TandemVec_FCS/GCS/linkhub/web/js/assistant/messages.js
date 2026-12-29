/** @file messages.js @module LinkHub/天枢 对话展示
 * @brief 可核验的工具卡、波形和纯文本对话导出。
 * @details 只解析受限的行内强调，所有供应商文本和文件内容均先转义。
 * @frame 同数据源 @units 时间 s、幅值随字段 */
import {esc,copyText,showView,openWidget,toast,VIEWS,state} from '../core.js';

const inline=s=>esc(s).replace(/\u0060([^\u0060\n]+)\u0060/g,'<code>$1</code>').replace(/\*\*([^*\n]+)\*\*/g,'<strong>$1</strong>');
// Markdown 表格与代码围栏都只产生本地节点，不执行 HTML 或加载远端资源。
function format(s){
  const lines=s.split('\n'),out=[];
  const cells=line=>line.trim().replace(/^\||\|$/g,'').split('|').map(x=>inline(x.trim()));
  const fence=String.fromCharCode(96).repeat(3);
  for(let i=0;i<lines.length;i++){
    const line=lines[i];
    if(line.trimStart().startsWith(fence)){
      const block=[];while(++i<lines.length&&!lines[i].trimStart().startsWith(fence))block.push(lines[i]);
      out.push('<pre>'+esc(block.join('\n'))+'</pre>');continue;
    }
    if(line.includes('|')&&lines[i+1]?.includes('|')&&/^\s*\|?\s*:?-{3,}:?[\s:|-]*$/.test(lines[i+1])){
      const head=cells(line),rows=[];i++;
      while(lines[i+1]?.includes('|'))rows.push(cells(lines[++i]));
      out.push('<div class="pi-md-table"><table><thead><tr>'+head.map(x=>'<th>'+x+'</th>').join('')+'</tr></thead><tbody>'
        +rows.map(r=>'<tr>'+r.map(x=>'<td>'+x+'</td>').join('')+'</tr>').join('')+'</tbody></table></div>');
    }else if(/^#{1,4} /.test(line))out.push('<b class="pi-subhead">'+inline(line.replace(/^#+ /,''))+'</b>');
    else out.push(inline(line.replace(/^[-*] /,'• ')));
  }
  return out.join('\n');
}
const pretty=n=>Number.isFinite(n)?Number(n.toPrecision(5)).toString():'—';

function trace({name,points,n}) {
  if (!points?.length) return '';
  const y=points.map(p=>p[1]),lo=Math.min(...y),hi=Math.max(...y);
  const start=points[0][0],span=points.at(-1)[0]-start;
  const path=points.map(([t,v])=>[1+518*(t-start)/(span||1),hi===lo?28:53-50*(v-lo)/(hi-lo)].join(',')).join(' ');
  return `<figure><figcaption><span>${esc(name)}</span><span>${pretty(lo)} ~ ${pretty(hi)} · ${n} 点</span></figcaption>
    <svg viewBox="0 0 520 56" preserveAspectRatio="none" aria-label="${esc(name)} 趋势" role="img">
      <path d="M0 28 H520 M130 0V56 M260 0V56 M390 0V56" stroke="var(--line-2)" fill="none"/>
      <polyline points="${path}" vector-effect="non-scaling-stroke" fill="none" stroke="var(--cyan)" stroke-width="1.5"/></svg>
    <div class="pi-trace-axis"><span>${pretty(start)}</span><span>${pretty(points.at(-1)[0])} ${name.endsWith(' / Hz')?'Hz':'s'}</span></div></figure>`;
}

export function addMessage(el,m,repeat) {
  const item=document.createElement('article');
  item.className='pi-message pi-'+m.role;
  if(m.role==='tool'){
    const r=m.result||{};
    const dest=r.view||({log_quality:'record',parameter_catalog:'params',spectrum:'analysis',step_response:'analysis',
      channel_stats:'telemetry',telemetry:'overview',diagnostics:'diag',flight_diagnostic:'diag',calibration:'calib',
      calibration_step:'calib',read_parameter:'params',read_parameters:'params',change_parameter:'params',
      parameter_snapshot:'params',save_parameters_flash:'params',restore_parameters:'params',
      board_log:'record',board_log_progress:'record',recording:'record',playback:'record',
      compare_spectra:'analysis',spectrogram_summary:'analysis',mavlink_status:'settings',restart_mavlink:'settings'})[m.tool];
    const view=VIEWS.find(v=>v.id===dest&&(!v.need||state.modules.includes(v.need)));
    const where=r.source||m.args?.source||'';
    item.innerHTML=`<div class="pi-tool-top"><i class="pi-dot ${m.error?'bad':''}"></i><b>${esc(m.text)}</b>
      <small>${esc(where)} · ${m.duration.toFixed(2)} s</small>${view?`<button class="mini">${esc(view.name)} ↗</button>`:''}</div>
      ${m.error?`<p class="pi-fail">${esc(m.error)}</p>`:''}
      ${(m.plots||[]).map(trace).join('')}
      <details><summary>${esc(m.tool)} · 查看参数与结果</summary><pre>${esc(JSON.stringify({args:m.args,result:m.result,error:m.error},null,2))}</pre></details>`;
    if(view)item.querySelector('button').onclick=()=>{
      const wid=r.widget || (r.action==='open_widget'?r.widget:'');
      if(wid)openWidget(view.id,wid);else showView(view.id);
    };
  } else if(m.role==='notice') item.textContent=m.text;
  else {
    const who=m.role==='user'?'你':'天枢';
    item.innerHTML=`<header><b>${who}</b><small>${esc(m.model||'')} ${m.queue==='steer'?'补充指令':m.queue==='followUp'?'排队追问':''}</small>
      <button class="mini" data-copy>复制</button>${m.role==='user'?'<button class="mini" data-again>重用</button>':''}</header>
      <div class="pi-text">${format(m.text)}</div>
      ${m.attachments?Object.entries(m.attachments).map(([key,file])=>`<small class="pi-attachment">${esc(key)} · ${esc(file)}</small>`).join(''):''}`;
    item.querySelector('[data-copy]').onclick=async()=>{try{if(!await copyText(m.text))throw Error();toast('已复制');}catch{toast('复制失败，可选中文字复制','err');}};
    item.querySelector('[data-again]')?.addEventListener('click',()=>repeat(m.text));
  }
  el.append(item);return item;
}
export function updateMessage(item,m){const text=item?.querySelector('.pi-text');if(text)text.innerHTML=format(m.text);}

export function saveReport(title, messages) {
  const lines=['# '+title,'','导出时间 '+new Date().toLocaleString(),''];
  for(const m of messages){
    lines.push('## '+({user:'提问',assistant:'天枢回答',tool:'工具 · '+m.text,notice:'提示'})[m.role],'');
    if(m.role==='tool')lines.push('~~~json',JSON.stringify({tool:m.tool,args:m.args,result:m.result,error:m.error},null,2),'~~~','');
    else lines.push(m.text,'');
    for(const [key,name] of Object.entries(m.attachments||{}))lines.push('- '+key+' · '+name);
  }
  const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([lines.join('\n')],{type:'text/markdown;charset=utf-8'}));
  a.download='LinkHub-天枢-'+Date.now()+'.md';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),2000);
}
