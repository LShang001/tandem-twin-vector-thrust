/** @file deck.js @module LinkHub/固定指标
 * @brief 跨页读数与短时趋势。@details 仅消费现有快照，断流、换源和回放跳转都切断历史。
 * @frame 沿用遥测字段 @units 秒、米、米每秒、度、伏、安 */
import {$,state,onTick,linkHealth,funcAge,setText,toast,requestResize} from './core.js';

const metrics={
  // 主高度：融合相对高度有效（alt_sta bit1，真实原点或假原点气压相对融合就绪）时展示 alt_fu_m；
  // 融合相对高度未就绪但气压新鲜有效时改展示气压高度并改标题；
  // 两者均无效（如气压计离线）返回 null 显示“—/缺测”，不把 0.0 当正常高度。旧数据无 alt_sta 时保持原行为。
  height:['融合高度','m',5,h=>{
    const s=h.alt_sta;
    if(!Number.isFinite(s))return h.alt_fu_m;
    if((s&2)!==0)return h.alt_fu_m;
    return (s&1)!==0?h.alt_bar_m:null;
  },undefined,h=>{
    const s=h.alt_sta;
    if(!Number.isFinite(s)||(s&2)!==0)return '融合高度';
    return (s&1)!==0?'高度（气压）':'高度（无源）';
  }],
  speed:['地速','m/s',7,v=>[v.vel_n_ms,v.vel_e_ms].every(Number.isFinite)?Math.hypot(v.vel_n_ms,v.vel_e_ms):null],
  climb:['升降速度','m/s',7,v=>v.vel_up_ms],
  volts:['电池电压','V',13,p=>p.bat_voltage_v>=.5?p.bat_voltage_v:null],
  amps:['电流','A',13,p=>p.bat_current_a],
  sats:['卫星数','颗',48,g=>g.gps_sats,0],
  baro:['气压高度','m',5,h=>h.alt_bar_m],
  roll:['横滚','°',3,a=>a.roll_deg],pitch:['俯仰','°',3,a=>a.pitch_deg],
  heading:['航向','°',3,a=>a.heading_deg],
};
const defaults=['height','speed','climb','volts'];
const key='linkhub.pins.v1',strip=$('watchStrip'),setup=$('pinSetup');
let ids=defaults,visible=true,source=null,history=[],lastTick=null,tiles=[];
try{
  const saved=JSON.parse(localStorage.getItem(key));
  if(Array.isArray(saved?.ids)){
    const unique=[...new Set(saved.ids)].filter(k=>typeof k==='string'&&Object.hasOwn(metrics,k)).slice(0,6);
    if(unique.length){ids=unique;visible=saved.visible!==false;}
  }
}catch{ /* 损坏的存档回退到默认组合 */ }

function popup(name,body){
  const dialog=document.createElement('dialog');dialog.className='deck-dialog';
  dialog.setAttribute('aria-label',name);
  dialog.innerHTML=`<header><h2>${name}</h2><button aria-label="关闭" data-close>×</button></header>${body}`;
  dialog.querySelector('[data-close]').onclick=()=>dialog.close();
  dialog.onclose=()=>dialog.remove();document.body.append(dialog);dialog.showModal();return dialog;
}
setup.onclick=()=>{
  const draft=ids.slice();
  const dlg=popup('自定义指标栏',`<p>按选择顺序排列，最多固定 6 项。点击上方读数可回看最近 30 秒。</p>
    <div class="deck-options"></div><label><input type="checkbox" ${visible?'checked':''}> 在工作台显示指标栏</label>
    <footer><button data-default>恢复默认</button><span role="status"></span><button class="primary" data-save>应用</button></footer>`);
  const toggle=dlg.querySelector('input'),save=dlg.querySelector('[data-save]');
  const buttons=Object.keys(metrics).map(k=>{
    const b=document.createElement('button');b.innerHTML=`<i></i>${metrics[k][0]}<small>${metrics[k][1]}</small>`;
    b.onclick=()=>{const at=draft.indexOf(k);if(at>=0)draft.splice(at,1);else draft.push(k);refresh();};
    dlg.querySelector('.deck-options').append(b);return [k,b];
  });
  function refresh(){
    for(const [k,b] of buttons){const n=draft.indexOf(k);b.disabled=n<0&&draft.length>=6;
      b.setAttribute('aria-pressed',String(n>=0));setText(b.firstChild,n>=0?n+1:'+');}
    save.disabled=!draft.length;setText(dlg.querySelector('[role=status]'),draft.length?`${draft.length} / 6`:'至少选择一项');
  }
  dlg.querySelector('[data-default]').onclick=()=>{draft.splice(0,draft.length,...defaults);toggle.checked=true;refresh();};
  save.onclick=()=>{
    ids=draft;visible=toggle.checked;
    try{localStorage.setItem(key,JSON.stringify({ids,visible}));}catch{toast('指标栏偏好仅在本页生效');}
    dlg.close();build();requestResize();
  };refresh();
};

function build(){
  strip.hidden=!visible;strip.replaceChildren();
  setup.setAttribute('title',visible?'选择、排序或隐藏指标栏':'显示或配置指标栏');
  tiles=ids.map(k=>{
    const [name,unit]=metrics[k],b=document.createElement('button');
    b.className='watch-tile';b.dataset.key=k;b.title=`查看${name}与其他指标的同步快照`;
    b.innerHTML=`<span>${name}</span><strong>—</strong><small>${unit}</small><svg viewBox="0 0 108 32" aria-hidden="true" preserveAspectRatio="none"><path/></svg>`;
    b.onclick=()=>inspectHistory(k);strip.append(b);
    return {k,b,value:b.querySelector('strong'),unit:b.querySelector('small'),titleEl:b.querySelector('span'),path:b.querySelector('path')};
  });
  render();
}
function fmt(k,v){return Number.isFinite(v)?v.toFixed(metrics[k][4]??2):'—';}
function reading(k){
  const [,,id,get]=metrics[k];
  if(state.status?.replay?.on){
    const v=get(state.tele.replay||{});
    return Number.isFinite(v)?{v}:{label:'缺测'};
  }
  const data=state.tele[id],age=funcAge(id);
  if(!data)return {label:'等待'};
  if(!Number.isFinite(age)||age<0||age>2000)return {label:'过期'};
  const v=get(data);return Number.isFinite(v)?{v,age}:{label:'缺测'};
}
// 按快照实际时刻排布，缺测不连线。小图与回看的相同区间保持一致。
function trace(rows,k,w,h){
  const valid=rows.map(s=>s[k].v).filter(Number.isFinite);
  if(valid.length<2)return '';
  const lo=Math.min(...valid),hi=Math.max(...valid),t0=rows[0].t,dt=rows.at(-1).t-t0;
  if(dt<=0)return '';
  let path='',prev=null;
  for(const row of rows){
    const v=row[k].v;
    if(!Number.isFinite(v)){prev=null;continue;}
    const x=w*(row.t-t0)/dt,y=hi===lo?h/2:3+(h-6)*(hi-v)/(hi-lo);
    path+=`${prev===null||row.t-prev>1?'M':'L'}${x.toFixed(1)},${y.toFixed(1)}`;prev=row.t;
  }return path;
}
function inspectHistory(selected){
  if(!history.length){toast('尚无可查看的快照');return;}
  const rows=history.slice(),first=rows[0].t,last=rows.at(-1).t;
  const dlg=popup('同步回看',`<p>${rows.at(-1).kind} · 已固定最近 ${(last-first).toFixed(1)} 秒。拖动图表或滑块查看同一时刻的读数，下方标注各自的数据龄。</p>
    <div class="watch-review"></div><input type="range" min="0" max="${rows.length-1}" value="${rows.length-1}" aria-label="快照时间">
    <footer><button data-prev>上一帧</button><output></output><button data-next>下一帧</button></footer>`);
  const slider=dlg.querySelector('input'),prev=dlg.querySelector('[data-prev]'),next=dlg.querySelector('[data-next]');
  const panels=[selected,...ids.filter(k=>k!==selected)].map(k=>{
    const row=document.createElement('div');
    row.innerHTML=`<div>${metrics[k][0]}<strong></strong><small></small></div><svg viewBox="0 0 320 50" preserveAspectRatio="none" aria-hidden="true"><path d="${trace(rows,k,320,50)}"/><line y1="0" y2="50"/></svg>`;
    const graph=row.querySelector('svg');
    function pick(e){
      const r=graph.getBoundingClientRect();
      const target=first+Math.min(1,Math.max(0,(e.clientX-r.left)/r.width))*(last-first);
      slider.value=rows.reduce((best,s,i)=>Math.abs(s.t-target)<Math.abs(rows[best].t-target)?i:best,0);
      scrub();
    }
    graph.onpointerdown=e=>{if(e.isPrimary&&e.button===0){graph.setPointerCapture(e.pointerId);pick(e);}};
    graph.onpointermove=e=>{if(graph.hasPointerCapture(e.pointerId))pick(e);};
    dlg.querySelector('.watch-review').append(row);return [k,row];
  });
  function scrub(){
    const i=Number(slider.value),sample=rows[i];prev.disabled=!i;next.disabled=i===rows.length-1;
    const offset=(sample.t-last).toFixed(3)+' s';setText(dlg.querySelector('output'),offset);slider.setAttribute('aria-valuetext',offset);
    for(const [k,row] of panels){
      const {v,age,label}=sample[k],x=last===first?320:320*(sample.t-first)/(last-first);
      setText(row.querySelector('strong'),label||`${fmt(k,v)} ${metrics[k][1]}`);
      setText(row.querySelector('small'),label?'':Number.isFinite(age)?`${Math.round(age)} ms`:'回放样本');
      const line=row.querySelector('line');line.setAttribute('x1',x);line.setAttribute('x2',x);
    }
  }
  prev.onclick=()=>{slider.stepDown();scrub();};next.onclick=()=>{slider.stepUp();scrub();};slider.oninput=scrub;scrub();
}
function render(){
  const s=state.status||{},ts=state.tickTs;
  const active=linkHealth().telemetry&&(s.replay?.on||(!['stalled','down'].includes(s.link_state)&&
    s.last_rx_age_ms+performance.now()-state.tickRecvAt<=1500));
  const kind=s.replay?.on?'回放 · 按接收时间':String(s.protocol).toLowerCase()==='sim'?'模拟':'遥测';
  const identity=active?JSON.stringify([kind,s.port,s.protocol,s.reconnects,s.replay?.file]):null;
  if(source!==identity||ts<lastTick||ts-lastTick>1.5){source=identity;history=[];lastTick=null;}
  if(!visible)return;
  if(active&&Number.isFinite(ts)&&lastTick!==ts){
    const row={t:ts,kind};for(const k of Object.keys(metrics))row[k]=reading(k);
    history.push(row);lastTick=ts;
    while(history.length>450||ts-history[0].t>30)history.shift();
  }
  for(const {k,b,value,unit,titleEl,path} of tiles){
    const item=active?reading(k):{label:'等待'};
    const m=metrics[k],td=state.tele[m[2]];
    if(m[5]&&td)setText(titleEl,m[5](td));
    setText(value,fmt(k,item.v));setText(unit,item.label||metrics[k][1]);
    b.classList.toggle('quiet',!!item.label);
    const d=item.label?'':trace(history.slice(-80),k,108,32);
    if(path.getAttribute('d')!==d)path.setAttribute('d',d);
  }
}
build();onTick(render);window.addEventListener('linkavailability',render);
setInterval(()=>{if(!document.hidden&&performance.now()-state.tickRecvAt>500)render();},500);
