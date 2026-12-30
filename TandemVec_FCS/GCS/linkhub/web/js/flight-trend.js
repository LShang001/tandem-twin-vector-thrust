/** @file flight-trend.js @module LinkHub/飞行趋势
 * @brief 分组显示飞行遥测，沿时间轴锁定多通道读数。
 * @details 同单位共轴，原始历史补充稀疏快照。缺测和航向回绕断线，回放只使用日志时间。
 * @frame 沿用遥测字段 @units 秒、米、度、米每秒、度每秒、米每二次方秒、伏、安 */
import { fitCanvas } from './charts.js';
import { setText, linkHealth, getUiScale } from './core.js';
import { createWaveStream, mergeSamples, wheelPixels } from './wave-stream.js';

const presets = [
  ['姿态角', [3,'roll_deg','横滚','°'],[3,'pitch_deg','俯仰','°'],[3,'heading_deg','航向','°']],
  ['高度与升降', [5,'alt_fu_m','融合高度','m'],[5,'alt_bar_m','气压高度','m'],[7,'vel_up_ms','升降','m/s']],
  ['三向速度', [7,'vel_n_ms','北向','m/s'],[7,'vel_e_ms','东向','m/s'],[7,'vel_up_ms','升降','m/s']],
  ['相对位置', [8,'rel_n_m','北向','m'],[8,'rel_e_m','东向','m'],[8,'rel_h_m','高度','m']],
  ['角速度', ...['x','y','z'].map(k=>[1,`gyro_${k}_dps`,k.toUpperCase(),'°/s'])],
  ['加速度', ...['x','y','z'].map(k=>[1,`acc_${k}_ms2`,k.toUpperCase(),'m/s²'])],
  ['电源', [13,'bat_voltage_v','电压','V'],[13,'bat_current_a','电流','A']],
  ['板载 PWM', ...[1,2,3,4,7].map(i=>[null,`pwm${i}_us`,`OUT ${i}`,'µs'])],
];
const firstHil=presets.length;
// HIL 模式下只读同一个板时的可比量。融合高度和模型真值均向上为正。
presets.push(
  ['高度对照',[134,'hil_truth_h_m','模型真值','m'],[5,'alt_bar_m','注入气压','m'],[5,'alt_fu_m','飞控估计','m']],
  ...[['横滚','roll','roll'],['俯仰','pitch','pitch'],['航向','yaw','heading']].map(([title,key,estimate])=>
    [`${title}对照`,[134,`hil_truth_${key}_deg`,'模型真值','°'],[3,`${estimate}_deg`,'飞控估计','°']]),
  ...[['北向','n'],['东向','e']].map(([title,key])=>
    [`${title}对照`,[134,`hil_truth_${key}_m`,'模型真值','m'],[8,`rel_${key}_m`,'飞控估计','m']]),
  ['虚拟输出',...[1,2,3,4].map(i=>[134,`hil_out${i}_pct`,`OUT ${i}`,'%'])],
  ['转速响应',[134,'hil_rotor1_pct','转子 1','%'],[134,'hil_rotor2_pct','转子 2','%']],
);
const isHeading=key=>key==='heading_deg'||key==='hil_truth_yaw_deg';
const spans=[5,10,20,30,60,120];
const colors={dark:['#56dacf','#90b6ff','#ffbd69','#e9a0e4','#b3e578'],light:['#006e65','#254fc2','#ab5100','#982b86','#496d14']};
const finite=Number.isFinite;
const valid=(key,value)=>finite(value)&&(key!=='bat_voltage_v'||value>=.5);
const round=(value,precision=2)=>Number(value.toFixed(precision)).toString();
const preference='linkhub.flight.trend.1';

function nearest(rows,time){
  let lo=0,hi=rows.length;
  while(lo<hi){const mid=(lo+hi)>>1;if(rows[mid][0]<time)lo=mid+1;else hi=mid;}
  const a=rows[lo-1],b=rows[lo];
  if(a&&b&&b[0]-a[0]>.65&&time-a[0]>.05&&b[0]-time>.05)return null;
  const point=!a?b:!b?a:time-a[0]<=b[0]-time?a:b;
  return point && Math.abs(time-point[0])<=.6 ? point : null;
}

// 不跨越断流或 359°→0° 回绕。保留像素列内原始极值与先后顺序。
function bound(rows, time, inclusive=false) {
  let left=0, right=rows.length;
  while (left<right) {
    const mid=(left+right)>>1;
    if (rows[mid][0]<time || (inclusive && rows[mid][0]===time)) left=mid+1;
    else right=mid;
  }
  return left;
}

function drawSeries(c,field,heading,toX,toY,color,scale){
  let last=null,bucket=-1,first,low,high,end;
  c.beginPath();c.strokeStyle=color;c.lineWidth=1.9;c.lineJoin='round';c.lineCap='round';
  const flush=()=>{
    if(!first)return;
    const add=p=>c.lineTo(toX(p[0]),toY(p[1]));
    if(low!==high){if(low[0]<high[0]){add(low);add(high);}else{add(high);add(low);}}
    if(end!==first)add(end);
    first=null;
  };
  for(let i=field.start;i<field.end;i++){
    const p=field.all[i];
    const x=toX(p[0]),col=Math.floor(p[0]*scale);
    const gap=!last||p[0]-last[0]>.65||(heading&&Math.abs(p[1]-last[1])>180);
    if(gap||col!==bucket){
      flush();bucket=col;first=low=high=end=p;
      if(gap)c.moveTo(x,toY(p[1]));else c.lineTo(x,toY(p[1]));
    }else{
      if(p[1]<low[1])low=p;if(p[1]>high[1])high=p;end=p;
    }
    last=p;
  }
  flush();c.stroke();
}

export function mountFlight(el,ctx,advanced){
  let group=0,span=10,split=false,hilMode=null,normalGroup=0;
  try{
    const stored=JSON.parse(localStorage.getItem(preference));
    if(Number.isInteger(stored?.group)&&presets[stored.group]&&stored.group<firstHil)group=stored.group;
    if(finite(stored?.span))span=clampSpan(stored.span);
    split=stored?.split===true;
  }catch{/* 存储不可用时保留当前窗口的设置。 */}
  function save(){try{localStorage.setItem(preference,JSON.stringify({group:hilMode?normalGroup:group,span,split}));}catch{/* 仅本页 */}}
  el.innerHTML=`<section class="flight-trend">
    <div class="flight-bar">
      <select aria-label="飞行数据组" data-group>${presets.map(([name],i)=>`<option value="${i}">${name}</option>`).join('')}</select>
      <select aria-label="显示时长" data-window>${spans.map(t=>`<option value="${t}">${t<60?t+' 秒':t/60+' 分钟'}</option>`).join('')}</select>
      <button data-hold>暂停</button><button data-split title="按通道分别显示或按单位合并">分轨</button>
      <button data-tools title="打开自定义通道、测量和导出工具" aria-label="高级分析工具">更多</button>
      <button data-anchor hidden title="选定当前时刻为 A 点，再拖动游标选择 B 点">设为 A</button>
    </div>
    <div class="flight-labels"></div>
    <div class="flight-stage"><canvas class="scope-cv" data-k="cv" tabindex="0" aria-label="飞行数据趋势，滚轮缩放时基，横轴拖动平移，悬停查看数值，点击或拖动回看，Esc 恢复跟随" title="滚轮缩放时基 · 底部横轴拖动平移 · 悬停显示时刻数值 · 双击恢复实时"></canvas></div>
    <div class="flight-foot"><span data-feed></span><span data-time></span></div>
  </section>`;
  const q=s=>el.querySelector(s),cv=q('canvas'),labels=q('.flight-labels'),stage=q('.flight-stage');
  const groups=q('[data-group]'),windowSize=q('[data-window]'),hold=q('[data-hold]'),tracks=q('[data-split]');
  const anchor=q('[data-anchor]'),tools=q('[data-tools]');let reference=null;
  const hidden=new Set(),limits=new Map();let fields=[],data=new Map(),frozen=null,cursor=null,source=null,mode='',last=null;
  let generation=0,busy=false,active=true,inView=true,request=0,geometry=null,highWater=null,cutoff=-Infinity;
  let replay=false,available=false,ended=false,lastPull=0,lastPullStream=0;
  let needsDraw=true, historyTimer=0;
  let hover=null;
  let panDrag=null;
  function plan(){
    needsDraw=true;
    if(!request&&active&&inView&&!document.hidden)request=requestAnimationFrame(animate);
  }
  function release(){frozen=null;cursor=null;reference=null;plan();}
  function reset(){
    generation++;busy=false;highWater=null;lastPull=0;limits.clear();
    stream.clear();
    stream.channels(fields.map(f=>f.key));
    data=new Map(fields.map(f=>[f.key,[]]));release();
  }
  function choose(){
    labels.replaceChildren();hidden.clear();groups.value=String(group);syncWindowSelect();
    fields=presets[group].slice(1).map(([func,key,name,unit],i)=>{
      const b=document.createElement('button');b.type='button';b.dataset.field=key;
      b.innerHTML=`<i></i>${name}<b>—</b><small>${unit}</small>`;
      b.title=`显示或隐藏${name}`;b.setAttribute('aria-pressed','true');
      b.onclick=()=>{
        if(hidden.has(key))hidden.delete(key);
        else if(hidden.size<fields.length-1)hidden.add(key);
        b.setAttribute('aria-pressed',String(!hidden.has(key)));limits.clear();plan();
      };
      labels.append(b);return {func,key,name,unit,i,b,value:b.querySelector('b')};
    });reset();ingest();
  }
  function put(rows,t,v){
    if(!finite(t)||t<cutoff||t<= (rows.at(-1)?.[0]??-Infinity))return;
    rows.push([t,v]);
    if(rows.length>32000)rows.splice(0,rows.length-30000);
    if(rows.length>100&&t-rows[0][0]>130){let i=0;while(rows[i][0]<t-125)i++;rows.splice(0,i);}
  }
  async function history(t){
    if(!available||busy||!inView||document.hidden||!ctx.state.modules.includes('monitor'))return;
    if(lastPull && (ended || ctx.state.status?.replay?.paused))return;
    if(performance.now()-(stream?.streaming?lastPullStream:lastPull)<(stream?.streaming?1500:180)&&lastPull)return;
    lastPull=performance.now();if(stream?.streaming)lastPullStream=performance.now();busy=true;
    const token=generation;
    const since=highWater===null?t-span-.5:Math.max(t-span-.5,highWater-.5);
    const count=Math.min(30000,Math.max(400,Math.ceil((t-since)*220)));
    const params=new URLSearchParams({channels:fields.map(f=>f.key).join(','),n:count,since:since.toFixed(3)});
    try{
      const result=await ctx.api('/api/analysis/series?'+params,{signal:AbortSignal.timeout(4000)});
      if(!active||token!==generation||!result?.ok||!result.series||!stream.matches(result))return;
      for(const {key} of fields){
        const incoming=result.series[key];
        if(!Array.isArray(incoming)||!incoming.length)continue;
        const clean=incoming.filter(p => Array.isArray(p) && finite(p[0]) && valid(key, p[1])
          && p[0] >= Math.max(cutoff,since) && p[0] <= t+.1);
        if(!clean.length)continue;
        const merged=mergeSamples(data.get(key), clean, true, 30000);
        data.set(key,merged);
      }
      highWater=t;plan();
    }catch{/* 无历史模块时继续显示已采集的快照。 */}
    finally{if(token===generation)busy=false;}
  }
  function ingestFromStream(batch) {
    if (!batch) return;
    for (const {key} of fields) {
      const rows = batch[key];
      if (!rows?.length) continue;
      const clean = rows.filter(p => p[0] >= cutoff && valid(key, p[1]));
      if (!clean.length) continue;
      data.set(key, mergeSamples(data.get(key), clean, true, 30000));
      highWater = Math.max(highWater ?? -Infinity, clean.at(-1)[0]);
    }
  }

  function ingest(){
    const {status:s,tele,tickTs,ages}=ctx.state;if(!s||!finite(tickTs))return;
    replay=!!s.replay?.on;
    const hil=!!(s.hil || s.replay?.hil);
    if(hilMode!==hil){
      for(let i=firstHil;i<groups.options.length;i++)groups.options[i].hidden=!hil;
      if(hil)normalGroup=group;
      const next=hil?firstHil:hilMode?normalGroup:group;
      hilMode=hil;
      if(next!==group){group=next;choose();return;}
    }
    const stamp=tele.replay?.t_ms,t=replay?(finite(stamp)?stamp/1000:null):tickTs;
    const id=JSON.stringify([s.wave_gen,...(replay ? ['log',s.replay.id,s.replay.file] : ['live',s.port,s.protocol,s.reconnects])]);
    if(id!==source||(finite(t)&&finite(last)&&t<last)){
      cutoff=source!==null&&!replay&&s.wave_gen==null?tickTs:-Infinity;
      source=id;last=null;reset();
    }
    mode=replay?'日志回放':s.hil?(s.hil.mode==='pilot'?'真遥控 HIL':'自动 HIL'):String(s.protocol).toLowerCase()==='sim'?'模拟数据':'实时遥测';
    available=!!linkHealth().telemetry&&finite(t);ended=!!s.replay?.finished;
    if(!available){plan();return;}
    last=t;
    if (s.wave_gen == null) for(const {func,key} of fields){
      const frame=replay?tele.replay:tele[func],age=replay?0:ages[func];
      if(!valid(key,frame?.[key])||!finite(age)||age<0||age>2000)continue;
      const sample=t-age/1000;
      // 换源后的首个有效快照属于新来源；历史请求仍以换源时刻为下限。
      if(sample<cutoff&&age<=100&&data.get(key).length===0)data.get(key).push([sample,frame[key]]);
      else put(data.get(key),sample,frame[key]);
    }
    history(t);
    if (!frozen) plan();
  }
  const stream=createWaveStream(ctx,()=>{
    highWater=null;lastPull=0;
    ingest();
  });
  const clock=()=>stream.now();
  function pause(){
    if(!finite(last))return;
    if(!frozen)frozen={end:clock(),rows:new Map(fields.map(f=>[f.key,data.get(f.key).slice()]))};
    cursor=frozen.end;plan();
  }
  function syncWindowSelect(){
    if(!spans.includes(span)){
      let opt=windowSize.querySelector('option[data-custom="1"]');
      if(!opt){opt=new Option('',String(span));opt.dataset.custom='1';windowSize.insertBefore(opt,windowSize.options[1]);}
      opt.value=String(span);opt.textContent=span<10?span.toFixed(1).replace(/\.0$/,'')+' 秒':Math.round(span)+' 秒';
      windowSize.value=String(span);
    }else{
      const opt=windowSize.querySelector('option[data-custom="1"]');
      if(opt)opt.remove();
      windowSize.value=String(span);
    }
  }
  function draw(){
    const {c,w,h}=fitCanvas(cv);if(w<80||h<40)return;
    const light=ctx.theme()==='light',palette=colors[light?'light':'dark'];
    const muted=light?'#456078':'#9bb3ca',grid=light?'#dce6ef':'#26394c';
    const now=frozen?frozen.end:clock(),begin=now-span,rows=frozen?.rows??data;
    const lanes=new Map();
    const live=available&&!!linkHealth().telemetry;
    const selected=cursor??now;
    let any=false,stale=false;
    for(const f of fields){
      const all=rows.get(f.key),p=nearest(all,selected);
      const fresh=p&&(frozen||live);
      if(reference!==null){
        const a=nearest(all,reference);
        let delta=a&&p?p[1]-a[1]:null;
        if(delta!==null&&isHeading(f.key))delta=((delta%360+540)%360)-180;
        setText(f.value,delta===null?'—':`Δ${delta>0?'+':''}${delta.toFixed(2)}`);
      }else setText(f.value,fresh?p[1].toFixed(2):'—');
      if (f.color !== palette[f.i]) { f.color = palette[f.i]; f.b.style.setProperty('--curve',f.color); }
      if(hidden.has(f.key))continue;
      const start = bound(all, begin), end = bound(all, now, true);
      if (end > start) any=true;
      if(!fresh)stale=true;
      // 航向的绝对值往往远大于横滚和俯仰角。独立刻度避免把小幅姿态变化压成直线。
      let min=Infinity,max=-Infinity;
      for(let i=start;i<end;i++){
        const value=all[i][1];
        min=Math.min(min,value);max=Math.max(max,value);
      }
      const separateHeading=group===0 && isHeading(f.key) && (min < -30 || max > 30);
      const k=split||separateHeading?f.key:f.unit;
      if(!lanes.has(k))lanes.set(k,[]);
      lanes.get(k).push({...f,all,start,end,min,max,p});
    }
    const laneCount=lanes.size;
    const left=w<390?41:54,right=w-11,top=cursor===null?10:29,bottom=h-23,gap=18;
    if (cv.dataset.lanes !== String(laneCount)) stage.style.setProperty('--lanes',laneCount);
    const height=(bottom-top-gap*(laneCount-1))/laneCount;
    if(height<10)return;
    const toX=t=>left+(right-left)*(t-begin)/span;
    geometry={begin,now,left,right,w};
    const labelSize=w>900?14:w>540?13:w>345?12:11;
    c.clearRect(0,0,w,h);c.font=`${labelSize}px Consolas,monospace`;c.textBaseline='middle';
    const line=(x,y,X,Y,col)=>{c.beginPath();c.strokeStyle=col;c.lineWidth=1;c.moveTo(x,y);c.lineTo(X,Y);c.stroke();};
    const divisions=w>620?5:w>400?4:3;
    for(let j=0;j<=divisions;j++){
      const x=left+(right-left)*j/divisions;
      line(x,top,x,bottom,grid);c.fillStyle=muted;c.textAlign=j===divisions?'right':'center';
      c.fillText(j===divisions?(frozen?'暂停点':replay?'回放点':'现在'):`−${round(span*(1-j/divisions),1)}s`,x,h-9);
    }
    let index=0;
    for(const lane of lanes.values()){
      const y=top+index++*(height+gap);
      let lo=Infinity,hi=-Infinity;
      for(const field of lane){lo=Math.min(lo,field.min);hi=Math.max(hi,field.max);}
      if(!finite(lo)){lo=-1;hi=1;}
      const range=Math.max(.1,hi-lo),ticks=height>180?4:height>95?2:1;
      const step=10**Math.floor(Math.log10(range/ticks));
      const stride=[1,2,2.5,5,10,20].map(x=>step*x).find(x=>x>=range/ticks);
      let min=Math.floor((lo-range*.06)/stride)*stride,max=Math.ceil((hi+range*.06)/stride)*stride;
      // 稳定窗口内的刻度。越界立即扩大，连续缩小 2 秒才收紧，避免逐帧呼吸。
      const laneKey=lane.map(f=>f.key).join('/');
      const prev=limits.get(laneKey);
      let stepSize=stride;
      if(prev&&lo>=prev.min&&hi<=prev.max){
        if(range>(prev.max-prev.min)*.28)prev.since=now;
        if(now-prev.since<2||frozen){min=prev.min;max=prev.max;stepSize=prev.step;}
      }
      if(!prev||min!==prev.min||max!==prev.max||stepSize!==prev.step)limits.set(laneKey,{min,max,step:stepSize,since:now});
      const toY=v=>y+height*(max-v)/(max-min);
      const n=Math.round((max-min)/stepSize);
      for(let j=0;j<=n;j++){
        const value=min+j*stepSize,ty=toY(value);
        line(left,ty,right,ty,Math.abs(value)<1e-8?(light?'#9bb4ca':'#516c83'):grid);
        if(j&&j<n&&height/n<19)continue;
        c.fillStyle=muted;c.textAlign='right';c.fillText(round(value,4),left-6,Math.max(8,Math.min(bottom-1,ty)),left-7);
      }
      c.save();c.beginPath();c.rect(left,y,right-left,height);c.clip();
      for(const f of lane){
        drawSeries(c,f,isHeading(f.key),toX,toY,palette[f.i],(right-left)/span);
        const point=cursor!==null?f.p:f.end>f.start?f.all[f.end-1]:null;
        if(point&&(cursor!==null||now-point[0]<.6)){
          c.beginPath();c.fillStyle=palette[f.i];c.arc(toX(point[0]),toY(point[1]),3.6,0,2*Math.PI);c.fill();
        }
      }
      if(laneCount>1){
        const text=`${lane.map(f=>f.name).join(' / ')}  ${lane[0].unit}`;
        c.fillStyle=light?'#f7fafdde':'#101c2ad9';c.fillRect(left+3,y+1,c.measureText(text).width+10,18);
        c.fillStyle=palette[lane[0].i];c.textAlign='left';c.fillText(text,left+7,y+10);
      }
      c.restore();
    }
    if(hover!==null&&!frozen&&cursor===null){
      const hx=Math.max(left,Math.min(right,hover));
      c.save();
      c.strokeStyle=light?'rgba(24,56,80,.45)':'rgba(241,246,255,.42)';
      c.lineWidth=1;c.setLineDash([3,3]);
      c.beginPath();c.moveTo(hx,top);c.lineTo(hx,bottom);c.stroke();c.setLineDash([]);
      const tH=begin+(hx-left)/(right-left)*span;
      const items=[];
      for(const f of fields){
        if(hidden.has(f.key))continue;
        const p=nearest(data.get(f.key),tH);
        if(p)items.push({f,p});
      }
      if(items.length){
        c.font='11px Consolas,monospace';
        const boxW=Math.min(right-left-8,Math.max(150,Math.max(...items.map(it=>c.measureText(`${it.f.name} ${it.p[1].toFixed(2)} ${it.f.unit}`).width))+32));
        const show=items.slice(0,7),bh=24+show.length*18;
        let bx=hx+10;if(bx+boxW>right)bx=hx-boxW-10;bx=Math.max(left,Math.min(right-boxW,bx));
        c.fillStyle=light?'rgba(255,255,255,.95)':'rgba(16,28,42,.94)';
        c.strokeStyle=light?'rgba(20,50,80,.2)':'rgba(120,180,255,.25)';
        c.beginPath();c.roundRect(bx,top+4,boxW,bh,6);c.fill();c.stroke();
        c.fillStyle=muted;c.textAlign='left';c.font='11px Consolas,monospace';
        c.fillText(`t = ${tH-now>=0?'+':''}${(tH-now).toFixed(2)} s`,bx+8,top+17);
        c.font=`${labelSize}px Consolas,monospace`;
        show.forEach((it,idx)=>{
          const ty=top+37+idx*18;
          c.fillStyle=palette[it.f.i];c.textAlign='left';c.fillText(it.f.name,bx+8,ty);
          c.textAlign='right';c.fillText(`${it.p[1].toFixed(2)} ${it.f.unit}`,bx+boxW-8,ty);
        });
      }
      c.restore();
    }
    if(cursor!==null){
      const ink=light?'#183850':'#f1f6ff';
      if(reference!==null){
        const a=toX(reference),b=toX(cursor);
        c.fillStyle=light?'#006d6812':'#76f0df14';c.fillRect(Math.min(a,b),top,Math.abs(b-a),bottom-top);
        c.setLineDash([4,3]);line(a,top,a,bottom,ink);c.setLineDash([]);
        c.textAlign='center';c.fillStyle=ink;c.fillText('A',a,13);
      }
      const x=toX(cursor);line(x,top,x,bottom,ink);
      const tag=reference===null?`${(cursor-now).toFixed(2)} s`:`B   Δt ${Math.abs(cursor-reference).toFixed(2)} s`;
      const size=c.measureText(tag).width+14,tx=Math.max(left,Math.min(right-size,x-size/2));
      c.fillStyle=ink;c.beginPath();c.roundRect(tx,2,size,22,5);c.fill();
      c.fillStyle=light?'#fff':'#152333';c.textAlign='center';c.fillText(tag,tx+size/2,13);
    }
    if(!any){c.fillStyle=muted;c.textAlign='center';c.fillText('等待该组遥测数据',(left+right)/2,h/2);}
    setText(hold,frozen?'继续':'暂停');
    if (hold.disabled!==(!any&&!frozen))hold.disabled=!any&&!frozen;
    if (hold.getAttribute('aria-pressed')!==String(!!frozen))hold.setAttribute('aria-pressed',String(!!frozen));
    if (anchor.hidden!==!frozen) anchor.hidden=!frozen;
    if (tools.hidden!==!!frozen) tools.hidden=!!frozen;
    setText(anchor,reference===null?'设为 A':'清除 A');
    setText(tracks,split?'合并':'分轨');if (tracks.getAttribute('aria-pressed')!==String(split)) tracks.setAttribute('aria-pressed',String(split));
    setText(q('[data-feed]'),frozen?`已暂停 · ${mode}`:ended?'回放结束':!live?linkHealth().txt:!any?'等待数据':stale?`${mode} · 部分缺测`:mode);
    setText(q('[data-time]'),reference!==null?(fields.some(f=>isHeading(f.key))?'B − A · 航向取最短角差':'变化量 B − A'):frozen?`距暂停点 ${(cursor-now).toFixed(2)} s`:w<380?'轻触回看':'点击或拖动回看 · 双击继续');
    if (cv.dataset.source!==mode) cv.dataset.source=mode;
    if (cv.dataset.lanes!==String(laneCount)) cv.dataset.lanes=laneCount;
  }
  groups.onchange=()=>{group=Number(groups.value);save();choose();};
  windowSize.onchange=()=>{span=Number(windowSize.value);syncWindowSelect();save();highWater=null;lastPull=0;generation++;busy=false;limits.clear();release();ingest();};
  tracks.onclick=()=>{split=!split;limits.clear();save();plan();};
  anchor.onclick=()=>{reference=reference===null?cursor:null;plan();};
  hold.onclick=()=>frozen?release():pause();tools.onclick=advanced;
  function pick(e){
    if(!geometry||!finite(last))return;
    const {w,left,right}=geometry,r=cv.getBoundingClientRect();
    if(!frozen)pause();
    cursor=frozen.end-span+span*Math.max(0,Math.min(1,((e.clientX-r.left)*w/r.width-left)/(right-left)));plan();
  }
  // 触屏竖划用于滚动页面，不把用户的滚动误当成暂停。
  let touch=null;
  function nowOrLast(){return frozen?frozen.end:clock();}
  function clampSpan(s){return Math.max(0.5,Math.min(600,s));}
  cv.onpointerleave=()=>{if(hover!==null){hover=null;plan();}};
  cv.onpointerdown=e=>{
    if(!e.isPrimary||e.button!==0||!finite(last))return;
    cv.setPointerCapture(e.pointerId);
    if(e.pointerType==='touch'){touch=[e.clientX,e.clientY];return;}
    const r=cv.getBoundingClientRect(),z=getUiScale();
    const py=(e.clientY-r.top)/z;
    if((geometry&&py>=cv.clientHeight-24)||e.altKey){
      panDrag={pointerId:e.pointerId,x0:e.clientX,end:nowOrLast(),span};
      hover=null;return;
    }
    pick(e);
  };
  cv.onpointermove=e=>{
    if(panDrag&&panDrag.pointerId===e.pointerId&&geometry){
      const r=cv.getBoundingClientRect(),z=getUiScale();
      const dx=(e.clientX-panDrag.x0)/z;
      const dt=(dx/Math.max(40,geometry.right-geometry.left))*panDrag.span;
      const end=Math.min(clock(),panDrag.end-dt);
      if(!frozen){frozen={end,rows:new Map(fields.map(f=>[f.key,data.get(f.key).slice()]))};}
      frozen.end=end;cursor=end;reference=null;
      hover=null;plan();
      return;
    }
    if(e.pointerType==='mouse'&&!e.buttons){
      if(geometry){
        const r=cv.getBoundingClientRect(),z=getUiScale();
        const px=(e.clientX-r.left)/z;
        const prev=hover;hover=px;
        if(prev===null||Math.abs(prev-px)>0.4)plan();
      }
      return;
    }
    if(!cv.hasPointerCapture(e.pointerId)||!e.isPrimary)return;
    if(touch){
      const dx=Math.abs(touch[0]-e.clientX),dy=Math.abs(touch[1]-e.clientY);
      if(dx<6||dx<=dy)return;
      touch=null;
    }
    pick(e);
  };
  cv.onpointerup=e=>{
    if(panDrag&&panDrag.pointerId===e.pointerId){panDrag=null;save();plan();return;}
    if(touch&&e.isPrimary&&Math.abs(touch[1]-e.clientY)<7)pick(e);touch=null;
  };
  cv.onpointercancel=()=>{touch=null;panDrag=null;};
  cv.addEventListener('wheel',e=>{
    if(!geometry||!finite(last))return;
    e.preventDefault();
    const r=cv.getBoundingClientRect(),z=getUiScale();
    const px=(e.clientX-r.left)/z;
    const frac=Math.max(0,Math.min(1,(px-geometry.left)/Math.max(1,geometry.right-geometry.left)));
    const end=nowOrLast(),anchor=end-span+frac*span;
    span=Math.round(clampSpan(span*Math.exp(wheelPixels(e)*0.0014))*100)/100;
    limits.clear();syncWindowSelect();save();
    const newEnd=anchor+(1-frac)*span;
    if(frozen){
      frozen.end=Math.min(clock(),newEnd);
      cursor=Math.max(frozen.end-span,Math.min(cursor??frozen.end,frozen.end));
    }
    clearTimeout(historyTimer);
    historyTimer=setTimeout(()=>{highWater=null;lastPull=0;ingest();},140);
    plan();
  },{passive:false});
  cv.ondblclick=()=>{
    lastPull=0;highWater=null;limits.clear();save();release();ingest();
  };
  cv.onkeydown=e=>{
    if(e.key==='Escape'&&frozen){e.stopPropagation();release();}
    if(e.key===' '){e.preventDefault();hold.click();}
    if(!['ArrowLeft','ArrowRight'].includes(e.key)||!finite(last))return;
    e.preventDefault();if(!frozen)pause();
    cursor=Math.max(frozen.end-span,Math.min(frozen.end,cursor+(e.key==='ArrowLeft'?-.1:.1)));plan();
  };
  const off=ctx.onTick(ingest);
  const size=new ResizeObserver(plan);
  const vis=new IntersectionObserver(([entry])=>{
    inView=entry.isIntersecting;
    stream.visible(inView);
    if(inView)plan();
  });
  size.observe(cv);
  vis.observe(el);
  let lastPaint=-Infinity;
  function animate(ts){
    request=0;
    if(!active||document.hidden||!inView)return;
    const batch=stream.take();
    ingestFromStream(batch);
    const stopped=ended||ctx.state.status?.replay?.paused;
    if(needsDraw||(!frozen&&!stopped&&(batch||ts-lastPaint>=15))){
      needsDraw=false;
      draw();
      lastPaint=ts;
    }
    if(!frozen&&available&&!stopped)request=requestAnimationFrame(animate);
  }
  window.addEventListener('theme',plan);
  choose();
  return ()=>{
    active=false;off();stream.destroy();vis.disconnect();size.disconnect();
    clearTimeout(historyTimer);cancelAnimationFrame(request);window.removeEventListener('theme',plan);
  };
}
