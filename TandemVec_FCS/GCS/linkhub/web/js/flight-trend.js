/** @file flight-trend.js @module LinkHub/飞行趋势
 * @brief 分组显示飞行遥测，沿时间轴锁定多通道读数。
 * @details 同单位共轴，原始历史补充稀疏快照。缺测和航向回绕断线，回放只使用日志时间。
 * @frame 沿用遥测字段 @units 秒、米、度、米每秒、度每秒、米每二次方秒、伏、安 */
import { fitCanvas } from './charts.js';
import { setText, linkHealth, serverNow } from './core.js';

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
function drawSeries(c,rows,heading,toX,toY,color){
  let last=null,bucket=-1,first,low,high,end;
  c.beginPath();c.strokeStyle=color;c.lineWidth=1.9;c.lineJoin='round';c.lineCap='round';
  const flush=()=>{
    if(!first)return;
    const add=p=>c.lineTo(toX(p[0]),toY(p[1]));
    if(low!==high){if(low[0]<high[0]){add(low);add(high);}else{add(high);add(low);}}
    if(end!==first)add(end);
    first=null;
  };
  for(const p of rows){
    const x=toX(p[0]),col=Math.floor(x);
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
  let group=0,span=10,split=false;
  try{
    const stored=JSON.parse(localStorage.getItem(preference));
    if(Number.isInteger(stored?.group)&&presets[stored.group])group=stored.group;
    if(spans.includes(stored?.span))span=stored.span;
    split=stored?.split===true;
  }catch{/* 存储不可用时保留当前窗口的设置。 */}
  function save(){try{localStorage.setItem(preference,JSON.stringify({group,span,split}));}catch{/* 仅本页 */}}
  el.innerHTML=`<section class="flight-trend">
    <div class="flight-bar">
      <select aria-label="飞行数据组" data-group>${presets.map(([name],i)=>`<option value="${i}">${name}</option>`).join('')}</select>
      <select aria-label="显示时长" data-window>${spans.map(t=>`<option value="${t}">${t<60?t+' 秒':t/60+' 分钟'}</option>`).join('')}</select>
      <button data-hold>暂停</button><button data-split title="按通道分别显示或按单位合并">分轨</button>
      <button data-tools title="打开自定义通道、测量和导出工具" aria-label="高级分析工具">更多</button>
      <button data-anchor hidden title="选定当前时刻为 A 点，再拖动游标选择 B 点">设为 A</button>
    </div>
    <div class="flight-labels"></div>
    <div class="flight-stage"><canvas class="scope-cv" data-k="cv" tabindex="0" aria-label="飞行数据趋势，点击或拖动查看历史，左右键移动，Esc 恢复跟随"></canvas></div>
    <div class="flight-foot"><span data-feed></span><span data-time></span></div>
  </section>`;
  const q=s=>el.querySelector(s),cv=q('canvas'),labels=q('.flight-labels'),stage=q('.flight-stage');
  const groups=q('[data-group]'),windowSize=q('[data-window]'),hold=q('[data-hold]'),tracks=q('[data-split]');
  const anchor=q('[data-anchor]'),tools=q('[data-tools]');let reference=null;
  const hidden=new Set(),limits=new Map();let fields=[],data=new Map(),frozen=null,cursor=null,source=null,mode='',last=null;
  let generation=0,busy=false,active=true,inView=true,request=0,geometry=null,highWater=null,cutoff=-Infinity;
  let replay=false,available=false,ended=false,lastPull=0;
  function plan(){
    if(!active||!inView||request||document.hidden)return;
    request=requestAnimationFrame(()=>{request=0;draw();});
  }
  function release(){frozen=null;cursor=null;reference=null;plan();}
  function reset(){
    generation++;busy=false;highWater=null;lastPull=0;limits.clear();
    data=new Map(fields.map(f=>[f.key,[]]));release();
  }
  function choose(){
    labels.replaceChildren();hidden.clear();groups.value=String(group);windowSize.value=String(span);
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
    if(performance.now()-lastPull<400&&lastPull)return;
    lastPull=performance.now();busy=true;
    const token=generation;
    const since=highWater===null?t-span-.5:Math.max(t-span-.5,highWater-.5);
    const count=Math.min(30000,Math.max(400,Math.ceil((t-since)*220)));
    const params=new URLSearchParams({channels:fields.map(f=>f.key).join(','),n:count,since:since.toFixed(3)});
    try{
      const result=await ctx.api('/api/analysis/series?'+params,{signal:AbortSignal.timeout(4000)});
      if(!active||token!==generation||!result?.ok||!result.series)return;
      for(const {key} of fields){
        const incoming=result.series[key];if(!Array.isArray(incoming)||!incoming.length)continue;
        const rows=data.get(key),merged=[];let i=0;
        for(const pair of incoming){
          if(!Array.isArray(pair)||!finite(pair[0])||pair[0]<since||pair[0]>t+.1||!valid(key,pair[1]))continue;
          while(i<rows.length&&rows[i][0]<=pair[0])merged.push(rows[i++]);
          put(merged,pair[0],pair[1]);
        }
        while(i<rows.length)merged.push(rows[i++]);
        data.set(key,merged.slice(-30000));
      }
      highWater=t;plan();
    }catch{/* 无历史模块时继续显示已采集的快照。 */}
    finally{if(token===generation)busy=false;}
  }
  function ingest(){
    const {status:s,tele,tickTs,ages}=ctx.state;if(!s||!finite(tickTs))return;
    replay=!!s.replay?.on;
    const stamp=tele.replay?.t_ms,t=replay?(finite(stamp)?stamp/1000:null):tickTs;
    const id=JSON.stringify(replay?['log',s.replay.id,s.replay.file]:['live',s.port,s.protocol,s.reconnects]);
    if(id!==source||(finite(t)&&finite(last)&&t<last)){
      cutoff=source!==null&&!replay?tickTs:-Infinity;
      source=id;last=null;reset();
    }
    mode=replay?'日志回放':String(s.protocol).toLowerCase()==='sim'?'模拟数据':'实时遥测';
    available=!!linkHealth().telemetry&&finite(t);ended=!!s.replay?.finished;
    if(!available){plan();return;}
    last=t;
    for(const {func,key} of fields){
      const frame=replay?tele.replay:tele[func],age=replay?0:ages[func];
      if(!valid(key,frame?.[key])||!finite(age)||age<0||age>2000)continue;
      const sample=t-age/1000;
      // 换源后的首个有效快照属于新来源；历史请求仍以换源时刻为下限。
      if(sample<cutoff&&age<=100&&data.get(key).length===0)data.get(key).push([sample,frame[key]]);
      else put(data.get(key),sample,frame[key]);
    }
    history(t);plan();
  }
  const clock=()=>replay?last:serverNow();
  function pause(){
    if(!finite(last))return;
    if(!frozen)frozen={end:clock(),rows:new Map(fields.map(f=>[f.key,data.get(f.key).slice()]))};
    cursor=frozen.end;plan();
  }
  function draw(){
    const {c,w,h}=fitCanvas(cv);if(w<80||h<40)return;
    const light=ctx.theme()==='light',palette=colors[light?'light':'dark'];
    const muted=light?'#456078':'#9bb3ca',grid=light?'#dce6ef':'#26394c';
    const now=frozen?.end??clock()??0,begin=now-span,rows=frozen?.rows??data;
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
        if(delta!==null&&f.key==='heading_deg')delta=((delta%360+540)%360)-180;
        setText(f.value,delta===null?'—':`Δ${delta>0?'+':''}${delta.toFixed(2)}`);
      }else setText(f.value,fresh?p[1].toFixed(2):'—');
      f.b.style.setProperty('--curve',palette[f.i]);
      if(hidden.has(f.key))continue;
      const list=all.filter(([t])=>t>=begin&&t<=now);
      if(list.length)any=true;
      if(!fresh)stale=true;
      // 航向的绝对值往往远大于横滚和俯仰角。独立刻度避免把小幅姿态变化压成直线。
      const separateHeading=f.key==='heading_deg'&&list.some(p=>Math.abs(p[1])>30);
      const k=split||separateHeading?f.key:f.unit;
      if(!lanes.has(k))lanes.set(k,[]);
      lanes.get(k).push({...f,list,p});
    }
    const laneCount=lanes.size;
    const left=w<390?41:54,right=w-11,top=cursor===null?10:29,bottom=h-23,gap=18;
    stage.style.setProperty('--lanes',laneCount);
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
      for(const field of lane)for(const [,v] of field.list){lo=Math.min(lo,v);hi=Math.max(hi,v);}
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
        drawSeries(c,f.list,f.key==='heading_deg',toX,toY,palette[f.i]);
        const point=cursor!==null?f.p:f.list.at(-1);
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
    setText(hold,frozen?'继续':'暂停');hold.disabled=!any&&!frozen;hold.setAttribute('aria-pressed',String(!!frozen));
    anchor.hidden=!frozen;tools.hidden=!!frozen;setText(anchor,reference===null?'设为 A':'清除 A');
    setText(tracks,split?'合并':'分轨');tracks.setAttribute('aria-pressed',String(split));
    setText(q('[data-feed]'),frozen?`已暂停 · ${mode}`:ended?'回放结束':!live?linkHealth().txt:!any?'等待数据':stale?`${mode} · 部分缺测`:mode);
    setText(q('[data-time]'),reference!==null?(group===0?'B − A · 航向取最短角差':'变化量 B − A'):frozen?`距暂停点 ${(cursor-now).toFixed(2)} s`:w<380?'轻触回看':'点击或拖动回看 · 双击继续');
    cv.dataset.source=mode;cv.dataset.lanes=laneCount;
  }
  groups.onchange=()=>{group=Number(groups.value);save();choose();};
  windowSize.onchange=()=>{span=Number(windowSize.value);save();highWater=null;lastPull=0;generation++;busy=false;limits.clear();release();ingest();};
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
  cv.onpointerdown=e=>{
    if(!e.isPrimary||e.button!==0||!finite(last))return;
    cv.setPointerCapture(e.pointerId);
    if(e.pointerType==='touch')touch=[e.clientX,e.clientY];else pick(e);
  };
  cv.onpointermove=e=>{
    if(!cv.hasPointerCapture(e.pointerId)||!e.isPrimary)return;
    if(touch){
      const dx=Math.abs(touch[0]-e.clientX),dy=Math.abs(touch[1]-e.clientY);
      if(dx<6||dx<=dy)return;
      touch=null;
    }
    pick(e);
  };
  cv.onpointerup=e=>{if(touch&&e.isPrimary&&Math.abs(touch[1]-e.clientY)<7)pick(e);touch=null;};
  cv.onpointercancel=()=>{touch=null;};
  cv.ondblclick=release;
  cv.onkeydown=e=>{
    if(e.key==='Escape'&&frozen){e.stopPropagation();release();}
    if(e.key===' '){e.preventDefault();hold.click();}
    if(!['ArrowLeft','ArrowRight'].includes(e.key)||!finite(last))return;
    e.preventDefault();if(!frozen)pause();
    cursor=Math.max(frozen.end-span,Math.min(frozen.end,cursor+(e.key==='ArrowLeft'?-.1:.1)));plan();
  };
  const off=ctx.onTick(ingest),size=new ResizeObserver(plan),vis=new IntersectionObserver(([entry])=>{inView=entry.isIntersecting;if(inView){highWater=null;ingest();plan();}});
  size.observe(cv);vis.observe(el);
  const timer=setInterval(()=>{if(!frozen&&performance.now()-ctx.state.tickRecvAt>300)plan();},300);
  window.addEventListener('theme',plan);choose();
  return ()=>{active=false;off();vis.disconnect();size.disconnect();clearInterval(timer);cancelAnimationFrame(request);window.removeEventListener('theme',plan);};
}
