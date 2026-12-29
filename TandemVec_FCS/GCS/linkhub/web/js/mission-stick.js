/** @file mission-stick.js @module LinkHub/触屏控制
 * @brief 独立跟踪左右两个指针，只发送有界的机身前右与升降杆量。移动事件只更新最近值。
 * @frame NED 垂直取反，右盘上前右移，左盘仅升降
 * @units 归一化千分数、m/s @ref PROTOCOL-001
 */
export function controls(root,onChange,onExit){
  const area=root.querySelector('[data-m=sticks]');
  const pad=(name,label,labels)=>`<div class="ms-dial-block"><strong>${label}</strong>
    <div class="ms-dial" data-stick="${name}" aria-label="${label}">
      ${labels.map((t,i)=>`<span class="axis-${i}">${t}</span>`).join('')}
      <i class="ms-center"></i><i class="ms-thumb"></i>
    </div><output>0.00 m/s</output></div>`;
  area.innerHTML=`<div class="ms-stick-head"><strong data-link>等待授权</strong><button data-scale>精细 ×0.4</button>
    <button data-wide>大屏操控</button><button data-return disabled>返航</button><button class="ms-danger" data-exit>退出任务</button></div>
    <div class="ms-bearing"><span>机头航向 <b data-yaw>—</b></span><span>向前跟随机头 · 向右侧移</span></div>
    <div class="ms-feedback"><span>地图位置 m</span><span>北 <b>—</b></span><span>东 <b>—</b></span><span>上 <b>—</b></span><span>往返 <b>—</b> ms</span></div>
    <div class="ms-dials">${pad('lift','升降',['升','','降',''])}${pad('horizontal','机身平移',['前','右','后','左'])}</div>
    <div class="ms-stick-bottom"><span>松手停移<span> · 双指可同时操作</span></span><span>杆量 ‰　<output data-axes>前 0　右 0　上 0</output></span></div>`;
  const pads=[...area.querySelectorAll('[data-stick]')],thumbs=pads.map(el=>el.querySelector('.ms-thumb'));
  const ids=[null,null];let vector=[0,0,0],available=false,fine=true,scale=0.4;
  const wide=area.querySelector('[data-wide]'),gain=area.querySelector('[data-scale]'),exit=area.querySelector('[data-exit]');
  const axes=area.querySelector('[data-axes]'),bearing=area.querySelector('[data-yaw]');
  const metrics=area.querySelectorAll('.ms-feedback b');
  const axisText=(value,positive,negative)=>(value<0?negative:positive)+' '+Math.abs(value);
  function size(value){
    area.classList.toggle('wide',value);wide.textContent=value?'收起':'大屏操控';
    if(value)area.parentElement.open=true;
  }
  function paint(){
    const [forward,right,u]=vector;
    // 指令保持有符号的前、右、上，显示时直接写出相反方向，避免飞手心算负号。
    axes.textContent=[axisText(forward,'前','后'),axisText(right,'右','左'),axisText(u,'上','下')].join('　');
    pads[0].nextElementSibling.textContent=(u*.0003).toFixed(2)+' m/s';
    pads[1].nextElementSibling.textContent=(Math.hypot(forward,right)*.0005).toFixed(2)+' m/s';
    gain.disabled=wide.disabled=ids.some(x=>x!==null);
  }
  function drive(i,x,y,notify=true){
    if(!i)x=0;
    const radius=Math.hypot(x,y),limit=Math.max(1,radius);
    x/=limit;y/=limit;
    // @formula 中心 9% 死区，零速附近使用线性与三次混合，圆周等速。@ref PROTOCOL-001
    const r=Math.max(0,(Math.min(1,radius)-.09)/.91);
    const mag=scale*(.4*r+.6*r*r*r)*1000/Math.max(.001,Math.min(1,radius));
    const next=vector.slice();
    if(i){next[0]=Math.round(-y*mag);next[1]=Math.round(x*mag);}else next[2]=Math.round(-y*mag);
    thumbs[i].style.left=50+39*x+'%';thumbs[i].style.top=50+39*y+'%';
    const changed=next.some((v,j)=>v!==vector[j]);vector=next;paint();
    if(notify&&changed)onChange(next.slice(),ids[i]===null);
  }
  function reset(){
    for(let i=0;i<2;i++){
      const id=ids[i];ids[i]=null;
      if(id!==null && pads[i].hasPointerCapture(id))pads[i].releasePointerCapture(id);
      drive(i,0,0,false);
    }
  }
  pads.forEach((el,i)=>{
    const move=ev=>{
      if(ids[i]!==ev.pointerId||!available)return;
      const rect=el.getBoundingClientRect();
      drive(i,((ev.clientX-rect.left)/rect.width-.5)/.39,((ev.clientY-rect.top)/rect.height-.5)/.39);
    };
    el.oncontextmenu=e=>e.preventDefault();
    el.onpointerdown=ev=>{
      if(!available||ids[i]!==null||ev.button!==0)return;
      ev.preventDefault();el.setPointerCapture(ev.pointerId);ids[i]=ev.pointerId;move(ev);
    };
    el.onpointermove=move;
    el.onpointerup=el.onpointercancel=el.onlostpointercapture=ev=>{
      if(ids[i]!==ev.pointerId)return;
      ids[i]=null;drive(i,0,0);
    };
  });
  wide.onclick=()=>size(!area.classList.contains('wide'));
  gain.onclick=()=>{fine=!fine;scale=fine?.4:1;gain.textContent=fine?'精细 ×0.4':'标准 ×1';};
  area.querySelector('[data-return]').onclick=()=>root.querySelector('[data-m=rtl]').click();
  exit.onclick=()=>{reset();onExit();};
  area.parentElement.ontoggle=()=>{if(!area.parentElement.open){size(false);if(ids.some(id=>id!==null)){reset();onChange([0,0,0],true);}}};
  return {
    paint(on,source,canStop,position,delay,heading){
      const compass=['北','东北','东','东南','南','西南','西','西北'];
      const valid=Number.isFinite(heading);
      bearing.textContent=valid?`${String(Math.round(heading)%360).padStart(3,'0')}° ${compass[Math.round(heading/45)%8]}`:'—';
      metrics.forEach((b,i)=>{const v=i<3?position?.[i]:delay; b.textContent=Number.isFinite(v)?v.toFixed(i<3?2:0):'—';});
      available=on;exit.disabled=!canStop;area.querySelector('[data-link]').textContent=source;
      area.classList.toggle('enabled',on);if(!on){reset();if(!canStop)size(false);}
    },
    reset,
    get held(){return ids.some(id=>id!==null);}
  };
}
