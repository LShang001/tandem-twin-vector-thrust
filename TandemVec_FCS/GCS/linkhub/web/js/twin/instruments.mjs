/** @file instruments.mjs @module LinkHub/飞行观测
 * @brief 同帧状态、偏差和带光标的飞行曲线。@details 整段统计只计有效配对，缺测处断线。
 * @frame 存档系姿态、北东下位置，高度向上。@units m、s、deg @ref MOD-002 §0 */
import {metrics, channels, distance, finite, error, stats} from './data.mjs';

const $ = id => document.getElementById(id);
const series = [['reference','#f398e9',[3,4]],['truth','#70d6ff',[]],['estimate','#ffb957',[7,4]]];
const fmt = (x, n=2) => finite(x) ? (Math.abs(x)<.5*10**(-n)?0:x).toFixed(n) : '—';
const get = (f,key) => metrics[key][2](f?.truth) ?? metrics[key][2](f?.estimate) ?? metrics[key][2](f?.reference);
const coaxLabels={front:'电机 1',rear:'电机 2',upper:'滚转摆角',lower:'俯仰摆角'};

/** @brief 统一读数的显示优先级，不对不同来源的数据做混合运算。 */
export function instruments(onMetric) {
  const cards = new Map();
  for (const [key,[name,unit]] of Object.entries(metrics)) {
    $('metric').add(new Option(`${name} (${unit})`, key));
    const card = document.createElement('button');
    card.innerHTML = `<span>${name}</span><div><strong></strong> <small>${unit}</small></div>`;
    card.onclick = () => { $('metric').value = key; onMetric(); };
    $('metrics').append(card);
    cards.set(key,card);
  }
  for(const [key,[name,unit]] of Object.entries(channels)) $('metric').add(new Option(`${name} (${unit})`,key));
  $('metric').onchange = onMetric;

  function show(f, source, key) {
    const coax=f?.vehicle==='coaxial';
    for (const option of $('metric').options) {
      const id=option.value;
      if(!Object.hasOwn(coaxLabels,id)) continue;
      const title=`${coax?coaxLabels[id]:channels[id][0]} (${channels[id][1]})`;
      if (option.text!==title) option.text=title;
    }
    $('time').textContent = f ? `T ${fmt(f.t)} s` : '';
    for (const [id,card] of cards) {
      const value = get(f,id);
      card.hidden = !finite(value);
      if (card.hidden) continue;
      card.setAttribute('aria-pressed',String(id===key));
      card.querySelector('strong').textContent = fmt(value,Math.abs(value)>=1000?0:2);
      card.title = metrics[id][2](f.truth)!=null ? '仿真真值' : metrics[id][2](f.estimate)!=null ? '估计' : '规划参考';
      card.firstElementChild.textContent=metrics[id][0]+(f.truth && card.title==='估计'?' · 估计':'');
    }
    if (!f) { $('details').textContent = '等待有效的位置或姿态样本'; return; }
    const [name,unit,read] = metrics[key] || channels[key];
    let html = '';
    function group(title,rows) {
      const valid=rows.filter(([,x])=>finite(x));
      if (!valid.length) return;
      html += `<h2>${title}</h2>`;
      for (const [label,x,u,precision=2,delta=false] of valid) {
        html += `<div class="kv${delta?' delta':''}"><span>${label}</span><b>${fmt(x,precision)} ${u}</b></div>`;
      }
    }
    if (metrics[key]) group(name, [['规划',read(f.reference),unit],['真值',read(f.truth),unit],['估计',read(f.estimate),unit],
      ['跟踪差 · 真值 − 规划',error(f,key,true),unit,3,true],['估计差 · 估计 − 真值',error(f,key),unit,3,true]]);
    group('位置对照', [['三维跟踪偏差',distance(f.truth,f.reference),'m',4,true],
      ['三维估计偏差',distance(f.truth,f.estimate),'m',4,true]]);
    const a = f.act;
    if (a && f.pilot) group('执行机构 · 模型实际响应',[
      ['旋翼 1',a.motor1_pct,'%',1],['旋翼 2',a.motor2_pct,'%',1],
      ['滚转摆角',a.roll_deg,'°'],['俯仰摆角',a.pitch_deg,'°']]);
    else if (a) group(f.physics?'执行机构 · 相对转速':source==='sil'?'执行机构 · 指令':'执行机构 · 输出',[
      [coax?'电机 1':'前电机',a.front_pct,'%',1],[coax?'电机 2':'尾电机',a.rear_pct,'%',1],
      [coax?'滚转摆角':'上摆',a.upper_deg,'°'],[coax?'俯仰摆角':'下摆',a.lower_deg,'°']]);
    if (coax && a) html+='<p class="empty">双桨动画表示相对变化，电机编号与上下桨的对应关系待实物核对。</p>';
    if (f.physics) group('物理模型', [['质量',f.physics.mass_kg,'kg',3],['双发推力和',f.physics.thrust_n,'N'],['动压',f.physics.q_pa,'Pa']]);
    if (f.wind) group('风速',[['北向',f.wind[0],'m/s'],['东向',f.wind[1],'m/s'],['向下',f.wind[2],'m/s']]);
    const pose=f.truth || f.estimate;
    const note = !pose ? '仅规划轨迹，尚无跟踪结果。' : !pose.rpy?.every(finite) ? '缺少完整姿态，仅显示位置标记。' :
      !pose.p?.every(finite) ? '水平定位不完整，仅展示可用姿态和高度。' : '';
    $('details').innerHTML = html + (note ? `<p class="empty">${note}</p>` : '');
  }
  return {show};
}

/** @brief 仅在更换数据、通道或显示尺寸时重绘静态底图，普通播放只移动游标。 */
export function makeChart(canvas, seek) {
  const base = document.createElement('canvas');
  let cache, start=0, span=1, width=1, height=1;
  const left=52, right=21, upper=10, bottom=21;
  const at = event => {
    const u = (event.clientX-canvas.getBoundingClientRect().left-left)/(width-left-right);
    seek(start+Math.max(0,Math.min(1,u))*span);
  };
  canvas.onpointerdown = e => {canvas.setPointerCapture(e.pointerId); at(e);};
  canvas.onpointermove = e => {if (canvas.hasPointerCapture(e.pointerId)) at(e);};
  const x = t => left+(t-start)*(width-left-right)/span;
  function draw(frames, frame, key, revision) {
    const dpr=Math.min(2,devicePixelRatio || 1);
    width=canvas.clientWidth; height=canvas.clientHeight;
    if (width<110 || height<34) return;
    const token = `${width}/${height}/${dpr}/${revision}/${key}`;
    if (token!==cache) {
      cache=token;
      canvas.width=base.width=Math.round(width*dpr);canvas.height=base.height=Math.round(height*dpr);
      const ctx=base.getContext('2d');ctx.scale(dpr,dpr);
      const solo=channels[key];
      const [,unit,read]=solo || metrics[key];
      const value=(f,type)=>solo ? (type==='truth'?read(f):null) : read(f[type]);
      $('truthKey').textContent=solo?(frame?.vehicle==='coaxial'?coaxLabels[key]??solo[0]:solo[0]):'真值';
      let lo=Infinity, hi=-Infinity;
      start=frames[0]?.t || 0;span=Math.max(.01,(frames.at(-1)?.t ?? start)-start);
      for (const [type] of series) {
        let count=0;
        for (const f of frames) {
          const v=value(f,type);
          if (finite(v)) {lo=Math.min(lo,v);hi=Math.max(hi,v);count++;}
        }
        $(`${type}Key`).hidden=!count;
      }
      const tracking=frames.some(f=>f.reference && f.truth);
      const sample=stats(frames,key,tracking);
      const title=solo ? (key==='tracking'?'跟踪 RMSE':key==='navigation'?'估计 RMSE':'RMS') : tracking?'跟踪 RMSE':'估计 RMSE';
      $('stats').textContent=sample ? `${title} ${fmt(sample.rms,3)} ${unit} · 峰值 ${fmt(sample.peak,3)} ${unit} · n=${sample.count}` : frames.length ? `${frames.length} 帧` : '';
      ctx.font='12px Consolas, monospace';ctx.fillStyle='#a9b9ca';
      if (lo===Infinity) {
        ctx.textAlign='center';ctx.fillText('暂无该通道数据',width/2,height/2);
      } else {
        const margin=Math.max(.0001,(hi-lo)*.1);lo-=margin;hi+=margin;
        const y=v=>upper+(hi-v)*(height-bottom-upper)/(hi-lo);
        const ticks=Math.max(1,Math.min(4,Math.floor((height-bottom-upper)/20)));
        ctx.strokeStyle='#314153';ctx.lineWidth=1;ctx.textAlign='right';
        for (let i=0;i<=ticks;i++) {
          const n=lo+(hi-lo)*i/ticks;
          ctx.fillText(fmt(n,hi-lo>100?0:hi-lo>2?1:hi-lo>.05?2:4),left-7,y(n)+4,left-8);
          ctx.beginPath();ctx.moveTo(left,y(n));ctx.lineTo(width-right,y(n));ctx.stroke();
        }
        ctx.textAlign='center';
        const times=Math.max(1,Math.min(10,Math.floor((width-left-right)/88)));
        for(let i=0;i<=times;i++) {
          const t=start+span*i/times;
          ctx.fillText(`${fmt(t,span>10?1:2)}s`,x(t),height-3,Math.min(76,i===times?2*right:76));
        }
        for (const [type,color,dash] of series) {
          ctx.strokeStyle=color;ctx.lineWidth=type==='reference'?2.6:1.8;ctx.setLineDash(dash);ctx.beginPath();
          let last=null, prev=null;
          for (const f of frames) {
            const v=value(f,type);
            if (!finite(v)) {last=null; continue;}
            const cut=last===null || f.t-last>1.5 || (unit==='°' && Math.abs(v-prev)>180);
            if (cut) ctx.moveTo(x(f.t),y(v)); else ctx.lineTo(x(f.t),y(v));
            last=f.t;prev=v;
          }
          ctx.stroke();
        }
      }
    }
    const ctx=canvas.getContext('2d');ctx.clearRect(0,0,canvas.width,canvas.height);ctx.drawImage(base,0,0);
    if (!frame) return;
    ctx.save();ctx.scale(dpr,dpr);ctx.strokeStyle='#edf7ff';ctx.beginPath();
    ctx.moveTo(x(frame.t),upper-3);ctx.lineTo(x(frame.t),height-bottom);ctx.stroke();ctx.restore();
  }
  return draw;
}
