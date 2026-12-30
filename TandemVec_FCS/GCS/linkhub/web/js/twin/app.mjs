/** @file app.mjs @module LinkHub/飞行数字孪生工作台
 * @brief 原站遥测、物理仿真、固件 SIL、HIL 和规划结果使用同一回看光标。
 * @details 独立来源各有时钟，切换时释放连接和在途结果。暂停只影响观察端，不控制设备。
 * @frame NED 与存档系。@units s、m、m/s、deg @ref MOD-002 §0 */
import {metrics, channels, vehicles, finite, telemetry, indexAt, guidanceCsv, validateFrames} from './data.mjs';
import {pilotPanel, loadTraining, showPilot, visualFrame} from './pilot.mjs';
import {instruments, makeChart} from './instruments.mjs';

const $ = id => document.getElementById(id);
const query = new URLSearchParams(location.search);
const embedded = query.has('embedded');
document.body.classList.toggle('embedded',embedded);
const sources = {studio:'模型机库',live:'实时遥测',virtual:'物理仿真',sil:'固件 SIL',hil:'HIL 回读',pilot:'HIL 台架',plan:'规划与制导',external:'外部仿真',file:'离线回放'};
const pageTitle=document.title;
const hangarModels={
  coaxial:{
    subtitle:'底置双旋翼 · 开放式机架', file:'LinkHub-Coaxial.glb',
    views:{
      profile:['整机外观','碳管机架与四腿布局'],
      battery:['顶部电池舱','镂空托架、绑带与顶圈'],
      electronics:['航电舱','双层板卡、天线与线束'],
      chassis:['着陆腿座','白色连接座与开窗护筒'],
      rotors:['底置共轴双桨','共用摆座、桨毂与对转桨叶']
    }
  },
  tandem:{
    subtitle:'上下双旋翼 · 独立摆座', file:'LinkHub-Tandem.glb',
    views:{
      profile:['整机外观','上下双发与三腿布局'],
      battery:['上端电机齿轮','上摆座、传动齿轮与桨毂'],
      electronics:['飞控与电源','飞控板、供电模块与线束'],
      chassis:['三腿座','支腿、连接座与斜撑'],
      rotors:['下端电机齿轮','下摆座、传动齿轮与桨毂']
    }
  }
};
let spin=false, hangarKind='coaxial';
const streaming = () => ['live','hil','pilot','external'].includes(source);
let pilotFinished=false, lastChart=-Infinity, lastPanel=-Infinity;
let source, generation=0, revision=0, frames=[], index=0, cursor=0, playing=false, edge=false;
let scene, transport, job, stopFeed, lastPaint=0, prev=performance.now(), lastFrame, label='', config={}, feedState='';
let session='', epoch=null, lastArrival=0, camera='follow', stale=false, priorKey='', lastRender=0, trail=[];
const panel=instruments(()=>{lastFrame=null;});
const chart=makeChart($('chart'),seek);
const status = (text,level='') => { $('status').textContent=text; $('status').dataset.level=level; };
const notice = text => { $('notice').textContent=text; $('notice').hidden=!text; };
const sourceName = f => f?.planner ? `${f.planner.toUpperCase()} · ${f.tracker?.toUpperCase() || ''}` : '';
function chooseCamera(mode) {
  camera=mode;
  $('plate').hidden=mode!=='profile';
  for (const btn of document.querySelectorAll('[data-camera]')) btn.setAttribute('aria-pressed',String(mode===btn.dataset.camera));
  scene?.setCamera(mode);
}
// 机库只检视模型。切换机型或停止演示立即重绘，导出也从当前场景取机体。
function drawHangar(now=performance.now()) {
  if (!scene || source!=='studio') return;
  const root=scene.inspectModel(now/1000,spin,hangarKind,$('hangarSweep').checked,$('bareMotor').getAttribute('aria-pressed')==='true');
  lastRender=now;
  $('glb').toggleAttribute('disabled',!root);
  return root;
}
function selectModel(kind) {
  hangarKind=kind;
  $('bareMotor').hidden=kind!=='tandem';
  $('bareMotor').setAttribute('aria-pressed','false');
  $('spin').textContent='双桨慢转';
  const model=hangarModels[kind], name=vehicles[kind];
  document.title=`${name} · ${pageTitle}`;
  document.querySelector('#plate b').textContent=name;
  document.querySelector('#plate span').textContent=model.subtitle;
  $('coaxRun').textContent=`进入${name} SIL`;
  $('glb').textContent=`导出${name} · GLB`;
  for (const btn of document.querySelectorAll('[data-hangar-model]'))
    btn.setAttribute('aria-pressed',String(btn.dataset.hangarModel===kind));
  for (const btn of $('presets').querySelectorAll('[data-camera]')) {
    const [title,detail]=model.views[btn.dataset.camera];
    const small=document.createElement('small');
    small.textContent=detail;
    btn.querySelector('span').replaceChildren(title,small);
  }
  notice('');
  chooseCamera('profile');
  drawHangar();
}
function setReference() {
  if (!scene) return;
  const stride=Math.ceil(frames.length/9999) || 1;
  const path=[];
  for (let i=0;i<frames.length;i+=stride) {
    if (i && frames[i].t-frames[i-stride].t>1.5) path.push(null);
    path.push(frames[i].reference?.p || null);
  }
  if (frames.length && (frames.length-1)%stride) path.push(frames.at(-1).reference?.p);
  scene.setReference(path);
}
async function initScene() {
  try {
    const {createScene} = await import('./scene.mjs');
    scene=createScene($('viewport'));
    chooseCamera(camera);setReference();lastFrame=null;
  } catch (e) {
    $('hint').textContent=`三维显示不可用 · ${e.message}`;
    $('hint').style.display='block';
    document.querySelector('.cameras').hidden=true;
  }
}

function clear() {
  frames=[]; trail=[]; index=0; cursor=0; revision++; playing=false; edge=streaming(); stale=false;
  lastFrame=null; session=''; epoch=null; lastArrival=performance.now();feedState='';
  showPilot(null);pilotFinished=false;lastChart=lastPanel=-Infinity;
  $('flightEvents').hidden=true;$('edge').hidden=!streaming();
  $('identity').textContent=''; $('origin').textContent=''; $('save').disabled=true;
  $('metric').value='alt';scene?.reset();notice('');
  for(const option of $('metric').options) option.hidden=false;
}
function disconnect() {
  generation++; stopFeed?.();stopFeed=null;
  transport?.abort();transport=new AbortController();
  job?.terminate();job=null;
}
function showFields(...names) {
  for (const node of $('settings').querySelectorAll('label')) {
    node.hidden=!names.includes(node.id.replace('Field',''));
    node.querySelector('input,select').disabled=node.hidden;
  }
}
function choices(map) {
  $('scenario').replaceChildren(...Object.entries(map).map(([key,name])=>new Option(name,key)));
}
function configure() {
  const vehicle=$('vehicle').value, edf=vehicle==='edf';
  $('run').hidden=!['virtual','plan','sil'].includes(source);
  $('run').disabled=false; $('edge').hidden=!streaming();
  $('run').textContent=source==='sil'?'运行 SIL':source==='plan'?'计算轨迹':'运行仿真';
  showFields();
  if (source==='virtual') {
    choices({transfer:'升高与横移',hover:'悬停定高',cruise:'配平巡航'});
    $('seconds').value=30; $('altitude').value=8;$('altLabel').textContent='目标高度';
    showFields('scenario','alt','payload','seconds');
    $('context').textContent='纵列双发 · 六自由度 RK4 · 未标定模型';
  } else if (source==='sil') {
    choices(edf?{altitude:'定高',manual:'手动阶跃'}:{leg:'定高后向北平移',altitude:'定高',position:'定点'});
    $('seconds').value=40;
    showFields('vehicle','scenario',...edf?[]:['seconds','seed','wind']);
    $('context').textContent=edf?'固定 40 s · 1 Hz 输出 · 手动模式无定高':'导航与控制闭环 · 扰动窗口 20–25 s';
  } else if (source==='plan') {
    choices({circle:'圆形',figure8:'八字',square:'方形'});
    showFields('planner','tracker','scenario');
    $('context').textContent='标称运动学模型 · 制导联仿可直接导入 CSV';
  } else if (source==='live') {
    showFields('vehicle');
    $('context').textContent='沿用地面站连接与记录回放 · 手选机型仅改变外观 · 暂停只冻结本页';
  } else if (source==='file') $('context').textContent='本地文件 · 只读回放';
  else $('context').textContent=source==='hil'?'仅读取台架回传 · 不占用串口 · 暂停只冻结本页':'接收制导桥或外部仿真器的本机推送 · 暂停只冻结本页';
}
function select(next) {
  if (source==='studio' && next==='sil') $('vehicle').value=hangarKind;
  disconnect();source=next;clear();config={};label='';
  document.body.classList.toggle('studio',source==='studio');
  document.body.classList.toggle('pilot',source==='pilot');
  document.body.classList.remove('pilot-replay');
  $('pilotBar').hidden=source!=='pilot';
  spin=false;$('spin').setAttribute('aria-pressed','false');
  $('hangarSweep').checked=false;
  $('glb').disabled=true;
  for(const btn of document.querySelectorAll('[data-source]')) btn.setAttribute('aria-pressed',String(btn.dataset.source===source));
  configure();
  if (next==='studio') return selectModel(hangarKind);
  document.title=pageTitle;
  chooseCamera(next==='plan'?'top':'follow');
  if (source==='pilot') {
    status('HIL · 待机','wait');
    const current=generation;
    stopFeed=pilotPanel({reset(mode){clear();label=(mode==='auto'?'自动':'真遥控')+' HIL · 六自由度仿真';status('连接中','wait');},
      receive(rows,sid){
        if(current!==generation)return;
        session=sid;feedState=rows.at(-1)?.pilot?.automatic?'自动 HIL · SIM':'真遥控 · SIM';lastArrival=performance.now();stale=false;append(rows);
      },finish(r){
        pilotFinished=true;$('edge').hidden=true;
        feedState=r.locked?'训练结束 · 已上锁':'训练中断 · 锁定未确认';
        status(feedState,'wait');edge=false;lastFrame=null;
      },notice,replay:openTraining});
    return;
  }
  if (streaming()) {
    status(`等待${sources[source]}`,'wait');
    notice(source==='live'?'请在 LinkHub 工作台连接遥测或开始回放':`等待${sources[source]}\n本机观测入口 /api/twin/${source}`);
    if (source==='live') connectLive(generation); else observe(generation);
  } else if (source!=='file') run();
}

/** @brief 先验证完整试验，错误时不把上一项的结果当作本次运行。 */
function replay(rows, description, options) {
  const checked=validateFrames(rows);
  clear();frames=checked;label=description;config=options;
  document.body.classList.toggle('pilot-replay',!!frames[0].pilot);
  cursor=frames[0].t;playing=frames.length>1;revision++;prev=performance.now();
  for(const option of $('metric').options) {
    const key=option.value;
    option.hidden=!frames.some(f=>channels[key] ? finite(channels[key][2](f)) :
      [f.truth,f.estimate,f.reference].some(p=>finite(metrics[key][2](p))));
  }
  if (frames[0]?.pilot) markEvents(options);
  if (frames.some(f=>f.reference)) { $('metric').value='e';chooseCamera('top');setReference(); }
  if ($('metric').selectedOptions[0]?.hidden) $('metric').value=[...$('metric').options].find(o=>!o.hidden)?.value || 'alt';
  $('save').disabled=false;
}
async function request(path,options={}) {
  const response=await fetch(`/api/twin/${path}`,{cache:'no-store',signal:transport.signal,...options});
  const body=await response.json();
  if (!response.ok) throw Error(body.error || body.detail || `请求失败 ${response.status}`);
  return body;
}
function run() {
  if (!['virtual','sil','plan'].includes(source) || !$('settings').reportValidity()) return;
  disconnect();clear();
  const current=generation;
  $('run').disabled=true;
  const scenario=$('scenario').value;
  const title=$('scenario').selectedOptions[0].text;
  const seconds=Number($('seconds').value),vehicle=$('vehicle').value;
  status(`${sources[source]} · 正在计算`,'wait');
  const fail=message=>{
    if (current!==generation) return;
    status('本次运行未完成','wait'); notice(message);$('run').disabled=false;
  };
  if (source==='virtual') {
    const options={scenario,seconds,altitude:Number($('altitude').value),payload:scenario==='cruise'?0:Number($('payload').value)};
    job=new Worker(new URL('./worker.mjs',import.meta.url),{type:'module'});
    job.onerror=e=>fail(e.message || '仿真计算层加载失败');
    job.onmessage=({data})=>{
      if (current!==generation) return;
      job.terminate();job=null;$('run').disabled=false;
      if (data.error) return fail(data.error);
      try { replay(data.frames,`${title} · RK4 · ${options.altitude} m`,options); }
      catch(e) { fail(e.message); }
    };
    job.postMessage(options);
    return;
  }
  const plan=source==='plan', edf=vehicle==='edf';
  const options=plan?{path:scenario,planner:$('planner').value,tracker:$('tracker').value}:
    {vehicle,scenario,seconds:edf?40:seconds,seed:edf?1:Number($('seed').value),wind:edf?0:Number($('wind').value)};
  const description=plan ? `${$('planner').selectedOptions[0].text} · ${title} · ${options.tracker==='mpc'?'MPC 标称响应':'仅规划'}` :
    `${title} · ${edf?'1 Hz':`种子 ${options.seed} · ${options.wind} m/s²`}`;
  request('status').then(info=>{
    if (current!==generation) return;
    const capability=info[source];
    if (!info.local) throw Error('请在运行 LinkHub 的电脑上发起计算，其他设备可导入回放或查看观测流');
    if (!capability.available || (!plan && !capability.vehicles.includes(vehicle)) ||
        (plan && (!capability.planners.includes(options.planner) || !capability.trackers.includes(options.tracker))))
      throw Error(capability.detail || '未安装所选模型的运行环境');
    return request(source,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(options)});
  }).then(data=>{
    if (current!==generation) return;
    replay(data.frames,description,data.config);$('run').disabled=false;
  }).catch(e=>fail(e.message));
}

function append(rows) {
  if (!rows.length) return;
  frames.push(...rows);
  if (frames.length>6000) frames.splice(0,frames.length-6000);
  if (edge) cursor=frames.at(-1).t;
  else cursor=Math.max(frames[0].t,cursor);
  index=indexAt(frames,cursor);revision++;
  if (rows.some(f=>f.reference)) setReference();
  $('save').disabled=false;notice('');
}
function connectLive(current) {
  let ws, retry;
  function connect() {
    if (current!==generation) return;
    ws=new WebSocket(`${location.protocol==='https:'?'wss':'ws'}://${location.host}/ws`);
    ws.onmessage=event=>{
      if (current!==generation) return;
      const tick=JSON.parse(event.data);
      const data=telemetry(tick,$('vehicle').value);
      if (!data) { if (frames.length) stale=true; return; }
      const {frame,source:name,replay:recorded}=data;
      if (data.session!==session || (epoch!==null && frame.t < epoch+(frames.at(-1)?.t || 0)-.5)) {
        clear();session=data.session;epoch=frame.t;config={epoch_s:epoch};
      }
      label=name;feedState=recorded?(tick.status.replay.finished?'地面站回放结束':'地面站回放'):tick.status?.hil?name:'实时遥测';
      frame.t-=epoch;
      if (frame.t<0 || frame.t<=(frames.at(-1)?.t??-1)+.0001) return;
      lastArrival=performance.now()-data.age;stale=false;append([frame]);
    };
    ws.onclose=()=>{if(current===generation) {stale=true;retry=setTimeout(connect,1500);}};
  }
  stopFeed=()=>{clearTimeout(retry);ws?.close();};connect();
}
function observe(current) {
  let after=0, timer;
  async function poll() {
    try {
      const data=await request(`${source}?session=${encodeURIComponent(session)}&after=${after}`);
      if (current!==generation) return;
      if (data.reset) clear();
      after=data.cursor;session=data.session;
      if (data.frames.length) {
        const batch=validateFrames(data.frames);
        const f=batch.at(-1);
        label=sourceName(f) || ({simple:'简化模型',dll:'六自由度模型',static:'开环读数'})[f.plant] || sources[source];
        feedState=sources[source];append(batch);
      }
      if (data.age!=null) {lastArrival=performance.now()-data.age*1000;stale=data.age>1.5;}
    } catch(e) {
      if (current!==generation) return;
      stale=true;if (!frames.length) notice(e.message);
    }
    if (current===generation) timer=setTimeout(poll,document.hidden?500:70);
  }
  stopFeed=()=>clearTimeout(timer);poll();
}

function seek(t) {
  if (!frames.length) return;
  edge=false;playing=false;cursor=Math.max(frames[0].t,Math.min(t,frames.at(-1).t));
  index=indexAt(frames,cursor);lastFrame=null;
}
function playback() {
  if (!frames.length) return;
  if (edge) {seek(frames[index].t);return;}
  if (!playing && index===frames.length-1) seek(frames[0].t);
  playing=!playing;prev=performance.now();
}
function animate(now) {
  const elapsed=(now-prev)/1000;prev=now;
  if (source==='studio') {
    if (now-lastRender>=30) drawHangar(now);
    requestAnimationFrame(animate);return;
  }
  const end=frames.at(-1)?.t??0;
  if (playing) {
    cursor=Math.min(end,cursor+elapsed*parseFloat($('rate').value));
    if(cursor>=end) playing=false;
    index=indexAt(frames,cursor);
  }
  const frame=frames[index];
  const pilotLive=source==='pilot' && !pilotFinished && edge;
  const pilotStale=pilotLive && now-lastArrival>250;
  if (scene && (lastFrame!==frame || now-lastRender>=32 || (frame?.pilot && (pilotLive||playing)))) {
    lastRender=now;
    if (lastFrame!==frame || priorKey!==$('metric').value) {
      trail=[];
      const skip=Math.max(1,Math.ceil((index+1)/1199));
      for(let i=index;i>=0;i-=skip) {
        if (i!==index && frames[i+skip].t-frames[i].t>1.5) trail.push(null);
        trail.push(frames[i]);
      }
      trail.reverse();
    }
    // 屏幕只在两个已到达样本之间插值。实时画面保留一个 50 Hz 样本，回放不改原始读数。
    let display=frame;
    if(pilotLive && index>0 && frame?.pilot && !pilotStale){
      const a=frames[index-1];display=visualFrame(a,frame,a.t+Math.max(0,now-lastArrival)/1000);
    }else if(playing && frame?.pilot && frames[index+1])display=visualFrame(frame,frames[index+1],cursor);
    scene.render(display,trail);
  }
  if (lastFrame!==frame || now-lastPaint>=100 || priorKey!==$('metric').value) {
    const key=$('metric').value;
    if (!embedded) {
      if(frame?.pilot) showPilot(frame,pilotLive,pilotStale);
      if ((!pilotLive || now-lastPanel>=75 || key!==priorKey || !lastFrame) && (frame!==lastFrame || key!==priorKey)) {
        panel.show(frame,source,key);lastPanel=now;
      }
      if (!pilotLive || now-lastChart>=55 || key!==priorKey || !lastFrame) {
        chart(frames,frame,key,revision);lastChart=now;
      }
      $('play').textContent=playing||edge?'暂停':frame && index===frames.length-1?'重播':'播放';
      $('edge').disabled=edge;
      $('play').disabled=$('step').disabled=$('seek').disabled=!frame;
      $('seek').min=frames[0]?.t??0;$('seek').max=end;$('seek').value=frame?.t??0;
      $('clock').textContent=`${(frame?.t??0).toFixed(2)} / ${end.toFixed(2)} s`;
    }
    if (frame) {
      const paused=streaming() && !edge && !pilotFinished;
      const lost=streaming() && (stale || pilotStale || now-lastArrival>1500);
      const ended=feedState==='地面站回放结束';
      const flag=pilotFinished?feedState:paused?(lost?'离线回看':'本地回看'):ended?feedState:lost?'已断流 · 最后样本':streaming()?feedState:
        `${sources[source]} · ${playing?'播放中':index===frames.length-1?'已结束':'已暂停'}`;
      status(flag,lost||paused?'wait':edge?'live':'');
      $('identity').textContent=`${vehicles[frame.vehicle]} · ${label}`;
      const pose=frame.truth || frame.estimate || frame.reference;
      const missing=pose?.p?.every(finite)?'':' · 无完整定位';
      $('origin').textContent=`${frame.truth?'仿真真值':frame.estimate?'导航估计':'规划参考'} · T ${frame.t.toFixed(2)} s${missing}`;
    }
    lastFrame=frame;priorKey=key;lastPaint=now;
  }
  requestAnimationFrame(animate);
}

$('settings').onsubmit=e=>{e.preventDefault();run();};
$('vehicle').onchange=()=>{
  if (source==='live') { clear();status('等待遥测','wait'); }
  else if (source==='sil') configure();
};
$('scenario').onchange=()=>{
  if(source!=='virtual') return;
  const cruise=$('scenario').value==='cruise';
  $('altLabel').textContent=cruise?'初始高度':'目标高度';
  $('altitude').value=cruise?25:8;
  $('payloadField').hidden=$('payload').disabled=cruise;
};
for(const btn of document.querySelectorAll('[data-source]')) btn.onclick=()=>{if (source!==btn.dataset.source) select(btn.dataset.source);};
for(const btn of document.querySelectorAll('[data-camera]')) btn.onclick=()=>chooseCamera(btn.dataset.camera);
$('home').onclick=()=>chooseCamera(camera);
$('center').onclick=()=>chooseCamera(camera);
for (const btn of document.querySelectorAll('[data-hangar-model]')) btn.onclick=()=>{
  if (btn.dataset.hangarModel!==hangarKind) selectModel(btn.dataset.hangarModel);
};
$('spin').onclick=()=>{spin=!spin;$('spin').setAttribute('aria-pressed',String(spin));drawHangar();};
$('hangarSweep').onchange=()=>drawHangar();
$('bareMotor').onclick=()=>{
  const bare=$('bareMotor').getAttribute('aria-pressed')!=='true';
  $('bareMotor').setAttribute('aria-pressed',String(bare));
  $('spin').textContent=bare?'电机慢转':'双桨慢转';
  if(bare && !['battery','rotors'].includes(camera)) chooseCamera('battery');
  drawHangar();
};
$('coaxRun').onclick=()=>select('sil');
$('glb').onclick=async()=>{
  const current=generation, kind=hangarKind;
  try {
    const {exportModel}=await import('./export-model.mjs');
    // 动态加载期间如果已经换机或离开机库，取消这次下载。
    if (current!==generation || kind!==hangarKind) return;
    const root=drawHangar();
    if (!root) return;
    const a=document.createElement('a');
    a.href=URL.createObjectURL(exportModel(root));a.download=hangarModels[kind].file;
    a.click();setTimeout(()=>URL.revokeObjectURL(a.href),5000);
  } catch(e) {
    if (current===generation && kind===hangarKind) notice(`导出失败 · ${e.message}`);
  }
};
$('full').onclick=()=>document.fullscreenElement?document.exitFullscreen():document.documentElement.requestFullscreen();
$('play').onclick=playback;
$('step').onclick=()=>seek(frames[Math.min(index+1,frames.length-1)]?.t);
$('seek').oninput=()=>seek(Number($('seek').value));
$('edge').onclick=()=>{if(frames.length) seek(frames.at(-1).t);edge=true;};
function markEvents(options){
  const list=$('flightEvents');list.hidden=false;list.replaceChildren();
  const labels=[frames[0]?.pilot?.automatic?'自动 HIL 记录':'真遥控 HIL 记录',`${options.samples||frames.length} 帧`,options.stride>1?`三维每 ${options.stride} 帧取样`:'原频'];
  $('context').textContent=labels.join(' · ');
  const events=options.events||[];
  const add=(text,t)=>{const el=document.createElement('button');el.textContent=`${text}  ${t.toFixed(1)}s`;el.onclick=()=>seek(t);list.append(el);};
  for(const ev of events.slice(0,80)) add(ev.text,ev.t);
  add('末帧',frames.at(-1).t);
}
async function openTraining(file){
  select('file');
  const current=generation;
  try{
    const name=typeof file==='string'?file:file.name;
    notice('读取训练记录…');
    const {frames:rows,...info}=await loadTraining(file,transport.signal);
    if(current!==generation)return;
    replay(rows,name,info);
  }catch(e){if(current===generation)notice(`回放失败 · ${e.message}`);}
}
$('load').onclick=()=>$('file').click();
$('file').onchange=async()=>{
  const file=$('file').files[0];if (!file) return;
  $('file').value='';const current=generation;
  try {
    if (/\.csv$/i.test(file.name) && (await file.slice(0,1500).text()).includes('rc_frames,')){
      if(current===generation)await openTraining(file);
      return;
    }
    if (file.size>20*1024*1024) throw Error('常规导入上限 20 MiB，训练 CSV 支持 512 MiB');
    const text=await file.text();
    if (current!==generation) return;
    const data=/\.csv$/i.test(file.name)?{frames:guidanceCsv(text)}:JSON.parse(text);
    validateFrames(data.frames);
    select('file');replay(data.frames,file.name,data.config || {});
  } catch(e) {notice(`导入失败 · ${e.message}`);}
};
$('save').onclick=()=>{
  const data=JSON.stringify({schema:'linkhub.twin/1',source,label,config,session,frames});
  const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([data],{type:'application/json'}));
  a.download=`linkhub-${source}-${Date.now()}.json`;a.click();setTimeout(()=>URL.revokeObjectURL(a.href),5000);
};
window.addEventListener('pagehide',e=>{if(!e.persisted){disconnect();scene?.dispose();}});
document.addEventListener('visibilitychange',()=>{prev=performance.now();});
const initial=query.get('source');
const record=query.get('pilotRecord');
if(!embedded && record && /^pilot-\d{8}-\d{6}-[a-f0-9]{16}\.csv$/.test(record))openTraining(record);
else select(embedded?'live':initial!=='file' && Object.hasOwn(sources,initial)?initial:'studio');
initScene();requestAnimationFrame(animate);
