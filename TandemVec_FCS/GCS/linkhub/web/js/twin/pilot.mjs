/** @file pilot.mjs @module LinkHub/真遥控训练
 * @brief 本地训练的生命周期、双杆只读显示、全频 CSV 转场景与屏幕插值。
 * @details 场景以 50 Hz 最新帧为锚。时标与原始样本不改写，训练页面不提供遥控指令。
 * @frame 存档系 FRD、导航 NED。@units s、ms、µs、m、deg、% @ref VER-014、MOD-002 `0 */
import {gateFetch,headers,monitorStream} from './access.mjs';
import {validateFrames} from './data.mjs';

const $=id=>document.getElementById(id);
const gates=['等待接收机','等待导航就绪','请复位开关','已就绪 · 上锁','虚拟解锁','遥控断链'];
const bootNames={flight:'正常飞行',auto:'自动 HIL',pilot:'真遥控 HIL'};
const modes=['手动','定点','定高','制导'];
const hints=['请打开遥控器，检查接收机是否接入飞控 Serial1。','正在等待定位、航向和静止收敛。',
  '油门最低，CH5 / 6 / 8 低档，保持 0.3 秒。','保持油门最低，拨高 CH5 可虚拟解锁。',
  'CH7 低档手动、中档定高、高档定点。CH5 低档上锁。','按飞控断链保护处理。恢复后请重新复位开关。'];
const stickPairs=[[3,2,'偏航','油门'],[0,1,'滚转','俯仰']];
const limit=x=>Math.max(-1,Math.min(1,x));
const set=(key,s)=>{if ($(key).textContent!==s) $(key).textContent=s;};
let built=false;

function buildSticks(){
  if(built) return;
  built=true;
  $('pilotSticks').innerHTML=stickPairs.map(([x,y,a,b])=>`<div><div class="stick-box"><i></i></div><b>${a} · ${b}</b><span></span></div>`).join('');
  $('pilotKeys').innerHTML=['解锁','CH6','模式','直通'].map((name,i)=>`<div><small>CH${i+5} ${i===1?'':name}</small><b></b></div>`).join('');
  $('pilotRaw').innerHTML=Array.from({length:16},(_,i)=>`<span>${i+1}<b></b></span>`).join('');
}

export function showPilot(frame,live=false,lost=false){
  const p=frame?.pilot;
  $('pilotReadout').hidden=!p;
  if(!p) return;
  buildSticks();
  const online=!!(p.count && p.link && p.age_ms<=(p.automatic?500:300) && !lost);
  const box=$('pilotReadout');
  box.dataset.level=lost||p.gate===5?'loss':p.armed?'armed':p.gate===3?'ready':'wait';
  set('pilotSource',`${live?'':'回放 · '}${p.automatic?'Serial8 · 自动注入':p.protocol?'Serial1 · MAVLink RC':'Serial1 · CRSF'}`);
  set('pilotAge',online?`${p.age_ms} ms · ${p.count} 帧`:lost?'数据过期':'无新通道');
  set('pilotGate',lost?'画面断流':p.automatic?(p.armed?'自动场景 · 虚拟解锁':'自动场景 · 上锁'):gates[p.gate]);
  set('pilotHelp',lost?'只显示最后样本，请核对服务和 USB。':live?(p.automatic?'电脑注入传感器和虚拟杆量，实体遥控器不参与飞行。':hints[p.gate]):'历史样本 · 拖动时间轴查看杆量和姿态');
  for(const [i,[x,y]] of stickPairs.entries()){
    const node=$('pilotSticks').children[i], dot=node.querySelector('i');
    const a=p.channels[x], b=p.channels[y];
    dot.hidden=!online;
    if(online) dot.style.transform=`translate(${limit((a-1500)/512)*40}%,${limit((1500-b)/512)*40}%)`;
    node.lastElementChild.textContent=online?`${a} · ${b}`:'— · —';
  }
  for(let i=0;i<4;i++){
    const node=$('pilotKeys').children[i], v=p.channels[i+4];
    node.lastElementChild.textContent=online?String(v):'—';
    node.dataset.up=String(online && v>1500);
  }
  set('pilotMode',`${modes[p.mode]} · ${p.armed?'虚拟解锁':'上锁'}${p.failsafe?' · 失控保护':''}`);
  set('pilotNav',`IMU ${Math.round(p.imu_hz)} Hz · 丢弃 ${p.drop}`);
  if ($('pilotChannels').open){
    [...$('pilotRaw').children].forEach((el,i)=>{el.lastElementChild.textContent=online?String(p.channels[i]):'—';});
    set('pilotCmd',`OUT 1–4 (%)　${p.commands.map(v=>v.toFixed(1)).join(' / ')}`);
  }
}

/** @brief 仅在临近两帧之间插值显示，位置、姿态、执行器分开；不外推、不跨会话或断流。
 * @formula u=(t−t0)/(t1−t0)，角差取 [−180°,180°) 短弧。@ref MOD-002 `0 */
export function visualFrame(a,b,t){
  if(!a?.pilot || !b?.pilot || t>=b.t || !(b.t>a.t) || b.t-a.t>.1 || !a.truth || !b.truth) return b;
  if(t<=a.t) return a;
  const u=(t-a.t)/(b.t-a.t);
  const mix=(x,y,angle=false)=>Number.isFinite(x)&&Number.isFinite(y)?x+u*(angle?(y-x-360*Math.floor((y-x+180)/360)):y-x):y;
  const pose=(x,y)=>x&&y?{p:y.p?.map((q,i)=>mix(x.p?.[i],q)),rpy:y.rpy?.map((q,i)=>mix(x.rpy?.[i],q,true)),v:y.v}:y;
  const act={};
  for(const k of ['motor1_pct','motor2_pct','roll_deg','pitch_deg']) act[k]=mix(a.act?.[k],b.act?.[k]);
  return {...b,t,act,truth:pose(a.truth,b.truth),estimate:pose(a.estimate,b.estimate)};
}

/** @brief 按列名读取训练文件。所有原始行参与校验和事件检测，三维展示逐级减半。 */
export function trainingReader(header){
  const keys=header.replace(/^\uFEFF/,'').trim().split(',');
  const cols=['t_ms','true_n_m','true_e_m','true_h_m','true_vn_ms','true_ve_ms','true_vd_ms','true_roll_deg','true_pitch_deg','true_yaw_deg',
    'rel_n_m','rel_e_m','rel_h_m','roll_deg','pitch_deg','heading_deg','rotor1_pct','rotor2_pct','tvc_roll_deg','tvc_pitch_deg',
    'gate','rc_protocol','rc_failsafe','ch6_on','rc_age_ms','rc_frames','armed','flight_mode','rc_link','flags','imu_hz','gnss_age_s','rx_drop',
    ...Array.from({length:4},(_,i)=>`cmd${i+1}_pct`),...Array.from({length:16},(_,i)=>`rc${i+1}_us`)];
  const indices=cols.map(k=>keys.indexOf(k)), validity=keys.indexOf('hil_valid');
  const velocity=['vel_n_ms','vel_e_ms','vel_up_ms'].map(k=>keys.indexOf(k));
  if(indices.includes(-1)||new Set(keys).size!==keys.length) throw Error('训练记录缺少必要字段或列名重复');
  let samples=0,stride=1,last=null,frames=[];
  const events=[];
  const event=(text,t)=>{ if(events.length<80)events.push({text,t}); };
  function read(line){
    const row=line.split(',');
    if(row.length!==keys.length || row.some(x=>!x.trim() || !Number.isFinite(+x))) throw Error(`训练记录第 ${samples+2} 行损坏`);
    const v=indices.map(k=>+row[k]), t=v[0]/1000;
    if(t<0 || (last && t<=last.t)) throw Error(`第 ${samples+2} 行时标回退`);
    const [gate,protocol,failsafe,ch6,age_ms,count,armed,mode,link,flags,imu_hz,gnss_age_s,drop]=v.slice(20,33);
    const valid=validity>=0?+row[validity]:2,automatic=!!(valid&16);
    if(!Number.isInteger(valid)||valid<0||valid>63||(last&&last.pilot.automatic!==automatic))throw Error('训练记录来源或有效位不一致');
    const estimate={p:[v[10],v[11],-v[12]],rpy:v.slice(13,16)};
    if(!velocity.includes(-1))estimate.v=velocity.map((i,k)=>+row[i]*(k===2?-1:1));
    const frame={t,vehicle:'coaxial',plant:'dll',truth:{p:[v[1],v[2],-v[3]],v:v.slice(4,7),rpy:v.slice(7,10)},
      estimate:valid&2?estimate:null,act:{motor1_pct:v[16],motor2_pct:v[17],roll_deg:v[18],pitch_deg:v[19]},
      pilot:{automatic,gate,protocol,failsafe,ch6,age_ms,count,armed,mode,link,flags,imu_hz,gnss_age_s,drop,commands:v.slice(33,37),channels:v.slice(37)}};
    validateFrames([frame]);
    if(last){
      if(last.pilot.armed!==armed)event(armed?'虚拟解锁':'上锁',t);
      if(last.pilot.link!==link)event(link?'遥控接入':'遥控断链',t);
      if(last.pilot.mode!==mode)event(modes[mode],t);
      if(last.pilot.drop!==drop)event('上行丢弃',t);
    }
    if(samples%stride===0)frames.push(frame);
    if(frames.length>=30000){frames=frames.filter((_,i)=>!(i%2));stride*=2;}
    samples++;last=frame;
  }
  function finish(){
    if(!last)throw Error('训练记录为空');
    if(frames.at(-1)!==last)frames.push(last);
    return {frames:validateFrames(frames),samples,stride,events};
  }
  return {read,finish};
}

export function pilotCsv(text){
  const lines=text.trim().split(/\r?\n/), reader=trainingReader(lines.shift());
  for(const line of lines)reader.read(line);
  return reader.finish().frames;
}

/** @brief 文件解析离开页面线程。开始新的读取或离开页面时终止旧任务。 */
export function loadTraining(file,signal){
  return new Promise((resolve,reject)=>{
    if(signal.aborted) return reject(signal.reason);
    const worker=new Worker(new URL('./pilot-import.mjs',import.meta.url),{type:'module'});
    const close=()=>{worker.terminate();signal.removeEventListener('abort',abort);};
    const abort=()=>{close();reject(signal.reason);};
    signal.addEventListener('abort',abort,{once:true});
    worker.onmessage=({data})=>{close();if(data.error)reject(Error(data.error));else resolve(data);};
    worker.onerror=()=>{close();reject(Error('训练记录读取失败，请检查文件'));};
    worker.postMessage(file);
  });
}

const api=async (op,data)=>{
  const r=await gateFetch('/api/pilot/'+op,{cache:'no-store',signal:AbortSignal.timeout(op==='boot'?45000:14000),
    ...(data?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)}:{})});
  const v=await r.json();
  if(!r.ok) throw Object.assign(Error(v.detail||v.error||'训练服务不可用'),{status:r.status});
  return v;
};

/** @brief 只管理本地会话；中途离开不允许在后台无界维持仿真。 */
export function pilotPanel({reset,receive,finish,replay,notice}){
  let alive=true, session='', stream=null, timer=0, loading=false, devices=[],record='',scan=0, last=-1, starting=false;
  let boot=null, pending=null;
  const message=s=>set('pilotMessage',s);
  const device=()=>devices[Number($('pilotDevice').value)];
  const selected=()=>({site:$('pilotSite').value,port:device().port,serial:device().serial});
  function showBoot(info){
    boot=info;
    const mode=info?.mode;
    set('pilotBootState',!mode?'未读取':bootNames[mode]+' · '+(mode!=='flight'?'物理输出禁用':info.hold?'等待低档':'物理输出允许'));
    $('pilotBootState').dataset.flight=String(mode==='flight');
    $('scenarioWrap').hidden=mode!=='auto';
    if(mode && !['auto','pilot','flight'].includes(new URLSearchParams(location.search).get('mode'))) $('pilotModeSelect').value=mode;
  }
  const buttons=busy=>{
    busy=busy || starting;
    for (const id of ['pilotSite','pilotDevice','pilotRefresh','pilotYaw','pilotNoise','pilotModeSelect','pilotScenario']) $(id).disabled=busy;
    const unavailable=busy || !$('pilotDevice').value || !device() || device().busy;
    $('pilotRead').disabled=unavailable;
    const goal=$('pilotModeSelect').value;
    const isolated=boot?.isolated_auto && ((boot.mode==='flight'&&goal==='auto')||(boot.mode==='auto'&&goal==='flight'));
    $('pilotSwitch').disabled=unavailable || !boot || (!!boot.reason&&!isolated) || boot.mode===goal;
    $('pilotStart').disabled=unavailable || !boot || boot.mode!==$('pilotModeSelect').value || boot.mode==='flight' || boot.output || !boot.consumed || !boot.fifo ||
      boot.armed || boot.failsafe || boot.stream || boot.busy || (boot.rc && !boot.low);
    $('pilotStart').textContent=boot?.mode==='auto'?'开始自动仿真':'开始仿真';
    $('pilotStop').disabled=!busy || !session;
    $('load').disabled=busy;
    for(const el of document.querySelectorAll('nav [data-source]')) el.disabled=busy && el.dataset.source!=='pilot';
  };
  function readFrames(){
    stream?.close();
    const attached=session;
    stream=monitorStream('/api/pilot/stream?session='+encodeURIComponent(session),e=>{
      if(attached!==session)return;
      if(!alive || !session) return;
      try {
        const frames=validateFrames(JSON.parse(e.data)).filter(f=>f.t>last);
        if(!frames.length) return;
        last=frames.at(-1).t;receive(frames,session);
      } catch(err){message(err.message);}
    },()=>{if(alive && session)message('画面连接中断，正在重连…');});
  }
  const list=async()=>{
    if(session || starting) return;
    const seq=++scan, site=$('pilotSite').value;
    showBoot(null);devices=[];buttons(false);message('正在枚举 USB…');
    $('pilotDevice').replaceChildren(new Option('扫描中',''));
    try{
      const data=await api('devices',{site});
      if(!alive || seq!==scan || session) return;
      devices=data.devices;
      const choices=devices.map((d,i)=>{
        const opt=new Option(`${d.port} · ${d.serial.slice(-6)}${d.busy?' · 已占用':d.handoff?' · 共享遥测口':''}`,String(i));opt.disabled=d.busy;return opt;
      });
      $('pilotDevice').replaceChildren(...(choices.length?choices:[new Option('未发现 CH343','')]));
      $('pilotDevice').selectedIndex=devices.findIndex(d=>!d.busy);
      if(!devices.length) $('pilotDevice').selectedIndex=0;
      message(choices.length?'读取时暂接管 USB，完成后恢复遥测。选定台架模式需确认并复位。':'请检查训练机 USB 或切换训练机');
    }catch(e){if(alive && seq===scan){message(e.message);$('pilotDevice').replaceChildren(new Option('连接失败',''));}}
    finally{if(alive && seq===scan) buttons(!!session);}
  };
  function update(s){
    if(!alive) return;
    if(s.active){
      if(!session){
        session=s.session;last=-1;record='';$('pilotReplay').hidden=true;++scan;
        $('pilotSite').value=s.site;$('pilotDevice').replaceChildren(new Option(s.port,s.port));
        $('pilotScenario').value=s.scenario || 'idle';$('pilotYaw').value=s.yaw;$('pilotNoise').checked=s.noisy;
        showBoot(null);reset(s.mode);buttons(true);readFrames();
      }
      if(s.session!==session)return;
      if(s.verified && !boot)showBoot({mode:s.mode});
      message(({starting:'核对训练固件与开关…',running:'原频记录中 · 已接通主监控，请保持本页打开',stopping:'等待飞控上锁…',saving:'已结束 · 校验原频记录…'})[s.state]||'');
      $('pilotStop').disabled=['stopping','saving'].includes(s.state);
    }else if(session){
      stream?.close();stream=null;session='';
      const r=s.result||{};
      finish(r);
      record=r.file||'';$('pilotReplay').hidden=!record;
      devices=[];$('pilotDevice').replaceChildren(new Option('请刷新设备',''));buttons(false);
      if (r.error && last<0) notice(r.error);
      const report=`${r.error || r.reason || '训练已结束'} · ${r.locked?'已上锁':'未确认上锁'}${r.file?' · '+r.rows+' 帧':''}`;
      showBoot(null);
      message(report);
      list().then(()=>{if(alive && !session && !starting) message(report);});
    }
  }
  const pulse=async()=>{
    if(!alive || loading || starting || !session) return;
    loading=true;
    const attached=session;
    try{const response=await api('pulse',{session});if(session===attached)update(response);}
    catch(e){
      if(alive && session===attached){
        message(e.message);
        if(e.status===409){
          stream?.close();session='';buttons(false);notice('会话已切换，请重新打开训练页。');
        }
      }
    }
    finally{loading=false;}
  };
  const init=async()=>{
    $('pilotStart').disabled=true;
    const requested=new URLSearchParams(location.search).get('mode');
    $('pilotModeSelect').value=['auto','pilot','flight'].includes(requested)?requested:'flight';
    notice('飞控启动模式 · 连接 USB 后读取当前模式\n正常飞行、自动 HIL 和真遥控 HIL 共用一份固件');
    try{
      const s=await api('status');if(!alive)return;
      if(s.mirror){
        message('只读镜像 · 请先在主页面接入 UART8');
        notice('当前由原服务持有串口，未禁用物理输出。请在地面上锁、断开负载并完成串口交接。');
        buttons(true);for(const el of document.querySelectorAll('nav [data-source]'))el.disabled=false;return;
      }
      $('pilotSite').querySelector('[value="remote"]').hidden=!s.remote;
      $('pilotSite').value=s.active?s.site:s.remote?'remote':'local';
      update(s);
      if(!s.active){
        if(s.result?.file){record=s.result.file;$('pilotReplay').hidden=false;}
        await list();
      }
      if(alive) timer=setInterval(pulse,1100);
    }catch(e){if(alive)message(e.message);}
  };
  $('pilotRefresh').onclick=$('pilotSite').onchange=list;
  $('pilotDevice').onchange=()=>{showBoot(null);buttons(!!session);message('请读取所选设备的当前模式');};
  function explainBoot(){
    if(!boot)return;
    const goal=$('pilotModeSelect').value;
    if(goal===boot.mode && goal==='flight'){
      message(boot.reason || (boot.hold?'正常飞行 · 等待实体遥控低档确认。':'已在正常飞行模式。进入台架前请断开动力、舵机和点火负载。'));
      return;
    }
    if(boot.isolated_auto && goal!=='pilot'){
      if(boot.mode==='auto' && goal==='auto')message('自动台架已就绪 · 无需遥控器。请选择场景，确认断动力后开始仿真。');
      else message('无接收机 · 仅限本次启动未收到过实体帧时切换自动台架。返回后等待真实低档。');
      return;
    }
    if(boot.reason){message(boot.reason);return;}
    if(goal!==boot.mode){message(`已选${bootNames[goal]} · 断开全部负载并确认复位，等待新启动模式回读。`);return;}
    message('已上锁 · 启动请求已清除，可开始仿真。');
  }
  $('pilotModeSelect').onchange=()=>{buttons(!!session);explainBoot();};
  async function checkBoot(request){
    if(!alive || starting || session) return;
    starting=true;showBoot(null);buttons(true);
    message(request.target==='read'?'正在读取飞控状态…':'正在复位，请保持负载断开，等待新的启动回读…');
    try{
      const state=await api('boot',request);
      if(!alive) return;
      showBoot(state);
      explainBoot();
    }catch(e){if(alive)message(e.name==='TimeoutError'?'未确认结果，请重新读取模式。':e.message);}
    finally{starting=false;if(alive)buttons(!!session);}
  }
  $('pilotRead').onclick=()=>checkBoot({...selected(),target:'read'});
  function confirmAction(reboot){
    if(!alive || session || starting || !boot || !device()) return;
    if(!reboot && !$('pilotYaw').reportValidity())return;
    const mode=boot.mode,target=$('pilotModeSelect').value;
    const yaw=Number($('pilotYaw').value), noisy=$('pilotNoise').checked;
    pending=reboot?{...selected(),target,previous:mode,confirm:true}:
      {...selected(),mode,scenario:mode==='auto'?$('pilotScenario').value:'idle',noisy,yaw};
    const action=reboot?`${bootNames[mode]} → ${bootNames[target]}`:
      `${bootNames[mode]} · ${mode==='auto'?$('pilotScenario').selectedOptions[0].text:'Serial1'} · 航向 ${yaw}°`;
    set('pilotConfirmTitle',reboot?'复位飞控并切换模式':'开始硬件在环仿真');
    set('pilotTarget',`${pending.site==='remote'?'远端':'本机'} · ${pending.port} · ${pending.serial} · ${action}`);
    set('pilotWarning',reboot?(target==='flight'?'复位后将使用真实传感器和接收机。低档检查通过后，飞控允许物理 PWM 和点火。':
      '启动请求只用一次。仿真全程由软件禁用 PWM 和点火。退出复位后仍需实体遥控低档才能放行。'):
      (mode==='pilot'?'真实遥控器控制虚拟飞行器，回传带 SIM 标记。':'电脑注入传感器和遥控。飞行场景会自动虚拟解锁。')+
      '结束仿真只会停止注入并上锁，飞控仍在台架模式。');
    set('pilotAccept',reboot?'确认复位':'确认并连接');
    $('pilotIsolated').checked=false;$('pilotAccept').disabled=true;$('pilotConfirm').showModal();
  }
  $('pilotSwitch').onclick=()=>confirmAction(true);
  $('pilotStart').onclick=()=>confirmAction(false);
  $('pilotIsolated').onchange=()=>{$('pilotAccept').disabled=!$('pilotIsolated').checked;};
  $('pilotCancel').onclick=()=>$('pilotConfirm').close();
  $('pilotAccept').onclick=async()=>{
    if(starting||session||!pending||!$('pilotIsolated').checked||!$('pilotConfirm').open)return;
    const req={...pending,isolated:true};pending=null;$('pilotConfirm').close();
    if(req.target)return checkBoot(req);
    starting=true;buttons(true);message('正在连接训练机…');notice('');
    try{update(await api('start',req));}
    catch(e){if(alive){showBoot(null);message(e.message);notice(e.message);}}
    finally{starting=false;if(alive)buttons(!!session);}
  };
  $('pilotStop').onclick=async()=>{
    if(!session)return;
    $('pilotStop').disabled=true;
    try{update(await api('stop',{session}));}catch(e){if(alive){message(e.message);$('pilotStop').disabled=false;}}
  };
  $('pilotReplay').onclick=async()=>{
    if(!record || session || starting)return;
    replay(record);
  };
  init();
  return ()=>{
    alive=false;clearInterval(timer);stream?.close();buttons(false);$('pilotReplay').hidden=true;
    if(session) fetch('/api/pilot/stop',{method:'POST',keepalive:true,headers:{...headers(),'Content-Type':'application/json'},body:JSON.stringify({session})}).catch(()=>{});
  };
}
