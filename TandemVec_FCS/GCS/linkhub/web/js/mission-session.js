/** @file mission-session.js
 * @module LinkHub/飞行任务会话
 * @brief 仅可见前台按最新回执串行续租。切页、失焦和通信失败后不得自动恢复。
 * @frame NED 的 D 反向，位置北东上
 * @units m、ms
 */
import {api,askConfirm} from './core.js';
import {controls} from './mission-stick.js';
import {consume} from './mission-handoff.js';

const phases=['未授权','就绪','执行中','驻留','已暂停','手动微调','已完成','已交还'];
const reasons=['','飞手或推进条件不满足','飞手动杆','已离开定点角度模式','定位或航向不可用','超出局部范围',
  '等待 CH10 低位保持后切高','指令超时','跟踪偏差或速度超限','接近禁入区','主动退出','等待稳定悬停','授权或任务超时','控制周期异常'];
const post=(action,sid,data)=>api('/api/mission/control',{method:'POST',keepalive:action==='close'||action==='stop',body:{action,sid,data}});
const num=v=>Number.isFinite(v)?v.toFixed(2):'—';

export function session(root,read,update,adopt){
  const $=k=>root.querySelector('[data-m="'+k+'"]');
  const buttons=[...root.querySelectorAll('[data-dir]')];
  let sid='', state=null, sim=false, busy=false, timer, epoch=0, dead=false, dir=0, held=null, queued='', opening=false;
  let delay=null,starting=false,vector=null,stickTimer=0,grant=consume();
  const sticks=controls(root,(next,release)=>{
    if(held!==null||!sid||queued==='stop')return;
    vector=next;
    if(release){clearTimeout(stickTimer);stickTimer=0;void run('stick');}
    else if(!stickTimer)stickTimer=setTimeout(()=>{stickTimer=0;void run('stick');},35);
  },()=>$('stop').click());
  const active=()=>starting || (state?.phase>=2 && state?.phase<=5);
  const status=text=>{$('message').textContent=text;};
  function paint(){
    const phase=state?.phase;
    $('mode').textContent=state?.phase>=6?(sim?'仿真结束':'实机 · 已交还'):sid?(sim?'共轴 SIL · 仿真':'UART6 · 实机'):opening?'正在接入':'离线规划';
    $('mode').classList.toggle('real',!!sid&&!sim);
    $('source').textContent=state?(sim?'仿真':'实机')+' · '+phases[phase]:'';
    $('source').classList.toggle('real',!!state&&!sim);
    $('phase').textContent=phases[phase]||'未接入';
    $('progress').textContent=state?.count?`执行点 ${state.index+1} / ${state.count}`:'等待任务';
    $('actual').textContent=state?.position.map(num).join('  /  ')||'—';
    $('truth').textContent=state?.truth?.map(num).join('  /  ')||'—';
    $('goal').textContent=state?.target.map(num).join('  /  ')||'—';
    $('truthRow').hidden=!(sim&&state);
    $('simulate').disabled=$('connect').disabled=!!sid||opening;
    $('disconnect').disabled=!sid;
    $('start').disabled=phase!==1||!read().valid||starting;
    $('pause').textContent=phase===4?'继续':'暂停';
    $('pause').disabled=![2,3,4].includes(phase);
    $('stop').disabled=!sid||!active()&&phase!==1;
    for(const b of buttons)b.disabled=![1,5].includes(phase)||read().spec.zones.length>0;
    sticks.paint([1,5].includes(phase)&&!read().spec.zones.length&&held===null,
      (sid||state?(sim?'仿真 · ':'实机 · '):'')+(phases[phase]||'未接入'),!$('stop').disabled,state?.position,state?delay:null);
    root.classList.toggle('mission-active',active());
  }
  function detach(text){
    const old=sid, shouldStop=active()||state?.phase===1;
    clearTimeout(stickTimer);stickTimer=0;vector=null;sticks.reset();
    epoch++; opening=busy=starting=false;dir=0;held=null;queued='';clearTimeout(timer);
    sid='';state=null;paint();update(null,false);status(text);
    if(old){
      // 即使调用中途页面关闭，后端也没有独立续租定时器。
      const end=()=>post('close',old).catch(()=>{});
      if(shouldStop)post('stop',old).catch(()=>{}).finally(end);else end();
    }
  }
  async function run(action){
    if(dead||document.hidden||(!sid&&!['connect','simulate','dispatch'].includes(action)))return;
    if(busy){if(action==='stop'||queued!=='stop')queued=action;return;}
    if(action==='start'&&(!read().valid||state?.phase!==1))action='query';
    if(['jog','stick'].includes(action)&&(read().spec.zones.length||![1,5].includes(state?.phase)))action='query';
    if(action==='stick'&&(!vector||(!vector.some(Boolean)&&state?.phase!==5)))action='query';
    const generation=epoch;
    clearTimeout(timer);busy=true;
    if(!sid){opening=true;paint();status(action==='simulate'?'正在运行共轴起飞与定点仿真…':'等待 UART6 飞控回执…');}
    try{
      const payload=action==='stick'?vector:action==='connect'?{confirm:'UART6'}:action==='start'?read().spec:action==='jog'?dir:undefined;
      if(action==='jog'&&!dir&&state?.phase!==5)return;
      if(action==='start'||(['jog','stick'].includes(action)&&state?.phase===1)){
        starting=true;paint();update(state,true);
      }
      const sent=performance.now();
      const reply=action==='dispatch'?await api('/api/mission/dispatch',{method:'POST',body:{grant}}):await post(action,sid,payload);
      delay=performance.now()-sent;
      if(action==='dispatch'&&!dead&&epoch===generation){grant=null;adopt(reply.spec,reply.plan);}
      if(dead||epoch!==generation){if(!sid)post('close',reply.sid).catch(()=>{});return;}
      opening=starting=false;sid=reply.sid;sim=reply.simulated;state=reply.state;
      // 以本条已确认的方向为准，松手前发出的旧回执不能把界面提前切到保持。
      if(reply.rejection&&['jog','stick'].includes(action)){detach(reply.rejection+'，已停止手动续租');return;}
      const msg=reply.rejection||reasons[state.reason]||({
        1:'授权有效 20 秒。可启动航线或按住方向键微调。',2:'正在跟踪航段，按 Esc 交还控制。',3:'核验到点距离、速度与驻留时间。',
        4:'暂停并保持当前位置，仍需要前台心跳。',5:(Array.isArray(payload)?payload.some(Boolean):payload)?((vector?.some(Boolean)||dir)?'手动平移，松开停移。':'正在确认停止移动…'):'手动保持，退出后重新接入可执行航线。',
        6:'全部航点已达，已交还定点控制。'}[state.phase]||'');
      if(queued==='start'&&state.phase!==1)queued='';
      starting=queued==='start';
      status(msg);paint();update(state,active());
      if(state.phase>=6){
        clearTimeout(stickTimer);stickTimer=0;vector=null;sticks.reset();
        const old=sid;sid='';dir=0;held=null;queued='';
        post('close',old).catch(()=>{});paint();
        $('mode').textContent=sim?'仿真结束':'实机 · 已交还';
      }
    }catch(e){
      if(epoch===generation)detach(e.message+' · 已停止续租');
    }finally{
      if(generation===epoch){
        busy=false;
        if(queued&&sid){const next=queued;queued='';void run(next);}
        else if(sid)timer=setTimeout(()=>run(state.phase===5?(vector?'stick':'jog'):active()?'beat':'query'),state.phase===5?75:140);
      }
    }
  }
  $('simulate').onclick=()=>run('simulate');
  $('connect').onclick=async()=>{
    if(await askConfirm('仅限受控实验链路。需配套实验固件与飞手持续接管准备。当前操作将向 UART6 查询状态，不会解锁或起飞。',
        {title:'确认接入实机',okText:'查询实机状态',danger:true}))void run('connect');
  };
  $('start').onclick=async()=>{
    const before=read(),old=sid;
    if(!before.valid||!old)return;
    if(!sim&&!await askConfirm(`将执行 ${before.plan.route.length} 个点，共 ${before.plan.length} m。坐标相对本次 CH10 授权时的悬停点。已确认现场净空和遥控接管？`,
        {title:'向实机发送航线',danger:true,okText:'下发并执行'}))return;
    if(old===sid&&state.phase===1&&read().plan===before.plan){
      // 让在途查询返回后再执行，冻结已确认的输入，避免把下一次编辑内容发出去。
      starting=true;paint();update(state,true);void run('start');
    }
  };
  $('pause').onclick=()=>run(state.phase===4?'resume':'pause');
  $('stop').onclick=()=>{clearTimeout(stickTimer);stickTimer=0;vector=null;sticks.reset();dir=0;held=null;void run('stop');};
  $('disconnect').onclick=()=>detach('已断开并停止续租，恢复操作前请检查实际飞控状态。');
  function release(ev){
    if(held===null||ev.pointerId!==held)return;
    held=null;dir=0;void run('jog');
  }
  for(const b of buttons){
    b.oncontextmenu=e=>e.preventDefault();
    b.onpointerdown=e=>{
      if(e.button!==0||b.disabled||held!==null||!e.isPrimary||starting||sticks.held)return;
      vector=null;
      e.preventDefault();b.setPointerCapture(e.pointerId);held=e.pointerId;dir=Number(b.dataset.dir);void run('jog');
    };
    b.onpointerup=b.onpointercancel=b.onlostpointercapture=release;
    b.onpointermove=e=>{if(held===e.pointerId&&document.elementFromPoint(e.clientX,e.clientY)!==b)release(e);};
  }
  function leave(){if(sid||opening)detach('窗口已离开前台，已停止续租。');}
  const visible=()=>{if(document.hidden)leave();};
  const escape=e=>{if(e.key==='Escape'&&sid&&!$('stop').disabled)$('stop').click();};
  const events=[[window,'blur',leave],[document,'visibilitychange',visible],[window,'pagehide',leave],[window,'keydown',escape]];
  events.forEach(([el,name,fn])=>el.addEventListener(name,fn));
  paint();
  if(grant)void run('dispatch');
  return {paint,active,dispose(){dead=true;events.forEach(([el,name,fn])=>el.removeEventListener(name,fn));leave();}};
}
