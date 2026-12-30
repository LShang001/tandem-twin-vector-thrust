/** @file mission-session.js
 * @module LinkHub/飞行任务会话
 * @brief 仅可见前台按最新回执串行续租。切页、失焦和通信失败后不得自动恢复。
 * @frame NED 的 D 反向，位置北东上
 * @units m、ms
 */
import {api,askConfirm,state as linkState} from './core.js';
import {controls} from './mission-stick.js';
import {consume} from './mission-handoff.js';

const wire=()=>linkState.status?.gateway?'UART8':'UART6';
const phases=['未授权','就绪','执行中','驻留','已暂停','手动微调','已完成','已交还'];
const reasons=['','飞手或推进条件不满足','飞手动杆','已离开定点角度模式','定位或航向不可用','超出局部范围',
  '等待 CH10 低位保持后切高','指令超时','跟踪偏差或速度超限','接近禁入区','主动退出','等待稳定悬停','授权或任务超时','控制周期异常','起飞点失效，已交还控制','返航路径复核失败，已交还控制'];
const rtlLabels=['','结束后返航','返航刹停','自动返航','返航到达','返航中断'];
const isReturning=s=>s?.rtl===2||s?.rtl===3;
const phaseText=s=>s?.phase===4?(isReturning(s)?'返航暂停':'已暂停'):
  s?.rtl>=2?rtlLabels[s.rtl]:phases[s?.phase]||'未接入';
const post=(action,sid,data)=>api('/api/mission/control',{method:'POST',keepalive:action==='close'||action==='stop',body:{action:action==='stick'?'body_stick':action==='jog'?'body_jog':action,sid,data}});
const num=v=>Number.isFinite(v)?v.toFixed(2):'—';

export function session(root,read,update,adopt){
  const $=k=>root.querySelector('[data-m="'+k+'"]');
  const buttons=[...root.querySelectorAll('[data-dir]')];
  let sid='', state=null, sim=false, busy=false, timer, epoch=0, dead=false, dir=0, held=null, queued='', opening=false;
  let delay=null,starting=false,vector=null,stickTimer=0,grant=consume();
  let pendingReturn=null,alertText='',alertUntil=0,autoPending=false;
  const sticks=controls(root,(next,release)=>{
    if(held!==null||!sid||pendingReturn||queued==='stop')return;
    vector=next;
    if(release){clearTimeout(stickTimer);stickTimer=0;void run('stick');}
    else if(!stickTimer)stickTimer=setTimeout(()=>{stickTimer=0;void run('stick');},35);
  },()=>$('stop').click());
  const returnKey=root.querySelector('[data-return]');
  const active=()=>starting || (state?.phase>=2 && state?.phase<=5);
  const status=text=>{$('message').textContent=text;};
  function paint(){
    const phase=state?.phase;
    $('mode').textContent=state?.phase>=6?(sim?'仿真结束':'实机 · 已交还'):sid?(sim?'共轴 SIL · 仿真':wire()+' · 实机'):opening?'正在接入':'离线规划';
    $('mode').classList.toggle('real',!!sid&&!sim);
    $('source').textContent=state?(sim?'仿真':'实机')+' · '+phaseText(state):'';
    $('source').classList.toggle('real',!!state&&!sim);
    $('phase').textContent=phaseText(state);
    $('progress').textContent=state?.count?`执行点 ${state.index+1} / ${state.count}`:'等待任务';
    $('actual').textContent=state?.position.map(num).join('  /  ')||'—';
    $('truth').textContent=state?.truth?.map(num).join('  /  ')||'—';
    $('goal').textContent=state?.target.map(num).join('  /  ')||'—';
    $('truthRow').hidden=!(sim&&state);
    $('simulate').disabled=$('connect').disabled=!!sid||opening;
    $('disconnect').disabled=!sid;
    $('simYawRow').hidden=!!sid||opening;
    const home=state?.home_status===1&&!!state?.home;
    const after=!!read().spec.return_home;
    $('after').disabled=active();
    $('start').disabled=phase!==1||!read().valid||starting||after&&!home;
    const manualReady=held===null&&!sticks.held&&!dir&&!vector?.some(Boolean);
    $('rtl').disabled=returnKey.disabled=!sid||!home||starting||isReturning(state)||
        ![1,2,3,4,5].includes(phase)||!manualReady;
    $('homePanel').classList.toggle('returning',isReturning(state));
    $('range').textContent=home?`距离 ${num(state.home_distance)} m　高度 ${num(state.launch_alt)} m`:
       !state?'待飞控确认':state.version===1?'旧版固件不支持返航':phase===0?'等待飞手授权':state.home_status===2?'起飞点超出 30 m':'无可信起飞点';
    $('homeNote').textContent=state?.rtl===4?'已抵达起飞点上方，已交还定点控制。':
      state?.rtl===2?'正在刹停，停稳后重新检查净空。':state?.rtl===3?
      `返程 ${state.rtl_step+1} / ${state.rtl_count} · ${state.rtl_count>1?'沿已飞航段绕行':'直返'} · 到达后定点悬停`:
      state?.rtl===1?'航线结束后自动返航。退出任务会取消返航。':
      '保持返航时高度，回到起飞点上方悬停。需持续在线。';
    if(isReturning(state)||state?.rtl===4)$('progress').textContent=state.rtl_count?`返程 ${state.rtl_step+1} / ${state.rtl_count}`:'等待停稳';
    $('pause').textContent=phase===4?'继续':'暂停';
    $('pause').disabled=![2,3,4].includes(phase);
    $('stop').disabled=!sid||!active()&&phase!==1;
    const stickReady=state?.version===3 && Number.isFinite(state?.heading_deg);
    const canMove=!autoPending&&stickReady&&[1,5].includes(phase)&&!read().spec.zones.length&&!pendingReturn;
    $('bodyNote').textContent=sid&&state?.version!==3?'当前固件仅支持旧版地理坐标手动指令。请更新配套固件。':
      sid&&!stickReady?'未取得飞控有效航向，手动摇杆已禁用。':read().spec.zones.length?'已设置禁入区，手动摇杆已禁用。':
      '右杆相对机头前后、左右平移，左杆升降。松手停移，失焦交还。';
    for(const b of buttons)b.disabled=!canMove;
    sticks.paint(canMove&&held===null,
      (sid||state?(sim?'仿真 · ':'实机 · '):'')+phaseText(state)+(home?' · 距起飞点 '+num(state.home_distance)+' m':''),!$('stop').disabled,state?.position,state?delay:null,state?.heading_deg);
    root.classList.toggle('mission-active',active());
  }
  function detach(text){
    const old=sid, shouldStop=active()||state?.phase===1;
    clearTimeout(stickTimer);stickTimer=0;vector=null;sticks.reset();
    epoch++; opening=busy=starting=false;dir=0;held=null;queued='';clearTimeout(timer);
    pendingReturn=null;autoPending=false;alertText='';sid='';state=null;paint();update(null,false);status(text);
    if(old){
      // 即使调用中途页面关闭，后端也没有独立续租定时器。
      const end=()=>post('close',old).catch(()=>{});
      if(shouldStop)post('stop',old).catch(()=>{}).finally(end);else end();
    }
  }
  async function run(action){
    if(dead||document.hidden||(!sid&&!['connect','simulate','dispatch'].includes(action)))return;
    if(busy){if(action==='stop'||!['stop','return'].includes(queued))queued=action;return;}
    if(action==='return'&&(!pendingReturn||!state?.home||!sid||isReturning(state)||
        ![1,2,3,4,5].includes(state.phase))){starting=false;pendingReturn=null;action='query';}
    if(action==='start'&&(!read().valid||state?.phase!==1))action='query';
    if(['jog','stick'].includes(action)&&(read().spec.zones.length||![1,5].includes(state?.phase)||
       state?.version!==3||!Number.isFinite(state?.heading_deg)))action='query';
    if(action==='stick'&&(!vector||(!vector.some(Boolean)&&state?.phase!==5)))action='query';
    const generation=epoch;
    clearTimeout(timer);busy=true;
    if(!sid){opening=true;paint();status(action==='simulate'?'正在运行共轴起飞与定点仿真…':'等待 '+wire()+' 飞控回执…');}
    try{
      const payload=action==='simulate'?{yaw_deg:Number($('simYaw').value)}:action==='return'?pendingReturn:action==='stick'?vector:action==='connect'?{confirm:wire()}:action==='start'?read().spec:action==='jog'?dir:undefined;
      if(action==='return')pendingReturn=null;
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
      if(reply.rejection){alertText=reply.rejection;alertUntil=performance.now()+3600;}
      else if(!['beat','query','stick','jog'].includes(action))alertText='';
      if(isReturning(state)){
        clearTimeout(stickTimer);stickTimer=0;vector=null;dir=0;held=null;sticks.reset();
        if(['stick','jog'].includes(queued))queued='';
      }
      const msg=reasons[state.reason]||(performance.now()<alertUntil&&alertText)||
        (state.rtl===4?'已返航，飞控已交还定点控制，未降落。':
         state.rtl===2&&state.phase!==4?'正在刹停，等待定位与速度稳定。':
         state.rtl===3&&state.phase!==4?(state.phase===3?'返程到点，正在确认停稳。':'返航中，可暂停或按 Esc 交还控制。'):'')||({
        1:'授权有效 20 秒。可启动航线或按住方向键微调。',2:'正在跟踪航段，按 Esc 交还控制。',3:'核验到点距离、速度与驻留时间。',
        4:'暂停并保持当前位置，仍需要前台心跳。',5:(Array.isArray(payload)?payload.some(Boolean):payload)?((vector?.some(Boolean)||dir)?'手动平移，松开停移。':'正在确认停止移动…'):'手动保持，退出后重新接入可执行航线。',
        6:'全部航点已达，已交还定点控制。'}[state.phase]||'');
      if(queued==='start'&&state.phase!==1)queued='';
      starting=queued==='start'||queued==='return';autoPending=starting;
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
    if(await askConfirm('仅限受控实验链路。需统一固件与飞手持续接管准备。当前操作将向 '+wire()+' 查询状态，不会解锁或起飞。',
        {title:'确认接入实机',okText:'查询实机状态',danger:true}))void run('connect');
  };
  $('start').onclick=async()=>{
    const before=read(),old=sid;
    if(!before.valid||!old||$('start').disabled)return;
    const approvedHome=JSON.stringify(state.home);
    if(!sim&&!await askConfirm(`将执行${before.spec.guided?'机载反馈制导 · ':''}${before.spec.continuous?'连续飞越':'逐点停稳'}航线，共 ${before.plan.route.length} 个点，共 ${before.plan.length} m。坐标相对本次 CH10 授权时的悬停点。${before.spec.return_home?`末点后保持高度返航至起飞点（相对悬停点北 ${num(state.home[0])}、东 ${num(state.home[1])} 米），里程仅计去程。`:''}已确认现场净空和遥控接管？`,
        {title:'向实机发送航线',danger:true,okText:'下发并执行'}))return;
    if(old===sid&&state.phase===1&&read().plan===before.plan&&(!before.spec.return_home||JSON.stringify(state.home)===approvedHome)){
      // 让在途查询返回后再执行，冻结已确认的输入，避免把下一次编辑内容发出去。
      autoPending=starting=true;paint();update(state,true);void run('start');
    }
  };
  $('rtl').onclick=async()=>{
    if($('rtl').disabled)return;
    const old=sid,before=state,plan=read().spec,stamp=JSON.stringify(plan);
    const zones=[1,5].includes(before.phase)?structuredClone(plan.zones):[];
    if(!sim&&!await askConfirm(`距起飞点 ${num(before.home_distance)} m，当前相对起飞点高度 ${num(before.launch_alt)} m。将停止原任务，刹停后保持高度返航，不自动降落。若飞控拒绝请求，原任务可能继续。确认返程净空及飞手可随时接管？`,
      {title:'向实机发送返航指令',danger:true,okText:'确认返航'}))return;
    if(old!==sid||$('rtl').disabled||JSON.stringify(read().spec)!==stamp||
        [1,5].includes(state.phase)!==[1,5].includes(before.phase)||JSON.stringify(state.home)!==JSON.stringify(before.home))return;
    pendingReturn={zones};autoPending=starting=true;paint();update(state,true);void run('return');
  };
  $('pause').onclick=()=>run(state.phase===4?'resume':'pause');
  $('stop').onclick=()=>{pendingReturn=null;clearTimeout(stickTimer);stickTimer=0;vector=null;sticks.reset();dir=0;held=null;void run('stop');};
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
  function resetOnResize(){
    // 手机旋转后可能没有 pointercancel。原来的触点坐标已失效，必须重新落指才能移动。
    if(sticks.held){
      sticks.reset();
      clearTimeout(stickTimer);stickTimer=0;
      vector=[0,0,0];void run('stick');
    }else if(held!==null){
      const id=held;held=null;dir=0;
      for(const b of buttons)if(b.hasPointerCapture(id))b.releasePointerCapture(id);
      void run('jog');
    }
  }
  function leave(){if(sid||opening)detach('窗口已离开前台，已停止续租。');}
  const visible=()=>{if(document.hidden)leave();};
  const escape=e=>{if(e.key==='Escape'&&sid&&!$('stop').disabled)$('stop').click();};
  const events=[[window,'blur',leave],[document,'visibilitychange',visible],[window,'pagehide',leave],
    [window,'keydown',escape],[window,'resize',resetOnResize],[window,'orientationchange',resetOnResize]];
  events.forEach(([el,name,fn])=>el.addEventListener(name,fn));
  paint();
  if(grant)void run('dispatch');
  return {paint,active,dispose(){dead=true;events.forEach(([el,name,fn])=>el.removeEventListener(name,fn));leave();}};
}
