/** @file agent.js @module LinkHub/天枢 工作台
 * @brief 多模型对话、工具证据、日志选择及待确认操作。
 * @details 可在其他模块继续发问，切页后按服务端游标恢复任务。仅用户主动操作才请求模型。
 * @frame N/A @units s、tokens */
import {api,askConfirm,askPrompt,esc,toast,state,showView} from '../core.js';
import {providerDialog} from '../assistant/providers.js';
import {addMessage,updateMessage,saveReport} from '../assistant/messages.js';
import {takeDraft} from '../assistant/launch.js';

const call=(path,body)=>api('/api/agent/'+path,body===undefined?{}:{method:'POST',body});
const builtinTemplate=[
  ['航点仿真','请在共轴仿真中飞到北 2 米、东 1 米、相对高度不变，停留 1 秒后回悬停原点。',['flight']],
  ['飞控在线检查','检查当前连接、关键帧数据年龄与告警，区分实时数据和回放，列出还缺少的证据。',['monitor']],
  ['复盘这次记录','检查 A 的日志质量，查看可用通道，统计姿态与原始 PWM，解释无法从日志判断的部分。',['analysis','records']],
  ['比较两次试验','对比 A 与 B 的采样质量、姿态波动与三轴角速度。说明数据窗口、样本量与差异。',['analysis','records']],
  ['振动与频谱','检查当前缓冲中三轴陀螺信号的频谱、主峰和频带能量，排除长缺口与混叠风险。',['analysis']],
  ['控制响应','检查目标与实际姿态是否有可辨识的阶跃，给出超调和调节时间，说明样本限制。',['analysis']],
  ['参数与包线','列出姿态和角速度环参数的 ID、单位及允许范围，区分本地定义和设备读回。',['params']],
  ['诊断已有记录','梳理已有诊断任务时序、IMU 队列和导航健康标记，指出需实机复测的项目。',['diagnostics']],
  ['了解可用功能','说明当前启用模块与我可以让你执行的任务，并给出操作入口。',['workspace']],
  ['全功能覆盖盘点','调用 coverage_matrix 列出飞控与 LinkHub 哪些功能你能直接查、哪些需要我确认、哪些必须给人工面板入口，挑出最常用的给按钮。',['workspace','monitor']],
];
const phases={starting:'启动天枢',running:'等待模型',tool:'调用工具',thinking:'分析中',writing:'正在回答',confirm:'等待你确认',done:'已结束'};
const sidKey='linkhub.pi.current';

export async function render(container){
  container.classList.add('pi-host');
  const el=document.createElement('div');el.className='pi-shell';container.append(el);
  el.innerHTML=`<div class="pi-header">
    <div class="pi-title"><span class="pi-logo">✦</span><div><h1>天枢智能助手</h1><small data-status>准备本机工具…</small></div></div>
    <div class="pi-head-actions"><select aria-label="选择模型配置" data-profile></select>
      <button data-prefs>偏好与模板</button><button data-settings>模型设置</button><button data-history>会话</button><button class="primary" data-new>＋ 新建</button></div></div>
    <div class="pi-body">
      <section class="pi-dialogue">
        <div class="pi-scroll" data-scroll>
          <div class="pi-empty"><span class="pi-tag">UNIGNC LINKHUB · TIANSHU</span>
            <h2>这次想检查什么？</h2><p>选一份日志，或从当前遥测开始。计算在本机完成，你可以逐项查看工具依据。</p>
            <div class="pi-templates" data-templates></div>
          </div>
          <div class="pi-messages" data-chat></div>
          <div class="pi-working" data-progress hidden></div>
        </div>
        <div data-approval hidden class="pi-approve"></div>
        <div class="pi-compose">
          <div class="pi-action-row"><button class="mini" data-sources>数据与工具</button><button class="mini" data-attach>＋ 附加记录</button>
            <button class="mini" data-export>导出报告</button>
            <label class="pi-check pi-inline-opt" title="开启后并行发起只读查询，写操作仍严格串行"><input type="checkbox" data-parallel> 并行只读加速</label>
            <small data-meter></small></div>
          <div data-selected class="pi-action-row"></div>
          <textarea rows="3" maxlength="12000" aria-label="发送给天枢" placeholder="向天枢提问。Enter 发送，Shift + Enter 换行"></textarea>
          <div class="pi-compose-foot"><small data-privacy></small><div class="pi-inline">
            <button data-stop class="ghost" hidden>停止</button><button data-follow hidden>排队</button><button data-send class="primary" disabled>发送 ↑</button></div></div>
        </div>
      </section>
      <aside class="pi-inspector"><div class="pi-head"><h2>本轮数据与工具</h2><button class="mini" data-hide>收起</button></div>
        <div data-permissions></div><details class="pi-tool-index"><summary>查看工具说明</summary><div data-tools></div></details>
        <div class="pi-head"><h2>所选记录</h2><button data-reload class="mini">刷新</button></div>
        <p class="pi-note">最多 4 份，按勾选顺序标为 A 至 D。模型只接收别名和工具摘要。</p>
        <input data-search type="search" aria-label="筛选本机记录" placeholder="筛选 ULog、CSV、tlog"><div data-files></div>
      </aside>
    </div>`;
  const q=s=>el.querySelector(s), text=q('textarea'),chat=q('[data-chat]'),scroll=q('[data-scroll]');
  const draft=takeDraft();let live=true,config,profiles,session='',history=[],messages=[],files=[],attached=[],run='',cursor=0,timer=0,approval='',pending=false,dialog=null,prefs={instructions:'',templates:[],defaultParallel:false};
  let customTemplates=[];let sessionProviderMismatch=false;
  let flightApproval=false,approvedHere=false;
  const groups=new Set(['workspace',...(draft?.groups||[])]);
  const fail=e=>{if(live)toast(e.message||String(e),'err');};
  const active=()=>profiles?.profiles.find(p=>p.id===profiles.active);
  const edit=value=>{text.value=value;text.focus();};
  const phase=s=>q('[data-status]').textContent=s;
  const note=s=>q('[data-progress]').textContent=s;
  const pin=()=>{scroll.scrollTop=scroll.scrollHeight;};
  const remember=()=>{try{sessionStorage.setItem(sidKey,session);}catch{}};
  function idle(){phase(config?.runtimeError||(active()?.ready?'就绪 · '+active().model:config?.local===false?'模型未配置 · 请在服务主机设置密钥':'请配置供应商凭据'));updateMismatch();}
  function escProviderName(pid){return profiles?.profiles.find(p=>p.id===pid)?.name||pid;}
  function updateMismatch(){
    const sendBtn=q('[data-send]');
    if(sessionProviderMismatch && session){sendBtn.disabled=true;return;}
  }
  function renderProviderBanner(){
    let banner=q('[data-mismatch-banner]');
    if(sessionProviderMismatch && session){
      if(!banner){banner=document.createElement('div');banner.className='pi-mismatch';banner.setAttribute('data-mismatch-banner','');q('.pi-compose').prepend(banner);}
      banner.innerHTML=`<span>当前会话属于另一模型配置，为避免把上下文发给错误供应商已暂停发送。</span><button class="mini" data-fork-here>以此对话新建分支</button>`;
      banner.querySelector('button').onclick=async()=>{const d=await call('sessions/'+session+'/fork');clear();await open(d.id);};
    } else if(banner)banner.remove();
  }
  function refreshPermission(){
    q('[data-permissions]').innerHTML=Object.entries(config.groups).map(([k,name])=>{
      const count=config.tools.filter(t=>t.enabled&&t.group===k).length;
      return `<label class="pi-check"><input type="checkbox" data-group="${k}" ${groups.has(k)?'checked':''} ${!count||run?'disabled':''}><span>${esc(name)}</span><small>${count||'未启用'}</small></label>`;
    }).join('');
    const available=config.tools.filter(t=>t.enabled&&groups.has(t.group));
    q('[data-tools]').innerHTML=available.map(t=>`<div><b>${esc(t.title)}</b><p>${esc(t.description)}</p></div>`).join('')||'仅对话';
    q('[data-sources]').textContent='数据与工具 · '+available.length;
    q('[data-privacy]').textContent=`提问、会话文字及授权工具摘要将发至 ${active()?.name||'所选服务'}。${groups.has('device')?'已开放设备请求，写入需确认。':''}`;
    q('[data-selected]').innerHTML=attached.map((n,i)=>`<button class="mini" data-remove="${i}" ${run?'disabled':''}>${'ABCD'[i]} · ${esc(n)} ×</button>`).join('');
  }
  function renderTemplates(){
    const all=[...builtinTemplate.map((t,i)=>({name:t[0],prompt:t[1],groups:t[2],builtin:i})),...customTemplates.map((t,i)=>({...t,custom:i}))];
    if(config?.local===false)for(let i=all.length-1;i>=0;i--)if(all[i].groups?.some(k=>!config.groups[k]))all.splice(i,1);
    q('[data-templates]').innerHTML=all.map((t,i)=>`<button data-tpl="${i}" title="${esc(t.prompt.slice(0,90))}">${esc(t.name)}<span>↗</span></button>`).join('');
    q('[data-templates]')._items=all;
  }
  function renderFiles(){
    const filter=q('[data-search]').value.trim().toLowerCase();
    const rows=files.filter(f=>f.name.toLowerCase().includes(filter));
    q('[data-files]').innerHTML=rows.map(f=>`<label class="pi-check"><input type="checkbox" data-file="${esc(f.name)}" ${attached.includes(f.name)?'checked':''} ${run?'disabled':''}><span>${esc(f.name)}</span><small>${Math.ceil(f.size/1024)} KB</small></label>`).join('')||'<p class="pi-note">没有匹配记录，可在记录页上传。</p>';
  }
  async function loadFiles(){
    if(!state.modules.includes('record')){q('[data-files]').textContent='请先开启记录模块';return;}
    files=(await api('/api/record/list')).files||[];
    if(live)renderFiles();
  }
  function choose(p){
    profiles=p;
    q('[data-profile]').innerHTML=p.profiles.map(v=>`<option value="${esc(v.id)}">${esc(v.name)} · ${esc(v.model)}</option>`).join('');
    q('[data-profile]').value=p.active;
    refreshPermission();idle();
    q('[data-send]').disabled=!!config.runtimeError||!active()?.ready;
  }
  function clear(){session='';sessionProviderMismatch=false;renderProviderBanner();remember();attached=[];messages=[];chat.replaceChildren();q('.pi-empty').hidden=false;
    q('[data-meter]').textContent='';groups.clear();groups.add('workspace');text.value='';refreshPermission();renderFiles();idle();}
  function replace(items){
    messages=items;chat.replaceChildren();q('.pi-empty').hidden=!!messages.length;
    for(const m of items)addMessage(chat,m,edit);pin();
  }
  async function open(sid){
    const doc=await call('sessions/'+sid);
    if(!live)return;
    session=sid;remember();replace(doc.messages);phase(doc.title);
    sessionProviderMismatch = profiles.active !== doc.profile;
    if(sessionProviderMismatch)phase(`历史会话来自「${escProviderName(doc.profile)}」· 切换供应商后才能继续追问（也可点“新”分支）`);
    q('[data-send]').disabled=sessionProviderMismatch||!!config.runtimeError||!active()?.ready;
    renderProviderBanner();
  }
  async function prefsDialog(){
    prefs=await call('preferences');
    if(!live)return;
    dialog=document.createElement('dialog');dialog.className='confirm-dialog pi-modal';
    dialog.innerHTML=`<section class="pi-form">
      <div class="pi-head"><h2>个人分析偏好与自定义模板</h2><button data-close>关闭</button></div>
      <label>个人分析偏好（拼入系统提示的偏好区，不覆盖安全规则）<textarea rows="4" maxlength="2000" data-inst placeholder="例如：我主要关注航向收敛与 GPS 融合质量，报告用对比表格，参数给出单位。">${esc(prefs.instructions||'')}</textarea></label>
      <label class="pi-check"><input type="checkbox" data-defpar ${prefs.defaultParallel?'checked':''}> 默认开启并行只读加速</label>
      <div><b>自定义快捷模板</b><small class="pi-note">（显示在新会话的快捷卡片中）</small></div>
      <div data-tpl-list></div>
      <button class="mini" data-add-tpl type="button">＋ 添加模板</button>
      <div class="pi-action-row"><span class="spacer"></span><button class="primary" data-save-prefs type="button">保存偏好</button></div>
    </section>`;
    const list=dialog.querySelector('[data-tpl-list]');
    const rows=(prefs.templates||[]).map(t=>({...t}));
    const draw=()=>{list.innerHTML=rows.map((t,i)=>`<div class="pi-pair" style="margin-top:6px;align-items:center">
      <input type="text" maxlength="30" placeholder="模板名称" data-tn="${i}" value="${esc(t.name)}">
      <input type="text" maxlength="1000" placeholder="提示词内容" data-tp="${i}" value="${esc(t.prompt)}">
      <button type="button" class="mini ghost" data-del-tpl="${i}" style="grid-column:span 2;justify-self:end">删除此模板</button></div>`).join('')||'<p class="pi-note">暂无自定义模板</p>';};
    draw();
    list.oninput=e=>{if(e.target.dataset.tn!==undefined)rows[+e.target.dataset.tn].name=e.target.value; if(e.target.dataset.tp!==undefined)rows[+e.target.dataset.tp].prompt=e.target.value;};
    dialog.onclick=async e=>{
      if(e.target.closest('[data-close]')){dialog.close();return;}
      const del=e.target.closest('[data-del-tpl]')?.dataset.delTpl;
      if(del!==undefined){rows.splice(+del,1);draw();return;}
      if(e.target.closest('[data-add-tpl]')){rows.push({name:'我的检查模板',prompt:'',groups:['monitor']});draw();return;}
      if(e.target.closest('[data-save-prefs]')){
        const saved=await call('preferences',{instructions:dialog.querySelector('[data-inst]').value,defaultParallel:dialog.querySelector('[data-defpar]').checked,
          templates:rows.filter(r=>r.name.trim()&&r.prompt.trim()).map(r=>({name:r.name.trim(),prompt:r.prompt.trim(),groups:r.groups?.length?r.groups:['monitor']}))});
        prefs=saved;customTemplates=saved.templates;renderTemplates();q('[data-parallel]').checked=saved.defaultParallel;
        toast('偏好与模板已保存在本机');dialog.close();
      }
    };
    document.body.append(dialog);dialog.onclose=()=>dialog?.remove();dialog.showModal();
  }

  async function historyDialog(){
    history=(await call('sessions')).items;
    if(!live)return;
    dialog=document.createElement('dialog');dialog.className='confirm-dialog pi-modal';
    dialog.innerHTML=`<section class="pi-form"><div class="pi-head"><h2>本机会话</h2><button data-close>关闭</button></div>
      <input type="search" placeholder="搜索会话标题" aria-label="搜索会话标题"><div class="pi-history"></div></section>`;
    const list=dialog.querySelector('.pi-history'),filter=dialog.querySelector('input');
    const draw=()=>{list.innerHTML=history.filter(s=>s.title.toLowerCase().includes(filter.value.toLowerCase())).map(s=>`<div data-sid="${s.id}">
      <button class="pi-history-title" data-op="open">${esc(s.title)}<small>${esc(s.model)} · ${new Date(s.updated*1000).toLocaleString()}</small></button>
      <div class="pi-action-row"><button class="mini" data-op="rename">改名</button><button class="mini" data-op="fork">分支</button><button class="mini" data-op="delete">删除</button></div></div>`).join('')||'暂无会话';};
    draw();filter.oninput=draw;
    dialog.onclick=async e=>{
      if(e.target.closest('[data-close]')){dialog.close();return;}
      const op=e.target.closest('[data-op]')?.dataset.op,sid=e.target.closest('[data-sid]')?.dataset.sid;
      if(!op||!sid)return;
      try {
        if(op==='open'){await open(sid);dialog.close();return;}
        const title=op==='rename'?await askPrompt('会话标题',history.find(h=>h.id===sid).title,{maxLength:80}):'';
        if(title===null||(op==='delete'&&!await askConfirm('删除本机保存的这段会话？',{okText:'删除',danger:true})))return;
        const doc=await call('sessions/'+sid+'/'+op,{title});
        if(op==='fork'){await open(doc.id);dialog.close();return;}
        if(op==='delete'&&session===sid)clear();
        history=(await call('sessions')).items;draw();
      }catch(err){fail(err);}
    };
    document.body.append(dialog);dialog.onclose=()=>dialog?.remove();dialog.showModal();
  }
  function busy(on){
    for(const k of ['new','history','profile','settings','attach','export'])q('[data-'+k+']').disabled=on;
    q('[data-stop]').hidden=q('[data-follow]').hidden=q('[data-progress]').hidden=!on;
    q('[data-send]').textContent=on?'补充':'发送 ↑';
    q('[data-send]').disabled=!!config.runtimeError||!active()?.ready;
    if(!on)q('[data-approval]').hidden=true;
    refreshPermission();renderFiles();
  }
  function ask(a){
    const box=q('[data-approval]');
    if(!a){box.hidden=true;approval='';return;}
    if(a.id===approval)return;
    approval=a.id;box.hidden=false;
    flightApproval=a.tool==='fly_waypoints';
    const label=flightApproval?(a.details.target==='aircraft'?'已核对实机、所有航点、现场净空及飞手接管条件，授权立即执行此航线':'已核对航点，仅授权启动共轴仿真'):'我已核对目标设备、动力已断开且飞控已上锁';
    const details=flightApproval?`<div class="ms-verify"><p>${esc(a.details.port)} · ${esc(a.details.protocol)}　${a.details.points.length} 点 · ${a.details.length} m · 名义 ${a.details.seconds.toFixed(1)} s</p>
      <p><strong>${a.details.return_home?'末点后返航至飞控起飞点上方 · 保持高度 · 里程和时间仅计去程':'末点后交还控制 · 不返航'}</strong></p>
      <div><table><thead><tr><th>点</th><th>北 m</th><th>东 m</th><th>上 m</th><th>速度 m/s</th><th>驻留 s</th></tr></thead>
      <tbody>${a.details.points.map((p,i)=>`<tr><td>${i+1}</td>${[p.n,p.e,p.up,p.speed,p.hold].map(x=>`<td>${esc(String(x))}</td>`).join('')}</tr>`).join('')}</tbody></table></div>
      <small>北、东、上均相对本次悬停点。此申请不包含地图中的禁入区，确认后立即进入任务页。</small></div>`:
      `<pre>${esc(JSON.stringify(a.details,null,2))}</pre>`;
    box.innerHTML=`<strong>${esc(a.title)}</strong>${details}
      ${a.hardware||flightApproval?'<label class="pi-check"><input type="checkbox">'+label+'</label>':''}
      <div class="pi-action-row"><small>本次有效 · 90 秒后过期</small><button data-no>拒绝</button><button class="primary" data-yes ${a.hardware||flightApproval?'disabled':''}>确认执行</button></div>`;
    const check=box.querySelector('input');if(check)check.onchange=()=>q('[data-yes]').disabled=!check.checked;
  }
  function consume(r){
    cursor=r.cursor;session=r.session;remember();
    const atBottom=scroll.scrollHeight-scroll.scrollTop-scroll.clientHeight<90;
    if(r.messages)replace(r.messages);
    for(const e of r.events||[]){
      if(e.type==='message'){messages.push(e.item);addMessage(chat,e.item,edit);q('.pi-empty').hidden=true;}
      if(e.type==='delta'&&messages[e.index]){messages[e.index].text+=e.text;updateMessage(chat.children[e.index],messages[e.index]);}
      if(e.type==='calling')note('正在调用 · '+e.title);
    }
    if(atBottom)pin();
    if(r.flightGrant && approvedHere && !document.hidden && document.hasFocus()){
      approvedHere=false;
      import('../mission-handoff.js').then(async handoff=>{
        if(!live||document.hidden||!document.hasFocus())return;
        handoff.authorize(r.flightGrant);await showView('mission');
      }).catch(fail);
    }
    ask(r.approval);
    const usage=Object.values(r.usage||{}).reduce((n,v)=>n+v,0);
    q('[data-meter]').textContent=`${r.turns} 轮 · ${usage.toLocaleString()} tokens · ${r.elapsed} s`;
    if(r.finished){run='';busy(false);phase(r.code==='ok'?'回答完成':phases.done);return;}
    phase(phases[r.state]||'处理中');if(r.state!=='tool')note(phases[r.state]+'…');
    q('[data-send]').disabled=q('[data-follow]').disabled=!r.ready;
  }
  async function poll(){
    if(!live||!run)return;
    try {const r=await call('run/'+run+'?since='+cursor);if(!live)return;consume(r);}
    catch(e){if(!live)return;if(e.status===404||e.status===403){run='';busy(false);fail(e);return;}phase('重连中');}
    if(run&&live)timer=setTimeout(poll,300);
  }
  async function send(kind='steer'){
    if(!text.value.trim()||pending)return;
    pending=true;
    try {
      if(run){await call('run/'+run+'/'+kind,{text:text.value});text.value='';return;}
      const r=await call('run',{text:text.value,session,profile:profiles.active,groups:[...groups].filter(k=>config.groups[k]),files:attached,view:draft?.view||'agent',parallelTools:q('[data-parallel]').checked});
      if(!live)return;
      text.value='';run=r.run;busy(true);consume(r);poll();
    }catch(e){fail(e);}finally{pending=false;}
  }
  el.onclick=async e=>{
    const b=e.target.closest('button');if(!b||!config)return;
    const has=k=>b.hasAttribute('data-'+k);
    try{
      if(has('prefs'))await prefsDialog();
      if(has('settings'))dialog=providerDialog(profiles,next=>{if(profiles.active!==next.active){clear();}choose(next);renderProviderBanner();});
      if(has('history'))await historyDialog();
      if(has('new'))clear();
      if(has('send'))await send();
      if(has('follow'))await send('followUp');
      if(has('stop'))await call('run/'+run+'/cancel',{});
      if(has('yes')||has('no')){
        const checked=!!q('[data-approval] input')?.checked;
        approvedHere=!!(flightApproval&&has('yes')&&checked);
        try{await call('run/'+run+'/confirm',{allow:has('yes'),flight:approvedHere,ground:!flightApproval&&checked,token:approval});}
        catch(err){approvedHere=false;throw err;}
      }
      if(has('reload'))await loadFiles();
      if(has('export')&&messages.length)saveReport(history.find(h=>h.id===session)?.title||'天枢分析报告',messages);
      if(has('sources')||has('attach')){el.classList.remove('pi-compact');el.classList.add('pi-open');if(has('attach')){await loadFiles();q('[data-search]').focus();}}
      if(has('hide')){el.classList.add('pi-compact');el.classList.remove('pi-open');}
      if(b.dataset.tpl!==undefined){const item=q('[data-templates]')._items?.[Number(b.dataset.tpl)];if(item){(item.groups||[]).forEach(k=>groups.add(k));refreshPermission();edit(item.prompt);}}
      if(has('remove')){attached.splice(Number(b.dataset.remove),1);renderFiles();refreshPermission();}
    }catch(err){fail(err);}
  };
  el.onchange=async e=>{
    const t=e.target;
    if(t.dataset.group){if(t.checked)groups.add(t.dataset.group);else groups.delete(t.dataset.group);
      if(!groups.has('records'))attached=[];refreshPermission();renderFiles();}
    if(t.dataset.file){
      if(t.checked&&attached.length>=4){t.checked=false;toast('最多选择 4 份日志','err');return;}
      if(t.checked){attached.push(t.dataset.file);groups.add('records');groups.add('analysis');}
      else attached=attached.filter(n=>n!==t.dataset.file);
      refreshPermission();
    }
    if(t===q('[data-profile]')){
      if(config.local===false){clear();choose({...profiles,active:t.value});return;}
      try {const p=await call('providers/select',{id:t.value});clear();choose(p);}
      catch(err){t.value=profiles.active;fail(err);}
    }
  };
  q('[data-search]').oninput=renderFiles;
  text.onkeydown=e=>{if(e.key==='Enter'&&!e.shiftKey&&!e.isComposing){e.preventDefault();if(!q('[data-send]').disabled)send();}};
  const paired=()=>{if(live && !config)showView('agent');};
  window.addEventListener('linkhub:code',paired);
  try {
    config=await call('status');if(!live)return;
    if(config.local===false){
      q('[data-settings]').hidden=true;
      q('.pi-empty p').textContent='已配对 · 独立会话。使用网关已配置的模型，只读分析遥测与所选记录。';
      for(const k of groups)if(!config.groups[k])groups.delete(k);
    }
    prefs=await call('preferences').catch(()=>({instructions:'',templates:[],defaultParallel:false}));
    customTemplates=prefs.templates||[];q('[data-parallel]').checked=prefs.defaultParallel;renderTemplates();
    if(draft){attached=draft.files.slice(0,4);edit(draft.text);if(attached.length){groups.add('records');groups.add('analysis');}(draft.groups||[]).forEach(g=>groups.add(g));}
    choose(config.providers);await loadFiles();if(!live)return;
    if(config.active){run=config.active.run;cursor=-1;busy(true);poll();}
    else if(!draft){const previous=sessionStorage.getItem(sidKey);if(previous)await open(previous);}
  }catch(e){phase(e.message);if(!config)q('.pi-empty').innerHTML='<p>'+esc(e.message)+'</p>';}
  return ()=>{live=false;window.removeEventListener('linkhub:code',paired);clearTimeout(timer);dialog?.close();};
}
