/** @file widgets/calib.js @module LinkHub/传感器校准
 * @brief 三轴引导与参数工作台，主动读取，设备应答驱动状态。
 * @details 采集期间串行拉取进度，隐藏时暂停，失联不复用上轮成功状态。
 * @frame 磁芯片坐标系 @units µT、ms */
import { esc, put } from '../core.js';

const labels = ['偏置 X','偏置 Y','偏置 Z','M11','M12','M13','M21','M22','M23','M31','M32','M33','场强'];
const titles = {guided:'开始三轴引导', start:'开始自由采集', fit:'拟合并应用到 RAM',
  save:'保存到 Flash', load:'用 Flash 覆盖 RAM', apply:'写入 RAM'};
const hints = ['沿竖直轴匀速旋转，亮起 7 格后换姿态。','正在晃动，请减小加速度。',
  '姿态未对齐，请让图示方向朝向地面。','转得太慢，建议每圈 6–10 秒。','转得太快，请放慢。','转轴不稳，请保持单轴转动。'];
const fmt = v => v == null ? '—' : Number(v.toPrecision(9)).toString();
const number = (v,n=2) => v == null ? '—' : v.toFixed(n);
const button = (key,label,ok=true,primary=false) => `<button type="button" data-op="${key}" class="${primary?'primary':'ghost'}" ${ok?'':'disabled'}>${label}</button>`;
const diff = (a,b) => labels.map((k,i)=>a?.[i]===b?.[i]?'':`<tr><td>${k}</td><td>${fmt(a?.[i])}</td><td>${fmt(b?.[i])}</td></tr>`).join('');
function ring(mask,title,axis,active) {
  const n=mask?.toString(2).replaceAll('0','').length;
  const arcs=Array.from({length:8},(_,i)=>`<circle cx="50" cy="50" r="41" pathLength="360" stroke-dasharray="39 321" transform="rotate(${i*45-87} 50 50)" class="${mask&(1<<i)?'on':''}"/>`).join('');
  return `<div class="mc-pose ${active?'current':''}"><svg viewBox="0 0 100 100" aria-hidden="true">${arcs}<text x="50" y="56">${n==null?'—':n+'/8'}</text></svg><b>${title}</b><small>${n>=7?'覆盖达标':axis+' 朝下'}</small></div>`;
}
function confirmAction(root,id,changes) {
  const modal=document.createElement('dialog');
  modal.className='mc-confirm';
  const msg={save:'将覆盖机内原标定。擦写时请保持供电，完成后自动逐项读回。',
    apply:'只写入本次运行的 RAM。保存到 Flash 后才能掉电保留。',load:'本次尚未保存的 RAM 参数将被覆盖。',
    fit:'拟合通过后立即替换 RAM 中的参数。',guided:'三圈完成后自动拟合，通过即更新 RAM。',start:'绕三轴缓慢旋转，覆盖各个方向后手动拟合。'};
  modal.innerHTML=`<form method="dialog"><h3>${titles[id]}</h3><p>${msg[id]}</p>${changes?`<table><thead><tr><th>芯片系</th><th>当前</th><th>更新后</th></tr></thead><tbody>${changes}</tbody></table>`:''}
    <label><input type="checkbox" required> 已上锁，执行机构已断动力${id==='save'?'，已核对场强、朝北与朝东方向':''}</label>
    <div><button value="cancel" formnovalidate class="ghost" autofocus>取消</button> <button value="yes" class="primary">确认${titles[id]}</button></div></form>`;
  document.body.append(modal);
  return new Promise(resolve=>{root.mcModal=modal;modal.onclose=()=>{root.mcModal=null;const ok=modal.returnValue==='yes';modal.remove();resolve(ok);};modal.showModal();});
}

export default {
  id:'calib', name:'磁标定向导', group:'配置', need:'calib', w:8, h:5.2,
  mount(el,ctx) {
    let bearings={},pending=null,data={}, assess={}, alive=true, busy=false, stale=true, timer, watching=false, editing=false;
    el.innerHTML=`<div class="mc-panel">
      <header><div><small>磁力计 · 芯片坐标系</small><strong data-m="chip">等待读取</strong></div><div data-m="actions"></div></header>
      <div role="status" data-m="notice">请先上锁、断开执行机构动力。读取时会短暂进入 DBG，随后恢复遥测。</div>
      <div data-m="stats" class="mc-stats"></div>
      <nav><button data-tab="guide" aria-pressed="true">校准引导</button><button data-tab="params">参数与存储</button><button data-tab="quality">质量判读</button></nav>
      <section data-m="guide"></section>
      <section data-m="params" hidden><div data-m="paramsView"></div><form data-m="editor" hidden>
        <h4>手动参数 · 芯片系</h4><div class="mc-row"><input type="file" data-m="file" accept=".json" hidden>${button('import','导入 RAM 备份')}${button('importFlash','导入 Flash 备份')}</div><p>按行填写软铁矩阵，保留安装轴向。场强 15–100 µT，偏置各轴 ±200 µT。</p>
        <div class="mc-grid">${labels.map((k,i)=>`<label>${k}<input required type="number" step="any" name="p${i}"></label>`).join('')}</div>
        <div class="mc-row">${button('cancel','取消编辑')}${button('apply','写入 RAM',true,true)}</div></form></section>
      <section data-m="quality" hidden></section>
      <footer data-m="persist"></footer></div>`;
    const q=k=>el.querySelector(`[data-m="${k}"]`);
    const notice=(msg,error=false)=>{q('notice').textContent=msg;q('notice').classList.toggle('warning',error);};
    const tab=k=>{
      for(const b of el.querySelectorAll('[data-tab]')) {const on=b.dataset.tab===k;b.setAttribute('aria-pressed',on);q(b.dataset.tab).hidden=!on;}
    };
    function render() {
      const d=data, version=d.version===2, active=d.guiding||d.collecting;
      const ready=!stale&&version&&!d.blocked&&d.age_ms!=null&&d.age_ms<=500;
      const writable=ready&&!active&&!editing;
      const stage=[1,2,5].indexOf(d.stage);
      q('chip').textContent=(d.chip||'等待读取')+(stale&&d.chip?' · 上次快照':d.blocked?' · 已锁定':d.age_ms>500?' · 样本过期':'');
      put(q('actions'),button('status',busy?'通信中…':'读取标定',!busy&&!editing,true));
      const metrics=[['快照场强',number(d.norm,1),'µT'],['磁样本龄',d.age_ms??'—','ms'],['有效样本',d.samples??'—','/ 400']];
      put(q('stats'),metrics.map(([k,v,u])=>`<div><small>${k}</small><b>${v} <em>${u}</em></b></div>`).join(''));
      const poses=[['水平旋转','+Z'],['机头朝下','+X'],['右侧朝下','+Y']];
      const hint=d.version===1?(d.guide?esc(d.guide)+' · '+d.sectors+'/8 · ':'')+'旧固件只读，RAM 值已舍入，Flash 未查询。完整参数和三轴引导需要新版统一镜像。':
        active&&!ready?'请检查磁力计连接及样本龄。':d.guiding?hints[d.reason]||hints[0]:d.collecting?'向各个方向慢转，至少 30 个样本，建议 100 个以上。':
        d.chip==='NONE'?'未检测到磁力计，请检查接线和供电。':d.age_ms>500?'磁样本已过期，请检查接线和供电。':d.applied?'拟合已应用到 RAM。请查阅质量判读，再核对朝北和朝东时的航向。':d.applied===false?'拟合未通过，原标定未替换。请查看质量判读。':'远离磁铁、钢桌和通电电机，每圈用 6–10 秒。三圈完成后自动拟合。';
      put(q('guide'),`<div class="mc-poses">${poses.map(([name,axis],i)=>ring(d.masks?.[i],name,axis,stage===i)).join('')}</div>
        <p>${hint}</p><div class="mc-row">${active?button('stop','停止采集',!stale)+button('watch',watching?'暂停刷新':'继续刷新'):button('guided','三轴引导',writable,true)+button('start','自由采集',writable)}${d.free_ready?button('fit','拟合并应用',ready&&d.samples>=30,true):''}</div>`);
      const fields=labels.map((k,i)=>`<tr class="${d.ram?.[i]!==d.flash?.[i]?'changed':''}"><td>${k}</td><td>${fmt(d.ram?.[i])}</td><td>${fmt(d.flash?.[i])}</td></tr>`).join('');
      put(q('paramsView'),`<div class="mc-row">${button('edit','编辑 RAM',writable)}${button('load','从 Flash 恢复',writable&&d.flash&&!d.same)}${button('export','导出 JSON',version&&!!(d.ram||d.flash))}</div>
        <p>偏置与场强使用 µT，软铁矩阵 M 按行排列。横线表示没有有效记录。</p><table><thead><tr><th>参数</th><th>RAM · 生效</th><th>Flash · 掉电保留</th></tr></thead><tbody>${fields}</tbody></table>`);
      q('paramsView').hidden=editing;q('editor').hidden=!editing;
      const heading=Object.entries(bearings).map(([id,v])=>`<div class="mc-check"><b>${id==='north'?'北':'东'} · ${v.yaw}°</b><span>偏差 ${v.error}° · ${esc(v.gate)}</span></div>`).join('');
      put(q('quality'),`<h4>${d.manual?'手动参数 · 无拟合统计':d.applied==null?'等待本轮拟合':d.applied===false?'飞控拒绝拟合':assess.ok?'飞控通过 · 建议项达标':'飞控通过 · 有待复核项'}</h4>${(assess.checks||[]).map(c=>`<div class="mc-check"><b>${esc(c.name)}</b><span class="${c.ok?'':'warning'}">${esc(c.msg)}</span></div>`).join('')}
        <p>样本分布、残差和场强用于辅助判断。49 ± 8 µT 为长沙参考值，异地需核对当地地磁场。姿态覆盖是散布矩阵特征值比，与扇区数分开计算。</p>
        <p>保存前让机头水平朝北、再朝东，检查航向及变化方向。使用独立真北参照，避免靠近手机、磁吸支架。显示的是飞控倾角补偿航向，单次读数不代表航向精度。</p>
        <div class="mc-row">${button('north','朝北取样',writable&&!!d.ram)}${button('east','朝东取样',writable&&!!d.ram)}</div>${heading}
        ${d.heading?.FRD?`<p>机体 FRD · ${d.heading.FRD.join(' / ')} µT</p>`:''}`);
      put(q('persist'),`<div><b>${stale?'等待读取确认':d.same?'RAM 与 Flash 一致':d.version===1?'旧版只读 · 未查询 Flash':d.flash?'RAM 与 Flash 不同':'Flash 无有效标定'}</b><small>${stale?'请重新读取后再操作':d.version===1?'不支持精确读写':d.verified==='save'?'13 项已独立读回核对':d.same?'无需重复擦写':'写入 RAM 后需另行保存'}</small></div>${button('save','保存到 Flash',writable&&!d.same&&(d.manual||d.applied)===true,true)}`);
    }
    async function run(id,poll=false) {
      if(!alive)return;if(busy){if(poll===false&&['stop','watch','fit'].includes(id))pending=id;return;}
      if(id!=='export')clearTimeout(timer);
      if(id==='watch'){watching=!watching;render();if(watching)run('status',true);return;}
      if(id==='export'){
        const url=URL.createObjectURL(new Blob([JSON.stringify({format:'LinkHub-MC2',labels,data,assess,bearings},null,2)],{type:'application/json'}));
        const a=document.createElement('a');a.href=url;a.download=`mag-${data.chip}-${data.received_ms}.json`;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);return;
      }
      if(id==='import'||id==='importFlash'){
        const file=q('file');file.value='';
        file.onchange=async()=>{
          const input=file.files[0];if(!input)return;
          try{
            if(input.size>65536)throw Error('文件超过 64 KiB');
            const pack=JSON.parse(await input.text());
            if(pack.format!=='LinkHub-MC2'||pack.data?.version!==2||pack.data?.chip!==data.chip)throw Error('备份格式或芯片型号不匹配');
            const list=pack.data[id==='importFlash'?'flash':'ram'];
            if(!Array.isArray(list)||list.length!==13||!list.every(Number.isFinite))throw Error('所选备份没有完整参数');
            if(!alive||!editing)return;
            list.forEach((v,i)=>{q('editor').elements['p'+i].value=v;});
            notice('已填入备份，尚未写入。请确认来自同一架飞行器和同一安装方向。');
          }catch(e){notice(e.message,true);}
        };
        file.click();return;
      }
      if(id==='cancel'||id==='edit'){
        editing=id==='edit';render();
        if(editing)labels.forEach((_,i)=>{q('editor').elements['p'+i].value=data.ram?.[i]??'';});return;
      }
      let values;
      if(id==='apply'){
        if(!q('editor').reportValidity())return;
        values=labels.map((_,i)=>Math.fround(q('editor').elements['p'+i].valueAsNumber));
        if(values.some(x=>!Number.isFinite(x)))return notice('请填写有限的数值',true);
      }
      busy=true;
      put(q('actions'),button('status','通信中…',false,true));
      try {
        if(titles[id]) {
          const changes=id==='save'?diff(data.flash,data.ram):id==='load'?diff(data.ram,data.flash):values?diff(data.ram,values):'';
          if(!await confirmAction(el,id,changes)||!alive)return;
        }
        if(!poll)notice(id==='save'?'正在擦写并独立读回，请勿断电…':'正在核对飞控应答…');
        const r=await ctx.api('/api/calib/step',{method:'POST',body:{id,token:data.token,values,confirm:!!titles[id]}});
        if(!alive)return;
        if(data.token!==r.data.token||r.data.version!==2)bearings={};
        if(r.data.heading)bearings[id]=r.data.heading;
        data=r.data;assess=r.assess||{};stale=false;editing=false;
        watching=!!(data.guiding||data.collecting)&&data.version===2;
        notice(data.verified?'已逐项读回核对 13 个参数。':watching?'正在采集 · 页面可暂停刷新，停止采集需单独操作。':data.applied===false?'本轮拟合未通过，禁止保存。':'已读取设备快照 · '+new Date(data.received_ms).toLocaleTimeString(),data.applied===false);
      } catch(e) {
        if(!alive)return;
        stale=true;watching=false;editing=false;notice(e.message+' · 请重新读取确认设备状态。',true);
      } finally {
        busy=false;
        if(alive){render();schedule();const action=pending;pending=null;if(action&&watching)run(action);}
      }
    }
    function schedule(){clearTimeout(timer);if(watching&&!document.hidden)timer=setTimeout(()=>run('status',true),650);}
    const click=e=>{const b=e.target.closest('button');if(b?.dataset.tab)tab(b.dataset.tab);else if(b?.dataset.op)run(b.dataset.op);};
    const prevent=e=>e.preventDefault();q('editor').addEventListener('submit',prevent);
    el.addEventListener('click',click);document.addEventListener('visibilitychange',schedule);render();
    return ()=>{alive=false;clearTimeout(timer);el.mcModal?.close();el.removeEventListener('click',click);document.removeEventListener('visibilitychange',schedule);};
  },
};
