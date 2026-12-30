/** @file mission.js
 * @module LinkHub/任务飞行
 * @brief 航点、禁入区、参考剖面与手动、自动飞行控制。文件只含规划输入，不保存授权和飞控连接。
 * @frame NED 垂向取反，北、东、上相对 CH10 授权点
 * @units m、s、m/s
 * @ref PROTOCOL-001
 */
import {api,toast,esc,authHeaders,hasModule} from '../core.js';
import {RouteMap,profile,preview} from '../mission-map.js';
import {anchorOf,basemap,setupGeo,simplify,globalPoint} from '../mission-geo.js';
import {session} from '../mission-session.js';

const point=(n,e,up=0)=>({n,e,up,speed:.75,hold:.5});
const demo=()=>({points:[point(3,0,.5),point(3,3),point(0,0)],zones:[],detour:true});
const key='linkhub.local-mission.v1';
const action=(k,t,cl='')=>`<button type="button" class="${cl}" data-m="${k}">${t}</button>`;
const jog=(i,txt)=>`<button type="button" data-dir="${i}" aria-label="向${txt}微调">${txt}</button>`;
const check=spec=>api('/api/mission/plan',{method:'POST',body:spec});
const empty=()=>({points:[],zones:[],detour:true});
function download(name,text,type){
  const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([text],{type}));a.download=name;a.click();
  setTimeout(()=>URL.revokeObjectURL(a.href),1000);
}
function readFile(text){
  const {format,points,zones,detour,anchor,return_home=false}=JSON.parse(text);
  if(typeof return_home!=='boolean')throw new Error('结束返航选项必须为布尔值');
  if(format!=='unignc.local.v1'||!Array.isArray(points)||!Array.isArray(zones)||typeof detour!=='boolean'||
      points.length>128||zones.length>4)throw new Error('请选择 LinkHub 局部航线 v1 文件');
  function fields(list,keys){return list.map(p=>Object.fromEntries(keys.map(k=>{
    if(!Number.isFinite(p?.[k])||Math.abs(p[k])>1000)throw new Error('航线参数有误');return [k,p[k]];
  })));}
  return {...(anchor===undefined?{}:{anchor:anchorOf(anchor)}),points:fields(points,['n','e','up','speed','hold']),zones:fields(zones,['n','e','radius']),detour,return_home};
}
export function render(container){
  const root=document.createElement('div');root.className='mission';container.append(root);
  root.innerHTML=`<header class="ms-heading"><div><h2>任务飞行</h2><span>局部坐标 · 北 / 东 / 上，单位米 · 以授权时的悬停点为原点</span></div>
    <div class="ms-actions">${action('demo','示例航线')}${action('load','导入')}${action('save','导出航线')}<input data-m="file" type="file" accept=".json" hidden></div></header>
    <div class="ms-grid"><div class="ms-main">
      <section class="ms-chart"><div class="ms-bar"><b>航线平面</b><span class="ms-live-label" data-m="source"></span><div class="ms-actions">${action('points','＋ 航点')}${action('draw','画轨迹')}${action('zones','＋ 禁入区')}${action('pan','平移')}${action('plus','＋')}${action('minus','−')}${action('fit','适配')}${action('clear','清空')}</div></div>
        <div class="ms-geo-bar"><select data-m="layer" aria-label="任务地图底图"><option value="">离线网格</option><option value="osm">街道地图</option><option value="esri">卫星影像</option></select><span data-m="origin"></span><span data-m="pointer"></span></div>
        <details class="ms-geo"><summary>WGS84 地图与飞控航点库</summary><div class="ms-geo-inputs">
         <label>参考纬度 °<input type="number" step="any" data-m="lat" placeholder="纬度"></label><label>参考经度 °<input type="number" step="any" data-m="lon" placeholder="经度"></label><label>悬停高度 m<input type="number" step="0.1" data-m="alt" value="10"></label></div>
         <div class="ms-actions">${action('bind','绑定原点')}${action('fix','实时定位')}${action('unbind','解除绑定')}${action('archiveRead','读航点')}${action('archiveWrite','写航点并校验')}</div>
         <small data-m="archiveStatus">先绑定原点再选择在线底图。地理库仅地面上锁交换，写入不会启动飞行。绘制的轨迹会简化为停留航点，执行按相对位移。</small></details>
        <canvas data-m="map" aria-label="北向上、东向右的航点与禁入区平面图"></canvas>
        <div data-m="credit"></div><div class="ms-legend"><span class="ms-cyan">规划</span><span class="ms-blue">导航估计</span><span class="ms-amber">仿真真值</span><span class="ms-note" data-m="hint"></span></div>
      </section>
      <section class="ms-profile"><div class="ms-bar"><b>参考剖面</b><div class="ms-legend"><span class="ms-cyan">高度差 m</span><span class="ms-amber">速度 m/s</span></div></div>
        <canvas data-m="profile" aria-label="名义高度差和速度随时间变化"></canvas>
        <div class="ms-scrub"><input type="range" data-m="seek" min="0" value="0" step="0.01" aria-label="预览航线时间"><output data-m="cursor"></output></div>
      </section>
    </div><div class="ms-rail">
      <section class="ms-control"><div class="ms-bar"><b data-m="mode"></b><strong data-m="phase"></strong><span data-m="progress"></span></div>
       <div class="ms-connect">${action('simulate','启动共轴仿真','primary')}${action('connect','接入实机')}${action('disconnect','断开')}</div>
       <label class="ms-sim-yaw" data-m="simYawRow">仿真初始机头<select data-m="simYaw" aria-label="仿真初始机头朝向">
         ${['北','东北','东','东南','南','西南','西','西北'].map((name,i)=>`<option value="${45*i}">${name} · ${45*i}°</option>`).join('')}
       </select><span>仅作用于仿真</span></label>
       <div class="ms-coords"><div>导航估计 <output data-m="actual"></output></div><div>位置目标 <output data-m="goal"></output></div><div data-m="truthRow">仿真真值 <output data-m="truth"></output></div></div>
       <div class="ms-controls">${action('start','执行航线','primary')}${action('pause','暂停')}${action('stop','退出任务','ms-danger')}</div>
       <div class="ms-home" data-m="homePanel">
        <div><strong>起飞点</strong><span data-m="range">待飞控确认</span></div>
        <div class="ms-home-tools"><label><input type="checkbox" data-m="after"> 任务结束后返航</label>${action('rtl','立即返航')}</div>
        <small data-m="homeNote">返航保持当前高度，到达后定点悬停。需要持续在线。</small>
       </div>
       <div data-m="message" role="status">仿真在 10 m 定点悬停后交给你操作，不连接实机。</div>
       <details data-m="manual"><summary>虚拟摇杆 · 双指操控</summary><div data-m="sticks" class="ms-sticks"></div><div class="ms-pad">${jog(1,'前')}${jog(4,'左')}${jog(2,'后')}${jog(3,'右')}${jog(5,'上')}${jog(6,'下')}</div>
       <small data-m="bodyNote">右杆按机身方向平移，左杆升降。</small></details>
       <details><summary>实机授权和接管条件</summary><small>机载网关用 UART8 AnoCom，地面站用 UART6 AnoCom 或 MAVLink 2。需统一固件。飞手已建立定点悬停，保持四杆居中、角度模式和有效定位。CH10 先低位至少 0.3 秒，再切至高位。动杆或撤销 CH10 可接管。退出任务后由原飞行模式继续控制，不会自动降落。仅限受控链路，尚未飞行验证。</small></details>
      </section>
      <section class="ms-editor"><div class="ms-bar"><b>航点编排</b><label><input type="checkbox" data-m="detour"> 自动绕行</label></div>
       <div class="ms-metrics" data-m="metrics"></div>
       <div data-m="table"></div><div class="ms-actions">${action('add','＋ 增加一行')}${action('home','追加悬停原点')}${action('undo','撤销')}</div>
       <div data-m="zonesTable"></div><small>最多 128 个执行点，4 个禁入圆。规划留 2 m 余量。参考时长含驻留，飞控落后时会自动放慢。静态绕行不能保证实际净距。</small>
      </section>
      <section class="ms-log"><div class="ms-bar"><b>执行记录</b><div class="ms-actions">${action('store','存入记录库')}${action('log','导出轨迹 CSV')}</div></div><ol data-m="events"></ol></section>
    </div></div>`;
  const $=k=>root.querySelector('[data-m="'+k+'"]');
  const map=new RouteMap($('map'));
  let spec=demo(),plan=null,rev=0,selection=-1,tool='points',cursor=0,drag=null,live=null,track=[],before=[],closed=false;
  try{const file=localStorage.getItem(key);if(file)spec=readFile(file);}catch{}
  const serialized=()=>JSON.stringify({format:'unignc.local.v1',...spec},null,2);
  const closeMap=basemap(map,draw),syncGeo=setupGeo(root,map,()=>({spec,plan}),edit,draw);
  const flight=session(root,()=>({valid:!!plan,spec,plan}),receive,(approved,result)=>{
    rev++;map.layer='';spec=approved;plan=result;cursor=0;before=[];rebuild();map.fit(spec,plan);
    $('metrics').textContent='天枢 · 已授权 '+result.route.length+' 点 · '+result.length+' m';
    $('seek').max=result.seconds;paintProfile();
  });
  // 界面也会用上一条回执锁住编辑区。只把新回执记成轨迹样本。
  function receive(s,running){
    if(s && s!==live){
      if(!live || (s.phase===1&&live.phase!==1 &&live.phase!==0)){
        map.fit(spec,plan);
        track=[];$('events').replaceChildren();cursor=0;$('seek').value=0;paintProfile();
      }
      if(s.phase===5 && live?.phase!==5){map.n=map.e=0;map.extent=3;}
      if(s.phase!==live?.phase||s.index!==live?.index||s.rtl!==live?.rtl||s.rtl_step!==live?.rtl_step){
        const li=document.createElement('li');li.textContent=`${(s.stamp/1000).toFixed(2)} s　${$('phase').textContent}　${$('progress').textContent}`;
        $('events').prepend(li);
      }
      if(s.phase>=1){
        if(track.at(-1)?.stamp===s.stamp)track[track.length-1]=s;
        else track.push(s);
      }
      if(track.length>30000)track.shift();
      if(s.home && (!live?.home || s.rtl===2 && live?.rtl!==2))map.fit(spec,plan,s.home);
      const extent=Math.max(...[s.position,s.target,s.truth,s.phase===5?null:s.home].filter(Boolean)
        .flatMap(([n,e])=>[Math.abs(n-map.n),Math.abs(e-map.e)]));
      if(extent>map.extent*.92)map.extent=Math.min(40,extent*1.35);
    }
    if(running && !root.classList.contains('ms-flying') && !s?.truth && s?.count)root.scrollIntoView({block:'start'});
    root.classList.toggle('ms-flying',running);
    live=s;$('log').disabled=!track.length;
    $('store').disabled=running||!track.length||!hasModule('record');
    for(const b of root.querySelectorAll('.ms-geo input,.ms-geo button,[data-m=draw],[data-m=pan],.ms-editor input,.ms-editor button,[data-m=demo],[data-m=load],[data-m=clear],[data-m=points],[data-m=zones]'))b.disabled=running;
    $('undo').disabled=running||!before.length;
    $('add').disabled=$('home').disabled=running||spec.points.length>=128;
    draw();
  }
  function draw(){
    const visible=track.length>1500?track.filter((_,i)=>i%Math.ceil(track.length/1500)===0||i===track.length-1):track;
    if(live?.phase===5)map.paint(empty(),null,visible,live,0,-1);
    else if([2,3,4].includes(live?.rtl))map.paint({...spec,points:[]},null,visible,live,0,-1);
    else map.paint(spec,plan,visible,live,cursor,selection);}
  function paintProfile(){
    profile($('profile'),plan,cursor);$('seek').disabled=!plan;
    if(!plan){$('cursor').textContent='等待规划';return;}
    const p=preview(plan,cursor);
    $('cursor').textContent=`${cursor.toFixed(1)} s · ${p.up.toFixed(2)} m · ${p.v.toFixed(2)} m/s`;
  }
  function rebuild(){
    syncGeo();
    $('detour').checked=spec.detour;
    $('after').checked=!!spec.return_home;
    for(const kind of ['points','zones']){
      const points=kind==='points',data=spec[kind],fields=points?['n','e','up','speed','hold']:['n','e','radius'];
      const names=points?['北 m','东 m','上 m','m/s','留 s']:['北 m','东 m','半径 m'];
      const header=`<div class="ms-line ${kind}"><span>#</span>${names.map(n=>'<span>'+n+'</span>').join('')}<span></span></div>`;
      const rows=data.map((p,i)=>`<div class="ms-line ${kind}" data-i="${i}" data-type="${kind}"><span>${points?i+1:'Z'+(i+1)}</span>${fields.map((k,m)=>
        `<input type="number" aria-label="${points?'航点':'禁入区'}${i+1} ${names[m]}" step="${k==='hold'?.1:.01}" value="${esc(String(p[k]))}" data-field="${k}">`).join('')}<button title="删除" aria-label="删除${points?'航点':'禁入区'}${i+1}">×</button></div>`).join('');
      $(points?'table':'zonesTable').innerHTML=data.length?header+rows:'';
    }
    $('undo').disabled=!before.length;
    $('add').disabled=$('home').disabled=spec.points.length>=128;
  }
  function backup(){before.push(structuredClone(spec));if(before.length>40)before.shift();}
  async function replan(fit=false){
    const version=++rev;plan=null;selection=-1;cursor=0;$('seek').value=0;
    if(!flight.active()&&live?.phase!==1)live=null;
    flight.paint();$('metrics').textContent='规划中…';draw();paintProfile();
    const warn=text=>{$('metrics').classList.add('invalid');$('metrics').textContent=text;};
    if(!spec.points.length){
      try{localStorage.setItem(key,serialized());}catch{}
      warn('点击平面图添加第一个航点');return;
    }
    try{
      const result=await check(spec);if(closed||rev!==version)return;
      plan=result;$('metrics').classList.remove('invalid');
      $('metrics').textContent=`${result.route.length} 个执行点 · 绕行 ${result.route.length-spec.points.length} 点 · ${result.length} m · 名义 ${result.seconds.toFixed(1)} s`;
      if(spec.return_home)$('metrics').textContent+=' · 另含返航，里程与时间仅计去程';
      if(fit)map.fit(spec,plan,live?.home);
      $('seek').max=plan.seconds;try{localStorage.setItem(key,serialized());}catch{}
    }catch(e){if(rev===version)warn(e.message);}
    if(rev===version){syncGeo();draw();paintProfile();flight.paint();}
  }
  function edit(change,fit=false){if(flight.active())return;backup();change();rebuild();void replan(fit);}
  function choose(kind){
    tool=kind;for(const k of ['points','zones','draw','pan'])$(k).setAttribute('aria-pressed',String(kind===k));
    $('hint').textContent=kind==='draw'?'按住划线，松开后追加航点':kind==='pan'?'拖动平移视图':kind==='points'?'点击加点 · 拖动修改 · 滚轮缩放':'点击放置禁入圆 · 拖动圆心';
  }
  for(const type of ['points','zones','draw','pan'])$(type).onclick=()=>choose(type);
  for(const k of ['plus','minus'])$(k).onclick=()=>{map.extent=Math.max(1.5,Math.min(80,map.extent*(k==='plus'?.75:1.333)));draw();};
  $('fit').onclick=()=>{map.fit(spec,plan,live?.home);draw();};
  $('clear').onclick=()=>edit(()=>{spec=empty();choose('points');});
  $('demo').onclick=()=>edit(()=>{spec=demo();choose('points');},true);
  $('undo').onclick=()=>{if(before.length&&!flight.active()){spec=before.pop();rebuild();void replan(true);}};
  $('add').onclick=()=>edit(()=>spec.points.push(point((spec.points.at(-1)?.n||0)+1,spec.points.at(-1)?.e||0)),true);
  $('home').onclick=()=>edit(()=>spec.points.push(point(0,0)),true);
  $('after').onchange=()=>edit(()=>{spec.return_home=$('after').checked;});
  $('detour').onchange=()=>edit(()=>{spec.detour=$('detour').checked;},true);
  $('seek').oninput=()=>{cursor=Number($('seek').value);draw();paintProfile();};
  for(const target of [$('table'),$('zonesTable')]){
    target.onclick=ev=>{
      const row=ev.target.closest('[data-i]');if(!row)return;
      const i=Number(row.dataset.i);
      if(ev.target.tagName==='BUTTON')edit(()=>spec[row.dataset.type].splice(i,1));
      else {selection=row.dataset.type==='points'?i:-1;draw();}
    };
    target.oninput=ev=>{
      const row=ev.target.closest('[data-i]');if(!row||flight.active())return;
      const v=ev.target.valueAsNumber;backup();$('undo').disabled=false;
      spec[row.dataset.type][row.dataset.i][ev.target.dataset.field]=Number.isFinite(v)&&Math.abs(v)<=1000?v:null;
      void replan(true);
    };
  }
  const cv=$('map');
  cv.onwheel=e=>{e.preventDefault();map.extent=Math.min(45,Math.max(1.5,map.extent*Math.exp(Math.sign(e.deltaY)*.14)));draw();};
  cv.onpointerdown=ev=>{
    if(!ev.isPrimary||ev.button!==0||flight.active())return;
    const p=map.location(ev);
    if(tool==='draw'||tool==='pan'){
      drag={id:ev.pointerId,kind:tool,x:ev.clientX,y:ev.clientY,n:map.n,e:map.e};cv.setPointerCapture(ev.pointerId);
      if(tool==='draw')map.sketch=[p];return;
    }
    const i=spec[tool].findIndex(q=>Math.hypot(q.n-p.n,q.e-p.e)*map.scale<17);
    if(i<0&&spec[tool].length>=(tool==='points'?128:4)){toast('已达到数量上限');return;}
    backup();cv.setPointerCapture(ev.pointerId);
    if(i<0)spec[tool].push(tool==='points'?point(p.n,p.e):{...p,radius:1});
    drag={id:ev.pointerId,i:i<0?spec[tool].length-1:i,kind:tool};selection=tool==='points'?drag.i:-1;
    rev++;plan=null;flight.paint();draw();
  };
  cv.onpointermove=ev=>{
    const here=map.location(ev);
    if(spec.anchor){const g=globalPoint(spec.anchor,{...here,up:0});$('pointer').textContent=g.lat.toFixed(7)+' / '+g.lon.toFixed(7);}
    else $('pointer').textContent='北 '+here.n+'　东 '+here.e+' m';
    if(drag?.id!==ev.pointerId||flight.active())return;
    if(drag.kind==='pan'){
      map.n=Math.max(-50,Math.min(50,drag.n+(ev.clientY-drag.y)/map.scale));
      map.e=Math.max(-50,Math.min(50,drag.e-(ev.clientX-drag.x)/map.scale));draw();return;
    }
    if(drag.kind==='draw'){
      const last=map.sketch.at(-1);
      if(map.sketch.length<4096&&Math.hypot(here.n-last.n,here.e-last.e)>=.1){map.sketch.push(here);draw();}return;
    }
    Object.assign(spec[drag.kind][drag.i],map.location(ev));draw();
  };
  cv.onpointerup=cv.onpointercancel=cv.onlostpointercapture=ev=>{
    if(drag?.id!==ev.pointerId)return;
    const kind=drag.kind;drag=null;
    if(kind==='pan')return;
    if(kind==='draw'){
      const raw=map.sketch;map.sketch=null;
      if(ev.type!=='pointerup'||flight.active()){draw();return;}
      const route=simplify(raw,.25);
      if(route.length+spec.points.length>128){toast('绘制后超过 128 点，请分段或撤销重画');draw();return;}
      edit(()=>spec.points.push(...route.map(p=>point(p.n,p.e))));return;
    }
    rebuild();void replan();
  };
  $('load').onclick=()=>$('file').click();
  $('file').onchange=async()=>{
    const file=$('file').files[0];$('file').value='';if(!file)return;
    try{
      if(file.size>32768)throw new Error('文件超过 32 KiB');
      const next=readFile(await file.text());await check(next);if(!closed)edit(()=>{spec=next;},true);
    }catch(e){toast(e.message,'bad');}
  };
  $('save').onclick=()=>{if(plan)download('LinkHub-route.json',serialized(),'application/json');else toast('请先通过规划检查');};
  function csv(){
    const rows=['t_ms,phase,reason,index,n_m,e_m,up_m,target_n_m,target_e_m,target_up_m,truth_n_m,truth_e_m,truth_up_m,rtl,rtl_step,rtl_count,home_status,home_n_m,home_e_m,home_up_m,home_distance_m,launch_alt_m,truth_launch_n_m,truth_launch_e_m,truth_launch_up_m,heading_deg'];
    // 毫秒时钟回绕时保持 CSV 单调，方便记录库按时间定位。
    let wrap=0,last=0;
    for(const s of track){
      if(s.stamp<last)wrap+=4294967296;
      rows.push([wrap+s.stamp,s.phase,s.reason,s.index,...s.position,...s.target,...(s.truth||[null,null,null]),
        s.rtl,s.rtl_step,s.rtl_count,s.home_status,...(s.home||[null,null,null]),s.home_distance,s.launch_alt,
        ...(s.truth_launch||[null,null,null]),s.heading_deg].join(','));
      last=s.stamp;
    }
    return rows.join('\n');
  }
  const trackName=()=>('LinkHub-'+(track[0]?.truth?'SIL':'FC')+'-track-'+Date.now()+'.csv');
  $('log').onclick=()=>download(trackName(),csv(),'text/csv');
  $('store').onclick=async()=>{
    if(!track.length||flight.active())return;
    $('store').disabled=true;
    const data=new FormData();
    data.append('file',new Blob([csv()],{type:'text/csv'}),trackName());
    try{
      const r=await fetch('/api/record/upload',{method:'POST',headers:authHeaders(),body:data});
      const result=await r.json();
      if(!r.ok||!result.ok)throw new Error(result.error||'轨迹保存失败');
      toast('已存入记录与回放 · '+result.name);
    }catch(e){toast(e.message,'bad');}
    finally{$('store').disabled=flight.active()||!track.length;}
  };
  const refresh=()=>{draw();paintProfile();};
  const resized=new ResizeObserver(refresh);resized.observe(cv);resized.observe($('profile'));
  window.addEventListener('theme',refresh);
  choose('points');rebuild();$('store').disabled=$('log').disabled=true;map.fit(spec);void replan(true);
  return ()=>{closed=true;closeMap();flight.dispose();resized.disconnect();window.removeEventListener('theme',refresh);};
}
