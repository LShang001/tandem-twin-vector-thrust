/** @file mission.js
 * @module LinkHub/任务飞行
 * @brief 航点、禁入区、参考剖面与手动、自动飞行控制。文件只含规划输入，不保存授权和飞控连接。
 * @frame NED 垂向取反，北、东、上相对 CH10 授权点
 * @units m、s、m/s
 * @ref PROTOCOL-001
 */
import {api,toast,esc,askConfirm,authHeaders,hasModule} from '../core.js';
import {RouteMap,profile,preview} from '../mission-map.js';
import {anchorOf,basemap,setupGeo,simplify,globalPoint} from '../mission-geo.js';
import {SpaceView,ramp} from '../mission-space.js';
import {pattern,modify,nearest,csvPoints,shorterOrder} from '../mission-design.js';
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
  const {format,points,zones,detour,anchor,return_home=false,continuous=false,guided=false}=JSON.parse(text);
  if(typeof guided!=='boolean'||typeof continuous!=='boolean')throw Error('航线模式无效');
  if(typeof return_home!=='boolean')throw new Error('结束返航选项必须为布尔值');
  if(format!==((continuous||guided)?'unignc.local.v2':'unignc.local.v1')||!Array.isArray(points)||!Array.isArray(zones)||typeof detour!=='boolean'||
      points.length>128||zones.length>4)throw new Error('请选择有效的 LinkHub v1 / v2 航线文件');
  function fields(list,keys){return list.map(p=>Object.fromEntries(keys.map(k=>{
    if(!Number.isFinite(p?.[k])||Math.abs(p[k])>1000)throw new Error('航线参数有误');return [k,p[k]];
  })));}
  return {...(anchor===undefined?{}:{anchor:anchorOf(anchor)}),points:fields(points,['n','e','up','speed','hold']),zones:fields(zones,['n','e','radius']),detour,return_home,continuous,guided};
}
export function render(container){
  const root=document.createElement('div');root.className='mission';container.append(root);
  root.innerHTML=`<header class="ms-heading"><div><h2>航线规划与执行</h2><span>北 / 东 / 上 · 米　相对 CH10 授权时的悬停点</span></div>
    <div class="ms-actions">${action('library','航线库')}${action('demo','示例航线')}${action('load','导入')}${action('save','JSON')}${action('csvPoints','航点 CSV')}<input data-m="file" type="file" accept=".json,.csv" hidden></div></header>
    <div class="ms-library" data-m="shelf" hidden><input data-m="title" maxlength="32" placeholder="航线名称" aria-label="航线名称">${action('stash','保存为副本','primary')}<select data-m="list" aria-label="已保存的航线"></select>${action('restore','打开')}${action('forget','删除副本')}<small>保存在此浏览器，只存航线与参考点。</small></div>
    <div class="ms-overview" data-m="overview"></div>
    <nav class="ms-jump" aria-label="任务区域">${[['chart','地图'],['editor','航点'],['profile','预演'],['control','飞行']].map(([page,title])=>`<button data-go="${page}">${title}</button>`).join('')}</nav>
    <div class="ms-grid"><div class="ms-main">
      <section class="ms-chart"><div class="ms-bar"><b>任务地图</b>${action('spaceToggle','3D 轨迹')}<span class="ms-live-label" data-m="source"></span><div class="ms-actions">${action('points','＋ 航点')}${action('select','选择')}${action('draw','画轨迹')}${action('zones','＋ 禁入区')}${action('pan','平移')}${action('plus','＋')}${action('minus','−')}${action('fit','适配')}${action('undo','撤销')}${action('redo','重做')}${action('clear','清空')}</div></div>
        <div class="ms-geo-bar"><select data-m="layer" aria-label="任务地图底图"><option value="">离线网格</option><option value="osm">街道地图</option><option value="esri">卫星影像</option></select><span data-m="origin"></span><span data-m="pointer"></span></div>
        <details class="ms-geo"><summary>WGS84 地图与飞控航点库</summary><div class="ms-geo-inputs">
         <label>参考纬度 °<input type="number" step="any" data-m="lat" placeholder="纬度"></label><label>参考经度 °<input type="number" step="any" data-m="lon" placeholder="经度"></label><label>悬停高度 m<input type="number" step="0.1" data-m="alt" value="10"></label></div>
         <div class="ms-actions">${action('bind','绑定原点')}${action('fix','实时定位')}${action('unbind','解除绑定')}${action('archiveRead','读航点')}${action('archiveWrite','写航点并校验')}</div>
         <small data-m="archiveStatus">先绑定原点再选择在线底图。地理库仅地面上锁交换，写入不会启动飞行。绘制的轨迹会简化为停留航点，执行按相对位移。</small></details>
        <div class="ms-surface"><canvas data-m="map" aria-label="北向上、东向右的航点与禁入区平面图"></canvas><canvas hidden data-m="space" aria-label="三维航线，拖动航点调高度，拖动空白转动视角"></canvas><div data-m="mapInfo" class="ms-map-info" hidden></div></div>
        <div data-m="credit"></div><div class="ms-legend"><span class="ms-cyan">规划</span><span class="ms-blue">导航估计</span><span class="ms-amber">仿真真值</span><span class="ms-note" data-m="hint"></span></div>
      </section>
      <section class="ms-profile"><div class="ms-bar"><b>轨迹预演</b><div class="ms-actions">${action('play','▶ 播放')}<select data-m="rate" aria-label="预演倍速"><option>1×</option><option selected>2×</option><option>5×</option><option>10×</option></select>${action('rewind','回起点')}</div><div class="ms-legend"><span class="ms-cyan">高度差 m</span><span class="ms-amber">速度 m/s</span></div></div>
        <canvas data-m="profile" aria-label="名义高度差和速度随时间变化"></canvas>
        <div class="ms-height-tip">拖动青色节点调高度 · 单击空白定位时间</div><div class="ms-scrub"><input type="range" data-m="seek" min="0" value="0" step="0.01" aria-label="预览航线时间"><output data-m="cursor"></output></div>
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
      <section class="ms-editor">
      <div class="ms-tabs"><button data-m="routeTab" aria-pressed="true">航点编辑</button><button data-m="templateTab">生成航线</button><button data-m="legsTab">航段检查</button></div>
      <div class="ms-path-mode"><label><input data-m="continuous" type="checkbox">连续飞越</label>${action('noHold','中间点不停留')}<small data-m="smoothNote"></small><label><input data-m="guided" type="checkbox">机载反馈制导</label><small data-m="guideNote" hidden>机载 UART8 或仿真 · 按位置误差调节进度，需保持前台在线。</small></div>
      <div class="ms-metrics" data-m="metrics" role="status"></div>
      <div data-m="templatePane" hidden>
        <div class="ms-patterns">${[['grid','往复扫线','M4 24V5H12V24H20V5H28V24'],['rectangle','矩形巡检','M5 24V5H27V24Z'],['circle','环绕','M16 26A11 11 0 1 1 16.01 26'],['eight','八字','M16 15C-2 -12 -2 42 16 15S34 42 16 15']].map(([id,name,d])=>`<button data-pattern="${id}" aria-pressed="${id==='grid'}"><svg viewBox="0 0 32 30" aria-hidden="true"><path d="${d}"/></svg>${name}</button>`).join('')}</div>
        <div class="ms-form">${[['width','宽度 m',6,1,40,.1],['depth','纵深 m',8,1,40,.1],['bearing','航向 °',0,-360,360,1],['lanes','扫线条数',4,2,24,1],['up','相对高度 m',0,-5,5,.01],['speed','速度上限 m/s',.75,.2,1,.01],['hold','驻留 s',0,0,20,.1]].map(([id,label,value,min,max,step])=>`<label><span>${label}</span><input data-m="tpl-${id}" type="number" step="${step}" min="${min}" max="${max}" value="${value}"></label>`).join('')}</div>
        <div class="ms-mini"><svg viewBox="0 0 300 120" data-m="mini" aria-label="模板参考路径"></svg><small>模板预览 · 仅替换方案</small></div>
        <p data-m="templateHint"></p><div class="ms-actions">${action('generate','替换航点','primary')}${action('append','追加到末尾')}</div>
        <small>北向为 0°，顺时针为正。保留原点、禁入区和返航设置。使用当前过点模式，驻留时间大于零时停稳。</small>
      </div>
      <div data-m="legsPane" hidden><div data-m="legs"></div><small>时间包括驻留和每段 0.5 秒缓冲。净距为规划线至禁入圆边界的距离，未计实飞偏差。</small></div>
      <div data-m="routePane"><div class="ms-bar"><b>航点编排</b><label><input type="checkbox" data-m="detour"> 自动绕行</label></div>
       <div class="ms-edit-tools"><select data-m="selected" aria-label="当前航点"></select>${action('earlier','上移')}${action('later','下移')}${action('insert','前插')}${action('copy','复制')}</div>
       <div class="ms-elevation"><span data-m="zName">高差</span>${action('lower','−')}<input data-m="height" aria-label="所选航点高度差" type="range" min="-5" max="5" step="0.05">${action('higher','＋')}<output data-m="zRead"></output></div>
       <details class="ms-gradient"><summary>分段爬升与批量高度</summary><div class="ms-form">
       <label>从航点<input data-m="zFrom" type="number" min="1" value="1"></label><label>至航点<input data-m="zTo" type="number" min="1"></label>
       <label>起始高差 m<input data-m="z0" type="number" min="-5" max="5" step=".01" value="0"></label><label>结束高差 m<input data-m="z1" type="number" min="-5" max="5" step=".01" value="1"></label></div>
       <div class="ms-actions">${action('ramp','按里程渐变','primary')}${action('flat','区间等高')}${action('levelZero','区间归零')}</div><small>等高使用起始高差。正值高于授权点，负值低于授权点。</small></details>
       <div data-m="table"></div><div class="ms-actions">${action('add','＋ 增加一行')}${action('home','追加原点')}${action('reverse','反向排列')}</div>
       <div class="ms-actions">${action('optimize','优化访问顺序')}${action('closeLoop','闭合至首点')}</div>
       <details class="ms-batch"><summary>批量设置与绘制偏好</summary><div class="ms-form">
        <label>速度 m/s<input data-m="batchSpeed" type="number" min=".2" max="1" step=".01" value=".75"></label>
        <label>驻留 s<input data-m="batchHold" type="number" min="0" max="20" step=".1" value=".5"></label>
        <label>高度差 m<input data-m="batchUp" type="number" min="-5" max="5" step=".01" value="0"></label>
        <label>画线容差 m<input data-m="tolerance" type="number" min=".05" max="2" step=".05" value=".25"></label></div>
        <div class="ms-actions">${action('batch','统一速度与驻留')}${action('level','统一高度')}</div><small>新增点使用这些数值。容差越大，画线保留的点越少。</small></details>
       <div data-m="zonesTable"></div></div><small>最多 128 个执行点，4 个禁入圆。规划留 2 m 余量。参考时长含驻留，飞控落后时会自动放慢。静态绕行不能保证实际净距。</small>
      </section>
      <section class="ms-log"><div class="ms-bar"><b>执行记录</b><div class="ms-actions">${action('store','存入记录库')}${action('log','导出轨迹 CSV')}</div></div><ol data-m="events"></ol></section>
    </div></div>`;
  const $=k=>root.querySelector('[data-m="'+k+'"]');
  root.querySelector('.ms-rail').prepend(root.querySelector('.ms-editor'));
  const map=new RouteMap($('map')),space=new SpaceView($('space'));
  let is3d=false, lift=null, zDraft=null;
  let spec=demo(),plan=null,rev=0,selection=-1,tool='points',cursor=0,drag=null,live=null,track=[],before=[],closed=false;
  let future=[], playing=0, lastTime=0, template='grid',fault=-1, pendingTimer=0, invalidField=null;
  try{const file=localStorage.getItem(key);if(file)spec=readFile(file);}catch{}
  const serialized=()=>JSON.stringify({format:(spec.continuous||spec.guided)?'unignc.local.v2':'unignc.local.v1',...spec},null,2);
  const closeMap=basemap(map,draw),syncGeo=setupGeo(root,map,()=>({spec,plan}),edit,draw);
  const flight=session(root,()=>({valid:!!plan&&!lift&&!drag,spec,plan}),receive,(approved,result)=>{
    clearTimeout(pendingTimer);rev++;map.layer='';spec=approved;plan=result;cursor=0;before=[];future=[];selection=-1;stopPreview();rebuild();summary();map.fit(spec,plan);
    $('metrics').textContent='天枢 · 已授权 '+result.route.length+' 点 · '+result.length+' m';
    $('seek').max=result.seconds;paintProfile();
  });
  for(const b of root.querySelectorAll('[data-go]'))b.onclick=()=>{
    root.querySelector('.ms-'+b.dataset.go).scrollIntoView({block:'start'});
  };
  function tab(name){
    if(name==='template')void templateInfo();
    for(const k of ['route','template','legs']){
      $(k+'Pane').hidden=k!==name;$(k+'Tab').setAttribute('aria-pressed',String(k===name));
    }
  }
  function selectPoint(i,scroll=false){
    selection=i;const p=spec.points[i];
    $('selected').value=String(i);
    const selected=$('table').querySelector('.chosen');selected?.classList.remove('chosen');
    const row=$('table').querySelector(`[data-i="${i}"]`);row?.classList.add('chosen');
    if(scroll&&row){
      const box=$('table'),r=row.getBoundingClientRect(),b=box.getBoundingClientRect();
      if(r.bottom>b.bottom||r.top<b.top+32)box.scrollTop+=r.top-b.top-b.height/2;
    }
    $('mapInfo').hidden=!p||flight.active();
    if(p)$('mapInfo').textContent=`航点 ${i+1}　北 ${p.n??'—'}　东 ${p.e??'—'}　高差 ${p.up??'—'} m`;
    zRead();limits();draw();
  }
  function limits(){
    const locked=flight.active(), n=spec.points.length, ok=selection>=0&&selection<n;
    $('undo').disabled=locked||!before.length;$('redo').disabled=locked||!future.length;
    $('earlier').disabled=locked||!ok||selection===0;$('later').disabled=locked||!ok||selection===n-1;
    $('insert').disabled=$('copy').disabled=locked||!ok||n>=128;
    $('optimize').disabled=locked||!plan||n<3;$('closeLoop').disabled=locked||!plan||n<2||n>=128;
    $('reverse').disabled=locked||n<2;$('batch').disabled=$('level').disabled=locked||!n;
    $('add').disabled=$('home').disabled=locked||n>=128;
    $('play').disabled=$('seek').disabled=$('rewind').disabled=locked||!plan;
    $('archiveWrite').disabled=locked||!plan||!spec.anchor;
    $('archiveRead').disabled=locked||!spec.anchor;
    $('stash').disabled=$('csvPoints').disabled=$('save').disabled=locked||!plan;
    $('restore').disabled=$('forget').disabled=locked||!$('list').options.length;
    $('mapInfo').hidden=locked||!ok;
    $('library').disabled=locked;
    for(const k of ['height','lower','higher'])$(k).disabled=locked||!ok;
    $('noHold').disabled=locked||n<2;
    $('spaceToggle').disabled=locked;
    $('start').disabled ||= !!lift||!!drag;
    $('smoothNote').textContent=spec.continuous?'零驻留的中间点带速通过。末点、驻留点和绕行插点停稳。需新版统一固件。':'逐点停稳，每个点至少稳定 0.5 秒。';
  }
  function summary(){
    const items=plan?.legs||[],gaps=items.map(p=>p.clearance).filter(Number.isFinite);
    const values=[['航点',spec.points.length,' / 128'],['规划里程',plan?.length??'—','m'],['名义用时',plan?plan.seconds.toFixed(1):'—','s'],
      ['最大高差',plan?Math.max(...plan.route.map(p=>Math.abs(p.up))).toFixed(2):'—','m'],
      ['绕行插点',plan?plan.route.length-spec.points.length:'—','点'],['最小净距',gaps.length?Math.min(...gaps).toFixed(2):'—',gaps.length?'m':'']];
    $('overview').innerHTML=values.map(([name,v,u])=>`<div><small>${name}</small><strong>${v}</strong> <span>${u}</span></div>`).join('');
    $('legs').innerHTML=items.length?items.map(leg=>`<button data-leg="${leg.waypoint-1}"><b>${String(leg.waypoint).padStart(2,'0')}</b><span>${leg.length} m · ${(leg.end-leg.start).toFixed(1)} s<small>${(leg.count>1?'绕行 '+(leg.count-1)+' 点':'直达')+(leg.fly?' · 飞越':' · 停稳')} · ${leg.clearance==null?'未设禁区':'净距 '+leg.clearance+' m'}</small></span><span>${leg.arrival.toFixed(1)} s<small>预计抵达</small></span></button>`).join(''):'<p>航线校验通过后可点击航段定位。</p>';
    $('table').querySelectorAll('[data-i]').forEach(el=>el.classList.toggle('fault',+el.dataset.i===fault));
    limits();
  }
  function stopPreview(){cancelAnimationFrame(playing);playing=0;$('play').textContent='▶ 播放';}
  function seek(t){if(!plan||flight.active())return;cursor=Math.max(0,Math.min(plan.seconds,t));$('seek').value=cursor;paintProfile();draw();}
  function tick(t){
    if(!plan||closed||flight.active()||document.hidden){stopPreview();return;}
    const delta=Math.max(0,Math.min(.12,(t-lastTime)/1000));lastTime=t;
    seek(cursor+delta*parseFloat($('rate').value));
    if(cursor>=plan.seconds)stopPreview();else playing=requestAnimationFrame(tick);
  }
  $('play').onclick=()=>{
    if(playing){stopPreview();return;}
    if(!plan||flight.active())return;
    if(cursor>=plan.seconds)seek(0);
    lastTime=performance.now();$('play').textContent='Ⅱ 暂停';playing=requestAnimationFrame(tick);
  };
  $('rewind').onclick=()=>{stopPreview();seek(0);};
  function zRead(){
    const p=spec.points[selection],up=p?.up;
    $('height').value=up??0;$('zName').textContent=p?'点 '+(selection+1)+' 高差':'高差';
    $('zRead').textContent=Number.isFinite(up)?up.toFixed(2)+' m':'—';
  }
  function setHeight(z){
    const p=spec.points[selection];if(!p||flight.active()||!Number.isFinite(z))return;
    const up=Math.round(Math.max(-5,Math.min(5,z))*100)/100;
    if(p.up===up)return;
    edit(()=>{p.up=up;});selectPoint(selection,true);
  }
  $('lower').onclick=()=>setHeight(Number($('height').value)-.1);
  $('higher').onclick=()=>setHeight(Number($('height').value)+.1);
  $('height').oninput=()=>{
    if(flight.active()||selection<0)return;
    if(invalidField!==$('height'))backup();invalidField=$('height');
    spec.points[selection].up=$('height').valueAsNumber;
    $('table').querySelector(`[data-i="${selection}"] [data-field=up]`).value=$('height').value;
    rev++;plan=null;stopPreview();flight.paint();summary();selectPoint(selection);paintProfile();
    clearTimeout(pendingTimer);pendingTimer=setTimeout(()=>replan(),130);
  };
  $('height').onchange=()=>{invalidField=null;};
  $('guided').onchange=()=>edit(()=>{spec.guided=$('guided').checked;});
  $('continuous').onchange=()=>edit(()=>{spec.continuous=$('continuous').checked;});
  $('noHold').onclick=()=>edit(()=>{spec.continuous=true;spec.points.slice(0,-1).forEach(p=>p.hold=0);$('batchHold').value=0;});
  for(const key of ['ramp','flat','levelZero'])$(key).onclick=()=>{
    try{
      const a=input('zFrom')-1,b=input('zTo')-1,z=key==='levelZero'?0:input('z0');
      const points=ramp(spec.points,a,b,z,key==='ramp'?input('z1'):z);
      edit(()=>{spec.points=points;selection=b;});selectPoint(b,true);
    }catch(e){toast(e.message,'bad');}
  };
  function view3d(enable){
    is3d=enable;$('map').hidden=enable;$('space').hidden=!enable;
    $('spaceToggle').textContent=enable?'2D 地图':'3D 轨迹';$('spaceToggle').setAttribute('aria-pressed',String(enable));
    root.classList.toggle('ms-3d',enable);choose(tool);draw();
  }
  $('spaceToggle').onclick=()=>view3d(!is3d);
  function beginLift(e,index,scale){
    if(!spec.points[index]||flight.active()||drag||lift)return;
    stopPreview();selectPoint(index,true);e.currentTarget.setPointerCapture(e.pointerId);
    $('start').disabled=true;lift={id:e.pointerId,index,y:e.clientY,up:spec.points[index].up,scale,version:rev};
  }
  function moveLift(e){
    if(!lift||lift.id!==e.pointerId||lift.version!==rev||flight.active())return;
    if(lift.turn){space.az=lift.az+(e.clientX-lift.x)*.009;space.tilt=Math.max(.15,Math.min(1.3,lift.tilt+(e.clientY-lift.y)*.006));draw();return;}
    zDraft=Math.max(-5,Math.min(5,Math.round((lift.up+(lift.y-e.clientY)/lift.scale)*20)/20));
    $('zRead').textContent=zDraft.toFixed(2)+' m';$('height').value=zDraft;
    $('mapInfo').textContent='航点 '+(lift.index+1)+'　预设高差 '+zDraft.toFixed(2)+' m';
    paintProfile();draw();
  }
  function endLift(e){
    if(!lift||lift.id!==e.pointerId)return;
    const a=lift,z=zDraft;lift=zDraft=null;
    if(a.turn){flight.paint();return;}
    if(e.type==='pointerup'&&rev===a.version&&selection===a.index&&!flight.active()&&z!==null)setHeight(z);
    selectPoint(selection);paintProfile();flight.paint();
  }
  for(const cv of [$('space'),$('profile')]){
    cv.onpointermove=moveLift;cv.onpointerup=cv.onlostpointercapture=cv.onpointercancel=endLift;
  }
  $('space').onpointerdown=e=>{
    if(flight.active()||lift||!e.isPrimary||e.button!==0)return;
    const index=space.point(e);
    if(index>=0){tab('route');beginLift(e,index,space.px);return;}
    lift={turn:true,id:e.pointerId,version:rev,az:space.az,tilt:space.tilt,x:e.clientX,y:e.clientY};
    e.currentTarget.setPointerCapture(e.pointerId);
  };
  $('space').onwheel=e=>{e.preventDefault();space.zoom=Math.max(.4,Math.min(6,space.zoom*Math.exp(-Math.sign(e.deltaY)*.14)));draw();};
  $('profile').onpointerdown=e=>{
    if(!plan||flight.active()||!e.isPrimary||e.button!==0)return;
    const cv=e.currentTarget,r=cv.getBoundingClientRect();stopPreview();
    const hit=cv.handles?.find(p=>Math.hypot(p.x+r.left-e.clientX,p.y+r.top-e.clientY)<13);
    if(hit){beginLift(e,hit.index,hit.scale);return;}
    seek(plan.seconds*(e.clientX-r.left-34)/Math.max(1,r.width-75));
  };
  $('legs').onclick=e=>{
    const b=e.target.closest('[data-leg]');if(!b||!plan||flight.active())return;
    const index=+b.dataset.leg;stopPreview();selectPoint(index);seek(plan.legs[index].arrival);
  };
  $('selected').onchange=()=>selectPoint(+$('selected').value,true);
  for(const name of ['route','template','legs'])$(name+'Tab').onclick=()=>tab(name);
  function preset(){
    const options={};
    for(const k of ['width','depth','bearing','lanes','speed','hold','up']){
      const field=$('tpl-'+k);if(field.parentElement.hidden){options[k]=k==='lanes'?4:8;continue;}
      if(!field.checkValidity())throw Error('请检查 '+field.previousElementSibling.textContent+' 的范围与精度');
      options[k]=field.valueAsNumber;
    }
    return pattern(template,options);
  }
  let templateRev=0;
  async function templateInfo(){
    const version=++templateRev;
    const circle=template==='circle', rectangle=template==='rectangle';
    $('tpl-width').previousElementSibling.textContent=circle?'直径 m':'宽度 m';
    $('tpl-lanes').previousElementSibling.textContent=template==='grid'?'扫线条数':'半圈分段';
    $('tpl-depth').parentElement.hidden=circle;$('tpl-lanes').parentElement.hidden=rectangle;
    for(const b of root.querySelectorAll('[data-pattern]'))b.setAttribute('aria-pressed',String(template===b.dataset.pattern));
    $('mini').replaceChildren();
    try{
      const points=preset();
      $('templateHint').textContent='核算参考轨迹…';
      const trial=await check({...spec,points});
      if(version!==templateRev||closed)return;
      const model=[{n:0,e:0},...trial.route];
      const ns=model.map(p=>p.n),es=model.map(p=>p.e);
      const w=Math.max(...es)-Math.min(...es),h=Math.max(...ns)-Math.min(...ns);
      const scale=Math.min(260/Math.max(.1,w),94/Math.max(.1,h));
      const x=p=>150+(p.e-Math.min(...es)-w/2)*scale,y=p=>60-(p.n-Math.min(...ns)-h/2)*scale;
      $('mini').innerHTML=`<polyline points="${model.map(p=>x(p)+','+y(p)).join(' ')}"/>${model.map((p,i)=>`<circle cx="${x(p)}" cy="${y(p)}" r="${i?2.7:5}"/>`).join('')}`;
      $('templateHint').textContent=`${points.length} 个航点 · ${trial.length} m · ${trial.seconds.toFixed(1)} s · 绕行 ${trial.route.length-points.length} 点`;
    }catch(e){if(version===templateRev)$('templateHint').textContent=e.message;}
  }
  for(const b of root.querySelectorAll('[data-pattern]'))b.onclick=()=>{template=b.dataset.pattern;templateInfo();};
  let templateTimer;
  $('templatePane').oninput=()=>{templateRev++;clearTimeout(templateTimer);templateTimer=setTimeout(templateInfo,160);};
  for(const key of ['generate','append'])$(key).onclick=async()=>{
    if(flight.active())return;
    try{
      const version=rev, request=templateRev, points=preset(),next={...spec,points:key==='append'?[...spec.points,...points]:points};
      await check(next);
      if(closed||flight.active()||version!==rev||request!==templateRev)return;
      edit(()=>{spec=next;selection=next.points.length-points.length;},true);tab('route');choose('select');
    }catch(e){$('templateHint').textContent=e.message;}
  };
  function input(k){const el=$(k);if(el.value===''||!el.checkValidity())throw Error('请检查批量参数范围');return el.valueAsNumber;}
  const fresh=p=>({...p,speed:input('batchSpeed'),hold:input('batchHold'),up:input('batchUp')});
  for(const op of ['batch','level'])$(op).onclick=()=>{
    try{const patch=op==='batch'?{speed:input('batchSpeed'),hold:input('batchHold')}:{up:input('batchUp')};edit(()=>spec.points.forEach(p=>Object.assign(p,patch)));}
    catch(e){toast(e.message,'bad');}
  };
  for(const op of ['earlier','later','insert','copy'])$(op).onclick=()=>{
    try{const next=modify(spec.points,selection,op);edit(()=>{spec.points=next.points;selection=next.index;});selectPoint(selection,true);}
    catch(e){toast(e.message,'bad');}
  };
  $('reverse').onclick=()=>edit(()=>{spec.points.reverse();selection=selection<0?0:spec.points.length-1-selection;});
  $('closeLoop').onclick=()=>{
    if(!plan||flight.active())return;
    const a=spec.points[0],b=spec.points.at(-1);
    if(['n','e','up'].every(k=>a[k]===b[k])){toast('已闭合至首点');return;}
    edit(()=>{selection=spec.points.push({...a,hold:0})-1;},true);
  };
  $('optimize').onclick=async()=>{
    if(!plan||flight.active())return;
    const version=rev, old=plan, points=shorterOrder(spec.points),same=()=>!closed&&rev===version&&plan===old&&!flight.active();
    try{
      const next=await check({...spec,points});if(!same())return;
      if(next.length>=old.length||next.seconds>old.seconds){toast('考虑禁入区与停稳时间后没有更优顺序，已保留原航线');return;}
      const order=points.map(p=>spec.points.indexOf(p)+1);
      const detail=`里程 ${old.length} → ${next.length} m，名义用时 ${old.seconds.toFixed(1)} → ${next.seconds.toFixed(1)} s。新的顺序按原编号为 ${order.join(' → ')}。固定末点，保留各点高度、速度和驻留。扫线、巡检等有顺序要求的任务请勿重排。`;
      if(await askConfirm(detail,{title:'采用更短的访问顺序？',okText:'替换顺序'})&&same()){
        edit(()=>{spec.points=points;selection=0;},true);
      }
    }catch(e){toast('候选航线不可用，保留原顺序。'+e.message,'bad');}
  };
  const shelfKey='linkhub.mission.shelf.v1';
  function saved(){
    const values=JSON.parse(localStorage.getItem(shelfKey)||'[]');
    if(!Array.isArray(values))throw Error('本地航线库格式无效');return values;
  }
  function refreshLibrary(){
    $('list').replaceChildren(...saved().map(({name},i)=>new Option(name,String(i))));limits();
  }
  $('library').onclick=()=>{try{$('shelf').hidden=!$('shelf').hidden;refreshLibrary();}catch(e){toast(e.message,'bad');}};
  $('stash').onclick=()=>{
    if(!plan||flight.active())return;
    try{const rows=saved();if(rows.length>=40)throw Error('本地最多存 40 条航线，请先导出或移除旧副本');
      const name=$('title').value.trim()||'航线 '+new Date().toLocaleString();
      rows.unshift({name,file:serialized()});localStorage.setItem(shelfKey,JSON.stringify(rows));refreshLibrary();$('title').value='';toast('已保存 '+name);
    }catch(e){toast(e.message,'bad');}
  };
  $('restore').onclick=()=>{try{const next=readFile(saved()[+$('list').value].file);edit(()=>{spec=next;selection=-1;},true);}catch(e){toast(e.message,'bad');}};
  $('forget').onclick=async()=>{
    const rows=saved(),id=+$('list').value;
    if(!rows[id]||!await askConfirm('只删除所选本地副本，当前编辑中的航线不变。',{title:'删除航线副本',danger:true,okText:'删除'}))return;
    if(closed||flight.active()||JSON.stringify(rows)!==JSON.stringify(saved()))return;
    rows.splice(id,1);localStorage.setItem(shelfKey,JSON.stringify(rows));refreshLibrary();
  };
  $('csvPoints').onclick=()=>{if(plan)download('LinkHub-waypoints.csv','n,e,up,speed,hold\n'+spec.points.map(p=>[p.n,p.e,p.up,p.speed,p.hold].join(',')).join('\n'),'text/csv');};
  // 界面也会用上一条回执锁住编辑区。只把新回执记成轨迹样本。
  function receive(s,running){
    if(running&&is3d)view3d(false);
    root.classList.toggle('ms-connected',!$('disconnect').disabled);
    if(running){lift=null;zDraft=null;}
    if(running&&drag){if(drag.original)spec=drag.original;drag=null;map.sketch=null;touch.clear();pinch=null;}
    if(running||s!==live&&s?.phase===1&&live?.phase!==1)stopPreview();
    if(s && s!==live){
      if(!live || (s.phase===1&&live.phase!==1 &&live.phase!==0)){
        map.fit(spec,plan);
        track=[];$('events').replaceChildren();cursor=0;$('seek').value=0;paintProfile();
      }
      if(s.guidance_pct)$('progress').textContent+=' · 机载制导 '+s.guidance_pct+'%';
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
    for(const b of root.querySelectorAll('.ms-geo input,.ms-geo button,[data-m=draw],[data-m=select],[data-m=pan],.ms-editor select,.ms-library button,.ms-editor input,.ms-editor button,[data-m=demo],[data-m=load],[data-m=clear],[data-m=points],[data-m=zones]'))b.disabled=running;
    limits();
    draw();
  }
  function draw(){
    if(is3d){
      const sketch=zDraft==null?spec:{...spec,points:spec.points.map((p,i)=>i===selection?{...p,up:zDraft}:p)};
      space.paint(sketch,plan,selection,cursor,zDraft!=null);return;
    }
    const visible=track.length>1500?track.filter((_,i)=>i%Math.ceil(track.length/1500)===0||i===track.length-1):track;
    if(live?.phase===5)map.paint(empty(),null,visible,live,0,-1);
    else if([2,3,4].includes(live?.rtl))map.paint({...spec,points:[]},null,visible,live,0,-1);
    else map.paint(spec,plan,visible,live,cursor,selection);}
  function paintProfile(){
    profile($('profile'),plan,cursor,selection,zDraft);$('seek').disabled=!plan||flight.active();
    if(!plan){$('cursor').textContent='等待规划';return;}
    const p=preview(plan,cursor);
    $('cursor').textContent=`${p.waypoint?'航点 '+p.waypoint:'绕行'} · ${cursor.toFixed(1)} s · ${p.up.toFixed(2)} m · ${p.v.toFixed(2)} m/s`;
  }
  function rebuild(){
    invalidField=null;syncGeo();
    $('guided').checked=!!spec.guided;$('guideNote').hidden=!spec.guided;
    $('continuous').checked=!!spec.continuous;
    const n=spec.points.length;
    if(Number($('zTo').max)!==n){$('zFrom').max=$('zTo').max=n;$('zFrom').value=1;$('zTo').value=n;}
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
    $('selected').replaceChildren(...spec.points.map((_,i)=>new Option('航点 '+(i+1),String(i))));
    selection=Math.min(selection,spec.points.length-1);
    if(selection<0&&spec.points.length)selection=0;
    selectPoint(selection);
  }
  function backup(){future=[];before.push(structuredClone(spec));if(before.length>40)before.shift();}
  async function replan(fit=false){
    if(!$('templatePane').hidden)void templateInfo();
    clearTimeout(pendingTimer);stopPreview();fault=-1;const version=++rev;plan=null;cursor=0;$('seek').value=0;
    if(!flight.active()&&live?.phase!==1)live=null;
    flight.paint();summary();$('metrics').textContent='规划中…';draw();paintProfile();
    const warn=text=>{$('metrics').classList.add('invalid');$('metrics').textContent=text;};
    if(!spec.points.length){
      try{localStorage.setItem(key,serialized());}catch{}
      warn('选择「＋ 航点」在地图上添加，或使用生成航线');return;
    }
    try{
      const result=await check(spec);if(closed||rev!==version)return;
      plan=result;$('metrics').classList.remove('invalid');
      $('metrics').textContent=`${result.route.length} 个执行点 · 绕行 ${result.route.length-spec.points.length} 点 · ${result.length} m · 名义 ${result.seconds.toFixed(1)} s`;
      if(spec.return_home)$('metrics').textContent+=' · 另含返航，里程与时间仅计去程';
      if(fit)map.fit(spec,plan,live?.home);
      $('seek').max=plan.seconds;try{localStorage.setItem(key,serialized());}catch{}
    }catch(e){if(rev===version){warn(e.message);fault=Number(/^航点 (\d+)/.exec(e.message)?.[1]||0)-1;}}
    if(rev===version){syncGeo();summary();draw();paintProfile();flight.paint();}
  }
  function edit(change,fit=false){if(flight.active()||drag||lift)return;backup();change();rebuild();void replan(fit);}
  function choose(kind){
    if(is3d&&kind!==tool)view3d(false);
    tool=kind;for(const k of ['points','zones','draw','pan','select'])$(k).setAttribute('aria-pressed',String(kind===k));
    $('hint').textContent=is3d?'拖动节点调高度 · 拖动空白旋转 · 滚轮缩放':kind==='select'?'点选航点 · 拖动空白处平移':kind==='draw'?'按住划线，松开后追加航点':kind==='pan'?'拖动平移视图':kind==='points'?'点击加点 · 拖动修改 · 滚轮缩放':'点击放置禁入圆 · 拖动圆心';
  }
  for(const type of ['points','zones','draw','pan','select'])$(type).onclick=()=>choose(type);
  for(const k of ['plus','minus'])$(k).onclick=()=>{if(is3d){space.zoom=Math.min(6,Math.max(.4,space.zoom*(k==='plus'?1.3:.76)));draw();return;}map.extent=Math.max(1.5,Math.min(80,map.extent*(k==='plus'?.75:1.333)));draw();};
  $('fit').onclick=()=>{space.zoom=1;space.tilt=.55;space.az=-.55;map.fit(spec,plan,live?.home);draw();};
  $('clear').onclick=()=>edit(()=>{spec={...spec,points:[],zones:[],return_home:false,continuous:false,guided:false};choose('points');});
  $('demo').onclick=()=>edit(()=>{spec=demo();choose('points');},true);
  function history(back){
    const from=back?before:future,to=back?future:before;
    if(!from.length||flight.active()||drag||lift)return;
    to.push(structuredClone(spec));spec=from.pop();rebuild();void replan(true);
  }
  $('undo').onclick=()=>history(true);$('redo').onclick=()=>history(false);
  $('add').onclick=()=>{
    try{const p=fresh({n:(spec.points.at(-1)?.n||0)+1,e:spec.points.at(-1)?.e||0});edit(()=>{selection=spec.points.push(p)-1;},true);selectPoint(selection,true);}
    catch(e){toast(e.message,'bad');}
  };
  $('home').onclick=()=>edit(()=>{selection=spec.points.push(point(0,0))-1;},true);
  const keyboard=e=>{
    if(flight.active()||drag||e.target.closest('input,select,textarea,[contenteditable],dialog')||document.querySelector('dialog[open]'))return;
    if((e.ctrlKey||e.metaKey)&&['z','y'].includes(e.key.toLowerCase())){e.preventDefault();history(!e.shiftKey&&e.key.toLowerCase()==='z');}
  };
  window.addEventListener('keydown',keyboard);
  $('after').onchange=()=>edit(()=>{spec.return_home=$('after').checked;});
  $('detour').onchange=()=>edit(()=>{spec.detour=$('detour').checked;},true);
  $('seek').oninput=()=>{stopPreview();seek(Number($('seek').value));};
  for(const target of [$('table'),$('zonesTable')]){
    target.onclick=ev=>{
      const row=ev.target.closest('[data-i]');if(!row)return;
      const i=Number(row.dataset.i);
      if(ev.target.tagName==='BUTTON')edit(()=>spec[row.dataset.type].splice(i,1));
      else selectPoint(row.dataset.type==='points'?i:-1);
    };
    target.oninput=ev=>{
      const row=ev.target.closest('[data-i]');if(!row||flight.active())return;
      const v=ev.target.valueAsNumber;if(invalidField!==ev.target)backup();invalidField=ev.target;
      spec[row.dataset.type][row.dataset.i][ev.target.dataset.field]=Number.isFinite(v)&&Math.abs(v)<=1000?v:null;
      rev++;plan=null;stopPreview();cursor=0;paintProfile();summary();flight.paint();selectPoint(row.dataset.type==='points'?+row.dataset.i:-1);
      $('metrics').textContent='正在校验…';clearTimeout(pendingTimer);pendingTimer=setTimeout(()=>replan(true),210);
    };
    target.onfocusout=()=>{invalidField=null;};
  }
  const cv=$('map');
  const touch=new Map();let pinch=null;
  function focal(ev){
    const r=cv.getBoundingClientRect();return {x:ev.clientX-r.left-r.width/2,y:ev.clientY-r.top-r.height/2};
  }
  function zoomAt(from,to,factor){
    if(!map.scale)return;
    const next=Math.min(80,Math.max(1.5,map.extent*factor)),ratio=next/map.extent;
    map.n=Math.max(-50,Math.min(50,map.n+(to.y*ratio-from.y)/map.scale));
    map.e=Math.max(-50,Math.min(50,map.e+(from.x-to.x*ratio)/map.scale));
    map.extent=next;draw();
  }
  function fingers(){
    const [a,b]=touch.values();return {x:(a.x+b.x)/2,y:(a.y+b.y)/2,d:Math.max(1,Math.hypot(a.x-b.x,a.y-b.y))};
  }
  cv.onwheel=e=>{e.preventDefault();const p=focal(e);zoomAt(p,p,Math.exp(Math.sign(e.deltaY)*.14));};
  cv.onpointerdown=ev=>{
    if(ev.button!==0||flight.active())return;
    if(ev.pointerType==='touch'){
      touch.set(ev.pointerId,focal(ev));cv.setPointerCapture(ev.pointerId);
      if(touch.size>1){
        if(drag?.original){spec=drag.original;rebuild();void replan();}
        drag=null;map.sketch=null;pinch=fingers();draw();return;
      }
    }
    if(!ev.isPrimary||drag)return;
    const p=map.location(ev);
    if(tool==='select'){
      const hit=nearest(spec.points,p,map.scale);
      if(hit>=0){tab('route');selectPoint(hit,true);return;}
    }
    if(tool==='draw'||tool==='pan'||tool==='select'){
      drag={id:ev.pointerId,kind:tool==='select'?'pan':tool,x:ev.clientX,y:ev.clientY,n:map.n,e:map.e};cv.setPointerCapture(ev.pointerId);
      if(tool==='draw')map.sketch=[p];return;
    }
    const i=nearest(spec[tool],p,map.scale);
    if(i<0&&spec[tool].length>=(tool==='points'?128:4)){toast('已达到数量上限');return;}
    let next;
    try{if(i<0)next=tool==='points'?fresh(p):{...p,radius:1};}catch(e){toast(e.message,'bad');return;}
    const original=structuredClone(spec);clearTimeout(pendingTimer);stopPreview();cv.setPointerCapture(ev.pointerId);
    if(i<0)spec[tool].push(next);
    drag={id:ev.pointerId,original,i:i<0?spec[tool].length-1:i,kind:tool};selection=tool==='points'?drag.i:-1;
    rev++;plan=null;flight.paint();summary();draw();
  };
  cv.onpointermove=ev=>{
    if(touch.has(ev.pointerId)){
      touch.set(ev.pointerId,focal(ev));
      if(pinch&&touch.size===2){const next=fingers();zoomAt(pinch,next,pinch.d/next.d);pinch=next;return;}
    }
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
    Object.assign(spec[drag.kind][drag.i],here);
    if(drag.kind==='points')$('mapInfo').textContent=`航点 ${drag.i+1}　北 ${here.n}　东 ${here.e} m`;
    draw();
  };
  cv.onpointerup=cv.onpointercancel=cv.onlostpointercapture=ev=>{
    touch.delete(ev.pointerId);if(touch.size<2)pinch=null;
    if(drag?.id!==ev.pointerId)return;
    const {kind,original}=drag;drag=null;flight.paint();
    if(kind==='pan'){flight.paint();return;}
    if(kind==='draw'){
      const raw=map.sketch;map.sketch=null;
      if(ev.type!=='pointerup'||flight.active()){draw();return;}
      let route;try{route=simplify(raw,input('tolerance')).map(fresh);}catch(e){toast(e.message,'bad');draw();return;}
      if(route.length+spec.points.length>128){toast('绘制后超过 128 点，请分段或撤销重画');draw();return;}
      edit(()=>{selection=spec.points.push(...route)-1;});return;
    }
    if(ev.type!=='pointerup')spec=original;
    else if(JSON.stringify(spec)!==JSON.stringify(original)){before.push(original);if(before.length>40)before.shift();future=[];}
    rebuild();selectPoint(selection,true);void replan();
  };
  $('load').onclick=()=>$('file').click();
  $('file').onchange=async()=>{
    const file=$('file').files[0];$('file').value='';if(!file)return;
    try{
      if(file.size>32768)throw new Error('文件超过 32 KiB');
      const version=rev,text=await file.text();
      const next=file.name.toLowerCase().endsWith('.csv')?{...spec,points:csvPoints(text),guided:false,continuous:false,return_home:false}:readFile(text);
      await check(next);if(!closed&&version===rev)edit(()=>{spec=next;},true);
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
  const resized=new ResizeObserver(refresh);resized.observe(cv);resized.observe($('space'));resized.observe($('profile'));
  window.addEventListener('theme',refresh);
  choose('points');rebuild();$('store').disabled=$('log').disabled=true;map.fit(spec);void replan(true);
  return ()=>{closed=true;clearTimeout(pendingTimer);clearTimeout(templateTimer);stopPreview();window.removeEventListener('keydown',keyboard);closeMap();flight.dispose();resized.disconnect();window.removeEventListener('theme',refresh);};
}
