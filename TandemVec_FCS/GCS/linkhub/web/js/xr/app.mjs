/** @file app.mjs @module LinkHub/空间复盘
 * @brief 独立显示单份或双份历史记录。 @details 仅使用只读下载，不连接实时会话。
 * @frame 记录相对坐标，显示空间为右手系 @units 秒、米 */
import * as T from './vendor/graphics.js';
import {OrbitControls} from './vendor/graphics.js';
import {createElement,Boxes,FileUp,RotateCcw,Glasses,Box,Map as MapIcon,ZoomIn,ZoomOut,Mountain,Layers,SkipBack,Play,Pause,StepForward,StepBack,Minus,Plus,AlignCenter,Undo2} from './vendor/icons.js';
import {demo,overview,sample,adjacent} from './model.mjs';
import {createPanel} from './panel.mjs';
const $=id=>document.getElementById(id), icons={Boxes,FileUp,RotateCcw,Glasses,Box,Map:MapIcon,ZoomIn,ZoomOut,Mountain,Layers,SkipBack,Play,Pause,StepForward,Minus,Plus,AlignCenter,Undo2};
for(const i of document.querySelectorAll('[data-i]'))i.replaceWith(createElement(icons[i.dataset.i]));
$('previous').append(createElement(StepBack));
for(const b of document.querySelectorAll('button'))b.setAttribute('aria-label',b.title);
const colors=['#45e0c1','#ffb365'],world=$('world'),chart=$('chart');
let runs=[],t=0,shift=0,compare=false,playing=false,prevTime=0,dirty=true,mode='',session=null;
let renderer;
try { renderer=new T.WebGLRenderer({canvas:world,antialias:true,alpha:true}); }
catch (err) {
  $('notice').textContent='此浏览器无法启动 WebGL 2，请换用支持三维显示的浏览器。';
  for (const b of document.querySelectorAll('button')) b.disabled=true;
  throw err;
}
renderer.xr.enabled=true;
// 头显使用独立相机，不继承桌面轨道相机的偏移和旋转。
const xrCamera=new T.PerspectiveCamera(65,1,.02,30);
const scene=new T.Scene(),camera=new T.PerspectiveCamera(40,1,.01,50),orbit=new OrbitControls(camera,world);
const table=new T.Group();scene.add(table);orbit.minDistance=.4;orbit.maxDistance=6;orbit.enablePan=false;orbit.maxPolarAngle=Math.PI*.49;
const focus=new T.Vector3(0,0,0),markers=[],hits=[],bounds=new T.Box3();
const notice=s=>{$('notice').textContent=s;};
const clamp=(v,l,h)=>Math.max(l,Math.min(h,v));
const fmt=v=>v.toFixed(2)+' s';
function setPlay(on){playing=on;prevTime=0;$('play').replaceChildren(createElement(on?Pause:Play));$('play').title=on?'暂停':'播放';$('play').setAttribute('aria-label',$('play').title);dirty=true;}
function toggle(){if(t>=runs[0].end)t=0;setPlay(!playing);}
function seek(v){if(playing)setPlay(false);t=clamp(v,0,runs[0].end);dirty=true;}
function align(v){shift=v;dirty=true;}
function flat(){return runs.filter((r,i)=>r&&(!i||compare));}
function reset(top=false){
  const vertical=2*Math.tan(camera.fov*Math.PI/360),dist=1.38/vertical/Math.min(1,camera.aspect);
  orbit.target.copy(focus);camera.position.copy(top?new T.Vector3(0,1,.001):new T.Vector3(.95,.72,1.75)).normalize().multiplyScalar(dist);
  orbit.maxDistance=Math.max(6,dist*2);orbit.update();$('top').setAttribute('aria-pressed',top);$('persp').setAttribute('aria-pressed',!top);dirty=true;
}
function zoom(f){camera.position.multiplyScalar(f);orbit.update();dirty=true;}
function resize(){if(session)return;const w=world.clientWidth,h=world.clientHeight;if(!w||!h)return;
  camera.aspect=w/h;camera.updateProjectionMatrix();renderer.setPixelRatio(Math.min(devicePixelRatio,2));renderer.setSize(w,h,false);reset();dirty=true;}
new ResizeObserver(resize).observe(world.parentElement);orbit.addEventListener('change',()=>dirty=true);
let center,scale,bottom;
// 同一个局部坐标原点和等比例缩放，避免把两组数据各自归一化造成假重合。
function xyz(p){return new T.Vector3(p.e,p.h,-p.n).sub(center).multiplyScalar(scale);}
function line(points,color,opacity=1){const obj=new T.Line(new T.BufferGeometry().setFromPoints(points),new T.LineBasicMaterial({color,transparent:true,opacity}));table.add(obj);return obj;}
function ball(r,c){const o=new T.Mesh(new T.SphereGeometry(r,18,12),new T.MeshBasicMaterial({color:c}));table.add(o);return o;}
function rebuild(){
  document.body.classList.remove('pending');
  document.title='空间复盘 · '+runs.filter(Boolean).map(r=>r.name).join(' / ');
  table.traverse(o=>{o.geometry?.dispose();o.material?.dispose();});table.clear();markers.length=hits.length=0;
  // 隐藏 B 时不重新缩放 A，便于原位比较。
  const v3=new T.Vector3();bounds.makeEmpty();
  for(const run of runs)if(run)for(const p of run.points)bounds.expandByPoint(v3.set(p.e,p.h,-p.n));
  center=bounds.getCenter(new T.Vector3());scale=1.17/Math.max(.1,bounds.getSize(new T.Vector3()).length());bottom=(bounds.min.y-center.y)*scale-.024;
  const grid=new T.GridHelper(1.32,16,0x678083,0x405256);grid.position.y=bottom;table.add(grid);
  flat().forEach((r,i)=>{
    const c=colors[i],isolated=[];
    if(!r.lines)Object.assign(r,overview(r));
    // 合并每段的带状几何，断口不相连。拾取使用原始时间索引，不依赖渲染帧率。
    const verts=[],shadow=[];
    for(const segment of r.lines){
      const v=segment.map(xyz);
      if(v.length===1){
        isolated.push(v[0].x,v[0].y,v[0].z);
        hits.push({a:v[0],b:v[0],t0:segment[0].t,t1:segment[0].t,i});
        continue;
      }
      for(let j=1;j<v.length;j++){
        const a=v[j-1],b=v[j];if(a.distanceToSquared(b)<1e-15)continue;
        const tangent=b.clone().sub(a).normalize();const normal=new T.Vector3().crossVectors(tangent,Math.abs(tangent.y)>.97?new T.Vector3(1,0,0):new T.Vector3(0,1,0)).normalize();
        const side=tangent.clone().cross(normal);
        for(let k=0;k<6;k++){
          const rim=(v,l)=>v.clone().addScaledVector(normal,.004*Math.cos(l*Math.PI/3)).addScaledVector(side,.004*Math.sin(l*Math.PI/3));
          const q=rim(a,k),w=rim(b,k),e=rim(b,k+1),s=rim(a,k+1);
          for(const u of [q,w,e,q,e,s])verts.push(u.x,u.y,u.z);
        }
        shadow.push(a.x,bottom+.001,a.z,b.x,bottom+.001,b.z);
        hits.push({a,b,t0:segment[j-1].t,t1:segment[j].t,i});
      }
    }
    const geo=arr=>new T.BufferGeometry().setAttribute('position',new T.Float32BufferAttribute(arr,3));
    if(isolated.length)table.add(new T.Points(geo(isolated),new T.PointsMaterial({color:c,size:.013})));
    table.add(new T.Mesh(geo(verts),new T.MeshBasicMaterial({color:c,side:T.DoubleSide})),new T.LineSegments(geo(shadow),new T.LineBasicMaterial({color:c,transparent:true,opacity:.33})));
    const mark=ball(.017,c),core=ball(.008,'white'),drop=line([new T.Vector3(),new T.Vector3(0,1,0)],c,.8),foot=ball(.009,c);
    core.material.depthTest=false;core.renderOrder=3;markers.push({mark,drop,core,foot});
    $('name'+i).textContent=(i?'B · ':'A · ')+r.name;$('name'+i).title=r.name;
  });
  $('second').hidden=$('offsetbox').hidden=flat().length===1;$('compare').disabled=!runs[1];$('compare').setAttribute('aria-pressed',flat().length===2);
  $('chart').setAttribute('aria-valuemax',runs[0].end);
  $('state').textContent=flat().map((r,i)=>`${i?'B':'A'}  ${r.points.length} 点 · ${r.cuts} 断段 · ${r.invalid} 缺测${r.dots?' · 散点概览':''}`).join('     /     ');
  $('b').disabled=!!runs[0].synthetic;
  dirty=true;
}
function plot(){
  const w=chart.clientWidth,h=chart.clientHeight,d=Math.min(devicePixelRatio,2),left=46,right=w-18,base=h-25;
  if(chart.width!==Math.round(w*d)||chart.height!==Math.round(h*d)){chart.width=Math.round(w*d);chart.height=Math.round(h*d);}
  const ctx=chart.getContext('2d');ctx.setTransform(d,0,0,d,0,0);ctx.clearRect(0,0,w,h);
  const X=s=>left+s/runs[0].end*(right-left),lo=bounds.min.y,range=Math.max(.1,bounds.max.y-lo),Y=v=>base-(v-lo)/range*(base-14);
  ctx.textAlign='left';
  ctx.font='12px Consolas,monospace';ctx.fillStyle='#a4b6b8';ctx.strokeStyle='#334044';
  for(let i=0;i<3;i++){const v=lo+range*i/2;ctx.fillText(v.toFixed(1),6,Y(v)+4,36);ctx.beginPath();ctx.moveTo(left,Y(v));ctx.lineTo(right,Y(v));ctx.stroke();}
  ctx.textAlign='center';const ticks=w<600?4:8;
  for(let i=0;i<=ticks;i++){const s=i*runs[0].end/ticks;ctx.fillText(+s.toFixed(2)+'s',X(s),h-5,45);}
  ctx.save();ctx.beginPath();ctx.rect(left-5,0,right-left+10,base+6);ctx.clip();
  flat().forEach((r,i)=>{const off=i?shift:0;ctx.lineWidth=2;ctx.strokeStyle=ctx.fillStyle=colors[i];ctx.beginPath();
    for(const seg of r.lines){
      if(seg.length===1)ctx.fillRect(X(seg[0].t+off)-1,Y(seg[0].h)-1,2,2);
      else seg.forEach((p,j)=>j?ctx.lineTo(X(p.t+off),Y(p.h)):ctx.moveTo(X(p.t+off),Y(p.h)));
    }
    ctx.stroke();
    const p=sample(r,t-off);if(p){ctx.beginPath();ctx.arc(X(t),Y(p.h),4,0,Math.PI*2);ctx.fill();}
  });ctx.restore();ctx.fillStyle='#eefaf9';ctx.fillRect(X(t)-.75,3,1.5,base);ctx.beginPath();ctx.arc(X(t),5,4,0,Math.PI*2);ctx.fill();
}
function renderData(){
  $('time').textContent=fmt(t)+' / '+fmt(runs[0].end);$('offset').textContent=(shift>=0?'+':'')+fmt(shift);chart.setAttribute('aria-valuenow',t.toFixed(3));
  flat().forEach((r,i)=>{const p=sample(r,t-(i?shift:0)),m=markers[i];for(const o of Object.values(m))o.visible=!!p;
    $('h'+i).textContent=p?p.h.toFixed(2)+' m':'缺测';$('sub'+i).textContent=p?`北 ${p.n.toFixed(1)}  ·  东 ${p.e.toFixed(1)} m`:'无对应样本';
    if(!p)return;const v=xyz(p);m.mark.position.copy(v);m.core.position.copy(v);m.foot.position.set(v.x,bottom,v.z);m.drop.position.copy(m.foot.position);m.drop.scale.y=v.y-bottom;
  });if(session)panel.draw();else plot();
}
let slot=0,reader=null;
function cancelRead(){
  reader?.terminate();reader=null;
  $('cancel').hidden=true;
}
$('cancel').onclick=()=>{cancelRead();notice(runs.length?'':'已取消读取，可重新导入 A');};
for(const [i,id] of ['a','b'].entries())$(id).onclick=()=>{slot=i;$('file').value='';$('file').click();};
$('file').onchange=e=>{const file=e.target.files[0];if(file)readFiles([file],slot);};
function readFiles(inputs,i=0){
  cancelRead();
  try{
    const task=reader=new Worker(new URL('./reader.mjs',import.meta.url),{type:'module'});
    notice('正在读取 '+inputs.map(f=>f.name??f).join(' / '));$('cancel').hidden=false;
    task.onmessage=({data})=>{
      if(task!==reader)return;
      cancelRead();
      if(data.error)return notice(data.error);
      runs=i?[runs[0],data.runs[0]]:data.runs;
      compare=!!runs[1];
      shift=0;seek(0);rebuild();if(!session)reset();notice('');
    };
    task.onerror=()=>{if(task===reader){cancelRead();notice('无法解析，请检查文件或浏览器线程权限');}};
    task.postMessage(inputs);
  }catch(err){cancelRead();notice(err.message);}
}
function loadDemo(){cancelRead();runs=[demo(),demo(true)];runs[0].synthetic=true;compare=true;shift=0;seek(24);rebuild();reset();notice('');}
function toggleCompare(){if(runs[1]){compare=!compare;rebuild();}}
$('demo').onclick=loadDemo;$('compare').onclick=toggleCompare;$('peak').onclick=()=>seek(runs[0].peak.t);
$('minus').onclick=()=>align(shift-.1);$('plus').onclick=()=>align(shift+.1);$('align').onclick=()=>align(runs[0].peak.t-runs[1].peak.t);$('zero').onclick=()=>align(0);
$('play').onclick=toggle;$('home').onclick=()=>seek(0);
$('previous').onclick=()=>seek(adjacent(runs[0],t,-1));
$('next').onclick=()=>seek(adjacent(runs[0],t,1));
$('in').onclick=()=>zoom(.8);$('out').onclick=()=>zoom(1.25);$('top').onclick=()=>reset(true);$('persp').onclick=()=>reset();
function scrub(e){seek((e.clientX-chart.getBoundingClientRect().left-46)/(chart.clientWidth-64)*runs[0].end);}
chart.onpointerdown=e=>{chart.setPointerCapture(e.pointerId);scrub(e);};chart.onpointermove=e=>{if(chart.hasPointerCapture(e.pointerId))scrub(e);};
chart.onkeydown=e=>{if(['ArrowLeft','ArrowRight'].includes(e.key)){e.preventDefault();seek(t+(e.key==='ArrowLeft'?-.1:.1));}};
// 射线到线段最近点，交叠时优先当前时间附近的轨迹。
function pick(ray){let best=Infinity,when=null;const local=ray.clone().applyMatrix4(table.matrixWorld.clone().invert());
  const v=new T.Vector3();for(const {a,b,t0,t1,i} of hits){const d=local.distanceSqToSegment(a,b,null,v);if(d>.00045)continue;
    const s=(a===b?t0:t0+(t1-t0)*v.distanceTo(a)/a.distanceTo(b))+(i?shift:0);if(s<0||s>runs[0].end)continue;
    const score=d+Math.abs(s-t)/runs[0].end*.000015;if(score<best){best=score;when=s;}}
  if(when!=null)seek(when);
}
let down;world.addEventListener('pointerdown',e=>down=[e.clientX,e.clientY]);world.addEventListener('pointerup',e=>{if(!down||Math.hypot(e.clientX-down[0],e.clientY-down[1])>5)return;
  const r=world.getBoundingClientRect(),cast=new T.Raycaster();cast.setFromCamera({x:(e.clientX-r.left)/r.width*2-1,y:1-(e.clientY-r.top)/r.height*2},camera);pick(cast.ray);});

const panel=createPanel({renderer,scene,table,seek,pick,toggle,compare:toggleCompare,
  speed(){const s=$('speed');s.selectedIndex=(s.selectedIndex+1)%s.options.length;dirty=true;},
  exit(){session?.end().catch(e=>notice(e.message));},
  read:()=>({time:$('time').textContent,end:runs[0].end,playing,hasB:!!runs[1],
    runs:flat(),t,offset:shift,low:bounds.min.y,high:Math.max(bounds.min.y+.1,bounds.max.y),
    a:$('h0').textContent,b:compare&&runs[1]?$('h1').textContent:null,
    shift:$('offset').textContent,rate:$('speed').value})
});
function closeXR(){
  document.body.classList.remove('immersive');session=null;panel.close();scene.background=null;
  table.position.set(0,0,0);orbit.enabled=true;prevTime=0;dirty=true;requestAnimationFrame(resize);
}
async function detect(){
  const btn=$('xr'),other=$('vr');
  const supports=async name=>!!(isSecureContext&&navigator.xr&&await navigator.xr.isSessionSupported(name).catch(()=>false));
  const [ar,vr]=await Promise.all(['immersive-ar','immersive-vr'].map(supports));
  other.hidden=!(ar&&vr);other.onclick=()=>enter('immersive-vr');
  btn.disabled=!ar&&!vr;
  $('options').hidden=btn.disabled;
  btn.querySelector('span').textContent=ar?'AR':vr?'VR':'XR';
  btn.title=ar?'进入混合现实，系统可能申请相机权限':vr?'进入纯虚拟环境':'当前环境无沉浸会话，请用支持 WebXR 的头显通过 HTTPS 打开';
  btn.setAttribute('aria-label',btn.title);
  btn.onclick=()=>enter(ar?'immersive-ar':'immersive-vr');
}
async function enter(requested){
  if(!runs.length)return notice('请先导入主记录 A');
  if(session||reader){notice('请先等待文件读取完成');return;}
  mode=requested;
  try{const s=await navigator.xr.requestSession(requested);session=s;orbit.enabled=false;notice('');
    document.body.classList.add('immersive');
    s.addEventListener('end',closeXR,{once:true});
    renderer.xr.setReferenceSpaceType('local');await renderer.xr.setSession(s);
    if(session!==s)return;
    table.position.set(0,-.055,-1.45);panel.open($('dwell').checked);prevTime=0;
    if($('auto').checked&&!playing)toggle();
    scene.background=mode==='immersive-vr'?new T.Color(0x111719):null;dirty=true;
  }catch(err){if(session)await session.end().catch(()=>{});notice('XR 启动失败：'+err.message);}
};
let lastDraw=0;renderer.setAnimationLoop(now=>{
  if(!runs.length)return;
  if(playing){if(prevTime)t=Math.min(runs[0].end,t+Math.max(0,now-prevTime)*.001*parseFloat($('speed').value));prevTime=now;if(t>=runs[0].end)setPlay(false);if(now-lastDraw>32)dirty=true;}
  if(session)panel.update(now);
  if(dirty){renderData();lastDraw=now;dirty=false;}else if(!session)return;
  renderer.render(scene,session?xrCamera:camera);
});
document.addEventListener('visibilitychange',()=>{if(document.hidden&&!session)setPlay(false);});
resize();detect();
const params=new URLSearchParams(location.hash.slice(1));
const primary=params.get('a'),secondary=params.get('b');
$('b').disabled=true;
if(primary)readFiles(secondary&&secondary!==primary?[primary,secondary]:[primary]);
else notice('请导入主记录 A，或从地面站记录列表打开 CSV');
