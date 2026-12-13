/** @file live.js @module LinkHub/实时空间卡片
 * @brief 选择和缩放实时卡片。 @details 仅订阅工作台推送，在系统透视会话和普通预览之间切换。
 * @frame WebXR 本地空间 @units 毫秒 */
import { $, startWS, setText } from '../core.js';
import { snapshot } from './telemetry.js';
import { paint, cards } from './draw.js';

const enter=$('enter'),hint=$('hint'),key='linkhub.ar.cards.v1';
let active=null,ready=false,contrast=false,clean=false,lock=false,lastPaint=-Infinity;
let prefs={};
try{prefs=JSON.parse(localStorage.getItem(key))||{};}catch{ /* 无存储权限仍可使用 */ }
const clamp=n=>Math.max(.35,Math.min(3,n));
function readPose(value){
  if(!Array.isArray(value)||value.length!==7||!value.every(Number.isFinite))return null;
  const distance=Math.hypot(...value.slice(0,3)),norm=Math.hypot(...value.slice(3));
  return distance>=.15&&distance<=12&&Math.abs(norm-1)<.001?value:null;
}
let storedOK=true;
function save(){
  const state=Object.fromEntries(items.map(x=>[x.id,{scale:x.scale,visible:x.check.checked,pose:x.pose}]));
  try{localStorage.setItem(key,JSON.stringify({contrast,clean,lock,cards:state}));storedOK=true;}
  catch{storedOK=false;}
  $('layoutState').dataset.warning=String(!storedOK);
  setText($('layoutState'),!storedOK?'浏览器禁止保存 · 仅本页有效':items.some(c=>c.pose)?'自定义布局 · 已保存':'默认排布 · 松手自动保存');
}
function resize(card,delta,continuous=false){
  card.scale=clamp(Math.round((card.scale+delta)*1000)/1000);
  // XR 连续拖动只变换当前对象，松手时再保存设置并排版预览。
  if(continuous)return;
  updatePreview(card);save();lastPaint=-Infinity;
}
function updatePreview(card){
  card.article.style.width=`${Math.max(65,Math.min(100,card.scale*100))}%`;
  card.article.style.gridColumn=card.scale>1&&innerWidth>650?'span 2':'auto';
  if(card.scale>1&&innerWidth>650)card.article.style.width=`${Math.min(100,card.scale*49)}%`;
  card.canvas.title=`${card.label} · ${Math.round(card.scale*100)}%`;
}
const items=cards.map(([id,label,color])=>{
  const check=document.createElement('input'),choice=document.createElement('label');
  check.type='checkbox';check.checked=prefs.cards?.[id]?.visible!==false;
  choice.append(check,label);$('choices').append(choice);
  const article=document.createElement('article'),canvas=document.createElement('canvas');
  article.dataset.card=id;canvas.width=640;canvas.height=352;canvas.setAttribute('aria-label',label);
  article.append(canvas);$('cards').append(article);
  const stored=prefs.cards?.[id]?.scale;
  const card={id,label,color,check,article,canvas,scale:Number.isFinite(stored)?clamp(stored):1,pose:readPose(prefs.cards?.[id]?.pose)};
  for(const delta of [-.1,.1]){
    const button=document.createElement('button');
    button.setAttribute('aria-label',(delta>0?'放大':'缩小')+label);
    button.onclick=()=>resize(card,delta);article.append(button);
  }
  check.onchange=()=>{sync();save();};return card;
});
function sync(){
  if(!items.some(x=>x.check.checked))items[0].check.checked=true;
  const count=items.filter(x=>x.check.checked).length;
  for(const card of items){
    card.check.disabled=lock||(count===1&&card.check.checked);
    card.article.hidden=!card.check.checked;
    card.clean=clean||lock;
    for(const button of card.article.querySelectorAll('button'))button.hidden=card.clean;
  }
  document.body.dataset.lock=String(lock);
  for(const id of ['primary','showAll','reset','clean'])$(id).disabled=lock;
  $('lock').setAttribute('aria-pressed',String(lock));
  setText($('lock'),lock?'解除锁定':'拍摄锁定');
  setText($('count'),`${count} / ${items.length}`);
  setText($('gestures'),lock?'已锁定 · 在 AR 中持续捏合或按住扳机 1 秒打开菜单解锁':'捏住移动 · 双手拉伸、转动 · 空白处捏合打开菜单和桌面放置');
  $('clean').setAttribute('aria-pressed',String(clean));
  $('contrast').setAttribute('aria-pressed',String(contrast));lastPaint=-Infinity;
}
function refresh(now,force=false){
  if(!force&&now-lastPaint<90&&now>=lastPaint)return false;
  lastPaint=now;
  const d=snapshot(items.some(c=>c.check.checked&&(c.id==='gyro'||c.id==='acc')));
  for(const card of items)if(card.check.checked)paint(card,d,contrast,!!active);
  setText($('health'),d.status);$('health').dataset.live=String(d.live&&!d.notice);
  const value=v=>Number.isFinite(v)?v.toFixed(1):'—';
  setText($('readout'),`${d.status} ${d.notice} ${d.heightLabel} ${value(d.alt)} m 升降速度 ${value(d.up)} m/s 地速 ${value(d.ground)} m/s 横滚 ${value(d.roll)}° 俯仰 ${value(d.pitch)}° 航向 ${d.heading??'—'}° 电池 ${value(d.battery)} V ${d.fix} 北东上 ${d.position.map(value).join(' / ')} m 角速度 ${d.gyro.map(value).join(' / ')} °/s 加速度 ${d.acc.map(value).join(' / ')} m/s²`);
  return true;
}
contrast=prefs.contrast===true;clean=prefs.clean===true;lock=prefs.lock===true;
$('lock').onclick=()=>{lock=!lock;sync();save();};
$('clean').onclick=()=>{clean=!clean;sync();save();};
$('showAll').onclick=()=>{for(const c of items)c.check.checked=true;sync();save();};
sync();items.forEach(updatePreview);save();
window.addEventListener('resize',()=>items.forEach(updatePreview));
$('primary').onclick=()=>{
  for(const c of items)c.check.checked=['position','speed','att','gyro','acc'].includes(c.id);
  sync();save();
};
$('contrast').onclick=()=>{contrast=!contrast;sync();save();};
$('reset').onclick=()=>{
  for(const c of items){c.check.checked=true;c.scale=1;c.pose=null;updatePreview(c);}
  contrast=false;clean=false;sync();save();
};
// 普通局域网 HTTP 能显示遥测，但浏览器不会向它开放沉浸式会话。
if(location.host==='localhost:17643'){
  $('back').removeAttribute('href');$('back').title='在 LinkHub AR 应用内切换电脑';
  setText($('back'),'LinkHub · 无线');
}
function explain(reason,action){
  $('xrHelp').hidden=false;setText($('reason'),reason);setText($('action'),action);setText(hint,reason);
}
// 新页面也可能由仅带旧安装包的电脑提供。先查新版，下载名和页面版本都以实际响应为准。
async function findApp(){
  const link=$('getApp');link.hidden=true;
  for(const [path,version] of [['/ar13.apk','1.3'],['/ar12.apk','1.2']]){
    try{
      const r=await fetch(path,{method:'HEAD',cache:'no-store'});
      if(!r.ok||r.redirected||!(Number(r.headers.get('content-length'))>0)||
        !/^application\/(octet-stream|vnd\.android\.package-archive)\b/i.test(r.headers.get('content-type')||''))continue;
      link.href=path;link.download=`LinkHub-AR-${version}.apk`;
      setText(link,`下载 PICO 头显安装包 · ${version} ↓`);link.hidden=false;return;
    }catch{/* 旧服务可能无法响应新版路径 */}
  }
}
let checking=false;
async function checkAR(){
  if(active||checking)return;
  checking=true;ready=false;enter.disabled=true;
  try{
    if(!window.isSecureContext){
      explain('当前为非安全页面，浏览器仅允许预览。',
        `请在头显运行 LinkHub AR，输入 ${location.host}，点“连接并打开 PICO 浏览器”。也可使用已受信任的 HTTPS 地址。`);
      findApp();
      return;
    }
    if(!navigator.xr||!window.XRWebGLLayer)return explain('浏览器未提供 WebXR。','请用头显的 PICO 浏览器直接打开，检查浏览器版本及空间权限。');
    if(document.featurePolicy?.allowsFeature('xr-spatial-tracking')===false)return explain('页面的空间跟踪权限受限。','请在 PICO 浏览器独立标签页打开，检查站点权限。');
    ready=await navigator.xr.isSessionSupported('immersive-ar');
    if(!ready)return explain('当前设备未开放沉浸式 AR。','请退出其他沉浸应用，确认头显及浏览器支持透视并重新检测。');
    $('xrHelp').hidden=true;enter.disabled=false;
    setText(hint,'AR 已就绪 · 手部追踪需系统授权，也可用手柄操作');
  }catch(e){explain('检测 AR 失败 · '+e.name,'请检查浏览器的空间权限，返回页面后重新检测。');}
  finally{checking=false;}
}
$('retry').onclick=checkAR;
navigator.xr?.addEventListener?.('devicechange',()=>{if(!ready)checkAR();});
document.addEventListener('visibilitychange',()=>{if(!document.hidden&&!ready)checkAR();});
enter.onclick=async()=>{
  if(!ready||active||enter.disabled)return;
  enter.disabled=true;
  let session,canvas;
  function stop(){
    if(active!==session&&active)return;
    canvas?.remove();active=null;enter.disabled=!ready;
    document.body.classList.remove('immersive');refresh(performance.now(),true);
  }
  async function fail(e){
    explain('AR 未开启或已中断 · '+e.name,e.message+'。请确认透视授权并退出其他沉浸会话。');
    if(session)await session.end().catch(stop);else stop();
  }
  try{
    session=await navigator.xr.requestSession('immersive-ar',{optionalFeatures:['local-floor','hand-tracking','hit-test']});
    active=session;$('xrHelp').hidden=true;
    session.addEventListener('end',stop,{once:true});
    if(session.environmentBlendMode==='opaque')throw Error('设备未开放透视');
    const {createRoom}=await import('./room.js');
    if(active!==session)return;
    canvas=document.createElement('canvas');canvas.id='eyes';document.body.append(canvas);
    document.body.classList.add('immersive');
    await createRoom(canvas,session,items,refresh,resize,fail,{
      state:()=>({clean,contrast,lock,storedOK}),save,
      restore(settings){
        if(settings){clean=settings.clean;contrast=settings.contrast;}
        sync();items.forEach(updatePreview);save();
      },
      choose(id){
        const item=items.find(c=>c.id===id);
        if(item){
          if(!item.check.disabled){item.check.checked=!item.check.checked;sync();save();}
        }else if(['showAll','primary','contrast','reset','clean','lock'].includes(id))$(id).click();
      }
    });
  }catch(e){await fail(e);}
};
startWS();checkAR();refresh(performance.now(),true);
setInterval(()=>{if(!active&&!document.hidden)refresh(performance.now());},100);
window.addEventListener('linkavailability',()=>{lastPaint=-Infinity;});
window.addEventListener('pagehide',()=>active?.end().catch(()=>{}));
