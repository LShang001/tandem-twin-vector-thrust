/** @file live.js @module LinkHub/实时空间卡片
 * @brief 选择和缩放实时卡片。 @details 仅订阅工作台推送，在系统透视会话和普通预览之间切换。
 * @frame WebXR 本地空间 @units 毫秒 */
import { $, startWS, setText } from '../core.js';
import { snapshot } from './telemetry.js';
import { paint, cards } from './draw.js';

const enter=$('enter'),hint=$('hint'),key='linkhub.ar.cards.v1';
let active=null,ready=false,contrast=false,clean=false,lastPaint=-Infinity;
let prefs={};
try{prefs=JSON.parse(localStorage.getItem(key))||{};}catch{ /* 无存储权限仍可使用 */ }
const clamp=n=>Math.max(.7,Math.min(1.6,n));
function save(){
  const state=Object.fromEntries(items.map(x=>[x.id,{scale:x.scale,visible:x.check.checked}]));
  try{localStorage.setItem(key,JSON.stringify({contrast,clean,cards:state}));}catch{ /* 仅本次有效 */ }
}
function resize(card,delta){
  card.scale=clamp(Math.round((card.scale+delta)*10)/10);
  card.article.style.width=`${Math.min(100,card.scale*100)}%`;
  card.article.style.gridColumn=card.scale>1&&innerWidth>650?'span 2':'auto';
  if(card.scale>1&&innerWidth>650)card.article.style.width=`${card.scale*49}%`;
  card.canvas.title=`${card.label} · ${Math.round(card.scale*100)}%`;
  save();lastPaint=-Infinity;
}
const items=cards.map(([id,label,color])=>{
  const check=document.createElement('input'),choice=document.createElement('label');
  check.type='checkbox';check.checked=prefs.cards?.[id]?.visible!==false;
  choice.append(check,label);$('choices').append(choice);
  const article=document.createElement('article'),canvas=document.createElement('canvas');
  article.dataset.card=id;canvas.width=640;canvas.height=352;canvas.setAttribute('aria-label',label);
  article.append(canvas);$('cards').append(article);
  const stored=prefs.cards?.[id]?.scale;
  const card={id,label,color,check,article,canvas,scale:Number.isFinite(stored)?clamp(stored):1};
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
    card.check.disabled=count===1&&card.check.checked;
    card.article.hidden=!card.check.checked;
    card.clean=clean;
    for(const button of card.article.querySelectorAll('button'))button.hidden=clean;
  }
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
contrast=prefs.contrast===true;clean=prefs.clean===true;
$('clean').onclick=()=>{clean=!clean;sync();save();};
$('showAll').onclick=()=>{for(const c of items)c.check.checked=true;sync();save();};
sync();for(const card of items)resize(card,0);
$('primary').onclick=()=>{
  for(const c of items)c.check.checked=['position','speed','att','gyro','acc'].includes(c.id);
  sync();save();
};
$('contrast').onclick=()=>{contrast=!contrast;sync();save();};
$('reset').onclick=()=>{
  for(const c of items){c.check.checked=true;c.scale=1;resize(c,0);}
  contrast=false;clean=false;sync();save();
};
async function checkAR(){
  if(!isSecureContext){setText(hint,'当前仅预览。AR 需要可信 HTTPS 或头显本地回环地址。');return;}
  if(navigator.xr&&window.XRWebGLLayer){
    try{ready=await navigator.xr.isSessionSupported('immersive-ar');}catch{ready=false;}
  }
  enter.disabled=!ready;
  setText(hint,ready?'进入后用手柄扳机或捏合拖放，系统返回退出。':'设备未提供 AR，当前为实时卡片预览。');
}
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
    setText(hint,'AR 未开启或已中断：'+e.message);
    if(session)await session.end().catch(stop);else stop();
  }
  try{
    session=await navigator.xr.requestSession('immersive-ar',{optionalFeatures:['local-floor']});
    active=session;
    session.addEventListener('end',stop,{once:true});
    if(session.environmentBlendMode==='opaque')throw Error('设备未开放透视');
    const {createRoom}=await import('./room.js');
    if(active!==session)return;
    canvas=document.createElement('canvas');canvas.id='eyes';document.body.append(canvas);
    document.body.classList.add('immersive');
    await createRoom(canvas,session,items.filter(x=>x.check.checked),refresh,resize,fail);
  }catch(e){await fail(e);}
};
startWS();checkAR();refresh(performance.now(),true);
setInterval(()=>{if(!active&&!document.hidden)refresh(performance.now());},100);
window.addEventListener('linkavailability',()=>{lastPaint=-Infinity;});
window.addEventListener('pagehide',()=>active?.end().catch(()=>{}));
