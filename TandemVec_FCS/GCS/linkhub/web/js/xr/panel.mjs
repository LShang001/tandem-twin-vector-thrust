/** @file panel.mjs @module LinkHub/空间复盘
 * @brief 绘制沉浸面板。 @details 射线拖动与头向选择仅操作独立的历史视图。
 * @frame WebXR 本地空间 @units 米、秒 */
import * as T from './vendor/graphics.js';
import {SkipBack,Play,Pause,RotateCcw,RotateCw,ZoomOut,ZoomIn,Layers,Scan,LogOut,createElement} from './vendor/icons.js';

const width=1600,height=480;
const labels=['起点','播放','左转','右转','缩小','放大','对比','倍速','复位','退出'];
const iconList=[SkipBack,Play,RotateCcw,RotateCw,ZoomOut,ZoomIn,Layers,null,Scan,LogOut,Pause];

// 按下与完成必须命中同一按钮；拖动期间不再把射线解释为按钮。
export function target(uv){
  if(!uv)return 'world';
  const x=uv.x*width,y=(1-uv.y)*height;
  if(y>=88 && y<=310)return 'track';
  if(y<330||y>466||x%160<6||x%160>154)return 'blank';
  return Math.floor(x/160);
}

export function createPanel({renderer,scene,table,read,seek,pick,toggle,compare,speed,exit}){
  const canvas=document.createElement('canvas');canvas.width=width;canvas.height=height;
  const c=canvas.getContext('2d'),map=new T.CanvasTexture(canvas);
  map.colorSpace=T.SRGBColorSpace;map.generateMipmaps=false;map.minFilter=T.LinearFilter;
  const plane=new T.Mesh(new T.PlaneGeometry(1.12,.336),new T.MeshBasicMaterial({map,transparent:true,depthTest:false,depthWrite:false}));
  plane.renderOrder=10;plane.position.set(0,-.50,-1.08);plane.rotation.x=-.38;plane.visible=false;scene.add(plane);
  let active=null,redraw=true,inputs=0,dwell=false,hover=null,since=0,latched=false;
  // 头向选择只取双眼合成相机方向，不申请眼动或手部骨骼数据。
  const gaze=new T.Raycaster(),reticle=new T.Group();scene.add(reticle);reticle.visible=false;
  const ring=(r,color,order)=>{
    const m=new T.Mesh(new T.RingGeometry(r-.0018,r,64),new T.MeshBasicMaterial({color,transparent:true,depthTest:false,depthWrite:false}));
    m.renderOrder=order;reticle.add(m);return m;
  };
  ring(.012,0xeeeeee,12);
  const progress=ring(.015,0x43ffd5,13);
  function updateGaze(now){
    const camera=renderer.xr.getCamera();
    const enabled=dwell&&!active&&renderer.xr.getSession()?.visibilityState==='visible';
    reticle.visible=!!enabled;
    if(enabled){
      gaze.ray.origin.setFromMatrixPosition(camera.matrixWorld);
      gaze.ray.direction.set(0,0,-1).transformDirection(camera.matrixWorld);
    }
    const hit=enabled?gaze.intersectObject(plane,false)[0]:null;
    const key=target(hit?.uv);
    if(enabled){
      gaze.ray.at(hit?.distance??1,reticle.position);
      reticle.quaternion.copy(camera.quaternion);
    }
    const next=typeof key==='number'?key:null;
    if(next!==hover){hover=next;since=now;latched=false;redraw=true;}
    const elapsed=now-since;
    progress.geometry.setDrawRange(0,hover===null?0:6*Math.min(64,Math.floor(elapsed*64/1200)));
    if(hover!==null&&!latched&&elapsed>=1200){
      latched=true;actions[hover]();redraw=true;
    }
  }
  const icons=iconList.map(def=>{
    if(!def)return null;
    const img=new Image(),svg=createElement(def);
    svg.setAttribute('stroke','#effcf7');svg.setAttribute('stroke-width','2.4');
    svg.setAttribute('width','54');svg.setAttribute('height','54');
    img.onload=()=>{redraw=true;};
    img.src='data:image/svg+xml;charset=utf-8,'+encodeURIComponent(new XMLSerializer().serializeToString(svg));
    return img;
  });
  const reset=()=>{table.rotation.y=0;table.scale.setScalar(1);};
  const zoom=f=>table.scale.setScalar(T.MathUtils.clamp(table.scale.x*f,.3,1.45));
  const actions=[()=>seek(0),toggle,()=>table.rotation.y-=.3,()=>table.rotation.y+=.3,()=>zoom(.8),()=>zoom(1.25),compare,speed,reset,exit];
  // 绘制与拾取共用同一时间范围，不受浏览器窗口尺寸和缩放影响。
  const left=112,right=width-left;
  function scrub(x){seek((x*width-left)/(right-left)*read().end);}
  function waveform(s){
    const X=time=>left+time/s.end*(right-left);
    const Y=h=>245-(h-s.low)/Math.max(.1,s.high-s.low)*132;
    c.textAlign='center';c.font='28px sans-serif';c.fillStyle='#cbdbdc';
    for(let i=0;i<=4;i++){
      const sec=i*s.end/4;
      c.fillText(+sec.toFixed(2)+' s',X(sec),292,150);
    }
    for(const h of [s.low,s.high]){
      c.fillRect(left,Y(h),right-left,1);
      c.fillText(h.toFixed(1),66,Y(h)+9,76);
    }
    c.save();c.beginPath();c.rect(left-4,95,right-left+8,165);c.clip();
    s.runs.forEach((r,i)=>{
      const off=i?s.offset:0;
      c.strokeStyle=c.fillStyle=i?'#ffb365':'#45e0c1';c.lineWidth=5;c.beginPath();
      for(const seg of r.lines){
        if(seg.length===1)c.fillRect(X(seg[0].t+off)-3,Y(seg[0].h)-3,6,6);
        else seg.forEach((p,j)=>j?c.lineTo(X(p.t+off),Y(p.h)):c.moveTo(X(p.t+off),Y(p.h)));
      }
      c.stroke();
    });
    c.restore();c.fillStyle='#ffffff';c.fillRect(X(s.t)-2,97,4,160);
  }
  function handInput(index){
    const hand=renderer.xr.getController(index);scene.add(hand);
    const ray=new T.Raycaster();
    const beam=new T.Line(new T.BufferGeometry().setFromPoints([new T.Vector3(),new T.Vector3(0,0,-1)]),new T.LineBasicMaterial({color:0xa7ffef,transparent:true,opacity:.63}));
    hand.add(beam);
    const dot=new T.Mesh(new T.CircleGeometry(.008,18),new T.MeshBasicMaterial({color:0xffffff,transparent:true,depthTest:false,depthWrite:false}));
    dot.renderOrder=11;dot.visible=false;plane.add(dot);
    const state={hover:null,pressed:null};
    function clear(){state.hover=state.pressed=null;dot.visible=false;beam.visible=false;if(active===state)active=null;redraw=true;}
    function hit(){
      hand.updateWorldMatrix(true,false);
      ray.ray.origin.setFromMatrixPosition(hand.matrixWorld);
      ray.ray.direction.set(0,0,-1).transformDirection(hand.matrixWorld);
      return ray.intersectObject(plane,false)[0];
    }
    hand.addEventListener('selectstart',()=>{
      if(!plane.visible||active)return;
      const uv=hit()?.uv;active=state;state.pressed=target(uv);redraw=true;
      if(state.pressed==='track')scrub(uv.x);
    });
    hand.addEventListener('select',()=>{
      if(!plane.visible||active!==state)return;
      const uv=hit()?.uv,key=target(uv);
      if(key!==state.pressed)return;
      if(key==='track')scrub(uv.x);
      else if(key==='world')pick(ray.ray);
      else if(typeof key==='number')actions[key]();
      redraw=true;
    });
    function release(){if(active===state)active=null;state.pressed=null;redraw=true;}
    hand.addEventListener('selectend',release);
    hand.addEventListener('disconnected',clear);
    function update(){
      if(!hand.visible){if(dot.visible||state.pressed!==null||state.hover!==null)clear();return;}
      const h=hit(),uv=h?.uv,key=target(uv);
      beam.visible=true;beam.scale.z=h?.distance??1.8;dot.visible=!!uv;
      if(uv)dot.position.set((uv.x-.5)*1.12,(uv.y-.5)*.336,.001);
      if(state.hover!==key){state.hover=key;redraw=true;}
      if(active===state&&state.pressed==='track'&&key==='track')scrub(uv.x);
    }
    return {state,update,clear};
  }
  const hands=[handInput(0),handInput(1)];
  function draw(){
    const s=read();redraw=false;
    c.fillStyle='#10191e';c.fillRect(0,0,width,height);
    c.textAlign='left';c.font='bold 40px sans-serif';c.fillStyle='#eaf4f4';
    c.fillText(s.time,36,59,385);
    c.font='28px sans-serif';c.fillStyle='#b8cfd0';c.fillText(dwell?'头向 · 1.2 秒':`输入源 ${inputs}`,450,55,185);c.font='bold 40px sans-serif';
    c.fillStyle='#45e0c1';c.fillText('A  '+s.a,660,59,300);
    if(s.b){c.fillStyle='#ffb365';c.fillText('B  '+s.b,990,59,305);}
    c.font='30px sans-serif';c.fillStyle='#bccbce';c.fillText(s.b?s.shift:'单记录',1340,56,235);
    c.fillStyle=hands.some(h=>h.state.hover==='track')?'#213438':'#162226';c.fillRect(24,87,1552,225);
    waveform(s);
    c.textAlign='center';
    labels.forEach((title,i)=>{
      const x=160*i+80,selected=hover===i||hands.some(h=>h.state.hover===i),enabled=i!==6||s.hasB;
      c.fillStyle=!enabled?'#182125':active?.pressed===i?'#217664':selected?'#275e59':i===6&&s.b?'#244746':'#243237';
      c.fillRect(x-74,330,148,136);c.fillStyle=enabled?'#effcf7':'#829090';
      const img=icons[i===1&&s.playing?10:i];
      if(img?.naturalWidth)c.drawImage(img,x-25,347,50,50);
      if(i===7){c.font='bold 38px sans-serif';c.fillText(s.rate,x,389);}
      c.font='32px sans-serif';c.fillText(i===1&&s.playing?'暂停':title,x,441);
    });
    map.needsUpdate=true;
  }
  return {draw,open(useDwell){reset();dwell=useDwell;plane.visible=true;plane.updateMatrixWorld(true);redraw=true;},
    close(){plane.visible=reticle.visible=false;hover=null;dwell=false;hands.forEach(h=>h.clear());reset();},
    update(now){
      const n=renderer.xr.getSession()?.inputSources.length??0;
      if(n!==inputs){inputs=n;redraw=true;}
      hands.forEach(h=>h.update());updateGaze(now);if(redraw)draw();
    }};
}
