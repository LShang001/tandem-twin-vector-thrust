/** @file room.js @module LinkHub/实时空间卡片
 * @brief 在本次会话的本地空间放置独立卡片。 @details 仅首次定位和手动重排时使用头部朝向，移动头部只改变相机。
 * @frame WebXR local 右手系，前方为负 Z @units 米、弧度 */
import * as T from '../xr/vendor/graphics.js';
import {volumes} from './volume.js';
import {spatial} from './scene.js';
import {handTracker} from './hands.js';
import {createMenu} from './menu.js';
import {surfacePlacement} from './surface.js';

const forward=new T.Vector3(0,0,-1), vertical=new T.Vector3(0,1,0);
const width=.62, height=width*352/640;
// 中间是较大的三维展台，左右向内围合，竖向留缝便于分辨悬浮层次。
const layout={position:[-.84,.19,1.75],speed:[-.84,-.19,1.75],height:[-.86,-.59,1.79],
  att:[.84,.19,1.75],gyro:[.84,-.19,1.75],acc:[.86,-.59,1.79],
  gnss:[-.86,.59,1.79],power:[.86,.59,1.79],link:[0,-.68,1.94],
  model:[0,.265,1.61],six:[0,-.195,1.61]};
const sizeOf=card=>card.scale*(spatial(card.id)?1.25:1);
// 两个下角都可单手缩放，出镜模式只隐藏图标，仍可拖角。
const isCorner=uv=>uv.y<.19&&(uv.x<.115||uv.x>.885);

export async function createRoom(canvas,session,cards,refresh,resize,fail,ui){
  const renderer=new T.WebGLRenderer({canvas,alpha:true,antialias:true});
  renderer.setClearColor(0,0);renderer.xr.enabled=true;renderer.xr.setReferenceSpaceType('local');
  const scene=new T.Scene(),camera=new T.PerspectiveCamera(60,1,.05,30);
  const geometry=new T.PlaneGeometry(width,height), ray=new T.Raycaster();
  const models=cards.some(c=>spatial(c.id))?volumes():null;
  const meshes=cards.map(card=>{
    const map=new T.CanvasTexture(card.canvas);map.colorSpace=T.SRGBColorSpace;
    map.generateMipmaps=false;map.minFilter=T.LinearFilter;
    const mesh=new T.Mesh(geometry,new T.MeshBasicMaterial({map,transparent:true,alphaTest:.05}));
    mesh.userData.card=card;mesh.scale.setScalar(sizeOf(card));mesh.visible=card.check.checked;
    if(spatial(card.id))models.attach(mesh);
    scene.add(mesh);return mesh;
  });
  const marker=new T.Mesh(new T.CircleGeometry(.009,20),new T.MeshBasicMaterial({color:0x80fff2,depthTest:false,transparent:true}));
  marker.visible=false;marker.renderOrder=36;scene.add(marker);
  const other=marker.clone();other.material=marker.material.clone();scene.add(other);
  let space,placed=false,drag=null,disposed=false,dirty=true;
  const tracker=handTracker();
  let hands=new Map(),viewer=null,hold=null;
  // 布局只记录相对变换，退出时不保存用户的头部位置或真实房间坐标。
  const origin=new T.Vector3(),basis=camera.quaternion.clone();
  function remember(mesh){
    const inverse=basis.clone().invert();
    const p=mesh.position.clone().sub(origin).applyQuaternion(inverse);
    const q=inverse.multiply(mesh.quaternion).normalize();
    mesh.userData.card.pose=[p.x,p.y,p.z,q.x,q.y,q.z,q.w];
  }
  // 撤销仅在本次会话保留一步。整组回正会改变相对布局的基准，必须与卡片一起恢复。
  let previous=null;
  function capture(name,settings=false){
    return {name,origin:origin.clone(),basis:basis.clone(),settings:settings?ui.state():null,
      items:meshes.map(({position,quaternion,userData:{card}})=>({
        position:position.clone(),quaternion:quaternion.clone(),
        scale:card.scale,visible:card.check.checked,pose:card.pose
      }))};
  }
  function changed(mesh,item){
    return mesh.position.distanceToSquared(item.position)>1e-10||mesh.quaternion.angleTo(item.quaternion)>1e-5||
      mesh.userData.card.scale!==item.scale||mesh.visible!==item.visible;
  }
  function undo(){
    if(!previous||ui.state().lock)return;
    origin.copy(previous.origin);basis.copy(previous.basis);
    meshes.forEach((mesh,i)=>{
      const item=previous.items[i],card=mesh.userData.card;
      card.pose=item.pose;card.scale=item.scale;card.check.checked=mesh.visible=item.visible;
      mesh.position.copy(item.position);mesh.quaternion.copy(item.quaternion);
      mesh.scale.setScalar(sizeOf(card));mesh.updateMatrixWorld(true);
    });
    ui.restore(previous.settings);previous=null;dirty=true;
  }
  ui.undoName=()=>previous?.name;
  const head=new T.Vector3(),direction=new T.Vector3(),rotation=camera.quaternion.clone();
  const surface=surfacePlacement(session,scene,()=>space,head,(mesh,preview)=>{
    previous=capture('桌面放置');
    mesh.position.copy(preview.position);mesh.quaternion.copy(preview.quaternion);
    mesh.updateMatrixWorld(true);remember(mesh);ui.save();dirty=true;
  });
  ui.surface=surface.state;
  const menu=createMenu(scene,cards,ui,(id,target)=>{
    if(id==='surface'){surface.begin(meshes.find(m=>m.userData.card.id===target),ui.state().contrast);return;}
    if(id==='undo'){undo();return;}
    if(id==='exit'){session.end().catch(fail);return;}
    const before=['lock','contrast','clean'].includes(id)?null:
      capture(id==='place'?'整组回正':id==='reset'?'恢复默认':'显示调整',id==='reset');
    ui.choose(id);
    for(const mesh of meshes){
      const card=mesh.userData.card;
      mesh.visible=card.check.checked;mesh.scale.setScalar(sizeOf(card));
    }
    if(id==='place'||id==='reset')place(viewer);
    if(before&&(id==='reset'||meshes.some((m,i)=>changed(m,before.items[i]))))previous=before;
    dirty=true;
  });
  function place(pose){
    head.copy(pose.transform.position);rotation.copy(pose.transform.orientation);
    direction.copy(forward).applyQuaternion(rotation);direction.y=0;
    if(direction.lengthSq()<.01)direction.copy(forward);
    const yaw=Math.atan2(-direction.x,-direction.z);
    origin.copy(head);basis.setFromAxisAngle(vertical,yaw);
    // 每张卡片在本地空间中直接定位，场景不附着到相机。
    for(const mesh of meshes){
      const {id,pose:saved}=mesh.userData.card;
      if(saved){
        mesh.position.fromArray(saved).applyQuaternion(basis).add(origin);
        mesh.quaternion.fromArray(saved,3).normalize().premultiply(basis);
      }else{
        const [x,y,depth]=layout[id];
        mesh.position.set(x,y,-depth).applyQuaternion(basis).add(origin);
        mesh.rotation.set(0,yaw-Math.atan2(x,depth),0);
      }
      mesh.updateMatrixWorld(true);
    }
    placed=true;
  }
  function setRay(frame,input){
    if(!space||!placed)return false;
    const pose=input.targetRaySpace&&frame.getPose(input.targetRaySpace,space);
    if(!pose){
      const hand=hands.get(input);if(!hand)return false;
      ray.ray.origin.copy(head);ray.ray.direction.subVectors(hand.point,head).normalize();
      return true;
    }
    ray.ray.origin.copy(pose.transform.position);
    ray.ray.direction.copy(forward).applyQuaternion(rotation.copy(pose.transform.orientation));
    return true;
  }
  function release(){
    if(drag){
      const card=drag.mesh.userData.card;
      card.selected=false;card.scaling=false;
      if(changed(drag.mesh,drag.before.items[meshes.indexOf(drag.mesh)])){
        previous=drag.before;remember(drag.mesh);
        if(card.scale!==drag.initial)resize(card,0);else ui.save();
      }
    }
    drag=null;dirty=true;marker.visible=other.visible=false;
  }
  function hitTest(){
    // 菜单打开时全面拦截命中，避免同时抓到菜单背后的卡片。
    if(menu.mesh.visible)return ray.intersectObject(menu.mesh,false)[0];
    return ray.intersectObjects(meshes,false).find(hit=>hit.object.visible);
  }
  function press(frame,input,hand){
    if(!viewer)return;
    if(!setRay(frame,input))return;
    if(surface.active()){surface.select(ray);return;}
    if(ui.state().lock&&!menu.mesh.visible){
      if(!hold)hold={input,joints:!!hand,since:performance.now()};
      return;
    }
    if(drag){
      const first=hands.get(drag.input);
      if(first?.down&&hand&&input!==drag.input&&!drag.pair){
        const gap=first.point.distanceTo(hand.point);
        if(gap<.06)return;
        const axis=hand.point.clone().sub(first.point).applyQuaternion(drag.mesh.quaternion.clone().invert());
        drag.pair={input,gap,scale:drag.mesh.userData.card.scale,base:drag.mesh.quaternion.clone(),
          angle:Math.hypot(axis.x,axis.y)>.05?Math.atan2(axis.y,axis.x):null};
        drag.mesh.userData.card.scaling=true;dirty=true;
      }
      return;
    }
    const hit=hitTest();
    if(menu.mesh.visible){if(hit)menu.select(hit.uv);else menu.hide();return;}
    if(!hit){menu.show(viewer);return;}
    const {object:mesh,uv,point,distance}=hit,card=mesh.userData.card;
    if(!card.clean&&uv.y>.79&&uv.x>.745){
      const before=capture('卡片缩放'),initial=card.scale;
      resize(card,uv.x > .865 ? .1 : -.1);mesh.scale.setScalar(sizeOf(card));
      if(card.scale!==initial)previous=before;
      dirty=true;return;
    }
    // 记录抓取点和卡片中心的差，按下时卡片不跳到射线正中。
    drag={input,mesh,distance,initial:card.scale,corner:isCorner(uv),before:capture('卡片调整'),
      start:hand?.point.clone(),origin:mesh.position.clone(),
      normal:mesh.getWorldDirection(new T.Vector3()),offset:mesh.position.clone().sub(point),
      local:mesh.worldToLocal(point.clone()),lastTime:performance.now()};
    card.scaling=drag.corner;
    card.selected=true;dirty=true;
  }
  // 浏览器可能同时为一次捏合发送 select 和关节数据，二者只处理一次。
  function jointInput(e){return e.inputSource.hand&&e.frame?.getJointPose;}
  function start(e){if(!jointInput(e))press(e.frame,e.inputSource,null);}
  function end(e){
    if(!hold?.joints&&hold?.input===e.inputSource)hold=null;
    if(!drag?.start&&e.inputSource===drag?.input)release();
  }
  function cancel(){hold=null;release();tracker.clear();viewer=null;menu.hide();surface.stop();}
  function reset(e){
    cancel();
    previous=null; // 旧追踪空间中的绝对坐标不可直接用于新空间。
    // 追踪原点重置时，按运行时提供的变换保留当前摆放；无法恢复时重新布置。
    if(!e.transform){placed=false;return;}
    const transform=meshes[0].matrix.clone().fromArray(e.transform.inverse.matrix);
    origin.applyMatrix4(transform);
    basis.premultiply(rotation.copy(e.transform.inverse.orientation));
    for(const mesh of meshes){
      mesh.position.applyMatrix4(transform);
      mesh.quaternion.premultiply(rotation.copy(e.transform.inverse.orientation));
      mesh.updateMatrixWorld(true);
    }
  }
  function continueDrag(){
    const first=hands.get(drag.input),second=drag.pair&&hands.get(drag.pair.input);
    // 主动松开一只手才转交。追踪中断或两手同时松开时固定卡片，不能把失跟当作交接。
    if(!first||(drag.pair&&!second))return false;
    if(first.down&&(!second||second.down))return true;
    const remaining=first.down?first:second;
    if(!remaining?.down)return false;
    drag.input=remaining.input;drag.pair=null;drag.corner=false;
    drag.start.copy(remaining.point);drag.origin.copy(drag.mesh.position);
    drag.local.set(0,0,0);drag.mesh.userData.card.scaling=false;dirty=true;
    return true;
  }
  function update(frame,pose){
    viewer=pose;
    marker.visible=other.visible=false;
    hands=tracker.sample(frame,space,session.inputSources);
    if(surface.active()){
      surface.update(frame,pose);
      if(!surface.active())return;
      let hover=false;
      for(const input of session.inputSources){
        if(input.hand&&frame.getJointPose&&!hands.has(input))continue;
        if(!setRay(frame,input))continue;
        if(hands.get(input)?.pressed){surface.select(ray);break;}
        const hit=surface.hit(ray);
        if(!hit)continue;
        hover||=surface.cancelHit(hit);
        const cursor=marker.visible?other:marker;
        cursor.position.copy(hit.point);cursor.quaternion.copy(hit.object.quaternion);
        cursor.material.color.set(0x80fff2);cursor.visible=true;
      }
      surface.paint(hover);
      return;
    }
    if(drag?.start&&!continueDrag()){release();return;}
    if(hold){
      const valid=hold.joints?hands.get(hold.input)?.down:
        Array.from(session.inputSources).includes(hold.input)&&setRay(frame,hold.input);
      if(!valid)hold=null;
      else if(performance.now()-hold.since>=1000){hold=null;menu.show(pose);}
    }
    for(const hand of hands.values())if(hand.pressed){
      press(frame,hand.input,hand);
      // 两手同时捏住允许进入缩放，菜单和按钮同帧只接受一个动作。
      if(!drag||drag.pair)break;
    }
    if(ui.state().lock&&!menu.mesh.visible)return;
    if(drag){
      if(!Array.from(session.inputSources).includes(drag.input)||!setRay(frame,drag.input)){release();return;}
      const m=drag.mesh,card=m.userData.card,now=performance.now();
      const dt=Math.min(.05,(now-drag.lastTime)/1000);drag.lastTime=now;
      marker.quaternion.copy(m.quaternion);marker.visible=true;
      if(drag.pair){
        const a=hands.get(drag.input).point,b=hands.get(drag.pair.input).point;
        const next=drag.pair.scale*a.distanceTo(b)/drag.pair.gap;
        resize(card,next-card.scale,true);m.scale.setScalar(sizeOf(card));
        // 两手连线投影到抓取时的卡面，抑制小角度噪声，近乎垂直于面板时保留上次转角。
        const pair=drag.pair;
        direction.subVectors(b,a).applyQuaternion(rotation.copy(pair.base).invert());
        if(pair.angle!==null&&Math.hypot(direction.x,direction.y)>.05){
          const delta=Math.atan2(direction.y,direction.x)-pair.angle;
          const angle=Math.atan2(Math.sin(delta),Math.cos(delta));
          m.quaternion.copy(pair.base);m.rotateZ(Math.abs(angle)<.055?0:angle);
        }
        marker.position.copy(m.position);
      }else if(drag.corner){
        // 把射线投到抓取时的平面，沿初始对角线计算比例。穿过中心时不镜像翻转。
        const denom=drag.normal.dot(ray.ray.direction);
        if(Math.abs(denom)<.08)return;
        const t=direction.subVectors(m.position,ray.ray.origin).dot(drag.normal)/denom;
        if(t<=0||t>12)return;
        ray.ray.at(t,marker.position);
        const ratio=direction.subVectors(m.position,marker.position).dot(drag.offset)/drag.offset.lengthSq();
        resize(card,drag.initial*ratio-card.scale,true);m.scale.setScalar(sizeOf(card));
      }else if(drag.start){
        // 抓住后使用两指中点相对起点的位移，手腕转动不会甩动远处卡片。
        const gain=T.MathUtils.clamp(drag.distance/0.55,1,4);
        direction.subVectors(hands.get(drag.input).point,drag.start).multiplyScalar(gain);
        m.position.copy(drag.origin).add(direction);
        if(direction.lengthSq()>1e-8)m.rotation.y=Math.atan2(head.x-m.position.x,head.z-m.position.z);
        marker.position.copy(drag.local).multiplyScalar(m.scale.x).applyQuaternion(m.quaternion).add(m.position);
      }else{
        const axes=drag.input.gamepad?.axes;
        const dx=axes?.[2]??axes?.[0]??0,dy=axes?.[3]??axes?.[1]??0;
        if(Math.abs(dy)>.24)drag.distance=T.MathUtils.clamp(drag.distance-dy*dt*1.25,.35,6);
        if(Math.abs(dx)>.24){
          card.scaling=true;resize(card,card.scale*Math.expm1(dx*dt),true);m.scale.setScalar(sizeOf(card));
        }
        ray.ray.at(drag.distance,marker.position);
        m.position.copy(marker.position).sub(direction.copy(drag.local).multiplyScalar(m.scale.x).applyQuaternion(m.quaternion));
        m.rotation.y=Math.atan2(head.x-m.position.x,head.z-m.position.z);
      }
      marker.material.color.set(card.scaling?0xffc576:0x80fff2);
    }else{
      const hover=[];let count=0;
      for(const input of session.inputSources){
        if(input.hand&&frame.getJointPose&&!hands.has(input))continue;
        if(!setRay(frame,input))continue;
        const hit=hitTest();
        if(hit){
          const cursor=count===0?marker:other;
          cursor.position.copy(hit.point);cursor.quaternion.copy(hit.object.quaternion);
          const tint=input.handedness==='left'?0x9bbcff:0x80fff2;
          if(menu.mesh.visible){
            hover.push(hit.uv);cursor.material.color.set(tint);cursor.visible=true;
          }else{
            cursor.material.color.set(isCorner(hit.uv)?0xffc576:tint);
            cursor.visible=!hit.object.userData.card.clean;
          }
          if(++count===2)break;
        }
      }
      menu.paint(hover,hands.size);
    }
  }
  function visibility(){if(session.visibilityState!=='visible')cancel();}
  function dispose(){
    if(disposed)return;
    disposed=true;release();renderer.setAnimationLoop(null);
    space?.removeEventListener('reset',reset);
    session.removeEventListener('visibilitychange',visibility);
    session.removeEventListener('selectstart',start);session.removeEventListener('selectend',end);
    tracker.clear();surface.dispose();menu.dispose();models?.dispose();geometry.dispose();marker.geometry.dispose();marker.material.dispose();other.material.dispose();
    for(const mesh of meshes){mesh.material.map.dispose();mesh.material.dispose();}
    renderer.dispose();canvas.remove();
  }
  session.addEventListener('end',dispose,{once:true});
  try{
    await renderer.xr.setSession(session);
    if(disposed)return;
    space=renderer.xr.getReferenceSpace();
    if(!space)throw Error('设备未提供本地空间定位');
    space.addEventListener('reset',reset);
    session.addEventListener('visibilitychange',visibility);
    session.addEventListener('selectstart',start);session.addEventListener('selectend',end);
    renderer.setAnimationLoop((time,frame)=>{
      if(!frame||disposed)return;
      try{
        const pose=frame.getViewerPose(space);
        if(!pose){renderer.clear();cancel();return;}
        if(!placed)place(pose);
        head.copy(pose.transform.position);
        if(session.visibilityState==='visible')update(frame,pose);
        if(refresh(performance.now(),dirty)){
          models?.update();
          for(const m of meshes)if(m.visible)m.material.map.needsUpdate=true;
          dirty=false;
        }
        renderer.render(scene,camera);
      }catch(e){dispose();fail(e);}
    });
  }catch(e){dispose();throw e;}
}
