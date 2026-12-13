/** @file room.js @module LinkHub/实时空间卡片
 * @brief 在本次会话的本地空间放置独立卡片。 @details 仅首次定位和手动重排时使用头部朝向，移动头部只改变相机。
 * @frame WebXR local 右手系，前方为负 Z @units 米、弧度 */
import * as T from '../xr/vendor/graphics.js';
import {volumes} from './volume.js';
import {spatial} from './scene.js';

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

export async function createRoom(canvas,session,cards,refresh,resize,fail){
  const renderer=new T.WebGLRenderer({canvas,alpha:true,antialias:true});
  renderer.setClearColor(0,0);renderer.xr.enabled=true;renderer.xr.setReferenceSpaceType('local');
  const scene=new T.Scene(),camera=new T.PerspectiveCamera(60,1,.05,30);
  const geometry=new T.PlaneGeometry(width,height), ray=new T.Raycaster();
  const models=cards.some(c=>spatial(c.id))?volumes():null;
  const meshes=cards.map(card=>{
    const map=new T.CanvasTexture(card.canvas);map.colorSpace=T.SRGBColorSpace;
    map.generateMipmaps=false;map.minFilter=T.LinearFilter;
    const mesh=new T.Mesh(geometry,new T.MeshBasicMaterial({map,transparent:true,alphaTest:.05}));
    mesh.userData.card=card;mesh.scale.setScalar(sizeOf(card));
    if(spatial(card.id))models.attach(mesh);
    scene.add(mesh);return mesh;
  });
  const marker=new T.Mesh(new T.CircleGeometry(.009,20),new T.MeshBasicMaterial({color:0x80fff2,depthTest:false,transparent:true}));
  marker.visible=false;marker.renderOrder=10;scene.add(marker);
  let space,placed=false,drag=null,disposed=false,dirty=true;
  const head=new T.Vector3(),direction=new T.Vector3(),rotation=camera.quaternion.clone();
  function place(pose){
    head.copy(pose.transform.position);rotation.copy(pose.transform.orientation);
    direction.copy(forward).applyQuaternion(rotation);direction.y=0;
    if(direction.lengthSq()<.01)direction.copy(forward);
    const yaw=Math.atan2(-direction.x,-direction.z);
    // 每张卡片在本地空间中直接定位，场景不附着到相机。
    for(const mesh of meshes){
      const [x,y,depth]=layout[mesh.userData.card.id];
      mesh.position.set(x,y,-depth).applyAxisAngle(vertical,yaw).add(head);
      mesh.rotation.y=yaw-Math.atan2(x,depth);
      mesh.updateMatrixWorld(true);
    }
    placed=true;
  }
  function setRay(frame,input){
    if(!space||!placed||!input.targetRaySpace)return false;
    const pose=frame.getPose(input.targetRaySpace,space);
    if(!pose)return false;
    ray.ray.origin.copy(pose.transform.position);
    ray.ray.direction.copy(forward).applyQuaternion(rotation.copy(pose.transform.orientation));
    return true;
  }
  function release(){
    if(drag){
      const card=drag.mesh.userData.card;
      card.selected=false;card.scaling=false;
      if(card.scale!==drag.initial)resize(card,0);
    }
    drag=null;dirty=true;marker.visible=false;
  }
  function start(e){
    if(drag||!setRay(e.frame,e.inputSource))return;
    const hit=ray.intersectObjects(meshes,false)[0];
    if(!hit)return;
    const {object:mesh,uv,point,distance}=hit,card=mesh.userData.card;
    if(!card.clean&&uv.y>.79&&uv.x>.745){
      resize(card,uv.x > .865 ? .1 : -.1);mesh.scale.setScalar(sizeOf(card));dirty=true;return;
    }
    // 记录抓取点和卡片中心的差，按下时卡片不跳到射线正中。
    drag={input:e.inputSource,mesh,distance,initial:card.scale,corner:isCorner(uv),
      normal:mesh.getWorldDirection(new T.Vector3()),offset:mesh.position.clone().sub(point),
      local:mesh.worldToLocal(point.clone()),lastTime:performance.now()};
    card.scaling=drag.corner;
    card.selected=true;dirty=true;
  }
  function end(e){if(e.inputSource===drag?.input)release();}
  function reset(e){
    release();
    // 追踪原点重置时，按运行时提供的变换保留当前摆放；无法恢复时重新布置。
    if(!e.transform){placed=false;return;}
    for(const mesh of meshes){
      mesh.position.applyMatrix4(mesh.matrix.fromArray(e.transform.inverse.matrix));
      mesh.quaternion.premultiply(rotation.copy(e.transform.inverse.orientation));
      mesh.updateMatrixWorld(true);
    }
  }
  function update(frame){
    marker.visible=false;
    if(drag){
      if(!Array.from(session.inputSources).includes(drag.input)||!setRay(frame,drag.input)){release();return;}
      const m=drag.mesh,card=m.userData.card,now=performance.now();
      const dt=Math.min(.05,(now-drag.lastTime)/1000);drag.lastTime=now;
      marker.quaternion.copy(m.quaternion);marker.visible=true;
      if(drag.corner){
        // 把射线投到抓取时的平面，沿初始对角线计算比例。穿过中心时不镜像翻转。
        const denom=drag.normal.dot(ray.ray.direction);
        if(Math.abs(denom)<.08)return;
        const t=direction.subVectors(m.position,ray.ray.origin).dot(drag.normal)/denom;
        if(t<=0||t>12)return;
        ray.ray.at(t,marker.position);
        const ratio=direction.subVectors(m.position,marker.position).dot(drag.offset)/drag.offset.lengthSq();
        resize(card,drag.initial*ratio-card.scale,true);m.scale.setScalar(sizeOf(card));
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
      for(const input of session.inputSources){
        if(!setRay(frame,input))continue;
        const hit=ray.intersectObjects(meshes,false)[0];
        if(hit){
          marker.position.copy(hit.point);marker.quaternion.copy(hit.object.quaternion);
          marker.material.color.set(isCorner(hit.uv)?0xffc576:0x80fff2);
          marker.visible=!hit.object.userData.card.clean;break;
        }
      }
    }
  }
  function visibility(){if(session.visibilityState!=='visible')release();}
  function dispose(){
    if(disposed)return;
    disposed=true;release();renderer.setAnimationLoop(null);
    space?.removeEventListener('reset',reset);
    session.removeEventListener('visibilitychange',visibility);
    session.removeEventListener('selectstart',start);session.removeEventListener('selectend',end);
    models?.dispose();geometry.dispose();marker.geometry.dispose();marker.material.dispose();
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
        if(!pose){renderer.clear();release();return;}
        if(!placed)place(pose);
        head.copy(pose.transform.position);
        update(frame);
        if(refresh(performance.now(),dirty)){
          models?.update();
          for(const m of meshes)m.material.map.needsUpdate=true;
          dirty=false;
        }
        renderer.render(scene,camera);
      }catch(e){dispose();fail(e);}
    });
  }catch(e){dispose();throw e;}
}
