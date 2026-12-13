/** @file surface.js @module LinkHub/空间交互
 * @brief WebXR 水平面放置。只在摆放时订阅命中测试，等待连续稳定的中心视线命中。
 * @details 超时、失焦和主动取消均保留原卡片，异步迟到的订阅及时关闭。
 * @frame WebXR local，Y 向上 @units 米、毫秒 */
import * as T from '../xr/vendor/graphics.js';

export function surfacePlacement(session,scene,spaceOf,head,onPlace){
  const enabled=typeof session.requestHitTestSource==='function'&&
    (!session.enabledFeatures||Array.from(session.enabledFeatures).includes('hit-test'));
  let state=enabled?'可用':'无表面检测',job=null,preview=null;
  const canvas=document.createElement('canvas');canvas.width=800;canvas.height=144;
  const ctx=canvas.getContext('2d'),map=new T.CanvasTexture(canvas);map.colorSpace=T.SRGBColorSpace;
  const label=new T.Mesh(new T.PlaneGeometry(.68,.1224),new T.MeshBasicMaterial({map,transparent:true,depthTest:false,depthWrite:false}));
  const dot=new T.Mesh(new T.CircleGeometry(.05,40),new T.MeshBasicMaterial({color:0x75ffe4,transparent:true,opacity:.88,depthTest:false,depthWrite:false,side:T.DoubleSide}));
  label.name='placement-help';dot.name='surface-target';dot.rotation.x=-Math.PI/2;
  label.renderOrder=35;dot.renderOrder=34;label.visible=dot.visible=false;scene.add(label,dot);
  const normal=new T.Vector3(),point=new T.Vector3(),q=label.quaternion.clone();
  function stop(){
    const source=job?.source;job=null;dot.visible=label.visible=false;
    if(preview){scene.remove(preview);preview.material.dispose();preview=null;}
    try{source?.cancel();}catch{/* 会话可能已结束 */}
  }
  async function begin(mesh){
    if(state!=='可用'||!mesh?.visible)return;
    stop();const task=job={mesh,until:performance.now()+15000,frames:0,ready:false};
    preview=new T.Mesh(mesh.geometry,new T.MeshBasicMaterial({map:mesh.material.map,transparent:true,opacity:.68,depthWrite:false,depthTest:false}));
    preview.name='surface-preview';preview.visible=false;preview.renderOrder=33;preview.scale.copy(mesh.scale);scene.add(preview);
    try{
      const space=await session.requestReferenceSpace('viewer');if(job!==task)return;
      const source=await session.requestHitTestSource({space});
      if(job!==task){source.cancel();return;}
      task.source=source;
    }catch{if(job===task){task.failed=true;task.until=performance.now()+3000;state='表面检测受限';}}
  }
  function update(frame,viewer){
    if(!job)return;
    if(performance.now()>job.until){stop();return;}
    let found=false;
    if(job.source)try{
      for(const hit of frame.getHitTestResults(job.source)){
        const pose=hit.getPose(spaceOf());if(!pose)continue;
        point.copy(pose.transform.position);normal.set(0,1,0).applyQuaternion(q.copy(pose.transform.orientation));
        const d=point.distanceTo(head);
        if(!(normal.y>.94&&d>.4&&d<4&&point.y<head.y+.15))continue;
        if(!job.frames||point.distanceTo(dot.position)>.055){dot.position.copy(point);job.frames=0;}
        else dot.position.lerp(point,.32);
        job.frames++;found=true;break;
      }
    }catch{
      job.failed=true;job.until=performance.now()+3000;
      try{job.source.cancel();}catch{/* 运行时可能已关闭请求 */}
      job.source=null;
    }
    if(!found)job.frames=0;
    job.ready=job.frames>=4;dot.visible=found;dot.material.color.set(job.ready?0x75ffe4:0xffc576);
    preview.visible=job.ready;
    if(job.ready){
      preview.position.copy(dot.position);preview.position.y+=preview.geometry.parameters.height*preview.scale.y/2+.025;
      preview.rotation.y=Math.atan2(head.x-dot.position.x,head.z-dot.position.z);
    }
    label.visible=true;label.quaternion.copy(viewer.transform.orientation);
    label.position.set(0,.22,-1.05).applyQuaternion(label.quaternion).add(head);
    const line=job.failed?'检测不可用 · 已保留原位置':job.ready?'捏合确认 · 卡片将竖立在标记上方':'看向桌面并停稳 · 无标记时捏合取消';
    if(job.line===line)return;job.line=line;
    ctx.clearRect(0,0,800,144);ctx.fillStyle='#081d2df5';ctx.beginPath();ctx.roundRect(1,1,798,142,22);ctx.fill();
    ctx.textAlign='center';ctx.fillStyle='#85ffdf';ctx.font='bold 36px sans-serif';ctx.fillText(job.mesh.userData.card.label+'  /  桌面放置',400,52);
    ctx.fillStyle='white';ctx.font='32px sans-serif';ctx.fillText(line,400,109);map.needsUpdate=true;
  }
  function confirm(){
    if(!job)return;
    if(job.ready)onPlace(job.mesh,preview);
    stop();
  }
  function dispose(){stop();for(const m of [label,dot]){m.geometry.dispose();m.material.dispose();}map.dispose();}
  return {begin,stop,update,confirm,dispose,active:()=>!!job,state:()=>state};
}
