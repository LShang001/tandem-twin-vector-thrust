/** @file surface.js @module LinkHub/空间交互
 * @brief WebXR 水平面放置。只在摆放时订阅命中测试，等待连续稳定的中心视线命中。
 * @details 暂时失去标记只暂停确认。超时、失焦和主动取消均保留原卡片，异步迟到的订阅及时关闭。
 * @frame WebXR local，Y 向上 @units 米、毫秒 */
import * as T from '../xr/vendor/graphics.js';

export function surfacePlacement(session,scene,spaceOf,head,onPlace){
  const enabled=typeof session.requestHitTestSource==='function'&&
    (!session.enabledFeatures||Array.from(session.enabledFeatures).includes('hit-test'));
  let state=enabled?'可用':'无表面检测',job=null,preview=null;
  const canvas=document.createElement('canvas');canvas.width=800;canvas.height=124;
  const ctx=canvas.getContext('2d'),map=new T.CanvasTexture(canvas);map.colorSpace=T.SRGBColorSpace;
  const label=new T.Mesh(new T.PlaneGeometry(.8,.124),new T.MeshBasicMaterial({map,transparent:true,depthTest:false,depthWrite:false}));
  // 空心轮廓保留卡片实际大小，避免叠画两组读数。深色衬边在亮背景上也能看清。
  const outline=document.createElement('canvas');outline.width=640;outline.height=352;
  const pen=outline.getContext('2d');pen.beginPath();pen.roundRect(7,7,626,338,24);
  pen.strokeStyle='#02101b';pen.lineWidth=13;pen.stroke();
  pen.strokeStyle='#75ffe4';pen.lineWidth=6;pen.stroke();
  const border=new T.CanvasTexture(outline);border.colorSpace=T.SRGBColorSpace;
  const dot=new T.Mesh(new T.CircleGeometry(.05,40),new T.MeshBasicMaterial({color:0x75ffe4,transparent:true,opacity:.88,depthTest:false,depthWrite:false,side:T.DoubleSide}));
  label.name='placement-help';dot.name='surface-target';dot.rotation.x=-Math.PI/2;
  label.renderOrder=35;dot.renderOrder=34;label.visible=dot.visible=false;scene.add(label,dot);
  const normal=new T.Vector3(),point=new T.Vector3(),q=label.quaternion.clone();
  function stop(){
    const source=job?.source;job=null;dot.visible=label.visible=false;
    if(preview){scene.remove(preview);preview.material.dispose();preview=null;}
    try{source?.cancel();}catch{/* 会话可能已结束 */}
  }
  async function begin(mesh,contrast){
    if(state!=='可用'||!mesh?.visible)return;
    stop();const task=job={mesh,contrast,until:performance.now()+15000,frames:0,ready:false};
    preview=new T.Mesh(mesh.geometry,new T.MeshBasicMaterial({map:border,transparent:true,depthWrite:false,depthTest:false}));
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
    // 手柄 selectstart 可落在两个渲染帧之间。下一帧仍稳定才采用按下时的预览，失标即丢弃这次确认。
    if(job.confirming){
      job.confirming=false;
      if(job.ready){onPlace(job.mesh,preview);stop();return;}
    }
    preview.visible=job.ready;
    if(job.ready){
      job.seen=true;
      preview.position.copy(dot.position);preview.position.y+=preview.geometry.parameters.height*preview.scale.y/2+.025;
      preview.rotation.y=Math.atan2(head.x-dot.position.x,head.z-dot.position.z);
    }
    label.visible=true;label.quaternion.copy(viewer.transform.orientation);
    label.position.set(0,-.57,-1.05).applyQuaternion(label.quaternion).add(head);
    label.updateMatrixWorld(true);
  }
  function hit(ray){if(label.visible)return ray.intersectObject(label,false)[0];}
  function cancelHit(hit){return hit?.uv.x>=.75;}
  function paint(hover){
    if(!job)return;
    const line=job.failed?'检测不可用 · 已保留原位置':job.ready?'捏合或按扳机，确认放置':job.seen?'标记丢失 · 请重新对准桌面':'看向水平桌面，等待标记稳定';
    const seconds=Math.ceil((job.until-performance.now())/1000);
    const key=[line,hover,seconds].join('|');if(job.key===key)return;job.key=key;
    ctx.clearRect(0,0,800,124);ctx.fillStyle=job.contrast?'#020910':'#081d2df5';ctx.beginPath();ctx.roundRect(1,1,798,122,22);ctx.fill();
    ctx.textAlign='left';ctx.fillStyle=job.ready?'#85ffdf':'#ffcb81';ctx.font='bold 33px sans-serif';
    ctx.fillText(job.mesh.userData.card.label+'  /  桌面放置',24,46,435);
    ctx.font='28px sans-serif';ctx.fillText(seconds+' 秒',492,45);
    ctx.fillStyle='white';ctx.font='31px sans-serif';ctx.fillText(line,24,97,554);
    ctx.beginPath();ctx.roundRect(601,12,186,100,16);ctx.fillStyle=hover?'#ffcf87':'#412d1d';ctx.fill();
    ctx.strokeStyle=hover?'white':'#ffcf87';ctx.lineWidth=3;ctx.stroke();
    ctx.fillStyle=hover?'#211806':'#fff3da';ctx.textAlign='center';ctx.font='bold 32px sans-serif';
    ctx.fillText(job.failed?'关闭':'取消放置',694,73);map.needsUpdate=true;
  }
  function select(ray){
    if(!job)return;
    const target=hit(ray);
    if(job.failed||cancelHit(target)){stop();return;}
    // 提示条留作取消的容错区。标记暂时丢失时不提交旧位置，也不退出放置。
    if(target||!job.ready||performance.now()>job.until)return;
    job.confirming=true;
  }
  function dispose(){stop();for(const m of [label,dot]){m.geometry.dispose();m.material.dispose();}map.dispose();border.dispose();}
  return {begin,stop,update,hit,cancelHit,paint,select,dispose,active:()=>!!job,state:()=>state};
}
