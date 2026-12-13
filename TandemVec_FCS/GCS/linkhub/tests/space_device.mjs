/** @file space_device.mjs @module LinkHub/空间卡片测试
 * @brief 仅在隔离测试浏览器注入虚拟头显和右手柄。
 * @details 通过设备姿态驱动真实投影和射线，不直接移动应用卡片。
 * @frame 本地空间 @units 米、弧度 */
import { XRDevice,metaQuest3 } from 'iwer';
const device=new XRDevice({...metaQuest3},{stereoEnabled:true});
device.installRuntime({forceInstall:true});
device.controllers.left.connected=false;
const right=device.controllers.right;
const origin={x:device.position.x,y:device.position.y,z:device.position.z};
window.head=(x,yaw)=>{
  device.position.set(origin.x+x,origin.y,origin.z);
  device.quaternion.set(0,Math.sin(yaw/2),0,Math.cos(yaw/2));
};
window.point=(x,y,z=-.2)=>{
  right.position.set(origin.x+x,origin.y+y,origin.z+z);
  right.quaternion.set(0,0,0,1);
};
window.point(0,0);
window.trigger=v=>right.updateButtonValue('trigger',v);
// 由虚拟设备生成真实 XRHand 和关节姿态，测试不触碰产品手势状态。
window.useHands=()=>{device.primaryInputMode='hand';};
window.handPoint=(side,x,y,z=-.28)=>{
  const hand=device.hands[side];
  hand.quaternion.set(0,0,0,1);hand.position.set(origin.x+x,origin.y+y,origin.z+z);
};
window.pinch=(side,value)=>device.hands[side].updatePinchValue(value);
window.track=(side,connected)=>{device.hands[side].connected=connected;};
const test=window.xrTest={frames:0,views:[]};
const start=navigator.xr.requestSession.bind(navigator.xr);
navigator.xr.requestSession=async(mode,options)=>{
  test.requested=options.optionalFeatures;
  const session=window.testSession=await start(mode,options);
  const ref=await session.requestReferenceSpace('local');test.mode=mode;
  function read(_,frame){
    const layer=session.renderState.baseLayer,pose=frame.getViewerPose(ref);
    if(pose&&layer){
      test.hands=Array.from(session.inputSources).filter(s=>s.hand).map(s=>{
        const a=frame.getJointPose(s.hand.get('thumb-tip'),ref)?.transform.position;
        const b=frame.getJointPose(s.hand.get('index-finger-tip'),ref)?.transform.position;
        return [s.handedness,a&&b?Math.hypot(a.x-b.x,a.y-b.y,a.z-b.z):null];
      });
      test.frames++;
      test.views=pose.views.map(v=>{
        const p=layer.getViewport(v);
        return {eye:v.eye,x:p.x/layer.framebufferWidth,w:p.width/layer.framebufferWidth};
      });
    }
    session.requestAnimationFrame(read);
  }
  session.requestAnimationFrame(read);return session;
};
