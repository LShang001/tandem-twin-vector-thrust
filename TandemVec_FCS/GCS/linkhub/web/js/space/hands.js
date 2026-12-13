/** @file hands.js @module LinkHub/空间手势
 * @brief 识别左右手的拇指、食指捏合与释放。
 * @details 开合使用不同距离，避免临界抖动。丢失关节时解除抓取，重新张手后才允许下一次抓取。
 * @frame WebXR 本地空间 @units 米 */
import {Vector3} from '../xr/vendor/graphics.js';

export function handTracker(){
  const hands=new Map();
  function read(frame,space,input){
    const a=input.hand?.get('thumb-tip'),b=input.hand?.get('index-finger-tip');
    if(!a||!b||!frame.getJointPose)return null;
    const thumb=frame.getJointPose(a,space)?.transform.position;
    const index=frame.getJointPose(b,space)?.transform.position;
    if(!thumb||!index)return null;
    const gap=Math.hypot(thumb.x-index.x,thumb.y-index.y,thumb.z-index.z);
    if(!Number.isFinite(gap)||gap>.25)return null;
    let h=hands.get(input);
    if(!h){
      h={input,down:false,armed:false,point:new Vector3()};hands.set(input,h);
    }
    h.point.set((thumb.x+index.x)/2,(thumb.y+index.y)/2,(thumb.z+index.z)/2);
    const previous=h.down;
    if(gap>=.035){h.armed=true;h.down=false;}
    else if(gap<=.021&&h.armed)h.down=true;
    h.pressed=h.down&&!previous;h.released=!h.down&&previous;
    return h;
  }
  function sample(frame,space,sources){
    const valid=new Set();
    for(const source of sources){
      if(!source.hand)continue;
      const hand=read(frame,space,source);
      if(hand)valid.add(source);
    }
    for(const source of hands.keys())if(!valid.has(source))hands.delete(source);
    return hands;
  }
  return {sample,clear:()=>hands.clear()};
}
