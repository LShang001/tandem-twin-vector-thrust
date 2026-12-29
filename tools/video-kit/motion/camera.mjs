/**
 * @file camera.mjs @module 技术视频 / Three.js 镜头
 * @brief 按定剪中的局部帧号计算机位及偏轴构图。
 * @details 参数来自《同一内核》R3 的三维镜头。仅控制相机，不推进模型或数据。
 *          使用者提供 Three.js 透视相机、画幅和关键帧。模板不加载任何外部模型。
 * @frame Three.js，+Y 向上，方位零点在 +Z，屏幕锚点从左上量。
 * @units rad、场景单位、像素、帧。@ref Three.js PerspectiveCamera.setViewOffset
 */

// 每项依次为方位、仰角、距离、目标 x/y/z、屏幕 u/v 和镜头滚角。
// ease 指明用平滑曲线的分量，其余分量匀速变化。
export const shots = {
  gear:    {frames:24, a:[-.14,.125,.082,.004,.264,.019,.56,.50,-.21], b:[.63,.125,.117,.004,.264,.019,.56,.50,.06]},
  match:   {frames:48, a:[.49,.32,.272,.004,.284,.012,.50,.49,-.024], b:[-.19,.13,.159,.004,.270,.012,.68,.49,.096], ease:[0,6]},
  reveal:  {frames:24, a:[-.19,.13,.159,.004,.285,.012,.68,.50,.10], b:[-.90,.31,.349,.004,.285,.012,.55,.50,-.15], ease:[2]},
  lower:   {frames:24, a:[1.91,-.19,.20,0,-.283,0,.44,.50,-.24], b:[1.05,.07,.305,0,-.283,0,.44,.50,.12]},
  orbit:   {frames:96, a:[.05,.04,2.22,0,-.063,0,.745,.48,0], b:[1.47,.28,2.12,0,-.063,0,.745,.48,0], ease:[0]},
  board:   {frames:48, a:[.85,.15,.296,.004,.017,.032,.665,.45,.045], b:[-.14,.15,.181,.004,.051,.032,.665,.45,-.195], ease:[2]},
  gimbal:  {frames:48, a:[.065,.16,.337,0,-.298,0,.50,.48,0], b:[.795,-.10,.182,0,-.298,0,.32,.48,-.10], ease:[2,6]},
  spin:    {frames:48, a:[.78,-.17,.276,0,-.326,0,.32,.51,-.10], b:[1.72,-.61,.606,0,-.326,0,.50,.51,.04], ease:[2]},
  compare: {frames:96, a:[.14,.056,2.52,0,-.073,0,.50,.50,0], b:[.91,.246,2.35,0,-.073,0,.50,.50,0]},
  data:    {frames:96, a:[-.83,.22,2.24,0,-.085,0,.743,.48,0], b:[.65,.07,2.14,0,-.085,0,.743,.48,0], ease:[0]},
};

/** @brief 局部帧从 0 开始。延展帧停在端点，便于扫描入场前留底。 */
export function sample(path, frame, frames=path.frames) {
  if(!Number.isInteger(frame) || !Number.isInteger(frames) || frames<1)
    throw new RangeError('帧号应为整数，镜头长度至少一帧');
  const {a,b,ease=[]}=path;
  if(![a,b].every(p=>Array.isArray(p) && p.length===9 && p.every(Number.isFinite) && p[2]>0))
    throw new RangeError('每个端点需要九个有限参数且距离为正');
  // @formula q=i/N，s=q²(3−2q)。R3 在下一段边界到达终值。@ref CORE48.md
  const q=Math.min(1,Math.max(0,frame/frames)),smooth=q*q*(3-2*q);
  const [yaw,pitch,d,x,y,z,u,v,bank]=a.map((value,i)=>value+(b[i]-value)*(ease.includes(i)?smooth:q));
  const r=Math.cos(pitch)*d;
  return {eye:[x+r*Math.sin(yaw),y+d*Math.sin(pitch),z+r*Math.cos(yaw)],target:[x,y,z],u,v,bank};
}

/** @brief 覆盖相机上一次偏轴与滚角，设置透视相机。目标画幅对应主画面，不含上下信息区。 */
export function applyShot(camera,pose,width=1920,height=864) {
  if(![width,height].every(x=>Number.isFinite(x)&&x>0)) throw new RangeError("画幅无效");
  camera.position.set(...pose.eye);
  camera.lookAt(...pose.target);
  camera.rotateZ(pose.bank);
  camera.setViewOffset(width,height,width*(.5-pose.u),height*(.5-pose.v),width,height);
  return camera;
}

