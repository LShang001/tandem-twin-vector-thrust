/** @file scene.js @module LinkHub/空间三维仪表
 * @brief 共用姿态仪与立体轨迹的显示数据和桌面投影。
 * @details 轨迹三轴等比，模型仅表示姿态。最新位置和姿态分别判有效，时间错开过多时只显示位置。
 * @frame 北东下导航系转右手显示系，卡片局部右、上、朝观察者为正 @units 米、度、秒 */
import { drawLander } from '../att3d.js';
const finite=Number.isFinite;
const az=-42*Math.PI/180,el=18*Math.PI/180;
const ca=Math.cos(az),sa=Math.sin(az),ce=Math.cos(el),se=Math.sin(el);
export const spatial=id=>id==='model'||id==='six';
// @formula 卡片局部坐标 = Rx(el) Ry(-90°-az) [E,U,-N]，与原版等轴投影一致。@ref MOD-002 §0.2
export const tilt=[el,-Math.PI/2-az,0];
export const px=.62/640;
export function prepare(card,d){
  const six=card.id==='six';
  const located=!six||d.position.every(finite);
  const complete=[d.roll,d.pitch,d.yaw].every(finite);
  const skew=six&&located&&complete&&d.poseSkew>500;
  const pose=located&&complete&&!skew?{roll:d.roll,pitch:d.pitch,yaw:d.yaw}:null;
  const note=!located?'等待位置':!complete?'等待姿态':skew?'位置与姿态不同步':'';
  const path=six&&located?d.tracks.path:[];
  const [n,e,h]=located&&six?d.position:[0,0,0];
  // 将原点、位置和地面垂足一并纳入视野，固定档位避免每拍放大缩小。
  let reach=Math.max(1,Math.hypot(e,n)),low=Math.min(h,0),high=Math.max(h,0);
  for(const p of path)if(finite(p.h)){
    reach=Math.max(reach,Math.hypot(p.n,p.e));low=Math.min(low,p.h);high=Math.max(high,p.h);
  }
  const extent=Math.max(1,(high-low)*.5+reach*.32,reach*.61);
  if(!card.range||extent>card.range||extent<card.range*.5)card.range=extent*1.13;
  const scale=82/card.range, mid=(low+high)*.5;
  const pos=(N,E,U)=>[E*scale,(U-mid)*scale,-N*scale];
  const center=six?pos(n,e,h):[0,0,0],floor=six?-mid*scale:-79;
  const step=six?2**Math.floor(Math.log2(34/scale)):23;
  const half=six?Math.min(108,Math.max(50,reach*scale)):75;
  const lines=[];
  const segment=(a,b,color)=>lines.push({a,b,color});
  const spacing=six?step*scale:step;
  for(let i=-Math.floor(half/spacing);i<=Math.floor(half/spacing);i++){
    const p=i*spacing,col=i?'#31536a':'#487891';
    segment([p,floor,-half],[p,floor,half],col);segment([-half,floor,p],[half,floor,p],col);
  }
  for(let i=0;i<48;i++){
    const pt=j=>[Math.cos(j*Math.PI/24)*half*.77,floor,Math.sin(j*Math.PI/24)*half*.77];
    segment(pt(i),pt(i+1),'#46999f');
  }
  // 沿用原版 N/E/D 色序。青色标北，橙色标东。
  segment([0,floor,0],[0,floor,-half],'#56f7cb');segment([0,floor,0],[half,floor,0],'#ffbf74');
  const tail=[];
  let prev=null;
  for(const p of path){
    if(!finite(p.h)){prev=null;continue;}
    const v=pos(p.n,p.e,p.h);
    if(prev&&p.t-prev.t<=.55){
      const f=(p.h-low)/Math.max(.01,high-low);
      tail.push({a:prev.v,b:v,color:`hsl(${Math.round(195-151*f)},96%,65%)`});
    }
    prev={v,t:p.t};
  }
  if(six&&located){
    const [x,y,z]=center;
    for(let i=0;i<16;i+=2)segment([x,y+(floor-y)*i/16,z],[x,y+(floor-y)*(i+1)/16,z],'#81d7fd');
    segment([x-5,floor,z],[x+5,floor,z],'#fff6cc');segment([x,floor,z-5],[x,floor,z+5],'#fff6cc');
  }
  return {six,located,pose,note,center,lines,tail,step,body:six?14:52,half,floor};
}

// 平面预览与原工作台共用模型画法；头显内此处留空，让双眼各自渲染实体。
export function preview(c,view,text,line){
  const {center,lines,tail,body,pose,located,six,floor,half}=view;
  function project([e,u,z]){
    const depth=-z*sa+e*ca;
    return [182-z*ca-e*sa,181+depth*se-u*ce,depth*ce+u*se];
  }
  c.save();c.beginPath();c.rect(16,77,337,215);c.clip();
  const halo=c.createRadialGradient(182,181,5,182,181,152);
  halo.addColorStop(0,'#427d9a52');halo.addColorStop(1,'#08142100');c.fillStyle=halo;c.fillRect(16,77,337,215);
  for(const group of [lines,tail])for(const {a,b,color} of group){
    const [x,y]=project(a),[X,Y]=project(b);line(x,y,X,Y,color,group===lines?1.4:4);
  }
  const [nx,ny]=project([0,floor,-half]),[ex,ey]=project([half,floor,0]);
  text('N',nx+12,ny-6,18,'#56f7cb','center');text('E',ex+12,ey,18,'#ffbf74','center');
  const [x,y]=project(center);
  if(pose){
    const model=([n,e,d])=>{const depth=n*sa+e*ca;return [x+body*(n*ca-e*sa),y+body*(depth*se+d*ce),depth*ce-d*se];};
    drawLander(c,pose,model,ca,sa,ce,se,body);
  }else if(six&&located){c.fillStyle='#ffce7a';c.beginPath();c.arc(x,y,7,0,Math.PI*2);c.fill();}
  else text(view.note,180,175,27,'#ffce7a','center');
  c.restore();
}
