/**
 * @file tandem-drive.mjs
 * @module LinkHub/数字孪生/纵列双发动力段
 * @brief 参考 TG-2026-08-09-080458474 的单台近景与整机画面，构造正交安装的两套摆头。
 * @details 齿数、传动比、散热孔和背侧安装仅用于演示。旋翼相位、舵机转角均非实测。
 * @frame 按上端局部 +Y 向外、+Z 朝齿轮面绘制，下端整套换向至显示 +X 面。@ref MOD-002 §0
 * @units 局部 mm、rad，装配到机身用 m。
 */
import * as T from '/twin-assets/three/three.module.js';
import {Y,Z,TAU,turn,zAxis,at,buckets,mountParts,collar,bolt,turned,bore,rounded,shapePlate,lead,bladePair} from './airframe-parts.mjs';
import {batch} from './scenery.mjs';

const white=0xe6e9e9,ceramic=0xc2cbd0,ink=0x17212b,dark=0x303846,blue=0x1361aa,azure=0x268ccd;
const steel=0x96a6b0,silver=0xdce2e4;
const driven=32,driver=24,pitch=1.2,phi=-1.075;
const spacing=(driven+driver)*pitch/2;
const cx=spacing*Math.cos(phi),cy=spacing*Math.sin(phi);
const downward=turn(Y,Math.PI/2).multiply(turn(Z,Math.PI));
export const TILT_Y=.275, PROP_Y=.053, RADIUS=139;

/** @brief 节圆两侧用折线收尖。末级齿轮上缘削平，留出电机压板摆动空间。
 * @formula 参照外啮合节圆关系，中心距 a=m(z1+z2)/2，演示从动角 θ2=−θ1 z1/z2。
 * @ref TG-2026-08-09-080458474 开头动力段特写，齿廓未做加工校核。 */
function gear(teeth,sector=false) {
  const shape=new T.Shape(),r=pitch*teeth/2,da=TAU/teeth;
  const phase=sector?phi:phi+Math.PI+da/2;
  const edge=(i,h)=>{
    const a=phase+da*i;shape.lineTo((r+h)*Math.cos(a),(r+h)*Math.sin(a));
  };
  const first=sector?-13:0,last=sector?7:teeth-1;
  const a=phase+(first-.5)*da;shape.moveTo((r-1.33)*Math.cos(a),(r-1.33)*Math.sin(a));
  for(let i=first;i<=last;i++) {
    edge(i-.355,-1.33);edge(i-.295,-1.07);edge(i-.231,.02);edge(i-.132,1.06);
    edge(i+.132,1.06);edge(i+.231,.02);edge(i+.295,-1.07);edge(i+.355,-1.33);
  }
  if(sector) {
    shape.quadraticCurveTo(17.2,10.9,11.5,11.1);shape.lineTo(-9.2,11.1);
    shape.quadraticCurveTo(-16,11,-16.85,6.4);
  }
  shape.closePath();bore(shape,0,0,sector?4.6:4.4);
  if(!sector) for(let i=0;i<4;i++) bore(shape,7.35*Math.cos(i*TAU/4),7.35*Math.sin(i*TAU/4),1.04);
  return shape;
}

/** @brief 固定叉、铝合金舵机、管套和相线插头。 */
function fork({metal:m,polymer:b,rubber:r}) {
  collar(b,ceramic,0,-47,0,15.75,22,11.4,1.05);
  for(const s of [-1,1]) {
    const cheek=rounded(21,51,6,0,-17);bore(cheek,0,0,4.55);
    shapePlate(b,ceramic,cheek,0,0,s*12.7,4.5,.52);
    collar(m,steel,0,0,s*15,6.5,2.25,3.98,.29,zAxis);
    for(const h of [-39,-50]) bolt(m,[-6.8,h,s*14.28],new T.Vector3(0,0,s),1.95);
  }
  shapePlate(b,ink,rounded(15.5,31,2),cx,cy-4.2,1.2,25,.42);
  shapePlate(m,0x784074,rounded(15.8,20,1),cx,cy-4,1.2,21,.34);
  shapePlate(b,ceramic,rounded(32,4.1,1.2),8,cy-17,1,25,.35);
  shapePlate(b,dark,rounded(16,27.7,2),cx,cy-4.2,13.75,2.6,.25);
  m.cylinder(steel,cx,cy,16.4,3.2,3.2,6,28,zAxis);
  for(const x of [cx-5,cx+5]) bolt(m,[x,cy-15,15.1],Z,1.05);
  for(let i=0;i<3;i++) {
    const col=[0x9f2529,0x235494,ink][i],z=(i-1)*3.2;
    lead(r,col,1.24,[[-7,6,z],[-14,-1,z],[-17.5,-20,z],[-18,-43,z],[-16,-60,z],[-11,-77,z]]);
    r.beam(ink,[-17.9,-38,z],[-17.65,-51,z],1.85,12);
  }
  lead(r,0x49302b,1.7,[[cx,-40,-10],[cx+1,-49,-13],[11,-57,-13],[7,-71,-10]]);
}

/** @brief 开孔压板、减振垫和电机壳。通风窗用展开圆筒上的长槽构成。 */
function head({metal:m,polymer:b,rubber:r}) {
  m.cylinder(steel,0,0,0,4,4,40,32,zAxis);
  m.cylinder(dark,0,0,0,8.85,8.85,20,36,zAxis);
  bolt(m,[0,0,-19.9],new T.Vector3(0,0,-1),3.1);
  shapePlate(b,white,gear(driven,true),0,0,19.45,5.6,.12,undefined,6);
  collar(m,steel,0,0,18.15,4.43,3.3,2.6,.24,zAxis);
  m.cylinder(ink,0,0,20,2.74,2.74,.53,12,zAxis);
  shapePlate(b,ceramic,rounded(18,11,2),0,8,0,18,.48);
  const plate=rounded(35,31,5);
  for(const x of [-13,13]) for(const z of [-11,11]) {
    bore(plate,x,z,1.6);r.cylinder(ink,x,17,z,3.3,3.4,2.32,20);
    m.cylinder(steel,x,14.05,z,1.3,1.3,10,14);bolt(m,[x,18,z],Y,2.1,silver);
  }
  shapePlate(b,ceramic,plate,0,14.55,0,3.25,.38,zAxis);
  shapePlate(m,ink,rounded(32,28,4),0,17.95,0,1.64,.26,zAxis);
  m.cylinder(ink,0,22,0,12.5,12.5,6.9,48);
  const n=24,rim=14.35,w=TAU*rim/n;
  const band=rounded(w,6.65,.08);band.holes.push(rounded(2.13,4.96,1.03,0,0,new T.Path()));
  const slot=new T.ExtrudeGeometry(band,{depth:1.15,bevelThickness:.1,bevelSize:.09,bevelSegments:1,curveSegments:3});
  const p=slot.attributes.position;
  for(let i=0;i<p.count;i++) {
    const a=p.getX(i)/rim,d=rim+p.getZ(i)-1.15;
    p.setXYZ(i,Math.sin(a)*d,p.getY(i),Math.cos(a)*d);
  }
  slot.computeVertexNormals();
  for(let i=0;i<n;i++) {
    const a=i*TAU/n;m.add(slot,blue,0,22.35,0,[1,1,1],turn(Y,a));
    m.box(0xa26230,...at(a,12.59,22.45),1.1,3.92,.42,turn(Y,a));
  }
  collar(m,azure,0,19.16,0,14.5,.88,10,.17,undefined,48);
  collar(m,ink,0,25.92,0,14.21,.7,11,.13,undefined,48);
}

/** @brief 与桨同步的蓝白钟罩、开敞散热辐条、轴帽。 */
function bell({metal:m,polymer:b}) {
  collar(b,0xecefee,0,-18.3,0,14.56,16.9,12,.38,undefined,64);
  // 白色包膜上的方向标与分段识别纹。短条沿外筒切线排列，随钟罩旋转。
  for(const offset of [0,Math.PI]) {
    const mark=(a,y,w,h,color)=>b.box(color,...at(a+offset,14.59,y),w,h,.16,turn(Y,a+offset));
    for(let i=0;i<3;i++) mark(-.45+i*.114,-17.1,1.03,4.65-i*1.24,i?blue:ink);
    for(let i=0;i<9;i++) mark(-.08+i*.078,-16.34,1.18,.82,dark);
    for(let i=0;i<6;i++) mark(-.08+i*.078,-18.05,1.18,.45,dark);
    for(let i=0;i<16;i++) mark(-.465+i*.067,-21.74,i%3?.39:.6,1.73,ink);
  }
  m.cylinder(ink,0,-18.24,0,12.3,12.3,15.52,40);
  // 绕组顶面藏在辐条后，透过弧形窗口可见。
  for(let i=0;i<12;i++) {
    const a=i*TAU/12;
    const q=turn(Y,a).multiply(zAxis);
    m.add(new T.TorusGeometry(1.62,.47,6,15),0xbb6c39,...at(a,9.38,-10.37),[1,1.39,1],q);
    m.box(dark,...at(a,9.38,-10.22),1.82,.53,3.28,turn(Y,a));
  }
  collar(m,blue,0,-8.6,0,14.53,3.08,11.95,.35,undefined,56);
  for(let i=0;i<6;i++) {
    const a=i*TAU/6;
    m.box(blue,...at(a,9.5,-7.23),3.6,2.75,9.6,turn(Y,a));
    m.box(blue,...at(a,7.73,-5.75),3.3,2,3.7,turn(Y,a));
    m.cylinder(silver,...at(a,12.75,-5.8),.73,1.09,.92,12);
  }
  m.cylinder(blue,0,-6,0,6.6,7.7,7,44);
  collar(m,azure,0,-3.6,0,7.4,1.45,3,.21);
  collar(m,steel,0,-2.98,0,5.26,1.34,2.57,.16);
  m.cylinder(blue,0,6.64,0,2.21,2.45,18.32,32);
  // 独立导出检视轴。以螺旋中心线扫掠窄圆截面，牙距为外观近似。
  const helix=[];
  for(let i=0;i<=120;i++) {
    const t=i/120;helix.push(new T.Vector3(...at(TAU*12*t,2.25,4.41+10.98*t)));
  }
  m.add(new T.TubeGeometry(new T.CatmullRomCurve3(helix),240,.21,5,false),0x287ebe);
}

function cap(m) {
  collar(m,blue,0,4.32,0,7,2.16,2,.36);
  turned(m,blue,0,5.23,0,[[1.6,0],[5.4,0],[5.42,2.5],[4.97,7],[3.92,12],[2.8,15.2],[1.2,16],[.12,16.24]],44);
  m.cylinder(ink,0,21.43,0,.34,.36,.17,12);
  m.cylinder(ink,0,15.8,0,1.3,1.3,8.83,16,zAxis);
}

export function buildDrive(root,paints,sign) {
  const side=sign>0?'upper':'lower';
  const pivot=new T.Group(),base=new T.Group(),servo=new T.Group();
  base.name=`tandem-${side}-fork`;pivot.name=`tandem-${side}-gimbal`;servo.name=`tandem-${side}-pinion`;
  pivot.position.y=base.position.y=sign*TILT_Y;
  if(sign<0) base.quaternion.copy(downward);
  const frame=buckets(paints),carrier=buckets(paints),pinion=buckets(paints);
  fork(frame);head(carrier);
  mountParts(frame,paints,base,base.name);
  shapePlate(pinion.polymer,white,gear(driver),0,0,0,5.35,.12,undefined,6);
  collar(pinion.metal,steel,0,0,1.14,4.19,1.05,1.5,.2,zAxis);
  bolt(pinion.metal,[0,0,1.64],Z,1.65);
  mountParts(pinion,paints,servo,servo.name);servo.position.set(cx*.001,cy*.001,.01945);base.add(servo);
  const prop=new T.Group(),bellParts=buckets(paints),swing=new T.Group(),spindle=new T.Group();
  prop.position.y=sign*PROP_Y;prop.name=`tandem-${side}-rotor`;
  swing.name=`tandem-${side}-carrier`;spindle.name=`tandem-${side}-bell`;
  if(sign<0) {swing.quaternion.copy(downward);spindle.quaternion.copy(downward);}
  mountParts(carrier,paints,swing,swing.name);
  bell(bellParts);mountParts(bellParts,paints,spindle,spindle.name);
  const blades=batch();blades.add(bladePair(sign,RADIUS,2.8,10.65),0x222932);
  blades.cylinder(ink,0,0,0,6.4,6.4,6.9,30);
  const wing=blades.mesh(paints.carbon);wing.scale.setScalar(.001);wing.castShadow=true;wing.name=prop.name+'-blades';
  const stock=batch();cap(stock);const nut=stock.mesh(paints.metal);
  nut.name=prop.name+'-cap';nut.castShadow=true;nut.scale.setScalar(.001);spindle.add(nut);
  prop.add(wing,spindle);pivot.add(prop,swing);
  const disk=new T.Mesh(new T.RingGeometry(.009,RADIUS*.001,64),new T.MeshBasicMaterial({
    color:0x455565,transparent:true,depthWrite:false,side:T.DoubleSide}));
  disk.rotation.x=-Math.PI/2;disk.position.y=prop.position.y;disk.visible=false;pivot.add(disk);
  root.add(pivot);
  return {pivot,prop,base,disk,servo,wing,nut,sign,ratio:driven/driver};
}
