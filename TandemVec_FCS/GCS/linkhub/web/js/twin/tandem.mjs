/**
 * @file tandem.mjs
 * @module LinkHub/数字孪生/纵列双发实物外观
 * @brief 依据用户视频近景、手持和悬停画面构造单碳管、外置电池及飞控、三脚架和相互正交的摆头。
 * @details 只使用现有执行器展示字段。受遮挡的接线、安装面和尺寸为示意。
 * @frame 存档系 {A} 显示基 (y_A,−z_A,−x_A)。@ref MOD-002 §0，TandemVec_Propulsion.h::computeWrench
 * @units 几何 mm，场景 m，时间 s，执行器角度 deg，电机百分比。
 */
import * as T from '/twin-assets/three/three.module.js';
import {GROUND} from './scenery.mjs';
import {finishes,indicatorGlow} from './airframe-finish.mjs';
import {buildDrive} from './tandem-drive.mjs';
import {Y,Z,TAU,turn,at,mix,buckets,mountParts,bolt,collar,zAxis,lead,rounded,shapePlate} from './airframe-parts.mjs';

const carbon=0x232b34,ink=0x171b22,ash=0x323b46,alloy=0x899bab,white=0xe8ebec,nylon=0xd6dde1;
const red=0xaa1f2c,gold=0xb58b44,turquoise=0x178fa8,orange=0xd58433;
const socket=0xeee7d6;
const lamps=[[-20,-33,0xff2028],[-20,-51,0xffb528],[-20,-57,0x2afa85],[11,-49,0x138cff]];

/** @brief 主梁上的背负电池、织带、控制器及沿管壁走的三芯线。 */
function spine({metal:m,carbon:c,polymer:b,rubber:r,light:l}) {
  c.cylinder(carbon,0,0,0,12.25,12.25,461,44);
  for(const y of [177,117,95,-118,-198]) {
    collar(b,nylon,0,y,0,14.15,3.4,12,.33,undefined,28);
    b.box(white,-13.5,y,2.85,3.8,4.1,4.32);
  }
  shapePlate(b,ink,rounded(19.8,59,3.2),0,109,-15.2,8.7,.42);
  for(let i=0;i<8;i++) m.box(ash,0,98+3.65*i,-20,17.3,1.55,2.1);
  l.box(0x269aff,9.92,98,-14,1.29,2.6,3.2);
  for(const y of [117,95]) {
    b.box(nylon,0,y,-20.36,21.3,3.4,1.26);
    for(const side of [-1,1]) b.box(nylon,side*10.19,y,-13.7,1.28,3.4,13.1);
  }
  shapePlate(b,0xb6c1cb,rounded(34,96,5.2),0,3,-25.8,26.6,1);
  shapePlate(b,ink,rounded(32,88,4),0,4,-39.45,1.3,.3);
  for(const y of [-35,42]) b.box(0x485767,0,y,-40.2,27,1.45,.46);
  for(let i=0;i<9;i++) b.box(nylon,-9+i*2.18,29,-40.2,i%3?.71:1.16,8,.4);
  for(const side of [-1,1]) {
    r.box(ink,side*18.4,0,-13,3.1,16,52);
    r.box(ink,0,0,side<0?-41:13,39.3,16,3.2);
    for(const y of [-6.4,6.4]) {
      r.box(0x866e4e,0,y,side<0?-42.68:14.68,38,.55,.3);
      r.box(0x866e4e,side*20,y,-13,.32,.55,54);
    }
  }
  shapePlate(m,ash,rounded(9,19,1.5),14,0,15.2,2.7,.36);
  for(const y of [-5.8,5.8]) bolt(m,[14,y,16.5],Z,1.22);
  // 电池接头插座、插头、热缩套一直延伸到后侧，不在视线中截断线材。
  for(const side of [-1,1]) {
    const col=side>0?red:ink;
    lead(r,col,1.88,[[5*side,46,-25],[10+side*4,66,-23],[27+side*3,62,-12],[32+side*3.2,43,-7]],27);
    lead(r,col,1.85,[[32+side*3.2,21,-7],[35+side*3.2,8,-4],[28+side*3,-20,0],[12+side*4,-32,12]],26);
    r.cylinder(ink,32+side*3.2,43,-7,2.5,2.8,8,14);
    r.cylinder(ink,32+side*3.2,21,-7,2.8,2.48,8,14);
  }
  shapePlate(b,0xe7a021,rounded(15,15,2.1),32,32,-7,9,.56);
  b.box(0x85501d,32,32,-7,15.5,1.7,9.32);
  for(let i=0;i<3;i++) {
    const x=1.31*i;
    lead(r,[0x402b26,red,orange][i],.67,[[7+x,207,-10],[13+x,176,-4],[8+x,118,10.8],[1+x,78,12.5],
      [-4+x,43,12],[-8+x,19,13],[-11+x,-2,13.1],[-12+x,-18,24],[-11+x,-29,29]],52);
  }
  for(const y of [82,26]) b.box(ink,y===82?3:-5,y,12.6,7.4,4,3.1);
}

/** @brief 两层外露板卡、四点隔振柱、连接器、处理器引脚、贴片阻容和灯窗。 */
function controller({metal:m,carbon:c,polymer:b,board:pcb,rubber:r,light:l}) {
  for(const y of [-24,-92]) {
    collar(b,ink,0,y,0,14.4,9,11.5);
    c.box(carbon,0,y,13,56,6,5.3);
    for(const x of [-23,23]) {
      m.cylinder(alloy,x,y,21.4,2.46,2.46,19,12,zAxis);
      r.cylinder(turquoise,x,y,22.5,3.93,3.93,6.5,18,zAxis);
      for(const z of [18,26]) r.cylinder(ink,x,y,z,4.28,4.28,2,18,zAxis);
      collar(m,gold,x,y,31.7,3.1,.65,1.53,.14,zAxis,20);bolt(m,[x,y,32],Z,1.78);
    }
  }
  shapePlate(pcb,0x163831,rounded(47,69,3),0,-58,17,1.54,.16);
  shapePlate(pcb,0x171f2a,rounded(53,77,4.7),0,-58,30.5,1.66,.17);
  // 保持板面留白，只沿封装外围铺设低对比度铜迹和过孔。
  for(const s of [-1,1]) for(let i=0;i<5;i++) {
    const x=s*(7+i*1.18), y=-48+i*1.13;
    pcb.beam(0x364653,[x,y,31.37],[x,y+6,31.37],.17,5);
    pcb.beam(0x364653,[x,y+6,31.37],[x-s*4,y+10,31.37],.17,5);
    m.cylinder(gold,x-s*4,y+10,31.43,.36,.36,.17,8,zAxis);
    pcb.beam(0x344453,[x,-61+i,31.37],[x,-74-i,31.37],.15,5);
    m.cylinder(gold,x,-74-i,31.43,.34,.34,.17,8,zAxis);
  }
  for(const [x,y,w] of [[-2,-55,14],[-2,-73,10],[13,-60,8],[-4,-38,6]]) {
    const k=Math.floor(w*.76);
    for(let i=0;i<k;i++) for(const s of [-1,1]) {
      const d=(i-(k-1)/2)*1.04;
      m.box(alloy,x+s*w*.52,y+d,32,1.68,.48,.5);m.box(alloy,x+d,y+s*w*.52,32,.48,1.68,.5);
    }
    shapePlate(b,0x252931,rounded(w,w,.68),x,y,32.4,1.86,.19);
    b.box(0x424b54,x,y+1,33.4,w*.63,.58,.15);b.box(0x424b54,x-.6,y-.4,33.4,w*.48,.53,.15);
  }
  for(const [x,y,k] of [[-10,-28,3],[2,-28,4],[14,-28,3],[-11,-86,4],[1,-86,4],[13,-86,3],[15,-39,3]]) {
    const w=k*2.12+2.3;shapePlate(b,socket,rounded(w,5.95,.72),x,y,33.9,5.22,.25);
    b.box(0x695e51,x,y,36.6,w-1.55,3.76,.48);
    for(let i=0;i<k;i++) m.box(gold,x+(i-(k-1)/2)*2.05,y,36.96,.78,2.84,.58);
  }
  for(let j=0;j<11;j++) for(const x of [-14,21]) {
    m.box(alloy,x,-41-3.47*j,31.8,3.34,1.73,.79);
    b.box(j%3?0x9e794d:ash,x,-41-3.47*j,32.1,2,1.77,.66);
  }
  for(let i=0;i<7;i++) {
    const x=-8+i*2.58;pcb.box(0x495152,x,-92,31.52,1.2,4.7,.32);
    m.box(gold,x,-93,32.1,1.08,3.82,.84);
  }
  for(const [x,y,col] of lamps) {
    b.box(white,x,y,32.34,3.55,2.61,1.73);l.box(col,x,y,33.47,2.96,1.9,.85);
  }
  for(let i=0;i<3;i++) {
    const x=i*1.36;
    lead(r,[ink,red,orange][i],.68,[[-12+x,-86,37],[-13+x,-94,43],[-4+x,-109,40],[10+x,-118,23],
      [18.4+x,-134,7],[18.4+x,-157,1],[18.5+x,-172,-3],[13+x,-190,-4],[13+x,-203,-5],[12+x,-217,-9],[7+x,-235,-11]],48);
    lead(r,[0x20704d,0xdab936,0xa52c32][i],.47,[[14+x,-39,37],[27+x,-35,41],[36+x,-14,28],[28+x,12,8],[15+x,14,-5],[9+x,0,-16]],32);
  }
  lead(r,ink,.82,[[-10,-28,37],[-22,-23,42],[-29,-30,37],[-31,-59,26],[-29,-71,20],[-17,-81,18]],25);
  for(const y of [-141,-165]) {
    b.box(ash,18.2,y,y===-141?4.1:-.86,6.9,3.6,4.5);
    bolt(m,[21.6,y,y===-141?4.1:-.86],new T.Vector3(1,0,0),1.09);
  }
  for(const [x,y] of [[-11,-86],[15,-39],[-10,-28]]) b.box(ash,x,y,37.2,6.1,4.26,2.3);
}

/** @brief 三个等分管座和防滑端塞。每条碳管根部连接开缝套，脚底齐平。 */
function tripod({metal:m,carbon:c,polymer:b,rubber:r}) {
  collar(b,nylon,0,-152,0,16.65,39,11.85,1.1);
  for(const y of [-135,-169]) collar(b,white,0,y,0,17,4.55,12,.56);
  for(let j=0;j<3;j++) {
    const a=j*TAU/3,p=at(a,11.6,-140),q=at(a,300,1000*GROUND+5);
    const pt=t=>mix(p,q,t),offset=t=>at(a,t,0);
    c.beam(carbon,p,q,3.36,20);b.beam(nylon,p,pt(.166),6.19,24);
    const slot=t=>pt(t).map((v,i)=>v+offset(4.34)[i]+(i===1?4.51:0));
    r.beam(ink,slot(.062),slot(.151),.58,8);
    b.beam(white,pt(.152),pt(.17),6.49,22);r.beam(ink,pt(.17),pt(.184),3.85,20);
    const plate=new T.Shape();plate.moveTo(12,-148);plate.lineTo(36,-170);plate.lineTo(12,-170);plate.closePath();
    shapePlate(b,nylon,plate,0,0,0,6,.54,turn(Y,a-Math.PI/2));
    bolt(m,at(a+Math.PI/3,16.8,-161),new T.Vector3(...offset(1)).applyAxisAngle(Y,Math.PI/3),1.9);
    r.beam(ink,pt(.979),q,4.12,16);r.add(new T.SphereGeometry(5,18,10),ink,...q);
  }
}

/** @brief 实体与叠影保持相同父子变换。叠影只引用几何，排除透明桨盘。 */
export function createTandem(tint) {
  const root=new T.Group(),paints=finishes(),hull=buckets(paints);
  const drives=[1,-1].map(s=>buildDrive(root,paints,s));
  for(const {base} of drives) root.add(base);
  spine(hull);controller(hull);tripod(hull);mountParts(hull,paints,root,'tandem-frame');
  const ghost=root.clone(true);
  root.add(indicatorGlow(lamps.map(([x,y,color])=>[x,y,34.45,color]),'tandem-indicator-glow'));
  ghost.traverse(o=>{
    if(o.isMesh) {o.visible=!o.material.transparent;o.material=tint;o.renderOrder=4;}
  });
  const moving=drives.flatMap(({pivot,prop,servo})=>[pivot,prop,servo]).map(o=>[o,ghost.getObjectByName(o.name)]);
  ghost.traverse(o=>{if(o.name)o.name+='-estimate';});
  let lastT;
  const angle=x=>Number.isFinite(x)?(x%360)*Math.PI/180:0;
  function animate(act,t,inspection=false,bare=false) {
    const dt=t-lastT;lastT=t;
    for(const {sign,pivot,servo,prop,disk,ratio,wing,nut} of drives) {
      wing.visible=nut.visible=!(inspection && bare);
      // @formula 显示上轴 Rz(−δf)，下轴 Rx(δt)。轴向与输入含义沿用原显示。@ref MOD-002 §0
      const top=sign>0,tilt=top?-angle(act?.upper_deg):angle(act?.lower_deg);
      pivot.rotation[top?'z':'x']=tilt;servo.rotation.z=-tilt*ratio;
      const value=top?act?.front_pct:act?.rear_pct;
      const level=Number.isFinite(value)?T.MathUtils.clamp(value/100,0,1):0;
      const advance=dt>=0 && dt<.5 && (!inspection || level>0);
      prop.rotation.y=advance?(prop.rotation.y+sign*dt*level*31)%TAU:0;
      disk.visible=wing.visible && level>.02;disk.material.opacity=.21*level;
    }
    if(ghost.visible) for(const [part,copy] of moving) copy.quaternion.copy(part.quaternion);
  }
  return {root,ghost,animate};
}
