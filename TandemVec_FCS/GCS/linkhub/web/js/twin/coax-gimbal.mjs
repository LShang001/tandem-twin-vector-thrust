/**
 * @file coax-gimbal.mjs
 * @module LinkHub/数字孪生/共轴万向节
 * @brief 固定吊耳、外环、内转台、红色电机笼和两级轴毂。尺寸按照片近似。
 * @frame 机身显示基 (y_A,−z_A,−x_A)。吊耳用机身坐标，外环和内座以轴交点为原点。
 * @units mm、rad。@ref MOD-002 §0，MOD-005 §2
 */
import * as T from '/twin-assets/three/three.module.js';
import {X,Y,Z,turn,TAU,xAxis,zAxis,at,turned,collar,shapePlate,bore,bolt,lead,rounded} from './airframe-parts.mjs';

export const AXLE=-280.3;
export const HUBS=[-59,-76];
const slate=0x374454,gun=0x26313e,ink=0x151c24,steel=0x94a3b2,chrome=0xcdd4d6;
const ruby=0xad1636,lip=0xd62c42,oxblood=0x72122c,bronze=0xbe8343;

/** @brief 双耳从护筒下端收进一个连续圆弧，孔是贯通的，轴颈一直伸入轴承。 */
export function fixedFork({metal:m,polymer:b,rubber:r}) {
  collar(m,gun,0,-248,0,34.9,5,23,.65,undefined,64);
  collar(m,steel,0,-245.7,0,35.1,1.2,30,.21,undefined,64);
  const shape=new T.Shape();
  shape.moveTo(-15,32.5);shape.lineTo(15,32.5);shape.lineTo(15,27);
  shape.bezierCurveTo(15,21,10,16,9,0);shape.absarc(0,0,9,0,-Math.PI,true);
  shape.bezierCurveTo(-10,16,-15,21,-15,27);shape.closePath();
  bore(shape,0,0,5.55);shape.holes.push(rounded(10.5,12,4.6,0,17.6,new T.Path()));
  for(const s of [-1,1]) {
    const axis=new T.Vector3(s,0,0);
    shapePlate(m,gun,shape,32*s,AXLE,0,5.2,.48,turn(Y,s*Math.PI/2),8);
    collar(m,slate,s*33.5,AXLE,0,7.8,4.5,4.4,.44,xAxis);
    collar(m,steel,s*35.7,AXLE,0,6.15,1.35,3,.18,xAxis);
    collar(r,ink,s*36.4,AXLE,0,5.05,.64,2.8,.14,xAxis);
    bolt(m,[36.5*s,AXLE,0],axis,3.62,chrome);
    for(const z of [-10,10]) bolt(m,[s*34.6,-253.4,z],axis,1.56);
    for(const z of [-6,6]) bolt(m,[s*34.6,AXLE+5.2,z],axis,1.04);
  }
  // 随机身固定的执行器机匣和线缆压接头。
  shapePlate(b,ink,rounded(23,13,2.1),0,-255,-15,13,.4);
  for(const x of [-8,8]) bolt(m,[x,-255,-21.5],new T.Vector3(0,0,-1),1.25);
  for(let j=0;j<3;j++) {
    const x=-20+j*3.2;
    lead(r,ink,1.12,[[x,-231,14],[x-6,-245,17],[x-5,-257,17],[x,-262,12],[x+5,-257,5],[x+7,-248,-6]]);
    r.beam(0x303744,[x-5.7,-246,17],[x-5.5,-255,17],1.68,12);
  }
}

/** @brief 外环的左右耳轴接固定叉，前后轴承接内座。 */
export function outerRing({metal:m}) {
  collar(m,slate,0,0,0,27,9.6,22.4,.72,undefined,72);
  for(const y of [-3.5,3.5]) collar(m,steel,0,y,0,27.15,.63,26.15,.12,undefined,72);
  for(const s of [-1,1]) {
    m.cylinder(steel,s*29.6,0,0,3.8,3.8,12,32,xAxis);
    collar(m,gun,s*27.7,0,0,6.25,2.7,3.75,.26,xAxis);
    collar(m,bronze,s*29.13,0,0,5.46,.52,3.6,.1,xAxis);
    collar(m,gun,0,0,s*25.3,8.1,6.5,3.65,.47,zAxis);
    collar(m,steel,0,0,s*28.6,6.06,1.35,3.5,.18,zAxis);
    collar(m,ink,0,0,s*29.25,5,.62,3.2,.09,zAxis);
    bolt(m,[0,0,29.5*s],new T.Vector3(0,0,s),3.56,chrome);
    for(const x of [-10.2,10.2]) bolt(m,[x,0,s*24.85],new T.Vector3(x/27,0,s*.926).normalize(),1.22);
  }
  for(let i=0;i<8;i++) {
    const a=(i+.5)*TAU/8;bolt(m,at(a,24.65,4.8),Y,1.14);
  }
}

/** @brief 内摆座上端接伺服壳，下面是独立的红色拉杆笼与两段银色散热筒。 */
export function innerDrive({metal:m,rubber:r,polymer:b}) {
  shapePlate(b,ink,rounded(23.4,21.8,4),0,2.8,0,27,.68);
  shapePlate(m,slate,rounded(18.2,12,3),0,3,13.55,1.5,.32);
  for(const s of [-1,1]) {
    m.cylinder(steel,0,0,s*19.5,3.65,3.65,16,32,zAxis);
    collar(m,gun,0,0,s*16.45,6.1,4.2,3.55,.5,zAxis);
    collar(m,bronze,0,0,s*21.6,5.32,1.35,3.2,.14,zAxis);
    for(const z of [-9,9]) bolt(m,[11.7*s,5.4,z],new T.Vector3(s,0,0),1.2);
  }
  collar(m,gun,0,-8,0,18.6,4,4,.51);
  for(const y of [-11.4,-37.4]) {
    collar(m,ruby,0,y,0,19.1,3.2,12.35,.45,undefined,64);
    collar(m,lip,0,y+.94,0,19.19,.48,18,.09,undefined,64);
  }
  for(let i=0;i<4;i++) {
    const a=TAU*(i+.5)/4;
    const [x,,z]=at(a,16.75,0);
    m.cylinder(ruby,x,-24.4,z,1.65,1.65,23.5,20);
    for(const y of [-13.4,-35.4]) collar(m,lip,x,y,z,2.17,1.8,1.22,.19,undefined,20);
    bolt(m,[x,-39,z],new T.Vector3(0,-1,0),1.5,chrome);
    bolt(m,[x,-9.85,z],Y,1.44,steel);
  }
  m.cylinder(oxblood,0,-16,0,8.4,12.8,7,48);
  for(let i=0;i<10;i++) {
    const a=i*TAU/10;
    m.box(0xad5c31,...at(a,10.9,-17.6),2.5,2.7,1.6,turn(Y,a));
  }
  for(const [start,count] of [[-19.5,10],[-39.4,7]]) {
    const profile=[[11.4,-count*1.54],[12.8,-count*1.54]];
    for(let i=count-1;i>=0;i--) {
      const y=-i*1.54;profile.push([13.62,y-1.22],[13.62,y-.52],[12.8,y-.21]);
    }
    profile.push([11.4,0]);turned(m,0xb2b9bf,0,start,0,profile,56);
  }
  m.cylinder(gun,0,-34.8,0,12.1,12.1,33.8,48);
  collar(m,ruby,0,-50.95,0,13.42,2.4,9,.35);
  collar(m,chrome,0,-54.1,0,12.7,4.26,4.7,.72);
  m.cylinder(steel,0,-68,0,5.5,5.5,31,36);
  collar(m,chrome,0,-67.35,0,11.6,5.05,5,.48);
  collar(m,slate,0,-67.3,0,11.67,.87,11,.13);
  turned(m,chrome,0,-80.2,0,[[3.8,-8],[5.4,-7.5],[8.6,-4],[10.6,-.4],[10.45,.8],[4,.8]],48);
  bolt(m,[0,-88.2,0],new T.Vector3(0,-1,0),2.35);
  // 护套两端都接在内座上，避免摆动时线头留在机身坐标。
  for(let j=0;j<3;j++) {
    const z=4+j*2.7;
    lead(r,j===1?0x3f2e28:ink,.88,[[-10,9,z],[-15,6,z],[-17,-2,z],[-18,-14,z],[-20,-26,z],[-17,-33,z],[-11,-34,z]]);
    r.beam(0x23252c,[-18,-15,z],[-19.8,-24,z],1.32,12);
  }
}

/** @brief 径向双耳折叠桨夹，桨根销与夹板随单独的桨轴转动。 */
export function bladeGrip(m) {
  const plate=rounded(30.4,10.2,4.9);
  for(const x of [-10,10]) bore(plate,x,0,1.6);
  for(const s of [-1,1]) {
    shapePlate(m,steel,plate,0,3.48*s,0,1.45,.2,zAxis);
    for(const x of [-10,10]) bolt(m,[x,4.2*s,0],new T.Vector3(0,s,0),1.54);
    m.cylinder(slate,10*s,0,0,1.44,1.44,8.3,16);
  }
  m.cylinder(gun,0,0,0,7.2,7.2,6.5,28);
}

