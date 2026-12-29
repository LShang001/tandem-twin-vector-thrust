/**
 * @file coax-avionics.mjs
 * @module LinkHub/数字孪生/共轴双桨外观
 * @brief 参照实物照片绘制 Orange Pi、飞控板、侧置 GNSS、支架和信号线束。
 * @details 所有几何直接写入机身共享材质批次。板面图案、线色与灯色只说明外观，
 *          不表示真实引脚、接线关系、设备状态或可用于制造的尺寸。
 * @frame 存档系 {A} 的机身局部显示空间，正面朝 +Z，向上为 +Y。@ref MOD-002 §0
 * @units 毫米，局部旋转使用弧度。统一缩放由整机装配执行。
 */
import * as THREE from '/twin-assets/three/three.module.js';

const PI = Math.PI;
const towardViewer = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1,0,0),PI/2);
const rotateFace = angle => new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0,0,1),angle);
const dark = 0x191e28, socket = 0x303846, ink = 0x0f1219, ivory = 0xeee7cf;
const steel = 0xd4d9d9, nickel = 0x929ba7, gold = 0xd6a24b, solder = 0xbfc5be;
const red = 0xc82022, yellow = 0xf5bf29, orange = 0xe96523, brown = 0x602f24;
const faceBlue = 28.8, faceBlack = 34.8;

/** @brief 带圆角的薄板和芯片封装，水平托板将厚度方向转到显示基的竖向。 */
function slab(batch, color, x,y,z, width,height,depth, radius, horizontal=false) {
  const a = width/2, b = height/2, r = radius;
  const path = new THREE.Shape();
  path.moveTo(-a+r,-b);
  path.lineTo(a-r,-b); path.quadraticCurveTo(a,-b,a,-b+r);
  path.lineTo(a,b-r); path.quadraticCurveTo(a,b,a-r,b);
  path.lineTo(-a+r,b); path.quadraticCurveTo(-a,b,-a,b-r);
  path.lineTo(-a,-b+r); path.quadraticCurveTo(-a,-b,-a+r,-b);
  const geometry = new THREE.ExtrudeGeometry(path,{depth,bevelEnabled:false,curveSegments:3});
  if (horizontal) batch.add(geometry,color,x,y+depth/2,z,[1,1,1],towardViewer);
  else batch.add(geometry,color,x,y,z-depth/2);
  geometry.dispose();
}

/** @brief 夹圈沿原碳柱外壁环抱，中心留空。前横梁只抵达柱体前切面。 */
function mount(b, y, xPin, face) {
  const back = 24.15;
  const railDepth = 2.6;
  const spacer = face-1.6-back-railDepth;
  const loop = [[3,-3.2],[4.36,-3.2],[4.86,-2.7],[4.86,2.7],[4.36,3.2],[3,3.2],[3,-3.2]];
  const collar = new THREE.LatheGeometry(loop.map(([r,h])=>new THREE.Vector2(r,h)),16);
  b.carbon.box(0x282e38,0,y,back+railDepth/2,73,5.6,railDepth);
  for (const sign of [-1,1]) {
    b.polymer.add(collar,dark,sign*35,y,21);
    b.polymer.box(socket,sign*35,y,25.3,7.2,6.4,2.4);
    const x = sign*xPin;
    b.metal.cylinder(nickel,x,y,back+railDepth+spacer/2,2.6,2.6,spacer,6,towardViewer);
    b.metal.cylinder(xPin<25?0xb97543:gold,x,y,face+.11,3.02,3.02,.24,16,towardViewer);
    b.rubber.cylinder(ink,x,y,face+.31,2.35,2.35,.2,16,towardViewer);
    b.metal.cylinder(steel,x,y,face+.68,1.76,2.04,.93,12,towardViewer);
    b.rubber.cylinder(0x25232c,x,y,face+1.16,.92,.92,.05,6,towardViewer);
    if (xPin < 25) {
      b.rubber.cylinder(0x33759b,x,y,face-2.7,3.26,3.26,2.25,12,towardViewer);
      b.polymer.box(ink,sign*25,y,26.7,4,5.7,1);
      b.metal.cylinder(nickel,sign*25,y,27.5,1.4,1.6,.75,8,towardViewer);
    }
  }
  collar.dispose();
}

/** @brief 平面丝印和折线走线。铜箔采用低对比色，避免缩小后淹没器件。 */
function track(batch, color, face, width, points) {
  for(let i=1;i<points.length;i++) {
    const [x0,y0]=points[i-1], [x1,y1]=points[i];
    const dx=x1-x0, dy=y1-y0;
    batch.box(color,(x0+x1)/2,(y0+y1)/2,face+.037,Math.hypot(dx,dy)+width*.36,width,.10,
      rotateFace(Math.atan2(dy,dx)));
  }
}

/** @brief 芯片边沿排列镀锡引脚，外侧露出焊脚。 */
function chip(b,x,y,z,w,h,pins,quad=false) {
  slab(b.polymer,ink,x,y,z+.87,w,h,1.83,.4);
  for (const sign of [-1,1]) {
    for (let j=0;j<pins;j++) {
      const u=(j+.5)/pins-.5;
      b.metal.box(solder,x+sign*(w/2+.43),y+u*(h-1),z+.36,1.15,.38,.76);
      if (quad) b.metal.box(solder,x+u*(w-1),y+sign*(h/2+.43),z+.36,.38,1.15,.76);
    }
  }
  b.polymer.cylinder(0x656c75,x-w/2+1,y+h/2-1,z+1.81,.36,.36,.055,8,towardViewer);
  for(const [dy,length] of [[.75,.54],[-.14,.40],[-1.03,.46]]) {
    b.polymer.box(0x454b53,x-.06*w,y+dy,z+1.81,w*length,.31,.055);
  }
}

/** @brief 小型贴片阵列，两端锡帽和陶瓷/黑色封装分色。 */
function passives(b,x,y,z,count,dx,dy) {
  for (let i=0;i<count;i++) {
    const u=x+i*dx, v=y+i*dy;
    b.metal.box(solder,u,v,z+.30,dx?1.05:2.36,dx?2.36:1.05,.64);
    b.polymer.box(i%3===0?0xb59167:0x292933,u,v,z+.55,dx?1.1:1.43,dx?1.43:1.1,.54);
  }
}

/** @brief 板边浅色排插。侧壁、插芯、压扣和金色触点通过色差保留轮廓。 */
function header(b,x,y,z,width,pins,vertical=false) {
  const orient = vertical ? rotateFace(PI/2) : undefined;
  const part = (batch,color,u,v,d,w,h,l) => batch.box(color,x+(vertical?-v:u),y+(vertical?u:v),z+d,w,h,l,orient);
  part(b.polymer,ivory,0,0,1.41,width,5.7,2.86);
  part(b.polymer,0x62584c,0,0,2.88,width-1.7,3.9,.26);
  for (const s of [-1,1]) {
    part(b.polymer,0xfff5da,0,s*2.43,3.45,width,.85,1.56);
    part(b.polymer,0xddd3b7,s*(width/2-.46),0,3.46,.9,4.3,1.59);
  }
  for(let j=0;j<pins;j++) part(b.metal,gold,((j+.5)/pins-.5)*(width-2),0,3.44,.52,2.35,1.04);
  part(b.polymer,0xfdf2d1,0,-2.49,4.21,width*.56,1.24,1.18);
}

/** @brief 折弯屏蔽壳。t 从开口向板内量，u 沿口沿，v 从 PCB 正面量起。 */
function receptacle(b,x,y,kind) {
  const top=kind==='video', lan=kind==='lan';
  const width=top?14.2:12.7, height=top?6.3:14.4, depth=top?11.3:19.1;
  const part=(batch,color,t,u,v,l,w,h)=>{
    if (top) batch.box(color,x+u,y-t,faceBlue+v,w,l,h);
    else batch.box(color,x+t,y+u,faceBlue+v,l,w,h);
  };
  // 四壁围出真实空腔，口沿卷边比壳体厚；内侧止挡和舌片都落在后壁上。
  const stop=top?6.5:10.8;
  part(b.polymer,ink,(depth+stop)/2,0,height/2,depth-stop,width-.7,height-.7);
  for (const s of [-1,1]) {
    const side=s*(width/2-.24), cover=s*(height/2-.24)+height/2;
    part(b.metal,nickel,depth/2,side,height/2,depth,.48,height);
    part(b.metal,0xa9b6c4,depth/2,0,cover,depth,width-.92,.48);
    part(b.metal,steel,.31,side,height/2,.85,.78,height+.27);
    part(b.metal,steel,.31,0,cover,.85,width-.6,.78);
    part(b.metal,0x697585,depth-1.9,side+s*.27,1.2,2.7,.56,2.4);
    if (!lan) {
      part(b.polymer,0x465261,3.8,s*2.85,height+.04,3.4,1.4,.11);
      part(b.metal,steel,4.34,s*2.85,height+.16,2.59,.88,.2);
      part(b.metal,0x788593,depth-2.1,s*3.7,height+.07,.52,3.8,.18);
    }
  }
  if (lan) {
    for (let i=0;i<8;i++) part(b.metal,gold,7.1,(i-3.5)*1.15,2.77,7.6,.5,.45);
    for (const s of [-1,1]) {
      part(b.polymer,dark,5.8,s*4.31,12.5,10.5,3.2,2.87);
      part(b.polymer,s<0?0x429b77:0xd4a045,.7,s*4.31,12.5,.88,2.3,1.68);
    }
    part(b.polymer,0xdeddd3,10.5,0,height+.09,13.6,7.6,.2);
    for (let i=0;i<10;i++) part(b.polymer,0x3c434a,5.25+i*1.13,0,height+.23,i%3?.37:.72,4.6,.12);
  } else if (kind==='plug') {
    part(b.polymer,ink,9.96,0,7.2,2,10.45,12.1);
    part(b.polymer,0xe8e8de,3.3,0,7.2,11.6,11.15,12.74);
    part(b.polymer,0xc5ced3,-2.6,0,7.2,.72,9.38,10.4);
    b.rubber.beam(0xf7f5ed,[-43.4,51,36],[-42.6,51,36],2.19,12);
  } else {
    if (!top) part(b.metal,nickel,stop/2,0,7.2,stop,width-.9,.61);
    for (const v of top?[2.8]:[2.5,9.4]) {
      const front=top?1.6:1.86;
      part(b.polymer,top?dark:0x1c70b7,(front+stop)/2,0,v,stop-front+.2,width-2.3,1.31);
      for (let i=0;i<(top?11:5);i++)
        part(b.metal,gold,front+1.74,top?(i-5)*.92:(i-2)*1.92,v+.69,3.08,top?.4:.76,.14);
    }
  }
}

function lamp(b,x,y,z,color) {
  b.metal.box(solder,x,y,z+.42,3.54,2.22,.8);
  b.polymer.box(ivory,x,y,z+.95,2.71,2.29,.93);
  b.light.box(color,x,y,z+1.58,2.32,1.81,.89);
}

/** @brief 导热垫、橙色压框和竖向肋片从屏蔽盖逐层叠起。四角沉头螺钉避开风道。 */
function heatSink(b) {
  const x=-4, y=52, z=faceBlue;
  slab(b.metal,nickel,x,y,z+1,21.6,19.4,2.02,1.16);
  b.rubber.box(0x373b43,x,y,z+2.2,20.4,18.4,.45);
  slab(b.metal,0xda5916,x,y,z+3.31,24.6,22.4,1.85,1.87);
  slab(b.metal,0xff7a21,x,y,z+4.3,24.3,22.1,.29,1.75);
  slab(b.metal,0x333e4c,x,y,z+4.63,20.9,18.9,.52,1.1);
  for (let i=-4;i<=4;i++) {
    const length=Math.abs(i)===4?13.3:17.83;
    b.metal.box(0x606f80,x+2.3*i,y,z+7.18,1.15,length,4.65);
    b.metal.box(0x98a8b8,x+2.3*i,y,z+9.59,.86,length-.56,.2);
  }
  for (const u of [x-10.24,x+10.24]) for (const v of [y-9.2,y+9.2]) {
    b.metal.cylinder(0x936039,u,v,z+1.25,1.24,1.24,2.52,8,towardViewer);
    b.metal.cylinder(steel,u,v,z+4.82,1.31,1.47,.86,12,towardViewer);
    b.polymer.cylinder(ink,u,v,z+5.27,.72,.72,.1,6,towardViewer);
  }
}

/** @brief M.2 一端插在黑色卡座里，另一端穿过金色接地垫圈拧到支柱上。 */
function storage(b) {
  const y=34.4, z=faceBlue;
  b.polymer.box(socket,-7.64,y,z+1.7,4.25,10.8,3.48);
  b.polymer.box(ink,-7.79,y,z+3.58,3.85,10.37,.46);
  b.metal.cylinder(nickel,26.6,y,z+1.04,1.83,1.83,2.13,6,towardViewer);
  slab(b.board,0x11615a,11,y,z+2.62,36,9.48,1.09,.83);
  for (let i=0;i<11;i++) if (i!==3)
    b.metal.box(gold,-4.94,y+(i-5)*.78,z+3.2,1.95,.47,.14);
  for (const x of [1,10]) {
    slab(b.polymer,ink,x,y,z+3.82,7.68,7.06,1.36,.49);
    b.polymer.box(0x46505b,x,y+.67,z+4.54,4.8,.43,.13);
    b.polymer.box(0x394351,x-.6,y-.46,z+4.54,3.6,.42,.13);
  }
  slab(b.metal,nickel,19,y,z+3.7,6.68,6.46,1.15,.55);
  b.metal.box(0x697681,19,y,z+4.3,4.55,.63,.12);
  b.metal.cylinder(gold,26.6,y,z+3.27,2,2,.25,14,towardViewer);
  b.metal.cylinder(steel,26.6,y,z+3.8,1.41,1.58,.91,12,towardViewer);
  b.polymer.cylinder(ink,26.6,y,z+4.26,.73,.73,.1,6,towardViewer);
}

/** @brief 蓝色上板。前面突出三只罩壳，背面保留焊脚、搭铁铜箔与下沿双排针。 */
function upperBoard(b) {
  const z=faceBlue;
  slab(b.board,0x0d3880,0,52,z-.8,78,66,1.6,3.5);
  slab(b.board,0x0b4a9a,0,52,z-.065,77.44,65.44,.17,3.22);
  for (const y of [24,80]) mount(b,y,31,z);
  for (let j=0;j<7;j++) {
    const y=30+j*1.29;
    track(b.board,0x2661a2,z,.48,[[-21,y+3],[-14+j*.52,y+3],[-10+j*.52,y],[16-j*.66,y],[24-j*.66,y+8]]);
    track(b.board,0x0b285f,z,.38,[[1+j*1.35,63],[1+j*1.35,66],[6+j*1.35,71],[6+j*1.35,82]]);
    track(b.board,0x1b5895,z-1.69,.54,[[-25,40+j*2],[-9,40+j*2],[1,50+j*2],[26,50+j*2]]);
  }
  receptacle(b,-40.2,34,'usb');
  receptacle(b,-40.2,51,'plug');
  receptacle(b,-40.2,65,'lan');
  for (const x of [-18,18]) receptacle(b,x,85.6,'video');
  // 机架上的黑色外线穿入上沿左侧插头，白色外线与左边中间的插头相接。
  slab(b.rubber,dark,-18,86.6,32.3,11.6,5.3,4.54,1.08);
  b.rubber.box(ink,-19,85.9,34.6,5.66,4.14,2.38);
  heatSink(b);
  storage(b);
  chip(b,20.5,49,z,12.5,12.5,12,true);
  chip(b,22.5,65,z,8,5.6,4);
  passives(b,10,44,z,7,0,2.23);
  passives(b,15,59.3,z,6,2.24,0);
  passives(b,-17.6,43.4,z,8,0,2.33);
  // 板边的晶振、滤波阵列与方向标记。
  slab(b.metal,0xb6bfc2,-13.2,69.35,z+1.04,7.2,4.86,2.12,1.25);
  slab(b.metal,0x717d86,-13.2,69.35,z+2.14,6.45,4.06,.23,1.02);
  passives(b,-6.7,69.3,z,5,2.09,0);
  passives(b,-16.9,34.05,z,3,2.18,0);
  chip(b,0,78,z,8.64,6.4,5);
  b.polymer.cylinder(orange,10.6,66.9,z+.22,2.46,2.46,.46,14,towardViewer);
  b.polymer.box(0x8bc782,11.72,69.65,z+.24,2.86,1.07,.46,rotateFace(.43));
  for (const y of [62.49,63.74]) b.board.box(0x92b4c7,11.13,y,z+.14,7.22,.45,.29);
  b.polymer.box(ink,0,24.8,z+1.28,47,5.97,2.60);
  for (let i=0;i<19;i++) for (let j=0;j<2;j++) {
    const x=2.41*(i-9), y=23.52+j*2.54;
    b.metal.box(gold,x,y,z+4.2,.65,.65,3.8);
    b.metal.cylinder(solder,x,y,z-1.82,.77,.46,.58,7,towardViewer);
  }
  for (let i=0;i<17;i++) {
    b.metal.cylinder(gold,35.7,31+i*2.51,z+.1,.77,.77,.22,8,towardViewer);
    b.board.cylinder(0x081c37,35.7,31+i*2.51,z+.22,.37,.37,.06,6,towardViewer);
  }
  header(b,31,51,z,15,6,true);
  lamp(b,31.8,68,z,0xff242c);
  lamp(b,31.8,64,z,0x35f88d);
  // 背视可见的穿板焊点，避开两端横梁的高度带。
  for (const y of [34,51,65]) {
    for (const offset of [-5,5]) for (const x of [-35,-25])
      b.metal.cylinder(nickel,x,y+offset,z-1.84,1.11,.73,.58,9,towardViewer);
    for (let k=0;k<5;k++) b.metal.box(solder,-20,y+(k-2)*1.95,z-1.8,1.7,1.04,.51);
  }
  for (let i=0;i<12;i++) {
    const x=-11+1.93*i;
    b.metal.cylinder(gold,x,36,z-1.68,.58,.56,.25,8,towardViewer);
    b.metal.box(solder,x,69,z-1.74,1.04,1.87,.34);
  }
  b.polymer.box(0x17336d,12,52,z-2.04,21.6,14,.97);
  for (const v of [-1,1]) for (let j=0;j<8;j++)
    b.metal.box(gold,12+v*11.35,45.7+1.8*j,z-1.96,1.45,.62,.81);
}

/** @brief 黑色下板。左侧红灯、白色接口组与右侧贴片分别保留独立轮廓。 */
function lowerBoard(b) {
  const z=faceBlack;
  slab(b.board,0x202530,0,-42,z-.8,44,88,1.6,3.22);
  slab(b.board,0x121822,0,-42,z-.07,43.3,87.3,.19,2.9);
  for (const y of [-3,-81]) mount(b,y,17,z);
  for (let i=0;i<6;i++) {
    track(b.board,0x514835,z,.37,[[-7+i*1.77,-50],[-7+i*1.77,-54-i],[-2+i*1.77,-59-i],[-2+i*1.77,-76]]);
    track(b.board,0x38384b,z,.48,[[-11+i*1.2,-12],[-11+i*1.2,-26],[-7+i*1.2,-30],[-7+i*1.2,-36]]);
    track(b.board,0x373947,z-1.69,.55,[[-11+i*2,-7],[-11+i*2,-41],[-5+i*2,-47],[-5+i*2,-76]]);
  }
  for (const x of [-10,0,10]) header(b,x,-10,z,8.9,3);
  for (const x of [-9,1]) header(b,x,-20,z,9,3);
  for (const x of [-10.4,0,10.4]) header(b,x,-63,z,9.53,4);
  for (const y of [-24,-35,-46]) header(b,16.5,y,z,9.25,4,true);
  // 顶部的复位键、滤波阵列与基准箭头。板面只用少量浅色丝印，避开灯窗。
  slab(b.metal,nickel,-8.6,-2.7,z+.6,4.76,4.33,1.26,.7);
  b.polymer.cylinder(ivory,-8.6,-2.7,z+1.59,1.51,1.73,.82,12,towardViewer);
  for (const s of [-1,1]) track(b.board,0xc5cbcc,z,.63,[[2.4*s,-4.1],[0,-1.7]]);
  passives(b,5.9,-2.79,z,3,2.02,0);
  passives(b,8.48,-20.64,z,2,2.01,0);
  slab(b.metal,0x969faa,-5.46,-28.27,z+.83,5.58,4.24,1.73,.91);
  b.polymer.box(ink,-5.46,-28.27,z+1.72,3.69,2.93,.16);
  b.polymer.cylinder(0x68717f,-6.4,-27.65,z+1.81,.46,.46,.09,9,towardViewer);
  chip(b,-.8,-42,z,13.65,13.65,12,true);
  chip(b,-13,-43.8,z,4.88,10,6);
  chip(b,4,-29,z,7.48,4.86,4);
  passives(b,-7.67,-53.1,z,9,2.01,0);
  passives(b,-7.67,-56.3,z,9,2.01,0);
  passives(b,10,-35,z,8,0,-2.22);
  passives(b,-13,-25,z,5,0,-2.11);
  for (const y of [-11,-15,-33]) lamp(b,-18,y,z,0xff1027);
  for (const y of [-24,-35,-46]) {
    b.board.box(0x9da4a5,20.33,y,z+.12,.43,7.28,.25);
    for (let i=0;i<3;i++) b.board.box(0x9da4a5,20.84,y+2.2-i*1.8,z+.13,1.26,.47,.28);
  }
  for (const x of [-10.4,0,10.4]) {
    b.board.box(0xbec5c2,x,-68.05,z+.08,7.3,1.7,.18);
    for (let i=0;i<4;i++) b.board.box(socket,x-2.25+i*1.5,-68.05,z+.2,i===2?1.05:.62,.98,.1);
  }
  for (let j=0;j<13;j++) b.metal.cylinder(gold,-19.4,-40-2.48*j,z+.1,.6,.64,.21,8,towardViewer);
  b.polymer.box(0x353746,0,-76,z+1.62,23,10.25,3.24);
  for (let j=0;j<9;j++) {
    b.polymer.box(ink,-9.6+j*2.4,-76,z+3.25,1.83,7.95,.24);
    b.metal.box(gold,-9.6+j*2.4,-76,z+3.49,.77,5.2,.5);
  }
  for(const y of [-15.64,-58.8,-69.8]) b.board.box(0x929b9b,0,y,z+.1,29,.34,.21);
  for (const y of [-10,-63]) for (const x of [-10,0,10]) {
    for (let j=-1;j<=1;j++) b.metal.cylinder(solder,x+2.37*j,y,z-1.96,.85,.47,.83,8,towardViewer);
  }
  for (const y of [-24,-35,-46]) for (let i=0;i<4;i++)
    b.metal.box(solder,16.5,y-3+2*i,z-1.82,3.28,1.05,.56);
  for (let i=0;i<7;i++) {
    const y=-27-4.41*i;
    b.metal.box(nickel,-14.5,y,z-1.8,3.15,1.6,.54);
    b.polymer.box(i%2===0?0xc2a15c:socket,-14.5,y,z-2,1.88,1.74,.88);
  }
  for (const x of [-1.2,7.2]) {
    b.polymer.box(ivory,x,-83.51,z+.62,5.41,.83,1.28);
    b.polymer.box(0xf5f2db,x,-83.48,z+1.33,1.34,.64,.32);
  }
}

/** @brief 浅色 GNSS 托架咬合右前柱上的一对夹圈，下缘斜撑承托水平底板。 */
function sidePod(b) {
  const x=58, z=16;
  const clamp = new THREE.LatheGeometry([[3,-2.8],[5.22,-2.8],[5.22,2.8],[3,2.8],[3,-2.8]]
    .map(([r,h])=>new THREE.Vector2(r,h)),16);
  for(const y of [-26,-45]) b.polymer.add(clamp,0x3f4553,35,y,21);
  clamp.dispose();
  b.polymer.box(0x9eabb3,40.1,-35.5,21,4,24,14);
  b.polymer.beam(0x80939b,[40,-46,15],[59,-39,15],1.98,8);
  slab(b.polymer,0xb9c6cd,56,-34,z,35,31,3.3,3.4,true);
  slab(b.rubber,0x5d7080,56,-36.2,z,34.1,30,1.18,3,true);
  slab(b.board,0x116558,56,-37.47,z,33,29,1.47,2.74,true);
  slab(b.polymer,0xb4c6c9,56,-39.19,z,34.5,30.6,2,3.28,true);
  for(const u of [43,69]) for(const v of [4,28]) {
    b.metal.cylinder(steel,u,-31.74,v,1.38,1.66,1.33,10);
    b.polymer.cylinder(ink,u,-31.04,v,.73,.73,.15,6);
    b.metal.cylinder(nickel,u,-40.91,v,1.84,1.84,1.44,6);
  }
  b.rubber.cylinder(ink,x,-30.66,z,12.61,12.98,3.55,28);
  b.polymer.cylinder(0x242936,x,-22,z,12.11,12.37,14.1,28);
  b.rubber.cylinder(ink,x,-14.65,z,11.59,12.12,1.5,28);
  b.polymer.cylinder(0x20242d,x,5.8,z,11.64,11.81,39.8,32);
  b.rubber.cylinder(ink,x,26.34,z,10.93,11.65,1.48,32);
  b.polymer.cylinder(0x363e46,x,27.29,z,10.1,10.97,.53,32);
  b.polymer.cylinder(0x232831,x,27.62,z,8.72,8.97,.25,32);
  for (let i=0;i<18;i++) {
    const a=i*PI/9;
    b.rubber.beam(0x191e28, [x+12.21*Math.sin(a),-26,z+12.21*Math.cos(a)],
      [x+12.21*Math.sin(a),-18,z+12.21*Math.cos(a)],.46,6);
  }
  // 灯的透明外罩在合批时以浅色边框代替透明材质，避免半透明物件的排序闪烁。
  b.polymer.box(0xadc5cd,49,-35.7,31.43,9.8,4.7,1.9);
  b.light.box(0x008cff,49,-35.7,32.52,7.61,2.29,.62);
  b.polymer.box(socket,46,-41,22.3,10.1,4,3);
  slab(b.board,0x107460,46,-47,24,10.25,14.1,1.68,.96);
  for (const u of [43.23,48.77]) {
    b.metal.cylinder(steel,u,-42.28,25.25,1,1.18,.91,10,towardViewer);
    b.polymer.cylinder(dark,u,-42.28,25.72,.5,.5,.1,6,towardViewer);
  }
  b.polymer.box(ivory,46,-46.6,25.08,4.3,3.32,.55);
  b.light.box(0x18ef69,46,-46.6,25.62,3.4,2.4,1.63);
  header(b,46,-51.5,24.83,8.36,3);
  b.polymer.box(socket,63,-41.08,23,7.9,2.6,5.7);
  b.rubber.cylinder(ink,63,-43.8,23,2.19,1.64,3,12);
}

/** @brief 沿同一中心线绞合各色导线，套管起止位置按弧长比例取点。 */
function loom(b, colors, route, segments, radius, sleeves=[]) {
  const path = new THREE.CatmullRomCurve3(route.map(p=>new THREE.Vector3(...p)));
  const frames = path.computeFrenetFrames(segments,false);
  const center = Array.from({length:segments+1},(_,i)=>path.getPointAt(i/segments));
  const span=radius*(colors.length===2?1.04:1.21);
  for (let j=0;j<colors.length;j++) {
    const points = center.map((p,i)=>{
      const angle=2*PI*(j/colors.length+.89*i/segments);
      return p.clone().addScaledVector(frames.normals[i],span*Math.cos(angle))
        .addScaledVector(frames.binormals[i],span*Math.sin(angle));
    });
    const wire=new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points),segments,radius,6,false);
    b.rubber.add(wire,colors[j]);
    wire.dispose();
  }
  for (const [start,end] of sleeves) {
    const points=Array.from({length:6},(_,i)=>path.getPointAt(start+(end-start)*i/5));
    const tube=new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points),8,span+radius+.26,8,false);
    b.rubber.add(tube,0x24252b);
    tube.dispose();
  }
}

/** @brief 已接线的排插带有扣合插芯和出线护套，空插座则露出触点。 */
function plug(b,x,y,z,vertical=false) {
  const rot=vertical?rotateFace(PI/2):undefined;
  b.polymer.box(0xe3dac4,x,y,z+4.65,6.12,3.46,2.7,rot);
  b.polymer.box(0x756c62,x,y,z+6,4.21,2.8,.25,rot);
  b.rubber.cylinder(ink,x,y,z+6.51,1.44,1.68,1.06,10,towardViewer);
}

/** @brief 板间线束贴两侧走线，下端与白色腿座线扣相连，主板中部留空。 */
function harness(b) {
  for (const [x,y] of [[-10,-10],[0,-10],[-10.4,-63]]) plug(b,x,y,faceBlack);
  for (const y of [-24,-35,-46]) plug(b,16.5,y,faceBlack,true);
  plug(b,31,51,faceBlue,true);
  plug(b,46,-51.5,24.83);
  b.polymer.box(socket,18,24.8,34.52,7.16,5.21,5.12);
  b.rubber.box(ink,18,24.8,37.36,4,3.45,1.12);
  loom(b,[red,yellow,brown],[[18,24.8,37],[18,21,41],[18,12,43],[13,6,43],[4,1,44],
    [0,-5,44],[0,-10,41]],22,.52,[[.36,.46]]);
  loom(b,[ivory,ink],[[31,51,35],[36,48,38],[40,32,37],[37,14,36],[28,-1,37],
    [24,-15,41],[19,-22,44],[16.5,-24,41]],28,.53,[[.25,.69]]);
  loom(b,[orange,0x367653,brown],[[16.5,-35,41],[22,-35,44],[30,-38,40],[36,-47,36],
    [40,-51,34],[44,-52,33],[46,-51.5,31]],21,.51,[[.39,.55]]);
  loom(b,[ink,yellow],[[16.5,-46,41],[21,-49,44],[27,-60,38],[39,-67,30],
    [55,-64,24],[62,-54,23],[63,-44,23]],23,.5,[[.26,.34],[.71,.8]]);
  loom(b,[ink,red],[[-10,-10,41],[-14,-7,44],[-21,-9,43],[-25,-17,39],[-25,-41,38],
    [-22,-54,39],[-16,-61,43],[-10.4,-63,41]],26,.44,[[.29,.7]]);
  for (const x of [-7,5]) b.polymer.box(socket,x,-76,39.19,6.38,6.81,3.11);
  b.polymer.box(socket,-7,-84.14,36.38,4.38,3.2,3.28);
  b.rubber.box(ink,-7,-84.86,39.6,4.63,4.21,3.36);
  loom(b,[brown,ivory],[[-7,-76,40],[-7,-78,43],[-7,-82,43],[-7,-86,40]],10,.57);
  // 端子固定在腿座内壁，留出前缘两根外线的通道。
  b.polymer.box(0x596472,13,-105.34,34.74,7.12,2.58,8.16);
  b.polymer.box(socket,13,-104,28,8.33,5.31,6.72);
  b.rubber.cylinder(ink,13,-100.99,28,1.99,2.31,2.78,10);
  loom(b,[red,yellow,ink],[[5,-76,40],[6,-80,43],[11,-87,41],[13,-94,35],
    [13,-100,28]],16,.57,[[.34,.54]]);
}

/** @brief 构造前侧航电组件，调用方拥有各批次与材质的生命周期。 */
export function avionics(b) {
  upperBoard(b);
  lowerBoard(b);
  sidePod(b);
  harness(b);
}
