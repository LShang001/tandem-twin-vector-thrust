/**
 * @file scenery-details.mjs
 * @module LinkHub/数字孪生/试飞场细节
 * @brief 为离线试飞场追加航站楼、二次雷达、油料区、机库屋顶设施、地勤车辆、锥桶、泛光灯与跑道助航灯。
 * @details 全部几何并入 airport() 的静态批次，继续使用固定种子与烘焙阴影；不增加每帧绘制调用。
 * @frame 场地显示基 (E,−D,−N)，与 scenery.mjs 的机坪相对地面零点一致。
 * @units m、rad。
 */
import * as THREE from '/twin-assets/three/three.module.js';

const TAU=2*Math.PI, PI=Math.PI;
const X=new THREE.Vector3(1,0,0), Y=new THREE.Vector3(0,1,0), Z=new THREE.Vector3(0,0,1);
const turn=(axis,a)=>new THREE.Quaternion().setFromAxisAngle(axis,a);
const axisZ=turn(X,PI/2);
const pearl=0xe4ebe8, white=0xeef2ee, silver=0x96aabb, blue=0x396186, glass=0x1e415e;
const red=0xec502a, orange=0xff8a2a, warm=0xffe2a0, dark=0x232a33, gunmetal=0x586474;

function ringY(b,color,x,y,z,r,thick,segments=48) {
  b.add(new THREE.TorusGeometry(r,thick,8,segments),color,x,y,z,[1,1,1],turn(X,PI/2));
}
function ellipsoid(b,color,x,y,z,sx,sy,sz) {
  b.add(new THREE.SphereGeometry(1,20,12),color,x,y,z,[sx,sy,sz]);
}

/** @brief 玻璃幕墙航站楼与屋顶二次雷达，补足机库后方的机场天际线。 */
function terminal(b,shadow) {
  const x=-18, z=-103, w=74, d=18, h=11.2;
  shadow(x,z,w,d,h);
  b.box(0xd9e1e4,x,h*.5,z,w,h,d);
  b.box(0x9caab6,x,.8,z,w+.7,1.6,d+.9);
  b.box(white,x,h+.35,z,w+1.5,.7,d+1.8);
  b.box(blue,x,h+.76,z+d/2+.86,w+1.5,.32,.24);
  b.box(gunmetal,x,h-.18,z+d/2+.33,w+.76,.29,.79);
  b.box(0x9fb0ba,x,h*.82,z+d/2+.28,w*.96,.35,.58);
  b.box(glass,x,h*.56,z+d/2+.13,w*.94,h*.46,.24);
  b.box(glass,x+w/2+.13,h*.56,z,.24,h*.46,d*.86);
  b.box(glass,x-w/2-.13,h*.56,z,.24,h*.46,d*.86);
  const bays=26;
  for(let i=0;i<=bays;i++) {
    const px=x-w*.47+i*(w*.94/bays);
    if(i<bays) {
      const panel=w*.94/bays;
      b.box(i%4===0 ? 0x436681 : 0x315470,px+panel/2,h*.69,z+d/2+.27,panel-.2,h*.19,.04);
    }
    b.box(pearl,px,h*.56,z+d/2+.27,.2,h*.47,.18);
    if(i%3===0) b.box(pearl,x+w/2+.27,h*.56,z-d*.43+i*(d*.86/bays),.18,h*.47,.2);
  }
  b.box(pearl,x,h*.56,z+d/2+.3,w*.94,.18,.16);
  for(const px of [x-w*.46,x-w*.23,x,x+w*.23,x+w*.46]) b.box(pearl,px,h*.47,z+d/2+.7,.46,h*.94,.46);
  b.box(pearl,x,h*.36,z+d/2+2.3,w*.6,.3,4.6);
  b.box(blue,x,h*.36,z+d/2+4.62,w*.6,.38,.18);
  for(let i=0;i<9;i++) b.box(warm,x-w*.25+i*w*.0625,h*.34,z+d/2+2.8,.42,.09,.16);
  for(const [dx,dz] of [[-25,-3],[-9,-3],[10,-3]]) {
    b.box(0xaab6be,x+dx,h+1.05,z+dz,4.2,1.08,3.0);
    b.cylinder(0x55606c,x+dx-1.0,h+1.62,z+dz,.82,.82,.12,18);
    b.cylinder(0x55606c,x+dx+1.0,h+1.62,z+dz,.82,.82,.12,18);
    for(const f of [-.45,0,.45]) b.box(0x77838e,x+dx,h+1.05,z+dz+1.53,3.3,.09,.08);
  }
  for(let i=0;i<4;i++) b.box(0x3f5e7b,x-28+i*3.2,h+.15,z-3,2.1,.12,5.2);
  // 屋顶二次监视雷达：底座、转台、横梁与橙色识别带。
  const rx=x+25, rz=z-2, ry=h+.7;
  b.cylinder(0xbfc9d0,rx,ry+.25,rz,.72,.95,.5,18);
  b.cylinder(0x8d9aa6,rx,ry+1.45,rz,.34,.48,2.2,16);
  b.cylinder(blue,rx,ry+2.58,rz,.58,.72,.3,18);
  b.box(pearl,rx,ry+3.0,rz,6.4,.38,.42,turn(Y,.32));
  b.box(orange,rx+2.6,ry+3.0,rz-0.84,.36,.42,.46,turn(Y,.32));
  b.box(orange,rx-2.6,ry+3.0,rz+0.84,.36,.42,.46,turn(Y,.32));
  b.box(dark,rx,ry+3.28,rz,2.0,.18,.3,turn(Y,.32));
}

/** @brief 两座白色立式油罐、黄铜/银色管道、扶梯与防火堤。 */
function fuelFarm(b,shadow) {
  for(const [x,z] of [[-67,-91],[-67,-78]]) {
    shadow(x,z,9,9,8.2);
    b.cylinder(0xc9d1d4,x,.32,z,4.55,4.7,.64,36);
    b.cylinder(white,x,3.72,z,4.18,4.28,6.5,36);
    ellipsoid(b,white,x,6.97,z,4.18,1.12,4.18);
    for(const y of [2.1,5.35]) ringY(b,silver,x,y,z,4.25,.085,40);
    ringY(b,blue,x,6.82,z,4.19,.12,40);
    b.box(0x6e7b87,x+3.1,3.3,z+3.0,.78,6.0,.12,turn(Y,.7));
    for(let i=0;i<12;i++) b.box(silver,x+3.1,0.65+i*.52,z+3.0,.82,.055,.17,turn(Y,.7));
    b.box(orange,x+1.2,6.8,z+3.9,1.25,.55,.1,turn(Y,.36));
    b.cylinder(0x8c98a3,x-1.8,7.6,z, .3,.38,.55,12);
  }
  b.beam(silver,[-62.6,1.4,-91],[-57.6,1.4,-91],.17,10);
  b.beam(silver,[-57.6,1.4,-91],[-57.6,1.4,-78],.17,10);
  b.beam(silver,[-57.6,1.4,-78],[-62.6,1.4,-78],.17,10);
  b.beam(silver,[-57.6,1.4,-84],[-51.5,.35,-84],.15,10);
  b.cylinder(0x8c98a3,-57.6,1.55,-91,.26,.26,.3,12);
  b.cylinder(0x8c98a3,-57.6,1.55,-78,.26,.26,.3,12);
  // 防火堤与警示色边沿。
  for(const [cx,cz,lw,ld] of [[-67,-84.5,12.5,.32],[-73.2,-84.5,.32,15],[-60.8,-84.5,.32,15]]) {
    b.box(0x9aa6ae,cx,.18,cz,lw,.36,ld);
  }
  for(let i=0;i<5;i++) b.box(i%2?white:red,-72.4,.42,-91+i*3,.35,.14,.62);
}

/** @brief 屋顶、封檐、采光带共用同一坡度，风机放在水平设备基座上。 */
function hangarRoof(b,x,z,w,h) {
  const rise=w*.071, pitch=Math.atan(2*rise/w);
  const roofAt=dx=>h+rise-Math.abs(dx)*Math.tan(pitch);
  // 三棱柱沿库房纵向铺设，两个端面封住前后山墙。
  b.add(new THREE.CylinderGeometry(1,1,1,3),pearl,x,h+rise/3-.04,z,
    [w/Math.sqrt(3),18,rise*2/3],turn(X,-PI/2));
  for(const side of [-1,1]) {
    const slope=turn(Z,-side*pitch), span=(w/2+.48)/Math.cos(pitch);
    const mid=side*(w*.25+.24);
    b.box(0x899da9,x+mid,roofAt(mid),z,span,.21,19.4,slope);
    b.box(blue,x+mid,roofAt(mid)-.05,z+9.69,span,.3,.16,slope);
    for(let j=1;j<8;j++) {
      const dx=side*w*j/16;
      b.box(silver,x+dx,roofAt(dx)+.12,z,.055,.05,19.25,slope);
    }
    for(const dz of [-4.4,3.85]) {
      const dx=side*w*.23;
      b.box(gunmetal,x+dx,roofAt(dx)+.14,z+dz,w*.29,.14,1.81,slope);
      b.box(0x517792,x+dx,roofAt(dx)+.225,z+dz,w*.275,.06,1.65,slope);
      for(const t of [-1,0,1]) {
        const sx=dx+t*w*.069;
        b.box(pearl,x+sx,roofAt(sx)+.27,z+dz,.065,.06,1.74,slope);
      }
    }
  }
  b.box(silver,x,h+rise+.11,z,.38,.16,19.45);
  const fx=x+w*.27, fy=roofAt(w*.27);
  b.box(gunmetal,fx,fy+.16,z,2.68,.34,1.93);
  b.box(0xb9c4ca,fx,fy+.65,z,2.5,.71,1.7);
  for(const dx of [-.59,.59]) b.cylinder(dark,fx+dx,fy+1.04,z,.5,.5,.1,16);
}

/** @brief 三座机库保持原占地，推拉门后的凹室、承重柱和门轨提供视差。 */
function hangars(b,shadow) {
  const z=-65, front=z+9;
  for(const [x,w,h,open] of [[4,20,6.4,2],[-18,19,6.4,4],[-41,20,7.8,0]]) {
    shadow(x,z,w,18,h);
    hangarRoof(b,x,z,w,h);
    const door=w*.86, leaf=door/12, lintel=h*.78;
    b.box(silver,x,h/2,z-1.6,w,h,14.8);
    b.box(0x202f3b,x,lintel/2,front-3.14,door,lintel,.14);
    b.box(0x536373,x,.025,front-1.48,door,.05,3.23);
    b.box(pearl,x,(h+lintel)/2,front-1.6,w,h-lintel,3.2);
    b.box(blue,x,h-.49,front+.18,w+.38,.73,.48);
    b.box(gunmetal,x,lintel+.085,front+.3,door+.42,.22,.59);
    b.box(silver,x,lintel+.24,front+.44,door+.65,.1,.88);
    if (open) {
      b.box(0x314452,x,lintel*.37,front-2.92,open*leaf,lintel*.74,.36);
      b.box(warm,x,lintel-.45,front-3.03,open*leaf*.51,.055,.12);
    }
    for(let i=0;i<12;i++) {
      if(Math.abs(i-5.5)<open/2) continue;
      const px=x+(i-5.5)*leaf;
      b.box(i%3===0 ? 0xb8c5cc : 0xc9d4d9,px,lintel/2,front,leaf-.032,lintel,.18);
      b.box(0x80939f,px,.51,front+.11,leaf-.028,1.02,.09);
      b.box(glass,px,lintel*.67,front+.12,leaf-.106,.98,.1);
      b.box(0x446885,px,lintel*.722,front+.185,leaf-.137,.34,.04);
      b.box(pearl,px-leaf*.47,lintel/2,front+.16,.055,lintel,.13);
    }
    for(const side of [-1,1]) {
      const post=x+side*w*.465;
      b.box(pearl,post,lintel/2,front-1.6,w*.07,lintel,3.2);
      b.box(gunmetal,post,1.5,front+.09,.48,3,.2);
      for(let i=0;i<3;i++) b.box(orange,post,.54+i,front+.204,.48,.4,.04);
      const sx=x+side*w/2;
      for(let j=-8;j<9;j+=2) b.box(pearl,sx,h/2,z+j,.15,h,.13);
      b.box(blue,sx,h*.78,z,.23,.69,18);
      b.box(gunmetal,sx,h-.17,z,.26,.28,18.73);
    }
    for(const dx of [-w*.39,0,w*.39]) {
      b.box(0x36414d,x+dx,h-.94,z+9.28,.78,.2,.2);
      b.box(warm,x+dx,h-.955,z+9.4,.58,.09,.08);
    }
    b.cylinder(silver,x+w*.46,h*.5,z+9.28,.055,.07,h*.94,8);
    b.cylinder(silver,x-w*.46,h*.5,z+9.28,.055,.07,h*.94,8);
  }
}

/** @brief 高杆泛光灯，灯具面朝机坪。 */
function floodMast(b,shadow,x,z,h) {
  shadow(x,z,.5,.5,h);
  b.cylinder(0x74818d,x,.22,z,.42,.56,.44,12);
  b.cylinder(0x8e9ba6,x,h*.5,z,.1,.19,h,12);
  b.box(0x6d7a86,x,h+.08,z,2.8,.18,.24);
  for(const dx of [-1.0,0,1.0]) {
    b.box(dark,x+dx,h+.36,z+.12,.62,.36,.42);
    b.box(warm,x+dx,h+.21,z+.35,.46,.11,.07);
  }
}

/** @brief 一辆机库牵引车：白色车身、深色窗带、四轮、橙色警示条与顶灯。 */
function tug(b,shadow,x,z) {
  shadow(x,z,3.6,1.9,1.75);
  b.box(dark,x,.57,z,3.55,.58,1.8);
  b.box(0xe6ecec,x+.1,.95,z,3.15,.78,1.72);
  b.box(0xcbd5da,x-.3,1.38,z,1.72,.55,1.56);
  b.box(0x1b344c,x-.3,1.3,z,1.86,.4,1.62);
  b.box(0xdde5e7,x-.3,1.62,z,1.6,.16,1.46);
  b.box(orange,x+.15,.88,z+.87,2.55,.16,.05);
  b.box(orange,x+.15,.88,z-.87,2.55,.16,.05);
  b.cylinder(0x2a3039,x-1.05,1.8,z,.17,.19,.24,12);
  b.cylinder(orange,x-1.05,1.95,z,.12,.12,.1,12);
  for(const wx of [x-1.1,x+1.1]) for(const wz of [z-.98,z+.98]) {
    b.cylinder(0x11151a,wx,.4,wz,.42,.42,.28,18,axisZ);
    b.cylinder(0x7f8b96,wx,.4,wz+(wz>z?.15:-.15),.2,.2,.05,14,axisZ);
  }
  b.box(0xd9d28a,x+1.55,.99,z-.56,.1,.22,.3);
  b.box(0xd9d28a,x+1.55,.99,z+.56,.1,.22,.3);
}

/** @brief 地面电源车：枪灰箱体、橙色铭牌、轮组与拖地电缆。 */
function powerCart(b,shadow,x,z) {
  shadow(x,z,1.9,1.2,.95);
  b.box(0x4b5762,x,.58,z,1.85,.88,1.16);
  b.box(0x95a1ac,x,.58,z+.61,1.68,.7,.08);
  b.box(orange,x-.38,.62,z+.66,.58,.24,.06);
  b.box(warm,x+.35,.58,z+.66,.52,.09,.07);
  for(let i=0;i<5;i++) b.box(0x687480,x,.32+i*.12,z+.66,1.45,.035,.06);
  for(const wx of [x-.56,x+.56]) b.cylinder(0x11151a,wx,.28,z,.28,.28,.2,16,axisZ);
  b.beam(0x17191e,[x-.82,.55,z+.36],[x-1.65,.07,z+.95],.055,8);
  b.beam(0x17191e,[x-1.65,.07,z+.95],[x-2.45,.06,z+.45],.055,8);
}

/** @brief 反光锥桶与红白警示墩。 */
function cone(b,x,z) {
  b.box(0x333a42,x,.035,z,.5,.07,.5);
  b.cylinder(orange,x,.27,z,.035,.16,.44,12);
  b.cylinder(0xf3f0e6,x,.29,z,.095,.115,.085,12);
}
function barrier(b,x,z,len=2.6) {
  for(const dx of [-len/2+.2,len/2-.2]) {
    b.cylinder(silver,x+dx,.42,z,.045,.06,.84,8);
    b.cylinder(dark,x+dx,.045,z,.16,.19,.09,10);
  }
  for(let i=0;i<Math.round(len/.65);i++) b.box(i%2?white:red,x-len/2+.325+i*.65,.74,z,.65,.22,.08);
}

/** @brief 跑道中线灯、边灯与滑行道标牌。 */
function airfieldLights(b) {
  for(let z=-1110;z<111;z+=30) {
    b.cylinder(0x505c68,27,.1,z,.11,.14,.2,8);
    b.cylinder(0xfff1c8,27,.22,z,.085,.1,.1,8);
  }
  for(let z=-1140;z<116;z+=60) for(const x of [16.72,37.28]) {
    b.cylinder(0x4a5560,x,.1,z,.1,.13,.2,8);
    b.cylinder(0xfff5dd,x,.21,z,.08,.095,.1,8);
  }
  for(const [x,z] of [[17.0,52],[17.0,-18]]) {
    b.cylinder(silver,x-.38,.36,z,.045,.055,.72,8);
    b.cylinder(silver,x+.38,.36,z,.045,.055,.72,8);
    b.box(0x20262d,x,.92,z,1.28,.72,.14);
    b.box(0xf3c63d,x,.92,z+.08,1.12,.1,.04);
    b.box(0xf3c63d,x,.92,z+.08,.1,.5,.04);
  }
}

/** @brief 机场细节总入口；由 scenery.mjs 的 airport() 在树木阴影之前调用。 */
export function addAirportUpgrades(b,shadow) {
  terminal(b,shadow);
  fuelFarm(b,shadow);
  hangars(b,shadow);
  floodMast(b,shadow,-53.5,-37,9.2);
  floodMast(b,shadow,14.2,-33,8.6);
  tug(b,shadow,8.2,-44.5);
  powerCart(b,shadow,-6.2,-43.5);
  for(const [x,z] of [[11.6,-34.8],[11.6,-37.0],[11.6,-39.2],[10.2,-41.4],[8.8,-41.4]]) cone(b,x,z);
  barrier(b,-26.5,-47.5,2.8);
  barrier(b,-10.8,-50.2,2.6);
  barrier(b,4.0,-50.2,2.6);
  airfieldLights(b);
}
