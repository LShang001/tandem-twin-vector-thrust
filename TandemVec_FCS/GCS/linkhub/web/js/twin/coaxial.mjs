/**
 * @file coaxial.mjs
 * @module LinkHub/共轴双桨实物外观
 * @brief 参照室内左机、户外全机两张照片还原开放式机架、下置双桨和四根着陆腿。
 * @details 以机身中心为原点，各刚体按材质合批。装配位置按照片比例近似，背面走线为示意。
 * @frame 存档系 {A} 显示基 (y_A,−z_A,−x_A)，正面板朝 Three +Z。@ref MOD-002 §0、MOD-005 §2
 * @units 局部几何为毫米，装配到场景时统一换成米。角为度，时间为秒，电机读数为百分比。
 * @note 不将展示尺寸用于物理模型。叶片初相和动画速度均非实测值。
 */
import * as T from '/twin-assets/three/three.module.js';
import {batch,GROUND} from './scenery.mjs';
import {avionics} from './coax-avionics.mjs';
import {finishes,indicatorGlow} from './airframe-finish.mjs';
import {buckets,mountParts,bladePair,collar,bolt,shapePlate,rounded} from './airframe-parts.mjs';
import {fixedFork,outerRing,innerDrive,bladeGrip,AXLE,HUBS} from './coax-gimbal.mjs';
import {upgradeHull} from './coax-upgrades.mjs';

const TAU=2*Math.PI, DEG=Math.PI/180, footY=1000*GROUND;
const black=0x17191f, coal=0x282930, graphite=0x34363d, tyre=0x101115;
const ivory=0xf5f4eb, gray=0xc9cbd1, alloy=0xafb8c1, steel=0x67717d;
const amber=0xffba04;
const X=new T.Vector3(1,0,0), Y=new T.Vector3(0,1,0), Z=new T.Vector3(0,0,1);
const turn=(axis,a)=>new T.Quaternion().setFromAxisAngle(axis,a);
const at=(a,r,y)=>[r*Math.sin(a),y,r*Math.cos(a)];
const sphere=new T.SphereGeometry(1,14,10);
const bead=(b,color,p,r)=>b.add(sphere,color,...p,[r,r,r]);
const blend=(a,b,t)=>a.map((x,i)=>x+(b[i]-x)*t);

/** @brief 照片中可见的圆角检修窗、安装孔和螺栓。圆筒先在展开面开孔，再卷回圆柱。 */
function slot(path,cx,cy,w,h,rad) {
  const x=cx-w/2,y=cy-h/2,r=Math.min(rad,w/2,h/2);
  path.moveTo(x+r,y);path.lineTo(x+w-r,y);path.quadraticCurveTo(x+w,y,x+w,y+r);
  path.lineTo(x+w,y+h-r);path.quadraticCurveTo(x+w,y+h,x+w-r,y+h);
  path.lineTo(x+r,y+h);path.quadraticCurveTo(x,y+h,x,y+h-r);
  path.lineTo(x,y+r);path.quadraticCurveTo(x,y,x+r,y);path.closePath();return path;
}
function panel(b,color,x,y,z,w,h,d,r,holes=[],rotation) {
  const shape=slot(new T.Shape(),0,0,w,h,r);
  for(const hole of holes) shape.holes.push(slot(new T.Path(),...hole));
  const g=new T.ExtrudeGeometry(shape,{depth:d,bevelEnabled:true,bevelThickness:.35,bevelSize:.3,bevelSegments:2,curveSegments:5});
  g.translate(0,0,-d/2);b.add(g,color,x,y,z,[1,1,1],rotation);
}
function sleeve(b,color,r,y,height,wall,count,holes) {
  // 所有窗口在同一经线上。沿圆周逐条生成内外壁，避免大三角跨过整块弧面形成棱角。
  // @formula 展开弧长 s = R·θ，圆头槽的半高为 (h−w)/2 + √((w/2)²−s²)。@ref MOD-002 §0
  const half=Math.PI*r/count, inner=r-wall, pos=[],norm=[],index=[];
  const cuts=new Set([-half,half]);
  for(let j=1;j<32;j++) cuts.add(half*(j/16-1));
  for(const [,,w] of holes) for(let i=0;i<=22;i++) cuts.add(w/2*Math.cos(Math.PI*i/22));
  const xs=[...cuts].sort((a,b)=>a-b).filter((s,i,a)=>!i || s-a[i-1]>.0001);
  const pt=(s,h,d)=>[d*Math.sin(s/r),h,d*Math.cos(s/r)];
  const face=(p,q,u,v,axis)=>{
    const i=pos.length/3;
    pos.push(...p,...q,...u,...v);
    if(typeof axis==='number') {
      for(const [x,,z] of [p,q,u,v]) norm.push(axis*x/r,0,axis*z/r);
    } else for(let k=0;k<4;k++) norm.push(...axis);
    if(q[1]!==u[1] || q[0]!==u[0] || q[2]!==u[2]) index.push(i,i+1,i+2);
    if(p[1]!==v[1] || p[0]!==v[0] || p[2]!==v[2]) index.push(i,i+2,i+3);
  };
  function lip(l,h1,s,h2) {
    const a=(l+s)/(2*r),dx=s-l,dy=h2-h1,len=Math.hypot(dx,dy);
    face(pt(l,h1,r),pt(s,h2,r),pt(s,h2,inner),pt(l,h1,inner),[-dy*Math.cos(a)/len,dx/len,dy*Math.sin(a)/len]);
  }
  const sorted=[...holes].sort((a,b)=>a[1]-b[1]);
  for(let i=1;i<xs.length;i++) {
    const l=xs[i-1],s=xs[i];
    let lowL=-height/2, lowS=lowL;
    function strip(highL,highS) {
      face(pt(l,lowL,r),pt(s,lowS,r),pt(s,highS,r),pt(l,highL,r),1);
      face(pt(s,lowS,inner),pt(l,lowL,inner),pt(l,highL,inner),pt(s,highS,inner),-r/inner);
    }
    for(const [,cy,w,h] of sorted) {
      if(Math.abs(l+s)>=w) continue;
      const dy=x=>(h-w)/2+Math.sqrt(Math.max(0,w*w/4-x*x));
      const a=dy(l),z=dy(s);
      strip(cy-a,cy-z);lip(l,cy-a,s,cy-z);lip(s,cy+z,l,cy+a);
      lowL=cy+a;lowS=cy+z;
    }
    strip(height/2,height/2);lip(l,height/2,s,height/2);lip(s,-height/2,l,-height/2);
  }
  for(const [,cy,w,h] of holes) if(h>w) {
    const dy=(h-w)/2;
    lip(-w/2,cy+dy,-w/2,cy-dy);lip(w/2,cy-dy,w/2,cy+dy);
  }
  const geo=new T.BufferGeometry();
  geo.setAttribute('position',new T.Float32BufferAttribute(pos,3));geo.setAttribute('normal',new T.Float32BufferAttribute(norm,3));geo.setIndex(index);
  for(let j=0;j<count;j++) b.add(geo,color,0,y,0,[1,1,1],turn(Y,j*TAU/count));
}
function cord(b,color,r,points,steps=22) {
  const path=new T.CatmullRomCurve3(points.map(p=>new T.Vector3(...p)));
  b.add(new T.TubeGeometry(path,steps,r,8,false),color);
}
function screw(b,loc,axis=Z,r=1.6) {
  const rotation=new T.Quaternion().setFromUnitVectors(Y,axis);
  b.cylinder(alloy,...loc,r,r,1.2,12,rotation);
  const cap=loc.map((x,i)=>x+axis.getComponent(i)*.61);
  b.cylinder(0x2f3034,...cap,r*.52,r*.52,.2,6,rotation);
}

/** @brief 开放式碳管立柱、带通孔的顶圈、镂空电池托板及绑带。 */
function chassis({polymer:b,rubber:rub,carbon,metal:m}) {
  for(const s of [-1,1]) for(const k of [-1,1]) {
    const x=s*35,z=k*21;
    carbon.cylinder(0x282a31,x,62,z,3,3,369,18);
    for(const y of [240,103,9,-96]) {
      b.cylinder(coal,x,y,z,4.85,4.85,13,16);
      b.box(coal,x*.92,y,z,8,9,8);
    }
    for(const y of [230,-92]) m.cylinder(steel,x,y,z,3.75,3.75,5);
  }
  sleeve(b,coal,41,249,43,3.3,4,[[0,0,15,15,7.5],[0,16,2.8,2.8,1.4]]);
  for(const y of [228.4,269.6]) collar(m,0x303945,0,y,0,41.4,2.5,37.2,.5,undefined,72);
  collar(m,0x71808d,0,229.88,0,41.08,.56,39,.15,undefined,72);
  for(let j=0;j<4;j++) {
    const a=j*TAU/4;
    const x=j<2?35:-35,z=j===0||j===3?21:-21;
    b.cylinder(black,x,249,z,5.5,5.5,42,24);
    collar(m,0x465361,x,269.6,z,5.3,2.1,2,.27,undefined,24);
    bolt(m,[x,270.5,z],Y,1.9);
    screw(m,at(a,41.1,265),new T.Vector3(Math.sin(a),0,Math.cos(a)),1.25);
  }
  // 从两个相邻视角都能看到顶圈内的短绳和线圈。
  b.cylinder(tyre,0,233,0,37,37,3,40);
  rub.box(black,-7,262,-8,33,19,23,turn(Y,.22));
  cord(rub,ivory,2.15,[[12,246,-5],[15,267,-7],[12,280,-6],[5,286,-3],[-5,286,2],[-12,279,6],[-15,268,9],[-12,249,10]],64);
  cord(rub,ivory,1.65,[[-8,252,-13],[-12,269,-11],[-6,279,-9],[7,279,6],[16,269,16],[17,252,19]],52);
  cord(rub,0xcc2032,1.5,[[-3,242,8],[12,261,24],[6,270,34],[-11,262,30],[-17,253,20]]);
  // 电池棱角和包膜，带槽的前后两片托架。
  panel(b,0x293442,0,168,0,48,106,32,5);
  b.box(0x325aab,-16,207,0,10,31,34);
  b.box(0xdd2446,-22,204,0,3,34,30);
  panel(b,0x394a5b,1,172,17,38,56,1,1);
  for(let i=0;i<6;i++) b.box(0x9baab3,2,178+1.71*i,17.94,12-i%3*3,.67,.18);
  b.box(0xe47628,2,191,18,13,1.66,.24);
  for(const s of [-1,1]) {
    panel(carbon,0x212b37,0,162,s*21,63,118,3,5,
      [[-21,0,9,84,4],[21,0,9,84,4],[0,29,22,45,5],[0,-32,22,36,5]]);
    for(const k of [-1,1]) {
      shapePlate(carbon,0x27333f,rounded(6.8,59,2.62),0,162+k*23,s*23.4,1.91,.3,turn(Z,k*.53));
      for(const y of [109,213]) screw(m,[k*26,y,s*23.8],new T.Vector3(0,0,s));
    }
    rub.box(tyre,0,157,s*26,76,16,3);
    for(const y of [151,163]) rub.box(0x595350,0,y,s*27.7,74,.55,.52);
    rub.box(tyre,s*37,157,0,3,16,53);
  }
  for(let i=0;i<32;i++) rub.box(0x343336,i*2.22-34,157,28,.38,15,.33);
  const buckle=rounded(16.5,20.5,2.24);
  for(const x of [-3.64,3.64]) buckle.holes.push(rounded(4,14.7,1.72,x,0,new T.Path()));
  shapePlate(m,0x455364,buckle,31.5,157,28.6,2.36,.37);
  rub.box(tyre,31.6,157,29.9,9.78,13.2,1.14);
  for(const y of [152.3,154.2,156.1,158,159.9,161.8]) rub.box(0x424751,31.6,y,30.56,9.5,.54,.28);
  for(const s of [-1,1]) for(const y of [110,214]) {
    b.box(coal,s*32,y,21,9.8,7.5,7.4);
    bolt(m,[s*32,y,24.7],Z,1.52);
  }
  // 粗线和黄色插接件按外部可见走势还原，背面的走向仅作示意。
  for(const s of [-1,1]) {
    const color=s===1?0xd71936:0x17191e;
    cord(rub,color,2.2,[[13+s*4,211,-13],[31+s*4,217,-18],[42+s*4,196,-12],[47+s*3,144,-7],[48+s*3,99,-5],[51+s*3,74,-4]]);
    cord(rub,color,2.15,[[52+s*3,54,-4],[51+s*3,32,-6],[43+s*3,1,-12],[32+s*3,-24,-17],[19+s*3,-52,-9],[14+s*3,-104,-7]]);
  }
  b.box(amber,51,64,-4,13,23,8,turn(Z,.07));b.box(0xc88105,51,64,-4,14,2,9);
  for(const y of [52,76]) rub.box(tyre,51,y,-4,12,5,9);
  cord(rub,ivory,1.6,[[-43,51,36],[-55,51,35],[-62,54,33],[-66,79,30],[-58,137,23],[-45,195,17],[-30,232,13]],54);
  cord(rub,black,1.85,[[-31,260,0],[-29,228,12],[-27,180,20],[-32,112,32],[-29,90,37],[-19,84,35]]);
}

/** @brief 白色打印腿座与四条碳管长腿，脚套最低点和试飞场地坪共面。 */
function landing({polymer:b,metal:m,rubber:rub,carbon}) {
  sleeve(b,ivory,43,-125,45,4,4,[[0,0,14,14,7],[0,-16,4,4,2]]);
  for(const y of [-103,-146]) collar(b,ivory,0,y,0,43.6,3.62,38,.75,undefined,64);
  for(const s of [-1,1]) for(const k of [-1,1]) {
    b.cylinder(ivory,s*35,-111,k*21,6.3,7.4,26,24);
    collar(m,steel,s*35,-98,k*21,5.72,1.7,3.2,.23,undefined,22);
  }
  b.cylinder(ivory,0,-147,0,44,42,3.5,56);
  // 白色支座前缘的理线扣及回弯的小线尾。
  for(const x of [-17,-11]) {
    b.box(tyre,x,-119,41,3.7,9,3.6,turn(Z,-.2));
    cord(rub,x===-17?0x815334:0xe4d7b1,.58,[[x,-116,42],[x-2,-108,42],[x-4,-98,39],[-10,-92,37],[-7,-86,40]],16);
    m.box(steel,x,-122,43,1.3,1.6,1);
  }
  for(let j=0;j<4;j++) {
    const a=Math.PI/4+j*TAU/4;
    const start=at(a,39,-109), foot=at(a,390,footY+7);
    const point=t=>blend(start,foot,t);
    carbon.beam(0x272931,start,foot,3.25,16);
    b.beam(ivory,start,point(.156),7.2,20);
    const axis=new T.Vector3(...foot).sub(new T.Vector3(...start)).normalize();
    const q=new T.Quaternion().setFromUnitVectors(Y,axis);
    collar(m,0x61707e,...point(.145),7.72,5.2,6.6,.38,q,28);
    collar(b,gray,...point(.155),7.41,3.18,3.7,.48,q,28);
    const norm=new T.Vector3(Math.sin(a)*-axis.y,Math.hypot(axis.x,axis.z),Math.cos(a)*-axis.y);
    const edge=(t,h)=>point(t).map((x,i)=>x+norm.getComponent(i)*h);
    rub.beam(black,edge(.045,7.07),edge(.127,7.07),.8,10);
    bolt(m,edge(.145,7.48),norm,1.45,alloy);
    rub.beam(black,point(.155),point(.168),3.8,16);
    // 腿座的三角加强筋，把管套与带孔圆筒连成一体。
    const gusset=new T.Shape();gusset.moveTo(35,-108);gusset.lineTo(84,-147);gusset.lineTo(34,-148);gusset.closePath();
    const cut=new T.Path();cut.moveTo(47,-125);cut.quadraticCurveTo(47,-123,49,-125);
    cut.lineTo(65,-138);cut.quadraticCurveTo(68,-141,64,-141);cut.lineTo(50,-141);
    cut.quadraticCurveTo(47,-141,47,-138);cut.closePath();gusset.holes.push(cut);
    const web=new T.ExtrudeGeometry(gusset,{depth:5,bevelSize:1,bevelThickness:1,bevelSegments:2});
    web.translate(0,0,-2.5);b.add(web,ivory,0,0,0,[1,1,1],turn(Y,a-Math.PI/2));
    b.beam(ivory,at(a,34,-146),at(a,82,-146),3.1);
    b.beam(ivory,at(a,40,-114),at(a,40,-103),6);
    rub.beam(tyre,point(.968),foot,5.1,18);rub.beam(coal,point(.969),point(.978),5.6,18);
    rub.add(new T.SphereGeometry(7,22,14),0x212226,...foot);
    collar(m,0x5b6976,...point(.969),5.58,1.8,4,.22,q,22);
    screw(m,at(j*Math.PI/2,43,-141),new T.Vector3(Math.sin(j*Math.PI/2),0,Math.cos(j*Math.PI/2)),2.3);
  }
  // 下部黑色镂空护筒、四条纵筋和环箍。
  sleeve(b,0x22242a,36,-191,88,3,4,[[0,0,24,67,11]]);
  for(const y of [-151,-233,-244]) collar(b,black,0,y,0,36.28,3.8,32,.56,undefined,56);
  for(const y of [-154,-230]) collar(m,0x485568,0,y,0,36.19,1,34,.19,undefined,56);
  b.cylinder(black,0,-240,0,36,34,13,52);
  b.cylinder(graphite,0,-247,0,33,28,5,48);
  for(let j=0;j<4;j++) {
    const a=j*TAU/4+Math.PI/4;
    carbon.beam(coal,at(a,36,-147),at(a,36,-242),3.9,14);
    shapePlate(b,black,rounded(14,8,2.35),...at(a,37,-223),10,.54,turn(Y,a));
    screw(m,at(a,42,-223),new T.Vector3(Math.sin(a),0,Math.cos(a)));
  }
  for(let j=0;j<5;j++) cord(rub,[0xba2032,0xe28a30,0x322722,0x17181e,0xd7c4a1][j],1.22,
    [[-9+j*4,-145,13],[-17+j*3,-162,12],[-6+j*3,-185,19],[8+j*3,-211,18],[6+j*3,-236,3]]);
  b.box(tyre,0,-185,-7,28,59,21,turn(Z,-.19));
  b.box(graphite,-1,-190,6,17,42,7,turn(Z,-.31));
  m.beam(steel,[-6,-208,13],[6,-173,13],1.4,12);
  for(const side of [-1,1]) {
    m.cylinder(steel,side*6,-190+side*17.5,13,2.7,2.7,3,12,turn(X,Math.PI/2));
    screw(m,[side*6,-190+side*17.5,15]);
  }
}

const LAMPS=[[-18,-11,37.3,0xff1117],[-18,-15,37.3,0xf62414],[-18,-33,37.3,0xff1821],
  [49,-35.7,33.4,0x0b93ff],[46,-46.6,27,0x18fa79],[31.8,64,31.4,0x23ed89]];

/** @brief 固定叉、外环与内框分属三个刚体，实体和叠影使用相同的显示轴向。 */
export function createCoaxial(tint) {
  const root=new T.Group(),ghost=new T.Group(),paints=finishes(),unit=.001;
  const mount=new T.Group(),twinMount=new T.Group(),ringFrame=new T.Group();
  mount.name='coax-gimbal';twinMount.name='coax-ghost-gimbal';ringFrame.name='coax-outer-ring';
  mount.position.y=twinMount.position.y=-.251;ringFrame.position.y=AXLE*unit;
  root.add(mount,ringFrame);ghost.add(twinMount);
  const hull=buckets(paints);chassis(hull);landing(hull);avionics(hull);upgradeHull(hull);fixedFork(hull);
  mountParts(hull,paints,root,'coax-frame');root.add(indicatorGlow(LAMPS,'coax-indicator-glow'));
  const outer=buckets(paints),head=buckets(paints);outerRing(outer);innerDrive(head);
  mountParts(outer,paints,ringFrame,'coax-trunnion');
  const cradle=new T.Group();cradle.position.y=AXLE*unit-mount.position.y;
  cradle.name='coax-inner-cradle';mount.add(cradle);mountParts(head,paints,cradle,'coax-drive');
  // 远景复用叠影的简化几何，减小地面机位和俯视状态的三角面提交量。
  const low=batch();
  low.cylinder(coal,0,249,0,42,42,43,22);
  low.box(black,0,165,0,60,120,43);low.box(0x184176,0,51,26,77,65,14);
  low.box(black,0,-40,23,48,91,19);low.cylinder(ivory,0,-125,0,42,47,46,22);
  low.cylinder(black,0,-197,0,36,35,100,20);
  for(let j=0;j<4;j++) {
    const a=Math.PI/4+j*TAU/4;
    low.beam(coal,at(a,40,249),at(a,40,-110),4);
    low.beam(black,at(a,39,-109),at(a,390,footY+7),3.8);
    bead(low,tyre,at(a,390,footY+7),7);
  }
  const silhouette=low.mesh(tint);silhouette.scale.setScalar(unit);silhouette.renderOrder=4;ghost.add(silhouette);
  const distant=new T.Mesh(silhouette.geometry,paints.polymer);distant.scale.setScalar(unit);distant.visible=false;
  distant.name='coax-distant';root.add(distant);
  const detail=root.children.filter(obj=>obj!==mount && obj!==distant);
  const spare=batch();spare.cylinder(coal,0,-25,0,19,17,26,20);
  spare.cylinder(alloy,0,-63,0,14,13,50,20);spare.cylinder(steel,0,-101,0,11,6,34,16);
  const outline=spare.mesh(tint);outline.scale.setScalar(unit);outline.renderOrder=4;twinMount.add(outline);
  const rotors=[1,-1].map((sign,i)=>{
    const y=cradle.position.y+HUBS[i]*unit;
    const blades=batch();blades.add(bladePair(sign,108,7,9),0x252933);
    const prop=blades.mesh(paints.carbon);
    prop.name=i?'coax-lower-rotor':'coax-upper-rotor';prop.position.y=y;prop.scale.setScalar(unit);prop.castShadow=true;
    const clamp=batch();bladeGrip(clamp);const grip=clamp.mesh(paints.metal);
    grip.name=prop.name+'-grip';grip.castShadow=true;prop.add(grip);
    const copy=new T.Mesh(bladePair(sign,108,7,9,false),tint);copy.position.y=y;copy.scale.setScalar(unit);copy.renderOrder=4;
    mount.add(prop);twinMount.add(copy);
    const disk=new T.Mesh(new T.RingGeometry(.01,.108,60),new T.MeshBasicMaterial({color:0x243448,transparent:true,depthWrite:false,side:T.DoubleSide}));
    disk.rotation.x=-Math.PI/2;disk.position.y=y;disk.visible=false;mount.add(disk);
    const phase=i?1.92:-.38;
    prop.rotation.y=copy.rotation.y=phase;
    return {sign,phase,prop,copy,disk,index:i,field:i?'rear_pct':'front_pct'};
  });
  let previous;
  const direction=new T.Vector3();
  const pivotRoot=ringFrame.position,pivotLocal=cradle.position,turned=new T.Vector3();
  const innerRotation=new T.Quaternion();
  const rad=x=>Number.isFinite(x)?x*DEG:0;
  function animate(act,t) {
    // @formula 底置推力点 r=(0,0,+l)，Mx=−l·Fy，My=l·Fx。显示基 (Yb,−Zb,−Xb)。@ref MOD-002 §0
    // δroll 正时桨毂在耳轴下方朝机体右摆，朝上的轴向指左。两种记录格式只在此处做一次显示变换。
    const f=rad(act?.roll_deg ?? act?.upper_deg),p=rad(act?.pitch_deg ?? act?.lower_deg);
    direction.set(-Math.sin(f),Math.cos(f)*Math.cos(p),-Math.sin(p)).normalize();
    // @formula Rx(a)Rz(b)·Y = (−sin b,cos a cos b,sin a cos b)。分解既有方向，保持两根耳轴同心。@ref MOD-002 §0
    const yz=Math.hypot(direction.y,direction.z);
    ringFrame.rotation.x=yz>1e-9?Math.atan2(direction.z,direction.y):0;
    innerRotation.setFromAxisAngle(Z,Math.atan2(-direction.x,yz));
    mount.quaternion.multiplyQuaternions(ringFrame.quaternion,innerRotation);
    mount.position.copy(pivotRoot).sub(turned.copy(pivotLocal).applyQuaternion(mount.quaternion));
    twinMount.quaternion.copy(mount.quaternion);twinMount.position.copy(mount.position);
    const dt=t-previous;previous=t;
    for(const {index,field,sign,phase,prop,copy,disk} of rotors) {
      const value=act?.[index?'motor2_pct':'motor1_pct'] ?? act?.[field];
      const level=Number.isFinite(value)?T.MathUtils.clamp(value/100,0,1):0;
      prop.rotation.y=dt>=0 && dt<.5 && level ? (prop.rotation.y+sign*dt*level*32)%TAU : phase;
      copy.rotation.y=prop.rotation.y;disk.visible=level>.025;disk.material.opacity=.19*level;
    }
  }
  function setSpan(span) {
    const far=span>7;
    if(far===distant.visible) return;
    distant.visible=far;
    for(const node of detail) node.visible=!far;
  }
  return {root,ghost,animate,setSpan};
}
