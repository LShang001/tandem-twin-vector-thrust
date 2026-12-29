/**
 * @file airframe-parts.mjs
 * @module LinkHub/数字孪生/展示件
 * @brief 两型机库共用的车削轮廓、压板、内六角、线束与带扭转的有厚度桨叶。
 * @frame 显示基 (y_A,−z_A,−x_A)，局部 +Y 向上。@ref MOD-002 §0
 * @units mm、rad。外观为照片近似，不定义飞行参数。
 */
import * as T from '/twin-assets/three/three.module.js';
import {batch} from './scenery.mjs';

export const X=new T.Vector3(1,0,0), Y=new T.Vector3(0,1,0), Z=new T.Vector3(0,0,1);
export const turn=(axis,a)=>new T.Quaternion().setFromAxisAngle(axis,a);
export const at=(a,r,y)=>[r*Math.sin(a),y,r*Math.cos(a)];
export const mix=(a,b,t)=>a.map((v,i)=>v+(b[i]-v)*t);
export const zAxis=turn(X,Math.PI/2), xAxis=turn(Z,-Math.PI/2);
export const TAU=2*Math.PI;

/** @brief 回转截面按内下、外下、外上、内上的顺序。保留内孔，边缘以窄斜面过渡。 */
export function turned(b,c,x,y,z,profile,n=40,q) {
  const points=profile.map(p=>new T.Vector2(...p));
  const g=new T.LatheGeometry(points,n);
  b.add(g,c,x,y,z,[1,1,1],q);
}
export function collar(b,c,x,y,z,r,h,hole,bevel=.28,q,n=40) {
  const e=Math.min(bevel,(r-hole)*.4,h*.36),a=h/2;
  turned(b,c,x,y,z,[[hole,-a+e],[hole+e,-a],[r-e,-a],[r,-a+e],[r,a-e],
    [r-e,a],[hole+e,a],[hole,a-e],[hole,-a+e]],n,q);
}
export function shapePlate(b,c,path,x,y,z,depth,bevel=.25,q,steps=4) {
  const g=new T.ExtrudeGeometry(path,{depth:depth-2*bevel,bevelEnabled:bevel>0,
    bevelThickness:bevel,bevelSize:bevel,bevelSegments:2,curveSegments:steps});
  g.translate(0,0,bevel-depth/2);b.add(g,c,x,y,z,[1,1,1],q);
}
export function rounded(w,h,r,x=0,y=0,shape=new T.Shape()) {
  const a=x-w/2,b=y-h/2,d=x+w/2,e=y+h/2;
  shape.moveTo(a+r,b);shape.lineTo(d-r,b);shape.quadraticCurveTo(d,b,d,b+r);
  shape.lineTo(d,e-r);shape.quadraticCurveTo(d,e,d-r,e);shape.lineTo(a+r,e);
  shape.quadraticCurveTo(a,e,a,e-r);shape.lineTo(a,b+r);shape.quadraticCurveTo(a,b,a+r,b);
  shape.closePath();return shape;
}
export function bore(path,x,y,r) {
  // 用首点精确闭合，避免 sin(2π) 余量给挤压面留下两个几乎重合的顶点。
  const cut=new T.Path(),n=r>3?32:16;cut.moveTo(x+r,y);
  for(let i=1;i<n;i++) cut.lineTo(x+r*Math.cos(TAU*i/n),y-r*Math.sin(TAU*i/n));
  cut.closePath();path.holes.push(cut);
}
export function lead(b,c,r,points,steps=20) {
  const path=new T.CatmullRomCurve3(points.map(p=>new T.Vector3(...p)));
  b.add(new T.TubeGeometry(path,steps,r,8,false),c);
}
/** @brief 从基面向法线方向伸出的圆头螺钉和深色六角凹口。 */
export function bolt(b,p,axis=Z,r=1.6,c=0xa7b2bf) {
  const q=new T.Quaternion().setFromUnitVectors(Y,axis);
  const point=t=>p.map((x,i)=>x+axis.getComponent(i)*t*r);
  b.cylinder(c,...point(.24),r,r,.50*r,16,q);
  b.cylinder(c,...point(.59),r*.76,r,.21*r,16,q);
  b.cylinder(0x20232b,...point(.699),r*.46,r*.46,.025*r,6,q);
}
export function buckets(paints) {
  return Object.fromEntries(Object.keys(paints).map(k=>[k,batch()]));
}
export function mountParts(bins,paints,parent,title) {
  for(const [name,b] of Object.entries(bins)) {
    const mesh=b.mesh(paints[name]);
    if(!mesh.geometry.attributes.position.count) continue;
    mesh.scale.setScalar(.001);mesh.name=`${title}-${name}`;
    mesh.castShadow=mesh.receiveShadow=true;parent.add(mesh);
  }
}

/** @brief 桨叶局部形状用圆弧过渡到窄根，最大弦长在中外段，翼尖后掠。
 * @formula 径向站位 t=(1−cos πs)/2，正反手性只改变扭角与后掠方向。
 * @ref MOD-002 §0。仅供近景辨认轮廓，非气动翼型数据。 */
export function bladePair(sign,radius,root,halfChord,detail=true) {
  const n=detail?52:14,k=detail?20:8,vertices=[],indices=[];
  for(const side of [-1,1]) {
    const start=vertices.length/3;
    for(let j=0;j<=n;j++) {
      const t=.5-.5*Math.cos(Math.PI*j/n), r=root+t*(radius-root);
      const width=halfChord*(.36+.69*Math.sin(Math.PI*t**.85)**1.24+.13*t)*Math.sqrt(1-.997*t**24);
      const pitch=sign*(.49-.36*t), sweep=sign*halfChord*(1.21*t*t-.70*t);
      for(let l=0;l<k;l++) {
        const a=TAU*l/k, u=Math.cos(a), v=Math.sin(a);
        const chord=width*u, thick=width*((.095+.11*(1-t)**6)*v*(1+.29*u)+.067*(1-u*u));
        vertices.push(side*r,chord*Math.sin(pitch)+thick*Math.cos(pitch),
          side*(chord*Math.cos(pitch)-thick*Math.sin(pitch)+sweep));
        if (!j) continue;
        const i=start+j*k+l, next=start+j*k+(l+1)%k;
        indices.push(i-k,i,next, i-k,next,next-k);
      }
    }
    for(const tip of [false,true]) {
      const ringStart=tip?start+n*k:start,cap=vertices.length/3;
      for(let j=0;j<k;j++) {
        const i=3*(ringStart+j);vertices.push(vertices[i],vertices[i+1],vertices[i+2]);
      }
      for(let j=1;j<k-1;j++) {
        if(tip) indices.push(cap,cap+j+1,cap+j);
        else indices.push(cap,cap+j,cap+j+1);
      }
    }
  }
  const geo=new T.BufferGeometry();geo.setAttribute('position',new T.Float32BufferAttribute(vertices,3));
  geo.setIndex(indices);geo.computeVertexNormals();return geo;
}
