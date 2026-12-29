/**
 * @file vehicle.mjs
 * @module LinkHub/数字孪生/机型视图
 * @brief 构造三种悬停构型的机体、活动摆座、桨和估计叠影。
 * @details 同一刚体只合并一次。真值和估计共用几何与同一组执行器数据，
 *          根节点的位置与姿态交给场景设置。所有尺寸仅用于外观展示。
 * @theory 摆角的几何方向见 MOD-002 §0、TandemVec_Propulsion.h、coaxial_dynamics_model.h。
 * @frame 存档系 {A} 的机体用显示基 (y_A,−z_A,−x_A) 建模，悬停零姿态朝上。
 * @units 米、秒、度、百分比，内部角度 rad。
 * @note 油门动画表达相对快慢。没有转速、桨相位或四片舵各自的位置测量。
 */
import * as THREE from '/twin-assets/three/three.module.js';
import {batch, GROUND} from './scenery.mjs';
import {createTandem} from './tandem.mjs';
import {createCoaxial} from './coaxial.mjs';

const PI = Math.PI, TAU = 2*PI;
const white = 0xf2f6f8, carbon = 0x1c2631, black = 0x101721, titanium = 0x708297;
const silver = 0xabbccd, orange = 0xff621d, brass = 0xe59845;
const Y = new THREE.Vector3(0,1,0);
const turn = (axis, angle) => new THREE.Quaternion().setFromAxisAngle(axis, angle);
const lathe = profile => new THREE.LatheGeometry(profile.map(([r,h]) => new THREE.Vector2(r,h)), 36);

/** @brief 单涵道机型的四组支撑。 */
function edfLanding(b) {
  const {beam,cylinder}=b, r=.143, footRadius=.248;
  for (let j=0; j<4; j++) {
    const angle = j*PI/2 + PI/4;
    const at = (d,h) => [d*Math.cos(angle),h,d*Math.sin(angle)];
    const joint = at(footRadius*.83, -.225);
    const boot = at(footRadius,GROUND+.024);
    beam(carbon,at(r,-.049),joint,.0095);
    beam(titanium,at(r,-.09),at(footRadius*.89, -.261),.004);
    beam(carbon,joint,boot,.008);
    beam(silver,at(r,.025),joint,.0045);
    cylinder(orange,...joint,.013,.013,.036,10);
    cylinder(black,...boot,.018,.026,.026,14);
    cylinder(titanium,...at(footRadius,GROUND+.006),.028,.029,.012,14);
    beam(orange,at(footRadius*.968,GROUND+.072),at(footRadius*.982,GROUND+.047),.009);
    cylinder(j<2 ? 0xea3c2c : 0x17e3bd,...at(r+.008,.016),.009,.009,.018,8);
  }
}

/** @brief 单涵道内部扇叶。 */
function blades(radius, count, sign) {
  const b = batch(), positions = [], indices = [];
  for (let k=0; k<count; k++) {
    const a = k*TAU/count, ca=Math.cos(a), sa=Math.sin(a);
    const start = positions.length/3;
    for (let j=0; j<=10; j++) {
      const f = j*.1, d = radius*(.065+.935*f);
      const width = radius*(.128) * (.57+.62*Math.sin(PI*f));
      for (const edge of [-1,1]) {
        const sweep = width*edge + sign*radius*.078*f*f;
        positions.push(ca*d+sa*sweep,sign*width*edge*(.58-.46*f),ca*sweep-sa*d);
      }
      if (!j) continue;
      const i = start+2*j;
      indices.push(i-2,i-1,i,i-1,i+1,i);
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position',new THREE.Float32BufferAttribute(positions,3));
  geo.setIndex(indices);
  geo.computeVertexNormals();
  b.add(geo,carbon);
  return b;
}

/** @brief 绘制单涵道的卷边进气口、内壁、出口十字舵片和独立支撑。 */
function duct(b) {
  b.add(lathe([[.095,-.182],[.126,-.115],[.143,.076],[.151,.144],[.154,.155],
    [.151,.164],[.142,.17],[.134,.168],[.129,.162],[.125,.146],[.123,.12]]),white);
  b.add(lathe([[.123,.12],[.117,.055],[.106,-.108],[.09,-.174],[.095,-.182]]),carbon);
  b.add(lathe([[.144,.047],[.151,.105],[.151,.117],[.148,.117]]),orange);
  b.add(lathe([[.106,-.177],[.123,-.145],[.127,-.11]]),titanium);
  for (let j=0; j<4; j++) {
    const a=j*PI/2, c=Math.cos(a), s=Math.sin(a);
    b.box(carbon,c*.14,-.003,-s*.14,.031,.149,.054,turn(Y,a));
    b.box(j===1? orange : silver,c*.157,.01,-s*.157,.004,.083,.044,turn(Y,a));
    b.beam(titanium,[0,.045,0],[c*.125,.045,-s*.125],.006);
    b.box(black,c*.05,-.186,-s*.05,.089,.078,.008,turn(Y,a));
    b.beam(brass,[c*.09,-.188,-s*.09],[c*.119,-.188,-s*.119],.007);
  }
  b.cylinder(carbon,0,.066,0,.033,.027,.091,24);
  b.cylinder(silver,0,.119,0,.02,.034,.023,24);
  b.cylinder(orange,0,.137,0,.005,.021,.015,24);
}

/** @brief 创建指定机型。复用实体的几何作为半透明橙色轮廓，避免高面数线框干扰主机。 */
export function createVehicle(kind) {
  const tint = new THREE.ShaderMaterial({
    transparent: true,
    vertexShader: `
      varying float rim;
      void main() {
        vec4 p = modelViewMatrix*vec4(position,1.);
        rim = 1.-abs(dot(normalize(normalMatrix*normal),normalize(p.xyz)));
        gl_Position = projectionMatrix*p;
      }`,
    fragmentShader: `
      varying float rim;
      void main() {
        gl_FragColor = vec4(1.,.31,.016,.21+.61*rim*rim);
        #include <colorspace_fragment>
      }`,
  });
  if (kind==='coaxial') return createCoaxial(tint);
  if (kind==='tandem') return createTandem(tint);
  const root = new THREE.Group(), ghost = new THREE.Group();
  const paint = new THREE.MeshPhongMaterial({vertexColors:true, specular:0x515c69,
    shininess:37, side:THREE.DoubleSide});
  const moving = [], rotors = [];
  function part(b, parent = root, copyParent = ghost, y = 0) {
    const mesh = b.mesh(paint);
    const copy = new THREE.Mesh(mesh.geometry,tint);
    mesh.castShadow = true;
    mesh.position.y = copy.position.y = y;
    copy.renderOrder = 4;
    parent.add(mesh); copyParent.add(copy);
    moving.push([mesh,copy]);
    return [mesh,copy];
  }

  function rotor(parent, copyParent, y, radius, sign, field) {
    const [prop] = part(blades(radius,11,sign),parent,copyParent,y);
    const disk = new THREE.Mesh(new THREE.RingGeometry(.025,radius,48),
      new THREE.MeshBasicMaterial({color:0x6f8da5,transparent:true,depthWrite:false,side:THREE.DoubleSide}));
    disk.rotation.x=-PI/2;
    disk.position.y=y;
    parent.add(disk);
    rotors.push({prop,disk,sign,field});
  }

  const hull = batch();
  edfLanding(hull);duct(hull);
  rotor(root,ghost,.102,.12,1,'front_pct');
  part(hull);

  let lastT;
  function animate(act,t) {
    // 跳转或倒放后重新起相，不能让绝对时间乘瞬时油门造成桨倒转或暂停抖动。
    const dt = t-lastT;
    for (const {prop,disk,sign,field} of rotors) {
      const value = act?.[field];
      const level = Number.isFinite(value) ? THREE.MathUtils.clamp(value/100,0,1) : 0;
      if (dt>=0 && dt<.5) prop.rotation.y = (prop.rotation.y+sign*dt*level*31)%TAU;
      else prop.rotation.y = 0;
      disk.visible = level>.02;
      disk.material.opacity = .21*level;
    }
    lastT=t;
    if (ghost.visible) for (const [part,copy] of moving) copy.quaternion.copy(part.quaternion);
  }
  return {root,ghost,animate};
}
