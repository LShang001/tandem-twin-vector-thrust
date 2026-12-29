/**
 * @file twin_scene.mjs
 * @module LinkHub/数字孪生/场景测试
 * @brief 检查显示基、机型、缺测断线、相机、规划和资源回收。
 * @details 在 Node 中把浏览器静态路径解析到仓库的 Three.js，使用真实几何、
 *          四元数、相机和投影矩阵。只替换浏览器画布和 GPU 提交。
 * @theory 3-2-1 姿态方向及正交基投影见 MOD-002 §0 和 §3。
 * @frame 存档系 {A}、惯性系 {I} NED、Three (E,−D,−N)。
 * @units 米、秒、度。
 */
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {registerHooks} from 'node:module';
import * as THREE from '../../web/vendor/three-r170/three.module.js';

const library = new URL('../../web/vendor/three-r170/three.module.js',import.meta.url);
const hook = registerHooks({
  resolve(id,ctx,next) {
    if(id==='/twin-assets/three/three.module.js') return {url:library.href,shortCircuit:true};
    return next(id,ctx);
  },
});
const {createScene}=await import('../web/js/twin/scene.mjs');
hook.deregister();

/** @brief 检查向量数值，用容差吸收旋转和单精度顶点引入的舍入误差。 */
function checkVector(actual, expected, tolerance=1e-6) {
  const error = actual.distanceTo(new THREE.Vector3(...expected));
  assert.ok(error<tolerance,`实际 ${actual.toArray()}，期望 ${expected}，误差 ${error}`);
}

/** @brief 注入不访问 GPU 的渲染器，共用生产入口的挂载、交互和销毁路径。 */
function fixture(t) {
  const canvas=Object.assign(new EventTarget(),{
    style:{}, setAttribute(){}, setPointerCapture(){}, remove(){this.removed=true;},
  });
  const state={frames:0,disposed:0};
  const renderer={
    domElement:canvas,shadowMap:{},
    setDrawingBufferSize(w,h,ratio) {state.size=[w,h,ratio];},
    render(scene,camera) {
      scene.updateMatrixWorld();
      camera.updateMatrixWorld();
      state.scene=scene; state.camera=camera; state.frames++;
    },
    dispose(){state.disposed++;},
  };
  const container={clientWidth:960,clientHeight:540,appendChild(el){assert.equal(el,canvas);}};
  const ctx = new Proxy({}, {get:()=>()=>{}});
  const previous=globalThis.document;
  let view;
  try {
    globalThis.document={createElement:()=>({getContext:()=>ctx})};
    view=createScene(container,renderer);
  } finally {
    if(previous===undefined) delete globalThis.document;
    else globalThis.document=previous;
  }
  t.after(()=>view.dispose());
  const lookup=name=>state.scene.getObjectByName(name);
  const dispatch=(type,fields)=>canvas.dispatchEvent(Object.assign(new Event(type,{cancelable:true}),fields));
  return {view,state,lookup,dispatch,container,canvas};
}

const frame=(truth,estimate=null,vehicle='tandem')=>({t:1,vehicle,truth,estimate});
const pose=(p=[1,2,-3],rpy=[0,0,0])=>({p,rpy});

test('共轴实物外观下置双桨、四足接地，近景和窄屏都能看到整机',t=>{
  const {view,state,container,lookup}=fixture(t);
  view.setCamera('profile');
  const root=view.inspectModel(0,false);
  const upper=lookup('coax-upper-rotor'),lower=lookup('coax-lower-rotor');
  assert.equal(upper.parent,lower.parent);
  const u=upper.getWorldPosition(new THREE.Vector3()),l=lower.getWorldPosition(new THREE.Vector3());
  assert.ok(l.y<u.y && u.y<-.25 && u.x===l.x && u.z===l.z);
  const before=[upper.rotation.y,lower.rotation.y];
  view.inspectModel(.05,true);
  assert.ok(upper.rotation.y>before[0] && lower.rotation.y<before[1]);
  view.inspectModel(.1,false);
  assert.deepEqual([upper.rotation.y,lower.rotation.y],before);
  for(const [width,height] of [[1068,790],[370,557],[816,522]]) {
    container.clientWidth=width;container.clientHeight=height;
    view.inspectModel(.2,false);
    let left=1,right=-1,minY=1,maxY=-1;
    const feet=new Set(),v=new THREE.Vector3();
    root.traverseVisible(node=>{
      if(!node.isMesh) return;
      const positions=node.geometry.attributes.position;
      for(let i=0;i<positions.count;i++) {
        v.fromBufferAttribute(positions,i).applyMatrix4(node.matrixWorld);
        assert.ok(v.y>=-.42001);
        if(v.y<-.41999) feet.add(`${Math.sign(v.x)},${Math.sign(v.z)}`);
        v.project(state.camera);
        left=Math.min(left,v.x);right=Math.max(right,v.x);minY=Math.min(minY,v.y);maxY=Math.max(maxY,v.y);
      }
    });
    assert.equal(feet.size,4);
    assert.ok(Math.max(-left,right,-minY,maxY)<.97,JSON.stringify({width,height,left,right,minY,maxY}));
  }
  view.setCamera('top');view.render(frame(pose(),null,'coaxial'));
  assert.equal(lookup('coax-distant').visible,true);
  view.setCamera('follow');view.render(frame(pose(),null,'coaxial'));
  assert.equal(lookup('coax-distant').visible,false);
});

test('导出 GLB 含独立摆座和两个转子，无叠影、支撑场地或远景替身',async t=>{
  const {view}=fixture(t);
  const {exportModel}=await import('../web/js/twin/export-model.mjs');
  view.setCamera('rotors');const root=view.inspectModel(.01,true);
  const file=await exportModel(root).arrayBuffer(), head=new DataView(file);
  assert.equal(head.getUint32(0,true),0x46546c67);assert.equal(head.getUint32(8,true),file.byteLength);
  const size=head.getUint32(12,true),doc=JSON.parse(new TextDecoder().decode(new Uint8Array(file,20,size)));
  assert.equal(doc.buffers[0].byteLength,file.byteLength-28-size);
  const names=doc.nodes.map(n=>n.name);
  assert.ok(names.includes('coax-upper-rotor') && names.includes('coax-lower-rotor') && names.includes('coax-gimbal'));
  assert.ok(!names.some(name=>/distant|estimate|outline/.test(name)));
  for(const v of doc.bufferViews) assert.ok(v.byteOffset%4===0 && v.byteOffset+v.byteLength<=doc.buffers[0].byteLength);
});

test('NED 位置、悬停零姿态和绕存档系三轴的正方向', t=>{
  const {view,lookup}=fixture(t);
  view.render(frame(pose([18,-4,-9])));
  const body=lookup('tandem');
  checkVector(body.position,[-4,9,-18]);
  const rotate=(v,expected)=>checkVector(new THREE.Vector3(...v).applyQuaternion(body.quaternion),expected);
  rotate([0,1,0],[0,1,0]);
  view.render(frame(pose(null,[90,0,0])));
  checkVector(body.position,[0,0,0]);
  rotate([0,1,0],[1,0,0]);
  view.render(frame(pose(null,[0,90,0])));
  rotate([0,1,0],[0,0,1]);
  view.render(frame(pose(null,[0,0,90])));
  rotate([0,0,-1],[1,0,0]);
  view.render(frame(pose(null,[90,0,90])));
  rotate([0,1,0],[0,0,1]);
});

test('真值、叠影和无姿态位置分别显示，缺少角度时不沿用旧机身', t=>{
  const {view,lookup}=fixture(t);
  view.render(frame(pose(),pose([5,4,-2])));
  const solid=lookup('tandem'), ghost=lookup('tandem-estimate');
  assert.ok(solid.visible && ghost.visible);
  checkVector(ghost.position,[4,2,-5]);
  let shared=0;
  solid.traverseVisible(part=>{
    if(!part.isMesh || part.material.transparent) return;
    const copy=ghost.getObjectByName(part.name+'-estimate');
    assert.ok(copy?.isMesh,part.name);assert.equal(copy.geometry,part.geometry);
    assert.equal(copy.material.transparent,true);shared++;
  });
  assert.ok(shared>0);
  view.render(frame(null,pose([2,3,-1])));
  assert.ok(solid.visible && !ghost.visible);
  checkVector(solid.position,[3,1,-2]);
  for (const rpy of [null,[0,null,0],[4,NaN,0],[0,0,Infinity],[0,0],['0',0,0]]) {
    view.render(frame(pose([3,4,-5],rpy)));
    assert.ok(!solid.visible && !ghost.visible);
    const mark=lookup('truth-point');
    assert.ok(mark.visible);
    checkVector(mark.position,[4,5,-3]);
  }
  view.render(null,[]);
  assert.ok(!solid.visible && !ghost.visible);
});

test('单涵道 HIL 只提供高度时允许升降，不生成定位、虚假轨迹或错位叠影',t=>{
  const {view,lookup}=fixture(t);
  const hil=d=>frame(null,pose([null,null,d]),'edf');
  view.render(hil(-8),[hil(-1),hil(-8)]);
  const edf=lookup('edf'), ghost=lookup('edf-estimate');
  checkVector(edf.position,[0,8,0]);
  assert.equal(lookup('estimate-path').geometry.instanceCount,0);
  view.render(frame(pose([57,120,-8]),hil(-7.8).estimate,'edf'));
  assert.ok(edf.visible && !ghost.visible);
  checkVector(edf.position,[120,8,-57]);
  view.render(frame(pose([null,null,-9.1]),hil(-9).estimate,'edf'));
  assert.ok(edf.visible && ghost.visible);
  checkVector(ghost.position,[0,9,0]);
});

test('双摆、共轴和涵道区分执行器方向，时钟冻结时叶片停止', t=>{
  const {view,lookup}=fixture(t);
  const act={front_pct:50,rear_pct:75,upper_deg:10,lower_deg:-5};
  const show=(kind,time)=>view.render({...frame(pose(),null,kind),t:time,act});
  show('tandem',1);
  const [upper,lower]=lookup('tandem').children;
  assert.ok(Math.abs(upper.rotation.z+Math.PI/18)<1e-9);
  assert.ok(Math.abs(lower.rotation.x+Math.PI/36)<1e-9);
  show('tandem',1.05);
  const phase=upper.children[0].rotation.y;
  assert.ok(phase>0 && lower.children[0].rotation.y<0);
  show('tandem',1.05);
  assert.equal(upper.children[0].rotation.y,phase);
  show('coaxial',1);
  const axis=new THREE.Vector3(0,1,0).applyQuaternion(lookup('coaxial').children[0].quaternion);
  assert.ok(axis.x<0 && axis.y>0 && axis.z>0);
  assert.equal(lookup('tandem').visible,false);
  show('edf',1);
  assert.ok(lookup('edf').visible && !lookup('coaxial').visible);
  for (const kind of ['edf','coaxial','tandem']) {
    lookup(kind).traverse(obj=>{
      if (!obj.geometry) return;
      for(const attr of Object.values(obj.geometry.attributes)) assert.ok(attr.array.every(Number.isFinite));
    });
  }
});

test('TVC 摆座绕双轴耳轴交点转动，固定耳板保留在机身', t=>{
  const {view,lookup}=fixture(t);
  view.setCamera('rotors');
  view.render({t:1,vehicle:'coaxial',truth:{p:[0,0,0],rpy:[0,0,0]},act:{front_pct:30,rear_pct:40,upper_deg:10,lower_deg:-5}},[],true);
  const gimbal=lookup('coax-gimbal');
  assert.ok(gimbal.quaternion.angleTo(new THREE.Quaternion())>.1,'摆座应有明显摆动');
  // 旧模型局部原点在电机顶部；真实耳轴交点在局部 y=−29.3 mm。世界点不随摆角漂移。
  const pivot=new THREE.Vector3(0,-.0293,0).applyQuaternion(gimbal.quaternion).add(gimbal.position);
  checkVector(pivot,[0,-.2803,0],1e-6);
  assert.ok(gimbal.position.distanceTo(new THREE.Vector3(0,-.251,0))>1e-4,'摆座位置应绕耳轴补偿');
});

test('底置共轴正滚转使桨毂向机体右摆，正俯仰方向不变，实体与叠影同向',t=>{
  const {view,lookup}=fixture(t);
  for(const roll of [-10,0,10]) for(const pitch of [-6,0,6]) for(const yaw of [0,90,-135]) {
    const body={p:[3,-1,-4],rpy:[8,-7,yaw]};
    const act={roll_deg:roll,pitch_deg:pitch,motor1_pct:36,motor2_pct:38};
    view.render({...frame(body,body,'coaxial'),act});
    const root=lookup('coaxial');
    const mount=lookup('coax-gimbal');
    const pivot=lookup('coax-outer-ring').getWorldPosition(new THREE.Vector3());
    const center=root.worldToLocal(pivot.clone());
    for (const id of ['coax-upper-rotor','coax-lower-rotor']) {
      const rotor=lookup(id);
      const v=root.worldToLocal(rotor.getWorldPosition(new THREE.Vector3())).sub(center);
      // 只以可见桨毂和固定耳轴为准。机体显示基 +X 向右、+Z 向后，桨毂位于铰点下方。
      assert.ok(v.y<0);
      assert.ok(roll===0?Math.abs(v.x)<1e-6:v.x*roll>0, '桨毂横移与滚转指令反向');
      assert.ok(pitch===0?Math.abs(v.z)<1e-6:v.z*pitch>0, '俯仰通道不应随滚转翻转');
    }
    const axis=new THREE.Vector3(0,1,0).applyQuaternion(mount.quaternion);
    // 底置推力点 r=(0,0,+l)，机体 FRD 的 Mx=−l·Fy，My=l·Fx。
    assert.ok(roll===0 || -axis.x*roll>0);
    assert.ok(pitch===0 || -axis.z*pitch>0);
    assert.ok(mount.quaternion.angleTo(lookup('coax-ghost-gimbal').quaternion)<1e-6);
    assert.deepEqual(body.rpy,[8,-7,yaw]);
    assert.equal(act.roll_deg,roll);
  }
});

test('共轴外环只绕第一根轴转，内座两端在复合角下始终对准前后轴承',t=>{
  const {view,lookup}=fixture(t);
  view.setCamera('rotors');
  for(const [u,l] of [[0,0],[10,0],[0,10],[-8,8],[9,-11]]) {
    view.render({...frame(pose([0,0,0]),null,'coaxial'),act:{upper_deg:u,lower_deg:l}},[],true);
    const outer=lookup('coax-outer-ring'),inner=lookup('coax-inner-cradle');
    for(const s of [-1,1]) {
      checkVector(outer.localToWorld(new THREE.Vector3(.032*s,0,0)),[.032*s,-.2803,0]);
      const local=new THREE.Vector3(0,0,s*.025);
      checkVector(inner.localToWorld(local.clone()),outer.localToWorld(local).toArray());
    }
    const f=u*Math.PI/180,p=l*Math.PI/180;
    const target=new THREE.Vector3(-Math.sin(f),Math.cos(f)*Math.cos(p),-Math.sin(p)).normalize();
    checkVector(new THREE.Vector3(0,1,0).transformDirection(inner.matrixWorld),target.toArray());
  }
});

test('纵列双发三脚接地、窄屏完整取景，切型时静止机库不复用旧模型',t=>{
  const {view,lookup,state,container}=fixture(t);
  view.setCamera('profile');view.inspectModel(0,false);
  for(const [width,height] of [[1068,790],[370,557],[816,522]]) {
    container.clientWidth=width;container.clientHeight=height;
    const root=view.inspectModel(.2,false,'tandem'),feet=new Set(),v=new THREE.Vector3();
    assert.equal(root,lookup('tandem'));assert.equal(lookup('coaxial').visible,false);
    let extent=0;
    root.traverseVisible(o=>{
      if(!o.isMesh) return;
      const p=o.geometry.attributes.position;
      for(let i=0;i<p.count;i++) {
        v.fromBufferAttribute(p,i).applyMatrix4(o.matrixWorld);
        assert.ok(v.y>=-.42001);
        if(v.y<-.41999) feet.add(`${Math.round(v.x*1000)},${Math.round(v.z*1000)}`);
        v.project(state.camera);extent=Math.max(extent,Math.abs(v.x),Math.abs(v.y));
      }
    });
    assert.equal(feet.size,3);assert.ok(extent<.97,`${width}×${height} 取景 ${extent}`);
  }
  assert.equal(view.inspectModel(.3,false,'coaxial'),lookup('coaxial'));
  assert.equal(lookup('tandem').visible,false);
});

test('纵列上下摆头正交，主动轮反向跟随，慢转与 TVC 独立，导出只含选中机体',async t=>{
  const {view,lookup}=fixture(t);
  view.setCamera('battery');const root=view.inspectModel(1,false,'tandem',true);
  const upper=lookup('tandem-upper-gimbal'),lower=lookup('tandem-lower-gimbal');
  assert.ok(Math.abs(upper.rotation.z)>.1 && Math.abs(lower.rotation.x)>.1);
  for(const [side,angle] of [['upper',upper.rotation.z],['lower',lower.rotation.x]]) {
    const servo=lookup(`tandem-${side}-pinion`);
    assert.ok(Math.abs(servo.rotation.z*24+angle*32)<1e-9);
    assert.equal(lookup(`tandem-${side}-rotor`).rotation.y,0);
  }
  view.inspectModel(1.05,true,'tandem',false);
  assert.ok(!upper.rotation.z && !lower.rotation.x);
  assert.ok(lookup('tandem-upper-rotor').rotation.y>0 && lookup('tandem-lower-rotor').rotation.y<0);
  view.inspectModel(1.1,false,'tandem');
  const {exportModel}=await import('../web/js/twin/export-model.mjs');
  const file=await exportModel(root).arrayBuffer(),size=new DataView(file).getUint32(12,true);
  const doc=JSON.parse(new TextDecoder().decode(new Uint8Array(file,20,size)));
  const names=doc.nodes.map(n=>n.name);
  for(const s of ['upper','lower']) for(const k of ['gimbal','pinion','rotor']) assert.ok(names.includes(`tandem-${s}-${k}`));
  assert.ok(!names.some(n=>/coax|estimate|outline|distant/.test(n)));
});

test('拆桨只影响纵列机库当前快照，回放和估计叠影仍然有桨',async t=>{
  const {view,lookup}=fixture(t);
  const {exportModel}=await import('../web/js/twin/export-model.mjs');
  view.setCamera('battery');view.inspectModel(0,false,'tandem');
  const root=view.inspectModel(0,false,'tandem',false,true);
  for(const side of ['lower','upper']) {
    assert.equal(lookup(`tandem-${side}-rotor-blades`).visible,false);
    assert.equal(lookup(`tandem-${side}-rotor-cap`).visible,false);
    assert.equal(lookup(`tandem-${side}-bell-metal`).visible,true);
  }
  const file=await exportModel(root).arrayBuffer(),size=new DataView(file).getUint32(12,true);
  const doc=JSON.parse(new TextDecoder().decode(new Uint8Array(file,20,size)));
  assert.ok(!doc.nodes.some(o=>/rotor-(blades|cap)/.test(o.name)));
  view.setCamera('follow');view.render(frame(pose(),pose()));
  for(const suffix of ['','-estimate']) for(const side of ['lower','upper']) {
    assert.equal(lookup(`tandem-${side}-rotor-blades${suffix}`).visible,true);
    assert.equal(lookup(`tandem-${side}-rotor-cap${suffix}`).visible,true);
  }
});

test('历史缓冲复用，空帧、不完整位置、重复点均不跨段连线', t=>{
  const {view,lookup}=fixture(t);
  const a=frame(pose([1,2,-3]),pose([1,2,-3])), b=frame(pose([2,2,-3]),pose([2,2,-3]));
  view.render(a,[a,b,null,a,a,frame(pose([1,null,-3])),b]);
  const path=lookup('truth-path').geometry;
  const data=path.attributes.first.data;
  assert.equal(path.instanceCount,1);
  assert.deepEqual(Array.from(data.array.subarray(0,8)),[2,3,-2,0,2,3,-1,1]);
  assert.equal(lookup('estimate-path').geometry.instanceCount,1);
  assert.equal(lookup('truth-path').material.uniforms.period.value,0);
  assert.ok(lookup('estimate-path').material.uniforms.period.value>0);
  view.render(a,Array.from({length:1200},(_,i)=>frame(pose([i,2,-3]))));
  assert.equal(path.instanceCount,1199);
  assert.equal(path.attributes.first.data,data);
  view.render(a,[a]);
  assert.equal(lookup('truth-path').visible,false);
});

test('一万点规划、起终点、无机体游标和横竖屏完整俯视',t=>{
  const {view,lookup,state,container}=fixture(t);
  const points=Array.from({length:10000},(_,i)=>[i*.08,170*Math.sin(i/1100),-i*.003]);
  view.setReference(points);
  view.render({reference:{p:[33,-7,-4]}});
  assert.equal(lookup('tandem'),undefined);
  const cursor=lookup('reference-point');
  checkVector(cursor.position,[-7,4,-33]);
  checkVector(cursor.position.clone().project(state.camera).setZ(0),[0,0,0]);
  assert.equal(lookup('reference-path').geometry.instanceCount,9999);
  assert.ok(lookup('reference-start').visible && lookup('reference-end').visible);
  view.setCamera('top');
  for (const width of [960,180]) {
    container.clientWidth=width;
    view.render({reference:{p:points[3500]}});
    const pt=new THREE.Vector3();
    for (const [n,e,d] of points) {
      pt.set(e,-d,-n).project(state.camera);
      assert.ok(Math.abs(pt.x)<.87 && Math.abs(pt.y)<.87 && Math.abs(pt.z)<1);
    }
  }
  view.render(frame(pose()));
  assert.equal(cursor.visible,false);
  const current=lookup('truth-point');
  assert.ok(current.visible);
  assert.equal(current.material.depthTest,false);
  for(const key of ['truth-path','estimate-path','reference-path','reference-start','reference-end']) {
    assert.ok(current.renderOrder>lookup(key).renderOrder);
  }
  view.setCamera('follow');
  view.render(frame(pose()));
  assert.equal(current.visible,false);
  view.setReference([]);
  assert.equal(lookup('reference-path').visible,false);
  view.setReference(points);
  view.reset();
  assert.ok(!lookup('reference-start').visible && !lookup('reference-end').visible);
  assert.equal(lookup('reference-path').geometry.instanceCount,0);
});

test('相机交互可复位，缩放与零尺寸容器恢复，重复销毁只释放一次',t=>{
  const {view,state,container,dispatch,canvas}=fixture(t);
  const draw=()=>view.render(frame(pose([0,0,0])));
  const positions=new Set();
  for(const mode of ['ground','top','orbit','follow']) {
    view.setCamera(mode); draw();
    positions.add(state.camera.position.toArray().join(','));
  }
  assert.equal(positions.size,4);
  const initial=state.camera.position.clone();
  const touch=(type,id,x)=>dispatch(type,{button:0,pointerId:id,clientX:x,clientY:120});
  touch('pointerdown',1,100); touch('pointermove',1,150); draw();
  assert.ok(state.camera.position.x<initial.x);
  touch('pointerdown',2,250); touch('pointermove',2,350); draw();
  assert.ok(state.camera.position.length()<initial.length());
  touch('pointercancel',1,150); touch('pointerup',2,350);
  view.reset(); draw();
  checkVector(state.camera.position,initial.toArray());
  dispatch('wheel',{deltaMode:0,deltaY:125}); draw();
  assert.ok(state.camera.position.length()>initial.length());
  const frames=state.frames;
  container.clientWidth=0; draw();
  assert.equal(state.frames,frames);
  container.clientWidth=640; draw();
  assert.deepEqual(state.size,[640,540,1]);
  const resources=new Set();
  state.scene.traverse(node=>{
    if (node.geometry) resources.add(node.geometry);
    if (node.material) resources.add(node.material);
    for (const {value} of Object.values(node.material?.uniforms??{})) if(value?.isTexture) resources.add(value);
  });
  let disposed=0;
  for(const obj of resources) obj.addEventListener('dispose',()=>disposed++);
  view.dispose(); view.dispose(); draw();
  assert.equal(disposed,resources.size);
  assert.equal(state.frames,frames+1);
  assert.equal(state.disposed,1);
  assert.ok(canvas.removed);
  touch('pointerdown',1,100);
  assert.equal(canvas.style.cursor,'grab');
});
