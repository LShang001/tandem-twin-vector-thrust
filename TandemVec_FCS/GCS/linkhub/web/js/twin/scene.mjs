/**
 * @file scene.mjs
 * @module LinkHub/数字孪生/场景
 * @brief 将真值和估计帧映射为可交互的试飞场景。
 * @details 只消费外层回放时钟和最近的轨迹窗口，不另起动画循环。
 *          位置、姿态分别检查。单独的高度只驱动垂向展示，不生成水平定位或轨迹。
 * @theory 存档系姿态到显示基的变换，见 MOD-002 §0 和 §3、FrameConventions.h。
 * @frame {A} 存档系、{I} NED 惯性系，Three 显示基 (E,−D,−N)。
 * @units 位置 m、时间 s、输入姿态 deg、相机角 rad。
 * @see ../../../tests/twin_scene.mjs
 */
import * as THREE from '/twin-assets/three/three.module.js';
import {createScenery, GROUND, SUN} from './scenery.mjs';
import {createVehicle} from './vehicle.mjs';

const DEG = Math.PI/180;
const CAPACITY = 1200;
const BLUE = 0x0874ff, AMBER = 0xff8415, MAGENTA = 0xc10aba;
const finite = Number.isFinite;
const complete = a => finite(a?.[0]) && finite(a[1]) && finite(a[2]);
const position = p => complete(p) && Math.max(Math.abs(p[0]), Math.abs(p[1]), Math.abs(p[2])) < 1e7;

const hasHeight = p => finite(p?.[2]) && Math.abs(p[2])<1e7;

/** @brief 投影相对位置。仅高度模式在起飞点上方展示，绝不把展示锚点写回定位或轨迹。 */
function locate(out, p) {
  if (position(p)) out.set(p[1],-p[2],-p[0]);
  else out.set(0,hasHeight(p) ? -p[2] : 0,0);
}

/**
 * @brief 映射存档系的 3-2-1 欧拉角。模型本身也用相同的显示基建立，所以需双侧换基。
 * @formula R_view=P Rz(ψ) Ry(θ) Rx(φ) Pᵀ=Ry(−ψ) Rx(θ) Rz(−φ)，P(N,E,D)=(E,−D,−N)。
 * @ref MOD-002 §0、§3，GCS/web/src/view3d.mjs 的 P_BASIS
 */
function orient(object, pose) {
  object.visible = complete(pose?.rpy);
  if (!object.visible) return;
  const [roll,pitch,yaw] = pose.rpy;
  locate(object.position,pose.p);
  object.rotation.set((pitch%360)*DEG,-(yaw%360)*DEG,-(roll%360)*DEG,'YXZ');
}

/**
 * @brief 把每段轨迹扩展为等屏宽的带状三角形，避开 WebGL 的单像素线宽上限。
 * @details 橙色虚线按累计弧长而非采样点号排布。近裁面前切断线段，避免相机后方
 *          的数据透视除法后横穿画布。只用一个固定容量的实例缓冲区。
 */
function pathLayer(key, color, dashed) {
  const planned = key==='reference';
  const capacity = planned ? 12000 : CAPACITY;
  const geometry = new THREE.InstancedBufferGeometry();
  geometry.setAttribute('position',new THREE.Float32BufferAttribute([0,-1,0, 1,-1,0, 1,1,0, 0,1,0],3));
  geometry.setIndex([0,1,2,0,2,3]);
  const data = new THREE.InstancedInterleavedBuffer(new Float32Array(capacity*8),8);
  data.setUsage(THREE.DynamicDrawUsage);
  geometry.setAttribute('first',new THREE.InterleavedBufferAttribute(data,4,0));
  geometry.setAttribute('last',new THREE.InterleavedBufferAttribute(data,4,4));
  const uniforms = {size:{value:new THREE.Vector2()}, hue:{value:new THREE.Color(color)},
    period:{value:0}, radius:{value:planned ? 5.35 : dashed ? 2.08 : 2.73}, planned:{value:planned}};
  const material = new THREE.ShaderMaterial({
    uniforms, transparent:true, depthWrite:false, side:THREE.DoubleSide,
    vertexShader: `
      attribute vec4 first, last;
      uniform vec2 size;
      uniform float radius;
      varying float across, along;
      void main() {
        vec4 a = projectionMatrix*modelViewMatrix*vec4(first.xyz,1.);
        vec4 b = projectionMatrix*modelViewMatrix*vec4(last.xyz,1.);
        float lo = first.w, hi = last.w;
        float f = a.z+a.w, g = b.z+b.w;
        if (f<=0. && g<=0.) {gl_Position=vec4(2.,0.,0.,1.); return;}
        if(f<0.) {float t=f/(f-g); a=mix(a,b,t); lo=mix(lo,hi,t);}
        if(g<0.) {float t=g/(g-f); b=mix(b,a,t); hi=mix(hi,lo,t);}
        vec2 delta = (b.xy/b.w-a.xy/a.w)*size;
        vec2 normal = vec2(-delta.y,delta.x)/max(length(delta),.0001);
        vec4 p = mix(a,b,position.x);
        p.xy += normal * position.y * radius * 2. * p.w/size;
        gl_Position = p;
        across = position.y;
        along = mix(lo,hi,position.x);
      }`,
    fragmentShader: `
      varying float across, along;
      uniform float period;
      uniform bool planned;
      uniform vec3 hue;
      void main() {
        if(period>0. && fract(along/period)>.61) discard;
        vec3 ink = mix(hue,vec3(1.),.52*smoothstep(.53,.9,abs(across)));
        if(planned) {
          ink = mix(hue,vec3(1.),smoothstep(.59,.72,abs(across)));
          ink = mix(ink,vec3(.115,.012,.157),smoothstep(.81,.95,abs(across)));
        }
        gl_FragColor = vec4(ink,1.-smoothstep(planned ? .90 : .72,1.,abs(across)));
        #include <colorspace_fragment>
      }`,
  });
  material.forceSinglePass = true;
  const mesh = new THREE.Mesh(geometry,material);
  mesh.name = `${key}-path`;
  mesh.frustumCulled = false;
  mesh.visible = false;
  mesh.renderOrder = planned ? 0 : dashed ? 2 : 1;
  function update(history) {
    let count=0, previous=null, length=0;
    // 自当前点向过去累计，滑动时间窗淘汰旧帧时避免整条虚线跳动。
    for (let i=history.length-1; i>=Math.max(0,history.length-capacity); i--) {
      const p=planned ? history[i] : history[i]?.[key]?.p;
      if (!position(p)) {previous=null; length=0; continue;}
      if (previous) {
        const distance=Math.hypot(p[0]-previous[0],p[1]-previous[1],p[2]-previous[2]);
        if (distance>0) {
          const off = count++*8, a=data.array;
          a[off]=previous[1]; a[off+1]=-previous[2]; a[off+2]=-previous[0]; a[off+3]=length;
          length+=distance;
          a[off+4]=p[1]; a[off+5]=-p[2]; a[off+6]=-p[0]; a[off+7]=length;
        }
      }
      previous=p;
    }
    geometry.instanceCount=count;
    mesh.visible=count>0;
    if (!count) return;
    data.clearUpdateRanges();
    data.addUpdateRange(0,count*8);
    data.needsUpdate=true;
  }
  function resize(width,height,span) {
    uniforms.size.value.set(width,height);
    uniforms.period.value = dashed ? Math.max(.05,span*19/height) : 0;
  }
  return {mesh,update,resize};
}

/** @brief 屏幕定宽的标记。起点环、终点方块、规划游标菱形。当前位置在航迹上层。 */
function pointMark(name,shape,radius,hue=MAGENTA) {
  const size=new THREE.Vector2();
  const material=new THREE.ShaderMaterial({
    transparent:true,depthWrite:false,depthTest:false,
    uniforms:{size:{value:size},shape:{value:shape},radius:{value:radius},hue:{value:new THREE.Color(hue)}},
    vertexShader:`
      varying vec2 at;
      uniform vec2 size;
      uniform float radius;
      void main() {
        at = position.xy;
        vec4 p = projectionMatrix*modelViewMatrix*vec4(0.,0.,0.,1.);
        p.xy += at*radius*2.*p.w/size;
        gl_Position = p;
      }`,
    fragmentShader:`
      varying vec2 at;
      uniform int shape;
      uniform vec3 hue;
      void main() {
        vec2 p=abs(at);
        float r=shape==1 ? max(p.x,p.y) : shape==2 ? p.x+p.y : length(p);
        if(r>1. || (shape==0 && r<.46)) discard;
        vec3 ink=hue;
        if (shape==2 && r<.33) ink=vec3(1.);
        if (shape>=3) {
          ink*=1.-.36*r;
          ink=mix(ink,vec3(.72,.92,1.),.75*(1.-smoothstep(.055,.28,length(at-vec2(-.19,.21)))));
          ink=mix(ink,vec3(1.),smoothstep(.56,.65,r));
          ink=mix(ink,vec3(.007,.026,.068),smoothstep(.77,.86,r));
        } else {
          ink=mix(ink,vec3(1.),smoothstep(.65,.75,r));
          ink=mix(ink,vec3(.088,.0,.14),smoothstep(.84,.92,r));
        }
        gl_FragColor=vec4(ink,1.-smoothstep(.93,1.,r));
        #include <colorspace_fragment>
      }`,
  });
  const mesh=new THREE.Mesh(new THREE.PlaneGeometry(2,2),material);
  mesh.name=name;
  mesh.renderOrder=6+shape;
  mesh.visible=false;
  mesh.frustumCulled=false;
  return {mesh,size};
}

const PRESETS = {
  follow: [-.315, .14, 2.35],
  orbit: [.79, .52, 5.8],
  top: [0, Math.PI/2, 33],
  ground: [-.61, 0, 7.4],
  // 展示机位用较长焦距压低近大远小。后三个值为机身局部观察中心。
  profile: [.355, .128, 1.81, 0,-.102,0],
  electronics: [.385,.137,.448, .005,.004,.022],
  battery: [-.54,.243,.465, 0,.187,.006],
  chassis: [.53,.18,.424, 0,-.151,.01],
  rotors: [.46,.19,.353, 0,-.314,0],
};

// 与共轴共用检视按钮。纵列两端互相垂直，检视下端时从侧面看。
const TANDEM_VIEWS={
  profile:[.37,.098,1.86, 0,-.057,0],
  battery:[.46,.245,.298, .004,.286,.002],
  electronics:[.41,.14,.389, .001,-.047,.012],
  chassis:[.71,.26,.375, 0,-.158,0],
  rotors:[1.12,.145,.309, 0,-.282,0],
};

/** @brief 相机独立于机体姿态，俯视默认北向上，地面相机以起飞点为固定机位基准。 */
function controls(canvas, camera, invalidate) {
  let mode, azimuth, elevation, distance, tandemView=false;
  const lens=key=>tandemView && TANDEM_VIEWS[key] || PRESETS[key];
  const center = new THREE.Vector3(), extent = new THREE.Vector3();
  const pointers = new Map();
  const abort = new AbortController();
  const opts = {signal:abort.signal,passive:false};
  function set(next) {
    if (!Object.hasOwn(PRESETS,next)) return;
    mode=next;
    [azimuth,elevation,distance]=lens(next);
    invalidate();
  }
  set('follow');
  const clamp = THREE.MathUtils.clamp;
  const zoom = ratio => {distance=clamp(distance*ratio,PRESETS[mode].length>3 ? .135 : .69,2200);invalidate();};
  function separate() {
    const [a,b]=pointers.values();
    return Math.max(1,Math.hypot(a.x-b.x,a.y-b.y));
  }
  canvas.addEventListener('pointerdown',e=>{
    if(e.button!==0 || pointers.size>=2) return;
    canvas.setPointerCapture(e.pointerId);
    pointers.set(e.pointerId,{x:e.clientX,y:e.clientY});
    canvas.style.cursor='grabbing';
  },opts);
  canvas.addEventListener('pointermove',e=>{
    const prev=pointers.get(e.pointerId);
    if (!prev) return;
    const gap = pointers.size===2 ? separate() : 0;
    const dx=e.clientX-prev.x, dy=e.clientY-prev.y;
    prev.x=e.clientX; prev.y=e.clientY;
    if(gap) zoom(gap/separate());
    else {
      // 横拖时让机体上的近侧标记跟随手指移动。
      azimuth-=dx*.006;
      elevation=clamp(elevation+dy*.005,-.77,Math.PI/2);
      invalidate();
    }
  },opts);
  const release = e => {
    pointers.delete(e.pointerId);
    if(!pointers.size) canvas.style.cursor='grab';
  };
  for(const event of ['pointerup','pointercancel','lostpointercapture']) canvas.addEventListener(event,release,opts);
  canvas.addEventListener('wheel',e=>{
    e.preventDefault();
    const scale = e.deltaMode===1 ? 16 : e.deltaMode===2 ? canvas.clientHeight : 1;
    zoom(Math.exp(clamp(e.deltaY*scale*.0012,-.85,.85)));
  },opts);

  function update(focus,aspect,plan,inspection,coaxial,tandem) {
    const useTandem=inspection && tandem;
    if(useTandem!==tandemView) {tandemView=useTandem;set(mode);}
    const ground = mode==='ground';
    let d=distance * Math.max(1,.87/aspect);
    if(mode==='follow' && coaxial) d*=.69;
    if(mode==='follow' && tandem) d*=.73;
    if (inspection && PRESETS[mode].length>3) {
      const preset=lens(mode);
      center.set(preset[3],preset[4],preset[5]);
      focus=center;
      if (mode==='profile') d=distance*Math.max(1,(tandemView ? .86 : 1.06)/aspect);
      if (mode==='rotors') d=distance*Math.max(1,(tandemView ? .89 : 1.41)/aspect);
    }
    if (mode==='top' && !plan.isEmpty()) {
      plan.getSize(extent);
      plan.getCenter(center);
      // 从最高规划点上方算取景距离，低处的投影只会更靠近中心。缩放相对于整图生效。
      center.y=plan.max.y;
      focus=center;
      const halfSpan=Math.max(extent.x/aspect,extent.z,4)*.60;
      d=halfSpan/Math.tan(23*DEG)*distance/PRESETS.top[2];
    }
    const side=d*Math.cos(elevation);
    camera.position.set(side*Math.sin(azimuth),d*Math.sin(elevation),side*Math.cos(azimuth));
    if (ground) camera.position.y+=1.32;
    else camera.position.add(focus);
    camera.position.y=Math.max(GROUND+.08,camera.position.y);
    // 顶视时视线与默认向上向量平行，显式取屏幕上方为北。
    if (Math.abs(Math.cos(elevation))<1e-5) camera.up.set(-Math.sin(azimuth),0,-Math.cos(azimuth));
    else camera.up.set(0,1,0);
    camera.lookAt(focus);
    const range=camera.position.distanceTo(focus);
    const fov=inspection?29:ground ? clamp(2*Math.atan(1.83*d/7.4/Math.max(range,.01))/DEG,.05,65) : 46;
    // 随视距调整近裁面，减少长距离地面观察时机身贴合零件的深度闪烁。
    const near=clamp(range*.012,inspection ? .002 : .012,5);
    if(camera.aspect!==aspect || camera.fov!==fov || camera.near!==near) {
      camera.aspect=aspect; camera.fov=fov; camera.near=near;
      camera.updateProjectionMatrix();
    }
    return 2*range*Math.tan(fov*DEG/2);
  }
  return {set,update,isTop:()=>mode==='top',isFollow:()=>mode==='follow',reset:()=>set(mode),dispose:()=>{abort.abort(); pointers.clear();}};
}

/** @brief 无接缝的工作室背景与地面投影。展示机位只取模型局部坐标。 */
function studio() {
  const group=new THREE.Group();
  const backdrop=new THREE.Mesh(new THREE.PlaneGeometry(2,2),new THREE.ShaderMaterial({
    depthTest:false,depthWrite:false,
    vertexShader:`varying vec2 xy;
      void main(){xy=position.xy;gl_Position=vec4(position.xy,1.,1.);}`,
    fragmentShader:`varying vec2 xy;
      void main(){
        vec2 a=xy-vec2(-.18,.27);
        float wash=exp(-dot(a*vec2(.74,1.),a*vec2(.74,1.))*1.32);
        vec3 c=mix(vec3(.385,.453,.54),vec3(.884,.914,.941),wash);
        c+=vec3(.115,.112,.105)*(1.-smoothstep(-1.,.02,xy.y));
        gl_FragColor=vec4(c,1.);
        #include <colorspace_fragment>
      }`,
  }));
  backdrop.frustumCulled=false;backdrop.renderOrder=-100;
  const floor=new THREE.Mesh(new THREE.PlaneGeometry(8,8),new THREE.ShaderMaterial({
    transparent:true,depthWrite:false,uniforms:{tripod:{value:false}},
    vertexShader:`varying vec2 p;void main(){p=position.xy;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);}`,
    fragmentShader:`varying vec2 p;uniform bool tripod;void main(){
      float r=length(p);float fade=1.-smoothstep(.32,1.45,r);
      float feet=length(abs(p)-vec2(.27577));
      if(tripod) {
        feet=min(length(p-vec2(0.,-.30)),length(vec2(abs(p.x),p.y)-vec2(.259808,.15)));
      }
      float ao=.125*exp(-dot(p,p)*17.)+.26*exp(-feet*feet*1600.)+.62*exp(-feet*feet*15300.);
      gl_FragColor=vec4(.024,.045,.075,fade*ao);
      #include <colorspace_fragment>
    }`,
  }));
  floor.rotation.x=-Math.PI/2;floor.position.y=GROUND-.0003;
  group.userData.tripod=floor.material.uniforms.tripod;
  group.add(backdrop,floor);group.visible=false;return group;
}

/** @brief 同时释放材质、着色器纹理和共享几何，每份 GPU 资源只释放一次。 */
function releaseScene(scene) {
  const resources = new Set();
  scene.traverse(node=>{
    if (node.geometry) resources.add(node.geometry);
    if (node.shadow) resources.add(node.shadow);
    const material=node.material;
    if (!material || resources.has(material)) return;
    resources.add(material);
    for (const {value} of Object.values(material.uniforms??{})) {
      if (value?.isTexture) resources.add(value);
    }
  });
  for(const resource of resources) resource.dispose();
  scene.clear();
}

/**
 * @brief 挂载场景。调用方逐帧传入 frame 和至多 1200 个历史帧，负责调度 RAF。
 * @param container 专用容器，尺寸由外层布局控制。
 * @param renderer 可选的测试替身，随场景同步销毁。
 * @return render、setCamera、setReference、reset、dispose。reset 清规划并恢复当前机位。
 */
export function createScene(container, renderer = new THREE.WebGLRenderer({antialias:true,alpha:false})) {
  const scene=new THREE.Scene();
  const camera=new THREE.PerspectiveCamera(46,1,.02,7000);
  const focus=new THREE.Vector3();
  const canvas=renderer.domElement;
  Object.assign(canvas.style,{display:'block',width:'100%',height:'100%',touchAction:'none',cursor:'grab'});
  canvas.setAttribute('aria-label','飞行场景，可拖动旋转，滚轮或双指缩放');
  let dirty=true;
  const invalidate=()=>{dirty=true;};
  const rig=controls(canvas,camera,invalidate);
  canvas.addEventListener('webglcontextrestored',invalidate);
  const softbox=new THREE.DirectionalLight(0xf3f7ff,1.18);
  softbox.position.set(-2.8,1.65,1.45);softbox.visible=false;scene.add(softbox);
  const sun=new THREE.DirectionalLight(0xfff3df,2.07);
  const rim=new THREE.DirectionalLight(0xbadfff,.84);
  rim.position.set(-.9,.38,-.78);
  scene.add(new THREE.HemisphereLight(0xe3f1ff,0xb2aa90,1.73),sun,sun.target,rim);
  renderer.shadowMap.enabled=true;
  renderer.shadowMap.type=THREE.PCFSoftShadowMap;
  sun.castShadow=true;
  sun.shadow.mapSize.set(1024,1024);
  sun.shadow.normalBias=.00075;
  Object.assign(sun.shadow.camera,{left:-.72,right:.72,bottom:-.72,top:.72,near:.1,far:28});
  sun.shadow.camera.updateProjectionMatrix();
  sun.shadow.bias=-.00012;
  const shadow=new THREE.Mesh(new THREE.PlaneGeometry(2.8,2.8),new THREE.ShadowMaterial({opacity:.38}));
  shadow.rotation.x=-Math.PI/2;
  shadow.receiveShadow=true;
  shadow.material.depthWrite=false;
  scene.add(shadow);
  const world=new THREE.Group(), booth=studio();
  scene.add(world,booth);
  const scenery=createScenery(world);
  scene.fog=world.fog;
  const markers=[pointMark('truth-point',4,14,BLUE),pointMark('estimate-point',3,18,AMBER)];
  const paths=[pathLayer('truth',BLUE,false),pathLayer('estimate',AMBER,true)];
  scene.add(...paths.map(item=>item.mesh));
  const plan=pathLayer('reference',MAGENTA,false), bounds=new THREE.Box3();
  const start=pointMark('reference-start',0,12), end=pointMark('reference-end',1,6);
  const cursor=pointMark('reference-point',2,12);
  const symbols=[start,end,cursor,...markers];
  scene.add(plan.mesh,...symbols.map(item=>item.mesh));
  const fleet = new Map(), target=new THREE.Vector3();
  let active, width=0, height=0, dpr=0, disposed=false;
  container.appendChild(canvas);

  function resize() {
    if (disposed) return;
    const w=container.clientWidth, h=container.clientHeight;
    const ratio=Math.min(globalThis.devicePixelRatio||1,2,Math.sqrt(1750000/Math.max(1,w*h)));
    if(w===width && h===height && dpr===ratio) return;
    width=w; height=h; dpr=ratio;
    invalidate();
    if (w>0 && h>0) renderer.setDrawingBufferSize(w,h,ratio);
  }
  const observer=typeof ResizeObserver==='function' ? new ResizeObserver(resize) : null;
  observer?.observe(container);

  /** @brief 更换完整规划折线（NED 米）。仅更换方案时上传，轨迹窗口滚动不重建规划。 */
  function setReference(points) {
    if(disposed) return;
    const route=points??[];
    plan.update(route);
    bounds.makeEmpty();
    for(const p of route) {
      if(!position(p)) continue;
      locate(end.mesh.position,p);
      if(bounds.isEmpty()) start.mesh.position.copy(end.mesh.position);
      bounds.expandByPoint(end.mesh.position);
    }
    start.mesh.visible=end.mesh.visible=!bounds.isEmpty();
    cursor.mesh.visible=false;
    if(rig.isTop()) rig.reset();
  }

  function render(frame, trail = [], inspection = false) {
    if (disposed) return;
    resize();
    if(width<=0 || height<=0) return;
    world.visible=!inspection;booth.visible=softbox.visible=inspection;
    const truth=frame?.truth, estimate=frame?.estimate, kind=frame?.vehicle;
    booth.userData.tripod.value=kind==='tandem';
    const hasTruth=complete(truth?.rpy), hasEstimate=complete(estimate?.rpy);
    const time=finite(frame?.t) ? frame.t : 0;
    if (active) active.root.visible=active.ghost.visible=false;
    let body;
    if ((hasTruth || hasEstimate) && ['tandem','coaxial','edf'].includes(kind)) {
      if(!fleet.has(kind)) {
        const model=createVehicle(kind);
        model.root.name=kind;
        model.ghost.name=kind+'-estimate';
        fleet.set(kind,model);
        scene.add(model.root,model.ghost);
      }
      active=fleet.get(kind);
      body=hasTruth ? truth : estimate;
      orient(active.root,body);
      // 仅在两端具有相同定位维度时比较姿态。缺少水平定位的 HIL 不应产生横向误差。
      const comparable=position(truth?.p)===position(estimate?.p) && hasHeight(truth?.p)===hasHeight(estimate?.p);
      orient(active.ghost,hasTruth && comparable ? estimate : null);
      active.animate(frame.act,time,inspection,inspection && frame.bare);
    }
    const point=frame?.reference?.p;
    cursor.mesh.visible=!body && !position(truth?.p) && !position(estimate?.p) && position(point);
    if (cursor.mesh.visible) locate(cursor.mesh.position,point);
    const actual=position(truth?.p) ? truth.p : estimate?.p;
    locate(focus,body ? body.p : cursor.mesh.visible ? point : actual);
    target.copy(focus);
    if(rig.isFollow() && body) target.y-=kind==='coaxial' ? .1 : kind==='tandem' ? .055 : 0;
    const span=rig.update(target,width/height,bounds,inspection,kind==='coaxial' && body,kind==='tandem' && !!body);
    if(body) active.setSpan?.(span);
    if (!inspection) scenery(camera,frame?.wind,time);
    for(const symbol of symbols) symbol.size.set(width,height);
    plan.resize(width,height,span);
    plan.mesh.material.depthTest=!rig.isTop();
    for(let i=0; i<2; i++) {
      const pose=i===0 ? truth : estimate;
      const marker=markers[i].mesh;
      marker.visible=position(pose?.p) && (rig.isTop() || !body || !complete(pose.rpy));
      if(marker.visible) locate(marker.position,pose.p);
      paths[i].update(trail??[]);
      paths[i].resize(width,height,span);
    }
    sun.target.position.copy(focus);
    sun.position.copy(focus).addScaledVector(SUN,2);
    if(inspection) sun.position.set(1.54,3.6,1.1);
    rim.intensity=inspection?2.15:.84;
    const above=focus.y-GROUND;
    // 小范围投影只围绕实体机体，远处楼和树使用一次烘焙的静态投影。
    shadow.visible=!!body && above>0 && above<16 && span<12;
    sun.castShadow=shadow.visible;
    if(shadow.visible) {
      shadow.position.copy(focus).addScaledVector(SUN,-above);
      shadow.position.y=GROUND+.002;
      shadow.material.opacity=inspection ? .115 : .42*(1-above/16);
    }
    renderer.render(scene,camera);
  }

  function dispose() {
    if (disposed) return;
    disposed=true;
    observer?.disconnect();
    canvas.removeEventListener('webglcontextrestored',invalidate);
    rig.dispose();
    releaseScene(scene);
    fleet.clear();
    active=null;
    renderer.dispose();
    canvas.remove();
  }
  function reset() {
    rig.reset();
    setReference([]);
    paths.forEach(path=>path.update([]));
  }
  // 检视状态只在本地构造，不写入飞行缓存和时间轴，不导出为飞行数据。
  const sample={t:0,vehicle:'coaxial',truth:{p:[0,0,0],rpy:[0,0,0]}};
  const demo={front_pct:0,rear_pct:0,upper_deg:0,lower_deg:0};
  function inspectModel(seconds,showSpin,kind='coaxial',sweep=false,bare=false) {
    resize();
    const vehicle=kind==='tandem'?'tandem':'coaxial';
    if(!showSpin && !sweep && !sample.act && sample.vehicle===vehicle && sample.bare===bare && !dirty && booth.visible)
      return fleet.get(vehicle)?.root;
    sample.t=seconds;sample.vehicle=vehicle;sample.bare=bare;
    // 检视用摆角与慢转独立，退出时回中，不进入遥测或回放数据。
    demo.front_pct=demo.rear_pct=showSpin?13:0;
    demo.upper_deg=sweep?10*Math.sin(seconds*1.52):0;
    demo.lower_deg=sweep?9*Math.sin(seconds*1.14+.6):0;
    sample.act=showSpin||sweep?demo:null;
    render(sample,[],true);dirty=false;
    return fleet.get(vehicle)?.root;
  }
  return {render,inspectModel,setCamera:rig.set,setReference,reset,dispose};
}
