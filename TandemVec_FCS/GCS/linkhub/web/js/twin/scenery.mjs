/**
 * @file scenery.mjs
 * @module LinkHub/数字孪生/试飞场
 * @brief 绘制离线天空、山脊、跑道、机库、塔台和风向标。
 * @details 用固定种子的地貌和分层材质建场。静态构件按材质合并，
 *          飞行时只更新风袋和天空中心。纹理均在内存生成。
 * @theory N/A，地形与建筑均为示意景观。
 * @frame 惯性系 {I} NED 对应 Three 显示基 (E,−D,−N)，见 MOD-002 §0。
 * @units 米、秒、米每秒，内部角度 rad。
 */
import * as THREE from '/twin-assets/three/three.module.js';
import {addAirportUpgrades} from './scenery-details.mjs';

const PI = Math.PI, TAU = PI * 2;
// 以停在坪面上的机体中心作相对位置零点，所有模型共用这个离地间隙。
export const GROUND = -.42;
export const SUN = new THREE.Vector3(.69, 1, .46);
const UP = new THREE.Vector3(0, 1, 0);

/** @brief 合并同一刚体的异色零件，保留光滑法线和索引。仅在建场时使用。 */
export function batch() {
  const vertices = [], normals = [], colors = [], indices = [];
  const matrix = new THREE.Matrix4(), normal = new THREE.Matrix3();
  const v = new THREE.Vector3(), c = new THREE.Color();
  const cube = new THREE.BoxGeometry(), tubes = new Map();

  function add(geometry, color, x = 0, y = 0, z = 0, scale = [1, 1, 1], rotation) {
    const {position, normal: n} = geometry.attributes;
    const first = vertices.length / 3;
    c.set(color);
    matrix.identity();
    if (rotation) matrix.makeRotationFromQuaternion(rotation);
    matrix.scale(v.fromArray(scale)).setPosition(x, y, z);
    normal.getNormalMatrix(matrix);
    for (let i = 0; i < position.count; i++) {
      v.fromBufferAttribute(position, i).applyMatrix4(matrix);
      vertices.push(v.x, v.y, v.z);
      v.fromBufferAttribute(n, i).applyNormalMatrix(normal);
      normals.push(v.x, v.y, v.z);
      colors.push(c.r, c.g, c.b);
    }
    if (geometry.index) {
      for (const index of geometry.index.array) indices.push(first + index);
    } else {
      for (let i = 0; i < position.count; i++) indices.push(first + i);
    }
  }

  function box(color, x, y, z, width, height, depth, rotation) {
    add(cube, color, x, y, z, [width, height, depth], rotation);
  }

  function cylinder(color, x, y, z, top, bottom, height, sides = 16, rotation) {
    const key = `${top}/${bottom}/${sides}`;
    if (!tubes.has(key)) tubes.set(key, new THREE.CylinderGeometry(top, bottom, 1, sides));
    add(tubes.get(key), color, x, y, z, [1, height, 1], rotation);
  }

  function beam(color, a, b, radius, sides = 8) {
    const axis = new THREE.Vector3().fromArray(b).sub(v.fromArray(a));
    const length = axis.length();
    const mid = v.addScaledVector(axis, .5);
    cylinder(color, mid.x, mid.y, mid.z, radius, radius, length, sides,
      new THREE.Quaternion().setFromUnitVectors(UP, axis.normalize()));
  }

  function mesh(material) {
    const geo = new THREE.BufferGeometry();
    for (const [name, data] of [['position', vertices], ['normal', normals], ['color', colors]]) {
      geo.setAttribute(name, new THREE.Float32BufferAttribute(data, 3));
    }
    geo.setIndex(indices);
    return new THREE.Mesh(geo, material);
  }
  return {add, box, cylinder, beam, mesh};
}

/** @brief 以固定种子生成可平铺的噪声，着色器以不同频率采样同一贴图。 */
function noiseMap(random) {
  const size = 256, data = new Uint8Array(size * size);
  for (let i = 0; i < data.length; i++) data[i] = random() * 256;
  const texture = new THREE.DataTexture(data, size, size, THREE.RedFormat);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.magFilter = THREE.LinearFilter;
  texture.minFilter = THREE.LinearMipMapLinearFilter;
  texture.generateMipmaps = true;
  texture.needsUpdate = true;
  return texture;
}

/** @brief 绘制薄雾与日光下的云层。天空始终以相机为球心，远处不会露出边界。 */
function skyDome(noise) {
  const material = new THREE.ShaderMaterial({
    side: THREE.BackSide, depthWrite: false,
    uniforms: {noise: {value: noise}, sun: {value: SUN.clone().normalize()}},
    vertexShader: `
      varying vec3 dir;
      void main() {
        dir = position;
        gl_Position = (projectionMatrix * modelViewMatrix * vec4(position, 1.)).xyww;
      }`,
    fragmentShader: `
      varying vec3 dir;
      uniform vec3 sun;
      uniform sampler2D noise;
      // 在格点之间作平滑插值，保留显卡的 mip 过滤，每层仍只读一次纹理。
      float n(vec2 p) {
        vec2 f = fract(p);
        return texture2D(noise, (floor(p)+f*f*(3.-2.*f)+.5)/256.).r;
      }
      void main() {
        vec3 ray = normalize(dir);
        float y = max(ray.y, .0);
        float s = max(dot(ray, sun), .0);
        vec3 haze = mix(vec3(.68,.806,.89),vec3(.96,.90,.78),s*s*.65);
        vec3 sky = mix(haze,vec3(.082,.328,.62),1.-exp(-5.3*y));
        sky = mix(sky,vec3(.023,.13,.34),smoothstep(.22,1.,y));
        // 旋转各层噪声，云底偏冷，云顶与朝日一侧透出暖光。
        mat2 turn = mat2(.8,.6,-.6,.8);
        vec2 p = ray.xz / (y+.045) * vec2(2.4,3.2);
        float veil = n(turn*p*.56);
        p += vec2(veil,-veil)*.72;
        float base = n(p);
        p = turn*p*2.17;
        float detail = .29*n(p)+.14*n(turn*p*2.38)+.06*n(p*5.7);
        float density = .51*base+detail;
        float light = smoothstep(.39,.80,density+.1*s+.23*(detail-.25));
        vec3 vapor = mix(vec3(.45,.58,.715),vec3(1.,.984,.94),light);
        sky = mix(sky,vec3(.81,.868,.94),.16*smoothstep(.46,.96,veil));
        sky = mix(sky,vapor,.94*smoothstep(.43,.82,density)*smoothstep(.045,.265,y));
        sky += vec3(1.,.86,.66)*(.23*pow(s,8.)+.79*pow(s,130.)+1.45*smoothstep(.9994,.99985,s));
        gl_FragColor = vec4(sky,1.);
        #include <colorspace_fragment>
      }`,
  });
  const sky = new THREE.Mesh(new THREE.SphereGeometry(2, 32, 16), material);
  sky.renderOrder = 10;
  sky.frustumCulled = false;
  return sky;
}

/** @brief 首尾相接的折线轮廓；不同尺度分别控制山系、支脊与岩隙。 */
function ridgeProfile(random, count) {
  const heights = Array.from({length:count}, random);
  return (turns) => {
    const p = (turns-Math.floor(turns))*count;
    const i = Math.floor(p);
    return THREE.MathUtils.lerp(heights[i],heights[(i+1)%count],p-i);
  };
}

/** @brief 三重山脊共用一个网格，逐顶点烘入山坳薄雾与向阳坡色差。 */
function mountains(random) {
  const positions = [], colors = [], indices = [];
  const mist = new THREE.Color(0xc6d8dd), ice = new THREE.Color(0xe5eced);
  const color = new THREE.Color();
  for (let tier = 0; tier < 3; tier++) {
    const radius = [1420,2140,2940][tier], pieces = 768+tier*192, rows = 5+tier;
    const moss = new THREE.Color([0x46695a,0x516f75,0x617d91][tier]);
    const rock = new THREE.Color([0x345d52,0x405e6d,0x3a5771][tier]);
    const massif = ridgeProfile(random,19), spur = ridgeProfile(random,67);
    const fold = ridgeProfile(random,181), crag = ridgeProfile(random,419);
    const base = positions.length / 3;
    for (let i = 0; i < pieces; i++) {
      const u = i/pieces, a = TAU*u;
      const x = Math.sin(a), z = Math.cos(a);
      const ridge = .39+.51*massif(u)+.25*spur(u)+.108*fold(u)+.054*crag(u);
      const summit = ridge*[91,215,379][tier];
      const slope = (SUN.x*z-SUN.z*x);
      for (let row = 0; row < rows; row++) {
        const f = row / (rows-1);
        // 支脊向山脚扇出，留出谷口。山顶仅在高海拔背阴岩沟保留斑驳雪迹。
        const t = u + (1-f)*(.009*spur(u)-.004);
        const rib = fold(t), cleft = crag(t);
        const h = summit*f*(1.+(1-f)*(.38*rib-.19));
        const r = radius-(1-f)*(260+110*spur(u))-44*rib-13*cleft;
        positions.push(x*r,h-18,z*r);
        const face = (fold(t-.0015)-fold(t+.0015))*slope;
        color.copy(moss).lerp(rock,f).multiplyScalar(.66+.48*rib+.21*cleft+.52*face);
        if (tier === 2) {
          const snow = THREE.MathUtils.smoothstep(h-59*rib-47*cleft-33*face,303,381);
          color.lerp(ice,snow*.84);
        }
        color.lerp(mist,(1-f)*(1-f)*.43);
        colors.push(color.r, color.g, color.b);
        if (row === 0) continue;
        const j = base+i*rows+row, k = base+((i+1)%pieces)*rows+row;
        indices.push(j-1,j,k,j-1,k,k-1);
      }
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  g.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
  g.setIndex(indices);
  return new THREE.Mesh(g, new THREE.MeshBasicMaterial({vertexColors:true,side:THREE.DoubleSide}));
}

/** @brief 在内存画布绘制停机坪，环线间距和指北标识与场景的米制坐标对应。 */
function padMap() {
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = 1536;
  const ctx = canvas.getContext('2d');
  ctx.translate(768, 768);
  ctx.scale(64, 64);
  const white = '#f7f8eb', yellow = '#ffc22b';
  function circle(radius, width, color) {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.beginPath(); ctx.arc(0, 0, radius, 0, TAU); ctx.stroke();
  }
  ctx.fillStyle = '#53626a';
  ctx.beginPath(); ctx.arc(0, 0, 5.18, 0, TAU); ctx.fill();
  circle(5.12, .12, yellow);
  circle(4.77, .065, white);
  circle(2, .13, white);
  ctx.fillStyle = white;
  ctx.fillRect(-.84, -1.14, .36, 2.28);
  ctx.fillRect(.48, -1.14, .36, 2.28);
  ctx.fillRect(-.5, -.17, 1, .34);
  ctx.setLineDash([.39, .29]);
  circle(8, .085, yellow);
  ctx.setLineDash([]);
  for (let i = 0; i < 72; i++) {
    const major = i % 9 === 0;
    ctx.fillStyle = major ? yellow : white;
    ctx.fillRect(major ? -.046 : -.017, -4.7, major ? .092 : .034, major ? .55 : i%3 ? .13 : .26);
    ctx.rotate(TAU/72);
  }
  ctx.fillStyle = yellow;
  ctx.beginPath(); ctx.moveTo(0, -4.07); ctx.lineTo(.45,-3.24);
  ctx.lineTo(0,-3.46); ctx.lineTo(-.45,-3.24); ctx.fill();
  ctx.textAlign = 'center';
  ctx.font = 'bold .69px Arial';
  ctx.fillText('N', 0, -2.61);
  ctx.font = 'bold .56px Arial';
  ctx.fillStyle = white;
  ctx.fillText('5 m', 0, 3.4);
  ctx.fillText('09', 3.26, .2);
  ctx.fillText('27', -3.26, .2);
  for (const sign of [-1, 1]) {
    ctx.fillStyle = yellow;
    ctx.fillRect(sign*5.64-.09, -9.05, .18, 2.5);
    ctx.fillRect(sign*5.64-.09, 6.55, .18, 2.5);
    for (let i = -5; i <= 5; i++) {
      ctx.fillStyle = i%2 === 0 ? '#f8f9f4' : '#d94923';
      ctx.fillRect(sign*9.85-.13, i-.5, .26, 1);
    }
    // 四角边沟与沉入坪面的系留环，共用标线贴图，避免远处薄面闪烁。
    for (const side of [-1,1]) {
      ctx.fillStyle = '#526066';
      ctx.fillRect(sign*11.08-.11,side*8.4-2.4,.22,4.8);
      ctx.fillStyle = '#879398';
      for (let i=0;i<48;i++) ctx.fillRect(sign*11.08-.105,side*8.4-2.4+i*.1,.21,.042);
      ctx.save();
      ctx.translate(sign*4.48,side*4.48);
      ctx.fillStyle = '#343f44';
      ctx.beginPath(); ctx.arc(0,0,.129,0,TAU); ctx.fill();
      circle(.129,.028,'#919996');
      ctx.fillStyle = '#b7bbb8';
      ctx.fillRect(-.091,-.022,.182,.044);
      ctx.restore();
    }
  }
  const map = new THREE.CanvasTexture(canvas);
  map.colorSpace = THREE.SRGBColorSpace;
  map.anisotropy = 4;
  return map;
}

/** @brief 合成草坪、滑行道和混凝土分缝。共用地面深度，避免远处标线闪烁。 */
function field(noise, pad, shade) {
  const material = new THREE.ShaderMaterial({
    uniforms: {noise: {value: noise}, pad: {value: pad}, shade: {value: shade}},
    vertexShader: `
      varying vec2 point;
      void main() {
        point = (modelMatrix * vec4(position,1.)).xz;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.);
      }`,
    fragmentShader: `
      varying vec2 point;
      uniform sampler2D noise, pad, shade;
      float n(vec2 p) { return texture2D(noise,p/256.).r-.5; }
      float stripe(float width, float dist, float aa) {
        return 1.-smoothstep(width-aa,width+aa,abs(dist));
      }
      void main() {
        vec2 p = point;
        float aa = clamp(length(fwidth(point))*.4,.002,.35);
        float grit = n(p*58.)*.25+n(p*7.)*.14+n(p*.65)*.08;
        // 草地：多尺度色斑、枯黄斑块、割草纹与低饱和自然绿色。
        float biome = .5 + n(p*.041)*.52 + n(p*.32)*.27 + n(p*2.)*.16 + grit;
        vec3 grass = mix(vec3(.049,.102,.045),vec3(.287,.373,.132),clamp(biome,0.,1.));
        float dry = smoothstep(.08,.34,n(p*.073+vec2(3.7,9.1))+n(p*.21)*.2);
        grass = mix(grass,vec3(.405,.349,.158),dry*.39);
        float mow = .5+.5*sin(p.x*1.37+n(p*.085)*2.4);
        grass *= .92+.14*mow;
        grass *= .96+.038*sin(p.x*.91)+.044*sin(p.y*.126)+n(p/61.)*.28;
        vec3 paint = vec3(.92,.94,.90), taxi = vec3(.986,.554,.028);
        vec3 rgb = grass;
        float runway = abs(p.x-27.);
        if(runway < 10.9 && p.y > -1140. && p.y < 115.) {
          vec3 asphalt = vec3(.097,.114,.132)*(1.+grit*.56+.14*n(p*.24));
          // 接地区轮胎胶痕：沿跑道纵向拉长的低频噪声调制，不形成规则条纹。
          float offset = (p.y+34.)/118.;
          float deposit = exp(-offset*offset);
          float streaks = smoothstep(.04,.62,n(vec2(runway*.36+3.,p.y*.058))+.45*n(vec2(runway*1.3,p.y*.21)));
          asphalt *= 1.-.33*deposit*streaks;
          float shoulder = smoothstep(10.15,10.9,runway+grit*.27);
          rgb = mix(asphalt,grass*.82,shoulder);
          float center = stripe(.153,runway,aa) * stripe(3.5,mod(p.y+6.,12.)-6.,aa);
          float edge = stripe(.077,runway-10.,aa);
          float touch = stripe(.59,runway-4.4,aa) * stripe(5.,mod(p.y+120.,120.)-60.,aa);
          float end = stripe(4.,p.y-87.,aa) * stripe(.6,mod(runway,2.)-1.,aa);
          float wear = .78+.22*smoothstep(-.32,.18,n(p*1.7)+n(p*.31)*.4);
          rgb = mix(rgb,paint,max(max(edge,center),max(touch,end))*.86*wear);
        }
        bool apron = abs(p.x)<12. && abs(p.y)<12.;
        bool hangars = p.x > -55. && p.x < 16.2 && p.y > -81. && p.y < -32.;
        bool lanes = (p.x>0. && p.x<16.2 && abs(p.y)<4.3) || (abs(p.x)<4.3 && p.y<0. && p.y>-33.);
        if(apron || hangars || lanes) {
          vec2 joint = abs(mod(p+2.,4.)-2.);
          float edge = min(joint.x,joint.y);
          float seam = stripe(.013,edge,aa)*(1.-smoothstep(.018,.145,aa));
          float rim = stripe(.048,edge,aa)*(1.-smoothstep(.045,.22,aa));
          float slab = n(floor(p/4.)+.5);
          float brush = n(p*vec2(2.,83.));
          vec3 concrete = mix(vec3(.337,.37,.392),vec3(.48,.477,.425),.46+.61*slab);
          concrete *= .98+grit*.76+brush*.082+slab*.12-.44*seam+.047*rim;
          float stain = smoothstep(.05,.36,n(p*.73+vec2(4.2,8.7))+n(p*.21)*.25);
          concrete *= 1.-.19*stain;
          rgb = concrete;
          if (!apron && lanes) {
            float lane = min(abs(p.x),abs(p.y));
            rgb *= 1.-.13*stripe(.38,lane-1.06,.42);
            rgb = mix(rgb,paint,stripe(.045,lane-4.03,aa)*.69);
            rgb = mix(rgb,taxi,stripe(.075,lane,aa)*(.95+grit*.13));
          }
          if (hangars) {
            // 地勤设备停放线避开塔台和滑行道，库门前保留一段斜纹警戒带。
            vec2 a = abs(p-vec2(8.2,-44.5))-vec2(2.6,1.65);
            vec2 b = abs(p-vec2(-6.2,-43.5))-vec2(2.1,1.38);
            float boxEdge = min(max(a.x,a.y),max(b.x,b.y));
            float hatch = stripe(.43,p.y+54.35,aa)*stripe(.16,mod(p.x+p.y,1.12)-.56,aa);
            hatch *= stripe(2.6,mod(p.x+7.,22.)-11.,aa);
            rgb = mix(rgb,paint,stripe(.052,boxEdge,aa)*.72);
            rgb = mix(rgb,taxi,hatch*.64);
          }
          if (apron) {
            vec4 mark = texture2D(pad, vec2(p.x,-p.y)/24.+.5);
            rgb = mix(rgb,mark.rgb*(.99+.49*grit-.22*seam-.08*stain),mark.a);
            rgb = mix(rgb,paint,stripe(.073,max(abs(p.x),abs(p.y))-11.6,aa));
            if(p.x>5.21) rgb = mix(rgb,taxi,stripe(.074,p.y,aa));
          }
          // 机坪局部浅积水：低频噪声选斑块，掠射角下反射天空色，俯视时保持低调。
          float wet = smoothstep(.61,.86,n(p*.17+vec2(11.,4.))*.62+n(p*.61+vec2(2.,7.))*.48+.5);
          vec3 viewRay = normalize(cameraPosition-vec3(p.x,0.,p.y));
          float grazing = pow(1.-clamp(viewRay.y,0.,1.),3.);
          float wetAmount = wet*(.055+.20*grazing)*(apron?1.:.42);
          rgb = mix(rgb,vec3(.64,.77,.89),wetAmount);
        }
        vec2 uv = vec2(p.x,-p.y)/256.+.5;
        float occlusion = texture2D(shade,uv).a;
        rgb *= mix(vec3(1.),vec3(.38,.47,.61),occlusion*(1.-smoothstep(120.,128.,max(abs(p.x),abs(p.y)))));
        // 俯视规划时保留地标对比度，主要按水平视程施加雾化。
        float distanceM = length((cameraPosition - vec3(p.x,0.,p.y))*vec3(1.,.23,1.));
        rgb = mix(rgb,vec3(.655,.781,.847),1.-exp(-distanceM*.00107));
        gl_FragColor = vec4(rgb,1.);
        #include <colorspace_fragment>
      }`,
  });
  const plane = new THREE.Mesh(new THREE.PlaneGeometry(8200, 8200), material);
  plane.rotation.x = -PI/2;
  plane.position.y = GROUND;
  return plane;
}

/** @brief 在 256 像素方格内分枝。针叶树分层垂枝，阔叶树让叶簇沿侧枝聚集并留出透光空隙。 */
function drawTree(ctx,kind,random) {
  const fir = kind<3;
  const spread = [52,71,43,81,36,69,52,83][kind];
  const bottom = [203,176,222,162,194,188,173,148][kind];
  const lean = (random()-.5)*(fir?8:27);
  const leaves = fir ? ['#182f2b','#243f32','#33503c','#46654a','#658055'] :
    ['#24382a','#344c2e','#506738','#6b8246','#8b9d5c'];
  function branch(x,y,endX,endY,width) {
    ctx.lineWidth=width;
    ctx.strokeStyle=width>2 ? '#534435' : '#433f31';
    ctx.beginPath(); ctx.moveTo(x,y); ctx.lineTo(endX,endY); ctx.stroke();
  }
  function spray(x,y,radius) {
    const light = random()+x*.004;
    for(let i=0; i<42; i++) {
      const a=random()*TAU, r=radius*random();
      const dx=Math.cos(a)*r, dy=Math.sin(a)*r*(fir ? .57 : 1);
      const size=(fir?2.3:3.4)*(1.38-r/radius)*(.8+random());
      const tone=light+random()*1.4+(dx*.55-dy)*1.75/radius;
      ctx.fillStyle=leaves[Math.min(4,Math.max(0,Math.floor(tone+.35)))];
      ctx.beginPath();
      ctx.ellipse(x+dx,y+dy,size*1.45,size*.81,random()-.5,0,TAU);
      ctx.fill();
    }
  }
  const trunk = y=>lean*(1-y/256);
  branch(0,256,trunk(bottom),bottom,fir?5:8);
  branch(trunk(bottom),bottom,trunk(86),86,4);
  branch(trunk(86),86,trunk(21),21,1.8);
  const levels = fir?15:9;
  for(let i=0; i<levels; i++) {
    const f=i/levels, y=bottom-(bottom-(fir?18:61))*f;
    const width = spread*(fir?1-f:Math.sqrt(1-(1.72*f-.72)**2));
    for(const side of [-1,1]) {
      const dx=side*width*(.58+.42*random());
      const dy=fir ? 3+random()*17 : -14-random()*22;
      const base=y+random()*7;
      branch(trunk(base),base,trunk(base)+dx,base+dy,1.9-f);
      for(let j=0; j<5; j++) {
        const u=(j+random())/5;
        const px=trunk(base)+dx*u, py=base+dy*u;
        const off=(fir?10:22)*(random()-.55);
        branch(px,py,px+side*3,py+off,.86);
        spray(px+side*3,py+off,fir ? 6+random()*6 : 12+random()*11);
      }
    }
  }
  if (fir) spray(trunk(32),32,8);
  spray(trunk(22),22,fir?6:15);
}

/** @brief 八种树形共享一张图集和一次实例绘制，林带内以地块控制树种与株高。 */
function treeLine(random,shadow) {
  const canvas=document.createElement('canvas');
  canvas.width=1024; canvas.height=512;
  const ctx=canvas.getContext('2d');
  for(let kind=0; kind<8; kind++) {
    ctx.save();
    ctx.translate(kind%4*256+128,Math.floor(kind/4)*256);
    ctx.beginPath(); ctx.rect(-124,4,248,252); ctx.clip();
    drawTree(ctx,kind,random);
    ctx.restore();
  }
  const map=new THREE.CanvasTexture(canvas);
  map.colorSpace=THREE.SRGBColorSpace;
  const values=[], shapes=[];
  for(let i=0; i<2800; i++) {
    const a=random()*TAU, d=74+random()*450;
    const x=Math.cos(a)*d, z=Math.sin(a)*d-(i>2010?410+random()*525:0);
    if((x>-80 && x<56 && z>-118 && z<150) || (x>-11 && x<53 && z<115)) continue;
    const grove=.5+.25*Math.cos(x*.073+z*.028)+.25*Math.sin(z*.106);
    const fir=random()<.19+grove*.55;
    const kind=fir ? Math.floor(random()*3) : 3+Math.floor(random()*5);
    const h=(fir?6.3:4.5)+random()*6.4+grove*3.4;
    const width=.83+random()*.37;
    values.push(x,z,h,kind);
    shapes.push(random()<.5 ? -width : width,.74+random()*.58,random()-.5);
    if(Math.max(Math.abs(x),Math.abs(z))<130) {
      const crown=h*width*(fir ? .39 : .56);
      shadow(x,z,crown,crown*.92,h*.64,true);
    }
  }
  const g=new THREE.InstancedBufferGeometry();
  g.setAttribute('position',new THREE.Float32BufferAttribute([-.5,0,0,.5,0,0,.5,1,0,-.5,1,0],3));
  g.setIndex([0,1,2,0,2,3]);
  g.setAttribute('tree',new THREE.InstancedBufferAttribute(new Float32Array(values),4));
  g.setAttribute('shape',new THREE.InstancedBufferAttribute(new Float32Array(shapes),3));
  g.instanceCount=values.length/4;
  const forest=new THREE.Mesh(g,new THREE.ShaderMaterial({
    uniforms:{leaves:{value:map}},
    vertexShader:`
      attribute vec4 tree;
      attribute vec3 shape;
      varying vec2 st;
      varying vec3 tint;
      varying float depth;
      void main() {
        vec3 right = vec3(viewMatrix[0][0],viewMatrix[1][0],viewMatrix[2][0]);
        vec3 up = vec3(viewMatrix[0][1],viewMatrix[1][1],viewMatrix[2][1]);
        float overhead = 1.-smoothstep(.16,.82,up.y);
        vec3 p=vec3(tree.x,${GROUND},tree.y)+right*position.x*tree.z*abs(shape.x);
        // 俯视时展示树冠，避免竖直树片从正上方看退化成一条线。
        p+=mix(vec3(0.,position.y,0.),up*(position.y-.55)*.85+vec3(0.,.56,0.),overhead)*tree.z;
        vec2 tile=vec2(mod(tree.w,4.),1.-floor(tree.w*.25));
        st=(tile+vec2(position.x*sign(shape.x)+.5,position.y))*vec2(.25,.5);
        depth=distance(p,cameraPosition);
        tint=shape.y*vec3(1.+.42*shape.z,1.+.16*shape.z,1.-.28*shape.z);
        depth*=1.-overhead*.64;
        gl_Position=projectionMatrix*viewMatrix*vec4(p,1.);
      }`,
    fragmentShader:`
      uniform sampler2D leaves;
      varying vec2 st;
      varying vec3 tint;
      varying float depth;
      void main() {
        vec4 c=texture2D(leaves,st);
        if(c.a<.33) discard;
        vec3 rgb=mix(c.rgb*tint,vec3(.45,.61,.68),1.-exp(-depth*.00118));
        gl_FragColor=vec4(rgb,1.);
        #include <colorspace_fragment>
      }`,
  }));
  forest.frustumCulled=false;
  return forest;
}

/** @brief 把固定建筑与植被的阴影一次烘入地面，飞行过程中无需重画。 */
function airport(random, material) {
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = 1536;
  const ctx = canvas.getContext('2d');
  ctx.translate(768, 768);
  ctx.scale(6, 6);
  ctx.fillStyle = 'rgba(0,0,0,.81)';
  const b = batch();
  const {box, cylinder, beam} = b;
  const pearl = 0xe4ebe8, silver = 0x96aabb, blue = 0x396186, glass = 0x24445e, red = 0xec502a;
  const shadowAngle = Math.atan2(SUN.z,SUN.x);

  function shadow(x, z, width, depth, height, tree=false) {
    const X = x - SUN.x*height, Z = z - SUN.z*height;
    const w = width/2, d = depth/2;
    if (tree) {
      ctx.beginPath(); ctx.ellipse(X,Z,w+height*.19,d,shadowAngle,0,TAU); ctx.fill();
      ctx.beginPath(); ctx.ellipse((X+x)/2,(Z+z)/2,height*.44,.16,shadowAngle,0,TAU); ctx.fill();
      return;
    }
    ctx.beginPath();
    ctx.moveTo(X-w, Z+d); ctx.lineTo(X-w, Z-d); ctx.lineTo(X+w, Z-d);
    ctx.lineTo(x+w, z-d); ctx.lineTo(x+w, z+d); ctx.lineTo(x-w, z+d); ctx.fill();
  }

  const tx = -.8, tz = -49;
  shadow(tx,tz,5,5,12);
  box(pearl,tx,5,tz,3.3,10,3.35);
  box(silver,tx,1,tz,5.6,2,5.6);
  for (let j=0; j<4; j++) {
    box(blue, tx, 2.8+j*1.66, tz+1.69, 2.62, .68, .1);
    box(blue, tx+1.68, 2.8+j*1.66, tz, .12, .68, 2.63);
    for (const offset of [-.68,0,.68]) box(pearl,tx+offset,2.8+j*1.66,tz+1.76,.056,.69,.06);
    box(silver,tx,3.18+j*1.66,tz+1.79,2.86,.067,.23);
  }
  box(glass,tx,1,tz+2.84,1.58,1.98,.15);
  box(pearl,tx,1.04,tz+2.93,.06,1.99,.03);
  box(blue,tx,2.15,tz+2.84,2.14,.18,1.14);
  cylinder(blue,tx,9.3,tz,3.44,2.08,1.28,8);
  cylinder(pearl,tx,10,tz,3.8,3.8,.29,8);
  cylinder(0x335773,tx,11.24,tz,3.22,2.71,2.23,8);
  cylinder(0x557b93,tx,11.91,tz,3.23,3.03,.83,8);
  cylinder(pearl,tx,12.44,tz,3.56,3.6,.27,8);
  cylinder(red,tx,12.65,tz,3.26,3.43,.15,8);
  for(let i=0; i<8; i++) {
    const a=i*PI/4, x=Math.sin(a), z=Math.cos(a);
    beam(pearl,[tx+2.7*x,10.12,tz+2.7*z],[tx+3.24*x,12.42,tz+3.24*z],.071);
    beam(silver,[tx+3.6*x,10,tz+3.6*z],[tx+3.6*x,10.8,tz+3.6*z],.037);
    beam(silver,[tx+3.6*x,10.8,tz+3.6*z],[tx+3.6*Math.sin(a+PI/4),10.8,tz+3.6*Math.cos(a+PI/4)],.04);
  }
  cylinder(pearl,tx+.8,14.35,tz,.045,.09,3.4);
  cylinder(red,tx+.8,16.12,tz,.09,.09,.21);
  b.add(new THREE.SphereGeometry(.87,12,8),pearl,tx-1,13.27,tz);

  // 滑行道边灯与低矮导向牌，人眼可凭这些已知尺度判断离地高度。
  for (const x of [16.65,37.35]) {
    for (let z=-1110; z<110; z+=30) {
      cylinder(0x354353,x,.19,z,.062,.085,.38,6);
      cylinder(0xf8ca5f,x,.42,z,.096,.11,.12,6);
    }
  }
  for (const x of [-11.4,11.4]) {
    for (const z of [-11.4,11.4]) {
      cylinder(0x4a5559,x,.067,z,.14,.17,.13);
      cylinder(0x15bda1,x,.172,z,.088,.11,.085);
      shadow(x,z,.32,.32,.21);
    }
  }

  // 机坪围栏给近景和林带之间增加一层尺度参照。
  for (let j=0; j<40; j++) {
    const z=62-j*5;
    cylinder(silver,52,1,z,.046,.056,2,6);
    if(j>0) for(const h of [.65,1.76]) box(0x708297,52,h,z+2.5,.05,.052,5);
  }
  addAirportUpgrades(b,shadow);
  const forest=treeLine(random,shadow);
  for (let j=0; j<7; j++) {
    cylinder(j%2===0 ? pearl : red, 12.9, .45+j*.9,-14,.047,.055,.9,8);
  }
  cylinder(silver,12.9,.22,-14,.14,.25,.5,12);
  shadow(12.9,-14,.12,.12,6.3);
  const map = new THREE.CanvasTexture(canvas);
  const mesh = b.mesh(material);
  mesh.position.y = GROUND;
  return {mesh,map,forest};
}

/** @brief 在同一场景下创建离线景物，回调只接收相机和实测风分量。 */
export function createScenery(scene) {
  let seed = 15837;
  const random = () => (seed = (Math.imul(1664525,seed)+1013904223) >>> 0)/4294967296;
  const noise = noiseMap(random);
  const sky = skyDome(noise);
  const material = new THREE.MeshLambertMaterial({vertexColors: true});
  const {mesh,map,forest} = airport(random, material);
  scene.fog = new THREE.FogExp2(0xd0e2ec, .000423);
  scene.add(sky, mountains(random), mesh, forest, field(noise, padMap(), map));

  const cloth = batch();
  for (let i=0; i<5; i++) {
    const band=new THREE.CylinderGeometry(.34-.04*i,.30-.04*i,.46,20,1,true);
    cloth.add(band,i%2 ? 0xffffff : 0xff5525,0,-.23-.46*i,0);
  }
  cloth.add(new THREE.TorusGeometry(.34,.014,6,24),0x87919b,0,0,0,[1,1,1],
    new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1,0,0),PI/2));
  for (let i=0;i<3;i++) {
    const a=i*TAU/3;
    cloth.beam(0x697484,[0,.1,0],[.34*Math.cos(a),0,.34*Math.sin(a)],.008,5);
  }
  const sock = cloth.mesh(new THREE.MeshLambertMaterial({vertexColors:true,side:THREE.DoubleSide}));
  sock.position.set(12.9,GROUND+6.26,-14);
  scene.add(sock);
  const down = new THREE.Vector3(0,-1,0), direction = new THREE.Vector3();
  return (camera, wind, t) => {
    sky.position.copy(camera.position);
    // 风速未知时风袋下垂。仅用水平风决定下风侧，飘动随回放时钟一起暂停。
    const n = wind?.[0], e = wind?.[1];
    const speed = Number.isFinite(n) && Number.isFinite(e) ? Math.hypot(n,e) : 0;
    if (!speed || !Number.isFinite(speed)) {
      sock.quaternion.identity();
      return;
    }
    direction.set(e/speed,-1.6/speed-.07*Math.sin(t*4.2),-n/speed).normalize();
    sock.quaternion.setFromUnitVectors(down,direction);
  };
}
