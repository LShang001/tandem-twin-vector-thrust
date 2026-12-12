/** @file volume.js @module LinkHub/空间三维仪表
 * @brief 将工作台模型置于卡面前方，按双眼视角渲染。
 * @details 两张卡共享静态网格，轨迹缓冲按需更新。卡片位置固定，遥测只影响卡片内部的对象。
 * @frame 北东下转为东、上、负北，模型安装沿用 att3d @units 米、度 */
import * as T from '../xr/vendor/graphics.js';
import {attitudeMatrix,visitLanderFaces} from '../att3d.js';
import {tilt,px} from './scene.js';

function modelGeometry(){
  const positions=[],normals=[],colors=[],tint=new T.Color();
  visitLanderFaces((vertices,normal,rgb)=>{
    tint.setRGB(rgb[0]/255,rgb[1]/255,rgb[2]/255,T.SRGBColorSpace);
    for(const i of [0,1,2,0,2,3]){
      positions.push(...vertices[i]);normals.push(...normal);colors.push(tint.r,tint.g,tint.b);
    }
  });
  const geometry=new T.BufferGeometry();
  geometry.setAttribute('position',new T.Float32BufferAttribute(positions,3));
  geometry.setAttribute('normal',new T.Float32BufferAttribute(normals,3));
  geometry.setAttribute('color',new T.Float32BufferAttribute(colors,3));
  return geometry;
}

function segments(limit){
  const g=new T.BufferGeometry();
  const p=new T.Float32BufferAttribute(new Float32Array(limit*6),3);
  const rgb=new T.Float32BufferAttribute(new Float32Array(limit*6),3);
  const tint=new T.Color();
  g.setAttribute('position',p);g.setAttribute('color',rgb);g.setDrawRange(0,0);
  const lines=new T.LineSegments(g,new T.LineBasicMaterial({vertexColors:true}));
  lines.frustumCulled=false;
  lines.fill=values=>{
    let i=0;
    for(const {a,b,color} of values){
      if(i+2>p.count)break;
      tint.set(color);
      for(const pt of [a,b]){p.setXYZ(i,...pt);rgb.setXYZ(i++,tint.r,tint.g,tint.b);}
    }
    g.setDrawRange(0,i);p.needsUpdate=rgb.needsUpdate=true;
  };
  return lines;
}

// 头显中 WebGL 线宽通常固定为一个像素，轨迹改用有截面的彩色管带。
function ribbon(){
  const g=new T.BufferGeometry(),cap=240*6*6*3;
  const p=new T.Float32BufferAttribute(new Float32Array(cap),3);
  const rgb=new T.Float32BufferAttribute(new Float32Array(cap),3);
  g.setAttribute('position',p);g.setAttribute('color',rgb);g.setDrawRange(0,0);
  const mesh=new T.Mesh(g,new T.MeshBasicMaterial({vertexColors:true,side:T.DoubleSide}));
  const a=new T.Vector3(),b=a.clone(),t=a.clone(),u=a.clone(),v=a.clone(),ref=a.clone(),tint=new T.Color();
  const circle=Array.from({length:7},(_,i)=>[Math.cos(i*Math.PI/3)*2.1,Math.sin(i*Math.PI/3)*2.1]);
  mesh.frustumCulled=false;
  mesh.fill=values=>{
    let i=0;
    function vertex(q,j){
      const [x,y]=circle[j];
      p.setXYZ(i,q.x+x*u.x+y*v.x,q.y+x*u.y+y*v.y,q.z+x*u.z+y*v.z);
      rgb.setXYZ(i++,tint.r,tint.g,tint.b);
    }
    for(const s of values){
      a.fromArray(s.a);b.fromArray(s.b);t.subVectors(b,a);
      if(t.lengthSq()<1e-10||i+36>p.count)continue;
      t.normalize();ref.set(0,Math.abs(t.y)>.96?0:1,Math.abs(t.y)>.96?1:0);
      u.crossVectors(t,ref).normalize();v.crossVectors(t,u);tint.set(s.color);
      for(let j=0;j<6;j++){
        vertex(a,j);vertex(b,j);vertex(b,j+1);vertex(a,j);vertex(b,j+1);vertex(a,j+1);
      }
    }
    g.setDrawRange(0,i);p.needsUpdate=rgb.needsUpdate=true;
  };
  return mesh;
}

export function volumes(){
  const geometry=modelGeometry();
  const material=new T.MeshBasicMaterial({vertexColors:true,side:T.DoubleSide});
  // 在观察空间使用同一主光和轮廓光，让两眼都能读清舱窗、环带和支架。
  material.onBeforeCompile=shader=>{
    shader.vertexShader='varying vec3 vFace;\n'+shader.vertexShader.replace('#include <begin_vertex>',
      '#include <begin_vertex>\nvFace = normalize(normalMatrix * normal);');
    shader.fragmentShader='varying vec3 vFace;\n'+shader.fragmentShader.replace('#include <color_fragment>', `
      #include <color_fragment>
      vec3 n = normalize(vFace);
      float key = max(0., dot(n, normalize(vec3(-.53,.6,.6))));
      float rim = max(0., dot(n, normalize(vec3(.87,.4,.21))));
      diffuseColor.rgb *= .22 + .91 * key + .45 * rim;
      diffuseColor.rgb += .15 * pow(key,18.);`);
  };
  const objects=[];
  function attach(panel){
    const {card}=panel.userData;
    const stage=new T.Group();stage.scale.setScalar(px);
    stage.position.set(-138*px,-5*px,.158);stage.rotation.set(...tilt);panel.add(stage);
    const body=new T.Mesh(geometry,material);body.name='body-'+card.id;body.matrixAutoUpdate=false;
    const grid=segments(128),trail=card.id==='six'?ribbon():segments(1),marker=new T.Mesh(new T.SphereGeometry(5,12,8),new T.MeshBasicMaterial({color:0xffce7a}));
    trail.name='trail-'+card.id;marker.name='marker-'+card.id;
    stage.add(grid,trail,body,marker);
    objects.push({card,body,grid,trail,marker});
  }
  function update(){
    for(const {card,body,grid,trail,marker} of objects){
      const v=card.view;
      if(!v)continue;
      grid.fill(v.lines);trail.fill(v.tail);
      marker.visible=v.six&&v.located&&!v.pose;marker.position.set(...v.center);
      body.visible=!!v.pose;
      if(!v.pose)continue;
      const {roll,pitch,yaw}=v.pose;
      const [n,e,d]=attitudeMatrix(roll,pitch,yaw),k=v.body,[x,y,z]=v.center;
      // @formula p = [E, -D, -N]，先执行原版姿态旋转，再转换显示基。@ref MOD-002 §0.2
      body.matrix.set(k*e[0],k*e[1],k*e[2],x,-k*d[0],-k*d[1],-k*d[2],y,
        -k*n[0],-k*n[1],-k*n[2],z,0,0,0,1);
      body.matrixWorldNeedsUpdate=true;
    }
  }
  function dispose(){
    for(const {grid,trail,marker} of objects)for(const obj of [grid,trail,marker]){
      obj.geometry.dispose();obj.material.dispose();
    }
    geometry.dispose();material.dispose();
  }
  return {attach,update,dispose};
}
