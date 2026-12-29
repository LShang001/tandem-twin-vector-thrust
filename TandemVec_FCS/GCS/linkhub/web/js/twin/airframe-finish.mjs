/**
 * @file airframe-finish.mjs
 * @module LinkHub/数字孪生/机体表面
 * @brief 金属、碳布、注塑、阻焊与橡胶的表面响应。无需下载环境贴图。
 * @frame 纹理绑定毫米零件坐标。反射在观察空间计算。@ref MOD-002 §0
 * @units mm，颜色与粗糙度无量纲。
 */
import * as T from '/twin-assets/three/three.module.js';

/** @brief 光带按观察方向采样，缎面反射比亮金属更宽更弱。 */
const studioReflection=`
  vec3 V=normalize(vViewPosition);
  vec3 R=reflect(-V,normal);
  float edge=pow(1.-max(0.,dot(normal,V)),4.);
  float spread=roughnessFactor*roughnessFactor;
  float left=1.-smoothstep(.09,.14+spread,abs(R.x+.56+.12*R.y));
  float right=1.-smoothstep(.04,.08+spread,abs(R.x-.73));
  float ceiling=smoothstep(.4,.94,R.y);
  float base=1.-smoothstep(-.95,-.2,R.y);
  vec3 boxes=vec3(.94,.968,1.)*(.12+1.28*left+.63*ceiling)+
    vec3(.78,.88,1.)*(1.5*right+.14*base);
  vec3 reflectance=mix(vec3(.042),diffuseColor.rgb,metalnessFactor);
  outgoingLight+=boxes*mix(reflectance,vec3(.55),edge)*(1.-.83*roughnessFactor);
  #include <opaque_fragment>`;

/** @brief 局部纹理使用像素导数淡出高频，在整机视角避免细纹闪烁。 */
const grain={
  carbon:`
    vec2 uv=vec2(localMM.x+localMM.z*.68,localMM.y-localMM.z*.71);
    vec2 g=vec2(uv.x+uv.y,uv.x-uv.y)*.51;
    float res=1.-smoothstep(.26,.94,length(fwidth(g)));
    float over=step(2.,mod(floor(g.x)-floor(g.y),4.));
    float f=mix(g.x,g.y,over);
    float tow=sin(3.14159*fract(f));
    float thread=.04*sin(f*25.1327)*(1.-smoothstep(.04,.19,fwidth(f)));
    diffuseColor.rgb*=1.+res*(.48*(tow-.55)+.29*(over-.5)+thread);`,
  polymer:`
    float layers=localMM.y*3.6;
    diffuseColor.rgb*=1.+.022*cos(layers*6.28318)*(1.-smoothstep(.1,.5,fwidth(layers)));`,
  metal:`
    float cut=localMM.y*6.7;
    diffuseColor.rgb*=1.+.048*sin(cut*6.28318)*(1.-smoothstep(.06,.48,fwidth(cut)));`,
};

export function finishes() {
  const paints={light:new T.MeshBasicMaterial({vertexColors:true})};
  paints.light.name='light';
  for(const [name,roughness,metalness] of [
    ['polymer',.51,.055],['metal',.295,.64],['board',.37,.09],['rubber',.8,.01],['carbon',.48,.1],
  ]) {
    const mat=new T.MeshStandardMaterial({vertexColors:true,side:T.DoubleSide,roughness,metalness});
    mat.name=name;paints[name]=mat;
    mat.customProgramCacheKey=()=>`airframe-v2-${name}`;
    mat.onBeforeCompile=shader=>{
      const varying='varying vec3 localMM;\n';
      shader.vertexShader=varying+shader.vertexShader.replace('#include <begin_vertex>',
        '#include <begin_vertex>\nlocalMM=position;');
      shader.fragmentShader=varying+shader.fragmentShader
        .replace('#include <color_fragment>','#include <color_fragment>\n'+(grain[name]??''))
        .replace('#include <opaque_fragment>',studioReflection);
    };
  }
  return paints;
}

/** @brief 板灯的光晕与实体窗口分开，在主模型被遮挡时同样受深度测试。 */
export function indicatorGlow(lamps,name) {
  const geo=new T.BufferGeometry();
  const points=[],colors=[];
  for(const [x,y,z,color] of lamps) {
    points.push(x*.001,y*.001,z*.001);colors.push(...new T.Color(color).toArray());
  }
  geo.setAttribute('position',new T.Float32BufferAttribute(points,3));
  geo.setAttribute('color',new T.Float32BufferAttribute(colors,3));
  const material=new T.ShaderMaterial({transparent:true,depthWrite:false,vertexColors:true,blending:T.AdditiveBlending,
    vertexShader:`varying vec3 hue;
      void main(){
        hue=color;vec4 p=modelViewMatrix*vec4(position,1.);
        gl_PointSize=clamp(6.5*projectionMatrix[1][1]/max(.01,-p.z),2.,90.);
        gl_Position=projectionMatrix*p;
      }`,
    fragmentShader:`varying vec3 hue;
      void main(){
        vec2 d=gl_PointCoord-.5;float r=dot(d,d);
        gl_FragColor=vec4(hue,.42*exp(-r*22.)+.49*exp(-r*340.));
        #include <colorspace_fragment>
      }`,
  });
  const glow=new T.Points(geo,material);glow.name=name;glow.renderOrder=3;return glow;
}
