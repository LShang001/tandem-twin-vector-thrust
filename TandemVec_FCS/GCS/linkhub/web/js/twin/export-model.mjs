/**
 * @file export-model.mjs @module LinkHub/机库模型导出
 * @brief 导出可见机体、各级摆座和两个独立转子节点，保留顶点颜色与局部变换。
 * @details 仅支持本机库生成的静态索引几何，剔除模拟旋转产生的虚影。着色器织纹由基础色近似。
 * @frame Three.js 右手 Y 向上 @units m @ref Khronos glTF 2.0 §2.7、§3.6
 */
export function exportModel(root) {
  const doc={asset:{version:'2.0',generator:'UniGNC LinkHub',extras:{purpose:'Photo/video-referenced visual model. Approximate dimensions.'}},
    scene:0,scenes:[{nodes:[0]}],nodes:[],meshes:[],materials:[],accessors:[],bufferViews:[],buffers:[]};
  const bin=[], mats=new Map();
  let length=0;
  function write(array,target) {
    const view=doc.bufferViews.length;
    doc.bufferViews.push({buffer:0,byteOffset:length,byteLength:array.byteLength,target});
    const pad=(-array.byteLength)&3;
    bin.push(array,new Uint8Array(pad)); length+=array.byteLength+pad;
    return view;
  }
  function attribute(attr,position=false) {
    const data=attr.array, n=doc.accessors.length;
    const entry={bufferView:write(data,34962),componentType:5126,type:'VEC3',count:attr.count};
    if(position) {
      const min=[Infinity,Infinity,Infinity],max=[-Infinity,-Infinity,-Infinity];
      for(let i=0;i<data.length;i++) {
        const j=i%3;min[j]=Math.min(min[j],data[i]);max[j]=Math.max(max[j],data[i]);
      }
      entry.min=min;entry.max=max;
    }
    doc.accessors.push(entry);return n;
  }
  function finish(mat) {
    if (!mats.has(mat)) {
      const m={name:mat.name,doubleSided:true,pbrMetallicRoughness:{
        metallicFactor:mat.metalness??0,roughnessFactor:mat.roughness??.48}};
      if(mat.name==='light') {
        doc.extensionsUsed=['KHR_materials_unlit'];m.extensions={KHR_materials_unlit:{}};
      }
      mats.set(mat,doc.materials.length);doc.materials.push(m);
    }
    return mats.get(mat);
  }
  function visit(obj) {
    if(!obj.visible || obj.material?.transparent) return null;
    const index=doc.nodes.length;
    const item={name:obj.name,translation:obj.position.toArray(),rotation:obj.quaternion.toArray(),scale:obj.scale.toArray()};
    doc.nodes.push(item);
    if(obj.isMesh) {
      const g=obj.geometry, {position,normal,color}=g.attributes;
      const attributes={POSITION:attribute(position,true),NORMAL:attribute(normal),COLOR_0:attribute(color)};
      const indices=doc.accessors.length;
      doc.accessors.push({bufferView:write(g.index.array,34963),componentType:g.index.array.BYTES_PER_ELEMENT===2?5123:5125,
        count:g.index.count,type:'SCALAR'});
      item.mesh=doc.meshes.length;
      doc.meshes.push({name:obj.name,primitives:[{attributes,indices,material:finish(obj.material)}]});
    }
    const children=obj.children.map(visit).filter(n=>n!==null);
    if(children.length) item.children=children;
    return index;
  }
  visit(root);
  doc.buffers.push({byteLength:length});
  const text=new TextEncoder().encode(JSON.stringify(doc));
  const pad=new Uint8Array((-text.length)&3).fill(32),jsonSize=text.length+pad.length;
  // GLB 文件头和两个块头均使用小端整数。JSON 用空格补齐，二进制块用零补齐。
  const header=new Uint32Array([0x46546c67,2,28+jsonSize+length,jsonSize,0x4e4f534a]);
  return new Blob([header,text,pad,new Uint32Array([length,0x004e4942]),...bin],{type:'model/gltf-binary'});
}
