/** @file mission-geo.js @module LinkHub/任务地图
 * @brief WGS84 局部投影、XYZ 底图、指划轨迹简化和航点交换
 * @frame 地理经纬度，局部坐标按 NED 的 D 取反
 * @units 度、m、CSS 像素
 * @ref MOD-002
 */
import {api,askConfirm,funcAge,state,toast} from './core.js';
const rad=Math.PI/180;
export function anchorOf(a){
  if(!a||!Number.isFinite(a.lat)||!Number.isFinite(a.lon)||!Number.isFinite(a.alt)||
      Math.abs(a.lat)>84||Math.abs(a.lon)>179.99||a.alt<2||a.alt>30)throw new Error('请输入有效的 WGS84 坐标和 2–30 m 悬停高度');
  return {lat:a.lat,lon:a.lon,alt:a.alt};
}
// @formula 每度弧长分别为 M·π/180 和 N·cosφ·π/180，短距离使用原点处 WGS84 曲率。
// @ref REF-120 地球椭球模型。北东坐标只在局部任务边界内下发。
function scale(a){
  const f=a.lat*rad,e2=.00669437999014,k=1-e2*Math.sin(f)**2,N=6378137/Math.sqrt(k);
  return [N*(1-e2)/k*rad,N*Math.cos(f)*rad];
}
export function globalPoint(a,p){
  const [north,east]=scale(a);
  return {lat:+(a.lat+p.n/north).toFixed(7),lon:+(a.lon+p.e/east).toFixed(7),alt:+(a.alt+p.up).toFixed(2),speed:p.speed,hold:p.hold};
}
export function localPoint(a,p){
  const [north,east]=scale(a);
  return {n:+((p.lat-a.lat)*north).toFixed(2),e:+((p.lon-a.lon)*east).toFixed(2),
    up:+(p.alt-a.alt).toFixed(2),speed:p.speed??.5,hold:p.hold??0};
}
// @formula 点到闭线段的垂距，分裂直到每段偏差小于用户选择的米制容差。
// @ref PROTOCOL-001 地面静态轨迹。简化后仍由原规划器复核所有线段与禁入区。
export function simplify(points,tol){
  if(points.length<=2)return points;
  const used=new Set([0,points.length-1]),stack=[[0,points.length-1]];
  while(stack.length){
    const [i,j]=stack.pop(),p=points[i],dn=points[j].n-p.n,de=points[j].e-p.e;
    let worst=tol,found=-1;
    for(let k=i+1;k<j;k++){
      const n=points[k].n-p.n,e=points[k].e-p.e,t=Math.max(0,Math.min(1,(dn*n+de*e)/(dn*dn+de*de||1)));
      const err=Math.hypot(n-t*dn,e-t*de);
      if(err>worst){worst=err;found=k;}
    }
    if(found!==-1){used.add(found);stack.push([i,found],[found,j]);}
  }
  return points.filter((p,i)=>used.has(i));
}
export function basemap(map,draw){
  const cache=new Map();let dead=false;
  map.background=({c,w,h,m},a)=>{
    if(!a||!map.layer)return;
    // @formula 球面墨卡托 XYZ 的横向世界坐标 u=(λ+180)/360，纵向 v=(1−asinh(tanφ)/π)/2。
    // @ref MOD-002 仅用于图像显示，飞控航线仍使用 WGS84 北东距离。
    const center=globalPoint(a,{n:map.n,e:map.e,up:0}),lat=center.lat*rad;
    const z=Math.max(3,Math.min(19,Math.ceil(Math.log2(40075016.69*Math.cos(lat)*m/256))));
    const tiles=2**z,u=(center.lon+180)/360*tiles,v=(1-Math.asinh(Math.tan(lat))/Math.PI)/2*tiles;
    const [north,east]=scale(a),sx=m*east*360/tiles,sy=m*north*360*Math.cos(lat)/tiles;
    c.save();c.globalAlpha=.72;
    for(let x=Math.floor(u-w/2/sx);x<=u+w/2/sx;x++)for(let y=Math.floor(v-h/2/sy);y<=v+h/2/sy;y++){
      const url=`/tiles/${map.layer}/${z}/${x}/${y}`;
      if(!cache.has(url)){
        const image=new Image();image.onload=()=>{if(!dead)draw();};image.src=url;
        if(cache.size>=64)cache.delete(cache.keys().next().value);
        cache.set(url,image);
      }
      const image=cache.get(url);
      if(image.complete&&image.naturalWidth)c.drawImage(image,w/2+(x-u)*sx,h/2+(y-v)*sy,sx+.5,sy+.5);
    }
    c.restore();
  };
  return ()=>{dead=true;cache.clear();};
}
export function setupGeo(root,map,read,edit,draw){
  const $=name=>root.querySelector('[data-m="'+name+'"]');
  const values=()=>anchorOf({lat:$('lat').valueAsNumber,lon:$('lon').valueAsNumber,alt:$('alt').valueAsNumber});
  function sync(){
    const a=read().spec.anchor;
    $('lat').value=a?.lat??'';$('lon').value=a?.lon??'';$('alt').value=a?.alt??10;
    $('origin').textContent=a?`WGS84　${a.lat.toFixed(7)}, ${a.lon.toFixed(7)} · 悬停 ${a.alt} m`:'局部坐标 · 尚未绑定地理原点';
    $('archiveWrite').disabled=!a||!read().plan;
    if(!a){map.layer='';$('layer').value='';$('credit').textContent='';}
  }
  function bind(a){edit(()=>{read().spec.anchor=anchorOf(a);},true);sync();}
  $('bind').onclick=()=>{try{bind(values());}catch(e){toast(e.message,'err');}};
  $('unbind').onclick=()=>edit(()=>{delete read().spec.anchor;});
  $('fix').onclick=()=>{
    const gps=state.tele?.[48],age=funcAge(48);
    if(state.status?.replay?.on||!gps||gps.gps_fix<3||age==null||age<0||age>1000||!(gps.gps_lat||gps.gps_lon)){
      toast('没有有效的实时三维定位，请手填地图参考点','err');return;
    }
    try{bind({lat:gps.gps_lat,lon:gps.gps_lon,alt:$('alt').valueAsNumber});}catch(e){toast(e.message,'err');}
  };
  $('layer').onchange=()=>{
    if(!read().spec.anchor){$('layer').value='';toast('请先设置地理原点');return;}
    map.layer=$('layer').value;
    $('credit').textContent=map.layer==='osm'?'© OpenStreetMap contributors':map.layer==='esri'?'Esri · Maxar · Earthstar Geographics · GIS User Community':'';draw();
  };
  async function transfer(write){
    const {spec,plan}=read(),a=spec.anchor,proto=state.status?.protocol;
    if(!a)throw new Error('请先绑定地图参考点');
    if(!state.status?.running||state.status.replay?.on)throw new Error('请先连接实时飞控并退出回放');
    const data={action:write?'write':'read'};
    if(write){
      if(!plan)throw new Error('请先通过规划校验');
      if(spec.continuous||spec.guided)throw new Error('地理航点库不携带飞越和制导标志，请用 JSON 保存并通过任务执行下发');
      if(!await askConfirm(`以 ${proto} 写入 ${plan.route.length} 个地理点并逐项读回。${proto==='anocom'?'ANO 另含 HOME，不传驻留。':'MAVLink 不传逐点速度。'}此操作覆盖临时列表，不启动飞行。`,{title:'写入上锁飞控的航点库'}))return;
      if(read().plan!==plan||state.status.protocol!==proto)throw new Error('航线或协议已改变');
      data.confirm=proto;data.home={lat:a.lat,lon:a.lon,alt:0};
      data.points=plan.route.map(p=>({...globalPoint(a,p),hold:proto==='anocom'?0:p.hold}));
    }
    $('archiveStatus').textContent='正在交换航点…';
    const result=await api('/api/mission/archive',{method:'POST',body:data});
    if(!write&&result.points.length){
      const points=result.points.map(p=>localPoint(a,p));
      const next={...spec,continuous:false,guided:false,points};await api('/api/mission/plan',{method:'POST',body:next});
      if(read().spec!==spec||read().plan!==plan)throw new Error('本地航线已改变，未覆盖');
      edit(()=>{spec.points=points;spec.continuous=false;spec.guided=false;},true);
    }
    $('archiveStatus').textContent=`${result.protocol} · ${result.points.length} 点${write?'已读回校验':'已读取'}`;
  }
  for(const key of ['archiveRead','archiveWrite'])$(key).onclick=()=>transfer(key==='archiveWrite').catch(e=>{$('archiveStatus').textContent=e.message;});
  return sync;
}
