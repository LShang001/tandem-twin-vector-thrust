/** @file mission-design.js @module LinkHub/任务设计
 * @brief 参数化航线、航段编辑及草稿。仅生成规划输入，不进入飞控通信。
 * @frame 北东上相对授权点，航向从北顺时针 @units m、s、度
 * @ref MOD-002、PROTOCOL-001
 */
export const round=v=>Math.round(v*100)/100;
export function pattern(kind,options){
  const {width,depth,bearing,lanes,up,speed,hold}=options;
  if(![width,depth,bearing,lanes,up,speed,hold].every(Number.isFinite)||!Number.isInteger(lanes)||lanes<2||lanes>24||
    width<1||depth<1||width>40||depth>40||speed<.2||speed>1||hold<0||hold>20||Math.abs(up)>5||Math.abs(bearing)>360)
    throw Error('检查模板尺寸、航向、速度、高度与驻留时间');
  const a=bearing*Math.PI/180, points=[];
  // @formula 局部前、右向量转北东；模板在授权点前方展开。圆周和八字离散为逐点停稳航线。
  function add(x,y){points.push({n:round(x*Math.cos(a)-y*Math.sin(a)),e:round(x*Math.sin(a)+y*Math.cos(a)),up,speed,hold});}
  if(kind==='grid'){
    for(let i=0;i<lanes;i++){
      const y=width*(i/(lanes-1)-.5);
      add(i%2?depth:0,y);add(i%2?0:depth,y);
    }
  }else if(kind==='rectangle'){
    add(0,-width/2);add(depth,-width/2);add(depth,width/2);add(0,width/2);add(0,0);
  }else if(kind==='circle'||kind==='eight'){
    const count=Math.max(8,lanes*2);
    for(let i=1;i<=count;i++){
      const t=2*Math.PI*i/count;
      if(kind==='circle')add(width/2*(1-Math.cos(t)),width/2*Math.sin(t));
      else add(depth/2*Math.sin(t),width/2*Math.sin(2*t));
    }
  }else throw Error('未知模板');
  return points;
}

export function modify(points,index,kind){
  const result=points.slice(),p=result[index];
  if(!p)throw Error('请先选择一个航点');
  if(kind==='insert'){
    const from=result[index-1]||{n:0,e:0,up:0};
    const middle={...p,hold:0};
    for(const key of ['n','e','up'])middle[key]=round((from[key]+p[key])/2);
    result.splice(index,0,middle);
  }else if(kind==='copy')result.splice(++index,0,{...p});
  else if(kind==='delete')result.splice(index,1);
  else if(kind==='earlier'||kind==='later'){
    const next=index+(kind==='earlier'?-1:1);
    if(!result[next])throw Error('已经在边界');
    [result[next],result[index]]=[p,result[next]];index=next;
  }
  if(result.length>128)throw Error('最多 128 个点');
  return {points:result,index:Math.min(index,result.length-1)};
}

export function nearest(points,p,scale){
  let best=-1,limit=17;
  points.forEach((q,i)=>{
    const dist=Math.hypot(q.n-p.n,q.e-p.e)*scale;
    if(dist<limit){limit=dist;best=i;}
  });
  return best;
}

export function csvPoints(text){
  const rows=text.trim().split(/\r?\n/);
  if(rows.shift()?.trim()!=='n,e,up,speed,hold'||!rows.length||rows.length>128)
    throw Error('CSV 首行需为 n,e,up,speed,hold，最多 128 行');
  return rows.map((line,i)=>{
    const cols=line.split(',').map(s=>s.trim());
    if(cols.length!==5||cols.some(s=>!s||!Number.isFinite(Number(s))))throw Error('CSV 第 '+(i+2)+' 行数值有误');
    const [n,e,up,speed,hold]=cols.map(Number);return {n,e,up,speed,hold};
  });
}

export function samplePlan(plan,t){
  // @formula 五次平滑时间律；在驻留及交接缓冲中位置保持、速度归零。二分定位所属段。
  const route=plan.route;
  let i=0,j=route.length;
  while(i<j){const mid=(i+j)>>1;if(route[mid].start<=t)i=mid+1;else j=mid;}
  const index=Math.max(0,i-1),a=route[index-1]||{n:0,e:0,up:0},b=route[index];
  const u=Math.min(1,Math.max(0,(t-b.start)/b.seconds)),s=u*u*u*(10+u*(-15+6*u));
  // @formula P=A+(B−A)s+T(v·t·u³(1+3t)−w·u·t³(1+3u))，u=1−t。
  // @ref FlightMission.h hermite，端点加速度为零，使用解析导数计算速度。
  const r=1-u,d=30*u*u*r*r/b.seconds;
  const x=b.seconds*u*r*r*r*(1+3*u),y=-b.seconds*r*u*u*u*(1+3*r);
  const dx=r*r*(1+2*u-15*u*u),dy=u*u*(1+2*r-15*r*r);
  const p={index,waiting:u===1,waypoint:b.waypoint};let sum=0;
  for(const [i,key] of ['n','e','up'].entries()){
    const delta=b[key]-a[key],v=b.entry?.[i]||0,w=b.exit?.[i]||0;
    p[key]=a[key]+s*delta+x*v+y*w;
    sum+=(d*delta+dx*v+dy*w)**2;
  }
  p.v=Math.sqrt(sum);return p;
}

/** @brief 以原点为出发位置，固定最后一个航点。仅提议顺序，交给服务端按禁区和五次时间律复核。 */
export function shorterOrder(points){
  // @formula 2-opt 反转中间链，距离为对称三维欧氏距离，内段长度不变，只需比较两条边。
  // @ref mission_plan.py，浮点候选不能绕过厘米量化和静态净距检查。
  const origin={n:0,e:0,up:0};
  const distance=(a,b)=>Math.hypot(a.n-b.n,a.e-b.e,a.up-b.up);
  const ordered=points.slice();
  for(let pass=0;pass<Math.min(ordered.length,40);pass++){
    let best=.01,left=-1,right=-1;
    for(let i=0;i<ordered.length-2;i++){
      const a=ordered[i-1]||origin,b=ordered[i];
      for(let j=i+1;j<ordered.length-1;j++){
        const c=ordered[j],d=ordered[j+1];
        const saving=distance(a,b)+distance(c,d)-distance(a,c)-distance(b,d);
        if(saving>best){best=saving;left=i;right=j;}
      }
    }
    if(left<0)break;
    ordered.splice(left,right-left+1,...ordered.slice(left,right+1).reverse());
  }
  return ordered;
}
