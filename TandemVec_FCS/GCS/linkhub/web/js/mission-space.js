/** @file mission-space.js @module LinkHub/三维航线编辑
 * @brief 等比例正交投影。拖动节点只改高度，旋转视角不改变地理航向。地平面为授权悬停高度。
 * @frame 局部北东上 @units m、弧度、CSS 像素
 * @ref MOD-002、PROTOCOL-001。参考轨迹与剖面共用 samplePlan。
 */
import {samplePlan,round} from './mission-design.js';

export class SpaceView {
  constructor(canvas){this.canvas=canvas;this.az=-.55;this.tilt=.55;this.zoom=1;this.hit=[];}
  paint(spec,plan,selected,cursor,draft){
    const cv=this.canvas,{width:w,height:h}=cv.getBoundingClientRect();if(!(w&&h))return;
    const ratio=Math.min(2,devicePixelRatio||1);
    if(cv.width!==Math.round(w*ratio)||cv.height!==Math.round(h*ratio)){
      cv.width=Math.round(w*ratio);cv.height=Math.round(h*ratio);
    }
    const ctx=cv.getContext('2d');ctx.setTransform(cv.width/w,0,0,cv.height/h,0,0);ctx.clearRect(0,0,w,h);
    const style=getComputedStyle(cv),get=k=>style.getPropertyValue('--'+k).trim();
    const fg=get('text'),line=get('line-2'),ink=get('cyan'),warn=get('warn'),dim=get('muted'),bad=get('bad');
    const origin={n:0,e:0,up:0};
    const max=Math.max(2,...[...spec.points,...(plan?.route||[]),...spec.zones].map(p=>Math.max(Math.abs(p.n),Math.abs(p.e))+(p.radius||0)));
    const step=[.5,1,2,5,10].find(d=>d*6>=max)||10,size=step*Math.ceil(max/step);
    const cos=Math.cos(this.az),sin=Math.sin(this.az),st=Math.sin(this.tilt),ct=Math.cos(this.tilt);
    const refs=[origin,...spec.points,...(plan?.route||[]),...spec.zones];
    const spans=key=>{
      const bottom=Math.min(...refs.map(p=>(p[key]||0)-(key==='up'?0:p.radius||0)));
      const top=Math.max(...refs.map(p=>(p[key]||0)+(key==='up'?0:p.radius||0)));
      return [(top+bottom)/2,Math.max(2,top-bottom)];
    };
    const [n0,nw]=spans('n'),[e0,ew]=spans('e'),[z0,zw]=spans('up');
    const scale=this.zoom*Math.min((w-88)/(Math.abs(ew*cos)+Math.abs(nw*sin)),
       (h-90)/((Math.abs(nw*cos)+Math.abs(ew*sin))*st+zw*ct));
    if(!(scale>0))return;
    this.px=scale*ct;
    // @formula 相机水平旋转后绕右轴俯视，竖直方向投影比例为 scale·cos(tilt)。
    const project=p=>[w/2+scale*((p.e-e0)*cos-(p.n-n0)*sin),h/2-scale*(((p.n-n0)*cos+(p.e-e0)*sin)*st+(p.up-z0)*ct)];
    const stroke=(pts,color,width=1,dash=[])=>{
      ctx.beginPath();ctx.setLineDash(dash);ctx.strokeStyle=color;ctx.lineWidth=width;
      for(const p of pts)ctx.lineTo(...project(p));ctx.stroke();
    };
    const label=(p,str,color,dx=0,dy=0)=>{const [x,y]=project(p);ctx.fillStyle=color;ctx.fillText(str,x+dx,y+dy);};
    ctx.font='12px system-ui';ctx.textAlign='center';ctx.textBaseline='middle';
    for(let i=-size;i<=size;i+=step){
      stroke([{n:i,e:-size,up:0},{n:i,e:size,up:0}],i?line:dim);
      stroke([{e:i,n:-size,up:0},{e:i,n:size,up:0}],i?line:dim);
    }
    label({n:size,e:0,up:0},'北 N',fg,0,-12);label({n:0,e:size,up:0},'东 E',fg,17,0);
    for(const z of spec.zones){
      if(!(z.radius>0))continue;
      const rim=up=>Array.from({length:49},(_,i)=>({up,n:z.n+z.radius*Math.cos(i*Math.PI/24),e:z.e+z.radius*Math.sin(i*Math.PI/24)}));
      const bottom=rim(-5),top=rim(5);stroke(top,bad);stroke(bottom,bad);
      for(let i=0;i<48;i+=6)stroke([bottom[i],top[i]],bad,1,[3,5]);
    }
    const route=[origin];
    if(plan&&!draft){for(const b of plan.route)for(let k=1;k<=20;k++)route.push(samplePlan(plan,b.start+b.seconds*k/20));}
    else route.push(...spec.points);
    stroke(route.map(p=>({...p,up:0})),dim,1.3,[5,4]);stroke(route,plan&&!draft?ink:warn,2.4);
    this.hit=[];
    const labels=[];
    for(const [i,p] of spec.points.entries()){
      const [x,y]=project(p);this.hit.push({x,y});
      stroke([p,{...p,up:0}],i===selected?warn:dim,1,[3,3]);
      ctx.beginPath();ctx.arc(x,y,i===selected?7:4,0,Math.PI*2);ctx.fillStyle=i===selected?warn:ink;ctx.fill();
      if(i===selected||!(i%Math.ceil(spec.points.length/12)))labels.push({x,y,p,i});
    }
    const placed=[];
    for(const item of labels.sort((a,b)=>Number(b.i===selected)-Number(a.i===selected))){
      const {x,y,p,i}=item;
      for(const dy of [-17,18,-33]){
        if(y+dy<9||y+dy>h-9||placed.some(a=>Math.abs(x-a.x)<84&&Math.abs(y+dy-a.y)<17))continue;
        label(p,i+1+' · '+round(p.up||0)+' m',i===selected?warn:fg,0,dy);placed.push({x,y:y+dy});break;
      }
    }
    if(plan&&!draft&&cursor>0){const p=samplePlan(plan,cursor);ctx.beginPath();ctx.arc(...project(p),9,0,Math.PI*2);ctx.setLineDash([]);ctx.lineWidth=3;ctx.strokeStyle=warn;ctx.stroke();}
    ctx.textAlign='right';ctx.fillStyle=dim;ctx.fillText(step+' m / 格',w-12,h-14);
  }
  point(ev){
    const r=this.canvas.getBoundingClientRect();let best=17,index=-1;
    this.hit.forEach(({x,y},i)=>{const d=Math.hypot(ev.clientX-r.left-x,ev.clientY-r.top-y);if(d<best){best=d;index=i;}});
    return index;
  }
}

export function ramp(points,start,end,z0,z1){
  if(![start,end].every(Number.isInteger)||start<0||end<start||end>=points.length||![z0,z1].every(z=>Number.isFinite(z)&&Math.abs(z)<=5))
    throw Error('请选择有效的航点范围，高差限 ±5 m');
  // @formula 按水平累计里程线性插值。纯垂直段按序号分配，避免零长度除法。
  const distances=[0];
  for(let i=start+1;i<=end;i++)distances.push(distances.at(-1)+Math.hypot(points[i].n-points[i-1].n,points[i].e-points[i-1].e));
  return points.map((p,i)=>{
    if(i<start||i>end)return p;
    const u=distances.at(-1)>0?distances[i-start]/distances.at(-1):(i-start)/Math.max(1,end-start);
    return {...p,up:round(z0+(z1-z0)*u)};
  });
}
