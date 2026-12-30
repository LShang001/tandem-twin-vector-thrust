/** @file mission-map.js
 * @module LinkHub/局部任务视图
 * @brief 米制平面与五次参考曲线。带宽、布局变化和指针输入均按需重绘。
 * @frame NED 的 D 取反，屏幕右东、上北
 * @units m、s、m/s
 * @ref PROTOCOL-001
 */
function context(cv) {
  const {width:w, height:h}=cv.getBoundingClientRect();
  if (!w || !h) return null;
  const ratio=Math.min(devicePixelRatio || 1,2);
  const x=Math.round(w*ratio), y=Math.round(h*ratio);
  if (cv.width!==x || cv.height!==y) { cv.width=x; cv.height=y; }
  const c=cv.getContext('2d'); c.setTransform(x/w,0,0,y/h,0,0);
  c.clearRect(0,0,w,h); c.font='12px Consolas, monospace'; c.lineJoin='round'; c.lineCap='round';
  const style=getComputedStyle(cv), color=key=>style.getPropertyValue('--'+key).trim();
  return {c,w,h,accent:color('cyan'),blue:color('blue'),fg:color('text'),bg:color('card'),
    grid:color('line-2'),muted:color('muted'),amber:color('warn'),red:color('bad')};
}
function stroke(c,points,color,width=1,dashes=[]) {
  if (!points.length) return;
  c.beginPath(); c.setLineDash(dashes); c.strokeStyle=color; c.lineWidth=width;
  for(const [x,y] of points)c.lineTo(x,y);
  c.stroke(); c.setLineDash([]);
}
function circle(c,x,y,r,color,fill,width=1) {
  c.beginPath(); c.arc(x,y,r,0,Math.PI*2); c.lineWidth=width;
  if(fill){c.fillStyle=fill;c.fill();} c.strokeStyle=color; c.stroke();
}
function label(c,x,y,text,color,align='center') {
  c.fillStyle=color;c.textAlign=align;c.textBaseline='middle';c.fillText(text,x,y);
}
const origin={n:0,e:0,up:0};
import {samplePlan as preview} from './mission-design.js';
export {preview};
const profiles=new WeakMap();
export function profile(cv,plan,cursor,selection,draft){
  cv.handles=[];
  const ctx=context(cv);if(!ctx||!plan)return;
  const {c,w,h,grid,muted,accent,amber,fg,bg}=ctx;
  const z=Math.max(1,...plan.route.map(p=>Math.ceil(Math.abs(p.up))));
  const x=t=>34+(w-75)*t/plan.seconds,y=u=>h/2-u*(h/2-13)/z, speed=v=>h-13-v*(h-26);
  for(const u of [-z,0,z]){
    stroke(c,[[34,y(u)],[w-41,y(u)]],grid);label(c,26,y(u),u.toFixed(0),muted,'right');
  }
  for(const v of [0,.5,1])label(c,w-34,speed(v),v.toFixed(1),muted,'left');
  for(const p of plan.route)stroke(c,[[x(p.start),11],[x(p.start),h-11]],grid);
  let cache=profiles.get(cv);
  if(!cache||cache.plan!==plan||cache.w!==w||cache.h!==h){
    const height=[],vel=[];
    // 按实际段采样，长任务中的短航段也保留速度峰值及驻留末端。
    for(const b of plan.route){
      const count=Math.max(12,Math.ceil(b.seconds/plan.seconds*300)*2);
      for(let i=0;i<=count;i++){
        const t=b.start+b.seconds*i/count,pt=preview(plan,t);
        height.push([x(t),y(pt.up)]);vel.push([x(t),speed(pt.v)]);
      }
      height.push([x(b.start+b.seconds+(b.fly?0:b.hold+.5)),y(b.up)]);
      if(!b.fly)vel.push([x(b.start+b.seconds+b.hold+.5),speed(0)]);
    }
    cache={plan,w,h,height,vel};profiles.set(cv,cache);
  }
  const {vel,height}=cache;
  stroke(c,vel,amber,1.6);stroke(c,height,accent,2);
  for(const b of plan.route){
    if(!b.waypoint)continue;
    const index=b.waypoint-1,active=index===selection,up=active&&draft!=null?draft:b.up;
    const px=x(b.start+b.seconds),py=Math.max(7,Math.min(h-7,y(up)));
    cv.handles.push({x:px,y:py,index,scale:(h/2-13)/z});
    circle(c,px,py,active?5:3.5,accent,active?accent:bg,1.5);
  }
  stroke(c,[[x(cursor),6],[x(cursor),h-6]],fg,1,[3,3]);
}

export class RouteMap {
  constructor(canvas){this.cv=canvas;this.extent=6;this.n=0;this.e=0;}
  fit(spec,plan,home){
    const box=[origin,...spec.points,...spec.zones,...(plan?.route || [])];
    if(home)box.push({n:home[0],e:home[1]});
    const bounds=key=>{
      const padding=p=>p.radius?p.radius+2:0;
      const lo=Math.min(...box.map(p=>p[key]-padding(p))),hi=Math.max(...box.map(p=>p[key]+padding(p)));
      this[key]=(lo+hi)/2;
      return (hi-lo)/2;
    };
    this.extent=Math.max(2,bounds('n'),bounds('e'))*1.28;
  }
  location(ev){
    const r=this.cv.getBoundingClientRect(), m=this.scale;
    return {n:Math.round((this.n+(r.height/2-ev.clientY+r.top)/m)*10)/10,
            e:Math.round((this.e+(ev.clientX-r.left-r.width/2)/m)*10)/10};
  }
  paint(spec,plan,track,current,cursor,selection){
    const ctx=context(this.cv);if(!ctx)return;
    const {c,w,h,grid,muted,fg,bg,accent,red,amber,blue}=ctx;
    const m=this.scale=(Math.min(w,h)-48)/2/this.extent, px=(n,e)=>[w/2+(e-this.e)*m,h/2-(n-this.n)*m];
    if(!(m>0))return;
    this.background?.({c,w,h,m},spec.anchor);
    const pt=p=>px(p.n,p.e),[ox,oy]=pt(origin);
    const spacing=[.2,.5,1,2,5,10,20,50].find(v=>v*m>37)||100;
    for(let i=Math.ceil(-ox/m/spacing);i<=(w-ox)/m/spacing;i++){
      const x=px(0,i*spacing)[0];stroke(c,[[x,0],[x,h]],i?grid:muted,1,i?[]:[3,5]);
      if(x>27 && x<w-22)label(c,x,h-12,String(+(i*spacing).toFixed(1)),muted);
    }
    for(let i=Math.ceil((oy-h)/m/spacing);i<=oy/m/spacing;i++){
      const y=px(i*spacing,0)[1];stroke(c,[[0,y],[w,y]],i?grid:muted,1,i?[]:[3,5]);
      if(y>16 && y<h-23)label(c,8,y,String(+(i*spacing).toFixed(1)),muted,'left');
    }
    label(c,w/2,13,'N ↑',fg); label(c,w-23,h/2-13,'E →',fg);
    if(m*30<Math.hypot(w,h))circle(c,ox,oy,m*30,red,null,1.5);
    for(const [i,z] of spec.zones.entries()){
      if(!(z.radius>0&&z.radius<=15))continue;
      const [x,y]=pt(z);c.setLineDash([5,4]);circle(c,x,y,m*(z.radius+2),red,'rgba(235,88,70,.07)');c.setLineDash([]);
      circle(c,x,y,m*z.radius,red,'rgba(235,88,70,.16)',1.5);label(c,x,y,'Z'+(i+1),red);
    }
    const route=[origin,...(plan?.route||spec.points)];
    if(plan?.continuous){
      const trace=[pt(origin)];
      for(const b of plan.route)for(let k=1;k<=20;k++)trace.push(pt(preview(plan,b.start+b.seconds*k/20)));
      stroke(c,trace,accent,2.4);
      if(cursor>0){const p=preview(plan,cursor),b=plan.route[p.index];
        const last=20*p.index+Math.floor(20*Math.min(1,(cursor-b.start)/b.seconds));
        stroke(c,[...trace.slice(0,last+1),pt(p)],amber,3);
      }
    }else{
      stroke(c,route.map(pt),plan?accent:red,2,[7,5]);
      if(plan&&cursor>0){const p=preview(plan,cursor);stroke(c,[...route.slice(0,p.index+1),p].map(pt),accent,3);}
    }
    for(let i=1;i<route.length;++i){
      const [x,y]=pt(route[i]), [a,b]=pt(route[i-1]);
      const leg=plan?.legs?.[selection];
      if(!plan?.continuous&&leg&&i>leg.first&&i<=leg.first+leg.count)stroke(c,[[a,b],[x,y]],accent,3);
      if(!plan?.continuous&&Math.hypot(x-a,y-b)>62){
        c.save();c.translate((a+x)/2,(b+y)/2);c.rotate(Math.atan2(y-b,x-a));
        stroke(c,[[-4,-4],[2,0],[-4,4]],accent,2);c.restore();
      }
      if(route[i].waypoint===0)circle(c,x,y,4,amber,bg,2);
    }
    if(this.sketch?.length)stroke(c,this.sketch.map(pt),amber,2);
    if(track.length){
      for(const [k,color] of [['position',blue],['truth',amber]]){
        stroke(c,track.filter(s=>s[k]?.every(Number.isFinite)).map(s=>px(...s[k])),color,2.4);
      }
    }
    circle(c,ox,oy,6,muted,bg,2);label(c,ox+15,oy+19,'授权点',muted,'left');
    spec.points.forEach((p,i)=>{
      const [x,y]=pt(p),active=selection===i;
      const interval=Math.max(1,Math.ceil(spec.points.length/14));
      if(!active && i%interval && i!==spec.points.length-1){circle(c,x,y,3,accent,bg);return;}
      if(active)circle(c,x,y,17,accent,null,2);
      circle(c,x,y,11,accent,active?accent:bg,1.5);label(c,x,y+1,String(i+1),active?bg:fg);
    });
    if(current){
      if(current.home?.every(Number.isFinite)){
        const [x,y]=px(...current.home);
        if(current.rtl===3 && current.destination?.every(Number.isFinite) && current.position?.every(Number.isFinite)){
          const [dx,dy]=px(...current.destination);
          stroke(c,[px(...current.position),[dx,dy]],accent,2,[8,4]);
          circle(c,dx,dy,8,accent,null,2);
        }
        circle(c,x,y,12,accent,bg,2);label(c,x,y+1,'H',accent);
        const tx=Math.max(40,Math.min(w-40,x)),ty=y>38?y-23:y+24;
        label(c,tx,ty,'起飞点',accent);
      }
      for(const [key,color] of [['target',accent],['position',blue],['truth',amber]]){
        if(!current[key]?.every(Number.isFinite))continue;
        const [x,y]=px(...current[key]);
        if(key==='position'&&Number.isFinite(current.heading_deg)){
          // 地图始终北向上。机头箭头使用飞控同一回执的航向，避免拿独立遥测或回放角度旋转杆量。
          c.save();c.translate(x,y);c.rotate(current.heading_deg*Math.PI/180);
          stroke(c,[[-5,-8],[0,-17],[5,-8]],color,2.8);c.restore();
        }
        if(key==='target')circle(c,x,y,9,color,null,2);
        else circle(c,x,y,key==='truth'?4:6,bg,color,1.5);
      }
    }
    if(plan&&cursor>0&&!current?.count){
      const [x,y]=pt(preview(plan,cursor));
      circle(c,x,y,10,bg,amber,3);circle(c,x,y,3,bg,bg);
    }
    label(c,w-9,h-33,spacing+' m / 格',muted,'right');
  }
}
