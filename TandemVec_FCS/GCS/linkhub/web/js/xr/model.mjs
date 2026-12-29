/** @file model.mjs @module LinkHub/空间复盘
 * @brief 解析记录。 @details 按时间分段保留缺测与极值，逐点读取原始记录。
 * @frame 记录相对坐标 @units 秒、米 */
import Papa from './vendor/csv.js';

// 只读位置列。空字符串表示缺测，绝不能当成原点。
const fields = ['t_ms','rel_n_m','rel_e_m','rel_h_m'];
function number(text) {
  const s = text?.trim();
  if (!s || !/^[+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?$/i.test(s)) return NaN;
  return Number(s);
}
export function parse(text, name) {
  let cols, start, last, broken = true, invalid = 0;
  const points = [];
  Papa.parse(text.replace(/\r\n?/g,'\n'), {delimiter:',', newline:'\n', skipEmptyLines:'greedy', step({data,errors}) {
    if (errors.length) throw Error('CSV 引号或行格式错误');
    if (!cols) {
      const head = data.map(s=>s.trim());
      cols = fields.map(k=>{
        const i = head.indexOf(k);
        if(i < 0 || head.lastIndexOf(k)!==i) throw Error('缺失或重复列：'+k);
        return i;
      });
      return;
    }
    const [ts,n,e,h] = cols.map(i=>number(data[i]));
    if (!Number.isFinite(ts)) { invalid++; broken=true; return; }
    if(last!=null && ts<last) throw Error('时间戳倒退，请分段导入');
    start ??= ts;
    last = ts;
    if(![n,e,h].every(v=>Number.isFinite(v)&&Math.abs(v)<1e9)) { invalid++; broken=true; return; }
    const t=(ts-start)/1000;
    if(!Number.isFinite(t)||t>1e8) throw Error('时间跨度异常');
    const prev=points.at(-1);
    if(prev?.t===t){ Object.assign(prev,{n,e,h}); return; }
    points.push({t,n,e,h,cut:broken}); broken=false;
    if(points.length>250000) throw Error('记录超过 25 万个有效点');
  }});
  if(points.length<2) throw Error('需要至少两个不同时刻的完整相对位置，不能用经纬度替代');
  const steps=points.slice(1).map((p,i)=>p.t-points[i].t).sort((a,b)=>a-b);
  const gap=Math.max(.5,5*steps[Math.floor((steps.length-1)/2)]);
  let peak=points[0], cuts=0;
  points.forEach((p,i)=>{
    if(i && p.t-points[i-1].t>gap) p.cut=true;
    if(i && p.cut) cuts++;
    if(p.h>peak.h) peak=p;
  });
  const end=(last-start)/1000;
  if(!Number.isFinite(end)||end>1e8) throw Error('时间跨度异常');
  return {points,name,invalid,cuts,peak,end};
}

// 原始记录二分查找，不跨断点插值；返回离游标最近的实际样本。
export function sample(run,t){
  if(!run) return null;
  const pts=run.points;
  if(t<pts[0].t-1e-7 || t>pts.at(-1).t+1e-7) return null;
  let l=0,r=pts.length-1;
  while(l<r){ const m=(l+r)>>1; if(pts[m].t<t) l=m+1; else r=m; }
  const b=pts[l],a=pts[l-1];
  if(!a||Math.abs(b.t-t)<1e-7) return b;
  if(b.cut && t>a.t+1e-7) return null;
  return t-a.t<b.t-t?a:b;
}

// 按像素桶保留首尾和高度极值，分段后再处理，避免把缺测画成连线。
// 只改变显示精度。原始点继续用于读数和逐点定位。
export function overview(run,buckets=850){
  if(run.cuts<=500) return {lines:segments(run,buckets),dots:false};
  // 高频断段时只保留各桶首尾和极值；用散点表示，不能连接缺测区间。
  const bins=new Map();
  for(const p of run.points){
    const id=Math.min(buckets-1,Math.floor(p.t/run.end*buckets));
    let b=bins.get(id);
    if(!b){b={first:p,lo:p,hi:p};bins.set(id,b);}
    if(p.h<b.lo.h)b.lo=p;
    if(p.h>b.hi.h)b.hi=p;
    b.last=p;
  }
  const lines=[];
  for(const b of bins.values()){
    const ordered=[...new Set([b.first,b.lo,b.hi,b.last])].sort((a,b)=>a.t-b.t);
    for(const p of ordered)lines.push([p]);
  }
  return {lines,dots:true};
}

export function adjacent(run,time,dir){
  const pts=run.points;
  let lo=0,hi=pts.length;
  while(lo<hi){
    const m=(lo+hi)>>1;
    if(dir>0?pts[m].t<=time+1e-7:pts[m].t<time-1e-7)lo=m+1;
    else hi=m;
  }
  return dir>0?(pts[lo]?.t??run.end):(pts[lo-1]?.t??0);
}

export function segments(run,buckets){
  const result=[]; let bin=-1, group, lo,hi,first,last;
  function flush(){if(first) group.push(...[...new Set([first,lo,hi,last])].sort((a,b)=>a.t-b.t));}
  for(const p of run.points){
    const idx=Math.floor(p.t/run.end*buckets);
    if(p.cut||idx!==bin){flush();if(p.cut){ group=[];result.push(group); } first=lo=hi=p; bin=idx;}
    if(p.h<lo.h)lo=p;
    if(p.h>hi.h)hi=p;
    last=p;
  }
  flush(); return result;
}
export function demo(b=false){
  const rows=[fields.join(',')];
  for(let i=0;i<=1200;i++){
    const t=i/1200,a=t*7.9+(b?.22:0),r=Math.sin(t*Math.PI)**.8;
    rows.push([i*50, (10*Math.sin(a)+3*Math.sin(3*a))*r+(b?2:0),
      27*(t-.5)+9*Math.cos(1.5*a)*r, 1+r*((b?13:16)+3*Math.cos(a*2)+(b?1:0)*Math.sin(a*3))].join(','));
  }
  return parse(rows.join('\n'),b?'合成记录 B':'合成记录 A');
}
