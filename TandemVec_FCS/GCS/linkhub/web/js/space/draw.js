/** @file draw.js @module LinkHub/实时空间卡片
 * @brief 在独立透明材质中绘制空间仪表。 @details 预览和双眼共用每个画布，按通道区分缺测和零。
 * @frame 位置与速度北向上、东向右，姿态和惯性数据沿用遥测轴序 @units 米、米每秒、度、度每秒、米每二次方秒、伏、安 */
import {channels} from './imu-series.js';
import {prepare,preview,spatial} from './scene.js';
const night=['#f4fbff','#afc9d9','#ffca76','#ff837b','#a4cded30',['#54e8ff','#61f0b0','#ffbb70']];
const day=['#102c41','#465f74','#915100','#b21f35','#244c702e',['#006396','#00704c','#ab4b00']];
const daylight={model:'#006d69',six:'#125785',position:'#006596',speed:'#087354',att:'#384e9f',gyro:'#006596',acc:'#007549',height:'#075e9a',gnss:'#6041a5',power:'#96500b',link:'#126082'};
const ok=Number.isFinite,rad=Math.PI/180;
const fmt=(v,d=1,sign=false)=>ok(v)?(sign&&v>0?'+':'')+v.toFixed(d):'—';
const angle=v=>ok(v)?fmt(v,1,true)+'°':'—';
const tags={model:'ATTITUDE  3D',six:'6DOF  /  LIVE',position:'POSITION',speed:'VELOCITY',att:'HORIZON',gyro:'GYROSCOPE',acc:'ACCEL',height:'ALTITUDE',gnss:'GNSS',power:'POWER',link:'DATALINK'};
export const cards=[
  ['model','姿态 3D','#60f9e4'],['six','六自由度轨迹','#76caff'],
  ['position','相对位置','#5fe4ff'],['speed','速度矢量','#5bffc5'],['att','机体姿态','#98b5ff'],
  ['gyro','IMU 角速度','#50e3ff'],['acc','IMU 加速度','#61f0b0'],['height','高度趋势','#54dfff'],
  ['gnss','卫星定位','#bfabff'],['power','电源监测','#ffca76'],['link','链路与告警','#77e2ff']
];
export function paint(card,d,contrast,immersive=false){
  const {canvas,id,label}=card,c=canvas.getContext('2d');
  const light=document.documentElement.dataset.theme==='light';
  const [white,dim,gold,red,grid,axes]=light?day:night;
  const color=light?daylight[id]:card.color;
  c.clearRect(0,0,640,352);
  function text(value,x,y,size,col=white,align='left',width=560,weight=600){
    c.fillStyle=col;c.font=`${weight} ${size}px "Segoe UI","Microsoft YaHei",sans-serif`;
    c.textAlign=align;c.textBaseline='middle';c.fillText(String(value),x,y,width);
  }
  function line(x,y,X,Y,col=color,width=2){
    c.lineWidth=width;c.strokeStyle=col;c.beginPath();c.moveTo(x,y);c.lineTo(X,Y);c.stroke();
  }
  function box(x,y,w,h,r,fill,stroke){
    c.beginPath();c.roundRect(x,y,w,h,r);c.fillStyle=fill;c.fill();
    if(stroke){c.strokeStyle=stroke;c.lineWidth=2;c.stroke();}
  }
  function row(y,name,value,x=328,col=white){
    text(name,x,y,25,dim);text(value,606,y,34,col,'right',174);
  }
  function ring(x,y,r,start,end,col,width){
    c.beginPath();c.arc(x,y,r,start*rad,end*rad);c.lineWidth=width;c.strokeStyle=col;c.stroke();
  }
  function point(x,y,col){
    ring(x,y,10,0,360,col+'52',7);ring(x,y,4,0,360,col,7);
  }
  function compass(x,y,r){
    ring(x,y,r,0,360,color+'7d',2);ring(x,y,r*.56,0,360,grid,2);
    line(x-r,y,x+r,y,grid);line(x,y-r,x,y+r,grid);
    for(let i=0;i<36;i++){
      const a=i*10*rad,s=i%3===0?r-11:r-5;
      line(x+s*Math.sin(a),y-s*Math.cos(a),x+r*Math.sin(a),y-r*Math.cos(a),i%3===0?dim:color+'6a');
    }
    for(const [k,X,Y] of [['N',x,y-r-12],['E',x+r+17,y],['S',x,y+r+14],['W',x-r-17,y]])text(k,X,Y,21,k==='N'?color:dim,'center');
  }
  function arrow(x,y,a,length){
    c.save();c.translate(x,y);c.rotate(a);
    line(0,0,0,-length,color,6);line(-11,-length+15,0,-length,color,5);line(11,-length+15,0,-length,color,5);
    c.restore();point(x,y,white);
  }
  function trend(points,value,x,y,w,h){
    const pts=points.filter(p=>p.t>=d.time-10&&p.t<=d.time+.001);
    for(let i=0;i<=5;i++)line(x+w*i/5,y,x+w*i/5,y+h,grid);
    for(let i=0;i<=2;i++)line(x,y+h*i/2,x+w,y+h*i/2,grid);
    if(!pts.length||!ok(value))return;
    const vs=pts.map(p=>p.value),lo=Math.min(...vs),hi=Math.max(...vs),span=Math.max(.4,hi-lo);
    let prev;
    for(const p of pts){
      const X=x+w*(1+(p.t-d.time)/10),Y=y+h/2-h*.85*(p.value-(lo+hi)/2)/span;
      if(prev&&p.t-prev.t<.55)line(prev.x,prev.y,X,Y,color,4);
      prev={x:X,y:Y,t:p.t};
    }
    point(prev.x,prev.y,color);
  }
  function plotPosition(){
    const [n,e,u]=d.position,x=153,y=184;
    const pts=d.tracks.path;
    const limit=2**Math.ceil(Math.log2(Math.max(1,...pts.map(p=>Math.max(Math.abs(p.n),Math.abs(p.e))))));
    const scale=82/limit;
    box(49,94,208,180,13,light?'#e9f2f7':'#081520',grid);
    for(let i=-2;i<=2;i++){
      const col=i===0?'#5791a7':grid;
      line(x+41*i,y-82,x+41*i,y+82,col);line(x-82,y+41*i,x+82,y+41*i,col);
    }
    text('N',x,102,20,color,'center');text('E',245,y,20,color,'center');
    if(ok(n)&&ok(e)){
      let last;
      for(const p of pts){
        const X=x+p.e*scale,Y=y-p.n*scale;
        if(last&&p.t-last.t<.55){c.globalAlpha=.27+.73*Math.max(0,1-(d.time-p.t)/20);line(last.x,last.y,X,Y,color,4);}
        last={x:X,y:Y,t:p.t};
      }
      c.globalAlpha=1;point(x+e*scale,y-n*scale,color);
    }
    row(122,'北 N',fmt(n,2,true),300,axes[0]);row(184,'东 E',fmt(e,2,true),300,axes[1]);row(246,'上 U',fmt(u,2,true),300,axes[2]);
    return ok(n)&&ok(e)?`20 s · 每格 ${limit/2} m`:'相对位移 · m';
  }
  function plotVelocity(){
    const x=144,y=185;
    compass(x,y,81);
    if(d.ground>0)arrow(x,y,Math.atan2(d.east,d.north),70);
    else if(d.ground===0)point(x,y,color);
    else text('—',x,y,30,dim,'center');
    text('水平',270,114,24,dim);text(fmt(d.ground,2),270,162,48,color,'left',145);
    text('升降',439,114,24,dim);text(fmt(d.up,2,true),439,162,48,white,'left',174);
    text('北',270,225,23,dim);text(fmt(d.north,2,true),417,225,27,white,'right',116);
    text('东',439,225,23,dim);text(fmt(d.east,2,true),609,225,27,white,'right',127);
    line(269,196,610,196,grid);
    trend(d.tracks.up,d.up,270,251,336,29);
    const course=(Math.round(Math.atan2(d.east,d.north)/rad)+360)%360;
    return d.ground>0?`航迹 ${course}° · 升降趋势 10 s`:'升降趋势 · 10 s';
  }
  function plotAttitude(){
    c.save();c.translate(145,184);
    ring(0,0,87,0,360,'#86a5ba',3);
    for(let i=-60;i<=60;i+=10){const a=i*rad,r=i%30===0?104:98;line(90*Math.sin(a),-90*Math.cos(a),r*Math.sin(a),-r*Math.cos(a),dim,3);}
    if(ok(d.roll)&&ok(d.pitch)){
      c.save();c.beginPath();c.arc(0,0,86,0,2*Math.PI);c.clip();c.rotate(-d.roll*rad);
      c.translate(0,Math.max(-120,Math.min(120,d.pitch*3)));
      const sky=c.createLinearGradient(0,-95,0,0);sky.addColorStop(0,'#144775');sky.addColorStop(1,'#3785ab');
      // 天地球底色始终较深，浅色面板同样使用亮刻度。
      const ticks='#f4fbff',reference='#ffca76';
      c.fillStyle=sky;c.fillRect(-130,-240,260,240);c.fillStyle='#664932';c.fillRect(-130,0,260,240);line(-130,0,130,0,ticks,3);
      for(let i=-60;i<=60;i+=10)if(i){line(-20,i*3,20,i*3,ticks);text(Math.abs(i),36,i*3,15,ticks,'center');}
      c.restore();line(-65,0,-17,0,reference,6);line(17,0,65,0,reference,6);line(-17,0,-17,10,reference,5);line(17,0,17,10,reference,5);
    }else text('缺测',0,0,28,dim,'center');
    c.restore();row(118,'横滚',angle(d.roll),290);row(172,'俯仰',angle(d.pitch),290);
    row(227,'航向',ok(d.heading)?d.heading+'°':'—',290,color);
    if(ok(d.heading)){
      for(let i=-9;i<=9;i++){
        const deg=Math.round(d.heading/5)*5+i*5,x=447+(deg-d.heading)*3.5;
        line(x,282,x,deg%15===0?267:275,dim);
        if(deg%15===0&&Math.abs(x-447)<141)text(({0:'N',90:'E',180:'S',270:'W'})[(deg+360)%360]??(deg+360)%360,x,256,17,color,'center');
      }
      line(447,268,447,287,gold,5);
    }
  }
  function plotImu(){
    // 同组共用对称量程，绝不把三条不同幅值的曲线各自拉满。逐样本描线保留短峰。
    const data=channels[id].map((k,i)=>{
      const arr=d.waves[k];
      if(!ok(d[id][i])||!arr.length||d.time-arr.at(-1).t>1)return [];
      return arr.filter(p=>p.t>=d.time-3&&p.t<=d.time+.001);
    });
    let peak=id==='acc'?1:2;
    for(const arr of data)for(const p of arr)peak=Math.max(peak,Math.abs(p.v));
    const limit=2**Math.ceil(Math.log2(peak));
    for(let i=0;i<3;i++){
      const y=118+i*67,col=axes[i],arr=data[i];
      box(29,y-21,41,42,10,col+'20');text('XYZ'[i],49,y,26,col,'center');
      text(fmt(d[id][i],2,true),225,y,34,white,'right',147);
      line(248,y,608,y,grid,2);
      for(let j=0;j<=6;j++)line(248+j*60,y-26,248+j*60,y+26,grid,1);
      if(!arr.length){text('—',426,y,22,dim,'center');continue;}
      c.beginPath();let last=null,x,Y;
      for(const p of arr){
        x=608-(d.time-p.t)*120;Y=y-p.v*27/limit;
        if(last===null||p.t-last>.08)c.moveTo(x,Y);else c.lineTo(x,Y);
        last=p.t;
      }
      c.strokeStyle=col;c.lineWidth=3;c.stroke();ring(x,Y,3,0,360,col,4);
    }
    return data.some(arr=>arr.length)?`3 s · ±${limit} ${id==='acc'?'m/s²':'°/s'}`:'等待原始采样';
  }
  if(spatial(id))card.view=prepare(card,d);
  const present={model:!!card.view?.pose,six:!!card.view?.pose,position:d.position.every(ok),height:ok(d.alt),att:ok(d.roll)&&ok(d.pitch)&&ok(d.heading),
    speed:ok(d.ground)&&ok(d.up),gyro:d.gyro.every(ok),acc:d.acc.every(ok),power:ok(d.battery),gnss:d.fix!=='—',link:d.live}[id];
  const accent=d.critical?red:!present?gold:color;
  const glass=c.createLinearGradient(0,0,570,352);
  glass.addColorStop(0,light?(contrast?'#ffffff':'#f8fcfffa'):(contrast?'#081420':'#0c2537f2'));
  glass.addColorStop(1,light?(contrast?'#f5faff':'#e6f0f8f7'):(contrast?'#040d14':'#04121fe8'));
  box(3,3,634,346,26,glass,card.selected?white:accent+'a8');
  box(22,19,8,36,4,accent);text(label,46,38,30,white);
  const unit={model:'NED',six:'m / °',position:'m',speed:'m/s',att:'°',gyro:'°/s',acc:'m/s²',height:'m',gnss:'GNSS',power:'V',link:'LINK'}[id];
  line(36,4,154,4,accent,5);
  if(card.clean){
    text(tags[id],303,38,22,accent,'left',185);
    text(unit,605,38,26,white,'right',96);
  }else{
    for(let k=0;k<3;k++)line(284,30+8*k,347,30+8*k,'#8db2cc80',3);
    text(unit,460,38,23,color,'right',91);
  }
  if(!card.clean)for(const [x,symbol] of [[482,'−'],[560,'+']]){
    box(x,10,66,56,14,light?'#ffffffac':'#a2d6fb12',light?'#b2c6d6':'#bfdcf936');text(symbol,x+33,37,38,dim,'center');
  }
  line(25,74,615,74,grid);
  let note='';
  if(spatial(id)){
    const v=card.view;
    if(!immersive){
      if(light)box(23,85,317,198,16,'#0c2234',grid);
      preview(c,v,text,line);
    }
    else if(!v.located||(!v.six&&!v.pose))text(v.note,165,175,24,gold,'center');
    line(352,97,352,274,grid);
    if(v.six){
      for(const [i,name] of ['北','东','上'].entries()){
        const y=110+55*i;
        text(name,370,y,24,axes[i]);text(fmt(d.position[i],2,true),607,y,34,white,'right',186);
      }
      text('相对位移  /  m',605,268,22,dim,'right');
      note=v.note||`20 s  ·  每格 ${+v.step.toPrecision(3)} m`;
    }else{
      row(121,'横滚',angle(d.roll),371);row(184,'俯仰',angle(d.pitch),371);row(247,'航向',ok(d.yaw)?fmt(d.yaw)+'°':'—',371,color);
      note=v.note||'N / E / D  ·  姿态示意';
    }
  }else if(id==='position')note=plotPosition();
  else if(id==='speed')note=plotVelocity();
  else if(id==='gyro'||id==='acc')note=plotImu();
  else if(id==='att'){plotAttitude();note='机体姿态 · 航向';}
  else if(id==='height'){
    text(fmt(d.alt,2),30,140,78,white,'left',383);text(d.heightLabel,608,140,27,dim,'right',161);
    trend(d.tracks.alt,d.alt,33,201,570,76);note='高度趋势 · 10 s';
  }else if(id==='gnss'){
    ring(151,186,84,0,360,color+'46',3);ring(151,186,68,0,360,color+'36',2);
    for(let i=0;i<36;i++)ring(151,186,92,i*10,i*10+4,color,5);
    text(fmt(d.sats,0),151,170,65,white,'center',146);text('卫星',151,229,23,dim,'center');
    text(d.fix,318,143,46,color,'left',284);row(228,'PDOP',fmt(d.pdop,2),318);note='定位状态';
  }else if(id==='power'){
    text('电池电压  V',32,114,26,dim);text(fmt(d.battery,2),32,192,78,color,'left',267);
    row(141,'电流',ok(d.current)?fmt(d.current,2)+' A':'—');
    row(226,'功率',ok(d.current)&&ok(d.battery)?fmt(d.current*d.battery)+' W':'—');
    line(305,111,305,258,grid);note='电池采样';
  }else{
    text(d.status,32,126,41,accent,'left',399);text(d.recording?'● REC':d.protocol||'LINK',607,124,26,d.recording?red:dim,'right',155);
    text(d.mode,32,200,35,white,'left',160);text(ok(d.fps)?fmt(d.fps,0)+' fps':'—',315,200,34,white,'center',188);
    text(ok(d.age)?fmt(d.age,0)+' ms':'—',607,200,34,white,'right',166);
    text('飞行模式',32,249,24,dim);text('接收帧率',315,249,24,dim,'center');text('接收数据龄',607,249,24,dim,'right');
    note=d.alarmCount===null?'告警未启用':'无活动告警';
  }
  line(26,296,614,296,grid);
  const status=!d.live?d.status:!present?'数据缺失或过期':d.protocol==='SIM'?'模拟数据':'实时';
  if(!card.clean||card.selected){
    for(const side of [-1,1]){
      const x=side<0?16:624;
      for(const len of [16,29])line(x,336-len,x-side*len,336,card.scaling?gold:accent,3);
    }
  }
  if(card.selected&&!d.critical)note=`${card.scaling?'缩放':'移动'} · ${Math.round(card.scale*100)}%`;
  if(d.notice&&(id==='link'||(d.alarmCount>0&&present)))text(d.notice,54,322,25,d.critical?red:gold,'left',530);
  else {text(status,54,322,23,accent,'left',255);text(note,586,322,22,dim,'right',262);}
}
