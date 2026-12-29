/** @file motion.js @module 动效样片 / 绘制
 * @brief 用非匀速三叶结演示按弧长着色、固定种子颗粒和整拍转场。
 * @details 画面只依赖配置与绝对帧号，浏览器和离线导出都调用 draw(frame)。
 * @frame 画布左上角为原点，x 向右，y 向下。@units 像素、秒、帧、BPM */
(() => {
  'use strict';
  const defaults = {fps:30, bpm:120, orientation:'landscape', title:'流光',
    primary:'#56f2ff', accent:'#ff9057', seed:1623};
  const TAU=2*Math.PI, {sin,cos}=Math, N=900;
  const clamp=x=>Math.min(1,Math.max(0,x)), mix=(a,b,k)=>a+(b-a)*k;
  const ease=x=>clamp(x)**2*(3-2*clamp(x));
  const sans='"Microsoft YaHei UI",sans-serif', mono='Consolas,monospace';

  function create(canvas,options={}) {
    const c={...defaults,...options}, tall=c.orientation==='portrait';
    const w=canvas.width=tall?1080:1920, h=canvas.height=tall?1920:1080;
    const g=canvas.getContext('2d',{alpha:false,willReadFrequently:true});
    const count=c.fps*6, period=c.fps*60/c.bpm;
    const env=c.envelope;
    if(env && (Number(env.fps)!==c.fps || !Array.isArray(env.frames) || env.frames.length<count ||
       env.frames.slice(0,count).some(f=>!f || ![f.hit,f.energy].every(v=>Number.isFinite(v)&&v>=0&&v<=1)))) {
      throw Error('包络需同帧率、至少六秒，energy / hit 均须在 0 至 1 内');
    }
    const downbeat=Math.round(3*c.bpm/60), cut=Math.round(downbeat*period);
    const ox=tall?540:1233, oy=tall?960:525, scale=tall?157:148;
    const margin=tall?76:104, bottom=h-(tall?203:131);
    let state=c.seed>>>0;
    const rand=()=>((state=(Math.imul(state,1664525)+1013904223)>>>0)/4294967296);
    // 粒子只在建场时取随机数。固定纤细颗粒能避免整幅噪声每帧刷新带来的码率陡增。
    const tile=document.createElement('canvas');tile.width=tile.height=196;
    const tg=tile.getContext('2d'), noise=tg.createImageData(196,196);
    for(let i=0;i<noise.data.length;i+=4){
      const v=rand()>.5?255:0;
      noise.data.set([v,v,v,Math.floor(rand()*5)],i);
    }
    tg.putImageData(noise,0,0);
    const grain=g.createPattern(tile,'repeat');
    const dust=Array.from({length:590},()=>[rand()*w,rand()*h,rand()*TAU,rand()]);

    // 投影前的参数匀分，投影后的点距自然不等。曲线参考 https://mathworld.wolfram.com/TrefoilKnot.html
    // @ref README.md 修改动效
    // @formula 逐段累加屏幕弦长 s[i] = s[i−1] + ‖p[i]−p[i−1]‖₂。
    const pts=[], dist=[0];
    for(let i=0;i<=N;i++){
      const a=TAU*i/N+.53, x=sin(a)+2*sin(2*a), y=cos(a)-2*cos(2*a), z=-sin(3*a);
      const px=x*(tall ? .79 : 1.1)+.24*z, py=.78*y-.44*z+.23;
      pts.push([scale*px,scale*py,z]);
      if(i)dist.push(dist[i-1]+Math.hypot(pts[i][0]-pts[i-1][0],pts[i][1]-pts[i-1][1]));
    }
    const total=dist[N];
    const normals=pts.map((p,i)=>{
      const a=pts[(i+N-1)%N], b=pts[(i+1)%N], dx=b[0]-a[0],dy=b[1]-a[1];
      const d=Math.hypot(dx,dy);return [-dy/d,dx/d];
    });
    function sample(frame){
      if(!Number.isInteger(frame)||frame<0||frame>=count)throw new RangeError('帧号超出范围');
      const f=frame/(count-1), u=clamp(f-.63*sin(TAU*f)/TAU);
      const i=Math.min(N-1,Math.floor(u*N)), b=u*N-i;
      const p=pts[i].map((v,k)=>mix(v,pts[i+1][k],b));
      const length=mix(dist[i],dist[i+1],b);
      return {i,u,p,length,ratio:length/total};
    }
    function text(str,x,y,px,color='#e9f3ff',font=mono,weight=500,align='left',spacing=0,maxWidth=w){
      g.save();g.fillStyle=color;g.font=`${weight} ${px}px ${font}`;g.textAlign=align;
      g.letterSpacing=spacing+'px';g.textBaseline='middle';g.fillText(str,x,y,maxWidth);g.restore();
    }
    function line(x1,y1,x2,y2,color,width=1){
      g.beginPath();g.moveTo(x1,y1);g.lineTo(x2,y2);g.strokeStyle=color;g.lineWidth=width;g.stroke();
    }
    function ring(x,y,r,color,width=0,start=0,end=TAU){
      g.beginPath();g.arc(x,y,r,start,end);
      if(width){g.lineWidth=width;g.strokeStyle=color;g.stroke()}else{g.fillStyle=color;g.fill()}
    }
    function glow(x,y,r,color){
      const l=g.createRadialGradient(x,y,0,x,y,r);l.addColorStop(0,color);l.addColorStop(1,color.slice(0,7)+'00');
      g.fillStyle=l;g.fillRect(x-r,y-r,r*2,r*2);
    }
    function draw(frame){
      const t=frame/c.fps, mark=sample(frame), delta=(frame-cut)/c.fps;
      const beat=Math.floor((frame+.499999)/period), grid=Math.exp(-Math.max(0,frame-Math.round(beat*period))*10/c.fps);
      const pulse=env ? .76*env.frames[frame].hit+.24*env.frames[frame].energy : grid;
      const a=delta<0?c.primary:c.accent, b=delta<0?c.accent:c.primary;
      const shock=Math.exp(-Math.abs(delta)*8), spin=-.25+.29*sin(t*.76);
      g.save();g.fillStyle='#040914';g.fillRect(0,0,w,h);
      glow(ox,oy,980,a+'1d');glow(ox-226,oy+160,533,'#7043fa38');
      for(let j=0;j<dust.length;j++){
        const [x,y,phase,k]=dust[j];const u=(x+t*k*13)%w,v=y+17*sin(phase+t*.65);
        g.fillStyle=j%7===0?b+'a0':'#77c9f455';g.fillRect(u,v,1+k*2,1+k*2);
      }
      g.translate(ox,oy);g.rotate(spin);
      const zoom=(tall ? 1 : .92)*(1-.12*(1-ease(t/.9))+.053*shock+.009*pulse);
      g.scale(zoom,zoom);
      for(const radius of [264,370,432])ring(0,0,radius,'#9dbfff25',1);
      for(let j=0;j<120;j++){
        const q=j*TAU/120+t*.065,r=j%10===0?450:438;
        line(432*cos(q),432*sin(q),r*cos(q),r*sin(q),j%10===0?a+'9b':'#afd0ec46',1.3);
      }
      // 各条丝线在相邻采样的法向上偏移，中心线始终沿原来的三叶结。
      g.globalCompositeOperation='lighter';
      for(let j=-28;j<=28;j++){
        const k=j/28;g.beginPath();
        for(let i=0;i<=N;i+=3){
          const [x,y,z]=pts[i], [nx,ny]=normals[i];
          const d=k*(47+27*z+12*pulse)*sin(i/N*TAU*4-t*.78+.8*k);
          g.lineTo(x+nx*d,y+ny*d);
        }
        g.strokeStyle=j<-17?b+'38':j>18?'#a888ff5d':a+'4c';g.lineWidth=j%6===0?1.85:.86;g.stroke();
      }
      const [x,y]=mark.p;
      g.lineJoin=g.lineCap='round';g.beginPath();g.moveTo(pts[0][0],pts[0][1]);
      for(let i=1;i<=mark.i;i++)g.lineTo(pts[i][0],pts[i][1]);
      // 同一个插值点，既是高亮终点，也是圆标中心。数字由这段的累计路程得到。
      g.lineTo(x,y);
      for(const [color,width] of [[a+'1b',32],[a+'66',12],[a,4.8],['#faffff',1.8]]){
        g.lineWidth=width;g.strokeStyle=color;g.stroke();
      }
      for(let j=0;j<52;j++){
        const q=pts[(mark.i-j+N)%N];ring(q[0],q[1],(1-j/52)*4.7,a+'41');
      }
      glow(x,y,105+pulse*43,a+'ad');ring(x,y,11+3*pulse,'#ffffff');
      ring(x,y,24+9*pulse,'#ffffffd0',2);ring(x,y,39+8*pulse,a,3.4,t*3,t*3+3.9);
      // 整拍处从标记向外扩散。按转场帧计时，回拖时无残影。
      if(delta>=0&&delta<.83){
        const p=delta/.83;g.globalAlpha=1-p;
        for(let j=0;j<5;j++)ring(x,y,25+1980*p**1.45*(1+.034*j),j%2?b:a,j===0?6:1.6);
        glow(x,y,910,a+'89');
      }
      g.restore();g.fillStyle=grain;g.fillRect(0,0,w,h);

      const top=tall?136:83, offset=(1-ease(t/.59))*21;
      for(let i=0;i<3;i++)line(margin+17*i,top+13,margin+17*i+12,top-13,i===2?b:a,6);
      text('MOTION   /   01',margin+82,top,28,'#d6e4ff',mono,600,'left',2);
      text(`BPM ${c.bpm}   ·   ${env?'音频响应':'节拍示意'}`,w-margin,top,26,'#c2d9f0',sans,500,'right');
      line(margin,top+55,w-margin,top+55,'#99c8eb56');
      const titleY=tall?333:342;
      text(c.title,margin-7,titleY+offset,tall?132:136,'#f8fcff',sans,800,'left',4,tall?925:545);
      text('非匀速参数曲线',margin,titleY+122,34,a,sans,500,'left',5);
      const meterY=tall?1560:724;
      text('弧长进度',margin,meterY-100,30,'#abc6de',sans,500,'left',4);
      text((mark.ratio*100).toFixed(1)+'%',margin-5,meterY,114,'#eefaff','Bahnschrift,Arial,sans-serif',600);
      const ux=tall?w-margin:margin,uy=tall?meterY:meterY+106;
      text('u = '+mark.u.toFixed(4),ux,uy,34,a,mono,500,tall?'right':'left');
      const track=w-2*margin;line(margin,bottom,w-margin,bottom,'#28405b',3);
      for(let i=0;i<=60;i++){
        const pos=margin+track*i/60;line(pos,bottom-6,pos,bottom-(i%15?14:25),'#88b5ce83',1.5);
      }
      const edge=margin+track*mark.ratio;line(margin,bottom,edge,bottom,a,4);ring(edge,bottom,7,'#ffffff');
      text((delta<0?'01   /   追光':'02   /   余晖'),margin,bottom+52,25,a,sans,600,'left',4);
      text(`${String(frame+1).padStart(3,'0')} / ${count}  FR`,w-margin,bottom+52,26,'#b5cfe6',mono,500,'right');
      return mark;
    }
    return {draw,count,cut,options:c};
  }
  window.Motion={create,defaults};
})();
