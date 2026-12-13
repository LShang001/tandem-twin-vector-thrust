/** @file menu.js @module LinkHub/空间手势
 * @brief 独立的空间设置面板，供手势与手柄共用。
 * @details 仅在呼出时相对使用者定位。每次捏合最多执行一个操作，退出与重置均需再次确认。
 * @frame 面板局部坐标 @units 米、像素、毫秒 */
import * as T from '../xr/vendor/graphics.js';

export function createMenu(scene,cards,ui,action){
  const canvas=document.createElement('canvas');canvas.width=960;canvas.height=650;
  const c=canvas.getContext('2d'),map=new T.CanvasTexture(canvas);
  map.colorSpace=T.SRGBColorSpace;map.generateMipmaps=false;map.minFilter=T.LinearFilter;
  const mesh=new T.Mesh(new T.PlaneGeometry(.96,.65),new T.MeshBasicMaterial({map,transparent:true,depthTest:false,depthWrite:false}));
  mesh.name='space-menu';mesh.renderOrder=20;mesh.visible=false;scene.add(mesh);
  const buttons=[...cards.map(x=>[x.id,x.label]),['showAll','全部显示'],['primary','核心五卡'],['contrast','强光模式'],['clean','出镜模式'],['place','移到面前'],['reset','恢复默认'],['exit','退出 AR'],['close','收起菜单']];
  let pending='',until=0,last='';
  function show(pose){
    mesh.quaternion.copy(pose.transform.orientation);
    mesh.position.set(0,0,-1.05).applyQuaternion(mesh.quaternion).add(pose.transform.position);
    mesh.visible=true;mesh.updateMatrixWorld(true);pending='';last='';
  }
  function hide(){mesh.visible=false;pending='';last='';}
  function index(uv){
    if(!uv)return -1;
    const x=uv.x*960-20,y=(1-uv.y)*650-88;
    if(x<0||x>=920||y<0||y>=490||x%230>216||y%98>84)return -1;
    return Math.floor(y/98)*4+Math.floor(x/230);
  }
  function select(uv){
    const id=buttons[index(uv)]?.[0];if(!id)return;
    if((id==='reset'||id==='exit')&&(pending!==id||performance.now()>until)){
      pending=id;until=performance.now()+3500;return;
    }
    pending='';last='';
    if(id==='close'||id==='exit'||id==='reset'||id==='place')hide();
    if(id!=='close')action(id);
  }
  function paint(uv,tracked){
    if(!mesh.visible)return;
    if(performance.now()>until)pending='';
    const hover=index(uv),state=ui.state();
    const key=[hover,pending,tracked,state.clean,state.contrast,...cards.map(x=>x.check.checked)].join('|');
    if(last===key)return;last=key;
    function box(x,y,w,h,bg,stroke){
      c.beginPath();c.roundRect(x,y,w,h,17);c.fillStyle=bg;c.fill();c.strokeStyle=stroke;c.lineWidth=3;c.stroke();
    }
    function text(str,x,y,size,color,align='center'){
      c.textAlign=align;c.textBaseline='middle';c.fillStyle=color;c.font=`600 ${size}px sans-serif`;c.fillText(str,x,y);
    }
    c.clearRect(0,0,960,650);box(2,2,956,646,'#071925fa','#55d8d8');
    text('LinkHub   /   空间卡片',29,43,33,'#f3fdff','left');
    text(tracked?`手部追踪  ${tracked} / 2`:'等待手部追踪 · 可用系统指针',923,43,24,tracked?'#72ffdb':'#ffcb81','right');
    buttons.forEach(([id,name],i)=>{
      const x=20+i%4*230,y=88+Math.floor(i/4)*98;
      const on=cards[i]?.check.checked??state[id];
      const color=pending===id?'#ffbf71':on?'#70ffe2':'#d0e4f2';
      box(x,y,216,84,i===hover?'#28627a':on?'#114147':'#102937',i===hover?'#fff':on?'#49ab9e':'#305267');
      text(pending===id?'再次确认':name,x+108,y+42,26,color);
    });
    text('捏合选择  ·  双手拉伸缩放  ·  捏合空白处收起',480,608,25,'#bcd7e7');
    map.needsUpdate=true;
  }
  function dispose(){mesh.geometry.dispose();map.dispose();mesh.material.dispose();}
  return {mesh,show,hide,select,paint,dispose};
}
