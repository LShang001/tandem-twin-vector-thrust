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
  const buttons=[...cards.map(x=>[x.id,x.label]),['showAll','全部显示'],['primary','核心五卡'],['contrast','强光模式'],['clean','出镜模式'],['place','移到面前'],['reset','恢复默认'],['exit','退出 AR'],['close','收起菜单'],['lock','拍摄锁定']];
  // 拍摄时只保留四个可执行操作，缩小面板，避免遮住整面卡片。
  const lockedButtons=[13,17,18,19];
  let pending='',until=0,last='',picking=false;
  function show(pose){
    const locked=ui.state().lock;
    const height=locked?248:650;
    if(canvas.height!==height){map.dispose();canvas.height=height;}
    mesh.scale.y=canvas.height/650;
    mesh.quaternion.copy(pose.transform.orientation);
    mesh.position.set(0,0,-1.05).applyQuaternion(mesh.quaternion).add(pose.transform.position);
    mesh.visible=true;mesh.updateMatrixWorld(true);pending='';last='';
  }
  function hide(){mesh.visible=false;pending='';last='';picking=false;}
  function index(uv){
    if(!uv)return -1;
    if(!ui.state().lock&&uv.y>.88){
      if(uv.x>.365&&uv.x<.62)return 20;
      if(!picking&&uv.x>.66&&uv.x<.98)return 21;
    }
    const x=uv.x*960-20,y=(1-uv.y)*canvas.height-88;
    if(x<0||x>=920||y<0||y>=490||x%230>216||y%98>84)return -1;
    const i=Math.floor(y/98)*4+Math.floor(x/230);
    return ui.state().lock?(lockedButtons[i]??-1):i;
  }
  function select(uv){
    const slot=index(uv);
    if(slot===20){if(ui.surface()==='可用'){picking=!picking;pending='';last='';}return;}
    if(slot===21){if(ui.undoName()){hide();action('undo');}return;}
    const id=buttons[slot]?.[0];if(!id)return;
    if(picking){
      if(slot<cards.length&&cards[slot].check.checked){hide();action('surface',id);}
      else if(id==='close')hide();
      return;
    }
    if((id==='reset'||id==='exit')&&(pending!==id||performance.now()>until)){
      pending=id;until=performance.now()+3500;return;
    }
    pending='';last='';
    if(id==='close'||id==='exit'||id==='reset'||id==='place'||id==='lock')hide();
    if(id!=='close')action(id);
  }
  function paint(points,tracked){
    if(!mesh.visible)return;
    if(performance.now()>until)pending='';
    const hover=points.map(index),state=ui.state();
    const surface=ui.surface(),undo=ui.undoName();
    const light=document.documentElement.dataset.theme==='light'&&!state.contrast;
    const key=[hover,pending,tracked,state.clean,state.contrast,state.lock,state.storedOK,surface,picking,undo,light,...cards.map(x=>x.check.checked)].join('|');
    if(last===key)return;last=key;
    function box(x,y,w,h,bg,stroke){
      c.beginPath();c.roundRect(x,y,w,h,17);c.fillStyle=bg;c.fill();c.strokeStyle=stroke;c.lineWidth=3;c.stroke();
    }
    function text(str,x,y,size,color,align='center'){
      c.textAlign=align;c.textBaseline='middle';c.fillStyle=color;c.font=`600 ${size}px sans-serif`;c.fillText(str,x,y);
    }
    const panel=state.contrast?'#02070b':light?'#233f54fa':'#071925fa';
    const control=state.contrast?'#081520':light?'#34556d':'#123243';
    c.clearRect(0,0,960,canvas.height);box(2,2,956,canvas.height-4,panel,state.lock?'#bf925a':'#55d8d8');
    const count=cards.filter(x=>x.check.checked).length;
    text(state.lock?'拍摄锁定':`空间卡片   ${count} / ${cards.length}`,29,43,33,state.lock?'#ffcb81':'#f3fdff','left');
    if(!state.lock){
      const enabled=surface==='可用';
      box(352,11,240,63,picking?'#385444':control,enabled&&hover.includes(20)?'#fff':'#6090a7');
      text(picking?'取消放置':enabled?'桌面放置':surface,472,43,27,enabled?'#a1edff':'#a1b4bf');
      if(!picking){
        box(634,11,306,63,undo&&hover.includes(21)?'#28627a':control,undo?hover.includes(21)?'#fff':'#87cadc':'#436278');
        text(undo?'撤销 · '+undo:'暂无可撤销操作',787,43,26,undo?'#f4fbff':'#a1b4bf');
      }
    }
    if(state.lock||picking)text(tracked?`手部追踪  ${tracked} / 2`:'系统指针 / 手柄',923,43,24,tracked?'#72ffdb':'#ffcb81','right');
    buttons.forEach(([id,name],i)=>{
      const slot=state.lock?lockedButtons.indexOf(i):i;
      if(slot<0)return;
      const x=20+slot%4*230,y=88+Math.floor(slot/4)*98;
      const on=cards[i]?.check.checked??state[id];
      if(picking&&!(i<cards.length&&on)&&id!=='close')return;
      const focus=hover.includes(i);
      const caution=id==='lock'||id==='reset'||id==='exit';
      const color=caution?'#ffcf87':on?'#70ffe2':'#e3f1fc';
      const bg=caution?'#3b3023':on?(light?'#105256':'#114147'):control;
      box(x,y,216,84,focus?'#28627a':bg,focus?'#fff':caution?'#bf925a':on?'#49ab9e':'#547a91');
      text(pending===id?'再次确认':id==='lock'&&state.lock?'解除锁定':name,x+108,y+42,26,color);
    });
    const note=picking?'选择要放到桌面上的卡片，随后看向水平面':state.lock?'解除锁定后可编辑卡片':!state.storedOK?'无法写入浏览器存储 · 布局仅本页有效':
      hover.includes(19)?'锁定后持续捏合或按住扳机 1 秒打开菜单':
      hover.includes(15)?'保留相对布局，整组移到当前朝向':
      pending==='reset'?'再次确认会重置位置、缩放与显示设置':
      `${tracked?`手部追踪  ${tracked} / 2`:'系统指针 / 手柄'}  ·  松手自动保存  ·  锁定后长按 1 秒打开菜单`;
    text(note,480,canvas.height-42,24,'#bcd7e7');
    map.needsUpdate=true;
  }
  function dispose(){mesh.geometry.dispose();map.dispose();mesh.material.dispose();}
  return {mesh,show,hide,select,paint,dispose};
}
