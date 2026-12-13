/** @file compare.js @module LinkHub/工作台
 * @brief 单面板专注与双面板对照。@details 保留原 DOM、图表和订阅，仅临时改变布局。
 * @frame 工作台视口 @units CSS px */
export function setupComparison(resize,closeDrawer,toast){
  const byId=id=>document.getElementById(id),host=byId('content'),bar=byId('compareBar');
  const picker=byId('comparePicker'),options=byId('compareOptions'),go=byId('compareGo');
  const workspace=byId('workspaceOpen');
  if(workspace){
    const button=document.createElement('button');
    button.id='compareWorkspace';button.type='button';button.textContent='工作区';
    button.setAttribute('aria-haspopup','dialog');button.onclick=()=>workspace.click();
    byId('compareEdit').before(button);
  }
  const name=card=>card.querySelector('.hd h3').textContent;
  const cards=()=>Array.from(host.querySelectorAll(':scope > .widget'));
  const active=()=>shown.length>0;
  let shown=[],selection=[],scroll=0,split=.5,drag=null,lastTap=0;
  const stacked=matchMedia('(orientation:portrait), (max-width:610px)');
  const divider=document.createElement('div');divider.className='compare-divider';
  divider.setAttribute('role','separator');divider.tabIndex=0;
  divider.title='拖动调整大小 · 双击恢复均分';
  divider.setAttribute('aria-label',divider.title);
  function setSplit(value){
    const size=stacked.matches?'offsetHeight':'offsetWidth';
    const total=shown[0][size]+shown[1][size];
    const limit=parseFloat(getComputedStyle(host).getPropertyValue('--compare-min'));
    const min=Math.min(.5,Math.max(.2,limit/total));
    split=Math.max(min,Math.min(1-min,value));
    host.style.setProperty('--compare-split',String(split));
    divider.setAttribute('aria-valuemin',String(Math.round(min*100)));
    divider.setAttribute('aria-valuemax',String(Math.round((1-min)*100)));
    divider.setAttribute('aria-valuenow',String(Math.round(split*100)));
    resize();
  }
  function orient(){
    drag=null;lastTap=0;
    host.classList.toggle('stacked',shown.length===2&&stacked.matches);
    if(shown.length===2){
      divider.setAttribute('aria-orientation',stacked.matches?'horizontal':'vertical');
      setSplit(split);
    }else{
      split=.5;divider.remove();
      host.style.removeProperty('--compare-split');
    }
  }
  stacked.addEventListener('change',()=>{if(shown.length===2)orient();});
  // 双击复原时中线立刻移走，禁用触摸后合成的鼠标双击，避免落到另一张卡片标题。
  divider.addEventListener('touchstart',e=>e.preventDefault(),{passive:false});
  // 指针和两张卡的边界同为视口像素，按增量换算，避免缩放或滚动后跳变。
  divider.onpointerdown=e=>{
    if(!e.isPrimary||e.button!==0)return;
    const size=stacked.matches?'height':'width',axis=stacked.matches?'clientY':'clientX';
    const [a,b]=shown.map(c=>c.getBoundingClientRect()[size]);
    drag={id:e.pointerId,axis,start:e[axis],first:a,total:a+b,moved:false};
    divider.setPointerCapture(e.pointerId);
  };
  divider.onpointermove=e=>{
    if(e.pointerId!==drag?.id)return;
    const delta=e[drag.axis]-drag.start;
    if(!drag.moved&&Math.abs(delta)<3)return;
    drag.moved=true;setSplit((drag.first+delta)/drag.total);
  };
  divider.onpointerup=e=>{
    if(e.pointerId!==drag?.id)return;
    if(!drag.moved&&e.pointerType==='touch'){
      if(lastTap&&e.timeStamp-lastTap<360){setSplit(.5);lastTap=0;}
      else lastTap=e.timeStamp;
    }else lastTap=0;
    drag=null;
  };
  divider.onlostpointercapture=e=>{if(e.pointerId===drag?.id)drag=null;};
  divider.ondblclick=()=>setSplit(.5);
  divider.onkeydown=e=>{
    const [less,more]=stacked.matches?['ArrowUp','ArrowDown']:['ArrowLeft','ArrowRight'];
    if(e.key===less||e.key===more)setSplit(split+(e.key===more ? .02 : -.02));
    else if(e.key==='Enter')setSplit(.5);
    else return;
    e.preventDefault();
  };
  function end(){
    if(picker.open)picker.close('cancel');
    if(!active())return;
    for(const c of shown)c.removeAttribute('data-slot');
    shown=[];orient();bar.hidden=true;host.classList.remove('comparing','single');
    document.body.classList.remove('in-comparison');host.scrollTop=scroll;resize();
    // 横竖屏切换期间根元素的 zoom 也会变化，恢复布局后再按最终比例对齐滚动位置。
    const target=scroll, first=host.firstElementChild;
    requestAnimationFrame(()=>requestAnimationFrame(()=>{
      if(!active()&&first===host.firstElementChild&&Math.abs(host.scrollTop-target)<6)host.scrollTop=target;
    }));
  }
  function show(next){
    if(!next.length||next.some(c=>c.parentElement!==host))return;
    closeDrawer();if(!active())scroll=host.scrollTop;
    for(const c of shown)c.removeAttribute('data-slot');
    shown=next.slice(0,2);shown.forEach((c,i)=>c.dataset.slot=String(i+1));
    if(shown.length===2&&!divider.isConnected)host.appendChild(divider);
    bar.hidden=false;byId('compareLabel').textContent=shown.length===1?'单屏专注':'双屏对照';
    byId('compareNames').textContent=shown.map(name).join('  /  ');
    byId('compareFlip').hidden=shown.length===1;
    host.classList.add('comparing');host.classList.toggle('single',shown.length===1);
    document.body.classList.add('in-comparison');orient();host.scrollTop=0;resize();
  }
  function update(){
    const count=selection.length;
    byId('compareCount').textContent=`已选 ${count} / 2`;
    go.textContent=['开始查看','专注查看','双屏对照'][count];go.disabled=!count;
    for(const btn of options.children){
      const order=selection.indexOf(btn.card);
      btn.setAttribute('aria-pressed',String(order!==-1));
      btn.querySelector('i').textContent=order===-1?'+':String(order+1);
      btn.disabled=order===-1&&count===2;
    }
  }
  function open(){
    if(picker.open)return;
    const list=cards();if(!list.length){toast('请先在工作台添加面板');return;}
    closeDrawer();selection=shown.slice();options.replaceChildren();picker.returnValue='cancel';
    for(const c of list){
      const btn=document.createElement('button');btn.type='button';btn.card=c;btn.dataset.panel=c.dataset.id;
      btn.setAttribute('aria-label',name(c));btn.append(document.createElement('i'),name(c));
      btn.onclick=()=>{const i=selection.indexOf(c);if(i>=0)selection.splice(i,1);else if(selection.length<2)selection.push(c);update();};
      options.appendChild(btn);
    }
    update();picker.showModal();
  }
  picker.addEventListener('close',()=>{if(picker.returnValue==='view')show(selection);});
  byId('compareOpen').onclick=byId('compareEdit').onclick=open;
  byId('compareFlip').onclick=()=>show([...shown].reverse());
  byId('compareEnd').onclick=end;
  host.addEventListener('dblclick',e=>{
    if(document.fullscreenElement||!e.target.closest('.hd')||e.target.closest('button,input,select,a'))return;
    const card=e.target.closest('.widget');if(!card||card.parentElement!==host)return;
    if(active()&&shown.length===1)end();else show([card]);
  });
  window.addEventListener('keydown',e=>{
    if(!e.altKey||e.ctrlKey||e.metaKey||e.shiftKey||e.repeat||e.isComposing||e.code!=='KeyC')return;
    if(document.fullscreenElement||document.querySelector('dialog[open]')||e.target.closest?.('input,textarea,select,[contenteditable]'))return;
    e.preventDefault();open();
  });
  new MutationObserver(()=>{
    if(shown.some(c=>c.parentElement!==host)||(picker.open&&selection.some(c=>c.parentElement!==host)))end();
    byId('compareOpen').disabled=!cards().length;
    for(const title of host.querySelectorAll(':scope > .widget > .wcard > .hd h3'))title.title='双击专注查看 · Alt+C 选择对照';
  }).observe(host,{childList:true});
  return {active,open,show,end};
}
