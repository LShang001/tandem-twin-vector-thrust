/** @file trend.js @module LinkHub/波形
 * @brief 注册飞行趋势面板。 @details 默认按飞行数据分组，按需切换原分析工具。
 * @frame 服务端时间轴 @units 秒 */
import { mountScope } from '../scope.js';
import { mountFlight } from '../flight-trend.js';

export default {
  id: 'trend', name: '飞行趋势', group: '监控', need: 'monitor', w: 5, h: 3,
  mount(el,ctx){
    let dispose;
    function show(advanced){
      dispose?.();el.replaceChildren();
      if (!advanced) {dispose=mountFlight(el,ctx,()=>show(true));return;}
      dispose=mountScope(el,ctx);
      const back=document.createElement('button');
      back.type='button';back.className='sc-btn';back.textContent='返回飞行趋势';
      back.onclick=()=>show(false);
      // 通道栏在换组时会重绘，返回入口放在稳定的卡片标题栏。
      const header=el.closest('.widget')?.querySelector('.hd')||document.querySelector('.solo-bar');
      if(header){
        back.className='mini back-flight';back.textContent='返回趋势';back.title='返回飞行趋势';
        header.querySelector('.spacer')?.after(back);
      }else el.prepend(back);
      const off=dispose;dispose=()=>{back.remove();off?.();};
    }
    show(false);return ()=>dispose?.();
  },
};
