/** @file twin.js @module LinkHub/飞行监控
 * @brief 在原有监控网格中嵌入实时三维场景，独立工作台可同时运行仿真。
 * @details 生命周期跟随面板，不打开外设。@frame NED @units m、deg */
export default {
  id:'twin',name:'三维飞行场景',group:'监控',need:'monitor',w:6,h:4,
  mount(el) {
    const viewer=document.createElement('iframe');
    viewer.title='实时三维飞行';
    viewer.style.cssText='display:block;width:100%;height:100%;border:0;min-height:185px';
    viewer.src='/twin.html?embedded=1&source=live';
    el.append(viewer);
    return ()=>viewer.remove();
  },
};
