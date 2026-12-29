/** @file mission-handoff.js @module LinkHub/天枢任务交接
 * @brief 授权票据仅在当前前台页内存中单次转交，不保存到 URL 或持久存储。
 * @frame N/A @units ms */
let pending;
export function authorize(grant){pending={grant,time:performance.now()};}
export function consume(){
  const value=pending;pending=null;
  return value&&!document.hidden&&document.hasFocus()&&performance.now()-value.time<5000?value.grant:null;
}
