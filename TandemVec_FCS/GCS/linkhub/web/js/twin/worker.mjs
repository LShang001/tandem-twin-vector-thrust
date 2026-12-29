/** @file worker.mjs @module LinkHub/虚拟试飞
 * @brief 隔离数值运行和显示，切换来源时由主页面终止实例。
 * @details 仅接收一次试验配置，输出本地时序。@frame NED @units SI、度 */
import {simulate} from './physics.mjs';
self.onmessage = async ({data}) => {
  try { self.postMessage({frames:await simulate(data)}); }
  catch (error) { self.postMessage({error:error.message}); }
};
