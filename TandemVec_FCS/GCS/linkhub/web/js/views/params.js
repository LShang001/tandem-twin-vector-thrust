/** @file views/params.js  @module LinkHub/工作台
 * @brief 参数页。 @details 由工作台加载参数面板初始布局。
 * @frame 布局网格  @units 行、列 */
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'params', {
    title: '参数',
    subtitle: '在线读写，带包线拦截与写后读回确认。',
  });
}
