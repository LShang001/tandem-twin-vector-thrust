/** @file views/diag.js  @module LinkHub/工作台
 * @brief 诊断页。 @details 将诊断面板预设交给通用布局管理器。
 * @frame 布局网格  @units 行、列 */
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'diag', {
    title: '固件诊断',
    subtitle: 'DBG 控制台、黑匣子、原始字节监听。',
  });
}
