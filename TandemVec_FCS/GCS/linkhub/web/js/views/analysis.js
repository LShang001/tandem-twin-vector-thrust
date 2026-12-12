/** @file views/analysis.js  @module LinkHub/工作台
 * @brief 频域与调参页。 @details 向布局管理器提供分析面板预设。
 * @frame 布局网格  @units 行、列 */
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'analysis', {
    title: '频域与调参',
    subtitle: '频谱、阶跃响应、选区统计。',
  });
}
