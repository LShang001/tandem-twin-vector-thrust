/** @file views/overview.js  @module LinkHub/工作台
 * @brief 总览页。 @details 将摘要面板预设交给工作台渲染。
 * @frame 布局网格  @units 行、列 */
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'overview', {
    title: '总览',
    subtitle: '拖标题栏移动，拖右边缘或下边缘缩放，✕ 隐藏后在「面板」里按需开启。',
  });
}
