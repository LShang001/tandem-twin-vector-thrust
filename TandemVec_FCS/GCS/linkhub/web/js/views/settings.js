/** @file views/settings.js  @module LinkHub/工作台
 * @brief 设置页。 @details 由工作台加载设置面板预设。
 * @frame 布局网格  @units 行、列 */
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'settings', {
    title: '设置',
    subtitle: '功能模块开关、运行模式、外部接入方式。',
  });
}
