/** @file views/calib.js  @module LinkHub/工作台
 * @brief 传感器校准页。 @details 向工作台提供校准面板初始布局。
 * @frame 布局网格  @units 行、列 */
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'calib', {
    title: '传感器校准',
    subtitle: '磁力计 · 三轴引导、质量判读与掉电保存',
  });
}
