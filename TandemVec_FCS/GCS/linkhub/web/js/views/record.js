/** @file views/record.js  @module LinkHub/工作台
 * @brief 记录与回放页。 @details 使用工作台管理录制和回放面板布局。
 * @frame 布局网格  @units 行、列 */
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'record', {
    title: '记录与回放',
    subtitle: 'CSV 录制、外部日志上传与回放。',
  });
}
