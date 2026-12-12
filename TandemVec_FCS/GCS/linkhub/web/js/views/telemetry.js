/** @file views/telemetry.js  @module LinkHub/工作台
 * @brief 遥测波形页。 @details 将波形面板预设传给工作台渲染。
 * @frame 布局网格  @units 行、列 */
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'telemetry', {
    title: '遥测波形',
    subtitle: '全通道曲线、IMU 六轴、遥控输入、目标与实际对比。',
  });
}
