// 页面：遥测波形（预设布局，实际面板可自由增删与调整）
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'telemetry', {
    title: '遥测波形',
    subtitle: '全通道曲线、IMU 六轴、遥控输入、目标与实际对比。',
  });
}
