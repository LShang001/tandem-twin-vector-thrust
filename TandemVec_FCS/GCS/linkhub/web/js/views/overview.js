// 页面：总览（预设布局，实际面板可自由增删与调整）
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'overview', {
    title: '总览',
    subtitle: '飞行最核心的仪表与状态。面板可增删、拖动排序、拖右下角缩放、弹出独立窗口。',
  });
}
