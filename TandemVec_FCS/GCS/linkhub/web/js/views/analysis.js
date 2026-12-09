// 页面：频域与调参（预设布局，实际面板可自由增删与调整）
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'analysis', {
    title: '频域与调参',
    subtitle: '频谱、阶跃响应、选区统计。',
  });
}
