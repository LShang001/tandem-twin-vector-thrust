// 页面：总览（预设布局，实际面板可自由增删与调整）
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'overview', {
    title: '总览',
    subtitle: '拖标题栏移动，拖右边缘或下边缘缩放，✕ 隐藏后在「面板」里按需开启。',
  });
}
