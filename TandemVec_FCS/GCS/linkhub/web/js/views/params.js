// 页面：参数（预设布局，实际面板可自由增删与调整）
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'params', {
    title: '参数',
    subtitle: '在线读写，带包线拦截与写后读回确认。',
  });
}
