// 页面：固件诊断（预设布局，实际面板可自由增删与调整）
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'diag', {
    title: '固件诊断',
    subtitle: 'DBG 控制台、黑匣子、原始字节监听。',
  });
}
