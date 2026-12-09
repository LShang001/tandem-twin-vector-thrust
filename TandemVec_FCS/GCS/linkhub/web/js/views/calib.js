// 页面：传感器校准（预设布局，实际面板可自由增删与调整）
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'calib', {
    title: '传感器校准',
    subtitle: '磁力计标定向导与判读。',
  });
}
