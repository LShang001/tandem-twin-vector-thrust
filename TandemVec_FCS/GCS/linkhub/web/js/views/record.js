// 页面：记录与回放（预设布局，实际面板可自由增删与调整）
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'record', {
    title: '记录与回放',
    subtitle: 'CSV 录制、外部日志上传与回放。',
  });
}
