// 页面：设置（预设布局，实际面板可自由增删与调整）
import { renderWorkbench } from '../layout.js';

export async function render(container) {
  return renderWorkbench(container, 'settings', {
    title: '设置',
    subtitle: '功能模块开关、运行模式、外部接入方式。',
  });
}
