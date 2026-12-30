/** @file navigator.js @module LinkHub/工作台
 * @brief 触屏快捷导航，复用侧栏的切页与布局操作。
 * @details 只在导航结构、当前页或工具可用性变化时更新，不订阅遥测。
 * @frame 页面视口 @units CSS px */
const byId = id => document.getElementById(id);
const shortcuts = [
  ['overview', '总览', '总览', '#nav [data-id="overview"]',
    'M3 4h7v9H3zM14 4h7v5h-7zM3 17h7v3H3zM14 13h7v7h-7z'],
  ['telemetry', '波形', '遥测波形', '#nav [data-id="telemetry"]',
    'M2 12h5l3-9 4 18 3-9h5'],
  ['packets', '数据包', '原始数据包', '#nav [data-id="packets"]',
    'M3 4h18v6H3zM3 14h18v6H3zM7 7h1m-1 10h1m4-10h5m-5 10h5'],
  ['arrange', '布局', '自动布局', '#workbenchTools [data-act="arrange"]',
    'M4 4h6v6H4zM4 14h6v6H4zM14 14h6v6h-6zM17 3v8m-4-4h8'],
  ['compare', '对照', '专注对照', '#compareOpen',
    'M3 5h7v14H3zM14 5h7v14h-7z'],
];

function setupNavigator() {
  const menu = byId('workspaceMenu');
  const dock = document.createElement('nav');
  dock.id = 'quickNav';
  dock.setAttribute('aria-label', '快捷导航');
  const icon = path => `<svg aria-hidden="true" viewBox="0 0 24 24" fill="none" stroke="currentColor"
    stroke-width="1.8" stroke-linejoin="round" stroke-linecap="round"><path d="${path}"/></svg>`;
  const actions = shortcuts.map(([name, label, title, selector, path]) => {
    const button = document.createElement('button');
    button.type = 'button';
    button.dataset.quick = name;
    button.title = title;
    button.setAttribute('aria-label', title);
    button.innerHTML = `${icon(path)}<span>${label}</span>`;
    if (name === 'compare') button.setAttribute('aria-haspopup', 'dialog');
    // 原导航可能因模块切换而重建。每次点击都查找当前节点，沿用原来的防重入和撤销。
    button.addEventListener('click', () => document.querySelector(selector)?.click());
    dock.append(button);
    return { button, selector };
  });

  // 复用顶栏收起时的菜单按钮，保留原节点、键盘焦点和 aria-expanded 同步。
  const menuText = menu.textContent;
  menu.innerHTML = `${icon('M4 6h16M4 12h16M4 18h11')}<span>${menuText}</span>`;
  dock.append(menu);
  byId('content').after(dock);

  function sync() {
    for (const { button, selector } of actions) {
      const target = document.querySelector(selector);
      button.disabled = !target || target.disabled;
      if (target?.getAttribute('aria-current') === 'page') button.setAttribute('aria-current', 'page');
      else button.removeAttribute('aria-current');
    }
  }
  const changes = new MutationObserver(sync);
  changes.observe(byId('nav'), { childList: true, subtree: true, attributeFilter: ['aria-current'] });
  changes.observe(byId('workbenchTools'), { subtree: true, attributeFilter: ['disabled'] });
  sync();
}

if (byId('workspaceMenu') && !byId('quickNav')) setupNavigator();
