/** @file widget-main.js  @module LinkHub/独立窗口
 * @brief 挂载单个面板。 @details 通过 URL 参数 w 选取面板，独立管理连接和主题。
 * @frame N/A  @units N/A */
// 用途：把某个面板弹到第二块屏幕或单独摆放，主窗口不受影响。

import { $, api, toast, state, onTick, applyTheme, loadModules, currentTheme, startWS,
  setupDisplay, setupZoomControls, openExternal, setupFullscreen, followThemeChanges } from './core.js';
import { widgetDef, loadWidget, syncRemoteWidgets } from './registry.js';

/** @brief 在面板区显示一条提示；文字一律走 textContent，URL 参数和错误信息不会被当成 HTML。 */
function showAlert(kind, text) {
  const box = document.createElement('div');
  box.className = 'alert ' + kind;
  box.textContent = text;
  $('body').replaceChildren(box);
}

async function boot() {
  setupDisplay();
  setupZoomControls($('soloZoom'));
  setupFullscreen();
  const params = new URLSearchParams(location.search);
  const id = params.get('w') || '';

  let saved = 'dark';
  try { saved = localStorage.getItem('linkhub.theme') || 'dark'; } catch (e) { /* 忽略 */ }
  const urlTheme = (params.get('theme') || '').toLowerCase();
  // URL 指定的主题只作用于本窗口，不回写共享设置
  if (['dark', 'light', 'auto'].includes(urlTheme)) applyTheme(urlTheme, false);
  else applyTheme(saved);
  followThemeChanges();
  $('themeSeg').addEventListener('click', (ev) => {
    const b = ev.target.closest('button[data-mode]');
    if (b) applyTheme(b.dataset.mode);
  });
  $('btnExt').addEventListener('click', () => openExternal(location.href));

  startWS();
  // 插件面板和扫目录发现的面板不在内置清单里，先合并远端清单再查找
  await Promise.allSettled([loadModules(), syncRemoteWidgets()]);

  const def = widgetDef(id);
  if (!def) {
    showAlert('bad', `未知面板：${id}`);
    return;
  }
  $('ttl').textContent = def.name;
  document.title = `LinkHub · ${def.name}`;

  let cleanup = null;
  let mounting = false;
  const ready = () => !def.need || state.modules.includes(def.need);
  // 模块清单可能首次读取失败，也可能运行中被切换：每次模块变化都重新判断挂载或卸载
  const sync = async () => {
    if (mounting) return;
    if (!ready()) {
      if (cleanup) { try { cleanup(); } catch (e) { console.error(e); } cleanup = null; }
      showAlert('warn', `该面板需要启用「${def.need}」模块（设置 → 功能模块）`);
      return;
    }
    if (cleanup) return;
    mounting = true;
    const ctx = { state, api, toast, onTick, theme: currentTheme };
    try {
      const w = await loadWidget(id);
      $('body').replaceChildren();
      const off = await w.mount($('body'), ctx);
      cleanup = typeof off === 'function' ? off : () => {};
    } catch (e) {
      console.error(e);
      showAlert('bad', `面板加载失败：${e.message}`);
    } finally {
      mounting = false;
    }
  };
  window.addEventListener('linkhub:modules', sync);
  await sync();
}

boot();
