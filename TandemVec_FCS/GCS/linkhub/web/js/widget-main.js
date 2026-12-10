// 独立窗口入口：只渲染一个面板（由 URL 参数 w 指定），自带 WS 与主题。
// 用途：把某个面板弹到第二块屏幕或单独摆放，主窗口不受影响。

import { $, api, toast, state, onTick, applyTheme, loadModules, currentTheme, startWS,
  setupDisplay, setupZoomControls, openExternal, setupFullscreen } from './core.js';
import { widgetDef, loadWidget } from './registry.js';

async function boot() {
  setupDisplay();
  setupZoomControls($('soloZoom'));
  setupFullscreen();
  const params = new URLSearchParams(location.search);
  const id = params.get('w') || '';
  const def = widgetDef(id);
  if (!def) {
    $('body').innerHTML = `<div class="alert bad">未知面板：${id}</div>`;
    return;
  }
  $('ttl').textContent = def.name;
  document.title = `LinkHub · ${def.name}`;

  let saved = 'dark';
  try { saved = localStorage.getItem('linkhub.theme') || 'dark'; } catch (e) { /* 忽略 */ }
  const urlTheme = (params.get('theme') || '').toLowerCase();
  applyTheme(['dark', 'light', 'auto'].includes(urlTheme) ? urlTheme : saved);
  $('themeSeg').addEventListener('click', (ev) => {
    const b = ev.target.closest('button[data-mode]');
    if (b) applyTheme(b.dataset.mode);
  });
  $('btnExt').addEventListener('click', () => openExternal(location.href));

  try { await loadModules(); } catch (e) { /* 模块清单失败不阻塞单面板 */ }
  startWS();

  if (def.need && !state.modules.includes(def.need)) {
    $('body').innerHTML = `<div class="alert warn">该面板需要启用「${def.need}」
      模块（设置 → 功能模块）</div>`;
    return;
  }

  const ctx = { state, api, toast, onTick, theme: currentTheme };
  try {
    const w = await loadWidget(id);
    await w.mount($('body'), ctx);
  } catch (e) {
    console.error(e);
    $('body').innerHTML = `<div class="alert bad">面板加载失败：${e.message}</div>`;
  }
}

boot();
