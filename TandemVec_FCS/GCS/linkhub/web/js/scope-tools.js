/** @file scope-tools.js  @module LinkHub/波形
 * @brief 示波器工具栏与量程提示。 @details 复用原有控件和波形状态。
 * @frame 面板局部坐标  @units CSS px */

function button(key, label, title) {
  const el = document.createElement('button');
  el.type = 'button';
  el.className = 'sc-btn';
  el.dataset.k = key;
  el.textContent = label;
  el.title = title;
  return el;
}

// MR12 只有单通道量程菜单。仅响应显式适配，使用原菜单动作，保留关闭的通道。
function addFit(root) {
  const fit = button('fit', '适配', '按当前窗口适配全部可见通道，重置垂直偏移');
  const pop = root.querySelector('.sc-pop');
  fit.onclick = () => {
    for (const badge of root.querySelectorAll('.sc-chip:not(.off) .sc-badge')) {
      badge.click();
      pop.querySelector('[data-a=off0]')?.click();
      pop.querySelector('[data-a=auto]')?.click();
    }
    pop.hidden = true;
  };
  return fit;
}

function addSpan(root) {
  const span = document.createElement('select');
  span.className = 'sc-span';
  span.dataset.k = 'span';
  span.setAttribute('aria-label', '波形时间窗');
  const custom = new Option('自定义', '');
  custom.disabled = true;
  span.add(custom);
  const presets = new Map();
  for (const el of root.querySelectorAll('.sc-tb [data-s]')) {
    presets.set(el.dataset.s, el);
    span.add(new Option(el.textContent, el.dataset.s));
  }
  span.onchange = () => presets.get(span.value)?.click();
  const canvas = root.querySelector('.scope-cv');
  let last;
  function sync() {
    if (last === canvas.dataset.span) return;
    last = canvas.dataset.span;
    const seconds = String(Number(last));
    span.value = presets.has(seconds) ? seconds : '';
    if (!span.value) custom.textContent = seconds + 's';
  }
  new MutationObserver(sync).observe(canvas, {attributeFilter: ['data-span']});
  sync();
  return span;
}

// 触屏横滑浏览通道时，浏览器在确定滚动方向前也会先送几次 pointermove。
// 在原拖动处理器调整偏移之前结束横向手势，竖拖和轻点仍交给通道本身。
function guardChannelScroll(desk) {
  let start;
  desk.addEventListener('pointerdown', event => {
    start = event.pointerType === 'touch' && event.target.closest('.sc-chip')
      && !event.target.closest('button') ? event : null;
  }, true);
  desk.addEventListener('pointermove', event => {
    if (!start || start.pointerId !== event.pointerId) return;
    const dx = Math.abs(event.clientX - start.clientX);
    const dy = Math.abs(event.clientY - start.clientY);
    if (Math.max(dx, dy) < 5) {
      event.stopPropagation();
      return;
    }
    start = null;
    if (dx <= dy) return;
    event.stopPropagation();
    event.target.dispatchEvent(new PointerEvent('pointercancel', {
      pointerId: event.pointerId, pointerType: 'touch', bubbles: true,
    }));
  }, true);
  const end = () => { start = null; };
  desk.addEventListener('pointerup', end, true);
  desk.addEventListener('pointercancel', end, true);
}

let serial = 0;
function enhance(root) {
  if (root.classList.contains('sc-tools')) return;
  const get = key => root.querySelector(`[data-k="${key}"]`);
  const top = get('top'), desk = get('desk'), meas = get('meas'), flag = get('flag');
  if (!top || !desk || !flag || !meas) return;
  root.classList.add('sc-tools');
  guardChannelScroll(desk);
  const fit = get('fit') || addFit(root);
  const span = get('span') || addSpan(root);
  const more = button('more', '高级', '显示模式、触发、余晖和导出');
  const stats = button('stats', '统计', '当前窗口通道统计');
  const advanced = document.createElement('div');
  advanced.className = 'sc-advanced';
  advanced.id = `sc-advanced-${++serial}`;
  meas.id = `sc-stats-${serial}`;
  more.setAttribute('aria-controls', advanced.id);
  stats.setAttribute('aria-controls', meas.id);
  // 仍在原 top 内委托点击，保留画布、通道、触发设置、导出以及历史窗口的事件。
  get('run').textContent = '运行';
  get('hold').textContent = '冻结';
  get('single').textContent = '单次';
  get('trig').textContent = '触发';
  const primary = [get('run'), get('hold'), fit, get('tb'), span];
  const source = get('source');
  if (source) {
    const strip = document.createElement('div');
    strip.className = 'sc-strip';
    desk.before(strip);
    strip.append(source, desk);
  }
  advanced.append(...Array.from(top.children).filter(el => !primary.includes(el)));
  top.replaceChildren(...primary, more, stats, advanced);

  let compact, showStats;
  function toggle(control, panel, open) {
    control.setAttribute('aria-expanded', String(open));
    panel.hidden = !open;
  }
  function layout(width, height) {
    const narrow = width < 640 || height < 310;
    if (!width || !height || narrow === compact) return;
    compact = narrow;
    root.classList.toggle('sc-compact', compact);
    more.hidden = !compact;
    toggle(more, advanced, !compact);
    toggle(stats, meas, showStats ?? !compact);
  }
  new ResizeObserver(([entry]) => layout(entry.contentRect.width, entry.contentRect.height)).observe(root);
  layout(root.clientWidth, root.clientHeight);
  more.onclick = () => toggle(more, advanced, advanced.hidden);
  stats.onclick = () => {
    showStats = meas.hidden;
    toggle(stats, meas, showStats);
    if (compact) toggle(more, advanced, false);
  };
  root.addEventListener('click', event => {
    if (compact && !advanced.hidden && !more.contains(event.target) && !advanced.contains(event.target)
        && !get('pop').contains(event.target)) toggle(more, advanced, false);
  });
  root.addEventListener('keydown', event => {
    if (event.key !== 'Escape') return;
    if (!get('pop').hidden) {
      // 原弹窗在 document 处理 Escape，避免同一次按键继续到 window 退出对照。
      document.addEventListener('keydown', key => key.stopPropagation(), {once: true});
      return;
    }
    if (!compact || advanced.hidden) return;
    event.stopPropagation();
    toggle(more, advanced, false);
    more.focus();
  });

  // 旧版每次绘图都可能重写旗标内容。独立按钮只在超量程时出现，冻结、过期等状态原样显示。
  const refit = button('refit', '超量程 · 适配', fit.title);
  refit.classList.add('sc-refit');
  flag.after(refit);
  function syncFlag() {
    const clipped = !flag.hidden && flag.textContent.includes('超量程');
    flag.classList.toggle('sc-replaced', clipped);
    refit.hidden = !clipped;
    if (clipped) {
      const label = flag.textContent.split('·')[0].trim() + ' · 适配';
      if (refit.textContent !== label) refit.textContent = label;
    }
  }
  new MutationObserver(syncFlag).observe(flag, {childList: true, characterData: true, subtree: true});
  syncFlag();
  refit.onclick = () => fit.click();
}

// 面板在切页和恢复工作区时异步挂载，只检查新插入的元素。普通读数文本更新不触发扫描。
function scan(node) {
  if (node.matches('.scope-root')) enhance(node);
  else if (node.childElementCount) node.querySelectorAll('.scope-root').forEach(enhance);
}
const host = document.getElementById('content') || document.getElementById('body') || document.body;
scan(host);
new MutationObserver(records => {
  for (const change of records) {
    for (const node of change.addedNodes) if (node.nodeType === Node.ELEMENT_NODE) scan(node);
  }
}).observe(host, {childList: true, subtree: true});
