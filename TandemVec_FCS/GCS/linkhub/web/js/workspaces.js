/** @file workspaces.js  @module LinkHub/工作台
 * @brief 本机命名布局收藏、切换及删除恢复。
 * @details 只存面板清单和尺寸。应用收藏后由工作台保存当前布局。
 * @frame 工作台网格  @units 布局基准单位 */
import { widgetDef } from './registry.js';

const profiles = { desktop: '电脑', landscape: '平板横屏', portrait: '平板竖屏', phone: '手机竖屏', phoneWide: '手机横屏' };
const copy = items => items.map(({ id, w, h, fit }) => ({ id, w, h, fit: fit || undefined }));
const valid = items => Array.isArray(items) && items.length > 0 && items.every(it =>
  typeof it?.id === 'string' && Number.isFinite(it.w) && it.w > 0 && Number.isFinite(it.h) && it.h > 0
  && (it.fit == null || typeof it.fit === 'boolean')) && new Set(items.map(it => it.id)).size === items.length;

export function openWorkspaces({ page, title, profile, version, items, blocked, apply, addPanels }) {
  const key = `linkhub.workspaces.${page}.${profile}`;
  const dialog = document.createElement('dialog');
  dialog.id = 'workspaceDialog';
  dialog.setAttribute('aria-labelledby', 'wsTitle');
  dialog.innerHTML = `
    <header><div><h2 id="wsTitle">我的工作区</h2><p></p></div>
      <button class="ghost" autofocus>关闭</button></header>
    <div class="ws-body">
      <form><input aria-label="工作区名称" maxlength="32" placeholder="给当前布局起个名字" autocomplete="off">
        <button class="ws-accent">收藏当前布局</button></form>
      <button class="ws-accent ws-add" hidden>添加面板</button>
      <p class="ws-note ws-hint"></p><div class="ws-note ws-status" role="status"></div>
      <h3></h3><ul></ul>
      <p class="ws-empty"><strong>还没有收藏</strong>保存面板的顺序和大小，随时切回。</p>
    </div>`;
  const find = selector => dialog.querySelector(selector);
  const input = find('input'), status = find('.ws-status'), list = find('ul');
  find('header p').textContent = `${title} · ${profiles[profile]} · 仅存于本机`;
  find('header button').onclick = () => dialog.close();
  find('.ws-add').onclick = () => { dialog.close(); addPanels(); };
  dialog.addEventListener('close', () => dialog.remove(), { once: true });
  dialog.addEventListener('keydown', e => e.stopPropagation());
  document.body.append(dialog);
  dialog.showModal();

  function message(text, error = false) {
    status.classList.toggle('error', error);
    status.textContent = text;
  }
  let raw, records;
  try {
    raw = localStorage.getItem(key);
    records = raw === null ? [] : JSON.parse(raw);
    if (!Array.isArray(records) || records.some(r => !r || r.v !== version || !valid(r.items)
        || typeof r.name !== 'string' || !r.name.trim() || r.name.length > 32)) throw Error();
  } catch {
    find('form').hidden = find('.ws-empty').hidden = true;
    message('无法读取收藏。请检查本机存储权限或存档版本，原记录已保留。', true);
    return dialog;
  }

  function unchanged() {
    try {
      if (localStorage.getItem(key) === raw) return true;
      message('其他窗口已更新收藏，请重新打开工作区。', true);
    } catch { message('无法读取本机存储，请检查浏览器权限。', true); }
    return false;
  }
  function commit(next, text) {
    if (!unchanged()) return false;
    const value = JSON.stringify(next);
    try { localStorage.setItem(key, value); }
    catch { message('未能保存更改，请检查存储权限和剩余空间。', true); return false; }
    raw = value;
    records = next;
    render();
    message(text);
    return true;
  }
  function button(text, cls, fn) {
    const b = document.createElement('button');
    b.textContent = text;
    b.className = cls;
    b.onclick = fn;
    return b;
  }
  function remove(record) {
    const before = records;
    if (!commit(records.filter(entry => entry !== record), `已删除「${record.name}」`)) return;
    const undo = button('撤销删除', 'ghost', () => commit(before, '已恢复收藏'));
    status.append(undo);
    undo.focus();
  }
  function render(confirm = null) {
    const reason = blocked();
    find('form').hidden = !items.length;
    find('.ws-add').hidden = !!items.length || !!reason;
    find('.ws-hint').textContent = reason || (items.length ? '' : '本页暂无面板，可添加面板或切换到已收藏的布局。');
    find('h3').textContent = `本页收藏 · ${records.length}`;
    find('.ws-empty').hidden = !!records.length;
    list.replaceChildren();
    for (const record of records) {
      const row = document.createElement('li');
      row.innerHTML = '<div class="ws-info"><strong></strong><small></small></div><div class="ws-actions"></div>';
      row.querySelector('strong').textContent = record.name;
      const summary = row.querySelector('small'), actions = row.querySelector('.ws-actions');
      list.append(row);
      if (confirm === record) {
        summary.textContent = '仅删除收藏，当前布局不变。';
        const cancel = button('取消', 'ghost', () => render());
        actions.append(cancel, button('确认删除', 'ws-danger', () => remove(record)));
        cancel.focus();
        continue;
      }
      const same = JSON.stringify(copy(record.items)) === JSON.stringify(copy(items));
      const panels = record.items.map(it => widgetDef(it.id)?.name || it.id);
      row.classList.toggle('current', same);
      summary.textContent = `${panels.length} 个面板 · ${panels.join('、')}`;
      summary.title = panels.join('、');
      const use = button(same ? '当前布局' : '切换', 'ws-accent', () => {
        if (!unchanged()) return;
        const error = blocked() || apply(copy(record.items), record.name);
        if (error) message(error, true);
        else dialog.close();
      });
      use.disabled = !!reason || same;
      actions.append(use, button('删除', 'ghost', () => render(record)));
    }
  }
  find('form').onsubmit = e => {
    e.preventDefault();
    const name = input.value.trim();
    if (!name || name.length > 32) return message('请输入 1 至 32 个字符的名称。', true);
    if (records.some(r => r.name === name)) return message('名称已存在，请换个名字。', true);
    if (!valid(items)) return message('当前布局无法收藏，请先检查面板。', true);
    if (commit([{ name, v: version, items: copy(items) }, ...records], `已收藏「${name}」`)) {
      input.value = '';
      dialog.scrollTop = 0;
    }
  };
  render();
  return dialog;
}
