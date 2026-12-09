// 面板：功能模块开关 + 运行模式预设（软件可插拔能力的总入口）
import { esc } from '../core.js';
import { loadModules } from '../core.js';

export default {
  id: 'modules', name: '功能模块开关', group: '系统', need: null, w: 12, h: 3,
  mount(el, ctx) {
    el.innerHTML = '<div data-k="root"></div>';
    const root = el.querySelector('[data-k=root]');

    const render = () => {
      const mods = ctx.state.allModules || [];
      const profs = ctx.state.profiles || [];
      const enabled = new Set(ctx.state.modules);
      root.innerHTML = `
        <div class="hint" style="margin-bottom:8px">
          运行模式预设：一键切到常用的模块组合。单个模块也可以单独开关；
          关闭「遥测监控」后软件变成纯中转（不切帧不解码，延迟最低）。
        </div>
        <div class="profile-row">
          ${profs.map((p) => `
            <button class="profile" data-prof="${esc(p.id)}">
              <b>${esc(p.name)}</b><span>${esc(p.desc)}</span></button>`).join('')}
        </div>
        <div class="mod-grid">
          ${mods.map((m) => `
            <div class="mod ${enabled.has(m.id) ? 'on' : ''}">
              <div class="mh">
                <label class="switch">
                  <input type="checkbox" data-mod="${esc(m.id)}"
                    ${enabled.has(m.id) ? 'checked' : ''} ${m.required ? 'disabled' : ''}>
                  <span></span>
                </label>
                <b>${esc(m.name)}</b>
                <span class="cost">${esc(m.cost || '')}</span>
              </div>
              <p>${esc(m.desc)}</p>
              <div class="deps">${m.required ? '必需模块' : (m.deps.length ? `依赖：${m.deps.join('、')}` : '无依赖')}</div>
            </div>`).join('')}
        </div>`;
    };

    const apply = async (body, msg) => {
      try {
        const d = await ctx.api('/api/modules', { method: 'POST', body });
        if (d.rejected && d.rejected.length) ctx.toast('部分模块未启用：' + d.rejected.join('；'), 'err');
        else ctx.toast(msg);
        await loadModules();
        render();
      } catch (e) { ctx.toast(e.message, 'err'); }
    };

    root.addEventListener('change', (ev) => {
      const cb = ev.target.closest('input[data-mod]');
      if (!cb) return;
      const want = new Set(ctx.state.modules);
      if (cb.checked) want.add(cb.dataset.mod); else want.delete(cb.dataset.mod);
      apply({ modules: [...want] }, `已${cb.checked ? '启用' : '关闭'}「${cb.dataset.mod}」`);
    });
    root.addEventListener('click', (ev) => {
      const p = ev.target.closest('button[data-prof]');
      if (p) apply({ profile: p.dataset.prof }, `已切换到「${p.dataset.prof}」模式`);
    });

    render();
    return () => {};
  },
};
