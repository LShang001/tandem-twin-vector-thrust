// 面板：功能模块开关 + 运行模式预设 + 插件管理（软件可插拔能力的总入口）
import { esc } from '../core.js';
import { loadModules } from '../core.js';

export default {
  id: 'modules', name: '功能模块开关', group: '系统', need: null, w: 12, h: 3,
  mount(el, ctx) {
    el.innerHTML = '<div data-k="root"></div>';
    const root = el.querySelector('[data-k=root]');
    let section = 'modules';
    const sections = { modules: '功能模块', profiles: '运行模式', plugins: '扩展插件', access: '访问控制' };
    const groups = { relay: '连接与转发', mavlink: '连接与转发', monitor: '监控与记录', record: '监控与记录',
      analysis: '监控与记录', alarm: '监控与记录', params: '设备维护', diag: '设备维护', calib: '设备维护' };
    let plugs = [];
    let pair = null;
    const loadPlugs = async () => {
      try { plugs = (await ctx.api('/api/plugins')).plugins || []; }
      catch (e) { plugs = []; }
    };
    const loadPair = async () => {
      try { pair = await ctx.api('/api/pairing'); }
      catch (e) { pair = null; }
    };

    const render = () => {
      const mods = ctx.state.allModules || [];
      const profs = ctx.state.profiles || [];
      const enabled = new Set(ctx.state.modules);
      root.innerHTML = `
        <div class="module-sections" role="group" aria-label="设置分类">
          ${Object.entries(sections).map(([id, label]) => `<button data-section="${id}" aria-pressed="${id === section}">${label}</button>`).join('')}
        </div>
        <section data-pane="profiles"><div class="hint" style="margin-bottom:8px">
          运行模式预设：一键切到常用的模块组合。单个模块也可以单独开关；
          关闭「遥测监控」后软件变成纯中转（不切帧不解码，延迟最低）。
        </div>
        <div class="profile-row">
          ${profs.map((p) => `
            <button class="profile" data-prof="${esc(p.id)}">
              <b>${esc(p.name)}</b><span>${esc(p.desc)}</span></button>`).join('')}
        </div>
        </section><section data-pane="modules">
          ${[...new Set(mods.map(m => groups[m.id] || '其他模块'))].map(group => `
          <h4 class="module-heading">${group}</h4><div class="mod-grid">
          ${mods.filter(m => (groups[m.id] || '其他模块') === group).map((m) => `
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
            </div>`).join('')}</div>`).join('')}
        </section><section data-pane="plugins">
        <div class="hint" style="margin:12px 0 8px">
          插件：往 plugins/ 丢一个目录即扩展（仓库层 + 用户层，无需改核心代码）。
          插件在进程内执行，来源与路径公开如下。
        </div>
        <div class="mod-grid">
          ${plugs.map((p) => `
            <div class="mod ${p.enabled ? 'on' : ''}">
              <div class="mh">
                <label class="switch">
                  <input type="checkbox" data-plug="${esc(p.id)}"
                    ${p.enabled ? 'checked' : ''} ${p.source === 'builtin' ? 'disabled' : ''}>
                  <span></span>
                </label>
                <b>${esc(p.name)}</b>
                <span class="cost">${esc(p.source)} · v${esc(p.version)}</span>
              </div>
              <p>${esc(p.description)}</p>
              <div class="deps">${p.needs.length ? `依赖模块：${p.needs.join('、')}` : '无依赖'}
                ${p.path ? ` · <span title="${esc(p.path)}">${esc(p.path.split(/[\\/]/).slice(-2).join('/'))}</span>` : ''}</div>
              ${Object.entries(p.settings || {}).map(([k, s]) => `
                <label class="kv"><span>${esc(s.label || k)}</span>
                  <input data-pset="${esc(p.id)}:${esc(k)}" type="${s.type === 'boolean' ? 'checkbox' : s.type === 'number' ? 'number' : 'text'}"
                    value="${esc(s.default ?? '')}" style="max-width:140px"></label>`).join('')}
            </div>`).join('')}
        </div>
        </section><section data-pane="access"><div class="hint" style="margin:12px 0 8px">
          写保护：局域网（非回环）来源的写操作要带配对码；本机界面与 CLI 豁免，读操作全开放。
        </div>
        <div class="mod on">
          <div class="mh">
            <label class="switch">
              <input type="checkbox" data-protect ${pair && pair.enabled ? 'checked' : ''}>
              <span></span>
            </label>
            <b>非回环写保护</b>
            <span class="cost">${pair ? '配对码 ' + esc(pair.code) : '读取中…'}</span>
          </div>
          <p>远端设备写参数/发帧/切模块时带请求头 X-LinkHub-Code: 配对码。CLI 加 --code。</p>
          <div class="toolbar" style="margin:6px 0 0">
            <button class="mini" data-copycode>复制配对码</button>
          </div>
        </div></section>`;
      selectSection(section);
    };
    function selectSection(id) {
      section = id;
      root.querySelectorAll('[data-pane]').forEach(p => { p.hidden = p.dataset.pane !== id; });
      root.querySelectorAll('[data-section]').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.section === id)));
    }

    const apply = async (body, msg) => {
      try {
        const d = await ctx.api('/api/modules', { method: 'POST', body });
        if (d.rejected && d.rejected.length) ctx.toast('部分模块未启用：' + d.rejected.join('；'), 'err');
        else ctx.toast(msg);
        await loadModules();
        await loadPlugs();
        render();
      } catch (e) { ctx.toast(e.message, 'err'); }
    };

    root.addEventListener('change', (ev) => {
      const cb = ev.target.closest('input[data-mod]');
      if (cb) {
        const want = new Set(ctx.state.modules);
        if (cb.checked) want.add(cb.dataset.mod); else want.delete(cb.dataset.mod);
        apply({ modules: [...want] }, `已${cb.checked ? '启用' : '关闭'}「${cb.dataset.mod}」`);
        return;
      }
      const pb = ev.target.closest('input[data-plug]');
      if (pb) {
        const id = pb.dataset.plug;
        const on = pb.checked;
        ctx.api(`/api/plugins/${id}/${on ? 'enable' : 'disable'}`, { method: 'POST' })
          .then(async () => {
            ctx.toast(`已${on ? '启用' : '禁用'}插件「${id}」`);
            await loadPlugs(); render();
          })
          .catch((e) => { ctx.toast(e.message, 'err'); render(); });
        return;
      }
      const ps = ev.target.closest('input[data-pset]');
      if (ps) {
        const [pid, key] = ps.dataset.pset.split(':');
        const val = ps.type === 'checkbox' ? ps.checked
          : ps.type === 'number' ? Number(ps.value) : ps.value;
        ctx.api('/api/config', { method: 'POST', body: {
          plugins_settings: { [pid]: { [key]: val } } } })
          .then(() => ctx.toast('插件设置已保存'))
          .catch((e) => ctx.toast(e.message, 'err'));
        return;
      }
      const pr = ev.target.closest('input[data-protect]');
      if (pr) {
        ctx.api('/api/config', { method: 'POST', body: { write_protect: pr.checked } })
          .then(async () => {
            ctx.toast(pr.checked ? '已开启非回环写保护' : '已关闭写保护（局域网可写）');
            await loadPair(); render();
          })
          .catch((e) => ctx.toast(e.message, 'err'));
      }
    });
    root.addEventListener('click', (ev) => {
      const tab = ev.target.closest('[data-section]');
      if (tab) selectSection(tab.dataset.section);
      const p = ev.target.closest('button[data-prof]');
      if (p) apply({ profile: p.dataset.prof }, `已切换到「${p.dataset.prof}」模式`);
      if (ev.target.closest('button[data-copycode]') && pair) {
        navigator.clipboard?.writeText(pair.code)
          .then(() => ctx.toast('配对码已复制'))
          .catch(() => ctx.toast(pair.code));
      }
    });

    render();
    loadPlugs().then(render);
    loadPair().then(render);
    return () => {};
  },
};
