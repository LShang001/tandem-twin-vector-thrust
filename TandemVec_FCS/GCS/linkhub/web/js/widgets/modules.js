/** @file modules.js @module LinkHub/系统
 * @brief 管理功能模块。 @details 提供运行预设、模块开关和插件入口。
 * @frame N/A @units N/A */
import { esc, loadModules, copyText, openPairDialog, getPairCode, askPrompt } from '../core.js';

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
    let accessMode = 'paired';
    let pairError = '';      // 局域网来源读配对码会被拒（仅本机可看），显示原因而不是一直「读取中」
    let pluginValues = {};   // 已保存的插件设置：{插件ID: {键: 值}}，表单按它回填
    let alive = true;
    const loadPlugs = async () => {
      try { plugs = (await ctx.api('/api/plugins')).plugins || []; }
      catch (e) { plugs = []; }
      try { pluginValues = (await ctx.api('/api/config')).config?.plugins_settings || {}; }
      catch (e) { pluginValues = {}; }
    };
    const loadPair = async () => {
      try { pair = await ctx.api('/api/pairing'); pairError = ''; }
      catch (e) { pair = null; pairError = e.status === 403 ? '仅本机可查看配对码' : e.message; }
      try {
        const cfg = (await ctx.api('/api/config')).config || {};
        accessMode = cfg.access_mode === 'open' ? 'open' : 'paired';
      } catch (_) { accessMode = 'paired'; }
    };
    const settingValue = (pid, key, schema) => {
      const saved = pluginValues?.[pid]?.[key];
      return saved !== undefined ? saved : schema.default;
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
          <h4 class="module-heading">${esc(group)}</h4><div class="mod-grid">
          ${mods.filter(m => (groups[m.id] || '其他模块') === group).map((m) => `
            <div class="mod ${enabled.has(m.id) ? 'on' : ''}">
              <div class="mh">
                <label class="switch">
                  <input type="checkbox" data-mod="${esc(m.id)}" aria-label="${esc(m.name)}"
                    ${enabled.has(m.id) ? 'checked' : ''} ${m.required ? 'disabled' : ''}>
                  <span></span>
                </label>
                <b>${esc(m.name)}</b>
                <span class="cost">${esc(m.cost || '')}</span>
              </div>
              <p>${esc(m.desc)}</p>
              <div class="deps">${m.required ? '必需模块' : ((m.deps || []).length ? `依赖：${esc(m.deps.join('、'))}` : '无依赖')}</div>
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
                  <input type="checkbox" data-plug="${esc(p.id)}" aria-label="插件 ${esc(p.name)}"
                    ${p.enabled ? 'checked' : ''} ${p.source === 'builtin' ? 'disabled' : ''}>
                  <span></span>
                </label>
                <b>${esc(p.name)}</b>
                <span class="cost">${esc(p.source)} · v${esc(p.version)}</span>
              </div>
              <p>${esc(p.description)}</p>
              <div class="deps">${(p.needs || []).length ? `依赖模块：${esc(p.needs.join('、'))}` : '无依赖'}
                ${p.path ? ` · <span title="${esc(p.path)}">${esc(p.path.split(/[\\/]/).slice(-2).join('/'))}</span>` : ''}</div>
              ${Object.entries(p.settings || {}).map(([k, s]) => {
                const v = settingValue(p.id, k, s);
                const type = s.type === 'boolean' ? 'checkbox' : s.type === 'number' ? 'number' : 'text';
                const valueAttr = type === 'checkbox' ? (v ? 'checked' : '') : `value="${esc(v ?? '')}"`;
                return `
                <label class="kv"><span>${esc(s.label || k)}</span>
                  <input data-pset="${esc(p.id)}:${esc(k)}" type="${type}" ${valueAttr} style="max-width:140px"></label>`;
              }).join('')}
            </div>`).join('')}
        </div>
        </section><section data-pane="access"><div class="hint" style="margin:12px 0 8px">
          配对模式保护局域网写入；开放模式面向可信内网/外场直连手机调参。开放模式不提供口令，切勿映射公网。
        </div>
        <div class="mod on">
          <label class="kv"><span>访问权限模式（access_mode）</span>
            <select data-accmode style="max-width:230px">
              <option value="paired" ${accessMode === 'paired' ? 'selected' : ''}>paired · 配对安全模式（默认）</option>
              <option value="open" ${accessMode === 'open' ? 'selected' : ''}>open · 开放全权限（免配对码）</option>
            </select>
          </label>
          <p>切换立即生效并保存到配置：open 模式下局域网无需配对码即可读写参数、发帧、操控任务与天枢全工具；paired 恢复原有安全契约。</p>
        </div>
        <div class="mod on">
          <div class="mh">
            <label class="switch">
              <input type="checkbox" data-protect ${pair && pair.enabled ? 'checked' : ''} ${pair ? '' : 'disabled'}
                aria-label="非回环写保护">
              <span></span>
            </label>
            <b>非回环写保护</b>
            <span class="cost">${pair ? '配对码 ' + esc(pair.code) : esc(pairError || '读取中…')}</span>
          </div>
          <p>远端设备写参数/发帧/切模块时带请求头 X-LinkHub-Code: 配对码。CLI 加 --code。
            本页在局域网设备上打开时，点「填写配对码」后写操作会自动带上。</p>
          <div class="toolbar" style="margin:6px 0 0">
            ${pair ? '<button class="mini" data-copycode>复制配对码</button><button class="mini" data-setcode>修改服务端配对码</button>' :
              `<button class="mini" data-entercode>${getPairCode() ? '更换本设备配对码' : '填写配对码'}</button>`}
          </div>
        </div></section>`;
      selectSection(section);
    };
    function selectSection(id) {
      section = id;
      root.querySelectorAll('[data-pane]').forEach(p => { p.hidden = p.dataset.pane !== id; });
      root.querySelectorAll('[data-section]').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.section === id)));
    }

    // 任何失败都重渲染：开关回到服务端真实状态，不停在用户点击后的错误位置
    const rerender = () => { if (alive) render(); };
    const apply = async (body, msg) => {
      try {
        const d = await ctx.api('/api/modules', { method: 'POST', body });
        if (d.rejected && d.rejected.length) ctx.toast('部分模块未启用：' + d.rejected.join('；'), 'err');
        else ctx.toast(msg);
        await loadModules();
        await loadPlugs();
      } catch (e) { ctx.toast(e.message, 'err'); }
      rerender();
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
        ctx.api(`/api/plugins/${encodeURIComponent(id)}/${on ? 'enable' : 'disable'}`, { method: 'POST' })
          .then(() => ctx.toast(`已${on ? '启用' : '禁用'}插件「${id}」`))
          .catch((e) => ctx.toast(e.message, 'err'))
          .then(loadPlugs).then(rerender);
        return;
      }
      const ps = ev.target.closest('input[data-pset]');
      if (ps) {
        const [pid, key] = ps.dataset.pset.split(':');
        const val = ps.type === 'checkbox' ? ps.checked
          : ps.type === 'number' ? Number(ps.value) : ps.value;
        if (ps.type === 'number' && !Number.isFinite(val)) { ctx.toast('请输入有效数字', 'err'); return; }
        ctx.api('/api/config', { method: 'POST', body: {
          plugins_settings: { [pid]: { [key]: val } } } })
          .then(() => {
            ctx.toast('插件设置已保存');
            (pluginValues[pid] = pluginValues[pid] || {})[key] = val;
          })
          .catch((e) => { ctx.toast(e.message, 'err'); rerender(); });
        return;
      }
      const pr = ev.target.closest('input[data-protect]');
      const am = ev.target.closest('select[data-accmode]');
      if (am) {
        ctx.api('/api/config', { method: 'POST', body: { access_mode: am.value } })
          .then(() => { accessMode = am.value; ctx.toast(am.value === 'open' ? '已切到开放全权限模式（免配对码）' : '已恢复配对安全模式'); })
          .catch((e) => ctx.toast(e.message, 'err'))
          .then(loadPair).then(rerender);
        return;
      }
      if (pr) {
        ctx.api('/api/config', { method: 'POST', body: { write_protect: pr.checked } })
          .then(() => ctx.toast(pr.checked ? '已开启非回环写保护' : '已关闭写保护（局域网可写）'))
          .catch((e) => ctx.toast(e.message, 'err'))
          .then(loadPair).then(rerender);
      }
    });
    root.addEventListener('click', async (ev) => {
      const tab = ev.target.closest('[data-section]');
      if (tab) selectSection(tab.dataset.section);
      const p = ev.target.closest('button[data-prof]');
      if (p) apply({ profile: p.dataset.prof }, `已切换到「${p.dataset.prof}」模式`);
      if (ev.target.closest('button[data-copycode]') && pair) {
        ctx.toast(await copyText(pair.code) ? '配对码已复制' : `配对码：${pair.code}`);
      }
      if (ev.target.closest('button[data-setcode]') && pair) {
        const code = await askPrompt('新配对码（6 位数字，远端设备需重新填写）', '', {okText:'保存'});
        if (!code || !alive) return;
        if (!/^[0-9]{6}$/.test(code)) { ctx.toast('请填写 6 位数字', 'err'); return; }
        try {
          await ctx.api('/api/config', {method:'POST', body:{pairing_code:code}});
          await loadPair(); rerender(); ctx.toast('服务端配对码已更新');
        } catch (e) { ctx.toast(e.message, 'err'); }
      }
      if (ev.target.closest('button[data-entercode]')) openPairDialog();
    });
    // 填码后刷新按钮文字（填写 / 更换）
    window.addEventListener('linkhub:code', rerender);

    render();
    loadPlugs().then(rerender);
    loadPair().then(rerender);
    return () => { alive = false; window.removeEventListener('linkhub:code', rerender); };
  },
};
