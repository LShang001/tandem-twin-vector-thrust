/** @file widgets/calib.js @module LinkHub/配置
 * @brief 显示磁标定向导。 @details 按步骤展示采集进度和回传结果。
 * @frame 沿用设备定义 @units 随字段 */
import { esc, put } from '../core.js';

export default {
  id: 'calib', name: '磁标定向导', group: '配置', need: 'calib', w: 6, h: 3,
  mount(el, ctx) {
    el.innerHTML = `
      <div class="toolbar">
        <button class="primary" data-act="load">载入步骤</button>
        <button class="ghost" data-act="reset">清空本轮</button>
        <span class="hint" data-k="st"></span>
      </div>
      <div class="calib-steps" data-k="steps"></div>
      <div class="calib-res" data-k="res"></div>`;
    const q = (k) => el.querySelector(`[data-k=${k}]`);
    const st = q('st');
    let steps = [];
    let alive = true;
    let polling = false;
    let followUp = null;     // 执行某一步后的延迟读取，卸载时要清掉

    const load = async () => {
      st.textContent = '读取步骤…';
      try {
        const d = await ctx.api('/api/calib/wizard');
        if (!alive) return;
        steps = d.steps || [];
        q('steps').innerHTML = steps.map((s, i) => `
          <div class="calib-step" data-id="${esc(s.id)}">
            <span class="n">${i + 1}</span>
            <div><b>${esc(s.title || s.id)}</b>
              <small>${esc(s.desc || s.cmd || '')}</small></div>
            <button class="mini" data-run="${esc(s.id)}">执行</button>
          </div>`).join('');
        st.textContent = `共 ${steps.length} 步`;
      } catch (e) { if (alive) st.textContent = e.message; }
    };

    const showState = async () => {
      if (!alive || polling) return;
      polling = true;
      try {
        const d = await ctx.api('/api/calib/state');
        if (!alive) return;
        const a = d.assess || {};
        const data = d.data || {};
        const keys = Object.keys(data);
        if (!keys.length) { put(q('res'), '<div class="hint">还没有采集数据</div>'); return; }
        let html = '<div class="metrics" style="grid-template-columns:repeat(3,minmax(0,1fr))">';
        const pick = ['samples', 'hard_iron', 'scale', 'residual_rms', 'coverage',
          'field_ut', 'dip_deg'];
        pick.forEach((k) => {
          if (data[k] === undefined) return;
          const v = data[k];
          html += `<div class="metric"><small>${esc(k)}</small><b>${
            typeof v === 'number' ? v.toFixed(3) : esc(String(v))}</b></div>`;
        });
        html += '</div>';
        if (a.ok !== undefined || a.level) {
          const cls = a.ok ? 'ok' : (a.level === 'bad' ? 'bad' : 'warn');
          html += `<div class="alert ${cls}" style="margin-top:8px">
            <b>${a.ok ? '标定合格' : '标定未达标'}</b>
            <span>${esc(a.reason || a.note || '')}</span></div>`;
        }
        // 内容不变不重写 DOM，2.5 s 的轮询不打断框选复制
        put(q('res'), html);
      } catch (e) { /* 状态读取失败不阻塞向导 */ }
      finally { polling = false; }
    };

    el.addEventListener('click', async (ev) => {
      const run = ev.target.closest('[data-run]');
      if (run) {
        st.textContent = '执行中（固件采集中）…';
        try {
          await ctx.api('/api/calib/step', { method: 'POST', body: { id: run.dataset.run } });
          clearTimeout(followUp);
          followUp = setTimeout(showState, 1500);
          st.textContent = '已发送，请按提示转动机体';
        } catch (e) { st.textContent = e.message; }
        return;
      }
      const b = ev.target.closest('button[data-act]');
      if (!b) return;
      if (b.dataset.act === 'load') await load();
      else {
        try {
          await ctx.api('/api/calib/reset', { method: 'POST' });
          put(q('res'), '<div class="hint">已清空</div>');
        } catch (e) { st.textContent = e.message; }
      }
    });

    load();
    const timer = setInterval(showState, 2500);
    return () => { alive = false; clearInterval(timer); clearTimeout(followUp); };
  },
};
