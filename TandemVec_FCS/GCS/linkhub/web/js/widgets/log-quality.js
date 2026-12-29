/** @file log-quality.js @module LinkHub/记录
 * @brief 离线核对 ULog 记录质量。 @details 分开报告采样间隔、记录器中断和序号缺口。
 * @frame 各主题按设备时间独立统计 @units Hz、ms、条 */
import { esc } from '../core.js';

const fmt = value => Number.isFinite(value) ? value.toLocaleString('zh-CN', {maximumFractionDigits: 3}) : '—';

function render(data) {
  const {flight, topics, logger, telemetry} = data;
  const errors = topics.reduce((sum,t) => sum + t.backward + t.duplicate + (t.age_invalid || 0), 0);
  const warnings = [];
  if (telemetry && !telemetry.closed) warnings.push('遥测文件未收尾');
  if (telemetry?.dropped) warnings.push(`写盘队列丢弃 ${fmt(telemetry.dropped)} 帧`);
  if (flight?.closed === 0) warnings.push('未收尾，尾部缺失量未知');
  else if (flight?.complete === 0) warnings.push('文件标记为部分记录');
  if (flight?.breaks) warnings.push(`首个序号断点在第 ${fmt(flight.first_break)} 帧`);
  if (flight?.missing) warnings.push(`缺少 ${fmt(flight.missing)} 帧`);
  if (errors) warnings.push(`有 ${fmt(errors)} 项时标异常`);
  if (data.dropout_count) warnings.push(`记录中断 ${fmt(data.dropout_count)} 次，共 ${fmt(data.dropout_ms)} ms`);
  const title = warnings.length ? warnings.join(' · ') : telemetry ? '遥测记录已收尾，写入帧数核对通过' : flight?.complete === 1 ? '文件标记完整，未发现时标和序号异常' : '未发现时标异常，缺少架次完整性声明';
  const metric = (label,value) => `<div class="metric"><small>${label}</small><b>${fmt(value)}</b></div>`;
  return `<p style="color:var(--${warnings.length ? 'warn' : 'cyan'})">${esc(title)}</p>
    <div class="metrics" style="grid-template-columns:repeat(auto-fit,minmax(106px,1fr))">
      ${telemetry ? metric('接收主题',topics.length) + metric('已写帧',telemetry.rows) + metric('写盘丢弃',telemetry.dropped) + metric('重复或回退',errors)
        : flight ? metric('采样帧',flight.rows) + metric('序号断点',flight.breaks) + metric('缺失帧',flight.missing) + metric('记录时长 / s',flight.duration_ms == null ? null : flight.duration_ms/1000)
        : metric('主题实例',topics.length) + metric('中断标记',data.dropout_count) + metric('初始参数',data.params) + metric('参数变更',data.changes)}
    </div>
    ${telemetry ? `<p>地面接收时间 · ${esc(telemetry.protocol)} · 按协议功能码分组</p>` : ''}
    ${flight ? `<p>架次 #${fmt(flight.id)} · ${flight.ports ? 'PWM 输出口 ' + esc(flight.ports) + ' 已逐帧核对' : '未记录原始 PWM'}${flight.closed == null ? ' · 旧文件未存结束帧明细' : ''}</p>` : ''}
    <div class="table-wrap" style="overflow:auto;max-height:42vh">
      <table><thead><tr><th>主题 / 实例</th><th>条数</th><th>Hz</th><th>间隔 P99</th><th>最大间隔</th><th>数据年龄 P99</th><th>重复 / 回退</th></tr></thead>
      <tbody class="mono">${topics.map(t=>`<tr><td>${esc(t.name)} / ${fmt(t.instance)}</td><td>${fmt(t.rows)}</td><td>${fmt(t.hz)}</td><td>${fmt(t.p99_ms)}</td><td>${fmt(t.max_ms)}</td><td>${fmt(t.age_p99_ms)}</td><td>${fmt(t.duplicate)} / ${fmt(t.backward)}</td></tr>`).join('')}</tbody></table>
    </div>
    <p>间隔和数据年龄单位为 ms。P99 表示 99% 的观测值不超过该数值。仅在主题提供采样时标时计算数据年龄。长间隔本身不能证明丢帧，缺失信息显示为 —。</p>
    ${logger.map(t=>`<p>记录器 ${fmt(t.instance)} 的计数峰值 · 写缓冲中断 ${fmt(t.dropouts)}，主题消息缺口 ${fmt(t.message_gaps)}。这两项与中断标记独立统计。</p>`).join('')}
    <p>来源 ${esc(data.system)} ${esc(data.software)} · 仅反映文件和所列主题，不判定飞行安全。</p>`;
}

export async function openLogQuality(ctx, file) {
  const modal = document.createElement('dialog');
  modal.className = 'confirm-dialog';
  modal.style.width = 'min(880px, calc(100% - 24px))';
  modal.setAttribute('aria-label', '日志质量');
  modal.innerHTML = `<form method="dialog" class="confirm-card" style="grid-template-columns:minmax(0,1fr)">
    <div class="toolbar"><h2>日志质量</h2><div class="spacer"></div><button class="ghost">关闭</button></div>
    <p class="mono">${esc(file)}</p>
    <div role="status" style="display:grid;grid-template-columns:minmax(0,1fr);gap:12px">正在检查整份 ULog…</div>
  </form>`;
  const body = modal.querySelector('[role=status]');
  document.body.append(modal);
  modal.onclose = () => modal.remove();
  modal.showModal();
  try {
    const data = await ctx.api('/api/record/inspect', { method:'POST', body:{file} });
    if (modal.open) body.innerHTML = render(data);
  } catch (e) { body.textContent = e.message; }
}
