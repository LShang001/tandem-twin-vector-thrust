/** @file providers.js @module LinkHub/天枢 模型设置
 * @brief 使用供应商模板或自定义接口。 @details 密钥只写，不在配置查询或浏览器存储中保留。
 * @frame N/A @units tokens */
import { api, askConfirm, esc, toast } from '../core.js';

const post = (op, body) => api('/api/agent/providers/'+op,{method:'POST',body});
const labels = {'openai-completions':'OpenAI 兼容 · Chat Completions','openai-responses':'OpenAI Responses',
  'anthropic-messages':'Anthropic Messages','google-generative-ai':'Google Gemini'};
const level = {off:'关闭',low:'低',medium:'中',high:'高',max:'最高'};
const options = items => items.map(([v,t])=>`<option value="${esc(v)}">${esc(t)}</option>`).join('');

export function providerDialog(data, updated) {
  const dialog=document.createElement('dialog');
  dialog.className='confirm-dialog pi-modal';dialog.setAttribute('aria-label','供应商与模型');
  dialog.innerHTML=`<form class="pi-form">
    <div class="pi-head"><h2>供应商与模型</h2><button type="button" data-close class="ghost">关闭</button></div>
    <label>配置<select name="id">${options(data.profiles.map(p=>[p.id,p.name+' · '+p.model]))}<option value="">＋ 添加新配置</option></select></label>
    <div class="pi-pair"><label>供应商模板<select name="provider">${options(data.presets.map(p=>[p.provider,p.name]))}</select></label>
      <label>显示名称<input name="label" maxlength="48" required></label></div>
    <label>接口协议<select name="api">${options(data.apis.map(k=>[k,labels[k]||k]))}</select></label>
    <label>API 基址<input name="url" type="url" placeholder="https://example.com/v1" required></label>
    <label>凭据<select name="auth"></select></label>
    <div data-key hidden><label>API 密钥<input type="password" name="key" autocomplete="new-password" placeholder="仅发送至本机服务"></label>
      <label class="pi-check"><input name="remember" type="checkbox"> 使用 Windows 当前账户加密保存</label></div>
    <label>模型 ID<div class="pi-inline"><input name="model" placeholder="手填或选择模型" list="pi-model-list" required>
      <datalist id="pi-model-list"></datalist><button type="button" data-models>获取模型</button></div></label>
    <div data-list class="pi-action-row"></div>
    <div class="pi-pair"><label>思考级别<select name="thinking">${options(data.thinking.map(k=>[k,level[k]]))}</select></label>
      <label>输出上限<input name="tokens" type="number" min="128" max="65536" required></label></div>
    <label>上下文窗口<input type="number" name="context" min="4096" max="2000000" required></label>
    <div class="pi-pair">
      <label>补充消息注入方式<select name="steeringMode"><option value="all">合并注入（all）</option><option value="one-at-a-time">逐条注入（one-at-a-time）</option></select></label>
      <label class="pi-check" style="align-self:end"><input name="vision" type="checkbox"> 支持图像输入（仅视觉模型勾选）</label>
    </div>
    <p class="pi-note" role="status"></p>
    <div class="pi-action-row"><button type="button" class="ghost" data-delete>删除配置</button><span class="spacer"></span>
      <button class="primary" type="submit">保存并使用</button></div></form>`;
  const q=s=>dialog.querySelector(s),form=q('form'),f=k=>form.elements.namedItem(k),tip=q('[role=status]');
  const preset=()=>data.presets.find(p=>p.provider===f('provider').value);
  const current=()=>data.profiles.find(p=>p.id===f('id').value);
  function authFields() {
    const p=preset(),c=current(),same=c&&c.provider===p.provider&&c.baseUrl===f('url').value&&c.api===f('api').value;
    const choices=[];
    if(same&&c.ready)choices.push(['keep','沿用已配置的凭据 · '+c.auth]);
    if(p.env)choices.push(['env','环境变量 · '+p.env]);
    if(p.provider==='local'||p.provider==='custom')choices.push(['none','无密钥 · 仅限回环地址']);
    choices.push(['key','输入密钥']);
    f('auth').innerHTML=options(choices);
    if(p.provider==='custom'&&!same)f('auth').value='key';
    q('[data-models]').disabled=!same;
    q('[data-list]').replaceChildren();q('datalist').replaceChildren();
    f('key').value='';f('remember').checked=false;
    showKey();
    tip.textContent=same?'获取模型只查询此配置的服务。切换供应商后请新建会话。':'请先填写模型 ID 并保存。自定义基址不含 /chat/completions。';
  }
  function showKey(){
    q('[data-key]').hidden=f('auth').value!=='key';f('key').required=!q('[data-key]').hidden;
    f('remember').parentElement.hidden=!data.canSaveKey;
  }
  function load(change=false) {
    const c=change?null:current();
    if (!change) f('provider').value=c?.provider||'custom';
    const p=preset();
    f('label').value=c?.name||p.name; f('url').value=c?.baseUrl??p.baseUrl;
    f('api').value=c?.api||p.api;f('model').value=c?.model||p.model;
    f('context').value=c?.contextWindow||65536;f('tokens').value=c?.maxTokens||4096;
    f('thinking').value=c?.thinking||'off';
    f('steeringMode').value=c?.steeringMode||'all';
    f('vision').checked=c?.vision===true;
    f('url').readOnly=!['custom','local'].includes(p.provider);
    f('api').disabled=f('url').readOnly;
    q('[data-delete]').disabled=!current()||data.profiles.length===1;
    authFields();
  }
  f('id').value=data.active;load();
  f('id').onchange=()=>load();f('provider').onchange=()=>load(true);
  f('url').onchange=authFields;f('api').onchange=authFields;f('auth').onchange=showKey;
  q('[data-close]').onclick=()=>dialog.close();
  q('[data-models]').onclick=async () => {
    const id=current()?.id;if(!id)return;
    tip.textContent='正在读取模型目录…';
    try {
      const {models}=await post('models',{id});
      if (id!==current()?.id)return;
      q('datalist').innerHTML=options(models.map(m=>[m,m]));
      q('[data-list]').replaceChildren();
      for(const m of models.slice(0,12)){
        const b=document.createElement('button');b.type='button';b.className='mini';b.textContent=m;
        b.onclick=()=>{f('model').value=m;};q('[data-list]').append(b);
      }
      tip.textContent=`可用模型 ${models.length} 个。可在模型框中筛选或直接输入。`;
    }catch(e){tip.textContent=e.message;}
  };
  q('[data-delete]').onclick=async()=>{
    if(!current()||!await askConfirm('删除此模型配置及其凭据？历史会话保留。',{okText:'删除',danger:true}))return;
    try {const res=await post('delete',{id:current().id});dialog.close();updated(res);}
    catch(e){tip.textContent=e.message;}
  };
  form.onsubmit=async e=>{
    e.preventDefault();const body={id:f('id').value,provider:f('provider').value,name:f('label').value,
      baseUrl:f('url').value.trim(),api:f('api').value,model:f('model').value.trim(),auth:f('auth').value,
      maxTokens:Number(f('tokens').value),contextWindow:Number(f('context').value),thinking:f('thinking').value,
      steeringMode:f('steeringMode').value,vision:f('vision').checked};
    if(body.auth==='key'){body.key=f('key').value.trim();body.remember=f('remember').checked;}
    try {const res=await post('save',body);dialog.close();updated(res);toast('已保存模型配置');}
    catch(err){tip.textContent=err.message;}
    finally{f('key').value='';}
  };
  document.body.append(dialog);dialog.onclose=()=>{f('key').value='';dialog.remove();};dialog.showModal();
  return dialog;
}
