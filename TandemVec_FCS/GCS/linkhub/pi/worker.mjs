/** @file worker.mjs @module LinkHub/Pi
 * @brief 每次运行启动一个官方 Pi Agent，逐行双向传输事件与受限工具调用。
 * @details 仅接收宿主发来的模型配置和工具定义，不读取用户的 Pi 配置和扩展。
 * @frame N/A @units 时间 ms，使用量 tokens */
import { createInterface } from 'node:readline';
import { Agent } from '@earendil-works/pi-agent-core';
import { deepseekProvider } from '@earendil-works/pi-ai/providers/deepseek';

const adapters = {
  'openai-completions': () => import('@earendil-works/pi-ai/api/openai-completions'),
  'openai-responses': () => import('@earendil-works/pi-ai/api/openai-responses'),
  'anthropic-messages': () => import('@earendil-works/pi-ai/api/anthropic-messages'),
  'google-generative-ai': () => import('@earendil-works/pi-ai/api/google-generative-ai'),
};
const lines = createInterface({ input: process.stdin, crlfDelay: Infinity });
const pending = new Map();
const emit = data => process.stdout.write(JSON.stringify(data) + '\n');
let agent, started = false, cancelled = false, nonce = 0;

function modelFor(cfg) {
  if (cfg.provider === 'deepseek') {
    const known = deepseekProvider().getModels().find(m => m.id === cfg.model);
    if (known) return known;
  }
  const model = {
    id: cfg.model, name: cfg.model, api: cfg.api, provider: cfg.provider,
    baseUrl: cfg.baseUrl, input: ['text'], reasoning: cfg.thinking !== 'off',
    contextWindow: cfg.contextWindow, maxTokens: cfg.maxTokens,
    cost: { input: 0, output: 0, cacheRead: 0, cacheWrite: 0 },
  };
  if (cfg.api === 'openai-completions' && cfg.provider === 'custom') {
    model.compat = { supportsStore: false, supportsDeveloperRole: false,
      supportsStrictMode: false, maxTokensField: 'max_tokens' };
  }
  return model;
}

function requestTool(tool, args, signal) {
  if (cancelled || signal?.aborted) throw new Error('cancelled');
  if (++nonce > 24) throw new Error('tool limit');
  return new Promise((resolve, reject) => {
    const id = String(nonce);
    const cancel = () => { pending.delete(id); reject(new Error('cancelled')); };
    signal?.addEventListener('abort', cancel, {once:true});
    pending.set(id, msg => {
      signal?.removeEventListener('abort', cancel);
      if (msg.error) reject(new Error(msg.error));
      else resolve({content:[{type:'text', text:JSON.stringify(msg.result)}], details:{id}});
    });
    emit({type:'call', id, tool, args});
  });
}

function stop() {
  cancelled = true;
  agent?.abort();
  for (const resolve of pending.values()) resolve({error:'cancelled'});
  pending.clear();
}

// 只返回可公开的文本与计量。模型内部推理、请求头和服务端错误正文不进入事件流。
function failReason(message) {
  const value = String(message ?? '');
  if (/401|403|unauthori[sz]ed|authentication|invalid.*key/i.test(value)) return 'auth';
  if (/429|rate limit/i.test(value)) return 'quota';
  if (/402|insufficient balance/i.test(value)) return 'balance';
  if (/404|model.*not found/i.test(value)) return 'model';
  if (/time.?out|timed out/i.test(value)) return 'timeout';
  if (/fetch failed|connection|ECONN|ENOTFOUND/i.test(value)) return 'network';
  if (/turn limit|tool limit/i.test(value)) return 'limit';
  if (/context length|context window/i.test(value)) return 'context';
  if (/400|bad request/i.test(value)) return 'request';
  return 'provider';
}

async function run(input) {
  const cfg = input.config;
  const model = modelFor(cfg);
  const {streamSimple} = await adapters[cfg.api]();
  const tools = input.tools.map(t => ({...t, label:t.name,
    execute: (_id, args, signal) => requestTool(t.name, args, signal)}));
  const usage = {input:0,output:0,cacheRead:0,cacheWrite:0};
  const history = input.history.map(item => item.role === 'user'
    ? {role:'user', content:item.text, timestamp:item.time}
    : {role:'assistant', content:[{type:'text',text:item.text}], timestamp:item.time,
      provider:model.provider, api:model.api, model:model.id, stopReason:'stop', usage:{...usage, totalTokens:0, cost:{...usage,total:0}}});
  let turns = 0;
  agent = new Agent({
    initialState: {systemPrompt:input.system, model, tools, messages:history, thinkingLevel:cfg.thinking},
    sessionId:input.session, toolExecution:'sequential', maxRetryDelayMs:4000,
    streamFn: (m, context, opts) => {
      if (++turns > 12) throw new Error('turn limit');
      return streamSimple(m,context,{...opts, apiKey:cfg.key || 'local', timeoutMs:90000,
        maxTokens:cfg.maxTokens, maxRetries:0,
        fetch:(url, init) => fetch(url,{...init,redirect:'error'})});
    },
  });
  agent.subscribe(event => {
    if (event.type === 'turn_start') emit({type:'turn'});
    if (event.type === 'message_update') {
      const part = event.assistantMessageEvent;
      if (part.type === 'text_delta') emit({type:'delta',text:part.delta});
      if (part.type === 'thinking_start') emit({type:'working'});
    }
    if (event.type === 'message_end' && event.message.role === 'assistant') {
      for (const field of Object.keys(usage)) usage[field] += event.message.usage?.[field] || 0;
      emit({type:'usage',usage, turns});
    }
  });
  emit({type:'ready'});
  if (cancelled) return 'cancelled';
  await agent.prompt(input.prompt);
  const last = agent.state.messages.at(-1);
  if (cancelled || last?.stopReason === 'aborted') return 'cancelled';
  if (agent.state.errorMessage || last?.stopReason === 'error') return failReason(agent.state.errorMessage);
  if (last?.stopReason === 'length') return 'truncated';
  if (last?.role !== 'assistant' || !last.content.some(c=>c.type === 'text' && c.text.trim())) return 'empty';
  return 'ok';
}

function finish(code) {
  lines.close();
  process.stdout.write(JSON.stringify({type:'done', code})+'\n', () => process.exit(0));
}
lines.on('line', line => {
  let data;
  try { data = JSON.parse(line); } catch { stop(); return; }
  if (data.type === 'run' && !started) {
    started = true;
    run(data).then(finish, e => finish(cancelled ? 'cancelled' : failReason(e.message)));
  } else if (data.type === 'reply') {
    pending.get(data.id)?.(data);
    pending.delete(data.id);
  } else if (data.type === 'cancel') stop();
  else if (agent && ['steer','followUp'].includes(data.type)) {
    agent[data.type]({role:'user', content:data.text, timestamp:Date.now()});
  }
});
lines.on('close', () => { if (!cancelled) stop(); });
