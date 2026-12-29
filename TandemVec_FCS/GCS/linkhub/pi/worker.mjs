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

const MAX_TOOLS_DEFAULT = 40;
const MAX_TURNS_DEFAULT = 20;
const maxTools = () => Number.isFinite(+globalThis.__maxTools) ? +globalThis.__maxTools : MAX_TOOLS_DEFAULT;
const maxTurns = () => Number.isFinite(+globalThis.__maxTurns) ? +globalThis.__maxTurns : MAX_TURNS_DEFAULT;
// 宿主只读工具白名单：并行模式下，写操作或外部状态变更工具仍强制串行加锁
let readOnlyTools = new Set();
let writeChain = Promise.resolve();

function requestTool(tool, args, signal, timeoutMs = 180000) {
  if (cancelled || signal?.aborted) throw new Error('cancelled');
  if (nonce >= maxTools()) {
    limitsReached = true;
    return Promise.resolve({
      content: [{type: 'text', text: '已达到本次任务的本地工具调用上限。请不要再调用工具，直接基于已有证据总结结论与限制。'}],
      details: {limitReached: true},
    });
  }
  const id = String(++nonce);
  return new Promise((resolve, reject) => {
    const cancel = () => { pending.delete(id); reject(new Error('cancelled')); };
    const timer = setTimeout(() => {
      if (pending.has(id)) { pending.delete(id); reject(new Error('工具等待宿主回执超时')); }
    }, timeoutMs);
    signal?.addEventListener('abort', cancel, {once: true});
    pending.set(id, msg => {
      clearTimeout(timer);
      signal?.removeEventListener('abort', cancel);
      if (msg.error) reject(new Error(String(msg.error).slice(0, 400)));
      else resolve({
        content: [{type: 'text', text: JSON.stringify(msg.result)}],
        details: {id, openWidget: msg.openWidget || null},
      });
    });
    emit({type: 'call', id, tool, args});
  });
}

function stop() {
  cancelled = true;
  agent?.abort();
  agent?.clearAllQueues?.();
  for (const resolve of pending.values()) resolve({error: 'cancelled'});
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
  if (/context length|context window|maximum context/i.test(value)) return 'context';
  if (/400|bad request|invalid_request/i.test(value)) return 'request';
  return 'provider';
}

async function run(input) {
  const cfg = input.config;
  globalThis.__maxTools = input.limits?.maxTools || MAX_TOOLS_DEFAULT;
  globalThis.__maxTurns = input.limits?.maxTurns || MAX_TURNS_DEFAULT;
  readOnlyTools = new Set(input.readOnlyTools || []);
  const model = modelFor(cfg);
  // 模型是否支持视觉由宿主显式声明；未声明时即使工具意外带图像也一律剥离
  model.input = cfg.vision === true ? ['text', 'image'] : ['text'];
  const {streamSimple} = await adapters[cfg.api]();
  const allowedNames = new Set(input.tools.map(t => t.name));
  const toolMap = Object.fromEntries(input.tools.map(t => [t.name, t]));
  const runTool = (name, args, signal) => {
    // 并行模式下非只读工具必须串行执行，避免多个写请求交叉确认与交叉读回
    if (input.parallelTools && !readOnlyTools.has(name)) {
      const chained = writeChain.then(() => requestTool(name, args, signal));
      writeChain = chained.catch(() => {});
      return chained;
    }
    return requestTool(name, args, signal);
  };
  const tools = input.tools.map(t => ({...t, label: t.name,
    execute: (_id, args, signal) => runTool(t.name, args, signal)}));
  const usage = {input: 0, output: 0, cacheRead: 0, cacheWrite: 0};
  const history = input.history.map(item => item.role === 'user'
    ? {role: 'user', content: item.text, timestamp: item.time}
    : {role: 'assistant', content: [{type: 'text', text: item.text}], timestamp: item.time,
      provider: model.provider, api: model.api, model: model.id, stopReason: 'stop',
      usage: {...usage, totalTokens: 0, cost: {...usage, total: 0}}});
  let turns = 0;
  let limitReached = false;
  let limitTurns = 0;
  const thinkingBudgets = cfg.thinkingBudgets && typeof cfg.thinkingBudgets === 'object'
    ? {low: Number(cfg.thinkingBudgets.low) || undefined,
       medium: Number(cfg.thinkingBudgets.medium) || undefined,
       high: Number(cfg.thinkingBudgets.high) || undefined}
    : undefined;
  agent = new Agent({
    initialState: {systemPrompt: input.system, model, tools, messages: history, thinkingLevel: cfg.thinking},
    sessionId: input.session,
    toolExecution: input.parallelTools ? 'parallel' : 'sequential',
    steeringMode: input.steeringMode === 'one-at-a-time' ? 'one-at-a-time' : 'all',
    followUpMode: 'all',
    maxRetryDelayMs: 4000,
    // 独立工作进程内的第一层工具门禁：不依赖 Python 端是否拦截
    beforeToolCall: async ({toolCall}) => {
      if (cancelled) return {block: true, reason: '任务已取消', terminate: true};
      const name = toolCall?.name;
      if (!allowedNames.has(name) || !toolMap[name]) {
        return {block: true, reason: '宿主未授权的工具，拒绝执行'};
      }
      if (nonce >= maxTools() || turns > maxTurns()) {
        limitReached = true;
        return {block: true, reason: '已达到本轮工具/轮数上限，请勿继续调用工具，立即基于已收集的证据给出最终回答。'};
      }
      return undefined;
    },
    finishTurn: async (turn) => {
      const hasToolCalls = (turn.message?.content || []).some(c => c.type === 'toolCall');
      const hasText = (turn.message?.content || []).some(c => c.type === 'text' && c.text?.trim());
      if (limitReached && hasToolCalls && !hasText) {
        limitTurns += 1;
        // 给模型 2 次把工具调用意图转为文本总结的机会；仍空转调工具则强制收束
        if (limitTurns > 2) return {action: 'end'};
      } else if (hasText) {
        limitTurns = 0;
      }
      return undefined;
    },
    streamFn: (m, context, opts) => streamSimple(m, context, {...opts, apiKey: cfg.key || 'local', timeoutMs: 90000,
      maxTokens: cfg.maxTokens, maxRetries: 0,
      ...(thinkingBudgets ? {thinkingBudgets} : {}),
      fetch: (url, init) => fetch(url, {...init, redirect: 'error'})}),
  });
  agent.subscribe(event => {
    if (event.type === 'turn_start') emit({type: 'turn'});
    if (event.type === 'message_update') {
      const part = event.assistantMessageEvent;
      if (part?.type === 'text_delta') emit({type: 'delta', text: part.delta});
      if (part?.type === 'thinking_start') emit({type: 'working'});
    }
    if (event.type === 'message_end' && event.message?.role === 'assistant') {
      for (const field of Object.keys(usage)) usage[field] += event.message.usage?.[field] || 0;
      emit({type: 'usage', usage, turns});
    }
  });
  emit({type: 'ready'});
  if (cancelled) return 'cancelled';
  await agent.prompt(input.prompt);
  const last = agent.state.messages.at(-1);
  if (cancelled || last?.stopReason === 'aborted') return 'cancelled';
  if (limitReached && last?.role === 'assistant') {
    const texts = last.content.filter(c => c.type === 'text' && c.text?.trim());
    if (texts.length) {
      emit({type: 'notice', text: '已达本轮工具/对话上限，已基于收集到的证据总结。'});
      return 'ok';
    }
    // 若模型拒绝用文本总结（只输出工具调用导致被强制结束），汇总已有工具证据条数返回，不判整轮失败
    const toolCount = agent.state.messages.filter(m => m.role === 'toolResult').length;
    emit({type: 'delta', text: '已达到本轮工具调用上限，已收集 ' + toolCount + ' 份工具证据。请查看上方工具卡片详情，或新建会话继续分析。'});
    return 'ok';
  }
  if (agent.state.errorMessage || last?.stopReason === 'error') return failReason(agent.state.errorMessage);
  if (last?.stopReason === 'length') return 'truncated';
  if (last?.role !== 'assistant' || !last.content.some(c => c.type === 'text' && c.text.trim())) return 'empty';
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
  } else if (agent && data.type === 'mode') {
    if (data.steeringMode) agent.steeringMode = data.steeringMode === 'one-at-a-time' ? 'one-at-a-time' : 'all';
  }
});
lines.on('close', () => { if (!cancelled) stop(); });
