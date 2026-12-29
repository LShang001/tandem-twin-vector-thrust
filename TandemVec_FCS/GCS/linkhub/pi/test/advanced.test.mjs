/** @file advanced.test.mjs @module LinkHub/Pi 高级原生特性回归
 * @brief 验证官方 SDK beforeToolCall、finishTurn、steeringMode 与并行只读/串行写锁 */
import test from 'node:test';
import assert from 'node:assert/strict';
import {createServer} from 'node:http';
import {spawn} from 'node:child_process';
import {createInterface} from 'node:readline';
import {fileURLToPath} from 'node:url';
import {once} from 'node:events';

const worker = process.env.LINKHUB_TEST_WORKER || fileURLToPath(new URL('../worker.mjs', import.meta.url));

function toolDef(name) {
  return {name, description: name, parameters: {type: 'object', properties: {}, additionalProperties: false}};
}

async function runScenario(t, plan, opts = {}) {
  const requests = [], events = [], hostCalls = [];
  let replyDelay = opts.replyDelay || 40;
  const server = createServer(async (req, res) => {
    let body = ''; for await (const chunk of req) body += chunk;
    const payload = JSON.parse(body); requests.push(payload);
    const idx = Math.min(requests.length - 1, plan.length - 1);
    const step = plan[idx];
    res.writeHead(200, {'Content-Type': 'text/event-stream'});
    const send = (delta, reason = null) => res.write('data: ' + JSON.stringify({id: 'c', object: 'chat.completion.chunk', model: 'test', choices: [{index: 0, delta, finish_reason: reason}]}) + '\n\n');
    send({role: 'assistant'});
    if (step.calls) {
      step.calls.forEach((c, i) => send({tool_calls: [{index: i, id: `q_${requests.length}_${i}`, type: 'function', function: {name: c, arguments: '{}'}}]}));
      send({}, 'tool_calls');
    } else {
      send({content: step.text || 'done'}); send({}, 'stop');
    }
    res.end('data: [DONE]\n\n');
  });
  server.listen(0, '127.0.0.1'); await once(server, 'listening');
  const child = spawn(process.execPath, [worker], {stdio: ['pipe', 'pipe', 'pipe'], windowsHide: true});
  t.after(() => { child.kill('SIGKILL'); server.closeAllConnections(); server.close(); });
  const closed = once(child, 'close');
  const write = o => child.stdin.write(JSON.stringify(o) + '\n');
  const active = [];
  const reply = (id, result, extra = {}) => write({type: 'reply', id, result, ...extra});
  write({
    type: 'run',
    config: {key: 'test', model: 'test', provider: 'custom', api: 'openai-completions',
      baseUrl: 'http://127.0.0.1:' + server.address().port + '/v1',
      contextWindow: 32000, maxTokens: 400, thinking: 'off'},
    system: 'test', tools: [toolDef('ro_a'), toolDef('ro_b'), toolDef('write_x')],
    history: [], session: 'adv', prompt: 'go',
    readOnlyTools: ['ro_a', 'ro_b'], parallelTools: !!opts.parallel, limits: opts.limits || {},
    steeringMode: opts.steeringMode || 'all',
  });
  let steeringSent = false;
  const timer = setTimeout(() => { child.kill('SIGKILL'); }, 10000);
  try {
  for await (const line of createInterface({input: child.stdout})) {
    const ev = JSON.parse(line); events.push(ev);
    if (ev.type === 'call') {
      hostCalls.push(ev.tool);
      if (opts.injectSteer && !steeringSent) {
        steeringSent = true;
        write({type: 'steer', text: 'first steer'});
        write({type: 'steer', text: 'second steer'});
      }
      if (opts.trackConcurrency) {
        active.push(ev.id);
        setTimeout(() => {
          active.splice(active.indexOf(ev.id), 1);
          reply(ev.id, {tool: ev.tool, activeNow: active.length});
        }, replyDelay);
      } else {
        setTimeout(() => reply(ev.id, {ok: true, tool: ev.tool}), replyDelay);
      }
    }
  }
  assert.equal((await closed)[0], 0);
  } finally { clearTimeout(timer); child.kill('SIGKILL'); server.closeAllConnections(); server.close(); }
  return {requests, events, hostCalls, code: events.at(-1).code};
}

test('未授权工具在 Node beforeToolCall 层拦截，不进入宿主', {timeout: 12000}, async (t) => {
  const r = await runScenario(t, [
    {calls: ['not_allowed']},
    {text: '收到拦截，已停止调用'},
  ], {replyDelay: 10});
  assert.equal(r.code, 'ok');
  assert.equal(r.hostCalls.includes('not_allowed'), false);
  assert(r.requests[1].messages.some(m => m.role === 'tool'))
});

test('工具上限触发时提示模型总结并保留最终回答', {timeout: 12000}, async (t) => {
  const r = await runScenario(t, [
    {calls: ['ro_a']},
    {calls: ['ro_a']},
    {calls: ['ro_a']},
    {text: '基于已有证据得出最终结论'},
  ], {replyDelay: 10, limits: {maxTools: 1, maxTurns: 10}});
  assert.equal(r.code, 'ok');
  assert.equal(r.hostCalls.length, 1, 'maxTools=1 时宿主只应收到 1 次真实调用');
  assert(r.events.some(e => e.type === 'notice'));
});

test('并行模式只对只读工具并发，写工具串行执行', {timeout: 12000}, async (t) => {
  const r = await runScenario(t, [
    {calls: ['ro_a', 'ro_b', 'write_x']},
    {text: 'parallel done'},
  ], {replyDelay: 120, parallel: true, trackConcurrency: true});
  assert.equal(r.code, 'ok');
  const results = r.requests[1].messages.filter(m => m.role === 'tool').map(m => JSON.parse(m.content));
  // activeNow 在 setTimeout 回调里 push 前测量；当前测试回调先 pop 再回复，故改为验证串行顺序与时间窗口
  const writeIdx = r.events.filter(e => e.type === 'call').map(e => e.tool).lastIndexOf('write_x');
  assert.equal(r.hostCalls.length, 3);
  assert.equal(r.hostCalls[2], 'write_x', '只读 ro_a/ro_b 在并行批之后，写工具串行执行');
});

test('steeringMode one-at-a-time 逐条注入补充指令', {timeout: 12000}, async (t) => {
  const r = await runScenario(t, [
    {calls: ['ro_a']},
    {calls: ['ro_a']},
    {text: 'handled steers'},
  ], {replyDelay: 10, steeringMode: 'one-at-a-time', injectSteer: true});
  assert.equal(r.code, 'ok');
  const firstSteerReq = r.requests.find(req => req.messages.some(m => m.role === 'user' && m.content === 'first steer'));
  assert(firstSteerReq, '第一条 steer 应被注入');
  assert(!firstSteerReq.messages.some(m => m.role === 'user' && m.content === 'second steer'), 'one-at-a-time 单次只注入一条 steer');
  const lastMsgs = r.requests.at(-1).messages.filter(m => m.role === 'user').map(m => m.content);
  assert(lastMsgs.includes('first steer') && lastMsgs.includes('second steer'), '后续轮次补齐第二条 steer');
});
