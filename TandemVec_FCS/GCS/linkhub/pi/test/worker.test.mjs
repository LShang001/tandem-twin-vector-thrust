/** @file worker.test.mjs @module LinkHub/Pi 回归
 * @brief 本地流式模型验证真实 SDK 的工具循环、增量、取消与脱敏。
 * @details 只启动回环 HTTP 和独立工作进程，不请求外部服务。
 * @frame N/A @units 时间 ms */
import test from 'node:test';
import assert from 'node:assert/strict';
import {createServer} from 'node:http';
import {spawn} from 'node:child_process';
import {createInterface} from 'node:readline';
import {fileURLToPath} from 'node:url';
import {once} from 'node:events';

const worker = process.env.LINKHUB_TEST_WORKER || fileURLToPath(new URL('../worker.mjs',import.meta.url));
const key = 'synthetic-only-key';
const tool = {name:'probe',description:'Read sample',parameters:{type:'object',properties:{},additionalProperties:false}};
async function exercise(t, mode) {
  const requests = [], events = [];
  const server = createServer(async (req,res) => {
    assert.equal(req.headers.authorization,'Bearer '+key);
    assert.equal(req.url,'/v1/chat/completions');
    let body=''; for await (const chunk of req) body+=chunk;
    const request = JSON.parse(body); requests.push(request);
    if (mode === 'error') {res.writeHead(401); res.end(JSON.stringify({error:{message:key}}));return;}
    res.writeHead(200,{'Content-Type':'text/event-stream'});
    const send=(delta,reason=null)=>res.write('data: '+JSON.stringify({id:'c',object:'chat.completion.chunk',model:'test',choices:[{index:0,delta,finish_reason:reason}]})+'\n\n');
    send({role:'assistant'});
    if (requests.length===1 && mode !== 'cancel') {
      send({tool_calls:[{index:0,id:'call_1',type:'function',function:{name:'probe',arguments:'{}'}}]});
      send({},'tool_calls');
    } else {
      send({content:'第一段'});
      if(mode==='cancel')return;
      send({content:'第二段'});send({},'stop');
    }
    res.end('data: [DONE]\n\n');
  });
  server.listen(0,'127.0.0.1'); await once(server,'listening');
  const child = spawn(process.execPath,[worker],{stdio:['pipe','pipe','pipe'],windowsHide:true});
  t.after(()=>{child.kill();server.closeAllConnections();server.close();});
  const closed=once(child,'close');
  const write=o=>child.stdin.write(JSON.stringify(o)+'\n');
  write({type:'run',config:{key,model:'test',provider:'custom',api:'openai-completions',
    baseUrl:'http://127.0.0.1:'+server.address().port+'/v1',contextWindow:32000,maxTokens:400,thinking:'off'},
    system:'synthetic only',tools:[tool],history:[{role:'user',text:'prior',time:1},{role:'assistant',text:'previous',time:2}],session:'local',prompt:'sample'});
  for await (const line of createInterface({input:child.stdout})) {
    assert(!line.includes(key));
    const event=JSON.parse(line);events.push(event);
    if(event.type==='call') {
      assert.equal(event.tool,'probe');
      if (mode==='queue') {write({type:'steer',text:'steering'});write({type:'followUp',text:'queued'});}
      write({type:'reply',id:event.id,result:{sample:726}});
    }
    if(mode==='cancel' && event.type==='delta')write({type:'cancel'});
  }
  assert.equal((await closed)[0],0);
  assert.equal(events.at(-1)?.type,'done');
  return {requests,events,code:events.at(-1).code};
}

test('Pi 将工具回执和历史交给模型，依次处理补充指令、追问', {timeout:14000}, async t=>{
  const {requests,events,code}=await exercise(t,'queue');
  assert.equal(code,'ok');assert.equal(requests.length,3);
  assert(requests[0].messages.some(m=>m.content==='previous'));
  assert.equal(requests[0].tools[0].function.name,'probe');
  assert(requests[1].messages.some(m=>m.role==='tool' && m.content.includes('726')));
  assert.equal(requests[1].messages.at(-1).content,'steering');
  assert.equal(requests[2].messages.at(-1).content,'queued');
  assert.equal(events.filter(x=>x.type==='delta').map(x=>x.text).join(''),'第一段第二段第一段第二段');
});
test('取消正在生成的响应', {timeout:12000}, async t=>assert.equal((await exercise(t,'cancel')).code,'cancelled'));
test('供应商的错误正文与密钥不回显', {timeout:12000}, async t=>assert.equal((await exercise(t,'error')).code,'auth'));
