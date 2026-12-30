/** @file access.mjs @module LinkHub/孪生与网关
 * @brief 局域网配对使用请求头传输。新窗口单独确认，避免把配对码放进 URL。
 * @frame N/A @units N/A */
const key='linkhub.code';
const operator=Array.from(crypto.getRandomValues(new Uint8Array(16)),b=>b.toString(16).padStart(2,'0')).join('');
export function headers(){
  const code=sessionStorage.getItem(key);
  return {'X-LinkHub-Operator':operator,...(code ? {'X-LinkHub-Code':code} : {})};
}
export async function gateFetch(path, options={}){
  const send=()=>fetch(path,{...options,headers:{...options.headers,...headers()}});
  const res=await send();
  if(res.status!==403 || !(await res.clone().json().catch(()=>({}))).need_code) return res;
  const dialog=document.getElementById('twinPair');
  if(!dialog || dialog.open)return res;
  const input=dialog.querySelector('input');
  input.value='';dialog.returnValue='';dialog.showModal();input.focus();
  await new Promise(resolve=>dialog.addEventListener('close',resolve,{once:true}));
  if(dialog.returnValue!=='ok'||!input.value.trim())return res;
  sessionStorage.setItem(key,input.value.trim());input.value='';
  return send();
}

// 原生 EventSource 不能附加配对头，改用流式读取并保留 Last-Event-ID 断线续读。
export function monitorStream(path,onRows,onError){
  const controller=new AbortController();let cursor='',timer;
  async function connect(){
    try{
      const res=await fetch(path,{headers:{...headers(),'Last-Event-ID':cursor},cache:'no-store',signal:controller.signal});
      if(!res.ok)throw Error('监控流不可用');
      const reader=res.body.getReader(),decoder=new TextDecoder();let buffer='';
      while(!controller.signal.aborted){
        const {done,value}=await reader.read();if(done)break;
        buffer+=decoder.decode(value,{stream:true});
        let end;
        while((end=buffer.indexOf('\n\n'))>=0){
          const event=buffer.slice(0,end);buffer=buffer.slice(end+2);
          const id=event.match(/^id: (\d+)$/m),data=event.match(/^data: (.+)$/m);
          if(data){onRows({data:data[1]});if(id)cursor=id[1];}
        }
      }
    }catch{if(!controller.signal.aborted)onError();}
    if(!controller.signal.aborted)timer=setTimeout(connect,1000);
  }
  connect();return {close(){clearTimeout(timer);controller.abort();}};
}
