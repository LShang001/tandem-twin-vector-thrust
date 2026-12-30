/** @file pilot-import.mjs @module LinkHub/HIL 回放工作线程
 * @brief 逐块检查本地或训练目录的原始 CSV，仅把有界的三维显示序列交回页面。
 * @frame 见 MOD-002 §0 @units B、s @ref VER-014 */
import {trainingReader} from './pilot.mjs';

const limit=512*1024*1024;
async function openStream(file){
  if(file instanceof File){
    if(file.size>limit)throw Error('训练记录已超过 512 MiB');
    return file.stream();
  }
  if(typeof file!=='string'||!/^pilot-\d{8}-\d{6}-[a-f0-9]{16}\.csv$/.test(file))throw Error('无效的训练文件名');
  const response=await fetch('/download/'+encodeURIComponent(file),{cache:'no-store',redirect:'error'});
  if(!response.ok||!response.body)throw Error('未找到训练记录');
  if(Number(response.headers.get('content-length'))>limit)throw Error('训练记录已超过 512 MiB');
  return response.body;
}

self.onmessage=async({data})=>{
  try{
    const stream=(await openStream(data)).getReader();
    const decode=new TextDecoder('utf-8',{fatal:true});
    let total=0, rest='', parser=null;
    function line(s){
      if(s.length>16384)throw Error('训练记录单行过长');
      if(!parser)parser=trainingReader(s);
      else parser.read(s);
    }
    while(true){
      const {value,done}=await stream.read();
      total+=value?.length||0;
      if(total>limit)throw Error('训练记录已超过 512 MiB');
      const rows=(rest+decode.decode(value,{stream:!done})).split(/\r?\n/);
      rest=rows.pop();
      for(const row of rows)line(row);
      if(rest.length>16384)throw Error('训练记录单行过长');
      if(done)break;
    }
    if(rest)line(rest);
    if(!parser)throw Error('训练记录为空');
    self.postMessage(parser.finish());
  }catch(error){self.postMessage({error:error.message});}
};
