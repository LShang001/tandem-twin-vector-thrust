/** @file reader.mjs @module LinkHub/空间复盘
 * @brief 在工作线程中读取历史记录。 @details 只允许列表中的已完成 CSV 或本地选择的文件。
 * @frame 记录相对坐标 @units 字节 */
import {parse} from './model.mjs';

const limit = 32 * 1024 * 1024;
async function get(path) {
  const response = await fetch(path, {cache:'no-store', mode:'same-origin', redirect:'error'});
  if (!response.ok) throw Error(`读取失败（HTTP ${response.status}）`);
  return response;
}
async function load(input) {
  if (input instanceof File) return input;
  if (!/^[^/\\\x00-\x1f]+\.csv$/i.test(input)) throw Error('请选择 CSV 记录');
  const list = await (await get('/api/record/list')).json();
  const file = list.files?.find(f => f.name === input);
  if (!file) throw Error('找不到记录，请刷新列表');
  const active = String(list.state?.file ?? '').split(/[\\/]/).at(-1);
  if (list.state?.on && active.toLowerCase() === input.toLowerCase()) throw Error('记录还在写入');
  if (file.size > limit) throw Error('文件超过 32 MiB');
  const response = await get('/download/' + encodeURIComponent(input));
  // 不依赖 Content-Length。即使文件在下载中变大，也不先把整份内容载入内存。
  const stream = response.body.getReader();
  const chunks = [];
  let size = 0;
  try {
    if (Number(response.headers.get('content-length')) > limit) throw Error('文件超过 32 MiB');
    while (true) {
      const {value, done} = await stream.read();
      if (done) break;
      size += value.byteLength;
      if (size > limit) throw Error('文件超过 32 MiB');
      if (size > file.size) throw Error('读取期间文件大小变化，请重新打开');
      chunks.push(value);
    }
  } finally {
    await stream.cancel().catch(() => {});
  }
  if (size !== file.size) throw Error('读取期间文件大小变化，请重新打开');
  return new File(chunks, input);
}

self.onmessage = async ({data: inputs}) => {
  let name = '';
  try {
    const runs = [];
    for (const input of inputs) {
      name = input.name ?? input;
      const file = await load(input);
      if (file.size > limit) throw Error('文件超过 32 MiB');
      runs.push(parse(await file.text(), file.name));
    }
    self.postMessage({runs});
  } catch (e) { self.postMessage({error:`${name}：${e.message}`}); }
};
