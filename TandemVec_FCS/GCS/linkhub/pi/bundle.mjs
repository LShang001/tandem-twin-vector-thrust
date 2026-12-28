/** @file bundle.mjs @module LinkHub/Pi 桌面发行
 * @brief 将 Pi SDK 和四个适配器合为离线可启动的单一 worker。
 * @details 在构建机使用锁定的 npm 依赖，发行包无需安装 npm 或 Pi CLI。
 * @frame N/A @units N/A */
import { build } from 'esbuild';
import { mkdir, writeFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const here = fileURLToPath(new URL('.',import.meta.url));
if (!process.argv[2]) throw Error('请传入独立的输出目录');
const out = resolve(process.argv[2]);
await mkdir(out,{recursive:true});
const {metafile} = await build({
  absWorkingDir:here, entryPoints:['worker.mjs'], bundle:true, platform:'node', format:'esm',
  target:'node22.19', metafile:true, legalComments:'linked', outfile:resolve(out,'worker.mjs'),
  banner:{js:"import {createRequire as _require} from 'node:module'; const require=_require(import.meta.url);"},
});
const packages = new Set();
for (const path of Object.keys(metafile.inputs)) {
  const name = path.split('node_modules/').pop();
  if (name !== path) packages.add(name.split('/').slice(0,name.startsWith('@')?2:1).join('/'));
}
await writeFile(resolve(out,'dependencies.txt'), [...packages].sort().join('\n')+'\n');
