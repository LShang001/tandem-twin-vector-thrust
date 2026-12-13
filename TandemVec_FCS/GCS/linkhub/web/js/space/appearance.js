/** @file appearance.js @module LinkHub/空间主题
 * @brief 与电脑工作台共用主题偏好，允许只在当前窗口预览。 @frame N/A @units N/A */
import {applyTheme,followThemeChanges} from '../core.js';

const choices=document.getElementById('themeSeg');
const fromUrl=new URLSearchParams(location.search).get('theme');
let saved='dark';
try { saved=localStorage.getItem('linkhub.theme') || saved; } catch { /* 本页仍可切换 */ }
applyTheme(['light','dark','auto'].includes(fromUrl) ? fromUrl : saved,false);
followThemeChanges();
choices.addEventListener('click',e=>{
  const mode=e.target.closest('button')?.dataset.mode;
  if(mode)applyTheme(mode);
});
matchMedia('(prefers-color-scheme: dark)').addEventListener('change',()=>{
  if(choices.querySelector('[data-mode=auto].on'))applyTheme('auto',false);
});
