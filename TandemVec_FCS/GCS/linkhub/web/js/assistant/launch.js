/** @file launch.js @module LinkHub/Pi 入口
 * @brief 让既有工作台携带当前选择进入助手。
 * @details 只预填问题和记录选择，由操作员点击发送才调用模型。
 * @frame N/A @units N/A */
import {showView, state, toast} from '../core.js';
let draft=null;
export function askPi(text,files=[],groups=[]){
  if(!state.modules.includes('agent')){toast('请在设置中启用 Pi 飞控助手','err');return;}
  draft={text,files,groups,view:state.view||'agent'};
  showView('agent');
}
export function takeDraft(){const value=draft;draft=null;return value;}
