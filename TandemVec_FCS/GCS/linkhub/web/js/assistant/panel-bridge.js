/** @file panel-bridge.js @module LinkHub/天枢 跨面板桥接
 * @brief 将工作台面板的选择与上下文带入天枢 草稿，并提供跨页精准定位面板。
 * @details 所有跨面板动作只预填草稿、不自动发送给模型；上下文摘要不包含密码、配对码或经纬度。
 * @frame N/A @units N/A */
import {askPi} from './launch.js';
import {showView, state} from '../core.js';

const PANEL_HINTS = {
  params: {groups:['params','monitor'], ask:'请结合参数目录和当前遥测解释我正在看的参数组：含义、单位、合理包线与调参注意事项（区分本地定义与设备实读）。'},
  spectrum: {groups:['analysis','monitor'], ask:'请对当前频谱关注的通道做振动与频谱分析，给出主峰、谐波、频带能量，并判断更像结构共模还是单轴局部问题。'},
  stats: {groups:['analysis','records'], ask:'请对当前通道做选区统计与波动评估，说明均值、RMS、峰峰值、最大间隔以及是否存在异常段。'},
  step: {groups:['analysis','monitor'], ask:'请检查控制指令与反馈通道的阶跃响应，评估超调、调节时间和稳态误差；若激励不足请明确说明。'},
  actuator: {groups:['monitor','analysis'], ask:'请检查当前执行器原始输出（通用口 PWM µs / 原始输出通道）的幅值分布、限幅饱和与左右/通道差异，不把纵列上下摆套用到通用机型。'},
  imu: {groups:['monitor','analysis','diagnostics'], ask:'请检查 IMU 三轴角速度和加速度的静态噪声、振动水平、采样率与健康标记，指出异常频段或干扰源。'},
  rc: {groups:['monitor','diagnostics'], ask:'请分析当前遥控通道状态与链路质量：通道中位/行程、解锁开关位置、失联迹象及输入死区。'},
  power: {groups:['monitor','analysis'], ask:'请分析当前电池电压、电流与功率状态，评估压降、内阻异常或供电风险。'},
  gnss: {groups:['monitor','diagnostics'], ask:'请评估 GNSS 定位状态：fix 类型、卫星数、PDOP/精度因子和数据龄期，判断定位是否可用于定高/定点。'},
  attitude: {groups:['monitor','analysis'], ask:'请评估当前姿态角与目标姿态的偏差及收敛情况，注意原始角速率单位（rad/s² 与 deg/s²）区别。'},
  pfd: {groups:['monitor','analysis'], ask:'请基于当前飞行数据总结飞行状态（模式、姿态、高度、速度），指出数据龄期与不确定性。'},
  flightstate: {groups:['monitor','diagnostics'], ask:'请检查当前飞行模式、上锁/故障保护状态与模式切换条件是否自洽。'},
  position: {groups:['monitor'], ask:'请检查位置偏移、速度与高度数据的一致性（北东天与机体坐标系约定，不输出经纬度）。'},
  altitude: {groups:['monitor','analysis'], ask:'请分析高度与垂直速度估计的稳定性和噪声水平。'},
  link: {groups:['monitor'], ask:'请检查链路状态：帧率、坏帧率、数据龄期、重连次数与 UDP 分发/回程拦截统计，定位丢包发生在哪一段。'},
  funcs: {groups:['monitor'], ask:'请分析各功能码的接收计数和数据年龄，找出断流或帧率异常的遥测帧。'},
  alarm: {groups:['monitor'], ask:'请解读当前告警与最近告警事件，按严重程度排序并分析可能的物理或链路原因。'},
  device: {groups:['monitor','diagnostics'], ask:'请读取飞控设备身份信息并核对当前连接、固件版本和串口协议是否与预期一致。'},
  dbg: {groups:['diagnostics','monitor'], ask:'请读取已有 DBG 诊断缓存并给出任务时序、IMU 队列和调度健康分析；如需实时查询，请给出建议执行的白名单命令。'},
  flash: {groups:['records','device'], ask:'请说明板载日志当前读取进度，并建议是否列出架次或下载指定架次（只在地面断动力上锁执行）。'},
  calib: {groups:['diagnostics'], ask:'请读取当前磁标定向导进度与质量评估，逐项解释残差、特征值比、覆盖率与总场强指标是否合格。'},
  modules: {groups:['workspace'], ask:'请说明当前启用的模块、依赖关系和全功能覆盖矩阵：哪些功能可以直接查，哪些必须我在面板操作。'},
  mavlink: {groups:['monitor'], ask:'请检查 MAVLink 出口运行状态与收发计数，判断 QGC 等地面站能否正常收到数据。'},
  map: {groups:['monitor'], ask:'请检查地图底图源与凭据配置状态（只看是否已配置，不要读取密钥），说明地图不显示的可能原因。'},
  wiring: {groups:['workspace'], ask:'请说明 LinkHub 的串口、UDP 端口、QGC/助手接入方式及当前链路的接线拓扑。'},
  record: {groups:['records','analysis'], ask:'请先列出本机最近的记录库文件，提醒我勾选要分析的记录；不要凭空猜测未附加文件的内容。'},
  'board-logs': {groups:['records'], ask:'请说明如何列出板载日志架次并按架次下载为标准 ULog 文件，注意实时性影响与上锁条件。'},
  'log-quality': {groups:['records','analysis'], ask:'请先提醒我附加一份 ULog 记录，再对其做完整日志质量检查（收尾、时间戳、中断、PWM 双主题一致性）。'},
};

function cleanText(value, limit=60) {
  const s=String(value||'').trim().slice(0,limit);
  if(/pass|token|secret|key=|lat\b|lon\b/i.test(s))return '';
  return s;
}

/** 从面板 DOM 抽取当前选择（下拉项、已勾选通道、搜索词），仅在本机用于拼草稿 */
export function extractPanelContext(widgetId, card) {
  const hints={};
  if(!card)return hints;
  const texts=[];
  for(const sel of card.querySelectorAll('select')){
    const opt=sel.selectedOptions?.[0];
    if(opt && sel.value && !/^\d+$/.test(sel.value) && opt.textContent){
      const t=cleanText(opt.textContent,40);
      if(t && !texts.includes(t))texts.push(t);
    }
  }
  for(const input of card.querySelectorAll('input[type=text],input[type=search],input:not([type])')){
    const v=cleanText(input.value,40);
    if(v && v.length>=2 && !texts.includes(v))texts.push(v);
  }
  // 常见通道名样式提取（最多 6 个）
  const body=card.querySelector('.bd')||card;
  const rawText=body.innerText||'';
  const channelMatches=rawText.match(/\b(?:pwm\d+_us|gyro_[xyz]_dps|acc_[xyz]|roll_deg|pitch_deg|heading_deg|target_roll_deg|target_pitch_deg|vel_[a-z]+_ms|[a-z]+_[a-z_]*\.(?:kp|ki|kd))\b/g)||[];
  for(const m of channelMatches){if(!texts.includes(m))texts.push(m);if(texts.length>=10)break;}
  if(texts.length)hints.selection=texts.slice(0,8);
  return hints;
}

/** 点击面板上的天枢 ✦ 按钮：预填草稿并打开天枢 工作台 */
export function askPiForWidget(page, widgetId, widgetName, card) {
  const hint=PANEL_HINTS[widgetId];
  const ctx=extractPanelContext(widgetId, card);
  const sel=ctx.selection?.length ? `\n当前面板里看到的选择/通道：${ctx.selection.join('、')}` : '';
  const base=hint?.ask || `请帮我分析「${widgetName}」面板当前的数据与状态，给出关键结论、异常点和建议的下一步检查。`;
  const groups=hint?.groups || ['monitor'];
  askPi(base + sel, [], [...new Set(['workspace', ...groups])]);
}
