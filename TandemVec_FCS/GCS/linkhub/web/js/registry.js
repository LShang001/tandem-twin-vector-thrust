// 面板注册表：每个功能面板是一个独立模块，可挂载到任意页面或独立窗口。
// 约定：widget 模块导出 default = {
//   id, name, group, need(依赖模块), w(默认列跨度), h(默认行跨度), mount(el, ctx)
// }
// ctx = { state, api, toast, onTick(fn)->off, theme() }

const defs = [
  { id: 'pfd', name: '主飞行显示器', group: '监控', need: 'monitor', w: 6, h: 3, mod: './widgets/pfd.js' },
  { id: 'attitude', name: '姿态 3D', group: '监控', need: 'monitor', w: 4, h: 3, mod: './widgets/attitude.js' },
  { id: 'flightstate', name: '飞行状态', group: '监控', need: 'monitor', w: 6, h: 2, mod: './widgets/flightstate.js' },
  { id: 'position', name: '位置与速度', group: '监控', need: 'monitor', w: 5, h: 2, mod: './widgets/position.js' },
  { id: 'velvec', name: '速度矢量', group: '监控', need: 'monitor', w: 4, h: 3, mod: './widgets/velvec.js' },
  { id: 'gnss', name: 'GNSS 定位', group: '监控', need: 'monitor', w: 3, h: 2, mod: './widgets/gnss.js' },
  { id: 'actuator', name: '执行器输出', group: '监控', need: 'monitor', w: 5, h: 3, mod: './widgets/actuator.js' },
  { id: 'rc', name: '遥控输入', group: '监控', need: 'monitor', w: 4, h: 3, mod: './widgets/rc.js' },
  { id: 'imu', name: 'IMU 六轴', group: '监控', need: 'monitor', w: 4, h: 3, mod: './widgets/imu.js' },
  { id: 'target', name: '目标与实际', group: '监控', need: 'monitor', w: 5, h: 3, mod: './widgets/target.js' },
  { id: 'power', name: '电源与压力', group: '监控', need: 'monitor', w: 4, h: 2, mod: './widgets/power.js' },
  { id: 'trend', name: '实时曲线', group: '监控', need: 'monitor', w: 5, h: 3, mod: './widgets/trend.js' },
  { id: 'link', name: '链路状态', group: '监控', need: null, w: 3, h: 2, mod: './widgets/link.js' },
  { id: 'funcs', name: '帧类型分布', group: '监控', need: 'monitor', w: 3, h: 2, mod: './widgets/funcs.js' },
  { id: 'alarm', name: '报警', group: '监控', need: 'alarm', w: 3, h: 2, mod: './widgets/alarm.js' },
  { id: 'params', name: '参数读写', group: '配置', need: 'params', w: 12, h: 4, mod: './widgets/params.js' },
  { id: 'calib', name: '磁标定向导', group: '配置', need: 'calib', w: 6, h: 3, mod: './widgets/calib.js' },
  { id: 'spectrum', name: '频谱分析', group: '分析', need: 'analysis', w: 6, h: 3, mod: './widgets/spectrum.js' },
  { id: 'step', name: '阶跃响应', group: '分析', need: 'analysis', w: 6, h: 3, mod: './widgets/step.js' },
  { id: 'stats', name: '选区统计', group: '分析', need: 'analysis', w: 6, h: 2, mod: './widgets/stats.js' },
  { id: 'record', name: '记录与回放', group: '分析', need: 'record', w: 6, h: 3, mod: './widgets/record.js' },
  { id: 'dbg', name: 'DBG 控制台', group: '维护', need: 'diag', w: 6, h: 3, mod: './widgets/dbg.js' },
  { id: 'flash', name: '黑匣子', group: '维护', need: 'diag', w: 6, h: 3, mod: './widgets/flash.js' },
  { id: 'hex', name: '原始字节监听', group: '维护', need: 'diag', w: 6, h: 2, mod: './widgets/hex.js' },
  { id: 'device', name: '设备信息', group: '维护', need: 'diag', w: 3, h: 2, mod: './widgets/device.js' },
  { id: 'modules', name: '功能模块开关', group: '系统', need: null, w: 12, h: 3, mod: './widgets/modules.js' },
  { id: 'wiring', name: '外部接入方式', group: '系统', need: null, w: 6, h: 2, mod: './widgets/wiring.js' },
  { id: 'raw', name: '原始帧发送', group: '系统', need: null, w: 6, h: 2, mod: './widgets/raw.js' },
];

const cache = new Map();

export const WIDGETS = defs;

export function widgetDef(id) {
  return defs.find((d) => d.id === id) || null;
}

export async function loadWidget(id) {
  const def = widgetDef(id);
  if (!def) throw new Error(`未知面板：${id}`);
  if (!cache.has(id)) cache.set(id, import(def.mod));
  const mod = await cache.get(id);
  return mod.default || mod;
}

// 分类分组，供「添加面板」选择器使用
export function groupedWidgets(enabledModules) {
  const groups = {};
  for (const d of defs) {
    if (d.need && !enabledModules.includes(d.need)) continue;
    (groups[d.group] = groups[d.group] || []).push(d);
  }
  return groups;
}
