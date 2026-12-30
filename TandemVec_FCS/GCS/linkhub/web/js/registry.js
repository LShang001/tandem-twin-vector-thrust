/** @file registry.js  @module LinkHub/注册表
 * @brief 注册独立面板。 @details 向工作台和独立窗口提供相同的挂载接口。
 * @frame 布局网格  @units 行、列 */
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
  { id: 'trail3d', name: '三维轨迹', group: '监控', need: 'monitor', w: 4, h: 2.2, mod: './widgets/trail3d.js' },
  { id: 'map', name: '地图', group: '监控', need: 'monitor', w: 4, h: 2.2, mod: './widgets/map.js' },
  { id: 'actuator', name: '执行器输出', group: '监控', need: 'monitor', w: 5, h: 3, mod: './widgets/actuator.js' },
  { id: 'rc', name: '遥控输入', group: '监控', need: 'monitor', w: 4, h: 3, mod: './widgets/rc.js' },
  { id: 'imu', name: 'IMU 六轴', group: '监控', need: 'monitor', w: 4, h: 3, mod: './widgets/imu.js' },
  { id: 'target', name: '目标与实际', group: '监控', need: 'monitor', w: 5, h: 3, mod: './widgets/target.js' },
  { id: 'power', name: '电源监测', group: '监控', need: 'monitor', w: 4, h: 2, mod: './widgets/power.js' },
  { id: 'oxygen', name: '氧压 · 液体火箭', group: '液体火箭', need: 'monitor', w: 4, h: 1.4, mod: './widgets/oxygen.js' },
  { id: 'trend', name: '飞行趋势', group: '监控', need: 'monitor', w: 5, h: 3, mod: './widgets/trend.js' },
  { id: 'link', name: '链路状态', group: '监控', need: null, w: 3, h: 2, mod: './widgets/link.js' },
  { id: 'packet-values', name: '数据包数值', group: '监控', need: 'monitor', w: 5, h: 2, mod: './widgets/packet-values.js' },
  { id: 'packet-waves', name: '数据包波形', group: '监控', need: 'monitor', w: 6, h: 3, mod: './widgets/packet-waves.js' },
  { id: 'funcs', name: '帧类型分布', group: '监控', need: 'monitor', w: 3, h: 2, mod: './widgets/funcs.js' },
  { id: 'alarm', name: '报警', group: '监控', need: 'alarm', w: 3, h: 2, mod: './widgets/alarm.js' },
  { id: 'params', name: '参数读写', group: '配置', need: 'params', w: 12, h: 4, mod: './widgets/params.js' },
  { id: 'calib', name: '磁标定向导', group: '配置', need: 'calib', w: 8, h: 5.2, mod: './widgets/calib.js' },
  { id: 'spectrum', name: '频谱分析', group: '分析', need: 'analysis', w: 6, h: 3, mod: './widgets/spectrum.js' },
  { id: 'step', name: '阶跃响应', group: '分析', need: 'analysis', w: 6, h: 3, mod: './widgets/step.js' },
  { id: 'stats', name: '选区统计', group: '分析', need: 'analysis', w: 6, h: 2, mod: './widgets/stats.js' },
  { id: 'record', name: '记录与回放', group: '分析', need: 'record', w: 6, h: 3, mod: './widgets/record.js' },
  { id: 'dbg', name: 'DBG 控制台', group: '维护', need: 'diag', w: 6, h: 3, mod: './widgets/dbg.js' },
  { id: 'flash', name: '黑匣子', group: '维护', need: 'diag', w: 6, h: 3, mod: './widgets/flash.js' },
  { id: 'hex', name: '原始字节监听', group: '维护', need: 'diag', w: 6, h: 2, mod: './widgets/hex.js' },
  { id: 'device', name: '设备信息', group: '维护', need: 'diag', w: 3, h: 2, mod: './widgets/device.js' },
  { id: 'mavlink', name: 'MAVLink 出口', group: '系统', need: 'mavlink', w: 5, h: 2.6, mod: './widgets/mavlink.js' },
  { id: 'modules', name: '功能模块开关', group: '系统', need: null, w: 12, h: 3, mod: './widgets/modules.js' },
  { id: 'wiring', name: '外部接入方式', group: '系统', need: null, w: 6, h: 2, mod: './widgets/wiring.js' },
  { id: 'raw', name: '原始帧发送', group: '系统', need: null, w: 6, h: 2, mod: './widgets/raw.js' },
];

const cache = new Map();

export const WIDGETS = defs;

// 运行时面板发现：服务端 /api/widgets 扫目录 + 插件声明，
// 丢一个 widget 文件 / 插件目录即出现在「面板」菜单，无需改本注册表。
// 动态 import 只允许同源的 /plugins/ 与 /js/widgets/：插件声明的外站地址或 data:/blob: 一律拒绝
function safeModuleUrl(url) {
  try {
    const u = new URL(String(url || ''), location.origin);
    if (u.origin !== location.origin) return null;
    if (!u.pathname.startsWith('/plugins/') && !u.pathname.startsWith('/js/widgets/')) return null;
    if (!u.pathname.endsWith('.js')) return null;
    return u.pathname + u.search;
  } catch (e) { return null; }
}
const SAFE_ID = /^[A-Za-z0-9_-]{1,64}$/;

let remoteSync = null;
export function syncRemoteWidgets() {
  // 主窗口与独立窗都会调用；同一页面只拉一次，失败后允许下次重试
  if (!remoteSync) {
    remoteSync = (async () => {
      const r = await fetch('/api/widgets');
      if (!r.ok) throw new Error(`HTTP ${r.status}`);
      const d = await r.json();
      for (const w of (d.widgets || [])) {
        if (!w.id || !SAFE_ID.test(w.id) || defs.some((x) => x.id === w.id)) continue;
        const mod = safeModuleUrl(w.url);
        if (!mod) { console.warn('忽略不在同源面板目录内的面板地址：', w.id, w.url); continue; }
        defs.push({
          id: w.id, name: String(w.name || w.id), group: String(w.group || '插件'),
          need: w.need || null, w: Number(w.w) || 4, h: Number(w.h) || 2, mod,
        });
      }
      return defs;
    })().catch((e) => { remoteSync = null; return defs; /* 服务未就绪时用内置清单 */ });
  }
  return remoteSync;
}

export function widgetDef(id) {
  return defs.find((d) => d.id === id) || null;
}

export async function loadWidget(id) {
  const def = widgetDef(id);
  if (!def) throw new Error(`未知面板：${id}`);
  if (!cache.has(id)) {
    // 加载失败不缓存失败的 Promise，下次挂载时可重试
    cache.set(id, import(def.mod).catch((e) => { cache.delete(id); throw e; }));
  }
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
