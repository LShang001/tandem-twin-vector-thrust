/** @file trend.js @module LinkHub/波形
 * @brief 注册实时曲线面板。 @details 挂载共享示波器并保持布局接口不变。
 * @frame 服务端时间轴 @units 秒 */
// 完整实现已升级到 ../scope.js：通道 desk、垂直/水平系统、触发、graticule、
// 数字荧光余晖、测量行、光标选区、PNG/CSV 导出、数学通道、状态持久化。
// 本文件只保留面板注册薄壳，注册表与布局契约不变。
import { mountScope } from '../scope.js';

export default {
  id: 'trend', name: '实时曲线', group: '监控', need: 'monitor', w: 5, h: 3,
  mount: mountScope,
};
