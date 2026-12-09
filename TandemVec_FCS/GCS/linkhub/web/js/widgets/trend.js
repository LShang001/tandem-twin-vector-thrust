// 面板：实时曲线（示波器）。
// 完整实现已升级到 ../scope.js：通道 desk、垂直/水平系统、触发、graticule、
// 数字荧光余晖、测量行、光标选区、PNG/CSV 导出、数学通道、状态持久化。
// 本文件只保留面板注册薄壳，注册表与布局契约不变。
import { mountScope } from '../scope.js';

export default {
  id: 'trend', name: '实时曲线', group: '监控', need: 'monitor', w: 5, h: 3,
  mount: mountScope,
};