/** @file packet-values.js @module LinkHub/监控
 * @brief 数据包数值面板。 @details 与数据包页共用字段选择和接收快照。
 * @frame 保留源协议 @units 各字段独立 */
import { mountPanel } from '../packet-panel.js';
export default { id: 'packet-values', name: '数据包数值', group: '监控', need: 'monitor',
  mount: (el, ctx) => mountPanel(el, 'values', ctx),
};
