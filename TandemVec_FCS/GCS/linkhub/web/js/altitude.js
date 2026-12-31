/** @file altitude.js @module LinkHub/高度显示
 * @brief 按 0x05 状态位选择可展示的高度，保留原始遥测供诊断。
 * @frame 向上为正 @units m @ref PROTOCOL-001 §5 */
export function altitude(h) {
  h ??= {};
  // 旧回放、MAVLink 与台架可无位图。显式无效位不能被有限的占位数覆盖。
  const bits = h.alt_sta == null ? 3 : Number.isInteger(h.alt_sta) ? h.alt_sta : 0;
  const bar = (bits & 1) && Number.isFinite(h.alt_bar_m) ? h.alt_bar_m : null;
  if ((bits & 2) && Number.isFinite(h.alt_fu_m)) {
    return {value:h.alt_fu_m, bar, source:'fu', label:'融合高度'};
  }
  return bar === null ? {value:null, bar, source:'none', label:'高度（无源）'}
                      : {value:bar, bar, source:'bar', label:'高度（气压）'};
}
