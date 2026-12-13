/**
 * @file auto-layout.js
 * @module LinkHub/工作台布局
 * @brief 从实测卡片尺寸搜索紧凑的二维排布。
 * @details 模拟 CSS Grid 的 row dense 放置，保留有限个候选并逐步组合宽度和顺序。
 * @theory N/A
 * @frame N/A
 * @units 横向网格份数，纵向网格行与 CSS px。
 */

const SEARCH_WIDTH = 28;
const ORDER_WINDOW = 4;

function place(rows, width, height, columns) {
  for (let y = 0; y <= rows.length; y++) {
    for (let x = 0; x <= columns - width; x++) {
      const mask = ((1 << width) - 1) << x;
      let end = y;
      while (end < y + height && !(rows[end] & mask)) end++;
      if (end !== y + height) continue;
      const next = rows.slice();
      for (let i = y; i < end; i++) next[i] = (next[i] || 0) | mask;
      return next;
    }
  }
}

/**
 * @brief 组合每张卡的可读尺寸，综合最小化总高、空洞和尺寸偏离。
 */
export function packCards(cards, columns, rowHeight, viewportHeight) {
  let beam = [{ remaining: cards, rows: [], placed: [], used: 0, penalty: 0 }];
  for (let depth = 0; depth < cards.length; depth++) {
    const next = [];
    for (const state of beam) {
      // 第一块仪表保持在左上角。随后允许少量调序，让小卡插进已有空位。
      const count = depth === 0 ? 1 : Math.min(state.remaining.length, ORDER_WINDOW);
      for (let index = 0; index < count; index++) {
        const { id, sizes } = state.remaining[index];
        const remaining = state.remaining.filter((_, i) => i !== index);
        for (const size of sizes) {
          const rows = place(state.rows, size.w, size.h, columns);
          const used = state.used + size.w * size.h;
          const emptyHeight = (rows.length - used / columns) * rowHeight;
          const pageHeight = rows.length * rowHeight;
          const skipped = state.remaining.slice(0, index).reduce((sum, card) => sum + card.orderWeight, 0);
          const penalty = state.penalty + size.penalty + skipped;
          const score = pageHeight + emptyHeight * 1.35 + penalty
            + Math.max(0, pageHeight - viewportHeight) * 0.15;
          next.push({ remaining, rows, placed: [...state.placed, { id, ...size }], used, penalty, score });
        }
      }
    }
    next.sort((a, b) => a.score - b.score);
    const seen = new Set();
    beam = [];
    for (const candidate of next) {
      const key = candidate.remaining.map(card => card.id).join(',') + ':' + candidate.rows.join(',');
      if (seen.has(key)) continue;
      seen.add(key);
      beam.push(candidate);
      if (beam.length === SEARCH_WIDTH) break;
    }
  }
  const best=beam[0];
  // 自选组合仍走密排搜索。若内容明显未用满一屏，把多余空间留给可伸缩图形，
  // 不拉伸文字卡。每次扩容重新试排，避免一张图的增长把后排挤出可视区。
  const budget=Math.floor((viewportHeight-2)/rowHeight);
  if(best.rows.length>=budget)return best.placed;
  const growable=new Set(['trend','imu','pfd','attitude','map','trail3d','velvec','spectrum','step','target']);
  const result=best.placed.map(item=>({...item}));
  const heights=()=>result.reduce((rows,p)=>place(rows,p.w,p.h,columns),[]).length;
  const flexible=result.filter(p=>growable.has(p.id));
  const max=Math.floor(792/rowHeight);
  if(flexible.length && result.length<=14){
    let room=budget-best.rows.length;
    for(const [index,panel] of flexible.entries()){
      const original=panel.h;
      const allowance=Math.ceil(room/Math.max(1,flexible.length-index));
      panel.h=Math.min(max,original+allowance);
      let high=heights();
      if(high>budget){panel.h=original;continue;}
      room=budget-high;
    }
  }
  return result;
}
