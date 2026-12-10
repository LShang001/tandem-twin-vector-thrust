/**
 * @file auto-layout.js
 * @module LinkHub/工作台布局
 * @brief 为已选面板计算满宽且可读的行布局。
 * @details 对保持面板顺序的分行方案评分，按可用高度控制并排密度。
 * @theory N/A
 * @frame N/A
 * @units 宽度份数、CSS px。
 */

/** @brief 在每张卡的宽度下限之上，将剩余宽度分配给最需要的卡片。 */
function distributeWidths(cards, width, columns) {
  // 同宽可读时优先复用列边界，后面的短卡可沿同一列接着排。
  const evenSpan = columns / cards.length;
  if (Number.isInteger(evenSpan) && cards.every(card => card.minWidth <= width / cards.length)) {
    return cards.map(() => evenSpan);
  }
  const spans = cards.map(card => Math.min(columns, Math.ceil(card.minWidth * columns / width)));
  let free = columns - spans.reduce((sum, span) => sum + span, 0);
  if (free < 0) return null;
  while (free-- > 0) {
    let best = 0;
    for (let i = 1; i < cards.length; i++) {
      if (spans[i] / cards[i].preferredWidth < spans[best] / cards[best].preferredWidth) best = i;
    }
    spans[best]++;
  }
  return spans;
}

/**
 * @brief 选取满宽分行，优先减少滚动，同时避免挤窄图表。
 */
export function arrangeRows(cards, width, height, columns, maxPerRow) {
  const solutions = Array(cards.length + 1);
  solutions[cards.length] = { cost: 0, rows: [] };
  const widthPenalty = Math.min(150, Math.max(55, height / 7));
  for (let start = cards.length - 1; start >= 0; start--) {
    let best = null;
    for (let end = start + 1; end <= Math.min(cards.length, start + maxPerRow); end++) {
      const group = cards.slice(start, end);
      const spans = distributeWidths(group, width, columns);
      if (!spans) break;
      const sizes = group.map(card => Math.min(card.estimatedHeight, height));
      const rowHeight = Math.max(...sizes);
      const cost = group.reduce((sum, card, i) => {
        const narrow = Math.max(0, 1 - width * spans[i] / columns / card.preferredWidth);
        return sum + widthPenalty * narrow ** 2 + (rowHeight - sizes[i]) * spans[i] / columns * 0.5;
      }, rowHeight + solutions[end].cost);
      if (!best || cost < best.cost) {
        const row = group.map((card, i) => ({ id: card.id, span: spans[i] }));
        best = { cost, rows: [row, ...solutions[end].rows] };
      }
    }
    solutions[start] = best;
  }
  return solutions[0].rows;
}
