/**
 * @file auto-layout.js
 * @module LinkHub/工作台布局
 * @brief 为已选面板计算满宽且可读的行布局。
 * @details 比较保持顺序的分行方案，再在最低可读高度与首屏预算之间分配空间。
 * @theory N/A
 * @frame N/A
 * @units 宽度份数、CSS px。
 */

/** @brief 在每张卡的宽度下限之上，将剩余宽度分配给最需要的卡片。 */
function distributeWidths(cards, width, columns) {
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

/** @brief 选取满宽分行，优先减少滚动，同时惩罚过窄图表和同排高度差。 */
export function arrangeRows(cards, width, height, columns, maxPerRow) {
  const solutions = Array(cards.length + 1);
  solutions[cards.length] = { cost: 0, rows: [] };
  const fit = Math.min(1, Math.max(0.65, height / 800));
  for (let start = cards.length - 1; start >= 0; start--) {
    let best = null;
    for (let end = start + 1; end <= Math.min(cards.length, start + maxPerRow); end++) {
      const group = cards.slice(start, end);
      const spans = distributeWidths(group, width, columns);
      if (!spans) break;
      const sizes = group.map(card => Math.max(card.minHeight, card.preferredHeight * fit));
      const rowHeight = Math.max(...sizes);
      const cost = group.reduce((sum, card, i) => {
        const narrow = Math.max(0, 1 - width * spans[i] / columns / card.preferredWidth);
        return sum + 180 * narrow ** 2 + 0.4 * (rowHeight - sizes[i]) / group.length;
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

/** @brief 首屏空间不足时按最小高度留出滚动空间，余量优先给可扩展的图表。 */
export function distributeHeights(rows, budget) {
  const minTotal = rows.reduce((sum, row) => sum + row.min, 0);
  const preferredTotal = rows.reduce((sum, row) => sum + row.preferred, 0);
  if (budget <= preferredTotal) {
    const ratio = preferredTotal === minTotal ? 0 : Math.max(0, (budget - minTotal) / (preferredTotal - minTotal));
    return rows.map(row => row.min + (row.preferred - row.min) * ratio);
  }
  const growth = rows.reduce((sum, row) => sum + row.growth, 0);
  const ratio = growth ? Math.min(1, (budget - preferredTotal) / growth) : 0;
  return rows.map(row => row.preferred + row.growth * ratio);
}
