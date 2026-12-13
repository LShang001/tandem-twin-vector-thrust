/** @file screen-layout.js @module LinkHub/多屏布局
 * @brief 为仪表和波形配置可伸缩的行与列。
 * @details 读数按实际内容留位，剩余高度分给图表。按从上到下、从左到右的顺序输出普通网格项。
 * @frame 工作台内容区 @units CSS px、12 份宽度 */

// 每一行由若干列组成。列内可叠放多张卡片，行尾和下一行的起点必须对齐。
function composition(ids, width, height, profile) {
  const set = new Set(ids);
  const matches = (...names) => names.length === ids.length && names.every(n => set.has(n));
  const row = (weight,...lanes) => ({weight,lanes});
  const single = (name,weight=1) => row(weight,[12,name]);
  const handheld = profile === 'phoneWide';
  const narrow = width < 595 || profile === 'phone';
  const tall = profile === 'portrait' || width < 900;
  const instruments = matches('pfd','attitude','flightstate','position','gnss','power','map','trail3d','actuator');
  const tablet = matches('pfd','attitude','flightstate','position','gnss','power','map','trail3d');
  const portrait = matches('pfd','attitude','flightstate','position','gnss','power','map');
  const wave = matches('trend','imu','velvec','rc','funcs','trail3d','map');
  const mini = matches('trend','imu','velvec','rc','funcs');
  if (ids.length === 1 && ['trend','imu','map','pfd','trail3d','attitude','spectrum'].includes(ids[0])) return [single(ids[0])];
  if (matches('pfd','flightstate')) return [single('pfd'),single('flightstate',0)];
  if (narrow) return null;
  if (handheld && matches('pfd','attitude','flightstate'))
    return [row(1,[6,'pfd'],[6,'attitude']),single('flightstate',0)];
  if (matches('trend','imu')) return tall && !handheld ? [single('trend'),single('imu')] : [row(1,[7,'trend'],[5,'imu'])];
  if (instruments || tablet || portrait) {
    if (tall) {
      const rows=[single('pfd',.95),row(1,[6,'attitude'],[6,'flightstate','power']),
        row(0,[6,'position'],[6,'gnss']),single('map',1)];
      if (set.has('trail3d')) rows.push(single('trail3d'));
      if (instruments) rows.push(single('actuator',0));
      return rows;
    }
    // 中型横屏用两行，避免窄读数列堆叠五张卡造成整屏滚动。
    if (width < 1350 || height < 760 || portrait) {
      const first = row(1,[4,'pfd'],[4,'attitude'],[4,'flightstate','gnss']);
      const metrics = [4,'position','power'];
      const second = row(1, [4,'trail3d'],[4,'map'],metrics);
      if (portrait) second.lanes = [[8,'map'],metrics];
      return instruments ? [first,second,single('actuator',0)] : [first,second];
    }
    const info = [4,'flightstate','position','gnss','power'];
    if (instruments) info.push('actuator');
    return [row(1,[4,'pfd','trail3d'],[4,'attitude','map'],info)];
  }
  if (wave || mini || matches('trend','imu','velvec','rc')) {
    const info = set.has('funcs') ? ['velvec','funcs'] : ['velvec'];
    if (tall) {
      const rows = [single('trend',1.3),row(1,[6,'imu'],[6,...info]),single('rc',0)];
      if (wave) rows.push(row(1,[6,'trail3d'],[6,'map']));
      return rows;
    }
    const first = row(1.4,[7,'trend'],[5,'imu']);
    if (mini) return [first,row(0,[5,'rc'],[4,'velvec'],[3,'funcs'])];
    if (wave && width >= 1290) return [first,row(0,[3,'trail3d'],[3,'map'],[3,'rc'],[3,...info])];
    const rows = [first,row(.65,[6,'rc'],[6,...info])];
    if (wave) rows.push(row(1,[6,'trail3d'],[6,'map']));
    return rows;
  }
  if (matches('spectrum','step','stats')) return [row(1,[6,'spectrum'],[6,'step']),single('stats',0)];
  if (matches('record','link','trend') && !tall) return [row(0,[7,'record'],[5,'link']),single('trend')];
  return null;
}

function minimum(id,width,profile) {
  const short = profile === 'phoneWide';
  const heights = {trend: short ? 265 : profile==='desktop'?392:380, imu: short ? 265 : width < 515 ? 358 : 295,
    pfd:250, attitude:short ? 255 : 295, map:width < 455 ? 320 : 275,
    trail3d:width < 455 ? 310 : 265,velvec:width < 385 ? 245 : 205,spectrum:320,step:320};
  return heights[id] || 180;
}

/** @brief 先批量设置宽度再读取换行高度，最后一次提交网格，避免在每个样本上重复寻优。 */
export function screenPlan(cards, width, height, profile, setWidth, measure) {
  const bands = composition(cards.map(c=>c.id),width,height,profile);
  if (!bands) return null;
  const lookup = new Map(cards.map(c=>[c.id,c]));
  for (const band of bands) {
    band.tracks = band.lanes.map(([w,...ids],col)=>ids.map(id=>{
      const panel=lookup.get(id);
      setWidth(panel.card,w);
      return {id,col,w,panel};
    }));
  }
  // 以 2 px 网格为整数单位分配余量，超出时允许滚动，保留可读的绘图区。
  const budget = Math.floor((height-2)/2);
  let remaining = budget;
  for (const band of bands) {
    band.base = 0;
    for (const track of band.tracks) {
      let used=0;
      for (const item of track) {
        const {panel,id,w}=item;
        let h=panel.host ? measure(panel.card,panel.host) : minimum(id,width*w/12,profile);
        if(id==='funcs')h=Math.min(h,profile==='desktop'?(height<820?108:142):184);
        item.rows=Math.ceil(h/2);
        used+=item.rows;
      }
      track.used=used;
      band.base=Math.max(band.base,used);
    }
    remaining-=band.base;
  }
  let weight=bands.reduce((n,b)=>n+b.weight,0);
  const result=[];
  for(const band of bands){
    const grow=weight ? Math.round(Math.max(0,remaining)*band.weight/weight) : 0;
    weight-=band.weight;remaining-=grow;
    const placed=[];
    for (const track of band.tracks) {
      let extra=band.base+grow-track.used;
      const plots=track.filter(x=>!x.panel.host);
      const stretchy=plots.length?plots:track.filter(x=>x.id!=='rc');
      let count=stretchy.length, top=0;
      for (const item of track) {
        const more=stretchy.includes(item) ? Math.floor(extra/count--) : 0;
        extra-=more;
        const rows=Math.min(396,item.rows+more);
        placed.push({id:item.id,w:item.w,h:rows*2,top,col:item.col});
        top+=rows;
      }
    }
    placed.sort((a,b)=>a.top-b.top||a.col-b.col);
    result.push(...placed);
  }
  return result;
}
