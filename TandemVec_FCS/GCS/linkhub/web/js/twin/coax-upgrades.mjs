/**
 * @file coax-upgrades.mjs
 * @module LinkHub/数字孪生/共轴航电
 * @brief 两道碳梁承托背侧数传电台，短双鞭、接插件和线缆随机架静止。
 * @details 示意装配，非实测尺寸或接线。沿用机身现有材质批次，不参与动力学。
 * @frame 存档系 {A} 的机身局部显示基，后柱位于 z = −21，正面朝 +Z。@ref MOD-002 §0
 * @units 局部几何 mm。
 */
import * as T from '/twin-assets/three/three.module.js';

const rear = new T.Quaternion().setFromAxisAngle(new T.Vector3(1,0,0),-Math.PI/2);
const graphite = 0x222934, gunmetal = 0x3a4452, steel = 0x97a6b6, black = 0x12161e;
const brass = 0xbe8941, gold = 0xe0b45f, orange = 0xe66b25;
const cx = 20.5, cy = 45, cz = -38;

/** @brief 带倒角的挤铝外壳。前后端面分别在离板支柱和散热筋的根部。 */
function enclosure(h) {
  const outline = new T.Shape();
  outline.moveTo(-18,-17); outline.lineTo(18,-17); outline.lineTo(21,-14);
  outline.lineTo(21,14); outline.lineTo(18,17); outline.lineTo(-18,17);
  outline.lineTo(-21,14); outline.lineTo(-21,-14); outline.closePath();
  const shell = new T.ExtrudeGeometry(outline,{depth:15.2,bevelSize:.4,bevelThickness:.4,bevelSegments:1});
  h.metal.add(shell,gunmetal,cx,cy,cz-7.6);
  shell.dispose();
  h.metal.box(graphite,cx,cy,-46.35,36,31,.8);
  for (const s of [-1,1]) {
    h.metal.box(0x576474,cx,cy+s*16.5,cz,36.5,1.6,16.7);
    h.metal.box(0x1b202a,cx+s*21.3,cy,cz,.5,25.4,3.2);
    for (const y of [33,57]) {
      const x=cx+s*15.4;
      h.metal.cylinder(steel,x,y,-47.05,1.48,1.7,.72,12,rear);
      h.polymer.cylinder(black,x,y,-47.45,.82,.82,.12,6,rear);
    }
  }
  // 肋片间留出底色与阴影，橙色标牌嵌在独立的窄槽中。
  for (let i=0;i<7;i++) {
    const x=8.7+i*2.92;
    h.metal.box(0x4c5868,x,cy,-47.53,1.42,24,1.68);
    h.metal.box(0x677686,x,cy,-48.46,1.08,23.3,.29);
  }
  h.metal.box(orange,33.1,cy,-47,6.8,17,.66);
  for (const [y,w] of [[50,3.9],[48.4,2.3],[40,3.9]])
    h.polymer.box(0xf4e9d8,33.1,y,-47.36,w,.57,.1);
}

/** @brief 后柱夹圈与双横梁。在两排螺钉下设置隔柱，避开前方的 GNSS 和主电源线。 */
function carrier(h) {
  const profile=[[3,-3.3],[4.5,-3.3],[5,-2.8],[5,2.8],[4.5,3.3],[3,3.3],[3,-3.3]];
  const clamp=new T.LatheGeometry(profile.map(p=>new T.Vector2(...p)),16);
  for (const y of [33,57]) {
    h.carbon.box(0x282c35,0,y,-25.5,74,5.8,3);
    for (const s of [-1,1]) {
      h.polymer.add(clamp,graphite,35*s,y,-21);
      h.polymer.box(gunmetal,35*s,y,-25.8,8,6.6,2.9);
      // 右侧夹圈与隔柱共用紧固点，左侧露出独立螺帽。
      if (s<0) h.metal.cylinder(steel,35*s,y,-27.6,1.45,1.72,.8,10,rear);
      h.metal.cylinder(0x697789,cx+15.4*s,y,-28.5,2.45,2.45,3.2,6,rear);
    }
  }
  clamp.dispose();
}

/** @brief 双鞭直接接在黄铜 SMA 座上，软护套沿鞭杆逐级收口。 */
function whips(h) {
  for (const s of [-1,1]) {
    const x=cx+11.8*s;
    h.metal.cylinder(brass,x,63.2,cz,3.45,3.45,2.1,6);
    h.metal.cylinder(gold,x,65.2,cz,2.45,2.7,2.1,16);
    const p=t=>[x+12*s*t,66+65*t,cz-4*t];
    h.rubber.beam(black,p(0),p(.13),2.55,12);
    for (const t of [.03,.075,.12]) h.rubber.beam(0x303541,p(t),p(t+.014),2.78,12);
    h.rubber.beam(0x242934,p(.13),p(.23),1.92,12);
    h.rubber.beam(black,p(.23),p(1),1.35,10);
    h.rubber.beam(0x232936,p(.955),p(1.005),1.52,10);
  }
}

/** @brief 下出线从机架内穿过，另一端插到黑色飞控板背面。 */
function lead(h) {
  h.metal.box(steel,8,27.3,cz,9,2.2,7);
  h.polymer.box(graphite,8,24.8,cz,7.6,3.6,6);
  h.rubber.cylinder(black,8,21.3,cz,2.55,1.78,4,12);
  h.polymer.box(0xd9d4bf,12,-13,31.4,8.6,6.5,3.8);
  h.polymer.box(gunmetal,12,-13,28.2,7.2,5.3,3.1);
  h.rubber.cylinder(black,12,-13,25.2,1.75,2.35,3.3,12,rear);
  const route=[[8,20,cz],[8,12,-37],[9,5,-30],[11,0,-15],[12,-9,3],[12,-13,16],[12,-13,24]];
  const path=new T.CatmullRomCurve3(route.map(p=>new T.Vector3(...p)));
  const cable=new T.TubeGeometry(path,24,1.24,8,false);
  h.rubber.add(cable,0x24262d);
  cable.dispose();
}

/** @brief 合批前给机身加装独立的背侧数传组件。 */
export function upgradeHull(h) {
  carrier(h);
  enclosure(h);
  whips(h);
  lead(h);
}
