/** @file physics.mjs @module LinkHub/虚拟试飞
 * @brief 调用 vector-thrust-lab 原有 RK4、SAS、气动与推进模型生成可逐帧检查的时序。
 * @details 指令按整数子步调度，渲染帧率不进入仿真钟。仅变更本次试验的初值和质量。
 * @frame 模型系 {M} 四元数转换为存档系 {A}，NED 原点平移到地面。@units SI、度
 * @ref MOD-002 §0、CTL-001 §8、MOD-003 §2 */
import {angles} from './data.mjs';

/** @brief 浏览器使用站内白名单资源，Node 测试指向同一份仓库计算层。 */
export async function simulate({scenario='transfer', altitude=8, payload=0, seconds=30}, base='/twin-assets/physics/') {
  if (!['transfer','hover','cruise'].includes(scenario) || !(altitude >= 2 && altitude <= 30)
      || !(payload >= 0 && payload <= 150) || !Number.isInteger(seconds) || seconds < 5 || seconds > 60)
    throw Error('请检查场景、目标高度、附加载荷和时长');
  const [{P:defaults}, state, math, {stepPhysics}] = await Promise.all(
    ['parameters','state','math','dynamics'].map(name => import(`${base}${name}.mjs`)));
  // 质心处的点载荷不改变惯量和力臂。巡航使用原模型配平，不在不重新求解时叠加载荷。
  const cruise = scenario === 'cruise';
  const P = {...defaults, m:defaults.m + (cruise ? 0 : payload/1000)};
  const sim = state.createSimulationState(P), {S,F,dyn,aero} = sim;
  if (cruise) {
    state.resetSimulationState(sim,P);
    F.pos.z = P.groundZ-altitude;
  } else {
    state.resetVtolHoverState(sim,P);
    F.pos.z = P.groundZ-1.2;
    S.altHold = true;
    S.altRef = altitude-P.groundZ;
  }
  const frames = [];
  // @formula R_A→I = R_M→I · S_M→Aᵀ，Q_HOVER 即 S_M→A 的四元数。@ref MOD-002 §0.2
  const inverse = math.quatInvert(state.Q_HOVER);
  const rad = Math.PI/180;
  for (let i=0; i<=seconds*50; i++) {
    const t = i/50;
    if (i) {
      // 成对短脉冲给出横移与回正指令，实际航迹由动力学决定，不强行钳制位置。
      if (scenario === 'transfer') {
        const pulse = start => i > start && i <= start+60 ? 1 : i > start+60 && i <= start+120 ? -1 : 0;
        S.df = 6*rad*(pulse(220)-pulse(840));
        S.dt = 5*rad*(pulse(440)-pulse(1060));
      }
      stepPhysics(sim,P,1/50);
    }
    S.time = t;
    const q = math.quatMultiply(S.quat, inverse);
    frames.push({t, vehicle:'tandem', truth:{
      p:[F.pos.x,F.pos.y,F.pos.z-P.groundZ], v:[F.vWorld.x,F.vWorld.y,F.vWorld.z],
      rpy:angles(q.w,q.x,q.y,q.z)},
      act:{front_pct:100*S.wf/P.wMax, rear_pct:100*S.wt/P.wMax, upper_deg:S.dfAct/rad, lower_deg:S.dtAct/rad},
      // 初始遥测缓存未计算，不能把它当作零推力。
      physics:{mass_kg:P.m, thrust_n:i ? dyn.Tf+dyn.Tt : null, q_pa:i && S.aero ? aero.qbar : null},
    });
  }
  return frames;
}
