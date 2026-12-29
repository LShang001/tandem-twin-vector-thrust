/** @file twin_data.mjs @module LinkHub/孪生观测测试
 * @brief 核对三轴、时标、物理运行、缺测和回放隔离。@frame NED @units s、m、deg */
import test from 'node:test';
import assert from 'node:assert/strict';
import {telemetry,error,stats,indexAt,guidanceCsv,validateFrames} from '../web/js/twin/data.mjs';
import {simulate} from '../web/js/twin/physics.mjs';
const core=new URL('../../../../simulations/vector-thrust-lab/src/core/',import.meta.url).href;
const tick={ts:30,status:{running:true,last_rx_age_ms:5,protocol:'mavlink'},ages:{3:10,7:5,8:20},
  telemetry:{3:{roll_deg:1,pitch_deg:2,heading_deg:3},7:{vel_n_ms:4,vel_e_ms:5,vel_up_ms:-2},8:{rel_n_m:15,rel_e_m:12,rel_h_m:34}}};

test('实时数据时标、高度、速度符号及陈旧帧',()=>{
  const {frame}=telemetry(tick,'tandem');
  assert.deepEqual(frame.estimate,{p:[15,12,-34],rpy:[1,2,3],v:[4,5,2]});
  assert.equal(frame.t,29.99);assert.equal(frame.truth,undefined);
  assert.equal(telemetry({...tick,ages:{3:700,8:20}},'tandem').frame.estimate.rpy,null);
  assert.equal(telemetry({...tick,ages:{3:1700,8:2400}},'tandem'),null);
  assert.equal(telemetry({...tick,status:{...tick.status,link_state:'stalled'}},'tandem'),null);
});

test('回放不借实机的姿态和水平定位，沿用录制时钟',()=>{
  const data=telemetry({...tick,status:{replay:{on:true,id:'R'}},telemetry:{...tick.telemetry,replay:{t_ms:3240,alt_fu_m:5}}},'edf');
  assert.deepEqual(data.frame.estimate,{p:[null,null,-5],v:null,rpy:null});assert.equal(data.frame.t,3.24);
  assert.equal(telemetry({...tick,status:{replay:{on:true}}},'tandem'),null);
});

test('制导 CSV 参考与真值保持同拍，拒绝时序回退和空列',()=>{
  const h='t_sil,r_n,r_e,r_up,v_n,v_e,v_up,rref_n,rref_e,rref_up\n';
  const line='3.5,2,1,8,0,1,3,1,2,9';const clip=guidanceCsv(h+line);
  assert.deepEqual(clip[0].truth,{p:[2,1,-8],v:[0,1,-3]});
  assert.equal(error(clip[0],'alt',true),-1);
  assert.ok(Math.abs(stats(clip,'tracking').rms-Math.sqrt(3))<1e-12);
  assert.equal(stats(clip,'navigation'),null);
  assert.throws(()=>guidanceCsv(h+line+'\n'+line));assert.throws(()=>guidanceCsv(h+line.replace(',2,',',,')));
  assert.equal(indexAt([{t:1},{t:3},{t:7}],6.9),1);
});

test('误差走短弧，缺测不进入分母',()=>{
  const f={truth:{rpy:[0,0,179]},estimate:{rpy:[0,0,-179]}};
  assert.deepEqual(stats([{},f],'yaw'),{rms:2,peak:2,count:1});assert.equal(stats([f],'alt'),null);
});

test('同源 RK4 物理场景可复现，载荷只在本次生效',async()=>{
  const hover=validateFrames(await simulate({scenario:'hover'},core));
  assert.equal(hover.length,1501);assert.deepEqual(hover[0].truth.rpy,[0,0,0]);
  assert.ok(Math.abs(hover.at(-1).truth.p[2]+8)<.01);
  const loaded=await simulate({scenario:'hover',payload:100},core);
  assert.ok(loaded[0].act.front_pct>hover[0].act.front_pct);
  assert.deepEqual(await simulate({scenario:'hover'},core),hover);
  const cruise=validateFrames(await simulate({scenario:'cruise',altitude:25},core));
  assert.ok(cruise.at(-1).truth.p[0]>600);assert.ok(cruise.at(-1).physics.q_pa>0);
  const transfer=await simulate({scenario:'transfer'},core);
  assert.ok(transfer.some(f=>Math.abs(f.truth.p[1])>1));
});
