/**
 * @file test_camera.mjs @module 技术视频 / 运镜回归
 * @brief 测试任意顺序下的相机采样和构图锚点。
 * @details 仅使用 Node 标准库，验证重排后分量、偏轴和目标位置。
 * @frame Three.js 显示系 @units rad、场景单位、像素 @theory N/A
 */
import test from 'node:test';
import assert from 'node:assert/strict';
import {applyShot, sample, shots} from './motion/camera.mjs';

test('覆盖十条镜头、跳帧复采、保留头尾延展帧',()=>{
  assert.equal(Object.keys(shots).length,10);
  for(const p of Object.values(shots)){
    const first=sample(p,0);
    assert.deepEqual(first,sample(p,-10));
    assert.deepEqual(sample(p,p.frames),sample(p,p.frames+30));
    assert.deepEqual(sample(p,12,48),sample(p,6,24));
    for(let i=0;i<p.frames;i++){
      const s=sample(p,i);
      assert.ok([...s.eye,...s.target,s.u,s.v,s.bank].every(Number.isFinite));
    }
    assert.deepEqual(first,sample(p,0));
  }
});

test('上摆交接的中点位置、滚角和偏轴方向复现 R3',()=>{
  const p=sample(shots.match,24);
  assert.ok(Math.abs(p.u-.59)<1e-10);
  assert.ok(Math.abs(p.eye[0]-(.004+.2155*Math.sin(.15)*Math.cos(.225)))<1e-10);
  assert.ok(Math.abs(p.eye[1]-(.277+.2155*Math.sin(.225)))<1e-10);
  assert.ok(Math.abs(p.bank-.036)<1e-10);
  const cam={position:{set(...xyz){this.point=xyz}},lookAt(...xyz){this.target=xyz},
    rotateZ(bank){this.bank=bank},setViewOffset(...v){this.offset=v}};
  applyShot(cam,p);assert.deepEqual(cam.position.point,p.eye);assert.deepEqual(cam.target,p.target);
  assert.ok(Math.abs(cam.offset[2]+172.8)<1e-8&&Math.abs(cam.offset[3]-8.64)<1e-8);
  assert.throws(()=>sample(shots.orbit,1,0));assert.throws(()=>applyShot(cam,p,0,42));
});

