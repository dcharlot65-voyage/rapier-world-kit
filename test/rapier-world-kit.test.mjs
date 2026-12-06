import test from 'node:test';
import assert from 'node:assert/strict';
import {
  FixedStepAccumulator,
  slerpQuat,
  computeBuoyancyImpulse,
  computeWheelSuspensionForce,
  buildPendulumChainSpec,
} from '../src/index.mjs';

test('FixedStepAccumulator steps deterministically at 60 Hz and clamps large deltas', () => {
  const acc = new FixedStepAccumulator(60, 5);
  let ticks = 0;
  const res1 = acc.advance(1 / 30, () => { ticks += 1; });
  assert.equal(res1.substeps, 2);
  assert.equal(ticks, 2);

  const res2 = acc.advance(2.5, () => { ticks += 1; });
  assert.equal(res2.substeps, 5);
  assert.equal(ticks, 7);
});

test('slerpQuat returns unit quaternion halfway between identity and 90-deg Y rotation', () => {
  const half = Math.sin(Math.PI / 4);
  const q = slerpQuat({ x: 0, y: 0, z: 0, w: 1 }, { x: 0, y: half, z: 0, w: half }, 0.5);
  const norm = Math.hypot(q.x, q.y, q.z, q.w);
  assert.ok(Math.abs(norm - 1) < 1e-6);
  assert.ok(q.y > 0.35 && q.w > 0.9);
});

test('computeBuoyancyImpulse lifts submerged rigid bodies and is 0 above water', () => {
  const dry = computeBuoyancyImpulse({ bodyY: 3.0, bodyVelY: 0, waterSurfaceY: 0.0, halfExtentY: 0.5, mass: 2 });
  const wet = computeBuoyancyImpulse({ bodyY: -0.6, bodyVelY: -0.2, waterSurfaceY: 0.0, halfExtentY: 0.5, mass: 2 });
  assert.equal(dry, 0);
  assert.ok(wet > 0);
});

test('computeWheelSuspensionForce and buildPendulumChainSpec match vehicle/joint parameters', () => {
  const susp = computeWheelSuspensionForce({ restLength: 0.45, currentDistance: 0.25, prevCompression: 0.1 });
  assert.equal(susp.grounded, true);
  assert.ok(susp.normalForce > 10);
  const chain = buildPendulumChainSpec({ anchor: { x: 0, y: 8, z: 0 }, linkCount: 3 });
  assert.equal(chain.length, 3);
  assert.equal(chain[2].mass, 2.0);
});
