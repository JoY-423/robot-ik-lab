const assert = require('node:assert/strict');
const test = require('node:test');
const IK = require('../ik-core.js');
const Motion = require('../motion-core.js');
const DeltaRobot = require('../delta-core.js');
const StewartRobot = require('../stewart-core.js');
const LabState = require('../lab-state.js');

const radians = d => d * Math.PI / 180;

test('IK manipulability detects outstretched singularity vs well-conditioned elbow', () => {
  const model = { mode: 'planar', count: 2, lengths: [160, 110], axes: ['Z', 'Z'] };
  const healthy = IK.solve(model, [150, 125, 0], 'a');
  assert.equal(healthy.singularity, 'healthy');
  assert.ok(healthy.manipulability > 1000);
  assert.ok(Number.isFinite(healthy.conditionNumber) && healthy.conditionNumber < 20);

  const singular = IK.solve(model, [270, 0, 0], 'a');
  assert.equal(singular.singularity, 'singular');
  assert.ok(singular.manipulability < 1e-3);
});

test('Motion.kinematicsProfile has zero velocity and acceleration at quintic endpoints', () => {
  const start = [20, -40].map(radians);
  const end = [70, 35].map(radians);
  const profile = Motion.kinematicsProfile(start, end, 2.0, 41);
  assert.equal(profile.length, 41);
  for (const idx of [0, 40]) {
    profile[idx].qdDeg.forEach(v => assert.ok(Math.abs(v) < 1e-8));
    profile[idx].qddDeg.forEach(a => assert.ok(Math.abs(a) < 1e-8));
  }
  // Peak velocity at midpoint t=0.5 should be nonzero
  assert.ok(Math.abs(profile[20].qdDeg[0]) > 10);
});

test('Motion.evaluateCartesian produces a straight-line planar path within limits', () => {
  const model = { mode: 'planar', count: 2, lengths: [160, 110], axes: ['Z', 'Z'] };
  const start = [25, -60].map(radians);
  const target = [150, 125, 0];
  const limits = [[-110, 110], [-135, 135]];
  const cart = Motion.evaluateCartesian(model, start, target, 'a', limits, 21);
  assert.equal(cart.kind, 'ready');
  assert.equal(cart.points.length, 21);
  const startPos = IK.forward(model, start).position;
  const directDist = Math.hypot(target[0] - startPos[0], target[1] - startPos[1]);
  assert.ok(Math.abs(cart.distance - directDist) < 0.5);
});

test('DeltaRobot.inverse round-trips analytical forward kinematics accurately', () => {
  const cases = [[25, 25, 25], [45, 25, 25], [10, 35, 50], [-10, 20, 40]];
  for (const angles of cases) {
    const fk = DeltaRobot.evaluate(angles);
    assert.equal(fk.kind, 'valid');
    const ik = DeltaRobot.inverse(fk.center);
    assert.equal(ik.kind, 'valid', `Failed IK for angles ${angles}`);
    ik.angles.forEach((solved, i) => {
      assert.ok(Math.abs(solved - angles[i]) < 1e-5, `Expected ${angles[i]}, got ${solved}`);
    });
  }
  assert.equal(DeltaRobot.inverse([0, 0, 400]).kind, 'unreachable');
  assert.equal(DeltaRobot.inverse([500, 500, 100]).kind, 'unreachable');
});

test('StewartRobot reports finite joint tilt angles and supports custom stroke config', () => {
  const neutral = StewartRobot.evaluate();
  assert.equal(neutral.kind, 'valid');
  assert.ok(neutral.maxJointTiltDeg > 0 && neutral.maxJointTiltDeg < 45);
  const tilted = StewartRobot.evaluate([20, -15, 250, 15, -12, 18]);
  assert.ok(tilted.maxJointTiltDeg > neutral.maxJointTiltDeg);
  const tight = StewartRobot.evaluate([0, 0, 250, 0, 0, 0], { stroke: [210, 250] });
  assert.equal(tight.kind, 'unreachable');
});

test('LabState encodes and decodes handoff URLs cleanly', () => {
  const payload = {
    mode: 'spatial', lengths: [160.25, 110, 90], axes: ['Z', 'Y', 'Y'],
    anglesDeg: [30.1234567, -25, 40], limits: [[-105, 100], [-40, 60], [-60, 90]]
  };
  const url = LabState.buildHandoffUrl('studio.html', payload);
  assert.ok(url.startsWith('studio.html#arm='));
  const decoded = LabState.readHashPayload(url.slice('studio.html'.length));
  assert.deepEqual(decoded, payload);
});

test('LabState ignores incomplete or malformed arm links before either workbench loads them', () => {
  const arm = { lengths: [160, 110], axes: ['Z', 'Z'], anglesDeg: [25, -50] };
  for (const invalid of [
    { axes: undefined }, { axes: ['Z', 'W'] }, { anglesDeg: [25] },
    { lengths: [160, null] }, { anglesDeg: ['25', -50] }, { lengths: [], axes: [], anglesDeg: [] }
  ]) {
    const url = LabState.buildHandoffUrl('index.html', { ...arm, ...invalid });
    assert.equal(LabState.readHashPayload(url), null);
  }
});
