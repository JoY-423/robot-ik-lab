const assert = require('node:assert/strict');
const test = require('node:test');
const IK = require('../ik-core.js');
const Motion = require('../motion-core.js');

const planar = { mode: 'planar', count: 2, lengths: [160, 110], axes: ['Z', 'Z'] };
const radians = value => value * Math.PI / 180;
const start = [25, -60].map(radians);
const limits = [[-110, 110], [-135, 135]];
const normalTarget = [150, 125, 0];

test('both analytical branches retain exact forward solutions', () => {
  const a = IK.solve(planar, normalTarget, 'a');
  const b = IK.solve(planar, normalTarget, 'b');
  assert.equal(a.kind, 'solved');
  assert.equal(b.kind, 'solved');
  assert.ok(a.q[1] < 0 && b.q[1] > 0);
  assert.ok(a.residual < 1e-8 && b.residual < 1e-8);
});

test('normal preset previews a bounded path with exact endpoints', () => {
  const answer = IK.solve(planar, normalTarget, 'a');
  const plan = Motion.evaluate(planar, answer, start, limits);
  assert.equal(plan.kind, 'ready');
  assert.equal(plan.points.length, 81);
  assert.ok(plan.minimumClearance > 35);
  assert.ok(plan.distance > 0);
  for (let sample = 0; sample <= 100; sample++) {
    const frame = Motion.frameAt(planar, start, plan.end, sample / 100);
    frame.q.forEach((angle, index) => {
      assert.ok(angle >= radians(limits[index][0]) && angle <= radians(limits[index][1]));
    });
  }
  const end = Motion.frameAt(planar, start, plan.end, 1);
  assert.ok(Math.hypot(...end.fk.position.map((coordinate, index) => coordinate - normalTarget[index])) < 1e-8);
});

test('an exact target solution can still violate a joint limit', () => {
  const answer = IK.solve(planar, [-170, 80, 0], 'a');
  const plan = Motion.evaluate(planar, answer, start, limits);
  assert.equal(answer.kind, 'solved');
  assert.equal(plan.kind, 'limit');
  assert.equal(plan.violations[0].index, 0);
  assert.equal(plan.points, undefined);
});

test('both start and end limits count, including equality on a limit', () => {
  const answer = IK.solve(planar, normalTarget, 'a');
  const inBounds = Motion.evaluate(planar, answer, start, [[25, 110], limits[1]]);
  const blocked = Motion.evaluate(planar, answer, start, [[26, 110], limits[1]]);
  assert.equal(inBounds.kind, 'ready');
  assert.ok(inBounds.minimumClearance < 1e-8);
  assert.equal(blocked.kind, 'limit');
});

test('unreachable and non-unique targets never produce a playable path', () => {
  const far = IK.solve(planar, [295, 75, 0], 'a');
  const folded = IK.solve({ ...planar, lengths: [100, 100] }, [0, 0, 0], 'a');
  assert.equal(Motion.evaluate(planar, far, start, limits).kind, 'unreachable');
  assert.equal(Motion.evaluate(planar, folded, start, limits).kind, 'ambiguous');
  assert.equal(Motion.evaluate(planar, { kind: 'approximate' }, start, limits).kind, 'approximate');
});

test('spatial mode uses the existing numerical IK and forward chain', () => {
  const model = { mode: 'spatial', count: 3, lengths: [160, 110, 90], axes: ['Z', 'Y', 'Y'] };
  const initial = [20, -35, 48].map(radians);
  const target = IK.forward(model, initial).position;
  const answer = IK.solve(model, target, 'a');
  const plan = Motion.evaluate(model, answer, initial, Array.from({ length: 3 }, () => [-180, 180]));
  assert.equal(answer.method, 'numeric');
  assert.ok(answer.residual < 0.25);
  assert.equal(plan.kind, 'ready');
  assert.equal(plan.points[80].length, 3);
});
