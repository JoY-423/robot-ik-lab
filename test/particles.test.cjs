const assert = require('node:assert/strict');
const test = require('node:test');
const studio = require('../studio-core.js');
const delta = require('../delta-core.js');
const stewart = require('../stewart-core.js');
const particles = require('../studio-particles.js');

const serial = (travel = 0) => studio.evaluate({
  topology: 'serial',
  wrist: [
    { type: 'R', axis: 'Z', value: 30, length: 104 },
    { type: 'P', axis: 'X', value: travel, length: 58 }
  ]
});

function part(parts, id) {
  const result = parts.find(item => item.id === id);
  assert.ok(result, id);
  return result;
}

function checkParts(parts) {
  assert.equal(new Set(parts.map(item => item.id)).size, parts.length);
  assert.ok(parts.some(item => Math.hypot(...item.separation) > 10));
  for (const item of parts) {
    assert.ok(item.points.length > 20);
    assert.ok(item.points.every(p => p.length === 3 && p.every(Number.isFinite)));
  }
}

test('particle geometry follows prismatic stroke while its guide stays fixed', () => {
  const initial = particles.build(serial());
  const moved = particles.build(serial(50));
  checkParts(moved);
  assert.deepEqual(part(initial, 'joint-0-1-guide').points, part(moved, 'joint-0-1-guide').points);
  const delta = studio.subtract(part(moved, 'joint-0-1').center, part(initial, 'joint-0-1').center);
  assert.ok(Math.abs(Math.hypot(...delta) - 50) < 1e-9);
});

test('Delta working poses show actual rod and platform parts', () => {
  const shape = values => particles.build({ mechanism: { ...delta.evaluate(values), topology: 'delta' } });
  const home = shape([25,25,25]);
  const moved = shape([45,25,25]);
  checkParts(moved);
  assert.notDeepEqual(part(home, 'platform').center, part(moved, 'platform').center);
  const unsupported = shape([70,-30,-30]);
  assert.equal(unsupported.length, 4);
  assert.ok(unsupported.every(item => !item.id.startsWith('rods') && item.id !== 'platform'));
});

test('Stewart and the closure exercise expose distinct platform and leg parts', () => {
  const pose = stewart.evaluate();
  const platform = particles.build({ mechanism: { ...pose, topology: 'stewart' } });
  checkParts(platform);
  assert.equal(platform.length, 8);
  const joint = { type: 'P', axis: 'Z', value: 0 };
  const closure = studio.evaluate({ topology:'parallel', branches: [[joint],[joint],[joint]] });
  const parts = particles.build(closure);
  checkParts(parts);
  assert.equal(part(parts, 'platform').label, '动平台');
});

test('section edges stay on the selected X, Y or Z plane and keep either side', () => {
  const parts = particles.build(serial(50));
  const ranges = particles.bounds(parts);
  for (const [axis, [low, high]] of ranges.entries()) {
    assert.ok(low < high);
    const value = (low + high) / 2;
    const cut = { axis, value, reverse: false };
    const edges = parts.flatMap(item => particles.section(item, cut));
    assert.ok(edges.length > 0);
    assert.ok(edges.flat().every(vertex => Math.abs(vertex[axis] - value) < 1e-7));
    const rangesExclude = parts.flatMap(item => particles.section(item, { axis, value: high + 1 }));
    assert.equal(rangesExclude.length, 0);

    const below = [0,0,0], above = [0,0,0], at = [0,0,0];
    below[axis] = value - 1;
    above[axis] = value + 1;
    at[axis] = value;
    assert.deepEqual([below, above, at].map(p => particles.kept(p, cut)), [true, false, true]);
    assert.deepEqual([below, above, at].map(p => particles.kept(p, { ...cut, reverse: true })), [false, true, true]);
  }
});

test('an axial cut through a link recovers its circular edge and handles a coplanar cap', () => {
  const scene = studio.evaluate({
    topology: 'serial', wrist: [{ type: 'R', axis: 'Z', value: 0, length: 104 }]
  });
  const link = part(particles.build(scene), 'joint-0-0');
  for (const value of [50, 104]) {
    const edges = particles.section(link, { axis: 0, value });
    assert.equal(edges.length, 16);
    assert.ok(edges.flat().every(([x,y,z]) => Math.abs(x - value) < 1e-7 && Math.abs(Math.hypot(y,z) - 9) < 1e-7));
  }
});
