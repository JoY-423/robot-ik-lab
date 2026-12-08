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
