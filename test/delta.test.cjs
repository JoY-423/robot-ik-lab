const assert = require('node:assert/strict');
const test = require('node:test');
const delta = require('../delta-core.js');

function near(actual, expected, tolerance = 1e-8) {
  assert.ok(Math.abs(actual - expected) <= tolerance, `Expected ${actual} ≈ ${expected}`);
}

function displacement(from, to) {
  return to.map((value, index) => value - from[index]);
}

test('equal motor angles give a centered lower assembly at the analytical height', () => {
  const { baseHeight, baseRadius, platformRadius, upperLength, rodLength, homeAngles } = delta.geometry;
  const result = delta.evaluate(homeAngles);
  const angle = homeAngles[0] * Math.PI / 180;
  const offset = baseRadius + upperLength * Math.cos(angle) - platformRadius;
  const elbowHeight = baseHeight - upperLength * Math.sin(angle);
  assert.equal(result.kind, 'valid');
  near(result.center[0], 0);
  near(result.center[1], 0);
  near(result.center[2], elbowHeight - Math.sqrt(rodLength ** 2 - offset ** 2));
});

test('unequal drives move the platform sideways and preserve all six fixed rod lengths', () => {
  const { homeAngles, upperLength, rodLength, halfRodSpacing } = delta.geometry;
  const home = delta.evaluate(homeAngles);
  const moved = delta.evaluate([45, homeAngles[1], homeAngles[2]]);
  assert.equal(moved.kind, 'valid');
  assert.ok(Math.abs(moved.center[0]) > 10);
  near(moved.center[1], 0);
  assert.deepEqual(moved.legs[1].elbow, home.legs[1].elbow);
  assert.deepEqual(moved.legs[2].elbow, home.legs[2].elbow);
  for (const leg of moved.legs) {
    near(Math.hypot(...displacement(leg.base, leg.elbow)), upperLength);
    near(Math.hypot(...displacement(...leg.elbowPair)), 2 * halfRodSpacing);
    for (const side of [0, 1]) {
      near(Math.hypot(...displacement(leg.elbowPair[side], leg.mounts[side])), rodLength);
      near(leg.rodLengths[side], rodLength);
      near(leg.rodErrors[side], 0);
      near(leg.mounts[side][2], moved.center[2]);
    }
    displacement(leg.elbowPair[0], leg.mounts[0]).forEach((value, index) => {
      near(value, displacement(leg.elbowPair[1], leg.mounts[1])[index]);
    });
  }
  near(moved.maxRodError, 0);
});

test('no common sphere intersection and an unsupported lower intersection are distinct', () => {
  const centers = [[0, 0, 0], [10, 0, 0], [0, 10, 0]];
  assert.equal(delta.lowerIntersection(centers, 2), null);
  const lower = delta.lowerIntersection(centers, 10);
  for (const center of centers) near(Math.hypot(...displacement(center, lower)), 10);
  assert.ok(lower[2] < 0);

  const unsupported = delta.evaluate([70, -30, -30]);
  assert.equal(unsupported.kind, 'unreachable');
  assert.equal(unsupported.reason, 'outside-lower-assembly');
  assert.equal(unsupported.center, null);
  assert.ok(unsupported.legs.every(leg => leg.rodLengths === null && leg.rodErrors === null));
});

test('unsupported working assemblies omit the platform and rod endpoints', () => {
  const [min, max] = delta.geometry.angleRange;
  const result = delta.evaluate([max, min, min]);
  assert.equal(result.kind, 'unreachable');
  assert.equal(result.center, null);
  assert.equal(result.maxRodError, null);
  assert.equal(result.legs.length, 3);
  assert.ok(result.legs.every(leg => leg.mounts === null));
  assert.equal(delta.evaluate([max + 1, min, min]).kind, 'unreachable');
  assert.equal(delta.evaluate([NaN, min, min]).kind, 'unreachable');
});

test('workspace samples cover horizontal and vertical travel without unsupported assemblies', () => {
  const space = delta.workspace();
  assert.equal(space.kind, 'delta-samples');
  assert.ok(space.points.length > 1000 && space.points.length < 11 ** 3);
  assert.ok(space.points.every(point =>
    point.every(Number.isFinite) && point[2] < delta.geometry.baseHeight));
  assert.ok(space.points.some(([x]) => Math.abs(x) > 100));
  assert.ok(Math.max(...space.points.map(([, , z]) => z)) -
    Math.min(...space.points.map(([, , z]) => z)) > 100);
});
