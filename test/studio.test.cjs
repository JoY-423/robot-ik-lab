const assert = require('node:assert/strict');
const test = require('node:test');
const IK = require('../ik-core.js');
const studio = require('../studio-core.js');

const joint = (type, axis, value, length = 100) => ({ type, axis, value, length });
const linearLegs = (count, lift) => Array.from({ length: count }, () => [joint('P', 'Z', lift)]);
function near(actual, expected, tolerance = 1e-8) {
  assert.ok(Math.abs(actual - expected) <= tolerance, `Expected ${actual} ≈ ${expected}`);
}
function nearVector(actual, expected, tolerance) {
  assert.equal(actual.length, expected.length);
  actual.forEach((value, index) => near(value, expected[index], tolerance));
}

test('serial R–P applies translation in the rotated local frame', () => {
  const data = studio.evaluate({ topology: 'serial', wrist: [joint('R','Z',90), joint('P','X',30,50)] });
  nearVector(studio.pose(data.matrix).position, [0,180,0]);
  nearVector(studio.pose(data.matrix).angles, [90,0,0]);
});

test('eight joints retain an orthonormal end frame and combine prismatic moves', () => {
  const wrist = Array.from({ length: 8 }, () => joint('P','Z',10,20));
  const data = studio.evaluate({ topology: 'serial', wrist });
  nearVector(studio.position(data.matrix), [160,0,80]);
  assert.equal(data.chains[0].segments.length, 8);
  assert.equal(data.platform, null);
});

test('rigid point alignment recovers all components of a spatial pose', () => {
  const rotation = IK.mul(IK.mul(IK.rotation('Z',0.73), IK.rotation('Y',-0.51)), IK.rotation('X',0.8));
  const planted = rotation.map((row, i) => i < 3 ? [...row.slice(0,3), [46,-77,183][i]] : row);
  const mounts = [[78,0,0],[-32,61,0],[-40,-60,0],[15,-75,0]];
  const fit = studio.alignRigid(mounts, mounts.map(p => studio.point(planted,p)));
  assert.equal(fit.fullOrientation, true);
  near(fit.maximumError, 0);
  planted.forEach((row, i) => nearVector(fit.matrix[i], row));
});

test('all configured parallel counts close at home, and synchronized lifting translates the platform', () => {
  for (let count = 2; count <= 8; count++) {
    const result = studio.evaluate({ topology: 'parallel', branches: linearLegs(count,40), wrist: [] });
    nearVector(studio.position(result.matrix), [0,0,212]);
    near(result.platform.maximumError,0);
    assert.equal(result.platform.fullOrientation, count > 2);
  }
});

test('incompatible branch endpoints retain nonzero residual and a rigid reference shape', () => {
  const branches = linearLegs(3,0);
  branches[0][0].value = 70;
  const data = studio.evaluate({ topology: 'parallel', branches, wrist: [] });
  assert.ok(data.platform.maximumError > 0.05);
  assert.equal(data.platform.errors.length, 3);
  const [a, b] = data.platform.attached;
  near(Math.hypot(...studio.subtract(a,b)), 78*Math.sqrt(3));
});

test('two connection points leave twist underdetermined even when both connect exactly', () => {
  const fit = studio.alignRigid([[-10,0,0],[10,0,0]], [[3,-10,80],[3,10,80]]);
  assert.equal(fit.fullOrientation, false);
  near(fit.maximumError, 0);
  nearVector(studio.position(fit.matrix), [3,0,80]);
});

test('a collinear point set leaves orientation underdetermined in either input', () => {
  const line = [[0,0,0], [1,0,0], [2,0,0]];
  const triangle = [[0,0,0], [1,0,0], [0,1,0]];
  for (const [mounts, endpoints] of [[line, triangle], [triangle, line]]) {
    const fit = studio.alignRigid(mounts, endpoints);
    assert.equal(fit.fullOrientation, false);
    assert.ok(fit.maximumError > 0);
  }
});

test('station geometry closes at zero with configurable R/P joints per branch', () => {
  const branches = [[joint('R','X',0),joint('P','Y',0)], [joint('P','Z',0)], [joint('R','Y',0),joint('P','X',0)]];
  const data = studio.evaluate({ topology: 'parallel', branches });
  near(data.platform.maximumError, 0);
  nearVector(studio.pose(data.matrix).position,[0,0,172]);
  nearVector(studio.pose(data.matrix).angles,[0,0,0]);
  assert.equal(data.chains.length, 3);
});

test('serial workspace reaches both axis stops and a one-link rotary workspace is a circle', () => {
  const linear = studio.workspace({ topology: 'serial', wrist: [joint('P', 'Z', 20, 65)] });
  assert.equal(linear.kind, 'serial-samples');
  nearVector(linear.points[0], [65,0,-100]);
  nearVector(linear.points.at(-1), [65,0,100]);
  assert.deepEqual(studio.workspace({ topology: 'serial', wrist: [joint('P','Z',0,65)] }), linear);
  const rotary = studio.workspace({ topology: 'serial', wrist: [joint('R','Z',180,80)] });
  for (const [x, y, z] of rotary.points) {
    near(Math.hypot(x, y), 80);
    near(z, 0);
  }
});

test('parallel workspace endpoints match exact closure at the signed stroke limits', () => {
  const branches = linearLegs(3, 20);
  branches[0][0].value = -100;
  const space = studio.workspace({ topology: 'parallel', branches });
  assert.equal(space.kind, 'parallel-lift');
  for (const [index, lift] of [-100, 100].entries()) {
    const result = studio.evaluate({ topology: 'parallel', branches: linearLegs(3, lift) });
    near(result.platform.maximumError, 0);
    nearVector(space.points[index], [0, 0, 172 + lift]);
    nearVector(space.points[index], studio.position(result.matrix));
    nearVector(result.chains[0].segments[0].actuator, [155, 0, lift]);
  }
});

test('parallel workspace omits an incompatible or unsupported synchronized sweep', () => {
  const branches = linearLegs(3, 0);
  branches[0].push(joint('P', 'X', 45));
  assert.deepEqual(studio.workspace({ topology: 'parallel', branches }), { kind: 'empty', points: [] });
  branches[0][0].axis = 'Y';
  assert.deepEqual(studio.workspace({ topology: 'parallel', branches }), { kind: 'unsupported', points: [] });
});

test('Euler lock is signaled and the transform still describes the pose', () => {
  const result = studio.pose(IK.rotation('Y', Math.PI/2));
  assert.equal(result.singular, true);
  near(result.angles[1], 90);
});
