const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const ROOT = path.join(__dirname, '..');

const RobotStudio = require('../studio-core.js');
const DeltaRobot = require('../delta-core.js');
const StewartRobot = require('../stewart-core.js');
const StudioPresets = require('../studio-presets.js');

function loadThreeContext() {
  const ctx = {
    console,
    Math,
    Float32Array,
    Uint16Array,
    Uint32Array,
    Int32Array,
    ArrayBuffer,
    DataView,
    performance: { now: () => 0 }
  };
  ctx.window = ctx;
  ctx.self = ctx;
  ctx.globalThis = ctx;
  vm.createContext(ctx);
  for (const file of ['ik-core.js', 'studio-core.js', 'vendor/three.min.js', 'studio-models.js']) {
    vm.runInContext(fs.readFileSync(path.join(ROOT, file), 'utf8'), ctx, { filename: file });
  }
  return vm.runInContext('({ THREE, StudioModels, RobotStudio })', ctx);
}

test('RobotStudio.manipulabilityEllipsoid returns orthonormal right-handed principal axes and singular status', () => {
  const bentArm = {
    topology: 'serial',
    branches: [],
    wrist: [
      { type: 'R', axis: 'Z', value: 25, length: 100 },
      { type: 'R', axis: 'Y', value: -45, length: 110 },
      { type: 'R', axis: 'Y', value: 85, length: 95 }
    ]
  };
  const ellip = RobotStudio.manipulabilityEllipsoid(bentArm);
  assert.ok(ellip, 'should return ellipsoid for serial model');
  assert.ok(ellip.sigmas[0] >= ellip.sigmas[1] && ellip.sigmas[1] >= ellip.sigmas[2]);
  assert.equal(ellip.status, 'good');

  // Check orthonormality of principal axes
  const [v0, v1, v2] = ellip.axes;
  assert.ok(Math.abs(RobotStudio.dot(v0, v1)) < 1e-6);
  assert.ok(Math.abs(RobotStudio.dot(v1, v2)) < 1e-6);
  assert.ok(Math.abs(RobotStudio.dot(v0, v0) - 1) < 1e-6);

  // Fully outstretched straight arm should be singular or caution
  const straightArm = {
    topology: 'serial',
    branches: [],
    wrist: [
      { type: 'R', axis: 'Z', value: 0, length: 100 },
      { type: 'R', axis: 'Y', value: 0, length: 100 },
      { type: 'R', axis: 'Y', value: 0, length: 100 }
    ]
  };
  const sing = RobotStudio.manipulabilityEllipsoid(straightArm);
  assert.equal(sing.status, 'singular');
  assert.ok(sing.conditionNumber > 18);
});

test('RobotStudio.solveSerialIK converges on 3D Gizmo displacement for mixed R-P chains', () => {
  const model = {
    topology: 'serial',
    branches: [],
    wrist: [
      { type: 'R', axis: 'Z', value: 30, length: 104 },
      { type: 'R', axis: 'Y', value: -27, length: 110 },
      { type: 'P', axis: 'X', value: 35, length: 58 },
      { type: 'R', axis: 'Y', value: 42, length: 62 }
    ]
  };
  const startPos = RobotStudio.position(RobotStudio.evaluate(model).matrix);
  const target = [startPos[0] - 25, startPos[1] + 20, startPos[2] + 18];
  const solved = RobotStudio.solveSerialIK(model, target, { maxIter: 32, tolerance: 0.5 });
  assert.ok(solved, 'should return IK solution');
  assert.ok(solved.error < 1.0, `expected error < 1.0 mm, got ${solved.error}`);
  solved.values.forEach((v, i) => {
    const lim = RobotStudio.jointRange(model.wrist[i]);
    assert.ok(v >= -lim && v <= lim, 'joint value must stay within limits');
  });
});

test('StudioModels builds Ellipsoid, 3D Gizmo with X/Y/Z axis tags, and Matrix Highlight cleanly', () => {
  const { StudioModels, RobotStudio: RS } = loadThreeContext();
  const model = {
    topology: 'serial',
    branches: [],
    wrist: [
      { type: 'R', axis: 'Z', value: 20, length: 100 },
      { type: 'R', axis: 'Y', value: -35, length: 105 },
      { type: 'R', axis: 'Y', value: 60, length: 85 }
    ]
  };
  const evalRes = RS.evaluate(model);
  const ellip = RS.manipulabilityEllipsoid(model);

  const eGroup = StudioModels.buildManipulabilityEllipsoid(ellip, 'dark');
  let eMeshes = 0;
  eGroup.traverse(o => { if (o.isMesh) eMeshes++; });
  assert.ok(eMeshes >= 2, 'ellipsoid should have shell + wireframe meshes');

  const gGroup = StudioModels.buildTranslationGizmo(ellip.center, 'z');
  const axesFound = new Set();
  gGroup.traverse(o => { if (o.userData?.gizmoAxis) axesFound.add(o.userData.gizmoAxis); });
  assert.deepEqual([...axesFound].sort(), ['x', 'y', 'z']);

  for (const mode of ['col0', 'col1', 'col2', 'col3']) {
    const mGroup = StudioModels.buildMatrixHighlight(evalRes.matrix, mode);
    let mMeshes = 0;
    mGroup.traverse(o => { if (o.isMesh) mMeshes++; });
    assert.ok(mMeshes >= 2, `matrix highlight ${mode} should produce arrow geometry`);
  }
});

test('StudioPresets gallery contains valid presets across serial, Delta, and Stewart topologies', () => {
  const all = StudioPresets.list();
  assert.ok(all.length >= 6);
  for (const preset of all) {
    assert.ok(preset.id && preset.name && preset.note);
    if (preset.topology === 'serial') {
      const res = RobotStudio.evaluate({ topology: 'serial', branches: [], wrist: preset.joints });
      assert.equal(res.chains.length, 1);
      assert.equal(res.chains[0].segments.length, preset.joints.length);
    } else if (preset.topology === 'delta') {
      const inv = DeltaRobot.inverse(preset.target);
      assert.equal(inv.kind, 'valid');
    } else if (preset.topology === 'stewart') {
      const res = StewartRobot.evaluate(preset.pose);
      assert.equal(res.kind, 'valid');
    }
  }
});
