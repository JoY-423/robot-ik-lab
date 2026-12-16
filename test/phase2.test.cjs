const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const ROOT = path.join(__dirname, '..');

function loadStudioModelsContext() {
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
  for (const file of ['ik-core.js', 'studio-core.js', 'delta-core.js', 'stewart-core.js', 'vendor/three.min.js', 'studio-models.js']) {
    vm.runInContext(fs.readFileSync(path.join(ROOT, file), 'utf8'), ctx, { filename: file });
  }
  return vm.runInContext('({ THREE, StudioModels, RobotStudio, DeltaRobot, StewartRobot })', ctx);
}

function countMeshes(root) {
  let meshes = 0;
  const taggedJoints = new Set();
  root.traverse(obj => {
    if (obj.isMesh) meshes += 1;
    if (obj.userData && obj.userData.pickKey) taggedJoints.add(obj.userData.pickKey);
  });
  return { meshes, taggedJoints };
}

test('StudioModels builds serial robot with all three end-effectors and raycast joint tags', () => {
  const { StudioModels, RobotStudio } = loadStudioModelsContext();
  const mats = StudioModels.createMaterials('dark');
  const serialModel = {
    topology: 'serial',
    branches: [],
    wrist: [
      { type: 'R', axis: 'Z', value: 30, length: 104 },
      { type: 'R', axis: 'Y', value: -27, length: 110 },
      { type: 'P', axis: 'X', value: 35, length: 58 },
      { type: 'R', axis: 'Y', value: 42, length: 62 }
    ]
  };
  const evaluated = RobotStudio.evaluate(serialModel);

  for (const effector of ['gripper', 'suction', 'laser']) {
    const group = StudioModels.buildSerialAndParallel(evaluated, mats, 'wrist:1', { effector, theme: 'dark' });
    const { meshes, taggedJoints } = countMeshes(group);
    assert.ok(meshes >= 20, `expected rich CAD mesh count for ${effector}, got ${meshes}`);
    assert.equal(taggedJoints.size, 4, 'all 4 serial joints should carry raycast pickKey tags');
    assert.ok(taggedJoints.has('wrist:0') && taggedJoints.has('wrist:3'));
  }
});

test('StudioModels builds Delta and Stewart PBR assemblies cleanly in Z-up coordinates', () => {
  const { StudioModels, DeltaRobot, StewartRobot } = loadStudioModelsContext();
  const mats = StudioModels.createMaterials('light');

  const deltaResult = DeltaRobot.evaluate(DeltaRobot.geometry.homeAngles);
  const deltaGroup = StudioModels.buildDelta(deltaResult, mats, { theme: 'light' });
  const deltaStats = countMeshes(deltaGroup);
  assert.ok(deltaStats.meshes >= 25, `expected rich Delta CAD meshes, got ${deltaStats.meshes}`);

  const stewartResult = StewartRobot.evaluate([15, -10, 245, 8, -6, 10]);
  const stewartGroup = StudioModels.buildStewart(stewartResult, mats, { theme: 'light' });
  const stewartStats = countMeshes(stewartGroup);
  assert.ok(stewartStats.meshes >= 30, `expected rich Stewart CAD meshes, got ${stewartStats.meshes}`);
});
