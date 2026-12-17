const test = require('node:test');
const assert = require('node:assert/strict');
const URDFCore = require('../urdf-core.js');
const RobotStudio = require('../studio-core.js');
const StewartRobot = require('../stewart-core.js');

const SAMPLE_6DOF_URDF = `<?xml version="1.0"?>
<robot name="robotarm">
  <link name="base_link"><visual><geometry><box size="0.038 0.079 0.038"/></geometry></visual></link>
  <link name="shoulder"><visual><origin xyz="0 0.065 0"/><geometry><box size="0.157 0.051 0.094"/></geometry></visual></link>
  <joint name="shoulder_rot" type="revolute">
    <parent link="base_link"/><child link="shoulder"/><axis xyz="0 1 0"/>
    <limit effort="1" velocity="0.01" lower="0" upper="3.14159"/>
  </joint>
  <link name="bicep"><visual><origin xyz="0 0 -0.118"/><geometry><box size="0.051 0.051 0.236665"/></geometry></visual></link>
  <joint name="shoulder_tilt" type="revolute">
    <parent link="shoulder"/><child link="bicep"/><origin xyz="0 0.065 0"/><axis xyz="1 0 0"/>
    <limit effort="1" velocity="0.01" lower="0" upper="2.0944"/>
  </joint>
  <link name="elbow_joint"><visual><geometry><box size="0.051 0.051 0.0381"/></geometry></visual></link>
  <joint name="elbow_rot" type="revolute">
    <parent link="bicep"/><child link="elbow_joint"/><origin xyz="0 0 -0.236665"/><axis xyz="0 0 1"/>
    <limit effort="1" velocity="0.01" lower="-1.5708" upper="1.5708"/>
  </joint>
  <link name="forearm"><visual><geometry><box size="0.051 0.051 0.167195"/></geometry></visual></link>
  <joint name="elbow_tilt" type="revolute">
    <parent link="elbow_joint"/><child link="forearm"/><origin xyz="0 0 -0.0381"/><axis xyz="0 1 0"/>
    <limit effort="1" velocity="0.01" lower="0" upper="2.0944"/>
  </joint>
  <link name="wrist_joint"><visual><geometry><box size="0.051 0.051 0.0381"/></geometry></visual></link>
  <joint name="wrist_rot" type="revolute">
    <parent link="forearm"/><child link="wrist_joint"/><origin xyz="0 0 -0.167195"/><axis xyz="0 0 1"/>
    <limit effort="1" velocity="0.01" lower="-1.5708" upper="1.5708"/>
  </joint>
  <link name="gripper"><visual><geometry><box size="0.051 0.051 0.09525"/></geometry></visual></link>
  <joint name="wrist_tilt" type="revolute">
    <parent link="wrist_joint"/><child link="gripper"/><origin xyz="0 0 -0.0381"/><axis xyz="0 1 0"/>
    <limit effort="1" velocity="0.01" lower="0" upper="2.0944"/>
  </joint>
</robot>`;

test('URDFCore.parse imports standard 6-DOF URDF with asymmetric joint limits', () => {
  const parsed = URDFCore.parse(SAMPLE_6DOF_URDF);
  assert.equal(parsed.ok, true);
  assert.equal(parsed.name, 'robotarm');
  assert.equal(parsed.joints.length, 6);
  assert.deepEqual(parsed.joints.map(j => j.axis), ['Y', 'X', 'Z', 'Y', 'Z', 'Y']);
  assert.equal(parsed.joints[0].min, 0);
  assert.ok(Math.abs(parsed.joints[0].max - 180) < 0.2);
  assert.ok(Math.abs(parsed.joints[2].min - (-90)) < 0.2);
  assert.ok(Math.abs(parsed.joints[2].max - 90) < 0.2);
  assert.equal(parsed.joints[1].length, 236.665);
  assert.equal(parsed.approximated, true);
});

test('URDFCore.serialize and parse round-trip mixed R-P serial arm cleanly including tip link length', () => {
  const original = [
    { name: 'j1', type: 'R', axis: 'Z', value: 20, length: 100, min: -150, max: 150 },
    { name: 'j2', type: 'R', axis: 'Y', value: -15, length: 120, min: -90, max: 110 },
    { name: 'j3', type: 'P', axis: 'X', value: 10, length: 65, min: -40, max: 80 },
    { name: 'j4', type: 'R', axis: 'Y', value: 30, length: 42, min: -120, max: 120 }
  ];
  const xml = URDFCore.serialize(original, 'test_mixed_arm');
  assert.ok(xml.includes('<robot name="test_mixed_arm">'));
  const reparsed = URDFCore.parse(xml);
  assert.equal(reparsed.ok, true);
  assert.equal(reparsed.approximated, false);
  assert.equal(reparsed.joints.length, 4);
  assert.deepEqual(reparsed.joints.map(j => j.type), ['R', 'R', 'P', 'R']);
  assert.deepEqual(reparsed.joints.map(j => j.axis), ['Z', 'Y', 'X', 'Y']);
  assert.deepEqual(reparsed.joints.map(j => j.length), [100, 120, 65, 42]);
  assert.equal(reparsed.joints[1].min, -90);
  assert.equal(reparsed.joints[1].max, 110);
  assert.equal(reparsed.joints[2].min, -40);
  assert.equal(reparsed.joints[2].max, 80);

  // Strip visual hint to verify ee_fixed joint still preserves exact tip length
  const strippedVisual = xml.replace(/<visual>[\s\S]*?<\/visual>/g, '');
  const reparsedNoVis = URDFCore.parse(strippedVisual);
  assert.deepEqual(reparsedNoVis.joints.map(j => j.length), [100, 120, 65, 42]);
});

test('RobotStudio.workspace respects asymmetric joint bounds and StewartRobot exposes per-leg jointTiltDeg', () => {
  const asymModel = {
    topology: 'serial',
    branches: [],
    wrist: [
      { type: 'P', axis: 'Z', value: 20, length: 50, min: 15, max: 65 },
      { type: 'R', axis: 'Z', value: 0, length: 80, min: 0, max: 90 }
    ]
  };
  const space = RobotStudio.workspace(asymModel);
  assert.ok(space.points.length > 50);
  for (const [x, y, z] of space.points) {
    assert.ok(z >= 15 - 1e-6 && z <= 65 + 1e-6, `z=${z} must stay within [15, 65]`);
    assert.ok(x >= -1e-6 && y >= -1e-6, `first-quadrant R[0..90°] must keep x>=0, y>=0, got (${x}, ${y})`);
  }

  const stewart = StewartRobot.evaluate([20, -15, 250, 15, -12, 18]);
  assert.equal(stewart.legs.length, 6);
  for (const leg of stewart.legs) {
    assert.ok(Number.isFinite(leg.jointTiltDeg) && leg.jointTiltDeg > 0);
    assert.equal(leg.jointTiltDeg, leg.maxJointTiltDeg);
  }
});

test('RobotStudio.solveSerialIK supports DLS, CCD, and box-constrained QP solvers with asymmetric limits', () => {
  const model = {
    topology: 'serial',
    branches: [],
    wrist: [
      { type: 'R', axis: 'Z', value: 35, length: 90, min: 0, max: 160 },
      { type: 'R', axis: 'Y', value: -30, length: 115, min: -120, max: 45 },
      { type: 'R', axis: 'Y', value: 55, length: 95, min: 0, max: 140 },
      { type: 'R', axis: 'Z', value: 15, length: 50, min: -90, max: 90 }
    ]
  };
  const startPos = RobotStudio.position(RobotStudio.evaluate(model).matrix);
  const target = [startPos[0] - 22, startPos[1] + 24, startPos[2] + 16];

  for (const method of ['dls', 'ccd', 'qp']) {
    const res = RobotStudio.solveSerialIK(model, target, { method, maxIter: 40, tolerance: 0.5 });
    assert.ok(res, `solver ${method} should return a result`);
    assert.equal(res.method, method);
    assert.ok(res.iterations >= 1);
    assert.ok(res.solveMs > 0);
    assert.ok(res.error < 1.5, `solver ${method} error ${res.error} mm should be < 1.5 mm`);
    res.values.forEach((val, idx) => {
      const [lo, hi] = RobotStudio.jointBounds(model.wrist[idx]);
      assert.ok(val >= lo - 1e-6 && val <= hi + 1e-6, `${method} joint ${idx} value ${val} violates [${lo}, ${hi}]`);
    });
  }
});
