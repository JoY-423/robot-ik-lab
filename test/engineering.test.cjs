const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const E = require('../engineering-core');
const C = require('../studio-command');
const R = require('../studio-core');
const URDF = require('../urdf-core');
const presets = require('../studio-presets');
const near = (a, b, tol = 1e-9) => assert.ok(Math.abs(a - b) < tol, `${a} ≠ ${b}`);
const scene = () => ({ format: 'RoboLab.scene', version: 1, joints: presets.get('default-4dof').joints,
  effector: 'gripper', load: E.defaultLoad(), objects: [] });
const y = { type: 'R', axis: 'Y', value: 0, length: 200 };
const z = { type: 'P', axis: 'Z', value: 0, length: 60 };
const stats = (joints, params) => E.statics(R.forward(joints).segments, { ...E.defaultLoad(), ...params });
const bytes = text => new TextEncoder().encode(text).buffer;

test('base yaw leaves the default shoulder directly above J1 and moves the tool', () => {
  const joints = scene().joints;
  const tips = [];
  for (const value of [-90, 0, 30, 90]) {
    joints[0].value = value;
    const { segments, matrix } = R.forward(joints);
    assert.deepEqual(segments[1].origin, [0,0,104]);
    tips.push(R.position(matrix));
  }
  near(tips[1][0], tips[3][1]);
  near(tips[1][2], tips[3][2]);
  assert.ok(tips[3][1] > 100);
});

test('an upright command and the exercise URDF agree at three seconds after scene reload', () => {
  const cmd = C.run('生成 RZ-RY-PZ 三轴机械臂，杆长 100、180、60 mm', scene());
  const urdf = URDF.parse(fs.readFileSync(path.join(__dirname, '../examples/workcell.urdf'),'utf8'));
  for (const joints of [cmd.joints, urdf.joints]) {
    const doc = E.validateScene(JSON.parse(JSON.stringify({ ...scene(), joints })));
    doc.joints.forEach((j,i) => { j.value = [15,-25,60][i]; });
    const { segments, matrix } = R.forward(doc.joints);
    assert.deepEqual(segments[1].origin, [0,0,100]);
    R.position(matrix).forEach((v,i) => near(v, [185.60919,49.73383,255.80685][i], 1e-5));
  }
});

test('URDF preserves link directions independently of joint axes, including the terminal link', () => {
  const joints = scene().joints.map((j,i) => ({ ...j, linkAxis: ['Z','Y','X','Z'][i] }));
  const parsed = URDF.parse(URDF.serialize(joints));
  assert.equal(parsed.approximated, false);
  assert.deepEqual(parsed.joints.map(j => j.linkAxis ?? 'X'), ['Z','Y','X','Z']);
  assert.throws(() => E.validateScene({ ...scene(), joints: [{ ...y, linkAxis:'Q' }] }), /连杆方向/);
  const old = E.validateScene({ ...scene(), joints: [{ ...y, axis:'Z' }] });
  assert.deepEqual(R.forward(old.joints).segments[0].end, [200,0,0]);
  assert.equal(R.forward(presets.get('scara-4dof').joints).segments[0].end[2], 0);
});

test('spatial IK and studio agree on offset axes while XY retains horizontal links', () => {
  const IK = require('../ik-core');
  const arm = { mode:'spatial', count:3, axes:['Z','Y','Y'], lengths:[104,110,62], linkAxes:['Z','X','X'] };
  const q = [30,-27,42];
  const rad = q.map(a => a*Math.PI/180);
  const joints = q.map((value,i) => ({ type:'R', value, axis:arm.axes[i], length:arm.lengths[i], linkAxis:arm.linkAxes[i] }));
  const fk = IK.forward(arm, rad);
  R.position(R.forward(joints).matrix).forEach((v,i) => near(v, fk.position[i]));
  const planar = IK.forward({ ...arm, mode:'planar' }, [0,0,0]);
  assert.deepEqual(planar.position, [276,0,0]);
});

test('a 200 mm horizontal Y hinge supports a 2 kg point load and a hollow tube at half length', () => {
  const a = stats([y], { payload: 2 });
  const mass = Math.PI * (12**2 - 10**2) * 200 * 2700 / 1e9;
  near(a.armKg, mass);
  near(a.efforts[0].tool, -3.92266);
  near(a.efforts[0].self, -0.1 * mass * 9.80665);
  near(a.efforts[0].holding, -(2 * 0.2 + mass * 0.1) * 9.80665);
  near(stats([{ ...y, value: 90 }], { payload: 2 }).efforts[0].holding, 0);
  near(stats([{ ...y, axis: 'Z' }], { payload: 2 }).efforts[0].holding, 0);
});

test('external forces in the base frame use the signed lever and prismatic axes report newtons', () => {
  const a = stats([z, y], { payload: 1.5, force: [3, 4, 8] });
  near(a.efforts[0].holding, (a.armKg + 1.5) * 9.80665 - 8);
  assert.equal(a.efforts[0].unit, 'N');
  near(a.efforts[1].tool, (8 - 1.5 * 9.80665) * 0.2);
  near(stats([{ ...y, axis: 'Z' }], { force: [0, 10, 0] }).efforts[0].holding, -2);
  near(stats([{ ...y, value: 90 }, z], { force: [3, 0, 0] }).efforts[1].holding, -3);
});

test('holding loads equal the potential energy gradient for a mixed, nonzero configuration', () => {
  const joints = presets.get('default-4dof').joints;
  const params = { payload: 1.23, force: [2, -5, 3] };
  const energy = js => {
    const result = stats(js, params);
    return (result.links.reduce((s, link) => s + link.massKg * result.gravityMS2 * link.center[2], 0)
      - R.dot(result.tip, result.tipForceN)) / 1000;
  };
  for (const [i, effort] of stats(joints, params).efforts.entries()) {
    const shift = d => joints.map((j, k) => k !== i ? j : { ...j, value: j.value + d * (j.type === 'R' ? 180/Math.PI : 1000) });
    const h = 1e-6;
    near(effort.holding, (energy(shift(h)) - energy(shift(-h))) / (2*h), 1e-7);
  }
});

test('material affects only tube weight, and impossible wall thickness is rejected', () => {
  const a = stats([y], { payload: 1 });
  const b = stats([y], { material: 'steel', payload: 1 });
  near(b.efforts[0].self / a.efforts[0].self, 7850 / 2700);
  near(b.efforts[0].tool, a.efforts[0].tool);
  assert.throws(() => stats([y], { wall: 13 }), /壁厚/);
  assert.throws(() => stats([z], { force: [0, Infinity, 0] }), /外力/);
});

test('offline Chinese commands create and edit an arm, a bench and a workpiece in context', () => {
  const a = C.run('我想要一台六轴机械臂，末端负载500克，再添加650×400×200的钢制工作台', scene());
  assert.equal(a.joints.length, 6);
  assert.equal(a.load.payload, 0.5);
  assert.deepEqual(a.objects[0].pos, [0, 0, -232]);
  assert.equal(a.objects[0].material, 'steel');
  const b = C.run('添加直径6厘米高80毫米的圆柱工件，放在(120,-45,0)', a, a.selection);
  assert.deepEqual(b.objects[1].size, [60, 60, 80]);
  const c = C.run('把它向右移动50毫米，改成铝合金，旋转30度', b, b.selection);
  assert.deepEqual(c.objects[1].pos, [170, -45, 0]);
  assert.equal(c.objects[1].yaw, 30);
  assert.equal(c.objects[1].material, 'aluminum');
  assert.equal(b.objects[1].yaw, 0);
  assert.equal(a.objects.length, 1);
  const d = C.run('把第二根连杆改成123.45毫米，J2限位-33到60度，J2转到15度', c);
  assert.deepEqual([d.joints[1].length, d.joints[1].min, d.joints[1].max, d.joints[1].value], [123.45, -33, 60, 15]);
});

test('model presets and decimal planar link lists stay editable', () => {
  const a = C.run('生成平面二轴机械臂，杆长160.75、110.25毫米', scene());
  assert.deepEqual(a.joints.map(j => [j.axis, j.length]), [['Z',160.75],['Z',110.25]]);
  const b = C.run('生成SCARA机械臂，换成激光测头', a);
  assert.equal(b.joints[2].type, 'P');
  assert.equal(b.effector, 'laser');
  assert.deepEqual(C.run('添加一个长80宽50高60的方块', b).objects[0].size, [80,50,60]);
});

test('an explicit axis sequence and a second instruction build a custom mixed chain', () => {
  const a = C.run('生成 RZ-RY-PZ 三轴机械臂，杆长 100、150、60 mm', scene());
  assert.deepEqual(a.joints.map(j => j.type + j.axis), ['RZ', 'RY', 'PZ']);
  assert.deepEqual(a.joints.map(j => j.length), [100, 150, 60]);
  const b = C.run('把第2关节改为沿X轴移动20毫米\nJ2限位-5至40毫米', a);
  assert.deepEqual(b.joints[1], { type: 'P', axis: 'X', value: 20, min: -5, max: 40, length: 150 });
  assert.throws(() => C.run('生成 RZ-RY-PZ 四轴机械臂', scene()), /不一致/);
});

test('bench height respects the pedestal datum and new parts rest on the tabletop', () => {
  const a = C.run('添加一张工作台，高度为240mm；再添加一个圆柱工件', scene());
  const [bench, obj] = a.objects;
  assert.equal(bench.pos[2] + bench.size[2], -32);
  assert.equal(obj.pos[2], -32);
  const b = C.run('把工作台高度改到200毫米', a);
  assert.equal(b.objects[0].pos[2] + b.objects[0].size[2], -32);
});

test('unsupported or conflicting instructions leave the entire previous scene intact', () => {
  const a = scene(), before = JSON.stringify(a);
  for (const s of ['生成九轴机械臂','给我设计一艘船','J2 限位 10 到 -10','J3移动200mm','生成平面二轴机械臂，杆长500','添加工作台，添加一个未知形状']) {
    assert.throws(() => C.run(s, a), Error, s);
    assert.equal(JSON.stringify(a), before);
  }
});

test('replay accepts ms timestamps, degree/mm units and asymmetric limits, then interpolates uneven intervals', () => {
  const track = E.parseCSV('\ufefftime_ms,J1_deg,J2_mm\r\n200,0,0\r\n450,20,5\r\n1200,80,20', [y, { ...z, min: 0, max: 20 }]);
  near(track.duration, 1);
  assert.deepEqual(E.sample(track, -1), [0, 0]);
  assert.deepEqual(E.sample(track, 0.625), [50, 12.5]);
  assert.deepEqual(E.sample(track, 3), [80, 20]);
  assert.equal(E.parseCSV(E.exampleCSV(scene().joints), scene().joints).rows.length, 25);
});

test('a bad CSV fails before playback without clipping, coercing blanks or swapping axes', () => {
  const parse = s => E.parseCSV(s, [y, z]);
  assert.throws(() => parse('time_s,J1,J2\n0,10,0\n1,20,-101'), /第 3 行 J2 超限/);
  assert.throws(() => parse('time_s,J1,J2\n0,10,0\n0,20,5'), /递增/);
  assert.throws(() => parse('time_s,J1,J2\n0,10,0\n1,,5'), /数值/);
  assert.throws(() => parse('time_s,J1,J2_deg\n0,10,0\n1,2,5'), /J2_mm/);
  assert.throws(() => parse('time_s,J2,J1\n0,10,0\n1,2,5'), /J1_deg/);
});

test('ASCII and binary STL are placed at the bottom-center pivot, including binary headers starting with solid', () => {
  const vertices = [0,0,0, 80,0,0, 0,40,20];
  const a = E.readSTL(bytes('solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 80 0 0\nvertex 0 40 20\nendloop\nendfacet\nendsolid t'));
  const buffer = new ArrayBuffer(134), data = new DataView(buffer);
  new Uint8Array(buffer).set(new TextEncoder().encode('solid binary'));
  data.setUint32(80, 1, true);
  vertices.forEach((v, i) => data.setFloat32(96 + 4*i, v, true));
  const b = E.readSTL(buffer);
  assert.deepEqual(a.vertices, b.vertices);
  assert.deepEqual(b.size, [80,40,20]);
  assert.deepEqual(b.vertices.slice(0, 3), [-40,-20,0]);
  assert.throws(() => E.readSTL(buffer.slice(0,129)), /STL/);
  data.setFloat32(96, NaN, true);
  assert.throws(() => E.readSTL(buffer), /STL/);
});

test('complete scene round trip preserves mesh data, joint limits, signed pose, recorded data and stock', () => {
  const doc = scene();
  doc.joints[0] = { ...y, min: -25.5, max: 40.75, value: 8.125, length: 110.125 };
  doc.objects = [E.objectFor('table'), { ...E.objectFor('stl', 1), scale: 2, vertices: [-5,-5,0, 5,-5,0, 5,5,10] }];
  doc.load.material = 'abs';
  doc.csv = E.exampleCSV(doc.joints);
  const a = E.validateScene(doc);
  assert.deepEqual(E.validateScene(JSON.parse(JSON.stringify(a))), a);
  assert.deepEqual(a.objects[1].size, [20,20,20]);
  assert.throws(() => E.validateScene({ ...doc, version: 9 }), /场景/);
  assert.throws(() => E.validateScene({ ...doc, joints: [{ ...y, value: NaN }] }), /关节量/);
  assert.throws(() => E.validateScene({ ...doc, objects: [{ ...doc.objects[1], vertices: [] }] }), /三角面/);
});

test('URDF round trip keeps decimal limits and link lengths and reorients negative axes', () => {
  const joints = [{ ...y, min: -32.187654, max: 111.121234, length: 112.345678 }, { ...z, min: 2.00123, max: 57.99123 }];
  const xml = URDF.serialize(joints);
  const a = URDF.parse(xml);
  assert.equal(a.ok, true);
  a.joints.forEach((j, i) => ['length','min','max'].forEach(key => near(j[key], joints[i][key])));
  const b = URDF.parse(xml.replace('axis xyz="0 1 0"', 'axis xyz="0 -1 0"'));
  assert.deepEqual(b.reversed, [1]);
  near(b.joints[0].min, -111.121234);
  near(b.joints[0].max, 32.187654);
  assert.equal(URDF.parse(xml.replace(/lower="[^"]+"/, 'lower="NaN"')).ok, false);
  assert.equal(URDF.parse(xml.replace(/lower="[^"]+"/, 'lower="7"')).ok, false);
});

test('Chinese dimension bundles handle mixed units, suffixes and follow-up coordinates', () => {
  const a = C.run('生成平面两轴机械臂，杆长分别为16cm和110mm；放置一张80cm×600mm的工作台', scene());
  assert.deepEqual(a.joints.map(j => j.length), [160,110]);
  assert.deepEqual(a.objects[0].size, [800,600,200]);
  const b = C.run('添加一个80mm长、4cm宽、20mm高的方块，放在工作台上', a, 0);
  assert.deepEqual(b.objects[1].size, [80,40,20]);
  const c = C.run('把工件放在 X=180,Y=120,Z=0，再把它沿 X 轴负方向移动 2 厘米', b, 1);
  assert.deepEqual(c.objects[1].pos, [160,120,0]);
  assert.deepEqual(C.run('增加边长40的正方体', c).objects[2].size, [40,40,40]);
  assert.throws(() => C.run('加个齿轮工件', c), /STL/);
});

test('joint instructions distinguish distances from angles and convert paired units', () => {
  const a = C.run('J3 限位 -2 至 8 厘米，J3 伸出 4 厘米', scene());
  assert.deepEqual([a.joints[2].min, a.joints[2].max, a.joints[2].value], [-20,80,40]);
  assert.throws(() => C.run('J2 限位 -50 至 90 毫米', a), /°/);
  assert.throws(() => C.run('J3 限位 -50 至 90 度', a), /mm/);
});

test('the teacher example has a bounded five-axis trace with a working lift and restorable playback state', () => {
  const doc = E.exampleScene();
  const track = E.parseCSV(doc.csv, doc.joints);
  assert.equal(doc.joints.length, 5);
  assert.equal(doc.joints[0].axis, 'Z');
  assert.equal(doc.joints[0].linkAxis, 'Z');
  assert.equal(track.rows.length, 65);
  assert.equal(doc.objects.length, 3);
  assert.equal(doc.joints[3].type, 'P');
  assert.equal(track.duration, 8);
  assert.deepEqual(E.sample(track, 0), doc.joints.map(j => j.value));
  assert.deepEqual(E.sample(track, 8), E.sample(track, 0));
  for (const { q } of track.rows) {
    const js = doc.joints.map((j, i) => ({ ...j, value: q[i] }));
    const { segments } = R.forward(js);
    assert.deepEqual(segments[0].axis, [0,0,1]);
    assert.deepEqual(segments[1].origin, [0,0,100]);
    const report = stats(js, doc.load);
    assert.ok(report.tip[2] > 45);
    assert.ok(report.efforts.every(e => Number.isFinite(e.holding)));
    assert.equal(report.efforts[3].unit, 'N');
  }
  doc.replay.time = 3.4;
  doc.replay.rate = 2;
  const copy = E.validateScene(JSON.parse(JSON.stringify(doc)));
  assert.deepEqual(R.forward(copy.joints).segments[1].origin, [0,0,100]);
  const exported = URDF.parse(URDF.serialize(copy.joints));
  assert.deepEqual(R.forward(exported.joints).segments[1].origin, [0,0,100]);
  assert.deepEqual(copy.replay, { simulated: true, time: 3.4, rate: 2, channel: 3 });
  doc.replay.channel = 7;
  assert.throws(() => E.validateScene(doc), /曲线轴号/);
});

test('URDF input preserves supplied effort and velocity without inventing ratings on export', () => {
  const xml = URDF.serialize([{ ...y, effort: 10.5, velocity: 1.5 },z]);
  const { joints } = URDF.parse(xml);
  assert.equal(joints[0].effort, 10.5);
  assert.equal(joints[0].velocity, 1.5);
  assert.equal(joints[1].effort, undefined);
  assert.equal(E.validateScene({ ...scene(), joints }).joints[0].effort, 10.5);
  assert.equal(URDF.parse(xml.replace('<axis xyz="0 1 0"/>', '')).joints[0].axis, 'X');
  assert.equal(URDF.parse(xml.replace('axis xyz="0 1 0"', 'axis xyz="0 0 0"')).ok, false);
});

test('natural joint descriptions and symmetric ranges keep the correct type, units and axis', () => {
  const a = C.run('我想要一个三自由度的机械臂，第一关节绕Z轴旋转，第二关节绕Y轴旋转，第三关节沿Z轴移动', scene());
  assert.deepEqual(a.joints.map(j => j.type + j.axis), ['RZ','RY','PZ']);
  const b = C.run('第二关节限位±90°，J3行程正负3cm', a);
  assert.deepEqual(b.joints.slice(1).map(j => [j.min,j.max]), [[-90,90],[-30,30]]);
  const c = C.run('J2 改成 PZ，J2 行程 +/-5cm', b);
  assert.deepEqual([c.joints[1].type,c.joints[1].axis,c.joints[1].max], ['P','Z',50]);
  assert.equal(C.run('生成一轴PZ机械臂', b).joints[0].type, 'P');
});

test('URDF fixed spacers contribute to length, including transformed offsets and a fixed tool', () => {
  const xml = `<robot name="fixed_test">
    <joint name="J1" type="revolute"><parent link="a"/><child link="b"/></joint>
    <joint name="spacer" type="fixed"><parent link="b"/><child link="c"/>
      <origin xyz="0.06 0 0" rpy="0 0 1.5707963267948966"/></joint>
    <joint name="J2" type="prismatic"><parent link="c"/><child link="d"/>
      <origin xyz="0.08 0 0"/></joint>
    <joint name="flange" type="fixed"><parent link="d"/><child link="e"/>
      <origin xyz="0.015 0 0"/></joint>
    <joint name="tool" type="fixed"><parent link="e"/><child link="f"/>
      <origin xyz="0.025 0 0"/></joint>
    <ros2_control name="reference" type="system"><joint name="J1"/></ros2_control>
    <transmission name="gear"><joint name="J2"><hardwareInterface/></joint></transmission>
  </robot>`;
  const a = URDF.parse(xml);
  assert.deepEqual(a.joints.map(j => j.length), [100,40]);
  assert.equal(a.approximated, true);
  const b = URDF.parse(xml.replace('1.5707963267948966', '0'));
  assert.deepEqual(b.joints.map(j => j.length), [140,40]);
  assert.equal(b.approximated, false);
  assert.deepEqual(b.defaults, [1,2]);
});

test('URDF rejects ambiguous topology, missing links, invalid offsets and coupled axes', () => {
  const xml = URDF.serialize([y, z]);
  for (const bad of [
    xml.replace('parent link="link_1"', 'parent link="base_link"'),
    xml.replace('parent link="link_1"', 'parent link=""'),
    xml.replace('origin xyz="0.2 0 0"', 'origin xyz="x 0 0"'),
    xml.replace('<axis ', '<mimic joint="other"/><axis '),
    xml.replace('type="revolute"', 'type="floating"')
  ]) assert.equal(URDF.parse(bad).ok, false);
});

test('an incomplete ASCII STL cannot silently import a subset of the facets', () => {
  const facet = 'facet normal 0 0 1\nouter loop\nvertex 1 2 0\nvertex 4 2 0\nvertex 1 3 0\nendloop\n';
  const prefix = 'solid t\n' + facet + 'endfacet\n';
  for (const bad of [facet, 'endfacet', 'vertex 1 1 0', 'facet\nendfacet']) {
    assert.throws(() => E.readSTL(bytes(prefix + bad + '\nendsolid t')), /STL/);
  }
});

test('the classroom URDF, flanged bushing and CSV form a reloadable scene', () => {
  const file = name => fs.readFileSync(path.join(__dirname, '..', 'examples', name));
  const arm = URDF.parse(file('workcell.urdf').toString());
  assert.equal(arm.approximated, false);
  assert.deepEqual(arm.joints.map(j => [j.type+j.axis,j.length,j.min,j.max]), [
    ['RZ',100,-120,120], ['RY',180,-90,60], ['PZ',60,0,60]
  ]);
  const stl = E.readSTL(Uint8Array.from(file('flanged-bushing.stl')).buffer);
  assert.deepEqual(stl.size, [80,80,45]);
  const doc = E.validateScene({ ...scene(), joints: arm.joints, objects: [stl], csv: file('workcell.csv').toString() });
  const track = E.parseCSV(doc.csv, doc.joints);
  assert.deepEqual(E.sample(track, 3), [15,-25,60]);
  assert.equal(track.duration, 8);
  assert.deepEqual(E.validateScene(JSON.parse(JSON.stringify(doc))), doc);
});

test('an IK iteration preserves a locked fractional limit without centidegree rounding', () => {
  const locked = { ...y, value: 15.1234567, min: 15.1234567, max: 15.1234567 };
  const model = { topology: 'serial', branches: [], wrist: [locked] };
  const target = R.position(R.forward([locked]).matrix);
  for (const method of ['dls','ccd','qp']) near(R.solveSerialIK(model, target, { method }).values[0], locked.value, 1e-10);
});
