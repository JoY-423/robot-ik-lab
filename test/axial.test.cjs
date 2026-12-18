const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const THREE = require('../vendor/three.min.js');
const E = require('../engineering-core');
const R = require('../studio-core');
const presets = require('../studio-presets');

const film = presets.get('axial');
const { joints } = film;
const track = E.parseCSV(film.csv, joints);
const pose = q => joints.map((j, i) => ({ ...j, value: q[i] }));
const tipAt = t => R.forward(pose(E.sample(track, t))).segments.at(-1).end;
const distance = (a, b) => Math.hypot(...R.subtract(a, b));

test('AXIAL is an isolated 6R laser preset with an upright base and a valid embedded track', () => {
  assert.equal(presets.list()[0].id, 'default-4dof');
  assert.equal(film.effector, 'laser');
  assert.equal(joints.map(j => j.type).join(''), 'RRRRRR');
  assert.equal(joints.map(j => j.axis).join(''), 'ZYYXYX');
  assert.equal(joints.map(j => j.linkAxis).join(''), 'ZZXXXX');
  assert.equal(track.rows.length, 61);
  assert.equal(track.duration, 2);
  assert.deepEqual(joints.map(j => j.value), track.rows[0].q);
  for (const { q } of track.rows) {
    assert.deepEqual(R.forward(pose(q)).segments[1].origin, [0, 0, 168]);
  }
  const edited = presets.get('axial').joints;
  edited[0].value = 0;
  assert.ok(presets.isAxial(edited));
  edited[0].linkAxis = 'X';
  assert.ok(!presets.isAxial(edited));
  assert.equal(presets.get('axial').joints[0].linkAxis, 'Z');
  assert.ok(!presets.isAxial(presets.get('ur-6dof').joints));
});

test('the actual FK tips follow six straight 98 mm edges in a vertical plane and close at the start', () => {
  const points = track.rows.map(row => tipAt(row.t));
  const corners = points.filter((_, i) => i % 10 === 0);
  assert.deepEqual(corners[0], corners[6]);
  assert.equal(new Set(corners.map(p => p.map(Math.round).join(','))).size, 6);
  const yaw = 25 * Math.PI / 180;
  for (const [x,y] of points) assert.ok(Math.abs((x - 335.2) * Math.sin(yaw) - (y + 72) * Math.cos(yaw)) < .01);
  for (let i = 0; i < 6; i++) {
    const a = corners[i], b = corners[i + 1];
    assert.ok(Math.abs(distance(a, [335.2, -72, 265.6]) - 98) < .01);
    assert.ok(Math.abs(distance(a, b) - 98) < .005);
    const v = R.subtract(b, a);
    for (const p of points.slice(10 * i, 10 * i + 10)) {
      const w = R.subtract(p, a);
      const fraction = w.reduce((n, x, k) => n + x * v[k], 0) / distance(a, b) ** 2;
      assert.ok(fraction >= 0 && fraction < 1);
      assert.ok(distance(w, R.scale(v, fraction)) < .01);
    }
  }
});

test('frame skips, reverse scrubbing, clear and replay preserve exactly the traversed part of the stroke', () => {
  const draw = E.recordedPath(track, joints);
  assert.equal(draw(0, tipAt(0)).length, 1);
  const all = draw(2, tipAt(2));
  assert.equal(all.length, 61);
  assert.deepEqual(all[0], all.at(-1));
  const t = .545;
  const back = draw(t, tipAt(t));
  assert.deepEqual(back.slice(0, -1), all.slice(0, 17));
  assert.deepEqual(back.at(-1), tipAt(t));
  assert.deepEqual(draw(2, tipAt(2), 1), all.slice(30));
  assert.deepEqual(draw(2, tipAt(2)), all);
});

test('the built-in recording and a paused pose survive an offline scene round trip', () => {
  const replay = { time: .54, rate: .5, channel: 5, simulated: true };
  const scene = { format: 'RoboLab.scene', version: 1, objects: [], load: E.defaultLoad(),
    joints: pose(E.sample(track, replay.time)), effector: film.effector, csv: film.csv, replay };
  const restored = E.validateScene(JSON.parse(JSON.stringify(scene)));
  assert.ok(presets.isAxial(restored.joints));
  assert.equal(restored.csv, film.csv);
  assert.deepEqual(restored.replay, replay);
  assert.deepEqual(R.forward(restored.joints).segments.at(-1).end, tipAt(replay.time));
});

test('the 3D film mesh follows all six FK axes and the nozzle ends at the drawing point', () => {
  const context = vm.createContext({ THREE, atob });
  for (const file of ['assets/axial-meshes.js', 'studio-axial.js']) {
    vm.runInContext(fs.readFileSync(path.join(__dirname, '..', file), 'utf8'), context);
  }
  const rig = vm.runInContext('StudioAxial', context).build(joints);
  const parts = [];
  rig.root.traverse(mesh => {
    if (!mesh.isMesh) return;
    const { index, attributes, groups } = mesh.geometry;
    assert.equal(groups.reduce((sum, group) => sum + group.count, 0), index.count);
    assert.ok(index.array.every(i => i < attributes.position.count));
    assert.equal(attributes.normal.count, attributes.position.count);
    parts.push(mesh);
  });
  assert.equal(parts.length, 7);
  const nozzle = parts.at(-1);
  nozzle.geometry.computeBoundingBox();
  const offset = nozzle.geometry.boundingBox.max.x;
  assert.ok(Math.abs(offset - joints.at(-1).length) < .001);
  for (const { q } of track.rows) {
    const arm = pose(q);
    rig.pose(arm, '');
    rig.root.updateMatrixWorld(true);
    const { segments } = R.forward(arm);
    segments.forEach(({ origin }, i) => {
      const world = parts[i + 1].getWorldPosition(new THREE.Vector3());
      assert.ok(distance(origin, world.toArray()) < 1e-6);
    });
    const tcp = nozzle.localToWorld(new THREE.Vector3(offset, 0, 0));
    assert.ok(distance(tcp.toArray(), segments.at(-1).end) < .001);
  }
});
