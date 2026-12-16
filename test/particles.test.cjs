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

test('particle parts carry unit normals, structural rim tags and clippable CAD wires', () => {
  const parts = particles.build(serial(35));
  for (const item of parts) {
    assert.equal(item.normals.length, item.points.length);
    assert.equal(item.edges.length, item.points.length);
    assert.ok(item.wires.length > 0);
    assert.ok(item.edges.includes(1) && item.edges.includes(0));
    for (const normal of item.normals) {
      assert.ok(Math.abs(Math.hypot(...normal) - 1) < 1e-6);
    }
  }
  const cut = { axis: 0, value: 40, reverse: false };
  const reverseCut = { axis: 0, value: 40, reverse: true };
  assert.deepEqual(particles.clipSegment([10, 0, 0], [30, 0, 0], cut), [[10, 0, 0], [30, 0, 0]]);
  assert.equal(particles.clipSegment([50, 0, 0], [80, 0, 0], cut), null);
  assert.deepEqual(particles.clipSegment([20, 4, -2], [60, 4, -2], cut), [[20, 4, -2], [40, 4, -2]]);
  assert.deepEqual(particles.clipSegment([20, 4, -2], [60, 4, -2], reverseCut), [[40, 4, -2], [60, 4, -2]]);
});

test('reciprocating section scan reflects cleanly at both travel bounds', () => {
  const up = particles.advanceScan(92, 1, 0.5, 22);
  assert.equal(up.direction, -1);
  assert.ok(Math.abs(up.progress - 97) < 1e-9);

  const down = particles.advanceScan(5, -1, 0.5, 22);
  assert.equal(down.direction, 1);
  assert.ok(Math.abs(down.progress - 6) < 1e-9);

  const multiBounce = particles.advanceScan(50, 1, 10, 25);
  assert.ok(multiBounce.progress >= 0 && multiBounce.progress <= 100);
  assert.ok(multiBounce.direction === 1 || multiBounce.direction === -1);
});

test('Stewart six-leg section demo slices both outer sleeves and inner piston rods within stroke', () => {
  const demoPose = [20, -15, 250, 15, -12, 18];
  const evaluated = stewart.evaluate(demoPose);
  assert.equal(evaluated.kind, 'valid');
  assert.equal(new Set(evaluated.legs.map(leg => leg.length.toFixed(2))).size, 6);
  const parts = particles.build({ mechanism: { ...evaluated, topology: 'stewart' } });
  const legParts = parts.filter(item => item.id.startsWith('leg-'));
  assert.equal(legParts.length, 6);
  const counts = legParts.map(item => particles.section(item, { axis: 2, value: 162 }).length);
  assert.ok(counts.every(count => count > 0));
  assert.ok(counts.includes(16) && counts.includes(10));
});

test('Stewart particles keep the shared barrel length when the pose changes', () => {
  for (const pose of [stewart.homePose, [20, -15, 250, 15, -12, 18]]) {
    const result = stewart.evaluate(pose);
    assert.equal(result.kind, 'valid');
    const parts = particles.build({ mechanism: { ...result, topology: 'stewart' } });
    for (const [i, leg] of result.legs.entries()) {
      const { barrelEnd } = stewart.legSegments(leg);
      const tube = part(parts, `leg-${i}`);
      // The first two faces cap the barrel in the particle geometry.
      const [baseRing, endRing] = tube.faces;
      const displacement = endRing[0].map((value, axis) => value - baseRing[0][axis]);
      assert.ok(Math.abs(Math.hypot(...displacement) - 168) < 1e-8);
      const center = endRing.reduce((sum, point) => sum.map((value, axis) =>
        value + point[axis] / endRing.length), [0, 0, 0]);
      assert.ok(Math.hypot(...center.map((value, axis) => value - barrelEnd[axis])) < 1e-8);
    }
  }
});

test('isolated particle view renders all three styles and prevents hidden parts from being clicked', () => {
  const fs = require('node:fs');
  const path = require('node:path');
  const vm = require('node:vm');
  const listeners = {};
  const ctx = {
    setTransform() {}, clearRect() {}, beginPath() {}, moveTo() {}, lineTo() {},
    closePath() {}, stroke() {}, fill() {}, arc() {}, rect() {}, roundRect() {},
    setLineDash() {}, strokeText() {}, fillText() {}, save() {}, restore() {},
    measureText: text => ({ width: text.length * 7 }),
    createLinearGradient: () => ({ addColorStop() {} }),
    createRadialGradient: () => ({ addColorStop() {} })
  };
  const canvas = {
    width: 640, height: 480,
    getBoundingClientRect: () => ({ left: 0, top: 0, width: 640, height: 480 }),
    getContext: () => ctx,
    setPointerCapture() {},
    addEventListener(type, fn) { listeners[type] = fn; }
  };
  const sandbox = {
    RobotStudio: studio,
    StudioParticles: particles,
    StewartRobot: stewart,
    window: { devicePixelRatio: 1, matchMedia: () => ({ matches: true }) },
    ResizeObserver: class { observe() {} },
    performance: { now: () => 0 },
    requestAnimationFrame: () => 1,
    cancelAnimationFrame() {}
  };
  vm.runInNewContext(fs.readFileSync(path.join(__dirname, '../studio-view.js'), 'utf8'), sandbox);
  const selections = [];
  const view = sandbox.createStudioView(canvas, () => {}, key => selections.push(key));

  const evaluated = stewart.evaluate([20, -15, 250, 15, -12, 18]);
  const scene = { chains: [], mechanism: { ...evaluated, topology: 'stewart' } };
  const parts = particles.build(scene);
  const ranges = particles.bounds(parts);
  const cut = { axis: 2, value: 162, reverse: false, ranges };

  for (const style of ['surface', 'blueprint', 'nebula']) {
    view.update(scene, true, 'leg-0', null, { parts, style, cut, isolated: false });
  }

  // Click sweep across the canvas in full-machine mode to locate a pixel that hits a part other than leg-0
  let otherClick = null;
  outer: for (let y = 80; y <= 400; y += 16) {
    for (let x = 120; x <= 520; x += 16) {
      selections.length = 0;
      listeners.pointerdown({ isPrimary: true, button: 0, pointerId: 1, clientX: x, clientY: y });
      listeners.pointerup({ isPrimary: true, button: 0, pointerId: 1, clientX: x, clientY: y });
      if (selections[0] && selections[0] !== 'leg-0') {
        otherClick = { x, y, id: selections[0] };
        break outer;
      }
    }
  }
  assert.ok(otherClick, 'expected to find a clickable non-leg-0 part in full view');

  // Isolate leg-0 and click the exact pixel of the now-hidden part: it must NOT be selected
  view.setParticleDisplay({ style: 'surface', cut, isolated: true });
  selections.length = 0;
  listeners.pointerdown({ isPrimary: true, button: 0, pointerId: 1, clientX: otherClick.x, clientY: otherClick.y });
  listeners.pointerup({ isPrimary: true, button: 0, pointerId: 1, clientX: otherClick.x, clientY: otherClick.y });
  assert.ok(!selections.includes(otherClick.id), 'hidden part must never be hit-selected while isolated');

  // Restore full machine and verify that clicking the exact same pixel selects otherClick.id again
  view.setParticleDisplay({ style: 'surface', cut, isolated: false });
  selections.length = 0;
  listeners.pointerdown({ isPrimary: true, button: 0, pointerId: 1, clientX: otherClick.x, clientY: otherClick.y });
  listeners.pointerup({ isPrimary: true, button: 0, pointerId: 1, clientX: otherClick.x, clientY: otherClick.y });
  assert.equal(selections[0], otherClick.id);

  const overlapPart = (id, color, center) => ({
    id, label: id, color, center, points: [center], normals: [[0, -1, 0]],
    edges: [0], wires: [], separation: [0, 0, 0]
  });
  const front = overlapPart('front', '#00ff00', [0.45, -100, 0]);
  const rear = overlapPart('rear', '#ff0000', [0, 100, 0]);
  view.update(scene, true, '', null, { parts: [front, rear], style: 'surface' });
  view.orient('front');
  selections.length = 0;
  listeners.pointerdown({ isPrimary: true, button: 0, pointerId: 1, clientX: 319.6, clientY: 240 });
  listeners.pointerup({ isPrimary: true, button: 0, pointerId: 1, clientX: 319.6, clientY: 240 });
  assert.deepEqual(selections, ['front']);
});
