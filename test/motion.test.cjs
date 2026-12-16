const assert = require('node:assert/strict');
const test = require('node:test');
const IK = require('../ik-core.js');
const Motion = require('../motion-core.js');

const planar = { mode: 'planar', count: 2, lengths: [160, 110], axes: ['Z', 'Z'] };
const radians = value => value * Math.PI / 180;
const start = [25, -60].map(radians);
const limits = [[-110, 110], [-135, 135]];
const normalTarget = [150, 125, 0];
const spatial = {
  mode: 'spatial', count: 6, lengths: [160, 110, 90, 80, 70, 60],
  axes: ['Z', 'Y', 'Y', 'X', 'Y', 'Z']
};
const spatialStart = [25, -60, 22, 0, 0, 0].map(radians);
const spatialLimits = [...limits, ...Array.from({ length: 4 }, () => [-150, 150])];

test('both analytical branches retain exact forward solutions', () => {
  const a = IK.solve(planar, normalTarget, 'a');
  const b = IK.solve(planar, normalTarget, 'b');
  assert.equal(a.kind, 'solved');
  assert.equal(b.kind, 'solved');
  assert.ok(a.q[1] < 0 && b.q[1] > 0);
  assert.ok(a.residual < 1e-8 && b.residual < 1e-8);
});

test('normal preset previews a bounded path with exact endpoints', () => {
  const answer = IK.solve(planar, normalTarget, 'a');
  const plan = Motion.evaluate(planar, answer, start, limits);
  assert.equal(plan.kind, 'ready');
  assert.equal(plan.points.length, 81);
  assert.ok(plan.minimumClearance > 35);
  assert.ok(plan.distance > 0);
  for (let sample = 0; sample <= 100; sample++) {
    const frame = Motion.frameAt(planar, start, plan.end, sample / 100);
    frame.q.forEach((angle, index) => {
      assert.ok(angle >= radians(limits[index][0]) && angle <= radians(limits[index][1]));
    });
  }
  const end = Motion.frameAt(planar, start, plan.end, 1);
  assert.ok(Math.hypot(...end.fk.position.map((coordinate, index) => coordinate - normalTarget[index])) < 1e-8);
});

test('an exact target solution can still violate a joint limit', () => {
  const answer = IK.solve(planar, [-170, 80, 0], 'a');
  const plan = Motion.evaluate(planar, answer, start, limits);
  assert.equal(answer.kind, 'solved');
  assert.equal(plan.kind, 'limit');
  assert.equal(plan.violations[0].index, 0);
  assert.equal(plan.points, undefined);
});

test('both start and end limits count, including equality on a limit', () => {
  const answer = IK.solve(planar, normalTarget, 'a');
  const inBounds = Motion.evaluate(planar, answer, start, [[25, 110], limits[1]]);
  const blocked = Motion.evaluate(planar, answer, start, [[26, 110], limits[1]]);
  assert.equal(inBounds.kind, 'ready');
  assert.ok(inBounds.minimumClearance < 1e-8);
  assert.equal(blocked.kind, 'limit');
});

test('unreachable targets and continuous legal pose families block playback', () => {
  const far = IK.solve(planar, [295, 75, 0], 'a');
  const folded = IK.solve({ ...planar, lengths: [100, 100] }, [0, 0, 0], 'a');
  assert.equal(Motion.evaluate(planar, far, start, limits).kind, 'unreachable');
  assert.equal(Motion.checkLimits(folded, start, [limits[0], [-180, 180]]).kind, 'ambiguous');
  assert.equal(Motion.evaluate(planar, { kind: 'approximate' }, start, limits).kind, 'approximate');
});

test('folded origin retains its geometric family and counts legal poses for both branches', () => {
  const model = { ...planar, lengths: [100, 100] };
  const origin = [0, 0, 0];
  const foldedStart = [25, -180].map(radians);
  const cases = [
    { bounds: [[25, 25], [-135, 135]], legalPoses: 'none', trajectory: 'limit' },
    { bounds: [[25, 25], [-180, -180]], legalPoses: 'one', trajectory: 'ready' },
    { bounds: [[25, 25], [-180, 180]], legalPoses: 'one', trajectory: 'ready' },
    { bounds: [[20, 35], [-180, -180]], legalPoses: 'continuous', trajectory: 'ambiguous' }
  ];
  for (const { bounds, legalPoses, trajectory } of cases) {
    assert.equal(Motion.planarWorkspacePredicate(model, bounds)(0, 0), legalPoses !== 'none');
    for (const branch of ['a', 'b']) {
      const answer = IK.solve(model, origin, branch, { start: foldedStart, limits: bounds });
      const plan = Motion.evaluate(model, answer, foldedStart, bounds);
      assert.equal(answer.kind, 'infinite');
      assert.equal(answer.legalPoses, legalPoses);
      assert.equal(plan.kind, trajectory);
      if (trajectory === 'ready') {
        assert.deepEqual(answer.q, foldedStart);
        assert.equal(plan.distance, 0);
      }
    }
  }
});

test('locked straight and folded elbows accept FK endpoints at several base angles', () => {
  for (const model of [planar, { ...planar, lengths: [110, 160] }]) {
    for (const base of [-175, -71, 5, 124, 180]) {
      for (const elbow of [0, -180, 180]) {
        const q = [base, elbow].map(radians);
        const bounds = [[base, base], [elbow, elbow]];
        const evaluate = Motion.planarWorkspacePredicate(model, bounds);
        const target = IK.forward(model, q).position;
        assert.equal(evaluate(...target), true, `J1=${base}, J2=${elbow}`);
        for (const branch of ['a', 'b']) {
          const answer = IK.solve(model, target, branch, { start: q, limits: bounds });
          const trajectory = Motion.evaluate(model, answer, q, bounds);
          assert.equal(trajectory.kind, 'ready');
          assert.ok(trajectory.distance < 1e-9);
          assert.ok(answer.residual < 1e-9);
        }
        for (const radialOffset of [-1e-7, 1e-7]) {
          const radius = Math.hypot(...target);
          const nearby = target.map(component => component * (1 + radialOffset / radius));
          assert.equal(evaluate(...nearby), false);
          const answer = IK.solve(model, nearby, 'a', { start: q, limits: bounds });
          assert.notEqual(Motion.checkLimits(answer, q, bounds).kind, 'ready');
        }
      }
    }
  }
});

test('an unreachable target uses the supplied start for FK and Jacobian', () => {
  for (const q of [start, [-63, 42].map(radians)]) {
    const target = [295, 75, 0];
    const answer = IK.solve(planar, target, 'a', { start: q });
    const fk = IK.forward(planar, q);
    assert.equal(answer.kind, 'unreachable');
    assert.equal(answer.residual, null);
    assert.deepEqual(answer.q, q);
    assert.deepEqual(answer.fk, fk);
    assert.deepEqual(answer.jacobian, IK.jacobian(planar, fk));
  }
});

test('spatial mode uses the existing numerical IK and forward chain', () => {
  const model = { mode: 'spatial', count: 3, lengths: [160, 110, 90], axes: ['Z', 'Y', 'Y'] };
  const initial = [20, -35, 48].map(radians);
  const target = IK.forward(model, initial).position;
  const answer = IK.solve(model, target, 'a');
  const plan = Motion.evaluate(model, answer, initial, Array.from({ length: 3 }, () => [-180, 180]));
  assert.equal(answer.method, 'numeric');
  assert.ok(answer.residual < 0.25);
  assert.equal(plan.kind, 'ready');
  assert.equal(plan.points[80].length, 3);
});

test('bounded numerical IK chooses a legal solution for a known reachable target', () => {
  const witness = [-3.778, -39.111, 57.222, 9.333, -23.778, -10].map(radians);
  const target = IK.forward(spatial, witness).position;
  const options = { start: spatialStart, limits: spatialLimits };
  const a = IK.solve(spatial, target, 'a', options);
  const b = IK.solve(spatial, target, 'b', options);
  assert.ok(a.q[1] < 0 && b.q[1] > 0);
  for (const answer of [a, b]) {
    assert.equal(answer.kind, 'solved');
    assert.ok(answer.residual < 0.25);
    assert.equal(Motion.evaluate(spatial, answer, spatialStart, spatialLimits).kind, 'ready');
  }
});

test('nearby reachable spatial targets retain a continuous legal configuration', () => {
  let reference;
  for (let index = 0; index < 136; index++) {
    const t = index / 135;
    const witness = [-10 + 20*t, -50 + 35*t, 65 - 25*t, 30*t, -30 + 20*t, -10].map(radians);
    const target = IK.forward(spatial, witness).position;
    const answer = IK.solve(spatial, target, 'a', { start: spatialStart, limits: spatialLimits, reference });
    assert.equal(answer.kind, 'solved', `target ${index}`);
    assert.ok(answer.residual < 0.25, `target ${index}`);
    answer.q.forEach((angle, joint) => {
      const [min, max] = spatialLimits[joint].map(radians);
      assert.ok(angle >= min && angle <= max, `target ${index}, J${joint + 1} limits`);
      if (reference) assert.ok(Math.abs(angle - reference[joint]) < radians(30), `target ${index}, J${joint + 1} continuity`);
    });
    reference = answer.q;
  }
});

test('equivalent half-turn angles respect asymmetric limits without switching the analytical branch', () => {
  const asymmetric = [[-180, 100], limits[1]];
  const answer = IK.solve(planar, [-270, 0, 0], 'a', { start, limits: asymmetric });
  assert.equal(answer.q[0], -Math.PI);
  assert.ok(answer.residual < 1e-8);
  assert.equal(Motion.evaluate(planar, answer, start, asymmetric).kind, 'ready');
  const scenario = IK.solve(planar, [-170, 80, 0], 'a', { start, limits });
  assert.equal(Motion.evaluate(planar, scenario, start, limits).kind, 'limit');
});

test('spatial chains of parallel axes reject targets outside their geometric subspace before iterating', () => {
  for (const [axis, target] of [ ['X', [550, 0, 0]], ['Y', [200, 50, 0]], ['Z', [200, 0, 50]] ]) {
    const model = { ...spatial, axes: Array(6).fill(axis) };
    const answer = IK.solve(model, target, 'a');
    assert.equal(answer.kind, 'unreachable', axis);
    assert.equal(answer.iterations, 0, axis);
    assert.equal(answer.q.length, model.count);
    assert.equal(answer.seed.length, model.count);
  }
});

test('the full planar workspace has the exact inner and outer radii', () => {
  const contains = Motion.planarWorkspacePredicate(planar, [[-180, 180], [-180, 180]]);
  assert.equal(contains(49.99, 0), false);
  assert.equal(contains(50, 0), true);
  assert.equal(contains(-270, 0), true);
  assert.equal(contains(270.01, 0), false);
});

test('the planar workspace cuts angular limits using either elbow solution', () => {
  const contains = Motion.planarWorkspacePredicate(planar, limits);
  assert.equal(contains(-260, 0), false); // Both elbow choices require a base angle past ±110°.
  assert.equal(contains(70, 0), false); // Folding this tightly requires more than ±135° at J2.
  assert.equal(contains(150, 125), true);
  for (const elbow of [-60, 60]) {
    const [x, y] = IK.forward(planar, [20, elbow].map(radians)).position;
    const matching = Motion.planarWorkspacePredicate(planar, [[19, 21], [elbow - 1, elbow + 1]]);
    const other = Motion.planarWorkspacePredicate(planar, [[19, 21], [-elbow - 1, -elbow + 1]]);
    assert.equal(matching(x, y), true);
    assert.equal(other(x, y), false);
  }
});

test('the planar workspace handles equivalent half-turns and the folded origin', () => {
  const contains = Motion.planarWorkspacePredicate(planar, [[-180, 100], [0, 0]]);
  assert.equal(contains(-270, 0), true);
  const equalLinks = { ...planar, lengths: [100, 100] };
  const folded = Motion.planarWorkspacePredicate(equalLinks, [[20, 20], [-180, -180]]);
  const stopsShort = Motion.planarWorkspacePredicate(equalLinks, [[20, 20], [-179, 179]]);
  assert.equal(folded(0, 0), true);
  assert.equal(stopsShort(0, 0), false);
});

function contourArea(contour) {
  // Sum the chord area and signed circular segment for each arc.
  let from = contour.start, area = 0;
  for (const { end, radius, sweep } of contour.arcs) {
    area += (from[0] * end[1] - from[1] * end[0] + radius * radius * (sweep - Math.sin(sweep))) / 2;
    from = end;
  }
  return area;
}

test('planar workspace boundaries join the true joint-limit endpoints with same-winding arcs', () => {
  const bounds = [[-40, 120], [-173, 93]];
  const contours = Motion.planarWorkspaceContours(planar, bounds);
  assert.equal(contours.length, 2);
  const baseSpan = radians(160);
  const endpoint = (base, elbow) => IK.forward(planar, [base, elbow].map(radians)).position.slice(0, 2);
  function withinTolerance(actual, expected) {
    assert.ok(Math.hypot(actual[0] - expected[0], actual[1] - expected[1]) < 1e-8);
  }
  for (const [index, contour] of contours.entries()) {
    const elbow = bounds[1][index];
    assert.equal(contour.closed, true);
    assert.equal(contour.arcs.length, 4);
    withinTolerance(contour.start, endpoint(-40, Math.min(elbow, 0)));
    withinTolerance(contour.arcs.at(-1).end, contour.start);
    assert.ok(contour.arcs.some(arc => Math.abs(arc.radius - 110) < 1e-8 &&
      Math.abs(arc.sweep - radians(Math.abs(elbow))) < 1e-8));
    // On each elbow branch, the Jacobian integral gives the exact enclosed area.
    const expected = 160 * 110 * baseSpan * (1 - Math.cos(radians(elbow)));
    assert.ok(Math.abs(contourArea(contour) - expected) < 1e-8);
  }
});

test('full turns preserve the circular hole and the equal-link collapse', () => {
  const bounds = [[-180, 180], [-180, 180]];
  for (const lengths of [[160, 110], [110, 160], [100, 100]]) {
    const [first, second] = lengths;
    const contours = Motion.planarWorkspaceContours({ ...planar, lengths }, bounds);
    assert.equal(contours.length, 2);
    const area = Math.PI * ((first + second) ** 2 - (first - second) ** 2);
    for (const contour of contours) {
      assert.ok(Math.abs(contourArea(contour) - area) < 1e-8);
      assert.ok(contour.arcs.every(({ radius, sweep }) => radius > 0 && Math.abs(sweep) <= Math.PI));
      if (first === second) assert.ok(contour.arcs.some(({ end }) => Math.hypot(...end) < 1e-8));
    }
  }
});

test('fixed planar joints produce only their exact arc or point', () => {
  const [fixedBase] = Motion.planarWorkspaceContours(planar, [[90, 90], [-180, 180]]);
  assert.equal(fixedBase.closed, false);
  assert.deepEqual(fixedBase.arcs.map(({ radius, sweep }) => [radius, sweep]), [[110, Math.PI], [110, Math.PI]]);
  assert.ok(Math.hypot(fixedBase.start[0], fixedBase.start[1] - 50) < 1e-8);
  assert.ok(Math.hypot(fixedBase.arcs[0].end[0], fixedBase.arcs[0].end[1] - 270) < 1e-8);

  const [fixedElbow] = Motion.planarWorkspaceContours(planar, [[0, 90], [0, 0]]);
  assert.equal(fixedElbow.closed, false);
  assert.equal(fixedElbow.arcs.length, 1);
  assert.equal(fixedElbow.arcs[0].radius, 270);
  assert.ok(Math.hypot(fixedElbow.arcs[0].end[0], fixedElbow.arcs[0].end[1] - 270) < 1e-8);

  const [folded] = Motion.planarWorkspaceContours({ ...planar, lengths: [100, 100] }, [[0, 45], [-180, -180]]);
  assert.equal(folded.closed, false);
  assert.deepEqual(folded.arcs, []);
  assert.ok(Math.hypot(...folded.start) < 1e-8);
});

test('planar radial bounds use the elbow limits on either side of zero', () => {
  const radiusAt = elbow => Math.hypot(...IK.forward(planar, [0, radians(elbow)]).position);
  for (const elbowLimits of [[-135, 135], [30, 135], [-130, -50], [45, 45]]) {
    const [min, max] = Motion.planarRadialRange(planar, [[-20, 15], elbowLimits]);
    const lo = Math.max(elbowLimits[0], Math.min(0, elbowLimits[1]));
    assert.ok(Math.abs(min - radiusAt(Math.max(...elbowLimits.map(Math.abs)))) < 1e-9);
    assert.ok(Math.abs(max - radiusAt(lo)) < 1e-9);
  }
});

test('a planar single joint draws its exact limited arc, or a point when locked', () => {
  const model = { ...planar, count: 1, lengths: [100, 110] };
  const [arc] = Motion.planarWorkspaceContours(model, [[0, 90]]);
  assert.deepEqual(Motion.planarRadialRange(model, [[0, 90]]), [100, 100]);
  assert.deepEqual(arc.start, [100, 0]);
  assert.equal(arc.arcs.length, 1);
  assert.equal(arc.arcs[0].sweep, Math.PI / 2);
  assert.ok(Math.hypot(arc.arcs[0].end[0], arc.arcs[0].end[1] - 100) < 1e-9);
  const [locked] = Motion.planarWorkspaceContours(model, [[90, 90]]);
  assert.deepEqual(locked.arcs, []);
  assert.ok(Math.hypot(locked.start[0], locked.start[1] - 100) < 1e-9);
});

test('the workspace samples a limited one-link arc and its boundary configurations', () => {
  const model = { mode: 'planar', count: 1, lengths: [100], axes: ['Z'] };
  const points = Motion.workspace(model, [[0, 90]]);
  assert.ok(points.length > 100);
  assert.deepEqual(points[0], [100, 0, 0]);
  assert.ok(points.some(([x, y]) => Math.abs(x) < 1e-8 && y > 99.99));
  for (const [x, y, z] of points) {
    assert.ok(x >= -1e-8 && y >= -1e-8 && Math.abs(Math.hypot(x, y) - 100) < 1e-8);
    assert.equal(z, 0);
  }
});

test('workspace samples reflect actual spatial axes and locked joints', () => {
  const model = { mode: 'spatial', count: 3, lengths: [160, 110, 90], axes: ['Z', 'Y', 'Y'] };
  const volume = Motion.workspace(model, spatialLimits);
  assert.deepEqual(Motion.workspace(model, spatialLimits), volume);
  assert.ok(volume.some(point => point[2] > 10) && volume.some(point => point[2] < -10));

  const planarAxes = Motion.workspace({ ...model, axes: ['Z', 'Z', 'Z'] }, spatialLimits);
  assert.ok(planarAxes.length > 100 && planarAxes.every(point => point[2] === 0));

  const fixed = [35, 15, -25];
  const configured = fixed.map(angle => [angle, angle]);
  assert.deepEqual(Motion.workspace(model, configured), [IK.forward(model, fixed.map(radians)).position]);
});
