const Motion = (() => {
  const kinematics = typeof module === 'undefined' ? IK : require('./ik-core.js');
  const sampleCount = 81;
  const radiansToDegrees = 180 / Math.PI;
  const degreesToRadians = Math.PI / 180;
  const epsilon = 1e-8;

  function quinticWeights(progress) {
    const t = Math.max(0, Math.min(1, progress));
    const t2 = t * t;
    const t3 = t2 * t;
    const s = t3 * (10 + t * (-15 + t * 6));
    const sd = 30 * t2 * (1 - 2 * t + t2);
    const sdd = 60 * t * (1 - 3 * t + 2 * t2);
    return { t, s, sd, sdd };
  }

  function frameAt(model, start, end, progress) {
    const { s } = quinticWeights(progress);
    const q = start.map((angle, index) => angle + (end[index] - angle) * s);
    return { q, fk: kinematics.forward(model, q) };
  }

  function kinematicsProfile(start, end, durationSeconds = 2.4, count = sampleCount) {
    const T = Math.max(0.1, durationSeconds);
    const samples = [];
    for (let index = 0; index < count; index++) {
      const progress = index / (count - 1);
      const { s, sd, sdd } = quinticWeights(progress);
      const qDeg = start.map((a, i) => (a + (end[i] - a) * s) * radiansToDegrees);
      const qdDeg = start.map((a, i) => ((end[i] - a) * sd / T) * radiansToDegrees);
      const qddDeg = start.map((a, i) => ((end[i] - a) * sdd / (T * T)) * radiansToDegrees);
      samples.push({ progress, time: progress * T, qDeg, qdDeg, qddDeg });
    }
    return samples;
  }

  function checkLimits(solution, start, limits) {
    if (solution.kind === 'unreachable') return { kind: 'unreachable' };
    if (solution.kind === 'approximate') return { kind: 'approximate' };
    let end = solution.q.slice();
    if (solution.kind === 'infinite') {
      const folded = kinematics.foldedPlanarPose(limits.map(pair => pair.map(value => value * degreesToRadians)), start);
      if (folded.legalPoses === 'continuous') return { kind: 'ambiguous' };
      end = folded.q;
    }

    const joints = limits.map(([min, max], index) => {
      const from = start[index] * radiansToDegrees;
      const to = end[index] * radiansToDegrees;
      const clearance = Math.min(Math.min(from, to) - min, max - Math.max(from, to));
      return { index, from, to, min, max, clearance };
    });
    const minimumClearance = Math.min(...joints.map(joint => joint.clearance));
    const violations = joints.filter(joint => joint.clearance < -kinematics.jointLimitToleranceDeg);
    if (violations.length) return { kind: 'limit', joints, minimumClearance, violations };

    return { kind: 'ready', start, end, joints, minimumClearance: Math.max(0, minimumClearance) };
  }

  function evaluate(model, solution, start, limits) {
    // Each joint moves monotonically between its endpoints, so endpoint
    // clearance bounds the entire trajectory. Samples are for visualization.
    const assessment = checkLimits(solution, start, limits);
    if (assessment.kind !== 'ready') return assessment;
    const points = Array.from({ length: sampleCount }, (_, index) =>
      frameAt(model, start, assessment.end, index / (sampleCount - 1)).fk.position);
    const distance = points.slice(1).reduce((total, point, index) =>
      total + Math.hypot(...point.map((value, axis) => value - points[index][axis])), 0);
    return { ...assessment, points, distance };
  }

  function evaluateCartesian(model, start, target, branch, limits, steps = 41) {
    const startPos = kinematics.forward(model, start).position;
    const points = [];
    const jointPath = [];
    let reference = start.slice();
    let blockedAt = -1;
    for (let i = 0; i < steps; i++) {
      const { s } = quinticWeights(i / (steps - 1));
      const p = startPos.map((v, axis) => v + ((target[axis] ?? 0) - v) * s);
      const sol = kinematics.solve(model, p, branch, { start, limits, reference });
      const check = checkLimits(sol, reference, limits);
      if (sol.kind !== 'solved' || check.kind !== 'ready') {
        blockedAt = i;
        break;
      }
      reference = sol.q.slice();
      points.push(sol.fk.position);
      jointPath.push(sol.q.slice());
    }
    const distance = points.slice(1).reduce((total, pt, idx) =>
      total + Math.hypot(...pt.map((v, axis) => v - points[idx][axis])), 0);
    return {
      kind: blockedAt === -1 ? 'ready' : 'blocked',
      blockedAt,
      points,
      jointPath,
      distance
    };
  }

  function planarWorkspacePredicate(model, limits) {
    const bounds = limits.map(pair => pair.map(value => value * degreesToRadians));
    return (x, y) => ['a', 'b'].some(branch =>
      kinematics.analyticalTwoLink(model, [x, y], branch, bounds).withinLimits);
  }

  function planarRadialRange(model, limits) {
    const [first, second] = model.lengths;
    if (model.count === 1) return [first, first];
    const [min, max] = limits[1];
    const closest = Math.max(min, Math.min(0, max));
    const farthest = Math.max(Math.abs(min), Math.abs(max));
    const radius = degrees => {
      const elbow = degrees * degreesToRadians;
      return Math.hypot(first + second * Math.cos(elbow), second * Math.sin(elbow));
    };
    return [radius(farthest), radius(closest)];
  }

  function splitArc(radius, sweep, pointAt) {
    const parts = Math.ceil(Math.abs(sweep) / Math.PI);
    return Array.from({ length: parts }, (_, i) => ({
      end: pointAt((i + 1) / parts), radius, sweep: sweep / parts
    }));
  }

  function planarWorkspaceContours(model, limits) {
    const [first, second] = model.lengths;
    const [[baseMin, baseMax], elbowLimits] = limits.map(pair => pair.map(degree => degree * degreesToRadians));
    if (model.count === 1) {
      const point = angle => [first * Math.cos(angle), first * Math.sin(angle)];
      const sweep = baseMax - baseMin;
      return [{ start: point(baseMin), arcs: splitArc(first, sweep, t => point(baseMin + t * sweep)), closed: false }];
    }
    const [elbowMin, elbowMax] = elbowLimits;
    const point = ([base, elbow]) => [
      first * Math.cos(base) + second * Math.cos(base + elbow),
      first * Math.sin(base) + second * Math.sin(base + elbow)
    ];

    function contour(corners, closed) {
      const arcs = [];
      for (let index = 1; index < corners.length; index++) {
        const [base, elbow] = corners[index - 1];
        const [nextBase, nextElbow] = corners[index];
        const baseSweep = nextBase - base, elbowSweep = nextElbow - elbow;
        const sweep = baseSweep + elbowSweep;
        const radius = baseSweep
          ? Math.hypot(first + second * Math.cos(elbow), second * Math.sin(elbow))
          : second;
        if (radius < epsilon || sweep === 0) continue;
        arcs.push(...splitArc(radius, sweep, t => point([base + baseSweep * t, elbow + elbowSweep * t])));
      }
      return { start: point(corners[0]), arcs, closed };
    }

    if (baseMin === baseMax || elbowMin === elbowMax) {
      return [contour([[baseMin, elbowMin], [baseMax, elbowMax]], false)];
    }

    const branches = [[elbowMin, Math.min(0, elbowMax)], [Math.max(0, elbowMin), elbowMax]];
    return branches.filter(([min, max]) => min < max).map(([min, max]) => {
      const corners = [[baseMin, min], [baseMax, min], [baseMax, max], [baseMin, max], [baseMin, min]];
      return contour(max <= 0 ? corners.reverse() : corners, true);
    });
  }

  function halton(index, base) {
    let value = 0, weight = 1;
    while (index > 0) {
      weight /= base;
      value += (index % base) * weight;
      index = Math.floor(index / base);
    }
    return value;
  }

  function workspace(model, limits) {
    const bounds = limits.slice(0, model.count);
    const degreesOfFreedom = bounds.filter(([min, max]) => min < max).length;
    const points = new Map();
    const add = angles => {
      const point = kinematics.forward(model, angles.map(degree => degree * degreesToRadians)).position;
      const key = point.map(coordinate => Math.round(coordinate * 1e4)).join(',');
      points.set(key, point);
    };
    add(bounds.map(([min, max]) => Math.max(min, Math.min(max, 0))));
    if (degreesOfFreedom === 0) return [...points.values()];

    const bases = [2, 3, 5, 7, 11, 13];
    const samples = degreesOfFreedom === 1 ? 180 : 1500;
    for (let sample = 0; sample <= samples; sample++) {
      add(bounds.map(([min, max], joint) => {
        const fraction = degreesOfFreedom === 1 ? sample / samples : halton(sample, bases[joint]);
        return min + (max - min) * fraction;
      }));
    }
    for (let corner = 0; corner < 2 ** model.count; corner++) {
      add(bounds.map((pair, joint) => pair[(corner >> joint) & 1]));
    }
    return [...points.values()];
  }

  return {
    evaluate, evaluateCartesian, checkLimits, frameAt, kinematicsProfile,
    planarRadialRange, planarWorkspaceContours, planarWorkspacePredicate, workspace
  };
})();
if (typeof module !== 'undefined' && module.exports) module.exports = Motion;
