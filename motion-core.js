const Motion = (() => {
  const kinematics = typeof module === 'undefined' ? IK : require('./ik-core.js');
  const sampleCount = 81;
  const radiansToDegrees = 180 / Math.PI;
  const degreesToRadians = Math.PI / 180;
  const epsilon = 1e-8;

  function frameAt(model, start, end, progress) {
    const time = Math.max(0, Math.min(1, progress));
    const weight = time * time * time * (10 + time * (-15 + time * 6));
    const q = start.map((angle, index) => angle + (end[index] - angle) * weight);
    return { q, fk: kinematics.forward(model, q) };
  }

  function checkLimits(solution, start, limits) {
    if (solution.kind === 'unreachable') return { kind: 'unreachable' };
    if (solution.kind === 'approximate') return { kind: 'approximate' };
    if (solution.kind === 'infinite') return { kind: 'ambiguous' };

    const end = solution.q.slice();
    const joints = limits.map(([min, max], index) => {
      const from = start[index] * radiansToDegrees;
      const to = end[index] * radiansToDegrees;
      const clearance = Math.min(Math.min(from, to) - min, max - Math.max(from, to));
      return { index, from, to, min, max, clearance };
    });
    const minimumClearance = Math.min(...joints.map(joint => joint.clearance));
    const violations = joints.filter(joint => joint.clearance < -epsilon);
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

  function equivalentWithinLimits(angle, [min, max]) {
    const degrees = angle * radiansToDegrees;
    const firstTurn = Math.ceil((min - degrees - epsilon) / 360);
    const lastTurn = Math.floor((max - degrees + epsilon) / 360);
    return firstTurn <= lastTurn;
  }

  function planarWorkspacePredicate(model, limits) {
    const [first, second] = model.lengths;
    const [baseLimits, elbowLimits] = limits;
    const minimumSquared = (first - second) ** 2;
    const maximumSquared = (first + second) ** 2;
    return (x, y) => {
      const squared = x * x + y * y;
      if (squared < minimumSquared - epsilon || squared > maximumSquared + epsilon) return false;
      if (first === second && squared < epsilon ** 2) {
        return equivalentWithinLimits(Math.PI, elbowLimits);
      }

      const cosine = Math.max(-1, Math.min(1, (squared - first * first - second * second) / (2 * first * second)));
      const elbow = Math.acos(cosine);
      const targetAngle = Math.atan2(y, x);
      const offset = Math.atan2(second * Math.sin(elbow), first + second * cosine);
      return (equivalentWithinLimits(elbow, elbowLimits) && equivalentWithinLimits(targetAngle - offset, baseLimits)) ||
        (equivalentWithinLimits(-elbow, elbowLimits) && equivalentWithinLimits(targetAngle + offset, baseLimits));
    };
  }

  function planarWorkspaceContours(model, limits) {
    const [first, second] = model.lengths;
    const [[baseMin, baseMax], [elbowMin, elbowMax]] = limits.map(pair => pair.map(degree => degree * degreesToRadians));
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
        // Equal links fully folded into the base give a single point for every base angle.
        if (radius < epsilon || sweep === 0) continue;
        // SVG cannot describe a full circle with one endpoint arc.
        const parts = Math.ceil(Math.abs(sweep) / Math.PI);
        for (let part = 1; part <= parts; part++) {
          const end = point([base + baseSweep * part / parts, elbow + elbowSweep * part / parts]);
          arcs.push({ end, radius, sweep: sweep / parts });
        }
      }
      return { start: point(corners[0]), arcs, closed };
    }

    if (baseMin === baseMax || elbowMin === elbowMax) {
      return [contour([[baseMin, elbowMin], [baseMax, elbowMax]], false)];
    }

    // The endpoint radius is monotone on each side of zero. Reverse the negative
    // elbow branch so both images wind in the same direction where they overlap.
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

    // Sample joint space before applying FK so the projection cannot fill unreachable holes.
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

  return { evaluate, checkLimits, frameAt, planarWorkspaceContours, planarWorkspacePredicate, workspace };
})();
if (typeof module !== 'undefined' && module.exports) module.exports = Motion;
