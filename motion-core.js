const Motion = (() => {
  const kinematics = typeof module === 'undefined' ? IK : require('./ik-core.js');
  const sampleCount = 81;
  const radiansToDegrees = 180 / Math.PI;
  const epsilon = 1e-8;

  function frameAt(model, start, end, progress) {
    const time = Math.max(0, Math.min(1, progress));
    const weight = time * time * time * (10 + time * (-15 + time * 6));
    const q = start.map((angle, index) => angle + (end[index] - angle) * weight);
    return { q, fk: kinematics.forward(model, q) };
  }

  function evaluate(model, solution, start, limits) {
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

    // Each joint moves monotonically between its endpoints, so endpoint
    // clearance bounds the entire trajectory. Samples are for visualization.
    const points = Array.from({ length: sampleCount }, (_, index) =>
      frameAt(model, start, end, index / (sampleCount - 1)).fk.position);
    const distance = points.slice(1).reduce((total, point, index) =>
      total + Math.hypot(...point.map((value, axis) => value - points[index][axis])), 0);
    return { kind: 'ready', start, end, joints, minimumClearance: Math.max(0, minimumClearance), points, distance };
  }

  return { evaluate, frameAt };
})();
if (typeof module !== 'undefined' && module.exports) module.exports = Motion;
