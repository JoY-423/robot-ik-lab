/* Stewart platform inverse kinematics. Distances are millimetres, input angles are degrees. */
const StewartRobot = (() => {
  const radians = Math.PI / 180;
  const baseRadius = 150;
  const platformRadius = 95;
  const pairHalfAngle = 12;
  const stroke = Object.freeze([210, 320]);
  const homePose = Object.freeze([0, 0, 250, 0, 0, 0]);
  const poseRanges = Object.freeze([
    [-120, 120], [-120, 120], [160, 350], [-30, 30], [-30, 30], [-45, 45]
  ].map(range => Object.freeze(range)));
  const baseAngles = [];
  const platformAngles = [];
  for (const center of [0, 120, 240]) {
    // Each lower pair connects to the inner anchors of its two neighbouring upper pairs.
    baseAngles.push(center - pairHalfAngle, center + pairHalfAngle);
    platformAngles.push(center - 60 + pairHalfAngle, center + 60 - pairHalfAngle);
  }

  function radialPoints(radius, angles) {
    return angles.map(angle => [radius * Math.cos(angle * radians), radius * Math.sin(angle * radians), 0]);
  }

  const baseAnchors = radialPoints(baseRadius, baseAngles);
  const platformAnchors = radialPoints(platformRadius, platformAngles);
  const fixedOutline = radialPoints(baseRadius + 18, baseAngles);
  const localPlatformOutline = radialPoints(platformRadius + 12, platformAngles);

  function orientation([roll, pitch, yaw]) {
    const [sr, sp, sy] = [roll, pitch, yaw].map(angle => Math.sin(angle * radians));
    const [cr, cp, cy] = [roll, pitch, yaw].map(angle => Math.cos(angle * radians));
    return [
      [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
      [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
      [-sp, cp * sr, cp * cr]
    ];
  }

  function transform(rotation, translation, point) {
    return rotation.map((row, axis) =>
      translation[axis] + row[0] * point[0] + row[1] * point[1] + row[2] * point[2]
    );
  }

  function legLength(base, mount) {
    return Math.hypot(mount[0] - base[0], mount[1] - base[1], mount[2] - base[2]);
  }

  function withinStroke(length) {
    return length >= stroke[0] - 1e-8 && length <= stroke[1] + 1e-8;
  }

  function legSegments({ base, mount, length }) {
    const barrelLength = 0.8 * stroke[0];
    const shaftLength = stroke[1] - barrelLength + 20;
    const pointAt = distance => base.map((value, axis) => value + (mount[axis] - value) * distance / length);
    return { barrelEnd: pointAt(barrelLength), shaftStart: pointAt(length - shaftLength) };
  }

  function evaluate(pose = homePose) {
    const center = pose.slice(0, 3);
    const rotation = orientation(pose.slice(3));
    const legs = baseAnchors.map((anchor, index) => {
      const base = anchor.slice();
      const mount = transform(rotation, center, platformAnchors[index]);
      const length = legLength(base, mount);
      return { base, mount, length, withinStroke: withinStroke(length) };
    });
    const platformAboveBase = legs.every(leg => leg.mount[2] > 0);
    const kind = platformAboveBase && legs.every(leg => leg.withinStroke) ? 'valid' : 'unreachable';
    return {
      kind, center, rotation, legs,
      baseOutline: fixedOutline.map(point => point.slice()),
      platformOutline: localPlatformOutline.map(point => transform(rotation, center, point))
    };
  }

  function workspace(pose = homePose) {
    const rotation = orientation(pose.slice(3));
    const mountOffsets = platformAnchors.map(point => transform(rotation, [0, 0, 0], point));
    const [xs, ys, zs] = poseRanges.slice(0, 3).map(([min, max]) =>
      Array.from({ length: 11 }, (_, index) => min + (max - min) * index / 10)
    );
    const points = [];
    for (const x of xs) {
      for (const y of ys) {
        for (const z of zs) {
          const feasible = mountOffsets.every(([dx, dy, dz], index) =>
            z + dz > 0 && withinStroke(legLength(baseAnchors[index], [x + dx, y + dy, z + dz]))
          );
          if (feasible) points.push([x, y, z]);
        }
      }
    }
    return { kind: 'sampled', points };
  }

  return { evaluate, workspace, legSegments, homePose, poseRanges, stroke };
})();
if (typeof module !== 'undefined' && module.exports) module.exports = StewartRobot;
