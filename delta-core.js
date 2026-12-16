const DeltaRobot = (() => {
  const geometry = Object.freeze({
    baseHeight: 360,
    baseRadius: 112,
    platformRadius: 36,
    upperLength: 108,
    rodLength: 212,
    halfRodSpacing: 11,
    angleRange: Object.freeze([-30, 70]),
    homeAngles: Object.freeze([25, 25, 25])
  });
  const radians = Math.PI / 180;
  const degrees = 180 / Math.PI;
  const epsilon = 1e-8;
  const add = (a, b) => a.map((value, index) => value + b[index]);
  const subtract = (a, b) => a.map((value, index) => value - b[index]);
  const scale = (vector, factor) => vector.map(value => value * factor);
  const dot = (a, b) => a.reduce((sum, value, index) => sum + value * b[index], 0);
  const cross = ([x, y, z], [u, v, w]) => [y * w - z * v, z * u - x * w, x * v - y * u];
  const norm = vector => Math.hypot(...vector);
  const stations = Array.from({ length: 3 }, (_, index) => {
    const angle = index * 2 * Math.PI / 3;
    return {
      radial: [Math.cos(angle), Math.sin(angle), 0],
      tangent: [-Math.sin(angle), Math.cos(angle), 0]
    };
  });

  function resolveGeometry(override) {
    return override ? { ...geometry, ...override } : geometry;
  }

  function lowerIntersection([a, b, c], radius) {
    // Three equal spheres share an axis through the triangle's circumcenter.
    const ab = subtract(b, a);
    const ac = subtract(c, a);
    const distance = norm(ab);
    if (distance < epsilon) return null;
    const xAxis = scale(ab, 1 / distance);
    const i = dot(ac, xAxis);
    const remainder = subtract(ac, scale(xAxis, i));
    const j = norm(remainder);
    if (j < epsilon) return null;
    const yAxis = scale(remainder, 1 / j);
    const normal = cross(xAxis, yAxis);
    const x = distance / 2;
    const y = (i * i + j * j - 2 * i * x) / (2 * j);
    const heightSquared = radius * radius - x * x - y * y;
    if (heightSquared < -epsilon) return null;
    const circumcenter = add(a, add(scale(xAxis, x), scale(yAxis, y)));
    const height = Math.sqrt(Math.max(0, heightSquared));
    return add(circumcenter, scale(normal, normal[2] >= 0 ? -height : height));
  }

  function evaluate(angles, geomOverride) {
    const geom = resolveGeometry(geomOverride);
    const { baseHeight, baseRadius, platformRadius, upperLength, rodLength, halfRodSpacing, angleRange } = geom;
    const [minAngle, maxAngle] = angleRange;
    if (!Array.isArray(angles) || angles.length !== 3 ||
        stations.some((_, index) => !Number.isFinite(angles[index]) || angles[index] < minAngle || angles[index] > maxAngle)) {
      return { kind: 'unreachable', reason: 'invalid-angles', center: null, legs: [], maxRodError: null };
    }
    const legs = stations.map(({ radial, tangent }, index) => {
      const angle = angles[index] * radians;
      const base = add([0, 0, baseHeight], scale(radial, baseRadius));
      const elbow = add(base, add(scale(radial, upperLength * Math.cos(angle)), [0, 0, -upperLength * Math.sin(angle)]));
      const offset = scale(tangent, halfRodSpacing);
      return { base, elbow, elbowPair: [subtract(elbow, offset), add(elbow, offset)], mounts: null,
        rodLengths: null, rodErrors: null };
    });
    const centers = legs.map(({ elbow }, index) => subtract(elbow, scale(stations[index].radial, platformRadius)));
    const center = lowerIntersection(centers, rodLength);
    const lowerAssembly = center && center[2] < baseHeight && legs.every(leg => center[2] < leg.elbow[2]);
    if (!lowerAssembly) return { kind: 'unreachable',
      reason: center ? 'outside-lower-assembly' : 'no-intersection', center: null, legs, maxRodError: null };

    legs.forEach((leg, index) => {
      const { radial, tangent } = stations[index];
      const mount = add(center, scale(radial, platformRadius));
      const offset = scale(tangent, halfRodSpacing);
      leg.mounts = [subtract(mount, offset), add(mount, offset)];
      leg.rodLengths = leg.mounts.map((point, side) => norm(subtract(point, leg.elbowPair[side])));
      leg.rodErrors = leg.rodLengths.map(length => Math.abs(length - rodLength));
    });
    const maxRodError = Math.max(...legs.flatMap(leg => leg.rodErrors));
    return { kind: 'valid', center, legs, maxRodError };
  }

  /* Analytical inverse kinematics: given target platform center [x, y, z], solve 3 drive angles (deg). */
  function inverse(target, geomOverride) {
    const geom = resolveGeometry(geomOverride);
    const { baseHeight, baseRadius, platformRadius, upperLength, rodLength, angleRange } = geom;
    const [minAngle, maxAngle] = angleRange;
    if (!Array.isArray(target) || target.length < 3 || target.slice(0, 3).some(v => !Number.isFinite(v))) {
      return { kind: 'unreachable', reason: 'invalid-target', angles: null };
    }
    if (target[2] >= baseHeight) {
      return { kind: 'unreachable', reason: 'outside-lower-assembly', angles: null };
    }
    const angles = [];
    for (const { radial, tangent } of stations) {
      // Project target into leg's radial-vertical frame.
      // Base pivot is at (r = baseRadius, t = 0, z = baseHeight).
      // Elbow is at (r = baseRadius + L*cos(theta), t = 0, z = baseHeight - L*sin(theta)).
      // Mount is at (r = dot(target, radial) + platformRadius, t = dot(target, tangent), z = target[2]).
      const dr = dot(target, radial) + platformRadius - baseRadius;
      const dt = dot(target, tangent);
      const dz = baseHeight - target[2]; // positive downward
      const effRodSq = rodLength * rodLength - dt * dt;
      if (effRodSq <= 0) {
        return { kind: 'unreachable', reason: 'no-intersection', angles: null };
      }
      // Circle-circle intersection in (dr, dz) plane:
      // (L*cos - dr)^2 + (L*sin - dz)^2 = effRodSq
      // => 2*L*(dr*cos + dz*sin) = L^2 + dr^2 + dz^2 - effRodSq
      const rhs = (upperLength * upperLength + dr * dr + dz * dz - effRodSq) / (2 * upperLength);
      const dist = Math.hypot(dr, dz);
      if (dist < epsilon || Math.abs(rhs) > dist + epsilon) {
        return { kind: 'unreachable', reason: 'no-intersection', angles: null };
      }
      const ratio = Math.max(-1, Math.min(1, rhs / dist));
      const basePhi = Math.atan2(dz, dr);
      const delta = Math.acos(ratio);
      // Choose the outward-elbow branch (smaller angle / elbow farther out radially)
      const candidates = [basePhi - delta, basePhi + delta]
        .map(rad => rad * degrees)
        .filter(deg => deg >= minAngle - 1e-6 && deg <= maxAngle + 1e-6)
        .filter(deg => {
          const elbowZ = baseHeight - upperLength * Math.sin(deg * radians);
          return target[2] < elbowZ - 1e-6;
        });
      if (!candidates.length) {
        return { kind: 'unreachable', reason: 'angle-limit', angles: null };
      }
      // Prefer the branch with larger outward radial elbow extension (smaller theta).
      candidates.sort((a, b) => a - b);
      angles.push(Math.max(minAngle, Math.min(maxAngle, candidates[0])));
    }
    const verification = evaluate(angles, geom);
    if (verification.kind !== 'valid') {
      return { kind: 'unreachable', reason: verification.reason, angles: null };
    }
    return { kind: 'valid', angles, evaluation: verification };
  }

  function workspace(geomOverride) {
    const geom = resolveGeometry(geomOverride);
    const [min, max] = geom.angleRange;
    const points = [];
    for (let i = 0; i <= 10; i++) {
      for (let j = 0; j <= 10; j++) {
        for (let k = 0; k <= 10; k++) {
          const result = evaluate([i, j, k].map(step => min + step * (max - min) / 10), geom);
          if (result.kind === 'valid') points.push(result.center);
        }
      }
    }
    return { kind: 'delta-samples', points };
  }

  return { geometry, evaluate, inverse, workspace, lowerIntersection };
})();
if (typeof module !== 'undefined' && module.exports) module.exports = DeltaRobot;
