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

  function evaluate(angles) {
    const { baseHeight, baseRadius, platformRadius, upperLength, rodLength, halfRodSpacing, angleRange } = geometry;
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
    // With a horizontal platform, each pair of lower rods has one shared
    // displacement vector. Removing the moving-platform attachment offset
    // reduces each pair to one sphere constraint on the platform center.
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

  function workspace() {
    const [min, max] = geometry.angleRange;
    const points = [];
    for (let i = 0; i <= 10; i++) {
      for (let j = 0; j <= 10; j++) {
        for (let k = 0; k <= 10; k++) {
          const result = evaluate([i, j, k].map(step => min + step * (max - min) / 10));
          if (result.kind === 'valid') points.push(result.center);
        }
      }
    }
    return { kind: 'delta-samples', points };
  }

  return { geometry, evaluate, workspace, lowerIntersection };
})();
if (typeof module !== 'undefined' && module.exports) module.exports = DeltaRobot;
