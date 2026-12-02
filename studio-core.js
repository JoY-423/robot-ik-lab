const RobotStudio = (() => {
  const { I, mul, rotation } = typeof module === 'undefined' ? IK : require('./ik-core.js');
  const radians = Math.PI / 180;
  const closureTolerance = 0.05;
  const jointRange = joint => joint.type === 'R' ? 180 : 100;
  const axisVectors = { X: [1, 0, 0], Y: [0, 1, 0], Z: [0, 0, 1] };
  const add = (a, b) => a.map((x, i) => x + b[i]);
  const subtract = (a, b) => a.map((x, i) => x - b[i]);
  const scale = (v, k) => v.map(x => x * k);
  const dot = (a, b) => a.reduce((sum, x, i) => sum + x * b[i], 0);
  const norm = v => Math.hypot(...v);
  const cross = ([x, y, z], [u, v, w]) => [y * w - z * v, z * u - x * w, x * v - y * u];
  const position = matrix => matrix.slice(0, 3).map(row => row[3]);
  const orientation = (matrix, v) => matrix.slice(0, 3).map(row => dot(row.slice(0, 3), v));
  const point = (matrix, v) => add(orientation(matrix, v), position(matrix));
  const centroid = points => scale(points.reduce(add, [0, 0, 0]), 1 / points.length);
  const ring = (radius, angle, z) => [radius * Math.cos(angle), radius * Math.sin(angle), z];

  function translation(v) {
    const matrix = I();
    v.forEach((coordinate, i) => matrix[i][3] = coordinate);
    return matrix;
  }

  function forward(joints, base = I(), branchOffset) {
    let transform = base;
    const segments = [];
    for (const joint of joints) {
      const origin = position(transform);
      const axis = orientation(transform, axisVectors[joint.axis]);
      const movement = joint.type === 'R'
        ? rotation(joint.axis, joint.value * radians)
        : translation(scale(axisVectors[joint.axis], joint.value));
      const moved = mul(transform, movement);
      transform = mul(moved, translation(branchOffset ?? [joint.length, 0, 0]));
      segments.push({ origin, actuator: position(moved), end: position(transform), axis, type: joint.type });
    }
    return { matrix: transform, segments };
  }

  function quaternionMatrix([w, x, y, z]) {
    return [
      [1 - 2 * (y*y + z*z), 2 * (x*y - w*z), 2 * (x*z + w*y), 0],
      [2 * (x*y + w*z), 1 - 2 * (x*x + z*z), 2 * (y*z - w*x), 0],
      [2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2 * (x*x + y*y), 0],
      [0, 0, 0, 1]
    ];
  }

  function alignDirection(a, b) {
    if (norm(a) < 1e-9 || norm(b) < 1e-9) return [1, 0, 0, 0];
    const from = scale(a, 1 / norm(a));
    const to = scale(b, 1 / norm(b));
    if (dot(from, to) < -1 + 1e-10) {
      const axis = cross(from, Math.abs(from[0]) < 0.8 ? axisVectors.X : axisVectors.Y);
      return [0, ...scale(axis, 1 / norm(axis))];
    }
    const q = [1 + dot(from, to), ...cross(from, to)];
    return scale(q, 1 / norm(q));
  }

  function principalEigenvector(matrix) {
    const vectors = I();
    for (let step = 0; step < 50; step++) {
      let p = 0, q = 1;
      for (let i = 0; i < 3; i++) {
        for (let j = i + 1; j < 4; j++) {
          if (Math.abs(matrix[i][j]) > Math.abs(matrix[p][q])) [p, q] = [i, j];
        }
      }
      const off = matrix[p][q];
      if (Math.abs(off) < 1e-9) break;
      const angle = 0.5 * Math.atan2(2 * off, matrix[q][q] - matrix[p][p]);
      const c = Math.cos(angle), s = Math.sin(angle);
      const diagonalP = matrix[p][p], diagonalQ = matrix[q][q];
      matrix[p][p] = c*c*diagonalP - 2*s*c*off + s*s*diagonalQ;
      matrix[q][q] = s*s*diagonalP + 2*s*c*off + c*c*diagonalQ;
      matrix[p][q] = matrix[q][p] = 0;
      for (let k = 0; k < 4; k++) {
        if (k !== p && k !== q) {
          const a = matrix[k][p], b = matrix[k][q];
          matrix[k][p] = matrix[p][k] = c*a - s*b;
          matrix[k][q] = matrix[q][k] = s*a + c*b;
        }
        const a = vectors[k][p], b = vectors[k][q];
        vectors[k][p] = c*a - s*b;
        vectors[k][q] = s*a + c*b;
      }
    }
    const best = matrix.reduce((index, row, i) => row[i] > matrix[index][index] ? i : index, 0);
    return vectors.map(row => row[best]);
  }

  function spansPlane(axis, offsets) {
    const span = norm(axis);
    return span > 1e-8 && offsets.some(offset => norm(cross(axis, offset)) > span * 1e-6);
  }

  function alignRigid(mounts, endpoints) {
    const center = centroid(mounts);
    const destination = centroid(endpoints);
    const source = mounts.map(p => subtract(p, center));
    const observed = endpoints.map(p => subtract(p, destination));

    // A single chord leaves twist about that chord unspecified.
    let pair = [0, 1], span = 0;
    for (let i = 0; i < endpoints.length; i++) {
      for (let j = i + 1; j < endpoints.length; j++) {
        const distance = norm(subtract(endpoints[j], endpoints[i]));
        if (distance > span) { span = distance; pair = [i, j]; }
      }
    }
    const [first, second] = pair;
    const chord = subtract(endpoints[second], endpoints[first]);
    const endpointsSpanPlane = spansPlane(chord, endpoints.map(p => subtract(p, endpoints[first])));
    const sourceAxis = source.reduce((longest, offset) =>
      dot(offset, offset) > dot(longest, longest) ? offset : longest);
    const fullOrientation = endpointsSpanPlane && spansPlane(sourceAxis, source);
    let q;
    if (endpointsSpanPlane) {
      // Horn's quaternion solution to the rigid least-squares point alignment.
      const covariance = Array.from({ length: 3 }, (_, i) =>
        Array.from({ length: 3 }, (_, j) => source.reduce((sum, p, k) => sum + p[i] * observed[k][j], 0)));
      const [[xx, xy, xz], [yx, yy, yz], [zx, zy, zz]] = covariance;
      q = principalEigenvector([
        [xx+yy+zz, yz-zy, zx-xz, xy-yx],
        [yz-zy, xx-yy-zz, xy+yx, zx+xz],
        [zx-xz, xy+yx, -xx+yy-zz, yz+zy],
        [xy-yx, zx+xz, yz+zy, -xx-yy+zz]
      ]);
    } else {
      q = alignDirection(subtract(mounts[second], mounts[first]), chord);
    }
    const matrix = quaternionMatrix(q);
    subtract(destination, orientation(matrix, center)).forEach((value, i) => matrix[i][3] = value);
    const attached = mounts.map(mount => point(matrix, mount));
    const errors = endpoints.map((endpoint, i) => norm(subtract(endpoint, attached[i])));
    return { matrix, attached, errors, maximumError: Math.max(...errors), fullOrientation };
  }

  function evaluate(model) {
    if (model.topology === 'serial') {
      const arm = forward(model.wrist);
      return { matrix: arm.matrix, chains: [arm], platform: null };
    }

    const mounts = [];
    const legs = model.branches.map((joints, index) => {
      const angle = 2 * Math.PI * index / model.branches.length;
      const base = ring(155, angle, 0);
      const mount = ring(78, angle, 0);
      mounts.push(mount);
      const offset = scale(subtract(add(mount, [0, 0, 172]), base), 1 / joints.length);
      return forward(joints, translation(base), offset);
    });
    const endpoints = legs.map(leg => position(leg.matrix));
    const platform = alignRigid(mounts, endpoints);
    const outline = Array.from({ length: 24 }, (_, i) => point(platform.matrix, ring(98, i * Math.PI / 12, 0)));
    return {
      matrix: platform.matrix,
      chains: legs,
      platform: { ...platform, endpoints, outline }
    };
  }

  function parallelWorkspace(model) {
    const enabled = model.branches.every(([joint]) => joint.type === 'P' && joint.axis === 'Z');
    if (!enabled) return { kind: 'unsupported', points: [] };

    // All initial vertical sliders translate their entire branches by the same amount.
    const branches = model.branches.map(([joint, ...rest]) => [{ ...joint, value: 0 }, ...rest]);
    const result = evaluate({ ...model, branches });
    if (result.platform.maximumError > closureTolerance) return { kind: 'empty', points: [] };
    const center = position(result.matrix);
    const travel = jointRange(branches[0][0]);
    const ends = [-travel, travel].map(lift => add(center, [0, 0, lift]));
    return { kind: 'parallel-lift', points: ends };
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

  function workspace(model) {
    if (model.topology === 'parallel') return parallelWorkspace(model);
    const joints = model.wrist;
    const bases = [2, 3, 5, 7, 11, 13, 17, 19];
    const count = joints.length === 1 ? 180 : 1400;
    const tips = Array.from({ length: count + 1 }, (_, sample) => {
      const configuration = joints.map((joint, index) => {
        const unit = joints.length === 1 ? sample / count : halton(sample, bases[index]);
        return { ...joint, value: (2 * unit - 1) * jointRange(joint) };
      });
      return position(forward(configuration).matrix);
    });
    if (joints.length > 1) {
      for (const fraction of [0, 1]) {
        tips.push(position(forward(joints.map(joint => ({ ...joint, value: fraction * jointRange(joint) }))).matrix));
      }
    }
    // Repeated positions are common when a joint rotates about the link itself.
    const points = [...new Map(tips.map(p => [p.map(x => x.toFixed(4)).join(','), p])).values()];
    return { kind: 'serial-samples', points };
  }

  function pose(matrix) {
    const horizontal = Math.hypot(matrix[0][0], matrix[1][0]);
    const singular = horizontal < 1e-8;
    const yaw = singular ? Math.atan2(-matrix[0][1], matrix[1][1]) : Math.atan2(matrix[1][0], matrix[0][0]);
    const pitch = Math.atan2(-matrix[2][0], horizontal);
    const roll = singular ? 0 : Math.atan2(matrix[2][1], matrix[2][2]);
    return { position: position(matrix), angles: [yaw / radians, pitch / radians, roll / radians], singular };
  }

  return { evaluate, pose, workspace, jointRange, closureTolerance, alignRigid, forward, point, position, add, subtract, scale, dot };
})();
if (typeof module !== 'undefined' && module.exports) module.exports = RobotStudio;
