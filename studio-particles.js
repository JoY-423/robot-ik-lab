const StudioParticles = (() => {
  const studio = typeof module === 'undefined' ? RobotStudio : require('./studio-core.js');
  const stewart = typeof module === 'undefined' ? StewartRobot : require('./stewart-core.js');
  const { add, subtract, scale, position, jointRange, closureTolerance } = studio;
  const palette = ['#69e7d6', '#ffc181', '#a8b8ff', '#e5a1fb', '#8bd5ff', '#b5e696'];
  const average = points => scale(points.reduce(add, [0, 0, 0]), 1 / points.length);
  const cross = ([x, y, z], [u, v, w]) => [y*w-z*v, z*u-x*w, x*v-y*u];
  const direction = vector => scale(vector, 1 / Math.hypot(...vector));
  const mix = (a, b, t) => add(a, scale(subtract(b, a), t));
  const axialSpan = (center, axis, halfLength) => [-halfLength, halfLength].map(offset => add(center, scale(axis, offset)));

  function prismFaces(outline, offset) {
    const opposite = outline.map(point => add(point, offset));
    const sides = outline.map((point, i) => {
      const next = (i + 1) % outline.length;
      return [point, outline[next], opposite[next], opposite[i]];
    });
    return [outline, opposite, ...sides];
  }

  function sampleCylinder(start, end, radius) {
    const axis = subtract(end, start);
    const length = Math.hypot(...axis);
    if (length < 1e-6) return { points: [], normals: [], edges: [], wires: [], faces: [] };
    const along = scale(axis, 1 / length);
    const side = direction(cross(along, Math.abs(along[2]) > 0.8 ? [1,0,0] : [0,0,1]));
    const up = cross(along, side);
    const count = radius >= 12 ? 24 : radius >= 6 ? 16 : 10;
    const rows = Math.min(32, Math.max(3, Math.ceil(length / 5)));
    const points = [], normals = [], edges = [], wires = [];
    for (let row = 0; row <= rows; row++) {
      const center = mix(start, end, row / rows);
      const isCap = row === 0 || row === rows ? 1 : 0;
      for (let i = 0; i < count; i++) {
        const angle = (i + (row % 2) / 2) * 2 * Math.PI / count;
        const radial = add(scale(side, Math.cos(angle)), scale(up, Math.sin(angle)));
        points.push(add(center, scale(radial, radius)));
        normals.push(radial);
        edges.push(isCap);
      }
    }
    const baseRing = points.slice(0, count);
    const topRing = baseRing.map(point => add(point, axis));
    const ribStep = Math.max(2, Math.floor(count / 4));
    for (let i = 0; i < count; i++) {
      const next = (i + 1) % count;
      const radial = normals[i];
      wires.push([baseRing[i], baseRing[next], radial], [topRing[i], topRing[next], radial]);
      if (i % ribStep === 0) wires.push([baseRing[i], topRing[i], radial]);
    }
    return { points, normals, edges, wires, faces: prismFaces(baseRing, axis) };
  }

  function samplePlate(outline, thickness) {
    const center = average(outline);
    const depth = Math.hypot(...thickness) || 1;
    const topNormal = scale(thickness, -1 / depth);
    const bottomNormal = scale(topNormal, -1);
    const points = [], normals = [], edges = [], wires = [];
    const bottomOutline = outline.map(point => add(point, thickness));
    outline.forEach((start, index) => {
      const next = (index + 1) % outline.length;
      const end = outline[next];
      const chord = subtract(end, start);
      const outwardRaw = subtract(mix(start, end, 0.5), center);
      const sideNormal = Math.hypot(...outwardRaw) > 1e-6 ? direction(outwardRaw) : topNormal;
      const topRimNormal = direction(add(sideNormal, topNormal));
      const bottomRimNormal = direction(add(sideNormal, bottomNormal));
      wires.push(
        [start, end, topRimNormal],
        [bottomOutline[index], bottomOutline[next], bottomRimNormal],
        [start, bottomOutline[index], sideNormal]
      );
      const steps = Math.max(1, Math.ceil(Math.hypot(...chord) / 8));
      for (let i = 0; i < steps; i++) {
        const rim = mix(start, end, i / steps);
        points.push(rim, add(rim, thickness));
        normals.push(topRimNormal, bottomRimNormal);
        edges.push(1, 1);
        for (let ring = 1; ring < 6; ring++) {
          const inner = mix(center, rim, ring / 6);
          points.push(inner);
          normals.push(topNormal);
          edges.push(0);
          if (ring % 2 === 0) {
            points.push(add(inner, thickness));
            normals.push(bottomNormal);
            edges.push(0);
          }
        }
      }
    });
    return { points, normals, edges, wires, faces: prismFaces(outline, thickness) };
  }

  function build(scene, samples) {
    const parts = [];
    const cylinder = samples ? () => null : sampleCylinder;
    const plate = samples ? () => null : samplePlate;
    function part(id, label, color, ...shapes) {
      if (samples) {
        const surface = samples.get(id);
        if (surface) parts.push(Object.assign(surface,{id,label,color,center:average(surface.points)}));
        return;
      }
      const points = shapes.flatMap(shape => shape.points);
      const normals = shapes.flatMap(shape => shape.normals ?? []);
      const edges = shapes.flatMap(shape => shape.edges ?? []);
      const wires = shapes.flatMap(shape => shape.wires ?? []);
      const faces = shapes.flatMap(shape => shape.faces);
      if (points.length) parts.push({ id, label, color, points, normals, edges, wires, faces, center: average(points) });
    }
    function rod(id, label, color, start, end, radius) {
      part(id, label, color, cylinder(start, end, radius));
    }
    const mechanism = scene.mechanism;
    if (mechanism?.topology === 'delta') {
      const valid = mechanism.kind === 'valid';
      const base = mechanism.legs.map(({ base: [x, y, z] }) => [x * 1.32, y * 1.32, z]);
      if (base.length) part('base', '固定基座', '#87aedd', plate(base, [0,0,-12]));
      mechanism.legs.forEach((leg, i) => {
        rod(`arm-${i}`, `主动臂 ${i+1}`, palette[i], leg.base, leg.elbow, 9);
        if (leg.mounts) part(`rods-${i}`, `支链 ${i+1} 双拉杆`, palette[i],
          ...leg.mounts.map((mount, side) => cylinder(leg.elbowPair[side], mount, 3)));
      });
      if (valid) {
        const [x,y] = mechanism.center;
        const outline = mechanism.legs.flatMap(leg => leg.mounts).sort((a,b) =>
          Math.atan2(a[1]-y,a[0]-x) - Math.atan2(b[1]-y,b[0]-x));
        part('platform', '动平台', palette[0], plate(outline, [0,0,-9]));
      }
    } else if (mechanism?.topology === 'stewart') {
      const valid = mechanism.kind === 'valid';
      part('base', '固定基座', '#87aedd', plate(mechanism.baseOutline, [0,0,-12]));
      mechanism.legs.forEach((leg, i) => {
        const id = `leg-${i}`, label = `支链 ${i+1}`;
        const color = leg.withinStroke ? palette[i] : '#ffa58e';
        if (!valid) {
          rod(id, label, color, leg.base, leg.mount, 3);
          return;
        }
        const { barrelEnd } = stewart.legSegments(leg);
        part(id, label, color, cylinder(leg.base, barrelEnd, 10), cylinder(barrelEnd, leg.mount, 5));
      });
      part('platform', valid ? '动平台' : '请求位姿', valid ? palette[0] : '#ffa58e',
        plate(mechanism.platformOutline, mechanism.rotation.map(row => -11 * row[2])));
    } else {
      const { platform } = scene;
      scene.chains.forEach(({ segments }, group) => {
        const base = segments[0].origin;
        rod(`base-${group}`, platform ? `基座 ${group+1}` : '固定基座', '#87aedd', add(base,[0,0,-10]), base, platform ? 20 : 31);
        segments.forEach(({ type, origin, actuator, end, axis }, index) => {
          const id = `joint-${group}-${index}`;
          const label = platform ? `支链 ${group+1} · J${index+1}` : `J${index+1}`;
          const color = palette[(platform ? group : index) % palette.length];
          const housing = axialSpan(actuator, axis, type === 'P' ? 12 : 16);
          part(id, type === 'P' ? `${label} 滑块与连杆` : `${label} 转动关节与连杆`, color,
            cylinder(...housing, 13), cylinder(actuator, end, 9));
          if (type === 'P') {
            const guide = axialSpan(origin, axis, jointRange({ type }) + (platform ? 0 : 18));
            rod(`${id}-guide`, `${label} 固定导轨`, '#92c6e2', ...guide, platform ? 4 : 6);
          }
        });
      });
      if (platform) {
        const valid = platform.maximumError <= closureTolerance && platform.fullOrientation;
        const thickness = platform.matrix.slice(0, 3).map(row => -8 * row[2]);
        part('platform', valid ? '动平台' : '参考平台', valid ? palette[0] : '#ffa58e',
          plate(platform.outline, thickness));
      } else {
        const tip = position(scene.matrix);
        const axis = scene.matrix.slice(0, 3).map(row => row[0]);
        rod('tool', '末端', '#e6f3ff', ...axialSpan(tip, axis, 5), 8);
      }
    }
    if (parts.length) {
      const center = average(parts.map(item => item.center));
      for (const item of parts) item.separation = scale(subtract(item.center, center), 0.58);
    }
    return parts;
  }

  function bounds(parts) {
    const ranges = [[Infinity, -Infinity], [Infinity, -Infinity], [Infinity, -Infinity]];
    for (const part of parts) {
      const vertices = part.extents ?? part.points.concat(part.faces.flat());
      for (const point of vertices) point.forEach((value, axis) => {
        const range = ranges[axis];
        range[0] = Math.min(range[0], value);
        range[1] = Math.max(range[1], value);
      });
    }
    return parts.length ? ranges : [[0, 0], [0, 0], [0, 0]];
  }

  const cutTolerance = 1e-7;
  function kept(point, { axis, value, reverse }) {
    return reverse ? point[axis] >= value - cutTolerance : point[axis] <= value + cutTolerance;
  }

  function section(part, { axis, value }) {
    if (part.section) return part.section({axis,value});
    const segments = [];
    for (const face of part.faces) {
      const distances = face.map(point => {
        const distance = point[axis] - value;
        return Math.abs(distance) < cutTolerance ? 0 : distance;
      });
      // Adjacent faces provide the boundary when a face itself lies on the plane.
      if (distances.every(distance => distance === 0)) continue;
      const hits = [];
      face.forEach((point, i) => {
        const next = (i + 1) % face.length;
        const from = distances[i], to = distances[next];
        if (from === 0) hits.push(point);
        if (from * to < 0) hits.push(mix(point, face[next], from / (from - to)));
      });
      const a = hits[0], b = hits[hits.length - 1];
      if (hits.length >= 2 && Math.hypot(...subtract(a, b)) > cutTolerance) segments.push([a, b]);
    }
    return segments;
  }

  function clipSegment(a, b, cut) {
    if (!cut) return [a, b];
    const { axis, value, reverse } = cut;
    const da = reverse ? a[axis] - value : value - a[axis];
    const db = reverse ? b[axis] - value : value - b[axis];
    if (da < -cutTolerance && db < -cutTolerance) return null;
    if (da >= -cutTolerance && db >= -cutTolerance) return [a, b];
    const hit = mix(a, b, da / (da - db));
    return da >= -cutTolerance ? [a, hit] : [hit, b];
  }

  function advanceScan(progress, direction, elapsedSeconds, rate = 22) {
    let nextDirection = direction < 0 ? -1 : 1;
    let next = progress + nextDirection * Math.max(0, elapsedSeconds) * rate;
    while (next > 100 || next < 0) {
      if (next > 100) {
        next = 200 - next;
        nextDirection = -1;
      } else if (next < 0) {
        next = -next;
        nextDirection = 1;
      }
    }
    return { progress: next, direction: nextDirection };
  }

  return { build, bounds, kept, section, clipSegment, advanceScan };
})();
if (typeof module !== 'undefined' && module.exports) module.exports = StudioParticles;
