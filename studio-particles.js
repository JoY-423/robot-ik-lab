const StudioParticles = (() => {
  const studio = typeof module === 'undefined' ? RobotStudio : require('./studio-core.js');
  const { add, subtract, scale, position, jointRange, closureTolerance } = studio;
  const palette = ['#69e7d6', '#ffc181', '#a8b8ff', '#e5a1fb', '#8bd5ff', '#b5e696'];
  const average = points => scale(points.reduce(add, [0, 0, 0]), 1 / points.length);
  const cross = ([x, y, z], [u, v, w]) => [y*w-z*v, z*u-x*w, x*v-y*u];
  const direction = vector => scale(vector, 1 / Math.hypot(...vector));
  const mix = (a, b, t) => add(a, scale(subtract(b, a), t));
  const axialSpan = (center, axis, halfLength) => [-halfLength, halfLength].map(offset => add(center, scale(axis, offset)));

  function cylinder(start, end, radius) {
    const axis = subtract(end, start);
    const length = Math.hypot(...axis);
    if (length < 1e-6) return [];
    const along = scale(axis, 1 / length);
    const side = direction(cross(along, Math.abs(along[2]) > 0.8 ? [1,0,0] : [0,0,1]));
    const up = cross(along, side);
    const count = radius >= 12 ? 24 : radius >= 6 ? 16 : 10;
    const rows = Math.min(32, Math.max(3, Math.ceil(length / 5)));
    const points = [];
    for (let row = 0; row <= rows; row++) {
      const center = mix(start, end, row / rows);
      for (let i = 0; i < count; i++) {
        const angle = (i + (row % 2) / 2) * 2 * Math.PI / count;
        points.push(add(center, add(scale(side, radius * Math.cos(angle)), scale(up, radius * Math.sin(angle)))));
      }
    }
    return points;
  }

  function plate(outline, thickness) {
    const center = average(outline);
    const points = [];
    outline.forEach((start, index) => {
      const end = outline[(index + 1) % outline.length];
      const steps = Math.max(1, Math.ceil(Math.hypot(...subtract(start, end)) / 8));
      for (let i = 0; i < steps; i++) {
        const rim = mix(start, end, i / steps);
        points.push(rim, add(rim, thickness));
        for (let ring = 1; ring < 6; ring++) points.push(mix(center, rim, ring / 6));
      }
    });
    return points;
  }

  function build(scene) {
    const parts = [];
    function part(id, label, color, points) {
      if (points.length) parts.push({ id, label, color, points, center: average(points) });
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
          leg.mounts.flatMap((mount, side) => cylinder(leg.elbowPair[side], mount, 3)));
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
        const sleeveEnd = mix(leg.base, leg.mount, 0.64);
        const color = leg.withinStroke ? palette[i] : '#ffa58e';
        part(`leg-${i}`, `支链 ${i+1}`, color, [
          ...cylinder(leg.base, sleeveEnd, valid ? 10 : 3),
          ...cylinder(sleeveEnd, leg.mount, valid ? 5 : 3)
        ]);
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
          part(id, type === 'P' ? `${label} 滑块与连杆` : `${label} 转动关节与连杆`, color, [
            ...cylinder(...housing, 13),
            ...cylinder(actuator, end, 9)
          ]);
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

  return { build };
})();
if (typeof module !== 'undefined' && module.exports) module.exports = StudioParticles;
