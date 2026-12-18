/* Offline serial workcell. Distances in mm, angles in degrees, loads in SI. */
const Engineering = (() => {
  const R = typeof module === 'undefined' ? RobotStudio : require('./studio-core.js');
  const materials = {
    aluminum: { label: '铝合金', density: 2700, color: '#b7ccd9', metal: 0.66 },
    steel: { label: '碳钢', density: 7850, color: '#728ba5', metal: 0.82 },
    abs: { label: 'ABS', density: 1040, color: '#f2a04e', metal: 0.05 }
  };
  const gravity = 9.80665;
  // The base frame is at the first joint. Leave the shoulder housing above the table.
  const pedestalHeight = 32;
  const triangleLimit = 100000;
  const defaultLoad = () => ({ material: 'aluminum', diameter: 24, wall: 2, payload: 0, force: [0, 0, 0] });
  const shapes = { table: '工作台', box: '方块工件', cylinder: '圆柱工件', stl: 'STL 工件' };

  function check(ok, message) {
    if (!ok) throw new Error(message);
  }

  function number(n, lo, hi, label) {
    check(Number.isFinite(n) && n >= lo && n <= hi, `${label}应在 ${lo} 至 ${hi} 之间`);
    return n;
  }

  function vector(v, lo, hi, label) {
    check(Array.isArray(v) && v.length === 3, `${label}需要三个数值`);
    return v.map(n => number(n, lo, hi, label));
  }

  function material(id) {
    check(typeof id === 'string' && Object.hasOwn(materials, id), '请选择支持的材料');
    return id;
  }

  function validateLoad(load) {
    check(load, '缺少静载参数');
    const diameter = number(load.diameter, 2, 80, '外径 mm');
    const wall = number(load.wall, 0.1, diameter / 2, '壁厚 mm');
    return { material: material(load.material), diameter, wall,
      payload: number(load.payload, 0, 1000, '末端负载 kg'), force: vector(load.force, -10000, 10000, '外力 N') };
  }

  // Holding effort balances downstream gravity and a force at the kinematic tip.
  // The translating carriage is massless. The moving tube begins at the actuator.
  function statics(segments, settings) {
    const load = validateLoad(settings);
    const { diameter, wall, payload, force } = load;
    const density = materials[load.material].density;
    const areaMm2 = Math.PI * wall * (diameter - wall);
    const links = segments.map(s => ({
      center: s.actuator.map((n, i) => (n + s.end[i]) / 2),
      massKg: density * areaMm2 * Math.hypot(...R.subtract(s.end, s.actuator)) * 1e-9
    }));
    const tipForceN = [force[0], force[1], force[2] - payload * gravity];
    const tip = segments[segments.length - 1].end;
    const efforts = segments.map(({ type, axis, origin }, i) => {
      function balance(point, f) {
        if (type === 'P') return -R.dot(axis, f);
        const lever = R.subtract(point, origin).map(n => n / 1000);
        return -R.dot(axis, R.cross(lever, f));
      }
      const tool = balance(tip, tipForceN);
      let self = 0;
      for (let j = i; j < links.length; j++) {
        self += balance(links[j].center, [0, 0, -gravity * links[j].massKg]);
      }
      return { joint: i + 1, unit: type === 'R' ? 'N·m' : 'N', self, tool, holding: self + tool };
    });
    return { settings: load, densityKgM3: density, gravityMS2: gravity, areaMm2, links,
      armKg: links.reduce((sum, link) => sum + link.massKg, 0), tip, tipForceN, efforts };
  }

  function validateArm(joints) {
    check(Array.isArray(joints) && joints.length > 0 && joints.length <= 8, '串联臂需要 1 至 8 个关节');
    return joints.map((joint, i) => {
      const label = 'J' + (i + 1);
      check(joint && ['R', 'P'].includes(joint.type) && ['X', 'Y', 'Z'].includes(joint.axis), label + ' 类型或转轴无效');
      const { type, axis } = joint;
      check(joint.linkAxis === undefined || ['X', 'Y', 'Z'].includes(joint.linkAxis), label + ' 连杆方向无效');
      const range = R.jointRange(joint);
      const min = number(joint.min === undefined ? -range : joint.min, -2000, 2000, label + ' 下限');
      const max = number(joint.max === undefined ? range : joint.max, -2000, 2000, label + ' 上限');
      check(min <= max, label + ' 下限不能大于上限');
      const length = number(joint.length, 20, 250, label + ' 杆长 mm');
      const value = number(joint.value, min, max, label + ' 关节量');
      const drive = {};
      for (const k of ['effort', 'velocity']) {
        if (joint[k] !== undefined) drive[k] = number(joint[k], 0, Number.MAX_VALUE, label + ' ' + k);
      }
      return { type, axis, length, value, min, max, ...drive,
        ...(joint.linkAxis ? { linkAxis: joint.linkAxis } : {}),
        ...(typeof joint.name === 'string' ? { name: joint.name.slice(0, 128) } : {}) };
    });
  }

  function objectFor(kind, index = 0, existing = []) {
    const table = kind === 'table';
    const bench = existing.find(o => o.kind === 'table' && o.visible);
    const surface = bench ? bench.pos[2] + bench.size[2] : 0;
    return { name: shapes[kind] + ' ' + (index + 1), kind, material: table ? 'steel' : 'abs',
      pos: table ? [0, 0, -200 - pedestalHeight] : [160, -105 + (index % 4) * 75, surface], yaw: 0, visible: true,
      size: table ? [650, 450, 200] : kind === 'cylinder' ? [55, 55, 80] : [85, 55, 35] };
  }

  function meshBounds(vertices) {
    check(Array.isArray(vertices) && vertices.length >= 9 && vertices.length % 9 === 0
      && vertices.length <= 9 * triangleLimit, 'STL 需要 1 至 100000 个三角面');
    const min = [Infinity, Infinity, Infinity], max = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < vertices.length; i++) {
      const n = vertices[i], k = i % 3;
      check(Number.isFinite(n) && Math.abs(n) <= 1e7, 'STL 包含无效或过大的坐标');
      min[k] = Math.min(min[k], n);
      max[k] = Math.max(max[k], n);
    }
    const size = max.map((n, i) => n - min[i]);
    check(size.filter(n => n > 1e-7).length >= 2, 'STL 几何已退化');
    return { size, pivot: [min[0] + size[0] / 2, min[1] + size[1] / 2, min[2]] };
  }

  // STL carries no unit. Use a bottom-center pivot with an editable uniform scale.
  function readSTL(buffer, name = 'STL 工件', index = 0, existing = []) {
    check(buffer instanceof ArrayBuffer && buffer.byteLength <= 32 * 1024 * 1024, 'STL 文件上限为 32 MB');
    const data = new DataView(buffer);
    const count = data.byteLength >= 84 ? data.getUint32(80, true) : 0;
    const vertices = [];
    if (count && 84 + count * 50 === data.byteLength) {
      check(count <= triangleLimit, 'STL 超出 100000 个三角面，请先简化网格');
      for (let face = 0; face < count; face++) {
        const start = 84 + 50 * face + 12;
        for (let i = 0; i < 9; i++) vertices.push(data.getFloat32(start + i * 4, true));
      }
    } else {
      const text = new TextDecoder().decode(buffer).trim();
      check(/^solid\b/i.test(text) && /\bendsolid\b/i.test(text), '无法读取 STL，请检查文件是否完整');
      // Count each facet exactly once, including an incomplete last facet.
      let start = -1;
      const vertex = /\s+(\S+)\s+(\S+)\s+(\S+)/y;
      for (const token of text.matchAll(/\b(?:facet|vertex|endfacet)\b/gi)) {
        const tag = token[0].toLowerCase();
        if (tag === 'facet') {
          check(start < 0, 'STL 三角面缺少 endfacet');
          check(vertices.length < 9 * triangleLimit, 'STL 超出 100000 个三角面，请先简化网格');
          start = vertices.length;
        } else if (tag === 'vertex') {
          vertex.lastIndex = token.index + token[0].length;
          const v = vertex.exec(text);
          check(v && start >= 0 && vertices.length - start < 9, 'STL 顶点格式错误');
          vertices.push(Number(v[1]), Number(v[2]), Number(v[3]));
        } else {
          check(start >= 0 && vertices.length - start === 9, 'STL 三角面顶点数量错误');
          start = -1;
        }
      }
      check(start < 0, 'STL 三角面缺少 endfacet');
    }
    const { size, pivot } = meshBounds(vertices);
    for (let i = 0; i < vertices.length; i++) vertices[i] -= pivot[i % 3];
    const largest = Math.max(...size);
    const scale = largest > 1200 || largest < 2 ? 100 / largest : 1;
    return { ...objectFor('stl', index, existing), name: name.slice(0, 80), vertices, scale, size: size.map(n => n * scale) };
  }

  function validateObjects(items) {
    check(Array.isArray(items) && items.length <= 32, '场景最多包含 32 个工作台或工件');
    let total = 0;
    return items.map(obj => {
      check(obj && typeof obj.kind === 'string' && Object.hasOwn(shapes, obj.kind), '未知场景对象');
      const { name, kind, visible } = obj;
      check(typeof name === 'string' && name.trim().length && name.length <= 80 && typeof visible === 'boolean', '对象名称或可见状态无效');
      const item = { name: name.trim(), kind, visible, material: material(obj.material),
        pos: vector(obj.pos, -2000, 2000, '位置 mm'), yaw: number(obj.yaw, -360, 360, '绕 Z 轴角度') };
      if (kind === 'stl') {
        const { size, pivot } = meshBounds(obj.vertices);
        check(pivot.every(n => Math.abs(n) < 1e-5), 'STL 原点应在底面中心');
        total += obj.vertices.length / 9;
        check(total <= triangleLimit, '场景内 STL 合计最多 100000 个三角面');
        item.vertices = obj.vertices;
        item.scale = number(obj.scale, 0.000001, 1e9, 'STL 比例');
        item.size = size.map(n => n * item.scale);
        number(Math.max(...item.size), 0.01, 2500, 'STL 最大尺寸 mm');
      } else {
        item.size = vector(obj.size, kind === 'table' ? 20 : 0.1, 2500, '尺寸 mm');
        if (kind === 'cylinder') item.size[1] = item.size[0];
      }
      return item;
    });
  }

  function corners(item) {
    const [x, y, z] = item.pos, [w, d, h] = item.size;
    const a = item.yaw * Math.PI / 180, c = Math.cos(a), s = Math.sin(a);
    return [0, h].flatMap(dz => [[-1,-1],[1,-1],[1,1],[-1,1]].map(([i,j]) =>
      [x + (i*w*c - j*d*s)/2, y + (i*w*s + j*d*c)/2, z + dz]));
  }

  function parseCSV(text, joints) {
    check(typeof text === 'string' && text.length <= 5e6, 'CSV 文件上限为 5 MB');
    const lines = text.trim().split(/\r?\n/);
    check(lines.length >= 3 && lines.length <= 50001, '需要表头和 2 至 50000 行关节数据');
    const header = lines[0].toLowerCase().split(',').map(s => s.trim());
    check(['time_s', 'time_ms', 'time', 't'].includes(header[0]), '首列请用 time_s（秒）或 time_ms（毫秒）');
    check(header.length === joints.length + 1, `当前机械臂需要 ${joints.length} 列关节数据`);
    joints.forEach((joint, i) => {
      const name = 'j' + (i + 1), unit = joint.type === 'P' ? 'mm' : 'deg';
      check([name, name + '_' + unit].includes(header[i + 1]), `第 ${i + 2} 列应为 J${i + 1}_${unit}`);
    });
    const divisor = header[0] === 'time_ms' ? 1000 : 1;
    const bounds = joints.map(R.jointBounds);
    const rows = [];
    let t0;
    for (let i = 1; i < lines.length; i++) {
      const fields = lines[i].split(',').map(str => str.trim());
      const diagnostic = `CSV 第 ${i+1} 行`;
      check(fields.length === header.length && fields.every(str => /^[+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?$/i.test(str) && Number.isFinite(Number(str))), diagnostic + ' 列数或数值无效');
      const [stamp, ...q] = fields.map(Number);
      if (!rows.length) t0 = stamp;
      const t = (stamp - t0) / divisor;
      check(Number.isFinite(t) && t >= 0 && (!rows.length || t > rows[rows.length-1].t), diagnostic + ' 时间必须严格递增');
      q.forEach((n, j) => {
        const [lo, hi] = bounds[j];
        check(n >= lo && n <= hi, `${diagnostic} J${j+1} 超限（${n}，允许 ${lo} 至 ${hi}）`);
      });
      rows.push({ t, q });
    }
    return { rows, duration: rows[rows.length-1].t };
  }

  // The short AXIAL recording needs every corner, even if a frame skips past it.
  // Use the interpolated FK tip for the last point, never a chord to the next sample.
  function recordedPath(track, joints) {
    const tips = track.rows.map(({ t, q }) => {
      const pose = joints.map((joint, i) => ({ ...joint, value: q[i] }));
      return { t, xyz: R.forward(pose).segments.at(-1).end };
    });
    return (time, tip, from = 0) => [
      ...tips.filter(p => p.t >= from && p.t < time).map(p => p.xyz), tip
    ];
  }

  function sample(track, t) {
    const { rows, duration } = track;
    if (t <= 0) return rows[0].q.slice();
    if (t >= duration) return rows[rows.length - 1].q.slice();
    let lo = 0, hi = rows.length - 1;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (rows[mid].t <= t) lo = mid;
      else hi = mid;
    }
    const a = rows[lo], b = rows[hi], u = (t - a.t) / (b.t - a.t);
    return a.q.map((n, i) => n + u * (b.q[i] - n));
  }

  function exampleCSV(joints) {
    const header = ['time_s', ...joints.map((j, i) => 'J' + (i + 1) + (j.type === 'P' ? '_mm' : '_deg'))];
    const lines = [header.join(',')];
    for (let n = 0; n <= 24; n++) {
      const q = joints.map((j, i) => {
        const [lo, hi] = R.jointBounds(j);
        const v = j.value + Math.sin(Math.PI * n / 12) * (i % 2 ? -1 : 1) * Math.min(30, (hi - lo) / 3);
        return Math.max(lo, Math.min(hi, Number(v.toFixed(6))));
      });
      lines.push([n / 4, ...q].join(','));
    }
    return lines.join('\n');
  }

  function exampleScene() {
    // The trace is synthetic and uses the same model and limits as the interactive controls.
    const joints = [
      { type: 'R', axis: 'Z', linkAxis: 'Z', length: 100, value: 15, min: -120, max: 145 },
      { type: 'R', axis: 'Y', length: 195, value: -77, min: -105, max: 45 },
      { type: 'R', axis: 'Y', length: 118, value: 98, min: -15, max: 130 },
      { type: 'P', axis: 'Z', length: 56, value: 20, min: -20, max: 58 },
      { type: 'R', axis: 'Y', length: 40, value: 32, min: -85, max: 95 }
    ];
    const objects = [
      { ...objectFor('table'), name: '钢制装配台', pos: [25,0,-180-pedestalHeight], size: [710,480,180] },
      { ...objectFor('cylinder'), name: '圆柱工件', pos: [242,65,-pedestalHeight], size: [56,56,80] },
      { ...objectFor('box'), name: '定位块', pos: [170,-107,-pedestalHeight], size: [85,68,48], material: 'aluminum', yaw: -20 }
    ];
    const lines = ['time_s,J1_deg,J2_deg,J3_deg,J4_mm,J5_deg'];
    for (let n = 0; n <= 64; n++) {
      const phase = n * Math.PI / 32;
      const lift = (1 - Math.cos(phase * 2)) / 2;
      const row = [-5 + 20 * Math.cos(phase), -77 - 8 * lift, 98 - 12 * lift, 20 + 25 * lift, 32 + 10 * lift];
      lines.push([n / 8, ...row.map(q => +q.toFixed(4))].join(','));
    }
    return validateScene({ format: 'RoboLab.scene', version: 1, effector: 'gripper', joints, objects,
      load: { ...defaultLoad(), payload: 1.5 }, csv: lines.join('\n'),
      replay: { time: 0, channel: 3, rate: 1, simulated: true } });
  }

  function validateScene(scene) {
    check(scene?.format === 'RoboLab.scene' && scene.version === 1, '请导入 RoboLab 场景 JSON，位姿报告不包含场景');
    const joints = validateArm(scene.joints);
    check(['gripper', 'suction', 'laser'].includes(scene.effector), '末端执行器无效');
    let replay;
    if (scene.csv !== undefined) {
      const track = parseCSV(scene.csv, joints);
      const { time = 0, rate = 1, channel = 0, simulated = false } = scene.replay ?? {};
      number(time, 0, track.duration, '回放时间');
      number(channel, 0, joints.length - 1, '曲线轴号');
      check(Number.isInteger(channel) && [0.5, 1, 2].includes(rate) && typeof simulated === 'boolean', '回放状态无效');
      replay = { time, channel, rate, simulated };
    }
    return { format: 'RoboLab.scene', version: 1, joints, effector: scene.effector,
      objects: validateObjects(scene.objects), load: validateLoad(scene.load),
      ...(scene.csv ? { csv: scene.csv, replay } : {}) };
  }

  return { materials, shapes, pedestalHeight, defaultLoad, statics, validateArm, validateLoad, objectFor,
    validateObjects, corners, readSTL, parseCSV, exampleCSV, sample, recordedPath, validateScene, exampleScene };
})();
if (typeof module !== 'undefined' && module.exports) module.exports = Engineering;
