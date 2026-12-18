/* Lightweight zero-dependency URDF parser & exporter for RoboLab 2.0 (works in Browser & Node.js) */
const URDFCore = (() => {
  const RAD2DEG = 180 / Math.PI;
  const DEG2RAD = Math.PI / 180;

  function attr(tag, name) {
    const m = tag.match(new RegExp(`(?:^|\\s)${name}\\s*=\\s*["']([^"']+)["']`, 'i'));
    return m ? m[1].trim() : '';
  }

  function vec3(str, fallback = [0, 0, 0]) {
    if (!str) return fallback.slice();
    const parts = str.trim().split(/\s+/).map(Number);
    return parts.length === 3 && parts.every(Number.isFinite) ? parts : null;
  }

  function dominantAxis(v) {
    const ax = Math.abs(v[0]), ay = Math.abs(v[1]), az = Math.abs(v[2]);
    if (ax >= ay && ax >= az) return 'X';
    if (ay >= ax && ay >= az) return 'Y';
    return 'Z';
  }

  // Express the next joint origin in this joint's frame, crossing fixed spacers.
  function spanMm(chain, start, end) {
    let x = 0, y = 0, z = 0;
    for (let i = end; i > start; --i) {
      const { xyz, rpy: [roll, pitch, yaw] } = chain[i];
      const c = Math.cos, s = Math.sin;
      [y, z] = [c(roll)*y - s(roll)*z, s(roll)*y + c(roll)*z];
      [x, z] = [c(pitch)*x + s(pitch)*z, -s(pitch)*x + c(pitch)*z];
      [x, y] = [c(yaw)*x - s(yaw)*y, s(yaw)*x + c(yaw)*y];
      x += xyz[0]; y += xyz[1]; z += xyz[2];
    }
    return [x * 1000, y * 1000, z * 1000];
  }

  function parse(xmlText) {
    if (!xmlText || typeof xmlText !== 'string') {
      return { ok: false, error: 'URDF 内容为空' };
    }
    // Control plugins and transmissions reference joints but do not define the chain.
    const clean = xmlText.replace(/<!--[\s\S]*?-->/g, '')
      .replace(/<(transmission|ros2_control|gazebo)\b[^>]*?(?:\/\s*>|>[\s\S]*?<\/\1\s*>)/gi, '');
    const robotTag = clean.match(/<robot\b[^>]*>/i);
    if (!robotTag) return { ok: false, error: '未找到 <robot> 根节点' };
    const robotName = attr(robotTag[0], 'name') || 'urdf_robot';

    // Extract link visual box/cylinder lengths as fallback for tip link length
    const linkHints = new Map();
    const linkRe = /<link\b([^>]*?)(?:\/\s*>|>([\s\S]*?)<\/link\s*>)/gi;
    let lm;
    while ((lm = linkRe.exec(clean))) {
      const name = attr(lm[1], 'name');
      const body = lm[2] || '';
      const boxM = body.match(/<box\b[^>]*size\s*=\s*["']([^"']+)["']/i);
      const cylM = body.match(/<cylinder\b[^>]*length\s*=\s*["']([^"']+)["']/i);
      let spanMm = 0;
      if (boxM) {
        const s = vec3(boxM[1]) || [0, 0, 0];
        spanMm = Math.max(...s) * 1000;
      } else if (cylM) {
        spanMm = Math.abs(Number(cylM[1]) || 0) * 1000;
      }
      if (name) linkHints.set(name, spanMm);
    }

    // Extract joints
    const rawJoints = [];
    const jointRe = /<joint\b([^>]*?)(?:\/\s*>|>([\s\S]*?)<\/joint\s*>)/gi;
    let jm;
    while ((jm = jointRe.exec(clean))) {
      const header = jm[1];
      const body = jm[2] || '';
      const name = attr(header, 'name') || `joint_${rawJoints.length + 1}`;
      const jtype = attr(header, 'type').toLowerCase();
      if (!['fixed','revolute','continuous','prismatic'].includes(jtype) || /<mimic\b/i.test(body)) {
        return { ok: false, error: `关节 ${name} 类型缺失或不受支持，请提取独立的转动或移动关节` };
      }
      const parentM = body.match(/<parent\b[^>]*>/i);
      const childM = body.match(/<child\b[^>]*>/i);
      const originM = body.match(/<origin\b[^>]*>/i);
      const axisM = body.match(/<axis\b[^>]*>/i);
      const limitM = body.match(/<limit\b[^>]*>/i);

      const parent = parentM ? attr(parentM[0], 'link') : '';
      const child = childM ? attr(childM[0], 'link') : '';
      const xyz = originM ? vec3(attr(originM[0], 'xyz')) : [0, 0, 0];
      const rpy = originM ? vec3(attr(originM[0], 'rpy')) : [0, 0, 0];
      const axisVec = axisM ? vec3(attr(axisM[0], 'xyz'), [0, 0, 0]) : [1, 0, 0];
      if (!parent || !child || parent === child || !xyz || !rpy) {
        return { ok: false, error: `关节 ${name} 的父子连杆或原点参数无效` };
      }
      if (jtype !== 'fixed' && (!axisVec || Math.hypot(...axisVec) < 1e-9)) {
        return { ok: false, error: `关节 ${name} 的轴向无效` };
      }
      const drive = {};
      for (const key of ['effort', 'velocity']) {
        const raw = limitM && attr(limitM[0], key);
        if (!raw) continue;
        if (!Number.isFinite(Number(raw)) || Number(raw) < 0) {
          return { ok: false, error: `关节 ${name} 的 ${key} 无效` };
        }
        if (Number(raw) > 0) drive[key] = Number(raw);
      }
      const lower = limitM && attr(limitM[0], 'lower') !== '' ? Number(attr(limitM[0], 'lower')) : null;
      const upper = limitM && attr(limitM[0], 'upper') !== '' ? Number(attr(limitM[0], 'upper')) : null;

      if ([lower, upper].some(n => n !== null && !Number.isFinite(n))
          || (lower !== null && upper !== null && lower > upper)) {
        return { ok: false, error: `关节 ${name} 的上下限无效` };
      }
      rawJoints.push({ name, jtype, parent, child, xyz, rpy, axisVec, lower, upper, drive });
    }

    if (!rawJoints.length) return { ok: false, error: 'URDF 中未找到任何 <joint> 定义' };

    // Order chain from root link (a parent that is never a child)
    const childrenSet = new Set(rawJoints.map(j => j.child));
    const rootJoint = rawJoints.find(j => !childrenSet.has(j.parent));
    if (!rootJoint) return { ok: false, error: '未找到根关节，请检查父子连杆或闭环' };
    const byParent = new Map();
    for (const j of rawJoints) {
      if (byParent.has(j.parent)) return { ok: false, error: '检测到分支，请先提取单条串联链' };
      byParent.set(j.parent, j);
    }

    const ordered = [];
    const visited = new Set();
    let cur = rootJoint;
    while (cur && !visited.has(cur.name)) {
      visited.add(cur.name);
      ordered.push(cur);
      cur = byParent.get(cur.child);
    }

    const movable = j => ['revolute', 'continuous', 'prismatic'].includes(j.jtype);
    const active = ordered.filter(movable);
    if (active.length > 8 || ordered.length !== rawJoints.length || childrenSet.size !== rawJoints.length) {
      return { ok: false, error: '仅支持单条串联链，最多 8 个可动关节，请先提取所需机械臂' };
    }
    if (!active.length) return { ok: false, error: 'URDF 中未找到可动关节（revolute / prismatic）' };

    let approximated = ordered[0] !== active[0] || Math.hypot(...active[0].xyz) > 1e-8;
    const reversed = [];
    const defaults = [];
    for (const j of ordered) {
      const hasRpy = Math.hypot(j.rpy[0], j.rpy[1], j.rpy[2]) > 1e-3;
      if (hasRpy) approximated = true;
    }

    const joints = active.map((j, idx) => {
      const next = active[idx + 1];
      const end = next ? ordered.indexOf(next) : ordered.length - 1;
      const offset = spanMm(ordered, ordered.indexOf(j), end);
      let lengthMm = Math.hypot(...offset);
      const direction = dominantAxis(offset);
      const component = 'XYZ'.indexOf(direction);
      const aligned = offset[component] > 0 && offset.every((v, i) => i === component || Math.abs(v) < 1e-6);
      if (!aligned) approximated = true;
      if (lengthMm < 20) {
        approximated = true;
        const hint = linkHints.get(j.child) || 0;
        lengthMm = hint >= 20 ? hint : 75;
      }
      if (lengthMm > 250) approximated = true;
      lengthMm = Number(Math.max(20, Math.min(250, lengthMm)).toFixed(10));

      const isP = j.jtype === 'prismatic';
      const min = j.lower !== null
        ? Number((isP ? j.lower * 1000 : j.lower * RAD2DEG).toFixed(10))
        : (isP ? -100 : -180);
      const max = j.upper !== null
        ? Number((isP ? j.upper * 1000 : j.upper * RAD2DEG).toFixed(10))
        : (isP ? 100 : 180);

      if (j.lower === null || j.upper === null) defaults.push(idx + 1);
      const axis = dominantAxis(j.axisVec);
      const reverse = j.axisVec['XYZ'.indexOf(axis)] < 0;
      if (reverse) reversed.push(idx + 1);
      if (j.axisVec.filter(v => Math.abs(v) > 1e-8).length !== 1) approximated = true;
      const safeMin = reverse ? -max : min;
      const safeMax = reverse ? -min : max;
      const value = Math.max(safeMin, Math.min(safeMax, 0));

      return {
        name: j.name,
        ...j.drive,
        type: isP ? 'P' : 'R',
        axis, value,
        ...(aligned && direction !== 'X' ? { linkAxis: direction } : {}),
        length: lengthMm,
        min: safeMin,
        max: safeMax
      };
    });

    if (joints.some(j => j.min > j.max || j.min < -2000 || j.max > 2000)) {
      return { ok: false, error: '关节限位无效或超出工作台支持的 ±2000° / mm' };
    }
    return { ok: true, name: robotName, joints, approximated, reversed, defaults };
  }

  function serialize(joints, robotName = 'robolab_arm') {
    const safeName = String(robotName || 'robolab_arm').replace(/[^a-zA-Z0-9_-]/g, '_');
    const lines = [
      '<?xml version="1.0"?>',
      `<robot name="${safeName}">`,
      '  <!-- Educational geometry only. Zero effort/velocity means no drive data was supplied. -->',
      '  <link name="base_link">',
      '    <visual>',
      '      <geometry><cylinder radius="0.045" length="0.032"/></geometry>',
      '    </visual>',
      '  </link>'
    ];

    const offset = (joint, distance) => ['X', 'Y', 'Z'].map(a =>
      a === (joint?.linkAxis ?? 'X') ? distance : 0).join(' ');
    const visualRotation = { X: '0 1.5707963267948966 0', Y: '-1.5707963267948966 0 0', Z: '0 0 0' };
    let parentLink = 'base_link';
    joints.forEach((joint, idx) => {
      const linkName = `link_${idx + 1}`;
      const jointName = (joint.name || `joint_${idx + 1}`).replace(/[<>&"']/g, '_');
      const lenM = (joint.length || 75) / 1000;
      const prevLenM = idx === 0 ? 0 : (joints[idx - 1].length || 75) / 1000;
      const isP = joint.type === 'P';
      const axisMap = { X: '1 0 0', Y: '0 1 0', Z: '0 0 1' };
      const axisStr = axisMap[joint.axis] || '0 0 1';
      const minVal = Number.isFinite(joint.min) ? joint.min : (isP ? -100 : -180);
      const maxVal = Number.isFinite(joint.max) ? joint.max : (isP ? 100 : 180);
      const lower = isP ? minVal / 1000 : minVal * DEG2RAD;
      const upper = isP ? maxVal / 1000 : maxVal * DEG2RAD;

      lines.push(
        `  <link name="${linkName}">`,
        '    <visual>',
        `      <origin xyz="${offset(joint, lenM * 0.5)}" rpy="${visualRotation[joint.linkAxis ?? 'X']}"/>`,
        `      <geometry><cylinder radius="0.014" length="${lenM}"/></geometry>`,
        '    </visual>',
        '  </link>',
        `  <joint name="${jointName}" type="${isP ? 'prismatic' : 'revolute'}">`,
        `    <parent link="${parentLink}"/>`,
        `    <child link="${linkName}"/>`,
        `    <origin xyz="${offset(joints[idx - 1], prevLenM)}" rpy="0 0 0"/>`,
        `    <axis xyz="${axisStr}"/>`,
        `    <limit lower="${lower}" upper="${upper}" effort="${joint.effort ?? 0}" velocity="${joint.velocity ?? 0}"/>`,
        '  </joint>'
      );
      parentLink = linkName;
    });

    if (joints.length) {
      const tipLenM = (joints[joints.length - 1].length || 75) / 1000;
      lines.push(
        '  <link name="ee_tip"/>',
        '  <joint name="ee_fixed" type="fixed">',
        `    <parent link="${parentLink}"/>`,
        '    <child link="ee_tip"/>',
        `    <origin xyz="${offset(joints[joints.length - 1], tipLenM)}" rpy="0 0 0"/>`,
        '  </joint>'
      );
    }

    lines.push('</robot>');
    return lines.join('\n') + '\n';
  }

  return { parse, serialize };
})();

if (typeof globalThis !== 'undefined') globalThis.URDFCore = URDFCore;
if (typeof module !== 'undefined' && module.exports) module.exports = URDFCore;
