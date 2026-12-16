/* Lightweight zero-dependency URDF parser & exporter for RoboLab 2.0 (works in Browser & Node.js) */
const URDFCore = (() => {
  const RAD2DEG = 180 / Math.PI;
  const DEG2RAD = Math.PI / 180;

  function attr(tag, name) {
    const m = tag.match(new RegExp(`${name}\\s*=\\s*["']([^"']+)["']`, 'i'));
    return m ? m[1].trim() : '';
  }

  function vec3(str, fallback = [0, 0, 0]) {
    if (!str) return fallback.slice();
    const parts = str.trim().split(/\s+/).map(Number);
    return parts.length >= 3 && parts.every(Number.isFinite) ? parts.slice(0, 3) : fallback.slice();
  }

  function dominantAxis(v) {
    const ax = Math.abs(v[0]), ay = Math.abs(v[1]), az = Math.abs(v[2]);
    if (ax >= ay && ax >= az) return 'X';
    if (ay >= ax && ay >= az) return 'Y';
    return 'Z';
  }

  function parse(xmlText) {
    if (!xmlText || typeof xmlText !== 'string') {
      return { ok: false, error: 'URDF 内容为空' };
    }
    const clean = xmlText.replace(/<!--[\s\S]*?-->/g, '');
    const robotTag = clean.match(/<robot\b[^>]*>/i);
    if (!robotTag) return { ok: false, error: '未找到 <robot> 根节点' };
    const robotName = attr(robotTag[0], 'name') || 'urdf_robot';

    // Extract link visual box/cylinder lengths as fallback for tip link length
    const linkHints = new Map();
    const linkRe = /<link\b([^>]*)>([\s\S]*?)<\/link>/gi;
    let lm;
    while ((lm = linkRe.exec(clean))) {
      const name = attr(lm[1], 'name');
      const body = lm[2];
      const boxM = body.match(/<box\b[^>]*size\s*=\s*["']([^"']+)["']/i);
      const cylM = body.match(/<cylinder\b[^>]*length\s*=\s*["']([^"']+)["']/i);
      let spanMm = 0;
      if (boxM) {
        const s = vec3(boxM[1]);
        spanMm = Math.max(...s) * 1000;
      } else if (cylM) {
        spanMm = Math.abs(Number(cylM[1]) || 0) * 1000;
      }
      if (name) linkHints.set(name, spanMm);
    }

    // Extract joints
    const rawJoints = [];
    const jointRe = /<joint\b([^>]*)>([\s\S]*?)<\/joint>/gi;
    let jm;
    while ((jm = jointRe.exec(clean))) {
      const header = jm[1];
      const body = jm[2];
      const name = attr(header, 'name') || `joint_${rawJoints.length + 1}`;
      const jtype = (attr(header, 'type') || 'fixed').toLowerCase();
      const parentM = body.match(/<parent\b[^>]*>/i);
      const childM = body.match(/<child\b[^>]*>/i);
      const originM = body.match(/<origin\b[^>]*>/i);
      const axisM = body.match(/<axis\b[^>]*>/i);
      const limitM = body.match(/<limit\b[^>]*>/i);

      const parent = parentM ? attr(parentM[0], 'link') : '';
      const child = childM ? attr(childM[0], 'link') : '';
      const xyz = originM ? vec3(attr(originM[0], 'xyz')) : [0, 0, 0];
      const rpy = originM ? vec3(attr(originM[0], 'rpy')) : [0, 0, 0];
      const axisVec = axisM ? vec3(attr(axisM[0], 'xyz'), [0, 0, 1]) : [0, 0, 1];
      const lower = limitM && attr(limitM[0], 'lower') !== '' ? Number(attr(limitM[0], 'lower')) : null;
      const upper = limitM && attr(limitM[0], 'upper') !== '' ? Number(attr(limitM[0], 'upper')) : null;

      rawJoints.push({ name, jtype, parent, child, xyz, rpy, axisVec, lower, upper });
    }

    if (!rawJoints.length) return { ok: false, error: 'URDF 中未找到任何 <joint> 定义' };

    // Order chain from root link (a parent that is never a child)
    const childrenSet = new Set(rawJoints.map(j => j.child));
    const rootJoint = rawJoints.find(j => !childrenSet.has(j.parent)) || rawJoints[0];
    const byParent = new Map();
    for (const j of rawJoints) {
      if (!byParent.has(j.parent)) byParent.set(j.parent, []);
      byParent.get(j.parent).push(j);
    }

    const ordered = [];
    const visited = new Set();
    let cur = rootJoint;
    while (cur && !visited.has(cur.name)) {
      visited.add(cur.name);
      ordered.push(cur);
      const nextList = byParent.get(cur.child);
      cur = nextList && nextList.length ? nextList[0] : null;
    }

    // Filter active movable joints (revolute, continuous, prismatic) up to 8
    const active = ordered.filter(j => ['revolute', 'continuous', 'prismatic'].includes(j.jtype)).slice(0, 8);
    if (!active.length) return { ok: false, error: 'URDF 中未找到可动关节（revolute / prismatic）' };

    let approximated = false;
    for (const j of ordered) {
      const offAxis = Math.hypot(j.xyz[1], j.xyz[2]) > 1e-4 || j.xyz[0] < -1e-4;
      const hasRpy = Math.hypot(j.rpy[0], j.rpy[1], j.rpy[2]) > 1e-3;
      if (offAxis || hasRpy) approximated = true;
    }

    const joints = active.map((j, idx) => {
      const next = active[idx + 1];
      let lengthMm = 0;
      if (next) {
        lengthMm = Math.hypot(next.xyz[0], next.xyz[1], next.xyz[2]) * 1000;
      } else {
        const downstream = (byParent.get(j.child) || []).find(c => Math.hypot(c.xyz[0], c.xyz[1], c.xyz[2]) * 1000 >= 1);
        if (downstream) {
          lengthMm = Math.hypot(downstream.xyz[0], downstream.xyz[1], downstream.xyz[2]) * 1000;
        }
      }
      if (lengthMm < 20) {
        const hint = linkHints.get(j.child) || 0;
        lengthMm = hint >= 20 ? hint : 75;
      }
      lengthMm = Math.round(Math.max(20, Math.min(250, lengthMm)));

      const isP = j.jtype === 'prismatic';
      const min = j.lower !== null && Number.isFinite(j.lower)
        ? Math.round((isP ? j.lower * 1000 : j.lower * RAD2DEG) * 10) / 10
        : (isP ? -100 : -180);
      const max = j.upper !== null && Number.isFinite(j.upper)
        ? Math.round((isP ? j.upper * 1000 : j.upper * RAD2DEG) * 10) / 10
        : (isP ? 100 : 180);

      const safeMin = Math.min(min, max);
      const safeMax = Math.max(min, max);
      const value = Math.max(safeMin, Math.min(safeMax, 0));

      return {
        name: j.name,
        type: isP ? 'P' : 'R',
        axis: dominantAxis(j.axisVec),
        value: Math.round(value * 10) / 10,
        length: lengthMm,
        min: safeMin,
        max: safeMax
      };
    });

    return { ok: true, name: robotName, joints, approximated };
  }

  function serialize(joints, robotName = 'robolab_arm') {
    const safeName = String(robotName || 'robolab_arm').replace(/[^a-zA-Z0-9_-]/g, '_');
    const lines = [
      '<?xml version="1.0"?>',
      `<robot name="${safeName}">`,
      '  <link name="base_link">',
      '    <visual>',
      '      <geometry><cylinder radius="0.045" length="0.032"/></geometry>',
      '    </visual>',
      '  </link>'
    ];

    let parentLink = 'base_link';
    joints.forEach((joint, idx) => {
      const linkName = `link_${idx + 1}`;
      const jointName = joint.name || `joint_${idx + 1}`;
      const lenM = ((joint.length || 75) / 1000).toFixed(4);
      const prevLenM = idx === 0 ? '0.0000' : ((joints[idx - 1].length || 75) / 1000).toFixed(4);
      const isP = joint.type === 'P';
      const axisMap = { X: '1 0 0', Y: '0 1 0', Z: '0 0 1' };
      const axisStr = axisMap[joint.axis] || '0 0 1';
      const minVal = Number.isFinite(joint.min) ? joint.min : (isP ? -100 : -180);
      const maxVal = Number.isFinite(joint.max) ? joint.max : (isP ? 100 : 180);
      const lower = (isP ? minVal / 1000 : minVal * DEG2RAD).toFixed(5);
      const upper = (isP ? maxVal / 1000 : maxVal * DEG2RAD).toFixed(5);

      lines.push(
        `  <link name="${linkName}">`,
        '    <visual>',
        `      <origin xyz="${(Number(lenM) * 0.5).toFixed(4)} 0 0" rpy="0 1.5708 0"/>`,
        `      <geometry><cylinder radius="0.014" length="${lenM}"/></geometry>`,
        '    </visual>',
        '  </link>',
        `  <joint name="${jointName}" type="${isP ? 'prismatic' : 'revolute'}">`,
        `    <parent link="${parentLink}"/>`,
        `    <child link="${linkName}"/>`,
        `    <origin xyz="${prevLenM} 0 0" rpy="0 0 0"/>`,
        `    <axis xyz="${axisStr}"/>`,
        `    <limit lower="${lower}" upper="${upper}" effort="50" velocity="2.0"/>`,
        '  </joint>'
      );
      parentLink = linkName;
    });

    if (joints.length) {
      const tipLenM = ((joints[joints.length - 1].length || 75) / 1000).toFixed(4);
      lines.push(
        '  <link name="ee_tip"/>',
        '  <joint name="ee_fixed" type="fixed">',
        `    <parent link="${parentLink}"/>`,
        '    <child link="ee_tip"/>',
        `    <origin xyz="${tipLenM} 0 0" rpy="0 0 0"/>`,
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
