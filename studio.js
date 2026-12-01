(() => {
  const $ = id => document.getElementById(id);
  const { jointRange: range, closureTolerance } = RobotStudio;
  const maximumJoints = 8;
  const makeJoint = (type = 'R', axis = 'Z', value = 0, length = 75) => ({ type, axis, value, length });
  const makeLeg = (lift = 0) => [makeJoint('P', 'Z', lift)];
  const configurations = {
    serial: { topology: 'serial', branches: [], wrist: [
      makeJoint('R', 'Z', 30, 104), makeJoint('R', 'Y', -27, 110),
      makeJoint('P', 'X', 35, 58), makeJoint('R', 'Y', 42, 62)
    ] },
    parallel: { topology: 'parallel', branches: [makeLeg(20), makeLeg(20), makeLeg(20)], wrist: [] }
  };
  let model = configurations.serial, inspected = '', workspaceVisible = false;
  let workspaceKey, cachedWorkspace, currentReport;
  const view = createStudioView($('robot-view'), inspectJoint);
  const config = $('configuration');
  const groups = $('joint-groups');
  const countJoints = () => model.wrist.length + model.branches.reduce((sum, branch) => sum + branch.length, 0);
  const format = (value, digits = 2) => (Math.abs(value) < 0.5 * 10 ** -digits ? 0 : value).toFixed(digits);
  const measure = joint => `${joint.value}${joint.type === 'R' ? '°' : ' mm'}`;
  const jointsFor = group => group === 'wrist' ? model.wrist : model.branches[Number(group)];
  const liftReadout = lift => model.branches.every(leg => leg[0].value === lift) ? `${lift} mm` : '未同步';

  function getWorkspace() {
    const key = JSON.stringify(model.topology === 'serial'
      ? model.wrist.map(({ type, axis, length }) => [type, axis, length])
      : model.branches.map(leg => leg.map(({ type, axis, value }, index) => [type, axis, index === 0 ? 0 : value])));
    if (key !== workspaceKey) {
      cachedWorkspace = RobotStudio.workspace(model);
      workspaceKey = key;
    }
    return cachedWorkspace;
  }

  function workspaceDescription(space) {
    if (space.kind === 'unsupported') return '各支链首关节需设为 P/Z 才能计算同步升降行程。';
    if (space.kind === 'empty') return '当前配置同步升降时无法闭环，可调整支链配置。';
    if (space.kind === 'parallel-lift') {
      const [low, high] = space.points;
      return `平台中心 Z ${format(low[2], 1)} 至 ${format(high[2], 1)} mm · 其余关节固定`;
    }
    return `${space.points.length} 个末端位置采样点 · 按设定的关节行程`;
  }

  function download(name, payload, type) {
    const url = URL.createObjectURL(new Blob([payload], { type }));
    const link = document.createElement('a');
    link.href = url;
    link.download = name;
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
    $('export-status').textContent = `已生成 ${name}`;
  }

  function inspectJoint(key) {
    inspected = key;
    $('joint-inspect').value = key;
    groups.querySelectorAll('.joint').forEach(row =>
      row.classList.toggle('is-inspected', `${row.dataset.group}:${row.dataset.index}` === key));
    renderPose();
  }

  function countSelect(id, label, current, min, max, action, group = '') {
    const options = Array.from({ length: max - min + 1 }, (_, index) => {
      const value = min + index;
      return `<option value="${value}" ${current === value ? 'selected' : ''}>${value}</option>`;
    }).join('');
    return `<label class="select-row" for="${id}">${label}
      <select id="${id}" data-action="${action}" data-group="${group}">${options}</select></label>`;
  }

  function renderConfiguration(preserveGroups = true) {
    const open = preserveGroups ? [...groups.querySelectorAll('details[open]')].map(el => el.dataset.group) : [];
    const spare = maximumJoints - countJoints();
    document.querySelectorAll('[data-topology]').forEach(button =>
      button.setAttribute('aria-pressed', button.dataset.topology === model.topology));
    $('joint-budget').textContent = `活动关节 ${countJoints()} / ${maximumJoints}`;
    config.innerHTML = model.topology === 'serial'
      ? countSelect('arm-count', '关节数', model.wrist.length, 1, maximumJoints, 'joint-count', 'wrist')
      : countSelect('branch-count', '并联支链数', model.branches.length, 2, model.branches.length + spare, 'branch-count');
    if (model.branches.length && model.branches.every(leg => leg[0].type === 'P' && leg[0].axis === 'Z')) {
      const lift = model.branches[0][0].value;
      config.insertAdjacentHTML('beforeend', `<label class="slider">支链同步升降
        <input type="range" data-action="lift" min="-100" max="100" value="${lift}"><output>${liftReadout(lift)}</output>
      </label>`);
    }

    const sections = model.branches.map((joints, index) => [String(index), `支链 ${index + 1}`, joints]);
    if (model.wrist.length) sections.push(['wrist', '串联臂', model.wrist]);
    const options = sections.flatMap(([group,label,joints]) =>
      joints.map((_,i)=>({ key:`${group}:${i}`, label:`${label} · J${i+1}` })));
    if (!options.some(option=>option.key===inspected)) inspected='';
    $('joint-inspect').innerHTML='<option value="">整机</option>' + options.map(({key,label}) =>
      `<option value="${key}">${label}</option>`).join('');
    $('joint-inspect').value=inspected;
    groups.innerHTML = sections.map(([group, label, joints], index) => {
      const opened = open.includes(group) || (!open.length && (index === 0 || group === 'wrist'));
      const counter = model.topology === 'serial' ? '' :
        countSelect(`count-${group}`, '活动关节数', joints.length, 1, joints.length + spare, 'joint-count', group);
      return `<details class="group" data-group="${group}" ${opened ? 'open' : ''}>
        <summary>${label} <span>${joints.length} 个关节</span></summary>
        <div class="group-content">${counter}${joints.map((joint, i) => jointMarkup(joint, group, label, i)).join('')}</div>
      </details>`;
    }).join('');
  }

  function jointMarkup(joint, group, label, index) {
    const fieldLabel = `${label} J${index + 1}`;
    const axisOptions = ['X', 'Y', 'Z'].map(axis =>
      `<option value="${axis}" ${joint.axis === axis ? 'selected' : ''}>${axis} 轴</option>`).join('');
    return `<div class="joint ${inspected===`${group}:${index}`?'is-inspected':''}" data-group="${group}" data-index="${index}">
      <strong>J${index + 1}</strong>
      <select data-action="type" aria-label="${fieldLabel} 类型">
        <option value="R" ${joint.type === 'R' ? 'selected' : ''}>R 转动</option>
        <option value="P" ${joint.type === 'P' ? 'selected' : ''}>P 移动</option>
      </select>
      <select data-action="axis" aria-label="${fieldLabel} 本地轴">${axisOptions}</select>
      <label class="slider">
        <span>关节量</span>
        <input aria-label="${fieldLabel} 关节量" data-action="value" type="range" min="-${range(joint)}" max="${range(joint)}" value="${joint.value}">
        <output>${measure(joint)}</output>
      </label>
      ${group === 'wrist' ? `<label class="length">连杆长度 mm
        <input type="number" aria-label="${fieldLabel} 连杆长度" data-action="length" min="20" max="250" value="${joint.length}">
      </label>` : ''}
    </div>`;
  }

  function renderPose(fit = false) {
    const result = RobotStudio.evaluate(model);
    const { position, angles, singular } = RobotStudio.pose(result.matrix);
    const { platform } = result;
    const openLoop = platform && platform.maximumError > closureTolerance;
    const ambiguous = platform && !platform.fullOrientation;
    const state = openLoop ? 'open' : ambiguous ? 'underdetermined' : 'valid';
    const status = openLoop ? '闭环未通过 · 位置仅供参考' :
      ambiguous ? '接点闭合 · 姿态欠定' :
      platform ? '闭环通过' : '正运动学已计算';
    $('result-title').textContent = platform ? '平台位姿' : '末端位姿';
    $('model-name').textContent = platform ? '并联' : '串联';
    if ($('pose-status').textContent !== status) $('pose-status').textContent = status;
    $('pose-status').dataset.state = openLoop || ambiguous ? 'approximate' : 'valid';
    ['x', 'y', 'z'].forEach((axis, index) => $(`position-${axis}`).textContent = format(position[index]));
    ['z', 'y', 'x'].forEach((axis, index) =>
      $(`angle-${axis}`).textContent = state === 'valid' ? `${format(angles[index], 1)}°` : '—');
    $('singular-note').hidden = !singular || state !== 'valid';
    $('matrix-table').hidden = state !== 'valid';
    $('matrix-note').hidden = state === 'valid';
    $('matrix-note').textContent = openLoop ? '接点误差超过 0.05 mm。' : '接点不足，不能唯一确定平台姿态。';
    if (state === 'valid') $('pose-matrix').innerHTML = result.matrix.map(row =>
      `<tr>${row.map(value => `<td>${format(value, 3)}</td>`).join('')}</tr>`).join('');
    $('closure').hidden = !platform;
    if (platform) {
      $('closure-error').textContent = `最大 ${format(platform.maximumError, 3)} mm`;
      $('closure-error').dataset.warning = String(Boolean(openLoop));
      $('closure-legs').innerHTML = platform.errors.map((error, index) =>
        `<div class="leg-error" data-warning="${error > closureTolerance}"><span>支链 ${index+1}</span><span>${format(error, 3)} mm</span></div>`).join('');
    }
    $('joint-inspector').hidden = !inspected;
    if (inspected) {
      const [group, index] = inspected.split(':');
      const joint = jointsFor(group)[index];
      const chain = result.chains[group === 'wrist' ? model.branches.length : Number(group)];
      const segment = chain.segments[index];
      const vector = values => `(${values.map(value => format(value, 2)).join(', ')})`;
      $('inspection-motion').textContent = `${joint.type} · ${joint.axis} 轴 · ${measure(joint)}`;
      $('inspection-origin').textContent = vector(segment.origin);
      $('inspection-axis').textContent = vector(segment.axis);
    }
    currentReport = {
      version: 'RoboLab 2.0', topology: model.topology, poseStatus: state,
      units: { position: 'mm', angle: 'degree' }, referenceFrame: 'base',
      configuration: platform ? { branches: model.branches } : { joints: model.wrist },
      positionMm: openLoop ? null : position,
      anglesZYXDeg: state === 'valid' ? angles : null,
      eulerSingular: state === 'valid' ? singular : null,
      transform: state === 'valid' ? result.matrix : null,
      fittedReferencePositionMm: openLoop ? position : null,
      closure: platform ? {
        toleranceMm: closureTolerance, maximumMm: platform.maximumError, branchesMm: platform.errors
      } : null
    };
    const space = workspaceVisible ? getWorkspace() : null;
    $('workspace-summary').hidden = !space;
    if (space) $('workspace-summary').textContent = workspaceDescription(space);
    view.update(result, fit, inspected, space);
  }

  function updateSlider(input, joint) {
    input.min = -range(joint);
    input.max = range(joint);
    input.value = joint.value;
    input.parentElement.querySelector('output').textContent = measure(joint);
  }

  function applyStructure(event) {
    const { action, group } = event.target.dataset;
    if (action !== 'branch-count' && action !== 'joint-count') return;
    const count = Number(event.target.value);
    const focusId = event.target.id;
    if (action === 'branch-count') {
      const first = model.branches[0][0];
      const lift = first.type === 'P' && first.axis === 'Z' ? first.value : 0;
      model.branches = Array.from({ length: count }, (_, index) => model.branches[index] ?? makeLeg(lift));
    } else {
      const joints = jointsFor(group);
      if (count < joints.length) joints.length = count;
      while (joints.length < count) joints.push(makeJoint());
    }
    renderConfiguration();
    $(focusId).focus();
    renderPose(true);
  }

  function applyJointValue(event) {
    const { action } = event.target.dataset;
    if (action !== 'value') return;
    const row = event.target.closest('.joint');
    const joint = jointsFor(row.dataset.group)[Number(row.dataset.index)];
    joint.value = Number(event.target.value);
    event.target.parentElement.querySelector('output').textContent = measure(joint);
    const lift = config.querySelector('[data-action="lift"]');
    if (lift) lift.parentElement.querySelector('output').textContent = liftReadout(Number(lift.value));
    renderPose();
  }

  function applyJointSettings(event) {
    const field = event.target;
    const { action } = field.dataset;
    if (!['type', 'axis', 'length'].includes(action)) return;
    const row = field.closest('.joint');
    const joint = jointsFor(row.dataset.group)[Number(row.dataset.index)];
    if (action === 'length') {
      if (Number.isFinite(field.valueAsNumber)) joint.length = Math.max(20, Math.min(250, field.valueAsNumber));
      field.value = joint.length;
    } else {
      joint[action] = field.value;
      if (action === 'type') joint.value = 0;
      renderConfiguration();
      groups.querySelector(`.joint[data-group="${row.dataset.group}"][data-index="${row.dataset.index}"] [data-action="${action}"]`).focus();
    }
    renderPose(action === 'length' || workspaceVisible);
  }

  document.querySelectorAll('[data-topology]').forEach(button => button.addEventListener('click', () => {
    model = configurations[button.dataset.topology];
    inspected = '';
    $('export-status').textContent = '';
    renderConfiguration(false);
    renderPose(true);
  }));
  document.querySelectorAll('[data-view]').forEach(button => button.addEventListener('click', () => view.orient(button.dataset.view)));
  document.querySelectorAll('[data-zoom]').forEach(button => {
    button.addEventListener('click', () => view.zoomBy(Number(button.dataset.zoom)));
  });
  $('workspace-toggle').addEventListener('click', event => {
    workspaceVisible = !workspaceVisible;
    event.currentTarget.setAttribute('aria-pressed', String(workspaceVisible));
    renderPose(true);
  });
  $('export-pose').addEventListener('click', () => {
    download('RoboLab-位姿报告.json', JSON.stringify(currentReport, null, 2), 'application/json');
  });
  $('export-workspace').addEventListener('click', () => {
    const space = getWorkspace();
    if (!space.points.length) {
      $('export-status').textContent = workspaceDescription(space);
      return;
    }
    const header = 'kind,x_mm,y_mm,z_mm';
    const rows = space.points.map(p => [space.kind, ...p.map(v => format(v, 4))].join(','));
    download('RoboLab-工作空间.csv', [header, ...rows].join('\r\n') + '\r\n', 'text/csv;charset=utf-8');
  });
  $('joint-inspect').addEventListener('change', event => inspectJoint(event.target.value));
  config.addEventListener('change', applyStructure);
  groups.addEventListener('change', applyStructure);
  groups.addEventListener('change', applyJointSettings);
  groups.addEventListener('input', applyJointValue);
  config.addEventListener('input', event => {
    if (event.target.dataset.action !== 'lift') return;
    const lift = Number(event.target.value);
    model.branches.forEach((leg, index) => {
      leg[0].value = lift;
      updateSlider(groups.querySelector(`.joint[data-group="${index}"][data-index="0"] [data-action="value"]`), leg[0]);
    });
    event.target.parentElement.querySelector('output').textContent = `${lift} mm`;
    renderPose();
  });
  $('zero').addEventListener('click', () => {
    model.branches.flat().concat(model.wrist).forEach(joint => joint.value = 0);
    renderConfiguration();
    renderPose(true);
  });
  renderConfiguration(false);
  renderPose(true);
})();
