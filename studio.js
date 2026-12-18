(() => {
  const $ = id => document.getElementById(id);
  const { jointRange: range, jointBounds, closureTolerance } = RobotStudio;
  const maximumJoints = 8;
  const makeJoint = (type = 'R', axis = 'Z', value = 0, length = 75) => ({ type, axis, value, length });
  const makeLeg = (lift = 0) => [makeJoint('P', 'Z', lift)];
  const configurations = {
    serial: { topology: 'serial', branches: [], wrist: StudioPresets.get('default-4dof').joints },
    parallel: { topology: 'parallel', branches: [makeLeg(20), makeLeg(20), makeLeg(20)], wrist: [] }
  };
  const mechanisms = {
    delta: {
      name: 'Delta', labels: ['主动臂 1', '主动臂 2', '主动臂 3'],
      units: ['°', '°', '°'], ranges: Array(3).fill(DeltaRobot.geometry.angleRange),
      home: DeltaRobot.geometry.homeAngles, values: DeltaRobot.geometry.homeAngles.slice()
    },
    stewart: {
      name: 'Stewart', labels: ['X', 'Y', 'Z', '滚转 X', '俯仰 Y', '偏航 Z'],
      units: [' mm', ' mm', ' mm', '°', '°', '°'], ranges: StewartRobot.poseRanges,
      home: StewartRobot.homePose, values: StewartRobot.homePose.slice()
    }
  };
  const stewartDemoPose = [20, -15, 250, 15, -12, 18];
  const deltaIkRanges = [[-130, 130], [-130, 130], [110, 270]];
  let topology = 'serial', model = configurations.serial, inspected = '', workspaceVisible = false;
  let deltaMode = 'fk';
  let deltaTarget = [0, 0, 195];
  let deltaIkError = '';
  let projectionMode = 'perspective';
  let gizmoEnabled = false;
  let ellipsoidEnabled = false;
  let activeMatrixCol = '';
  let ikSolverMethod = 'dls';
  let trailEnabled = false;
  let demoMotionFrame;
  let demoMotionStart = 0;
  let demoBaseCenter = null;
  let lastIkStats = null;
  let particleMode = false, particlePart = '', particleIsolated = false, exploded = false;
  let particleRanges, particleCutEnabled = false, particleCutReverse = false;
  let particleCutProgress = 50, cutScanFrame, cutScanDirection = 1, cutScanLast = 0;
  let workspaceKey, cachedWorkspace, workspaceTimer, currentReport, referencePosition;
  const view = createStudioView($('robot-view'), inspectJoint, selectParticle);
  const hudEngineBadge = $('hud-engine-badge');
  if (hudEngineBadge) {
    hudEngineBadge.textContent = view.engine === 'webgl' ? 'WebGL PBR' : '2D 视图';
  }
  const particleSelect = $('particle-part');
  const config = $('configuration');
  const groups = $('joint-groups');
  const countJoints = () => model.wrist.length + model.branches.reduce((sum, branch) => sum + branch.length, 0);
  const format = (value, digits = 2) => (Math.abs(value) < 0.5 * 10 ** -digits ? 0 : value).toFixed(digits);
  const measure = joint => `${Number(joint.value.toFixed(2))}${joint.type === 'R' ? '°' : ' mm'}`;
  const jointsFor = group => group === 'wrist' ? model.wrist : model.branches[Number(group)];
  const liftReadout = lift => model.branches.every(leg => leg[0].value === lift) ? `${lift} mm` : '未同步';

  function computeWorkspaceKey() {
    const mechanism = mechanisms[topology];
    if (mechanism) {
      return topology === 'delta' ? topology : JSON.stringify([topology, ...mechanism.values.slice(3)]);
    }
    return JSON.stringify(model.topology === 'serial'
      ? model.wrist.map(joint => [joint.type, joint.axis, joint.linkAxis ?? 'X', joint.length, ...jointBounds(joint)])
      : model.branches.map(leg => leg.map(({ type, axis, value }, index) => [type, axis, index === 0 ? 0 : value])));
  }

  function getWorkspace(deferCompute = false) {
    const key = computeWorkspaceKey();
    if (key === workspaceKey && cachedWorkspace) return cachedWorkspace;
    if (deferCompute && cachedWorkspace && workspaceKey && workspaceKey.startsWith(key.slice(0, 8))) {
      clearTimeout(workspaceTimer);
      workspaceTimer = setTimeout(() => {
        workspaceTimer = undefined;
        renderPose(false);
      }, 120);
      return cachedWorkspace;
    }
    clearTimeout(workspaceTimer);
    workspaceTimer = undefined;
    const mechanism = mechanisms[topology];
    if (mechanism) {
      cachedWorkspace = topology === 'delta'
        ? DeltaRobot.workspace() : { ...StewartRobot.workspace(mechanism.values), kind: 'stewart-samples' };
    } else {
      cachedWorkspace = RobotStudio.workspace(model);
    }
    workspaceKey = key;
    return cachedWorkspace;
  }

  function workspaceDescription(space) {
    if (space.kind === 'unsupported') return '各支链首关节需设为 P/Z 才能计算同步升降行程。';
    if (space.kind === 'empty') return '当前配置同步升降时无法闭环，可调整支链配置。';
    if (space.kind === 'parallel-lift') {
      const [low, high] = space.points;
      return `虚线为同步行程 · 平台中心 Z ${format(low[2], 1)} 至 ${format(high[2], 1)} mm · 其余关节固定`;
    }
    if (!space.points.length) return '在当前姿态和支链行程条件下，采样未找到可达位置。';
    const basis = {
      'delta-samples': '三个主动臂角度采样，动平台姿态固定',
      'stewart-samples': '固定当前姿态，按六支链行程筛选',
      'serial-samples': '按关节行程采样'
    };
    return `${space.points.length} 个可达位置样本 · ${basis[space.kind]} · 蓝至绿表示 Z 由低到高`;
  }

  function visibleWorkspace(deferCompute = false) {
    const space = workspaceVisible && !particleMode ? getWorkspace(deferCompute) : null;
    const summary = $('workspace-summary');
    summary.hidden = !space;
    if (space) summary.textContent = workspaceDescription(space);
    return space;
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

  function syncIsolateButton() {
    const button = $('particle-isolate');
    if (!particlePart) particleIsolated = false;
    button.disabled = !particlePart;
    button.setAttribute('aria-pressed', String(particleIsolated));
    button.textContent = particleIsolated ? '恢复整机' : '仅看此件';
  }

  function syncCutScanButton() {
    const scanning = cutScanFrame !== undefined;
    const button = $('particle-cut-scan');
    button.setAttribute('aria-pressed', String(scanning));
    button.textContent = scanning ? '暂停扫描' : '自动扫描';
  }

  function stopCutScan() {
    if (cutScanFrame !== undefined) {
      cancelAnimationFrame(cutScanFrame);
      cutScanFrame = undefined;
    }
    cutScanLast = 0;
    syncCutScanButton();
  }

  function startCutScan() {
    if (!particleMode || !particleCutEnabled || cutScanFrame !== undefined) return;
    if (particleCutProgress >= 99.5) cutScanDirection = -1;
    else if (particleCutProgress <= 0.5) cutScanDirection = 1;
    cutScanLast = performance.now();
    function step(now) {
      if (!particleMode || !particleCutEnabled) {
        stopCutScan();
        return;
      }
      const dt = Math.min(0.1, Math.max(0, (now - cutScanLast) / 1000));
      cutScanLast = now;
      const next = StudioParticles.advanceScan(particleCutProgress, cutScanDirection, dt);
      particleCutProgress = next.progress;
      cutScanDirection = next.direction;
      $('particle-cut-position').value = particleCutProgress.toFixed(1);
      updateParticleDisplay();
      cutScanFrame = requestAnimationFrame(step);
    }
    cutScanFrame = requestAnimationFrame(step);
    syncCutScanButton();
  }

  function selectParticle(key) {
    particlePart = key;
    if (!key) particleIsolated = false;
    particleSelect.value = key;
    syncIsolateButton();
    view.selectParticle(key, particleIsolated);
  }

  function particleDisplay() {
    const style = $('particle-style').value;
    $('robot-view').dataset.particleStyle = style;
    const isolated = Boolean(particleIsolated && particlePart);
    if (!particleCutEnabled) return { style, cut: null, isolated };
    const axis = Number($('particle-cut-axis').value);
    const slider = $('particle-cut-position');
    const [low, high] = (particleRanges ?? [[0, 0], [0, 0], [0, 0]])[axis];
    const value = low + (high - low) * particleCutProgress / 100;
    const display = `${'XYZ'[axis]} ${particleCutReverse ? '≥' : '≤'} ${format(value, 1)} mm`;
    $('particle-cut-value').textContent = display;
    slider.setAttribute('aria-valuetext', display);
    return { style, cut: { axis, value, reverse: particleCutReverse, ranges: particleRanges }, isolated };
  }

  function updateParticleDisplay() {
    view.setParticleDisplay(particleDisplay());
  }

  function updateTelemetryHud() {
    const badge = $('hud-mode-badge');
    const metric = $('hud-solver-text');
    if (!badge || !metric) return;
    const isDemo = demoMotionFrame !== undefined;
    const isIk = isDemo || gizmoEnabled || (topology === 'delta' && deltaMode === 'ik') || topology === 'stewart';
    badge.dataset.mode = isDemo ? 'demo' : (isIk ? 'ik' : 'fk');
    badge.textContent = isDemo ? '自动演示' : (isIk ? 'IK 逆解' : 'FK 正解');
    if (topology === 'serial' && lastIkStats && (isDemo || gizmoEnabled)) {
      const tag = lastIkStats.method.toUpperCase();
      metric.textContent = `${tag} · 误差 ${format(lastIkStats.error, 2)} mm · ${lastIkStats.iterations} 步 · ${format(lastIkStats.solveMs, 2)} ms`;
    } else if (topology === 'delta' && (isDemo || deltaMode === 'ik')) {
      metric.textContent = deltaIkError ? `解析逆解 · 超限` : `解析逆解 · 误差 0.00 mm`;
    } else if (topology === 'stewart') {
      const okCount = currentReport?.legs ? currentReport.legs.filter(l => l.withinStroke).length : 6;
      metric.textContent = `六缸解析逆解 · ${okCount}/6 在行程内`;
    } else {
      metric.textContent = '';
    }
  }

  // Parallel lessons drive task-space coordinates or independent branches.
  // Serial lessons go through the normal CSV player and its limit checks.
  let sequence;
  function stopSequence() {
    if (!sequence) return;
    cancelAnimationFrame(sequence.frame);
    sequence = undefined;
    $('replay-hud').hidden = true;
  }

  function sequenceReadout() {
    const {time, duration, frame, action} = sequence;
    $('replay-hud').hidden = false;
    $('replay-source').textContent = action;
    $('replay-clock').textContent = `${time.toFixed(2)} / ${duration.toFixed(2)} s`;
    $('replay-meter').style.transform = `scaleX(${time / duration})`;
    $('replay-seek').max = duration;
    $('replay-seek').value = time;
    $('replay-toggle').textContent = frame != null ? '暂停回放' : time >= duration ? '重新播放' : '继续播放';
  }

  function seekSequence(t, fit = false) {
    sequence.time = Math.max(0, Math.min(sequence.duration,t));
    const values = StudioDemos.sample(sequence.id, sequence.time);
    if (topology === 'parallel') {
      model.branches.forEach((leg,i) => {
        leg[0].value = values[i];
        updateSlider(groups.querySelector(`.joint[data-group="${i}"] [data-action="value"]`),leg[0]);
      });
      const lift = config.querySelector('[data-action="lift"]');
      lift.value = values[0];
      lift.parentElement.querySelector('output').textContent = liftReadout(values[0]);
    } else {
      const delta = topology === 'delta';
      if (delta) {
        const solution = DeltaRobot.inverse(values);
        if (solution.kind !== 'valid') {
          stopSequence();
          deltaIkError = '演示目标超出当前构型的可达范围';
          renderDeltaIkReadout();
          return;
        }
        deltaTarget = values;
        mechanisms.delta.values = solution.angles;
        renderDeltaIkReadout();
      } else mechanisms.stewart.values = values;
      const fields = config.querySelectorAll(delta ? '[data-delta-ik-axis]' : '[data-mechanism-index]');
      fields.forEach((input,i) => {
        input.value = values[i];
        input.parentElement.querySelector('output').textContent = format(values[i],1) + (delta ? ' mm' : mechanisms.stewart.units[i]);
      });
    }
    renderPose(fit,true);
    sequenceReadout();
  }

  function playSequence() {
    const current = sequence;
    if (current.time >= current.duration) seekSequence(0);
    const start = performance.now() - current.time * 1000;
    function tick(now) {
      if (sequence !== current) return;
      const time = (now-start)/1000;
      current.frame = time < current.duration ? requestAnimationFrame(tick) : undefined;
      seekSequence(time);
    }
    current.frame = requestAnimationFrame(tick);
    sequenceReadout();
  }

  function pauseSequence() {
    cancelAnimationFrame(sequence.frame);
    sequence.frame = undefined;
    sequenceReadout();
  }

  $('replay-toggle').addEventListener('click', () => {
    if (sequence) sequence.frame != null ? pauseSequence() : playSequence();
  });
  $('replay-seek').addEventListener('input', event => {
    if (!sequence) return;
    const t = event.target.valueAsNumber;
    pauseSequence();
    seekSequence(t);
  });

  function stopDemoMotion() {
    stopSequence();
    if (demoMotionFrame !== undefined) {
      cancelAnimationFrame(demoMotionFrame);
      demoMotionFrame = undefined;
    }
    demoBaseCenter = null;
    view.setTargetMarker?.(null);
    const btn = $('demo-motion-toggle');
    if (btn) {
      btn.setAttribute('aria-pressed', 'false');
      btn.textContent = '自动演示';
    }
    updateTelemetryHud();
  }

  function startDemoMotion() {
    if (demoMotionFrame !== undefined || particleMode || topology === 'parallel') return;
    stopSequence();
    engineering.interrupt();
    if (!trailEnabled) {
      trailEnabled = true;
      $('trail-toggle')?.setAttribute('aria-pressed', 'true');
      view.setTrailEnabled?.(true);
    }
    view.clearTrail?.();
    demoBaseCenter = currentReport?.positionMm ? currentReport.positionMm.slice() : [150, 0, 120];
    demoMotionStart = performance.now();
    const btn = $('demo-motion-toggle');
    if (btn) {
      btn.setAttribute('aria-pressed', 'true');
      btn.textContent = '停止演示';
    }
    function tick(now) {
      if (demoMotionFrame === undefined || particleMode || topology === 'parallel') {
        stopDemoMotion();
        return;
      }
      const t = (now - demoMotionStart) / 1000 * 1.15;
      let target;
      if (topology === 'delta') {
        target = [Math.sin(t) * 72, Math.sin(2 * t) * 48, 195 + Math.cos(t) * 26];
      } else if (topology === 'stewart') {
        target = [Math.sin(t) * 28, Math.sin(2 * t) * 22, 245 + Math.cos(t) * 16];
      } else {
        target = [
          demoBaseCenter[0] + Math.sin(t) * 44,
          demoBaseCenter[1] + Math.sin(2 * t) * 52,
          demoBaseCenter[2] + Math.cos(t) * 32
        ];
      }
      view.setTargetMarker?.(target);
      handleGizmoDrag(target);
      demoMotionFrame = requestAnimationFrame(tick);
    }
    demoMotionFrame = requestAnimationFrame(tick);
    updateTelemetryHud();
  }

  function handleGizmoDrag(nextTarget) {
    stopSequence();
    engineering.interrupt();
    if (topology === 'serial' && typeof RobotStudio.solveSerialIK === 'function') {
      const solved = RobotStudio.solveSerialIK(model, nextTarget, { method: ikSolverMethod, maxIter: ikSolverMethod === 'ccd' ? 32 : 26, tolerance: 0.35 });
      if (solved) lastIkStats = solved;
      if (!solved) return;
      solved.values.forEach((val, idx) => {
        model.wrist[idx].value = val;
        const slider = groups.querySelector(`.joint[data-group="wrist"][data-index="${idx}"] [data-action="value"]`);
        if (slider) {
          slider.value = val;
          slider.parentElement.querySelector('output').textContent = measure(model.wrist[idx]);
        }
      });
      renderPose(false, true);
      return;
    }
    if (topology === 'delta') {
      const clamped = nextTarget.map((v, i) => Math.max(deltaIkRanges[i][0], Math.min(deltaIkRanges[i][1], v)));
      const inv = DeltaRobot.inverse(clamped);
      if (inv.kind === 'valid') {
        deltaTarget = clamped.slice();
        deltaIkError = '';
        mechanisms.delta.values = inv.angles.map(a => Number(a.toFixed(2)));
        if (deltaMode === 'ik') {
          clamped.forEach((v, i) => {
            const inp = config.querySelector(`[data-delta-ik-axis="${i}"]`);
            if (inp) { inp.value = Math.round(v); inp.parentElement.querySelector('output').textContent = `${Math.round(v)} mm`; }
          });
          renderDeltaIkReadout();
        } else {
          mechanisms.delta.values.forEach((v, i) => {
            const inp = config.querySelector(`[data-mechanism-index="${i}"]`);
            if (inp) { inp.value = v; inp.parentElement.querySelector('output').textContent = `${format(v, 1)}°`; }
          });
        }
        renderPose(false, true);
      }
      return;
    }
    if (topology === 'stewart') {
      for (let i = 0; i < 3; i++) {
        const [min, max] = mechanisms.stewart.ranges[i];
        const v = Math.round(Math.max(min, Math.min(max, nextTarget[i])));
        mechanisms.stewart.values[i] = v;
        const inp = config.querySelector(`[data-mechanism-index="${i}"]`);
        if (inp) { inp.value = v; inp.parentElement.querySelector('output').textContent = `${v}${mechanisms.stewart.units[i]}`; }
      }
      renderPose(false, true);
    }
  }

  function renderView(result, fit, deferWorkspace = false) {
    engineering.sync(topology === 'serial', result, currentReport, particleMode);
    if (sequence && !particleMode) result.showcase = StudioDemos.frame(sequence.id,sequence.time,currentReport.positionMm);
    if (topology === 'serial') result.joints = model.wrist;
    if (topology === 'serial' && StudioPresets.isAxial(model.wrist)) {
      result.axial = model.wrist;
    }
    $('inspect-bar').hidden = particleMode || Boolean(result.mechanism);
    const effectorSelect = $('effector-select');
    if (effectorSelect) effectorSelect.hidden = particleMode || topology !== 'serial';
    const openInIk = $('open-in-ik');
    if (openInIk) {
      openInIk.hidden = topology !== 'serial';
      if (topology === 'serial') {
        const hasP = model.wrist.some(j => j.type !== 'R');
        const rotaryCount = model.wrist.filter(j => j.type === 'R').length;
        openInIk.disabled = rotaryCount === 0;
        openInIk.textContent = hasP
          ? '在逆运动学中求解（仅提取 R 轴） →'
          : (rotaryCount > 6 ? '在逆运动学中求解（前 6 轴） →' : '在逆运动学中求解 →');
        openInIk.title = hasP
          ? '逆运动学实验台仅支持 1–6 轴纯旋转（R）串联臂，移交时将自动跳过移动副 P；若需两边末端位姿完全一致，请先选纯旋转构型（如 UR 6-DOF / PUMA 560）或将 P 改为 R。'
          : '将当前串联臂构型、关节角与限位一键传入逆运动学实验台';
      }
    }
    const exportUrdfBtn = $('export-urdf');
    if (exportUrdfBtn) exportUrdfBtn.hidden = topology !== 'serial';
    const solverSel = $('ik-solver-select');
    if (solverSel) solverSel.hidden = particleMode || topology !== 'serial';
    const demoBtn = $('demo-motion-toggle');
    if (demoBtn) {
      demoBtn.hidden = particleMode || topology === 'parallel';
      if (demoMotionFrame === undefined) {
        demoBtn.textContent = engineering.drawing === 'axial' ? '重画六边形' : engineering.drawing ? '重画圆周' : '自动演示';
        demoBtn.title = engineering.drawing ? '从起点重新绘制 (D)' : '启动 3D 空间 8 字形自动追踪演示 (D)';
      }
    }
    const trailBtn = $('trail-toggle');
    if (trailBtn) trailBtn.hidden = particleMode;
    const trailClearBtn = $('trail-clear');
    if (trailClearBtn) trailClearBtn.hidden = particleMode || !trailEnabled;

    if (!particleMode && trailEnabled && currentReport?.positionMm && !result.axialStroke) {
      view.pushTrailPoint?.(currentReport.positionMm);
    }
    updateTelemetryHud();
    $('robot-view').parentElement.classList.toggle('axial-stage', Boolean(result.showcase));
    if (result.showcase) {
      const {id,phase} = result.showcase;
      $('hud-mode-badge').dataset.mode = 'demo';
      $('hud-mode-badge').textContent = id === 'axial' ? 'AXIAL · 6R' : StudioDemos.get(id).name;
      $('hud-solver-text').textContent = id === 'axial' ? 'RoboLab 六边形 · 98 mm'
        : id === 'puma-6dof' ? '圆周 · R45 mm'
        : id === 'practice' ? `J3 · ${format(model.wrist[2].value,1)} / 60 mm`
        : id === 'assembly' ? `J4 保持推力 ${format(currentReport.staticEstimate.efforts[3].holding,2)} N`
        : id === 'parallel' ? $('closure-error').textContent
        : id === 'stewart-sim' ? `${currentReport.legs.filter(l => l.withinStroke).length} / 6 缸在行程内`
        : id === 'ur-6dof' ? `TCP 偏移 ${format(result.showcase.drift,4)} mm`
        : '模拟 · ' + phase;
    }
    const gizmoBtn = $('gizmo-toggle');
    if (gizmoBtn) gizmoBtn.hidden = particleMode || topology === 'parallel';
    const ellipBtn = $('ellipsoid-toggle');
    if (ellipBtn) ellipBtn.hidden = particleMode || topology !== 'serial';

    // Sync Manipulability Ellipsoid
    const ellipHud = $('ellipsoid-hud');
    if (!particleMode && topology === 'serial' && ellipsoidEnabled && typeof RobotStudio.manipulabilityEllipsoid === 'function') {
      const ellip = RobotStudio.manipulabilityEllipsoid(model);
      view.setEllipsoid?.(ellip);
      if (ellipHud && ellip) {
        ellipHud.hidden = false;
        ellipHud.dataset.status = ellip.status;
        const label = ellip.status === 'singular' ? '接近奇异' : ellip.status === 'caution' ? '各向异性偏高' : '灵巧度良好';
        const kappaText = Number.isFinite(ellip.conditionNumber) && ellip.conditionNumber < 999 ? format(ellip.conditionNumber, 1) : '∞';
        ellipHud.textContent = `可操作度椭球 · κ=${kappaText} · 各向同性 ${Math.round(ellip.isotropy * 100)}% · ${label}`;
      }
    } else {
      view.setEllipsoid?.(null);
      if (ellipHud) ellipHud.hidden = true;
    }

    // Sync 3D Interactive Translation Gizmo
    const gizmoCenter = (!particleMode && gizmoEnabled && topology !== 'parallel' && currentReport?.positionMm)
      ? currentReport.positionMm : null;
    view.setGizmo?.(Boolean(gizmoCenter), gizmoCenter, handleGizmoDrag);

    // Sync Matrix Column Highlight
    view.setMatrixHighlight?.(activeMatrixCol && currentReport?.transform ? currentReport.transform : null, activeMatrixCol);
    $('view-help').textContent = (particleMode ? '点击粒子或下拉选部件，可仅看此件或剖切扫描。视图操作不改计算与导出。'
      : result.mechanism ? '' : result.engineering?.objects.length ? '点击工件编辑属性。' : '点击关节查看数据。') + '左键拖动旋转，右键或 Shift+拖动平移，滚轮或双指缩放。';
    const workspace = visibleWorkspace(deferWorkspace);
    if (!particleMode) {
      view.update(result, fit, inspected, workspace);
      return;
    }
    const parts = StudioParticles.build(result, view.surfaceSamples?.(result));
    const options = Array.from(particleSelect.options).slice(1);
    if (options.length !== parts.length || parts.some((part, i) =>
      part.id !== options[i].value || part.label !== options[i].text)) {
      particleSelect.replaceChildren(new Option('整机', ''), ...parts.map(part => new Option(part.label, part.id)));
    }
    if (!parts.some(part => part.id === particlePart)) {
      particlePart = '';
      particleIsolated = false;
    }
    particleSelect.value = particlePart;
    syncIsolateButton();
    particleRanges = StudioParticles.bounds(parts);
    view.update(result, fit, particlePart, workspace, { parts, ...particleDisplay() });
  }

  function countSelect(id, label, current, min, max, action, group = '') {
    const options = Array.from({ length: max - min + 1 }, (_, index) => {
      const value = min + index;
      return `<option value="${value}" ${current === value ? 'selected' : ''}>${value}</option>`;
    }).join('');
    return `<label class="select-row" for="${id}">${label}
      <select id="${id}" data-action="${action}" data-group="${group}">${options}</select></label>`;
  }

  function renderDeltaIkReadout() {
    const el = $('delta-ik-readout');
    if (!el) return;
    if (deltaIkError) {
      el.dataset.state = 'warn';
      el.textContent = `不可达：${deltaIkError}`;
    } else {
      el.dataset.state = 'ok';
      const [a1, a2, a3] = mechanisms.delta.values;
      el.textContent = `解析逆解：θ₁=${format(a1, 1)}° · θ₂=${format(a2, 1)}° · θ₃=${format(a3, 1)}°`;
    }
  }

  function renderConfiguration(preserveGroups = true) {
    document.querySelectorAll('[data-topology]').forEach(button =>
      button.setAttribute('aria-pressed', button.dataset.topology === topology));
    const mechanism = mechanisms[topology];
    if (mechanism) {
      $('joint-budget').textContent = topology === 'delta'
        ? (deltaMode === 'ik' ? '解析逆解 · 拖动目标 XYZ 实时反算主动臂角' : '三轴平移 · 动平台朝向固定')
        : `六轴位姿 · 支链长度 ${StewartRobot.stroke.join('–')} mm`;
      groups.replaceChildren();
      if (topology === 'delta') {
        const modeBar = `<div class="delta-mode-toggle" role="group" aria-label="Delta 求解模式">
          <button type="button" data-delta-mode="fk" aria-pressed="${deltaMode === 'fk'}">正解 FK（角度）</button>
          <button type="button" data-delta-mode="ik" aria-pressed="${deltaMode === 'ik'}">逆解 IK（XYZ）</button>
        </div>`;
        if (deltaMode === 'ik') {
          const ikLabels = ['目标 X', '目标 Y', '目标 Z'];
          config.innerHTML = `${modeBar}<div class="mechanism-controls">${ikLabels.map((label, index) => {
            const [min, max] = deltaIkRanges[index];
            const value = Math.round(deltaTarget[index]);
            return `<label class="slider"><span>${label}</span>
              <input type="range" data-delta-ik-axis="${index}" min="${min}" max="${max}" step="1" value="${value}" aria-label="${label} 毫米">
              <output>${value} mm</output></label>`;
          }).join('')}</div><p id="delta-ik-readout" class="delta-ik-readout" role="status"></p>`;
          renderDeltaIkReadout();
          return;
        }
        config.innerHTML = `${modeBar}<div class="mechanism-controls">${mechanism.labels.map((label, index) => {
          const [min, max] = mechanism.ranges[index], value = Number(format(mechanism.values[index], 1));
          const unit = mechanism.units[index];
          return `<label class="slider"><span>${label}</span>
            <input type="range" data-mechanism-index="${index}" min="${min}" max="${max}" step="0.5" value="${value}"
              aria-label="${label} 角度">
            <output>${value}${unit}</output></label>`;
        }).join('')}</div>`;
        return;
      }
      config.innerHTML = `<div class="mechanism-controls">${mechanism.labels.map((label, index) => {
        const [min, max] = mechanism.ranges[index], value = mechanism.values[index];
        const unit = mechanism.units[index];
        return `<label class="slider"><span>${label}</span>
          <input type="range" data-mechanism-index="${index}" min="${min}" max="${max}" value="${value}"
            aria-label="${label}${unit.trim() === 'mm' ? ' 毫米' : ' 角度'}">
          <output>${value}${unit}</output></label>`;
      }).join('')}</div><button type="button" class="demo-trigger" data-action="stewart-cut-demo">六支链剖切示例</button>`;
      return;
    }
    const open = preserveGroups ? [...groups.querySelectorAll('.group[open]')].map(el => el.dataset.group) : [];
    const spare = maximumJoints - countJoints();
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
    const options = sections.flatMap(([group, label, joints]) =>
      joints.map((_, i) => ({ key: `${group}:${i}`, label: `${label} · J${i + 1}` })));
    if (!options.some(option => option.key === inspected)) inspected = '';
    $('joint-inspect').innerHTML = '<option value="">整机</option>' + options.map(({ key, label }) =>
      `<option value="${key}">${label}</option>`).join('');
    $('joint-inspect').value = inspected;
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
    const [lo, hi] = jointBounds(joint);
    const unit = joint.type === 'R' ? '°' : 'mm';
    const axisOptions = ['X', 'Y', 'Z'].map(axis =>
      `<option value="${axis}" ${joint.axis === axis ? 'selected' : ''}>${axis} 轴</option>`).join('');
    return `<div class="joint ${inspected === `${group}:${index}` ? 'is-inspected' : ''}" data-group="${group}" data-index="${index}">
      <strong>J${index + 1}</strong>
      <select data-action="type" aria-label="${fieldLabel} 类型">
        <option value="R" ${joint.type === 'R' ? 'selected' : ''}>R 转动</option>
        <option value="P" ${joint.type === 'P' ? 'selected' : ''}>P 移动</option>
      </select>
      <select data-action="axis" aria-label="${fieldLabel} 本地轴">${axisOptions}</select>
      <label class="slider">
        <span>关节量</span>
        <input aria-label="${fieldLabel} 关节量" data-action="value" type="range" min="${jointBounds(joint)[0]}" max="${jointBounds(joint)[1]}" step="any" value="${joint.value}">
        <output>${measure(joint)}</output>
      </label>
      ${group === 'wrist' ? `<label class="length">连杆长度 mm
        <input type="number" aria-label="${fieldLabel} 连杆长度" data-action="length" min="20" max="250" step="any" value="${joint.length}">
      </label>
      <label class="length">连杆方向
        <select data-action="linkAxis" aria-label="${fieldLabel} 连杆方向">
          ${['X','Y','Z'].map(a => `<option value="${a}" ${(joint.linkAxis ?? 'X') === a ? 'selected' : ''}>+${a}</option>`).join('')}
        </select>
      </label>
      <details class="joint-bounds">
        <summary>限位　${+lo.toFixed(4)} 至 ${+hi.toFixed(4)} ${unit}</summary>
        <div class="eng-triple">
          <label>下限 ${unit}<input type="number" aria-label="${fieldLabel} 下限" data-limit="min" value="${lo}" step="any"></label>
          <label>上限 ${unit}<input type="number" aria-label="${fieldLabel} 上限" data-limit="max" value="${hi}" step="any"></label>
          <button type="button" data-action="set-bounds">应用</button>
        </div>
        ${joint.effort ? `<p class="hint">URDF 驱动力上限 ${joint.effort} ${joint.type === 'R' ? 'N·m' : 'N'}</p>` : ''}
        ${joint.velocity ? `<p class="hint">URDF 速度上限 ${joint.velocity} ${joint.type === 'R' ? 'rad/s' : 'm/s'}</p>` : ''}
        <p class="eng-message" role="status"></p>
      </details>` : ''}
    </div>`;
  }

  function showMatrix(matrix, note) {
    $('matrix-table').hidden = !matrix;
    $('matrix-note').hidden = Boolean(matrix);
    $('matrix-note').textContent = note;
    if (matrix) $('pose-matrix').innerHTML = matrix.map((row, r) =>
      `<tr>${row.map((value, c) => `<td data-row="${r}" data-col="${c}">${format(value, 3)}</td>`).join('')}</tr>`).join('');
  }

  function comparisonPosition() {
    return currentReport.poseStatus === 'valid' ? currentReport.positionMm : null;
  }

  function renderPositionComparison() {
    const position = comparisonPosition();
    const hasReference = Boolean(referencePosition);
    const showDelta = Boolean(position && referencePosition);
    const record = $('record-position');
    record.disabled = !position;
    record.textContent = hasReference ? '更新对照点' : '记录当前位置';
    $('clear-position').hidden = !hasReference;
    $('position-delta').hidden = !showDelta;

    const note = $('reference-note');
    const text = !position ? '有效位姿可用于位置对照。' : hasReference
      ? `对照点 (${referencePosition.map(value => format(value)).join(', ')}) mm` : '';
    if (note.textContent !== text) note.textContent = text;
    note.hidden = !text;
    if (!showDelta) return;

    const displacement = position.map((value, index) => value - referencePosition[index]);
    ['x', 'y', 'z'].forEach((axis, index) => {
      const value = format(displacement[index]);
      $(`delta-${axis}`).textContent = Number(value) > 0 ? `+${value}` : value;
    });
    $('delta-distance').textContent = format(Math.hypot(...displacement));
  }

  function renderMechanism(mechanism, fit, deferWorkspace = false) {
    const isDelta = topology === 'delta';
    const solver = isDelta ? DeltaRobot : StewartRobot;
    const { values } = mechanism;
    const result = solver.evaluate(values);
    const valid = result.kind === 'valid';
    const deltaReasons = {
      'invalid-angles': '主动臂角度超出允许范围',
      'no-intersection': '三球无公共交点',
      'outside-lower-assembly': '交点超出支持的下悬构型。动平台须低于基座及各肘点。'
    };
    const status = isDelta
      ? (valid ? '闭环通过 · 动平台平移' : deltaReasons[result.reason])
      : (valid ? '六支链均在行程内' : '请求位姿超出支链行程');
    $('result-title').textContent = '动平台位姿';
    $('model-name').textContent = mechanism.name;
    $('pose-status').textContent = status;
    $('pose-status').dataset.state = valid ? 'valid' : 'approximate';
    const center = valid ? result.center : null;
    if (isDelta && valid && deltaMode === 'fk') {
      deltaTarget = center.slice();
    }
    const angles = isDelta ? [0, 0, 0] : values.slice(3).reverse();
    const matrix = center ? IK.I() : null;
    ['x', 'y', 'z'].forEach((axis, index) =>
      $(`position-${axis}`).textContent = center ? format(center[index]) : '—');
    ['z', 'y', 'x'].forEach((axis, index) =>
      $(`angle-${axis}`).textContent = valid ? `${format(angles[index], 1)}°` : '—');
    if (matrix) center.forEach((value, index) => {
      matrix[index][3] = value;
      if (result.rotation) matrix[index].splice(0, 3, ...result.rotation[index]);
    });
    showMatrix(matrix, status);
    $('singular-note').hidden = true;
    $('joint-inspector').hidden = true;
    $('closure').hidden = false;
    $('closure-label').textContent = isDelta ? '闭环误差' : '支链长度';
    $('closure-summary').textContent = isDelta ? '查看三组拉杆误差' : '查看六支链长度';
    const closure = $('closure-error');
    closure.textContent = isDelta
      ? (valid ? `最大 ${format(result.maxRodError, 3)} mm` : '无工作位姿')
      : `${result.legs.filter(leg => leg.withinStroke).length} / 6 在行程内`;
    closure.dataset.warning = String(!valid);

    const tiltEl = $('stewart-tilt');
    if (tiltEl) {
      if (!isDelta && Number.isFinite(result.maxJointTiltDeg)) {
        const highTilt = result.maxJointTiltDeg > 35;
        tiltEl.hidden = false;
        tiltEl.dataset.warning = String(highTilt);
        tiltEl.textContent = `最大铰链摆角 ${format(result.maxJointTiltDeg, 1)}°${highTilt ? '（接近球铰极限）' : ''}`;
      } else {
        tiltEl.hidden = true;
      }
    }

    $('closure-legs').innerHTML = result.legs.map((leg, index) => {
      const warn = isDelta ? !valid : !leg.withinStroke;
      const value = isDelta
        ? (valid ? `${leg.rodErrors.map(error => format(Math.abs(error), 3)).join(' / ')} mm` : '—')
        : `${format(leg.length, 1)} mm${Number.isFinite(leg.jointTiltDeg) ? ` · ${format(leg.jointTiltDeg, 1)}°` : ''}${warn ? ' · 超限' : ''}`;
      return `<div class="leg-error" data-warning="${warn}"><span>支链 ${index + 1}</span><span>${value}</span></div>`;
    }).join('');
    currentReport = {
      version: 'RoboLab 2.0', topology, poseStatus: result.kind, positionMm: center,
      units: { position: 'mm', angle: 'degree' }, referenceFrame: 'base',
      anglesZYXDeg: valid ? angles : null, transform: matrix,
      ...(isDelta
        ? { driveAnglesDeg: values.slice(), rodLengthMm: solver.geometry.rodLength,
          failureReason: result.reason ?? null, maxRodErrorMm: result.maxRodError,
          rods: valid ? result.legs.map(leg => leg.rodLengths.map((lengthMm, side) => ({
            lengthMm, absoluteErrorMm: leg.rodErrors[side]
          }))) : null,
          rodsMm: result.legs.map(leg => leg.rodErrors) }
        : { requestedPose: { positionMm: values.slice(0, 3), rollPitchYawDeg: values.slice(3) },
          strokeMm: solver.stroke, maxJointTiltDeg: result.maxJointTiltDeg,
          legs: result.legs.map(({ length, withinStroke, jointTiltDeg }) => ({ lengthMm: length, withinStroke, jointTiltDeg })) })
    };
    renderPositionComparison();
    renderView({ chains: [], mechanism: { ...result, topology } }, fit, deferWorkspace);
  }

  function renderPose(fit = false, deferWorkspace = false) {
    if (mechanisms[topology]) {
      renderMechanism(mechanisms[topology], fit, deferWorkspace);
      return;
    }
    const tiltEl = $('stewart-tilt');
    if (tiltEl) tiltEl.hidden = true;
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
    showMatrix(state === 'valid' ? result.matrix : null,
      openLoop ? '接点误差超过 0.05 mm。' : '接点不足，不能唯一确定平台姿态。');
    $('closure').hidden = !platform;
    if (platform) {
      $('closure-label').textContent = '闭环误差';
      $('closure-summary').textContent = '各支链接点误差';
      $('closure-error').textContent = `最大 ${format(platform.maximumError, 3)} mm`;
      $('closure-error').dataset.warning = String(Boolean(openLoop));
      $('closure-legs').innerHTML = platform.errors.map((error, index) =>
        `<div class="leg-error" data-warning="${error > closureTolerance}"><span>支链 ${index + 1}</span><span>${format(error, 3)} mm</span></div>`).join('');
    }
    $('joint-inspector').hidden = particleMode || !inspected;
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
      configuration: platform
        ? { branches: model.branches.map(leg => leg.map(({ type, axis, value }) => ({ type, axis, value }))) }
        : { joints: model.wrist },
      positionMm: openLoop ? null : position,
      anglesZYXDeg: state === 'valid' ? angles : null,
      eulerSingular: state === 'valid' ? singular : null,
      transform: state === 'valid' ? result.matrix : null,
      fittedReferencePositionMm: openLoop ? position : null,
      closure: platform ? {
        toleranceMm: closureTolerance, maximumMm: platform.maximumError, branchesMm: platform.errors
      } : null
    };
    renderPositionComparison();
    renderView(result, fit, deferWorkspace);
  }

  function updateSlider(input, joint) {
    const [lo, hi] = jointBounds(joint);
    input.min = lo;
    input.max = hi;
    input.value = joint.value;
    input.parentElement.querySelector('output').textContent = measure(joint);
  }

  function markCustomPreset(noteText = '') {
    const sel = $('preset-select');
    if (sel && sel.querySelector('option[value="custom"]')) {
      sel.value = 'custom';
      updatePresetAction();
    }
    const note = $('preset-note');
    if (note && noteText) note.textContent = noteText;
  }

  function applyStructure(event) {
    const { action, group } = event.target.dataset;
    if (action !== 'branch-count' && action !== 'joint-count') return;
    engineering.interrupt();
    stopDemoMotion();
    markCustomPreset('当前为自定义修改后的机构参数。');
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
    engineering.interrupt();
    if (sequence || demoMotionFrame !== undefined) stopDemoMotion();
    const row = event.target.closest('.joint');
    const joint = jointsFor(row.dataset.group)[Number(row.dataset.index)];
    joint.value = Number(event.target.value);
    event.target.parentElement.querySelector('output').textContent = measure(joint);
    const lift = config.querySelector('[data-action="lift"]');
    if (lift) lift.parentElement.querySelector('output').textContent = liftReadout(Number(lift.value));
    renderPose(false, true);
  }

  function applyJointSettings(event) {
    const field = event.target;
    const { action } = field.dataset;
    if (!['type', 'axis', 'linkAxis', 'length'].includes(action)) return;
    engineering.interrupt();
    stopDemoMotion();
    markCustomPreset('当前为自定义修改后的机构参数。');
    const row = field.closest('.joint');
    const joint = jointsFor(row.dataset.group)[Number(row.dataset.index)];
    if (action === 'length') {
      if (Number.isFinite(field.valueAsNumber)) joint.length = Math.max(20, Math.min(250, field.valueAsNumber));
      field.value = joint.length;
    } else {
      joint[action] = field.value;
      if (action === 'type') {
        delete joint.min;
        delete joint.max;
        delete joint.effort;
        delete joint.velocity;
        joint.value = 0;
      }
      renderConfiguration();
      groups.querySelector(`.joint[data-group="${row.dataset.group}"][data-index="${row.dataset.index}"] [data-action="${action}"]`).focus();
    }
    renderPose(action === 'length' || action === 'linkAxis' || workspaceVisible);
  }

  groups.addEventListener('click', event => {
    if (event.target.dataset.action !== 'set-bounds') return;
    const row = event.target.closest('.joint');
    const index = Number(row.dataset.index);
    const joint = model.wrist[index];
    const min = row.querySelector('[data-limit="min"]').valueAsNumber;
    const max = row.querySelector('[data-limit="max"]').valueAsNumber;
    const note = row.querySelector('.eng-message');
    const before = joint.value;
    const value = Math.min(max, Math.max(min, before));
    try {
      Engineering.validateArm(model.wrist.map((j, i) => i === index ? { ...j, min, max, value } : j));
    } catch (error) {
      note.dataset.error = 'true';
      note.textContent = error.message;
      return;
    }
    engineering.interrupt();
    stopDemoMotion();
    Object.assign(joint, { min, max, value });
    row.querySelector('summary').textContent = `限位　${+min.toFixed(4)} 至 ${+max.toFixed(4)} ${joint.type === 'R' ? '°' : 'mm'}`;
    updateSlider(row.querySelector('[data-action="value"]'), joint);
    note.dataset.error = 'false';
    note.textContent = before === value ? '限位已更新' : `已将当前关节量调整至 ${measure(joint)}`;
    markCustomPreset('已修改关节限位。可达空间与求解器使用新范围。');
    renderPose(true);
  });

  function applyStewartCutDemo(event) {
    stopCutScan();
    stopDemoMotion();
    if (topology !== 'stewart') referencePosition = null;
    topology = 'stewart';
    mechanisms.stewart.values = stewartDemoPose.slice();
    markCustomPreset('Stewart 六支链倾斜剖切演示位姿（Z 轴往复扫描）。');
    inspected = '';
    particleMode = true;
    particlePart = '';
    particleIsolated = false;
    exploded = false;
    particleCutEnabled = true;
    particleCutReverse = false;
    particleCutProgress = 60;
    cutScanDirection = 1;
    $('particle-toggle').setAttribute('aria-pressed', 'true');
    $('robot-view').dataset.viewMode = 'particles';
    $('particle-controls').hidden = false;
    $('particle-cut-toggle').setAttribute('aria-pressed', 'true');
    $('particle-cut-panel').hidden = false;
    $('particle-cut-axis').value = '2';
    $('particle-cut-position').value = '60';
    $('particle-cut-reverse').setAttribute('aria-pressed', 'false');
    $('workspace-toggle').hidden = true;
    $('particle-explode').textContent = '拆解';
    $('particle-explode').setAttribute('aria-pressed', 'false');
    $('export-status').textContent = '';
    $('closure-details').open = true;
    syncIsolateButton();
    view.setExploded(false);
    renderConfiguration(false);
    view.orient('iso');
    renderPose(true);
    startCutScan();
    if (event.detail === 0) $('particle-cut-scan').focus();
  }

  document.querySelectorAll('[data-topology]').forEach(button => button.addEventListener('click', () => {
    if (button.dataset.topology !== topology) {
      stopCutScan();
      stopDemoMotion();
      view.clearTrail?.();
      lastIkStats = null;
      referencePosition = null;
      particlePart = '';
      particleIsolated = false;
      deltaIkError = '';
    }
    topology = button.dataset.topology;
    if (configurations[topology]) model = configurations[topology];
    markCustomPreset('已手动切换机构类型。可随时从经典构型库重新加载预设。');
    inspected = '';
    $('export-status').textContent = '';
    $('closure-details').open = Boolean(mechanisms[topology]);
    renderConfiguration(false);
    renderPose(true);
  }));
  document.querySelectorAll('[data-view]').forEach(button => button.addEventListener('click', () => view.orient(button.dataset.view)));
  document.querySelectorAll('[data-zoom]').forEach(button => {
    button.addEventListener('click', () => view.zoomBy(Number(button.dataset.zoom)));
  });

  $('effector-select')?.addEventListener('change', event => {
    engineering.interrupt();
    engineering.clearPreset();
    view.setEffector?.(event.target.value);
    renderPose(false);
  });

  $('projection-toggle')?.addEventListener('click', event => {
    projectionMode = projectionMode === 'perspective' ? 'ortho' : 'perspective';
    const isOrtho = projectionMode === 'ortho';
    event.currentTarget.setAttribute('aria-pressed', String(isOrtho));
    event.currentTarget.textContent = isOrtho ? '正交' : '透视';
    view.setProjection?.(projectionMode);
  });

  $('export-png')?.addEventListener('click', () => {
    const dataUrl = view.exportPNG?.();
    if (!dataUrl) return;
    const link = document.createElement('a');
    link.href = dataUrl;
    link.download = `RoboLab-${topology}-3D视图.png`;
    link.click();
    $('export-status').textContent = `已导出 RoboLab-${topology}-3D视图.png`;
  });

  $('open-in-ik')?.addEventListener('click', () => {
    if (typeof LabState === 'undefined' || topology !== 'serial') return;
    const allRotary = model.wrist.filter(j => j.type === 'R');
    const rotary = allRotary.slice(0, 6);
    if (!rotary.length) {
      $('export-status').textContent = '当前串联臂不含 R 转动关节，无法导入逆运动学实验台。';
      return;
    }
    const droppedPrismatic = model.wrist.length - allRotary.length;
    const truncatedRotary = Math.max(0, allRotary.length - rotary.length);
    const allZ = rotary.every(j => j.axis === 'Z' && (j.linkAxis ?? 'X') === 'X');
    const payload = {
      source: 'studio',
      mode: allZ ? 'planar' : 'spatial',
      lengths: rotary.map(j => j.length),
      axes: rotary.map(j => j.axis),
      linkAxes: rotary.map(j => j.linkAxis ?? 'X'),
      anglesDeg: rotary.map(j => j.value),
      limits: rotary.map(j => jointBounds(j)),
      ...(droppedPrismatic > 0 ? { droppedPrismatic } : {}),
      ...(truncatedRotary > 0 ? { truncatedRotary } : {})
    };
    LabState.saveSharedArm(payload);
    window.location.href = LabState.buildHandoffUrl('index.html', payload);
  });

  $('workspace-toggle').addEventListener('click', event => {
    workspaceVisible = !workspaceVisible;
    event.currentTarget.setAttribute('aria-pressed', String(workspaceVisible));
    renderPose(true);
  });
  $('particle-toggle').addEventListener('click', event => {
    particleMode = !particleMode;
    stopCutScan();
    stopDemoMotion();
    particlePart = '';
    particleIsolated = false;
    exploded = false;
    event.currentTarget.setAttribute('aria-pressed', String(particleMode));
    $('robot-view').dataset.viewMode = particleMode ? 'particles' : 'solid';
    $('particle-controls').hidden = !particleMode;
    $('particle-cut-panel').hidden = !particleMode || !particleCutEnabled;
    $('workspace-toggle').hidden = particleMode;
    $('particle-explode').textContent = '拆解';
    $('particle-explode').setAttribute('aria-pressed', 'false');
    syncIsolateButton();
    renderPose(true);
  });
  $('particle-explode').addEventListener('click', event => {
    exploded = !exploded;
    event.currentTarget.textContent = exploded ? '聚合' : '拆解';
    event.currentTarget.setAttribute('aria-pressed', String(exploded));
    view.setExploded(exploded);
  });
  $('particle-isolate').addEventListener('click', () => {
    if (!particlePart) return;
    particleIsolated = !particleIsolated;
    syncIsolateButton();
    updateParticleDisplay();
  });
  particleSelect.addEventListener('change', () => selectParticle(particleSelect.value));
  $('particle-style').addEventListener('change', updateParticleDisplay);
  $('particle-cut-toggle').addEventListener('click', event => {
    particleCutEnabled = !particleCutEnabled;
    if (!particleCutEnabled) stopCutScan();
    event.currentTarget.setAttribute('aria-pressed', String(particleCutEnabled));
    $('particle-cut-panel').hidden = !particleCutEnabled;
    updateParticleDisplay();
  });
  $('particle-cut-axis').addEventListener('change', updateParticleDisplay);
  $('particle-cut-position').addEventListener('pointerdown', stopCutScan);
  for (const eventName of ['input', 'change']) {
    $('particle-cut-position').addEventListener(eventName, event => {
      stopCutScan();
      particleCutProgress = event.target.valueAsNumber;
      updateParticleDisplay();
    });
  }
  $('particle-cut-reverse').addEventListener('click', event => {
    particleCutReverse = !particleCutReverse;
    event.currentTarget.setAttribute('aria-pressed', String(particleCutReverse));
    updateParticleDisplay();
  });
  $('particle-cut-scan').addEventListener('click', () => {
    if (cutScanFrame !== undefined) stopCutScan();
    else startCutScan();
  });
  $('stewart-cut-demo').addEventListener('click', applyStewartCutDemo);
  config.addEventListener('click', event => {
    if (event.target.dataset.action === 'stewart-cut-demo') {
      applyStewartCutDemo(event);
      return;
    }
    const modeBtn = event.target.closest('[data-delta-mode]');
    if (modeBtn && topology === 'delta') {
      const nextMode = modeBtn.dataset.deltaMode;
      if (nextMode !== deltaMode) {
        stopSequence();
        deltaMode = nextMode;
        deltaIkError = '';
        if (deltaMode === 'ik') {
          const fk = DeltaRobot.evaluate(mechanisms.delta.values);
          if (fk.kind === 'valid') deltaTarget = fk.center.slice();
        }
        renderConfiguration(false);
        renderPose(false);
      }
    }
  });
  $('export-pose').addEventListener('click', () => {
    download('RoboLab-位姿报告.json', JSON.stringify(currentReport, null, 2), 'application/json');
  });
  $('record-position').addEventListener('click', () => {
    const position = comparisonPosition();
    if (!position) return;
    referencePosition = position.slice();
    renderPositionComparison();
  });
  $('clear-position').addEventListener('click', () => {
    referencePosition = null;
    renderPositionComparison();
    ($('record-position').disabled ? $('result-title') : $('record-position')).focus();
  });
  $('export-workspace').addEventListener('click', () => {
    const space = getWorkspace(false);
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
    stopSequence();
    const mechanism = mechanisms[topology];
    const ikAxis = event.target.dataset.deltaIkAxis;
    if (topology === 'delta' && ikAxis !== undefined) {
      const idx = Number(ikAxis);
      const val = Number(event.target.value);
      deltaTarget[idx] = val;
      event.target.parentElement.querySelector('output').textContent = `${val} mm`;
      const inv = DeltaRobot.inverse(deltaTarget);
      if (inv.kind === 'valid') {
        deltaIkError = '';
        mechanisms.delta.values = inv.angles.map(a => Number(a.toFixed(2)));
        renderDeltaIkReadout();
        renderPose(false, true);
      } else {
        const reasonMap = {
          'no-intersection': '目标点超出双拉杆三球交点可达包络',
          'outside-lower-assembly': '交点不在下悬工作区（动平台须低于基座及各肘点）',
          'out-of-reach': '目标点超出双拉杆几何可达包络',
          'angle-limit': `所需主动臂角超出行程范围（${DeltaRobot.geometry.angleRange.join('° 至 ')}°）`,
          'invalid-target': '目标坐标无效'
        };
        deltaIkError = reasonMap[inv.reason] ?? '目标位置不可达';
        renderDeltaIkReadout();
      }
      return;
    }
    const index = event.target.dataset.mechanismIndex;
    if (mechanism && index !== undefined) {
      const value = Number(event.target.value);
      mechanism.values[Number(index)] = value;
      event.target.parentElement.querySelector('output').textContent = value + mechanism.units[index];
      renderPose(false, true);
      return;
    }
    if (event.target.dataset.action !== 'lift') return;
    const lift = Number(event.target.value);
    model.branches.forEach((leg, index) => {
      leg[0].value = lift;
      updateSlider(groups.querySelector(`.joint[data-group="${index}"][data-index="0"] [data-action="value"]`), leg[0]);
    });
    event.target.parentElement.querySelector('output').textContent = `${lift} mm`;
    renderPose(false, true);
  });
  $('zero').addEventListener('click', () => {
    engineering.interrupt();
    stopDemoMotion();
    const mechanism = mechanisms[topology];
    if (mechanism) {
      mechanism.values = mechanism.home.slice();
      deltaIkError = '';
      if (topology === 'delta') {
        const fk = DeltaRobot.evaluate(mechanism.values);
        if (fk.kind === 'valid') deltaTarget = fk.center.slice();
      }
    } else {
      model.branches.flat().concat(model.wrist).forEach(joint => {
        const [lo, hi] = jointBounds(joint);
        joint.value = Math.max(lo, Math.min(hi, 0));
      });
    }
    renderConfiguration();
    renderPose(true);
  });

  let incomingHandoffNote = '';
  if (typeof LabState !== 'undefined') {
    const currentTheme = LabState.initThemeToggle($('themeToggle'), theme => {
      view.setTheme?.(theme);
    });
    view.setTheme?.(currentTheme);

    const incoming = LabState.readHashPayload();
    if (incoming) {
      topology = 'serial';
      model = configurations.serial;
      const count = Math.min(maximumJoints, incoming.lengths.length);
      model.wrist = Array.from({ length: count }, (_, i) => {
        const len = Math.max(20, Math.min(250, incoming.lengths[i]));
        const axis = incoming.axes[i];
        const bounds = incoming.limits?.[i];
        const lim = Array.isArray(bounds) && bounds.length === 2 && bounds.every(Number.isFinite)
          ? bounds.map(angle => Math.max(-180, Math.min(180, angle)))
          : [-180, 180];
        const lo = Math.min(lim[0], lim[1]);
        const hi = Math.max(lim[0], lim[1]);
        const val = Math.max(lo, Math.min(hi, incoming.anglesDeg[i]));
        const joint = makeJoint('R', axis, val, len);
        if (incoming.linkAxes) joint.linkAxis = incoming.linkAxes[i];
        if (lo !== -180 || hi !== 180) {
          joint.min = lo;
          joint.max = hi;
        }
        return joint;
      });
      incomingHandoffNote = `已从逆运动学实验台导入 ${count} 轴串联臂构型、关节角与限位。`;
    }
  }

  // Phase 3: Gizmo & Ellipsoid toggles
  $('gizmo-toggle')?.addEventListener('click', event => {
    gizmoEnabled = !gizmoEnabled;
    event.currentTarget.setAttribute('aria-pressed', String(gizmoEnabled));
    renderPose(false);
  });

  $('ellipsoid-toggle')?.addEventListener('click', event => {
    ellipsoidEnabled = !ellipsoidEnabled;
    event.currentTarget.setAttribute('aria-pressed', String(ellipsoidEnabled));
    renderPose(false);
  });

  // Phase 4: ViewCube orientation sync
  const viewcubeEl = $('viewcube');
  if (viewcubeEl && typeof view.onCameraChange === 'function') {
    view.onCameraChange(({ yaw, pitch }) => {
      const pitchDeg = (pitch * 180) / Math.PI;
      const yawDeg = (yaw * 180) / Math.PI;
      viewcubeEl.style.transform = `rotateX(${(-pitchDeg).toFixed(1)}deg) rotateY(${(-yawDeg).toFixed(1)}deg)`;
    });
  }

  // Phase 4: Formula / Matrix column-to-view highlighting
  const matrixColHints = {
    '0': '第 1 列：末端 X 轴在基座系下的单位方向余弦（红色高亮矢量）',
    '1': '第 2 列：末端 Y 轴在基座系下的单位方向余弦（绿色高亮矢量）',
    '2': '第 3 列：末端 Z 轴在基座系下的单位方向余弦（蓝色高亮矢量）',
    '3': '第 4 列：末端原点相对基座的位置向量 [X, Y, Z] mm（金色高亮矢量）'
  };
  const poseMatrixEl = $('pose-matrix');
  const matrixHintEl = $('matrix-formula-hint');
  function setMatrixColHighlight(col) {
    activeMatrixCol = col ? `col${col}` : '';
    poseMatrixEl?.querySelectorAll('td').forEach(td => {
      const match = col !== '' && td.dataset.col === col && Number(td.dataset.row) < 3;
      td.classList.toggle('is-col-hot', match && col !== '3');
      td.classList.toggle('is-col-pos-hot', match && col === '3');
    });
    if (matrixHintEl) {
      matrixHintEl.textContent = col ? matrixColHints[col] : '悬停矩阵列可在三维视图中高亮对应末端基矢量或位置矢量。';
    }
    view.setMatrixHighlight?.(activeMatrixCol && currentReport?.transform ? currentReport.transform : null, activeMatrixCol);
  }
  poseMatrixEl?.addEventListener('pointerover', event => {
    const td = event.target.closest('td[data-col]');
    if (!td) return;
    setMatrixColHighlight(td.dataset.col);
  });
  poseMatrixEl?.addEventListener('pointerleave', () => setMatrixColHighlight(''));

  // Phase 4: Industrial Robot Preset Gallery
  function prepareDemoView(draw) {
    workspaceVisible = false;
    $('workspace-toggle').setAttribute('aria-pressed', 'false');
    if (particleMode) $('particle-toggle').click();
    if (ellipsoidEnabled) $('ellipsoid-toggle').click();
    if (gizmoEnabled) $('gizmo-toggle').click();
    if (draw !== trailEnabled) $('trail-toggle').click();
  }

  const presetSelect = $('preset-select');
  const presetNote = $('preset-note');
  const library = $('demo-library');
  function openLibrary(fromGalleryLink = false) {
    if (demoMotionFrame != null) stopDemoMotion();
    engineering.pause();
    if (sequence) pauseSequence();
    // Only the very first visit through the gallery URL can replace this tab.
    $('library-description').textContent = fromGalleryLink
      ? '选择构型即可播放。拖动时间轴，观察关节与末端的联动。'
      : '在新标签页中播放，当前工作台会保留。';
    if (!$('demo-cards').childElementCount) {
      for (const {id,name,action,duration,note} of StudioDemos.clips) {
        const link = document.createElement('a');
        link.href = 'studio.html?example=' + id;
        link.rel = 'noopener';
        link.title = note;
        link.innerHTML = `<div class="demo-picture"><img src="assets/demos/${id}.webp" alt=""><span>${duration} s</span></div>
          <strong>${name}</strong><div class="demo-action">${action}<svg viewBox="0 0 12 14" width="12" height="14" fill="currentColor" aria-hidden="true"><path d="M2 2 10 7 2 12Z"/></svg></div>`;
        $('demo-cards').append(link);
      }
    }
    for (const link of $('demo-cards').children) link.target = fromGalleryLink ? '_self' : '_blank';
    library.showModal();
  }
  $('open-demos').addEventListener('click', () => openLibrary());
  $('browse-demos').addEventListener('click', () => openLibrary());
  $('close-demos').addEventListener('click', () => library.close());
  library.addEventListener('click', event => {
    if (event.target !== library) return;
    const box = library.getBoundingClientRect();
    if (event.clientX < box.left || event.clientX > box.right ||
        event.clientY < box.top || event.clientY > box.bottom) library.close();
  });

  function updatePresetAction() {
    const button = $('play-preset');
    const fallback = {delta:'delta-pick', stewart:'stewart-sim', parallel:'parallel'};
    const item = StudioDemos.get(presetSelect.value) || StudioDemos.get(fallback[topology]);
    button.hidden = !item || item.id === 'axial';
    if (!item) return;
    button.dataset.demo = item.id;
    button.querySelector('span').textContent = item.action;
    button.title = '加载预设并播放 · ' + item.note;
    button.setAttribute('aria-label', '演示' + item.name + ' · ' + item.action);
  }

  function focusStage() {
    const rect = $('robot-view').parentElement.getBoundingClientRect();
    const header = document.querySelector('.workbench-header').offsetHeight + 8;
    if (rect.bottom > innerHeight || rect.top < header) {
      const top = Math.max(header, (innerHeight + header - rect.height) / 2);
      window.scrollBy({ top: rect.top - top, behavior: 'instant' });
    }
  }

  if (presetSelect && typeof StudioPresets !== 'undefined') {
    const allPresets = StudioPresets.list();
    allPresets.push({ id:'parallel', topology:'parallel', name:'三支链闭环误差练习', note:StudioDemos.get('parallel').note },
      StudioDemos.practice());
    presetSelect.innerHTML = allPresets.map(p => `<option value="${p.id}">${p.name}</option>`).join('')
      + '<option value="assembly" hidden>五轴装配工位</option>'
      + '<option value="custom" hidden>自定义 / 导入构型</option>';
    if (incomingHandoffNote) {
      markCustomPreset(incomingHandoffNote);
    } else if (presetNote && allPresets[0]) {
      presetNote.textContent = allPresets[0].note;
    }
    updatePresetAction();
    let request = 0;
    async function applyPreset(play = false) {
      const preset = allPresets.find(p => p.id === presetSelect.value);
      if (!preset) return;
      const ticket = ++request;
      engineering.interrupt();
      engineering.clearPreset();
      stopCutScan();
      stopDemoMotion();
      updatePresetAction();
      if (preset.id === 'axial') {
        play = true;
        if (view.engine === 'webgl') {
          presetNote.textContent = '正在载入 AXIAL 六轴臂…';
          $('hud-solver-text').textContent = presetNote.textContent;
          const ready = await StudioAxial.load();
          if (request !== ticket || presetSelect.value !== 'axial') return;
          if (!ready) preset.note = '影片外壳未载入，使用通用六轴模型演示。';
        }
      }
      if (play) prepareDemoView(preset.effector === 'laser');
      view.clearTrail?.();
      lastIkStats = null;
      referencePosition = null;
      inspected = '';
      particlePart = '';
      particleIsolated = false;
      deltaIkError = '';
      const clip = StudioDemos.get(preset.id);
      if (presetNote) presetNote.textContent = play ? clip.note : preset.note;
      topology = preset.topology;
      if (preset.topology === 'serial') {
        model = configurations.serial;
        model.wrist = preset.joints.map(j => ({ ...j }));
        if (preset.effector && $('effector-select')) {
          $('effector-select').value = preset.effector;
          view.setEffector?.(preset.effector);
        }
      } else if (preset.topology === 'delta') {
        deltaMode = preset.deltaMode || 'ik';
        if (preset.target) {
          deltaTarget = preset.target.slice();
          const inv = DeltaRobot.inverse(deltaTarget);
          if (inv.kind === 'valid') mechanisms.delta.values = inv.angles.map(a => Number(a.toFixed(2)));
        }
      } else if (preset.topology === 'stewart') {
        if (preset.pose) mechanisms.stewart.values = preset.pose.slice();
      } else if (preset.topology === 'parallel') {
        model = configurations.parallel;
        model.branches = [makeLeg(),makeLeg(),makeLeg()];
        model.wrist = [];
      }
      $('closure-details').open = Boolean(mechanisms[topology]) || topology === 'parallel';
      renderConfiguration(false);
      renderPose(true);
      if (play) {
        if (topology === 'serial') engineering.playPreset(preset.id);
        else {
          sequence = {...clip, time:0};
          seekSequence(0,true);
          if (sequence) playSequence();
        }
        focusStage();
      }
    }
    presetSelect.addEventListener('change', () => applyPreset());
    $('play-preset').addEventListener('click', event => {
      const id = event.currentTarget.dataset.demo;
      if (id === 'assembly') {
        prepareDemoView(false);
        engineering.playPreset(id);
        focusStage();
        return;
      }
      if (engineering.hasObjects && ['default-4dof','scara-4dof'].includes(id)) {
        // The two transfer seats have fixed heights. An imported table could
        // intersect them. Leave the user's workcell untouched in this tab.
        window.open('studio.html?example='+id,'_blank','noopener');
        return;
      }
      presetSelect.value = id;
      applyPreset(true);
    });
    $('axial-demo').addEventListener('click', () => {
      presetSelect.value = 'axial';
      applyPreset();
    });
  }

  // Phase 4: Keyboard Shortcuts & Cheat Sheet
  $('shortcut-toggle')?.addEventListener('click', event => {
    const panel = $('shortcut-panel');
    if (!panel) return;
    const open = panel.hidden;
    panel.hidden = !open;
    event.currentTarget.setAttribute('aria-expanded', String(open));
  });

  window.addEventListener('keydown', event => {
    if (library.open) return;
    if (event.metaKey || event.ctrlKey || event.altKey) return;
    const tag = document.activeElement?.tagName;
    if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
    const key = event.key.toLowerCase();
    if (key === '1') view.orient('iso');
    else if (key === '2') view.orient('front');
    else if (key === '3') view.orient('top');
    else if (key === '4') view.orient('left');
    else if (key === '5') $('projection-toggle')?.click();
    else if (key === 'f') view.orient('fit');
    else if (key === 'r') $('zero')?.click();
    else if (key === 'g' && !$('gizmo-toggle')?.hidden) $('gizmo-toggle')?.click();
    else if (key === 'e' && !$('ellipsoid-toggle')?.hidden) $('ellipsoid-toggle')?.click();
    else if (key === 'p') $('particle-toggle')?.click();
    else if (key === 'w' && !$('workspace-toggle')?.hidden) $('workspace-toggle')?.click();
    else if (key === 't' && !$('trail-toggle')?.hidden) $('trail-toggle')?.click();
    else if (key === 'd' && !$('demo-motion-toggle')?.hidden) $('demo-motion-toggle')?.click();
  });

  // Phase 5: Solver Switcher, 3D Trail, Auto Demo Motion & URDF Import/Export
  $('ik-solver-select')?.addEventListener('change', event => {
    ikSolverMethod = event.target.value;
    lastIkStats = null;
    updateTelemetryHud();
  });

  $('trail-toggle')?.addEventListener('click', event => {
    trailEnabled = !trailEnabled;
    event.currentTarget.setAttribute('aria-pressed', String(trailEnabled));
    view.setTrailEnabled?.(trailEnabled);
    if ($('trail-clear')) $('trail-clear').hidden = !trailEnabled;
    if (trailEnabled && currentReport?.positionMm) view.pushTrailPoint?.(currentReport.positionMm);
  });

  $('trail-clear')?.addEventListener('click', () => {
    engineering.clearStroke();
    view.clearTrail?.();
  });

  $('demo-motion-toggle')?.addEventListener('click', () => {
    if (engineering.drawing) {
      if (!trailEnabled) $('trail-toggle').click();
      $('track-rewind').click();
      $('track-play').click();
      return;
    }
    if (demoMotionFrame !== undefined) stopDemoMotion();
    else startDemoMotion();
  });

  $('export-urdf')?.addEventListener('click', () => {
    if (typeof URDFCore === 'undefined' || topology !== 'serial') return;
    const xml = URDFCore.serialize(model.wrist, 'robolab_serial_arm');
    download('RoboLab-机械臂.urdf', xml, 'application/xml;charset=utf-8');
  });

  $('import-urdf')?.addEventListener('click', () => {
    $('urdf-file-input')?.click();
  });

  function replaceArm(joints, effector, note, clip) {
    stopCutScan();
    stopDemoMotion();
    const axial = StudioPresets.isAxial(joints) && effector === 'laser';
    if (clip) prepareDemoView(effector === 'laser');
    view.clearTrail?.();
    topology = 'serial';
    model = configurations.serial;
    model.wrist = joints;
    inspected = particlePart = '';
    referencePosition = lastIkStats = null;
    particleIsolated = false;
    $('effector-select').value = effector;
    view.setEffector?.(effector);
    markCustomPreset(note);
    if (clip) {
      presetSelect.value = clip;
      updatePresetAction();
    }
    renderConfiguration(false);
    renderPose(true);
    if (axial && view.engine === 'webgl' && typeof AxialMeshes === 'undefined') {
      StudioAxial.load().then(ready => {
        if (ready && topology === 'serial' && model.wrist === joints) renderPose(false);
      });
    }
  }

  const engineering = createEngineeringUI({
    getJoints: () => configurations.serial.wrist,
    replaceArm, render: renderPose, stopDemo: stopDemoMotion, download, engine: view.engine,
    clearTrail: () => view.clearTrail?.(),
    setPose(values) {
      lastIkStats = null;
      model.wrist.forEach((joint, i) => {
        joint.value = values[i];
        updateSlider(groups.querySelector(`.joint[data-group="wrist"][data-index="${i}"] [data-action="value"]`), joint);
      });
      renderPose(false, true);
    }
  });

  $('urdf-file-input')?.addEventListener('change', event => {
    const file = event.target.files?.[0];
    if (!file || typeof URDFCore === 'undefined') return;
    event.target.value = '';
    if (file.size > 5 * 1024 * 1024) {
      engineering.urdfStatus('URDF 文件上限为 5 MB', true);
      return;
    }
    const reader = new FileReader();
    reader.onerror = () => engineering.urdfStatus('无法读取 URDF 文件', true);
    reader.onload = () => {
      const text = String(reader.result || '');
      const xml = new DOMParser().parseFromString(text, 'application/xml');
      if (xml.documentElement.nodeName !== 'robot' || xml.querySelector('parsererror')) {
        engineering.urdfStatus('URDF 导入失败，请检查 XML 格式和 robot 根节点。', true);
        return;
      }
      const parsed = URDFCore.parse(text);
      if (!parsed.ok) {
        engineering.urdfStatus(`URDF 导入失败，${parsed.error}`, true);
        return;
      }
      engineering.interrupt();
      let note = `已导入 URDF「${parsed.name}」共 ${parsed.joints.length} 轴。`;
      if (parsed.approximated) note += '存在偏置、旋转或尺寸近似，请核对关节轴与连杆方向。';
      if (parsed.defaults.length) note += `J${parsed.defaults.join('、J')} 缺失的限位采用默认值。`;
      if (parsed.reversed.length) note += `J${parsed.reversed.join('、J')} 负轴已换向，导入 CSV 前请将对应列取反。`;
      replaceArm(parsed.joints, $('effector-select').value, note);
      engineering.urdfStatus(`已导入 ${file.name}（${parsed.joints.length} 轴）`);
    };
    reader.readAsText(file);
  });

  const example = !incomingHandoffNote && new URLSearchParams(location.search).get('example');
  if (example === 'workcell' || example === 'assembly') {
    engineering.demo(example === 'assembly');
    presetSelect.value = 'assembly';
    updatePresetAction();
    if (example === 'assembly') focusStage();
  } else if (StudioDemos.get(example)) {
    presetSelect.value = example;
    updatePresetAction();
    $('play-preset').click();
  } else {
    renderConfiguration(false);
    renderPose(true);
    if (example === 'gallery') openLibrary(true);
  }
})();
