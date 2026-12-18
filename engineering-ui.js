/* Engineering tools use the same serial model and FK results as the Studio viewport. */
function createEngineeringUI({ getJoints, replaceArm, setPose, render, stopDemo, clearTrail, download, engine }) {
  const $ = id => document.getElementById(id);
  const E = Engineering;
  const value = id => $(id).valueAsNumber;
  let objects = [], picked = -1, load = E.defaultLoad(), latestStats;
  let undo, armKey, serial, forceArrows = true;
  let track, csv, frame, time = 0, previousTime, simulated = false;
  let clipId, stroke, strokeFrom = 0;

  // Local file URLs can open XML in this tab instead of honoring "download".
  if (location.protocol === 'file:') {
    const examples = $('import-examples');
    examples.querySelector('summary').textContent = '三轴工位练习文件';
    const hint = document.createElement('p');
    hint.className = 'hint';
    hint.textContent = '在解压后的 examples 文件夹中选择 workcell.urdf、flanged-bushing.stl 和 workcell.csv。';
    examples.querySelector('.eng-triple').replaceWith(hint);
  }

  function feedback(id, text, error = false) {
    $(id).textContent = text;
    $(id).dataset.error = String(error);
  }

  function setPanel(group, target) {
    for (const button of $(group).querySelectorAll('button')) {
      const id = button.getAttribute('aria-controls');
      button.setAttribute('aria-pressed', String(id === target));
      $(id).hidden = id !== target;
    }
  }

  for (const group of ['design-tabs', 'analysis-tabs']) {
    $(group).addEventListener('click', event => {
      const id = event.target.getAttribute('aria-controls');
      if (!id) return;
      setPanel(group, id);
      if (id === 'command-panel') $('command-text').focus();
      render(false);
    });
  }

  function snapshot() {
    return { format: 'RoboLab.scene', version: 1, joints: getJoints().map(j => ({ ...j })),
      effector: $('effector-select').value, objects, load,
      ...(csv ? { csv, replay: { time, rate: Number($('track-rate').value),
        channel: Number($('track-channel').value), simulated } } : {}) };
  }

  function invalidateUndo() {
    undo = null;
    $('command-undo').disabled = true;
  }

  function interrupt() {
    pause();
    invalidateUndo();
  }

  function restore(scene, selection, message, clip = StudioDemos.identify(scene)) {
    interrupt();
    stopDemo();
    removeTrack();
    load = scene.load;
    objects = scene.objects;
    picked = selection;
    syncLoadFields();
    replaceArm(scene.joints, scene.effector, message, clip);
    refreshTree();
    if (scene.csv) attachTrack(scene.csv, scene.replay.simulated ? '场景内模拟记录' : '场景内记录', scene.replay, false, clip);
  }

  function chatLine(text, role) {
    const entry = document.createElement('p');
    entry.textContent = text;
    entry.className = role;
    const feed = $('command-feed');
    feed.append(entry);
    while (feed.children.length > 32) feed.firstChild.remove();
    feed.scrollTop = feed.scrollHeight;
  }

  $('command-examples').addEventListener('click', event => {
    if (event.target.tagName !== 'BUTTON') return;
    $('command-text').value = event.target.textContent;
    $('command-text').focus();
  });
  $('command-text').addEventListener('keydown', event => {
    if (event.key === 'Enter' && !event.shiftKey && !event.isComposing) {
      event.preventDefault();
      $('command-form').requestSubmit();
    }
  });
  $('command-form').addEventListener('submit', event => {
    event.preventDefault();
    const text = $('command-text').value.trim();
    if (!text) return;
    chatLine(text, 'request');
    try {
      const before = snapshot();
      const out = StudioCommand.run(text, before, picked);
      pause();
      stopDemo();
      const oldPick = picked;
      objects = out.objects;
      picked = out.selection;
      load = out.load;
      syncLoadFields();
      if (out.loadChanged) setPanel('analysis-tabs', 'load-panel');
      if (out.armChanged) replaceArm(out.joints, out.effector, '已按对话指令更新串联臂，关节参数可继续编辑。');
      else render(out.objectsChanged);
      refreshTree();
      undo = { scene: before, picked: oldPick };
      $('command-undo').disabled = false;
      $('command-text').value = '';
      const item = objects[picked];
      const note = out.objectsChanged && item ?
        `\n${item.size.map(n => +n.toFixed(2)).join(' × ')} mm · 位置 (${item.pos.map(n => +n.toFixed(3)).join(', ')}) mm · 绕 Z 轴 ${item.yaw}°` : '';
      chatLine(out.response + note, 'reply');
    } catch (error) {
      chatLine(error.message, 'error');
    }
    $('command-text').focus();
  });
  $('command-undo').addEventListener('click', () => {
    if (!undo) return;
    restore(undo.scene, undo.picked, '已恢复上一条建模指令前的串联臂。');
    chatLine('已撤销上一条指令，恢复原场景。', 'reply');
  });

  function pick(index) {
    picked = index;
    setPanel('design-tabs', index < 0 ? 'arm-editor' : 'scene-panel');
    refreshTree();
    render(false);
  }

  function refreshTree() {
    $('scene-count').textContent = `1 台机械臂 · ${objects.length} 个对象`;
    const tree = $('scene-tree');
    tree.replaceChildren();
    function row(i, title, badge, color) {
      const button = document.createElement('button');
      button.type = 'button';
      const swatch = document.createElement('i'), name = document.createElement('span'), info = document.createElement('small');
      name.textContent = title;
      info.textContent = badge;
      if (color) swatch.style.backgroundColor = color;
      button.append(swatch, name, info);
      button.title = title;
      button.setAttribute('aria-pressed', String(i === picked));
      button.addEventListener('click', () => pick(i));
      tree.append(button);
    }
    row(-1, '串联机械臂', getJoints().length + ' 轴');
    objects.forEach((obj, i) => row(i, obj.name, obj.visible ? E.shapes[obj.kind] : '已隐藏', E.materials[obj.material].color));
    const part = objects[picked];
    $('part-form').hidden = !part;
    if (!part) return;
    $('part-name').value = part.name;
    $('part-material').value = part.material;
    $('part-yaw').value = part.yaw;
    ['x', 'y', 'z'].forEach((key, i) => $('part-' + key).value = part.pos[i]);
    ['width', 'depth', 'height'].forEach((key, i) => $('part-' + key).value = part.size[i]);
    $('part-dimensions').hidden = part.kind === 'stl';
    $('part-depth-field').hidden = part.kind === 'cylinder';
    $('part-size-label').textContent = part.kind === 'cylinder' ? '直径 / mm' : '长 / mm';
    $('part-scale-field').hidden = part.kind !== 'stl';
    $('part-scale').value = part.scale || 1;
    $('part-visibility').textContent = part.visible ? '隐藏' : '显示';
    const size = part.size.map(n => +n.toFixed(3)).join(' × ');
    $('part-info').textContent = (part.vertices ? `${part.vertices.length / 9} 面 · ${size} mm` : '尺寸以物体自身坐标系为准。');
  }

  function applyObjects(next, selection, note, fit = true) {
    try {
      objects = E.validateObjects(next);
      picked = selection;
      invalidateUndo();
      refreshTree();
      feedback('scene-message', note);
      render(fit);
    } catch (error) {
      feedback('scene-message', error.message, true);
    }
  }

  $('add-shapes').addEventListener('click', event => {
    const kind = event.target.dataset.shape;
    if (!kind) return;
    const obj = E.objectFor(kind, objects.length, objects);
    applyObjects([...objects, obj], objects.length, '已添加' + obj.name);
  });
  $('part-form').addEventListener('submit', event => {
    event.preventDefault();
    const part = { ...objects[picked], name: $('part-name').value, material: $('part-material').value,
      pos: ['x', 'y', 'z'].map(k => value('part-' + k)), yaw: value('part-yaw') };
    if (part.kind === 'stl') part.scale = value('part-scale');
    else {
      const oldH = part.size[2];
      part.size = ['width', 'depth', 'height'].map(k => value('part-' + k));
      if (part.kind === 'table' && part.pos[2] === objects[picked].pos[2]) part.pos[2] += oldH - part.size[2];
    }
    applyObjects(objects.map((o, i) => i === picked ? part : o), picked, '已更新 ' + part.name);
  });
  $('part-delete').addEventListener('click', () => {
    applyObjects(objects.filter((_, i) => i !== picked), Math.min(picked, objects.length - 2), '已从场景移除该对象');
  });
  $('part-visibility').addEventListener('click', () => {
    const changed = objects.map((obj, i) => i === picked ? { ...obj, visible: !obj.visible } : obj);
    applyObjects(changed, picked, changed[picked].visible ? '对象已显示' : '对象已隐藏', false);
  });

  $('scene-urdf').addEventListener('click', () => $('urdf-file-input').click());
  $('scene-save').addEventListener('click', () => {
    try {
      const doc = E.validateScene(snapshot());
      const data = JSON.stringify(doc);
      download('RoboLab.scene.json', data, 'application/json');
      feedback('scene-message', `场景已导出，含 ${objects.length} 个场景对象${csv ? '和关节记录' : ''}。`);
    } catch (error) {
      feedback('scene-message', error.message, true);
    }
  });

  function upload(button, input, message, sizeMB, read) {
    $(button).addEventListener('click', () => $(input).click());
    $(input).addEventListener('change', async event => {
      const file = event.target.files?.[0];
      if (!file) return;
      event.target.value = '';
      try {
        if (file.size > sizeMB * 1024 * 1024) throw new Error(`文件应小于 ${sizeMB} MB`);
        await read(file);
      } catch (error) {
        feedback(message, error instanceof SyntaxError ? '场景 JSON 格式不正确，原场景已保留。' : error.message, true);
      }
    });
  }
  upload('scene-stl', 'stl-file', 'scene-message', 32, async file => {
    const mesh = E.readSTL(await file.arrayBuffer(), file.name, objects.length, objects);
    applyObjects([...objects, mesh], objects.length, `已导入 ${mesh.name}${mesh.scale !== 1 ? '，最大尺寸已缩放至 100 mm，请核对单位' : ''}。`);
  });
  upload('scene-open', 'scene-file', 'scene-message', 48, async file => {
    const doc = E.validateScene(JSON.parse(await file.text()));
    restore(doc, doc.objects.length - 1, '已载入场景保存的关节、限位与末端执行器。');
    feedback('scene-message', '已打开 ' + file.name + (doc.csv ? '，关节记录可在孪生回放中查看。' : '。'));
  });

  for (const select of [$('stock'), $('part-material')]) {
    for (const [id, stock] of Object.entries(E.materials)) select.add(new Option(stock.label, id));
  }
  function syncLoadFields() {
    $('stock').value = load.material;
    for (const key of ['diameter', 'wall', 'payload']) $(key).value = load[key];
    ['x', 'y', 'z'].forEach((axis, i) => $('force-' + axis).value = load.force[i]);
    feedback('load-error', '');
  }

  $('load-form').addEventListener('submit', event => {
    event.preventDefault();
    try {
      load = E.validateLoad({ material: $('stock').value, diameter: value('diameter'), wall: value('wall'),
        payload: value('payload'), force: ['x', 'y', 'z'].map(axis => value('force-' + axis)) });
      feedback('load-error', '');
      invalidateUndo();
      render(false);
    } catch (error) {
      feedback('load-error', error.message + '。仍按上次有效参数计算。', true);
    }
  });
  $('load-form').addEventListener('input', () => feedback('load-error', '参数待应用，结果仍按上次有效参数计算。'));
  $('load-tubes').addEventListener('click', event => {
    const button = event.currentTarget;
    const tubes = button.getAttribute('aria-pressed') !== 'true';
    button.setAttribute('aria-pressed', String(tubes));
    button.textContent = tubes ? '显示外壳' : '显示管材';
    render(false);
  });
  $('load-arrows').addEventListener('click', () => {
    forceArrows = !forceArrows;
    $('load-arrows').setAttribute('aria-pressed', String(forceArrows));
    render(false);
  });
  $('load-export').addEventListener('click', () => {
    download('RoboLab-static.json', JSON.stringify({ model: 'uniform circular tubes, dead load and external force at FK tip',
      frame: 'base, Z up, mm and degrees', joints: getJoints(), ...latestStats }, null, 2), 'application/json');
  });
  function displayLoad(stats) {
    $('density').textContent = `${E.materials[load.material].label} · ${stats.densityKgM3} kg/m³`;
    $('arm-mass').textContent = `杆质量 ${stats.armKg.toFixed(3)} kg`;
    const fmt = n => Math.abs(n) < 0.0005 ? '0' : Number(n.toFixed(3));
    $('load-rows').innerHTML = stats.efforts.map(e =>
      `<tr><td>J${e.joint} <small>${e.unit}</small></td><td>${fmt(e.self)}</td><td>${fmt(e.tool)}</td><td>${fmt(e.holding)}</td></tr>`).join('');
  }

  // Replay real timestamps. The track drives only the simulator's existing joint controls.
  function updateReadout() {
    if (!track) return;
    const i = Number($('track-channel').value);
    const joint = getJoints()[i];
    $('replay-seek').value = $('track-progress').value = time;
    $('replay-clock').textContent = $('track-time').textContent = `${time.toFixed(2)} / ${track.duration.toFixed(2)} s`;
    $('replay-meter').style.transform = `scaleX(${time / track.duration})`;
    $('track-value').textContent = `${E.sample(track, time)[i].toFixed(2)} ${joint.type === 'P' ? 'mm' : '°'}`;
    $('track-cursor').setAttribute('transform', `translate(${time / track.duration * 259.5} 0)`);
    updateReplayState();
  }

  function updateReplayState() {
    if (!track) return;
    const sample = E.sample(track, time);
    const changed = getJoints().some((joint, i) => Math.abs(joint.value - sample[i]) > 1e-7);
    if (clipId === 'axial') {
      const side = Math.min(6, 1 + Math.floor(6 * time / track.duration));
      const done = strokeFrom === 0 ? '六边形已闭合' : '回放结束';
      $('replay-source').textContent = changed ? '已手动调整' :
        time === track.duration ? done : `第 ${side} / 6 边`;
    } else if (clipId) {
      const complete = clipId === 'puma-6dof' && time === track.duration && strokeFrom === 0;
      // The workcell also opens as a load analysis lesson. Keep the data source
      // explicit alongside the force readings, including after a scene reload.
      const label = clipId === 'assembly' ? '模拟数据' : StudioDemos.get(clipId).action;
      $('replay-source').textContent = changed ? '已手动调整' : complete ? '圆周已闭合' : label;
    }
    $('track-state').textContent = frame != null ? '回放中' : changed ? '已手动调整' :
      time === track.duration ? '已结束' : '已暂停';
    $('replay-toggle').textContent = frame != null ? '暂停回放' : time >= track.duration ? '重新播放'
      : time > 0 ? '继续播放' : '播放记录';
  }

  function graph() {
    if (!track) return;
    const i = Number($('track-channel').value);
    const values = track.rows.map(row => row.q[i]);
    const lo = Math.min(...values), hi = Math.max(...values);
    const unit = getJoints()[i].type === 'P' ? 'mm' : '°';
    $('track-span').textContent = `记录范围 ${+lo.toFixed(4)} 至 ${+hi.toFixed(4)} ${unit}`;
    const step = Math.max(1, Math.ceil(values.length / 900));
    const path = [];
    track.rows.forEach((row, k) => {
      if (k % step && k !== values.length - 1) return;
      const x = 260 * row.t / track.duration, y = hi === lo ? 48 : 87 - (values[k] - lo) * 78 / (hi - lo);
      path.push((k ? 'L' : 'M') + x.toFixed(2) + ' ' + y.toFixed(2));
    });
    $('track-path').setAttribute('d', path.join(' '));
    updateReadout();
  }

  function pause() {
    if (frame != null) cancelAnimationFrame(frame);
    frame = undefined;
    $('track-play').textContent = '播放';
    updateReplayState();
  }

  function removeTrack() {
    pause();
    if (stroke) clearTrail();
    clipId = stroke = undefined;
    csv = track = undefined;
    time = 0;
    $('track-player').hidden = true;
    $('replay-hud').hidden = true;
    feedback('track-message', '');
  }

  function seek(t) {
    time = Math.max(0, Math.min(track.duration, t));
    if (time === 0) strokeFrom = 0;
    setPose(E.sample(track, time));
    updateReadout();
  }

  function attachTrack(text, title, saved = null, example = false, clip) {
    const joints = getJoints();
    const next = E.parseCSV(text, joints);
    interrupt();
    stopDemo();
    clearTrail();
    csv = text;
    track = next;
    simulated = saved ? saved.simulated : example;
    strokeFrom = 0;
    clipId = clip;
    stroke = clipId === 'axial' || clipId === 'puma-6dof'
      ? E.recordedPath(track, joints) : undefined;
    $('replay-source').textContent = simulated ? '模拟数据' : '离线记录';
    $('replay-hud').hidden = !serial;
    $('replay-toggle').textContent = '播放记录';
    time = saved?.time ?? 0;
    $('track-player').hidden = false;
    $('track-channel').replaceChildren(...joints.map((j, i) => new Option(`J${i+1} · ${j.type}${j.axis}`, i)));
    $('track-channel').value = String(saved?.channel ?? 0);
    $('track-rate').value = String(saved?.rate ?? 1);
    $('replay-seek').max = $('track-progress').max = track.duration;
    feedback('track-message', `${title} · ${track.rows.length} 帧 · 全部在限位内`);
    graph();
    if (!saved) seek(0);
    else if (clipId) render(true);
  }

  function tick(now) {
    if (!track || frame == null) return;
    const seconds = Math.max(0, now - previousTime) / 1000;
    previousTime = now;
    seek(time + seconds * Number($('track-rate').value));
    if (time >= track.duration) pause();
    else frame = requestAnimationFrame(tick);
  }

  upload('track-import', 'track-file', 'track-message', 5, async file => {
    attachTrack(await file.text(), file.name);
  });
  $('track-example').addEventListener('click', () => attachTrack(E.exampleCSV(getJoints()), '模拟示例', null, true));
  $('track-template').addEventListener('click', () => download('RoboLab-joints.csv', E.exampleCSV(getJoints()), 'text/csv;charset=utf-8'));
  $('replay-toggle').addEventListener('click', () => { if (serial) $('track-play').click(); });
  $('track-player').addEventListener('click', event => {
    if (!track) return;
    if (event.target.id === 'track-play') {
      if (frame != null) { pause(); return; }
      invalidateUndo();
      stopDemo();
      if (time >= track.duration) {
        clearTrail();
        time = 0;
      }
      previousTime = performance.now();
      frame = requestAnimationFrame(tick);
      $('track-play').textContent = '暂停';
      seek(time);
    } else if (event.target.id === 'track-rewind') {
      interrupt();
      stopDemo();
      clearTrail();
      seek(0);
    } else if (event.target.id === 'track-remove') {
      removeTrack();
      invalidateUndo();
      render(false);
    }
  });
  function scrub(event) {
    if (!serial || !track) return;
    interrupt();
    stopDemo();
    clearTrail();
    strokeFrom = 0;
    seek(Number(event.target.value));
  }
  $('track-progress').addEventListener('input', scrub);
  $('replay-seek').addEventListener('input', scrub);
  $('track-channel').addEventListener('change', graph);

  function sync(isSerial, result, report, particleMode) {
    const modeChanged = serial !== isSerial;
    if (modeChanged) {
      serial = isSerial;
      $('open-workcell').hidden = !serial;
      $('replay-hud').hidden = !serial || !track;
      $('analysis-tabs').hidden = $('design-tabs').hidden = !serial;
      if (!serial) {
        interrupt();
        setPanel('design-tabs', 'arm-editor');
        setPanel('analysis-tabs', 'pose-info');
        $('scene-note').hidden = true;
      }
    }
    if (!serial) return;
    const joints = getJoints();
    const key = JSON.stringify(joints.map(j => [j.type, j.axis, j.linkAxis ?? 'X', j.length, ...RobotStudio.jointBounds(j)]));
    if (key !== armKey) {
      if (track) {
        removeTrack();
        feedback('track-message', '构型或限位已变更，请重新导入记录。');
      }
      armKey = key;
      $('track-header').textContent = E.exampleCSV(joints).split('\n')[0];
      refreshTree();
    }
    // Validate the returning arm before reading the selected recording channel.
    if (modeChanged && track) {
      $('replay-seek').max = track.duration;
      $('replay-source').textContent = simulated ? '模拟数据' : '离线记录';
      updateReadout();
    } else if (track && frame == null) updateReplayState();
    if (!particleMode && clipId) {
      const q = E.sample(track, time);
      if (joints.every((joint, i) => Math.abs(joint.value - q[i]) <= 1e-7)) {
        result.showcase = StudioDemos.frame(clipId,time,report.positionMm);
        if (stroke) result.axialStroke = stroke(time, report.positionMm, strokeFrom);
      }
    }
    latestStats = E.statics(result.chains[0].segments, load);
    report.staticEstimate = latestStats;
    const showLoad = !$('load-panel').hidden;
    if (showLoad) displayLoad(latestStats);
    $('load-legend').hidden = !forceArrows || particleMode;
    const note = particleMode ? '粒子模式仅显示机械臂。退出粒子剖切即可查看场景物体和力向量。' :
      engine !== 'webgl' ? '当前使用基础视图，工件以包围盒显示。开启 WebGL 可查看完整几何。' : '';
    $('scene-note').hidden = !note;
    $('scene-note').textContent = note;
    if (!particleMode) {
      const tube = showLoad && $('load-tubes').getAttribute('aria-pressed') === 'true';
      result.engineering = { objects, picked: $('scene-panel').hidden ? -1 : picked, pick,
        tube: tube ? load : null, arrows: showLoad && forceArrows ? latestStats : null };
    }
  }

  function urdfStatus(message, error = false) {
    feedback('scene-message', message, error);
    feedback('export-status', message, error);
  }
  function demo(play = false) {
    setPanel('design-tabs', 'scene-panel');
    setPanel('analysis-tabs', 'load-panel');
    restore(E.exampleScene(), -1, '五轴装配工位 · 播放模拟记录，观察姿态、力矩和 J4 推力的变化。', play ? 'assembly' : null);
    feedback('scene-message', '可选中物体编辑尺寸，或切换到对话建模调整参数。');
    if (play) $('track-play').click();
  }
  function playPreset(id) {
    setPanel('design-tabs', id === 'assembly' ? 'scene-panel' : 'arm-editor');
    setPanel('analysis-tabs', id === 'assembly' ? 'load-panel' : 'track-panel');
    const {name, action} = StudioDemos.get(id);
    attachTrack(StudioDemos.recording(id), name + ' · ' + action + ' · 模拟记录', null, true, id);
    $('track-rate').value = id === 'axial' ? '0.5' : '1';
    $('track-channel').value = ['practice','default-4dof','scara-4dof'].includes(id) ? '2' : '0';
    graph();
    render(true);
    $('track-play').click();
  }

  syncLoadFields();
  return { sync, interrupt, urdfStatus, demo, playPreset, pause,
    get hasObjects() { return objects.length > 0; },
    get drawing() { return serial && stroke ? clipId : undefined; },
    clearPreset() { if (clipId) removeTrack(); },
    clearStroke() { strokeFrom = time; updateReplayState(); }
  };
}
