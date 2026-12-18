(() => {
  const $ = id => document.getElementById(id);
  const deg = 180 / Math.PI, radians = x => x / deg;
  const defaultLengths = [160, 110, 90, 80, 70, 60];
  const defaultLinkAxes = ['Z', 'X', 'X', 'X', 'X', 'X'];
  const defaultAxes = ['Z', 'Y', 'Y', 'X', 'Y', 'Z'];
  const exampleAngles = [32, -38, 58, -24, 22, -18].map(radians);
  const defaultStart = [25, -60, 22, 0, 0, 0].map(radians);
  const defaultLimits = () => [[-110, 110], [-135, 135], [-150, 150], [-150, 150], [-150, 150], [-150, 150]];
  const scenarios = { normal: [150, 125, 0], limit: [-170, 80, 0], far: [295, 75, 0] };
  const chartColors = ['#63e8d4', '#9eb4ff', '#f6bc77', '#d2a4ff', '#8ac8ec', '#e6a9ba'];
  const state = {
    mode: 'planar', count: 2, lengths: defaultLengths.slice(), axes: defaultAxes.slice(), linkAxes: defaultLinkAxes.slice(),
    target: scenarios.normal.slice(), branch: 'a', autoBranch: true,
    start: defaultStart.slice(), limits: defaultLimits(),
    playbackSpeed: 1, loop: false, showCartesian: false
  };
  const fmt = (x, d = 2) => Math.abs(x) < 0.5 * 10 ** -d ? (0).toFixed(d) : x.toFixed(d);
  const model = () => ({ mode: state.mode, count: state.count, lengths: state.lengths, axes: state.axes, linkAxes: state.linkAxes });
  const rounded = x => Math.round(x);
  const precise = x => Math.round(x * 1000) / 1000;
  const clampCoordinate = x => Math.max(-1600, Math.min(1600, x));
  const sumLength = () => state.lengths.slice(0, state.count).reduce((a, b) => a + b, 0);
  const yawCos = Math.cos(0.72), yawSin = Math.sin(0.72);
  const pitchCos = Math.cos(0.5), pitchSin = Math.sin(0.5);

  function reachableExample() {
    const pose = IK.forward(model(), exampleAngles);
    state.target = pose.position.map(precise);
    if (state.mode === 'planar') state.target[2] = 0;
    updateTargetInputs();
    render();
  }

  function buildJointControls() {
    $('jointControls').innerHTML = Array.from({ length: state.count }, (_, i) => {
      const options = ['X', 'Y', 'Z'].map(axis => `<option value="${axis}" ${state.axes[i] === axis ? 'selected' : ''}>${axis} 轴</option>`).join('');
      const directions = ['X', 'Y', 'Z'].map(a => `<option value="${a}" ${state.linkAxes[i] === a ? 'selected' : ''}>+${a}</option>`).join('');
      const direction = state.mode === 'spatial' ? `<label class="jointtop"><span>连杆方向</span><select data-link-axis="${i}" aria-label="第 ${i + 1} 连杆方向">${directions}</select></label>` : '';
      return `<div class="jointrow"><div class="jointtop"><strong>关节 ${i + 1}</strong>${state.mode === 'spatial' ? `<select data-axis="${i}" aria-label="第 ${i + 1} 关节旋转轴">${options}</select>` : '<span>绕 Z 轴</span>'}<span id="lengthValue${i}">${state.lengths[i]} mm</span></div><input data-length="${i}" aria-label="第 ${i + 1} 连杆长度" type="range" min="20" max="250" step="${Number.isInteger(state.lengths[i]) ? 1 : 'any'}" value="${state.lengths[i]}">${direction}</div>`;
    }).join('');
    $('jointHint').textContent = state.mode === 'planar' ? '平面关节统一绕局部 Z 轴旋转。' : '世界 +Z 向上。先绕局部关节轴旋转，再沿所选连杆方向平移。';
    $('jointControls').querySelectorAll('[data-length]').forEach(input => input.addEventListener('input', () => {
      const i = Number(input.dataset.length);
      state.lengths[i] = Number(input.value);
      $(`lengthValue${i}`).textContent = `${input.value} mm`;
      render();
    }));
    $('jointControls').querySelectorAll('[data-link-axis]').forEach(select => select.addEventListener('change', () => {
      state.linkAxes[Number(select.dataset.linkAxis)] = select.value;
      render();
    }));
    $('jointControls').querySelectorAll('[data-axis]').forEach(select => select.addEventListener('change', () => {
      state.axes[Number(select.dataset.axis)] = select.value;
      render();
    }));
  }

  function buildTargetControls() {
    const names = state.mode === 'planar' ? ['X', 'Y'] : ['X', 'Y', 'Z'];
    $('targetControls').innerHTML = names.map((name, i) => `<label class="coord">${name} 坐标 / mm<input type="number" data-coordinate="${i}" min="-1600" max="1600" step="any" value="${state.target[i]}" inputmode="decimal"></label>`).join('');
    $('targetControls').querySelectorAll('input').forEach(input => {
      const index = Number(input.dataset.coordinate);
      input.addEventListener('input', () => {
        if (!Number.isFinite(input.valueAsNumber)) return;
        state.target[index] = clampCoordinate(input.valueAsNumber);
        render();
      });
      input.addEventListener('change', () => input.value = state.target[index]);
    });
  }

  function updateTargetInputs() {
    $('targetControls').querySelectorAll('input').forEach(input => input.value = state.target[Number(input.dataset.coordinate)]);
  }

  function setMode(mode) {
    if (state.mode === mode) return;
    state.mode = mode;
    state.count = mode === 'planar' ? 2 : 3;
    $('axisCount').value = state.count;
    $('viewTitle').textContent = mode === 'planar' ? '平面机械臂' : '空间机械臂 · 斜视投影';
    $('dragHint').textContent = mode === 'planar' ? '拖动图中的目标点，可调整 X、Y。' : '拖动图形可调整 X、Y；Z 由右侧输入框控制。';
    buildJointControls();
    buildTargetControls();
    buildLimitControls();
    reachableExample();
  }

  function setCount(count) {
    state.count = count;
    buildJointControls();
    buildLimitControls();
    reachableExample();
  }

  function selectScenario(name) {
    Object.assign(state, {
      mode: 'planar', count: 2, lengths: defaultLengths.slice(), axes: defaultAxes.slice(), linkAxes: defaultLinkAxes.slice(),
      target: scenarios[name].slice(), branch: 'a', autoBranch: true,
      start: defaultStart.slice(), limits: defaultLimits()
    });
    $('axisCount').value = state.count;
    $('viewTitle').textContent = '平面机械臂';
    $('dragHint').textContent = '拖动图中的目标点，可调整 X、Y。';
    buildJointControls();
    buildTargetControls();
    buildLimitControls();
    render(name);
  }

  function buildLimitControls() {
    $('jointLimits').innerHTML = state.limits.slice(0, state.count).map(([min, max], index) => `
      <fieldset class="limit-row" data-joint="${index}">
        <legend>J${index + 1} · 起点 <span data-start>${fmt(state.start[index] * deg, 1)}°</span></legend>
        <label>下限<input aria-label="关节 ${index + 1} 下限" type="number" min="-180" max="180" step="any" value="${min}" required></label>
        <label>上限<input aria-label="关节 ${index + 1} 上限" type="number" min="-180" max="180" step="any" value="${max}" required></label>
      </fieldset>`).join('');
    $('jointLimits').querySelectorAll('fieldset').forEach(row => {
      const inputs = [...row.querySelectorAll('input')];
      inputs.forEach(input => input.addEventListener('change', () => {
        const values = inputs.map(field => field.valueAsNumber);
        if (inputs.some(field => !field.validity.valid) || values[0] > values[1]) {
          input.setCustomValidity(values[0] > values[1] ? '下限必须小于或等于上限。' : '请输入 −180° 至 180° 的角度。');
          input.reportValidity();
          input.setCustomValidity('');
          inputs.forEach((field, i) => field.value = state.limits[Number(row.dataset.joint)][i]);
          return;
        }
        state.limits[Number(row.dataset.joint)] = values;
        render();
      }));
    });
  }

  function renderControlState() {
    $('countValue').textContent = `${state.count} 轴`;
    document.querySelectorAll('#modeButtons button').forEach(button => {
      const active = button.dataset.mode === state.mode;
      button.classList.toggle('active', active);
      button.setAttribute('aria-pressed', active);
    });
    document.querySelectorAll('#branchButtons button').forEach(button => {
      const active = button.dataset.branch === state.branch;
      button.classList.toggle('active', active);
      button.setAttribute('aria-pressed', active);
    });
    $('branchButtons').style.opacity = state.count === 1 ? '0.55' : '1';
    document.querySelectorAll('#branchButtons button').forEach(b => b.disabled = state.count === 1);
  }

  function matrixTable(matrix, highlightLast = true) {
    return `<div class="matrixscroll"><table class="matrixtable" aria-label="数值矩阵"><tbody>${matrix.map((row, r) => `<tr>${row.map((x, j) => `<td data-row="${r}" data-col="${j}" class="${highlightLast && j === row.length - 1 ? 'lastcol' : ''}">${fmt(x, 3)}</td>`).join('')}</tr>`).join('')}</tbody></table></div>`;
  }

  let baseMatrixCheck = '', baseJacobianNote = '';

  function renderMatrices(answer) {
    const fk = answer.fk;
    const unreachable = answer.kind === 'unreachable';
    $('finalMatrixTitle').textContent = `总变换 T₀${state.count}`;
    $('totalMatrix').innerHTML = matrixTable(fk.matrix);
    const matrixPose = unreachable ? '起点参考姿态的末端位置为' : answer.kind === 'approximate' ? '数值迭代所得参考姿态的末端位置为' : '末位移列给出';
    baseMatrixCheck = `${matrixPose} p = (${fk.position.map(v => fmt(v)).join(', ')}) mm。左上 3 × 3 为末端方向。`;
    $('matrixCheck').textContent = baseMatrixCheck;
    $('jacobianSize').textContent = `${answer.jacobian.length} × ${state.count} · mm/rad`;
    $('jacobianMatrix').innerHTML = matrixTable(answer.jacobian, false);
    baseJacobianNote = unreachable ? '这里显示起点参考姿态处的 J。'
      : answer.method === 'analytic' ? '这里显示当前关节姿态处的 J。平面二轴角度由余弦定理直接求得。'
      : 'J 的第 i 列 = 关节轴方向 × (末端位置 − 关节位置)，取平面 XY 或空间 XYZ 分量。';
    $('jacobianNote').textContent = baseJacobianNote;
    const open = new Set([...$('matrixSteps').querySelectorAll('details[open]')].map(e => Number(e.dataset.step)));
    $('matrixSteps').innerHTML = fk.locals.map((a, i) => `<details class="card" data-step="${i}" ${open.has(i) || (!open.size && i === 0) ? 'open' : ''}><summary><strong>第 ${i + 1} 轴 · ${state.mode === 'planar' ? 'Z' : state.axes[i]} 轴</strong><span>q${i + 1} = ${fmt(answer.q[i] * deg)}°　L${i + 1} = ${state.lengths[i]} mm</span></summary><div class="pair"><div><h4>A${i + 1} = R${state.mode === 'planar' ? 'Z' : state.axes[i]}(q${i + 1}) · T${state.mode === 'planar' ? 'X' : state.linkAxes[i]}(L${i + 1})</h4>${matrixTable(a)}</div><div><h4>T₀${i + 1} = ${i === 0 ? 'I' : 'T₀' + i} · A${i + 1}</h4>${matrixTable(fk.cumulative[i])}</div></div></details>`).join('');
  }

  function renderSteps(answer) {
    const target = state.target, computed = answer.fk.position, items = [];
    const referenceStep = number => [number, '起点参考姿态', 'p₀ = T₀ⁿ(q起点) [0,0,0,1]ᵀ',
      `图形、矩阵和 J 均使用设定起点。起点末端位置为 (${computed.slice(0, state.mode === 'planar' ? 2 : 3).map(v => fmt(v)).join(', ')}) mm。`];
    if (answer.method === 'analytic') {
      const r = Math.hypot(target[0], target[1]);
      const [low, high] = Motion.planarRadialRange(model(), state.limits);
      items.push(['01', '目标距基座', 'r = √(x² + y²)',
        `r = <strong>${fmt(r)} mm</strong>。完整转动的几何半径为 ${fmt(Math.abs(state.lengths[0] - state.lengths[1]))}–${fmt(sumLength())} mm。当前肘关节限位下，半径为 ${fmt(low)}–${fmt(high)} mm，目标方向还需满足基座关节限位。`]);
      items.push(['02', '余弦定理求肘角', 'D = (r² − L₁² − L₂²)/(2L₁L₂)', answer.D === undefined ? '距离越界，没有实数肘角。' : `D = <strong>${fmt(answer.D, 4)}</strong>；q₂ = atan2(±√(1−D²), D) = <strong>${fmt(answer.q[1] * deg)}°</strong>。`]);
      items.push(['03', '求基座角', 'q₁ = atan2(y,x) − atan2(L₂sin q₂,L₁+L₂cos q₂)', answer.kind === 'unreachable' ? '没有实数逆解，无法求基座角。' : answer.kind === 'infinite' ? '原点处目标方向没有唯一值，q₁ 可以任意取。' : `目标方向为 ${fmt(Math.atan2(target[1], target[0]) * deg)}°；q₁ = <strong>${fmt(answer.q[0] * deg)}°</strong>。`]);
      items.push(answer.kind === 'unreachable' ? referenceStep('04')
        : ['04', '正解回代', 'p′ = T₀² [0,0,0,1]ᵀ', `回代 p′ = (${fmt(computed[0])}, ${fmt(computed[1])}) mm。与目标的距离误差 ${fmt(answer.residual, 4)} mm。`]);
      $('methodLabel').textContent = '平面二轴 · 解析法';
    } else if (answer.kind === 'unreachable') {
      items.push(['01', '检查几何可达性', '几何必要条件', `${answer.reason}。未执行数值迭代。`]);
      items.push(referenceStep('02'));
      $('methodLabel').textContent = '几何判定';
    } else {
      const start = IK.forward(model(), answer.seed);
      const firstError = target.slice(0, state.mode === 'planar' ? 2 : 3).map((v, i) => v - start.position[i]);
      const delta = answer.firstDelta ? answer.firstDelta.map(v => `${fmt(v * deg)}°`).join(', ') : '已满足目标';
      items.push(['01', '确定模型与目标', 'Aᵢ = R轴(qᵢ) · T杆向(Lᵢ)', `${state.count} 个旋转关节，目标 p = (${target.slice(0, state.mode === 'planar' ? 2 : 3).map(v => fmt(v)).join(', ')}) mm。`]);
      items.push(['02', '先做一次正运动学', 'T₀ⁿ = A₁ A₂ ⋯ Aₙ', `选中初值的末端 p₀ = (${start.position.slice(0, state.mode === 'planar' ? 2 : 3).map(v => fmt(v)).join(', ')}) mm；初始位置误差 e₀ = (${firstError.map(v => fmt(v)).join(', ')}) mm。`]);
      items.push(['03', '自适应阻尼最小二乘', 'Δq = Jᵀ(JJᵀ + λ²I)⁻¹ e', `第一步角度修正 Δq ≈ (${delta})；带奇异值自适应阻尼与回溯线搜索。`]);
      items.push(['04', '重复并回代', 'qₖ₊₁ = qₖ + Δq', `迭代 ${answer.iterations} 次；回代 p′ = (${computed.slice(0, state.mode === 'planar' ? 2 : 3).map(v => fmt(v)).join(', ')}) mm，误差 <strong>${fmt(answer.residual, 4)} mm</strong>。`]);
      $('methodLabel').textContent = `${state.mode === 'planar' ? '平面' : '空间'} ${state.count} 轴 · 自适应阻尼最小二乘`;
    }
    $('steps').innerHTML = items.map(([n, title, formula, body]) => `<article class="card step"><div class="stepnum">STEP ${n}</div><h3>${title}</h3><div class="formula">${formula}</div><p>${body}</p></article>`).join('');
  }

  let projection, drag, dragProjection, dragReference, reach, cartesianPlan;

  function planarOverlay(contours, project, scale) {
    const closed = [], open = [], dots = [];
    const coordinates = point => project(point).map(value => fmt(value, 6)).join(' ');
    for (const contour of contours) {
      const start = coordinates(contour.start);
      if (!contour.arcs.length) {
        dots.push(`M${start}h.01`);
        continue;
      }
      const edges = contour.arcs.map(arc => {
        const radius = fmt(arc.radius * scale, 6);
        return `A${radius} ${radius} 0 0 ${arc.sweep < 0 ? 1 : 0} ${coordinates(arc.end)}`;
      }).join('');
      if (contour.closed) closed.push(`M${start}${edges}Z`);
      else open.push(`M${start}${edges}`);
    }
    return [
      closed.length ? `<path class="scene-reach-limited" fill-rule="nonzero" d="${closed.join('')}"/>` : '',
      open.length || dots.length ? `<path class="scene-reach-curve" d="${open.join('')}${dots.join('')}"/>` : ''
    ].join('');
  }

  function renderReach(project, scale, cx, cy) {
    const layer = $('reachLayer'), note = $('reachNote'), visible = $('showReach').checked;
    layer.style.display = visible ? '' : 'none';
    note.hidden = !visible;
    if (!visible) return;
    const arm = model(), limits = state.limits.slice(0, arm.count);
    const lengths = arm.lengths.slice(0, arm.count), planar = arm.mode === 'planar';
    const key = JSON.stringify([arm.mode, lengths, planar ? null : arm.axes.slice(0, arm.count), planar ? null : arm.linkAxes.slice(0, arm.count), limits]);
    if (reach?.key !== key) {
      const contours = planar && arm.count <= 2 ? Motion.planarWorkspaceContours(arm, limits) : null;
      reach = { key, contours };
    }
    if (reach.scale === scale) return;
    reach.scale = scale;

    const outer = sumLength(), inner = Math.max(0, 2 * Math.max(...lengths) - outer);
    let overlay = '';
    if (reach.contours) {
      overlay = planarOverlay(reach.contours, project, scale);
    } else {
      reach.points ??= Motion.workspace(arm, limits);
      const sample = reach.points.map(point => {
        const [x, y] = project(point);
        return `M${fmt(x, 1)} ${fmt(y, 1)}h.1`;
      }).join('');
      overlay += `<path class="scene-reach-samples" d="${sample}"/>`;
    }
    if (planar) {
      const radii = inner > 0 && inner < outer ? [outer, inner] : [outer];
      const reference = radii.map(radius => `<circle class="scene-reach" cx="${cx}" cy="${cy}" r="${radius * scale}"/>`).join('');
      overlay = reference + overlay;
      const radiusLabel = (min, max) => min === max ? `${fmt(min, 1)} mm` : `${fmt(min, 1)}–${fmt(max, 1)} mm`;
      const full = `灰色虚线为完整转动的几何边界（半径 ${radiusLabel(inner, outer)}）。`;
      if (reach.contours) {
        const [min, max] = Motion.planarRadialRange(arm, limits);
        note.textContent = `蓝色为当前限位内的可达位置（半径 ${radiusLabel(min, max)}，方向以图形为准）。${full}`;
      } else {
        note.textContent = `蓝点为当前限位下的末端位置采样。点间区域以逆解结果为准。${full}`;
      }
    } else {
      note.textContent = '蓝点为空间末端位置的轴测投影，按当前关节轴与限位采样。';
    }
    layer.innerHTML = overlay;
  }

  function renderScene(answer, plan, progress) {
    const planar = state.mode === 'planar';
    const extent = Math.max(sumLength(), Math.hypot(...state.target), 180);
    const scale = dragProjection?.scale ?? (planar ? 209 : 177) / extent;
    const cx = 340, cy = 260;
    projection = { scale, cx, cy };
    const project = ([x, y, z]) => planar ? [cx + x * scale, cy - y * scale] : [
      cx + (yawCos * x + yawSin * y) * scale,
      cy - ((-yawSin * x + yawCos * y) * pitchSin + pitchCos * z) * scale
    ];
    renderReach(project, scale, cx, cy);
    const line = (a, b, cls) => `<line x1="${a[0]}" y1="${a[1]}" x2="${b[0]}" y2="${b[1]}" class="${cls}"/>`;
    const circle = ([x, y], r, cls) => `<circle cx="${x}" cy="${y}" r="${r}" class="${cls}"/>`;
    const text = ([x, y], value, cls) => `<text x="${x}" y="${y}" class="${cls}">${value}</text>`;
    function badge([x, y], value, cls = '') {
      // Estimate CJK chars wider than ASCII for accurate pill sizing
      const visualLen = [...value].reduce((w, ch) => w + (/[\u4e00-\u9fff]/.test(ch) ? 11.5 : 6.8), 0);
      const width = Math.ceil(visualLen + 12);
      const left = Math.max(8, Math.min(672 - width, x));
      const top = Math.max(15, Math.min(508, y));
      return `<g class="scene-badge ${cls}"><rect x="${left}" y="${top - 13}" width="${width}" height="19" rx="5"/>${text([left + 6, top], value, '')}</g>`;
    }
    const tickPower = 10 ** Math.floor(Math.log10(52 / scale));
    const tick = [1, 2, 5, 10].map(x => x * tickPower).find(x => x * scale >= 38) ?? 10 * tickPower;
    const gridLimit = Math.ceil(extent * 1.18 / tick) * tick;
    let svg = '';
    if (planar) {
      for (let value = -gridLimit; value <= gridLimit; value += tick) {
        const cls = value === 0 ? 'scene-axis' : 'scene-grid';
        svg += line(project([value, -gridLimit, 0]), project([value, gridLimit, 0]), cls);
        svg += line(project([-gridLimit, value, 0]), project([gridLimit, value, 0]), cls);
        const [x, y] = project([value, value, 0]);
        if (value !== 0 && x > 27 && x < 650) svg += text([x + 3, cy + 15], value, 'scene-tick');
        if (value !== 0 && y > 25 && y < 495) svg += text([cx + 6, y - 4], value, 'scene-tick');
      }
      svg += text([648, cy - 9], 'X', 'scene-axis-name scene-x');
      svg += text([cx + 33, 23], 'Y', 'scene-axis-name scene-y');
      svg += text([18, 26], 'XY 平面 · mm', 'scene-caption');
    } else {
      for (let value = -gridLimit; value <= gridLimit; value += tick) {
        svg += line(project([value, -gridLimit, 0]), project([value, gridLimit, 0]), 'scene-grid');
        svg += line(project([-gridLimit, value, 0]), project([gridLimit, value, 0]), 'scene-grid');
      }
      ['X', 'Y', 'Z'].forEach((axis, i) => {
        const end = [0, 0, 0];
        end[i] = extent * 0.91;
        const position = project(end), cls = `scene-${axis.toLowerCase()}`;
        svg += line(project([0, 0, 0]), position, `scene-world-axis ${cls}`);
        svg += text([position[0] + 8, position[1] - 6], axis, `scene-axis-name ${cls}`);
      });
      svg += text([18, 26], '空间轴测 · mm', 'scene-caption');
    }

    const frame = plan.kind === 'ready' ? Motion.frameAt(model(), plan.start, plan.end, progress)
      : { fk: answer.fk, q: answer.q };
    if (plan.kind === 'ready' && $('motionPlayback').open) {
      const trace = plan.points.map(p => project(p).map(v => fmt(v, 1)).join(',')).join(' ');
      svg += `<polyline class="scene-motion" points="${trace}"/>`;
      if (state.showCartesian && cartesianPlan?.points?.length > 1) {
        const cartTrace = cartesianPlan.points.map(p => project(p).map(v => fmt(v, 1)).join(',')).join(' ');
        svg += `<polyline class="scene-motion-cart" points="${cartTrace}"/>`;
      }
      if (plan.distance > 1) svg += circle(project(plan.points[0]), 5, 'scene-origin');
    }
    const pts = frame.fk.points.map(project);
    const actual = project(frame.fk.position), target = project(state.target);
    const atTarget = Math.hypot(...frame.fk.position.map((value, i) => value - state.target[i])) <= 0.25;
    if (answer.kind === 'approximate') svg += line(actual, target, 'scene-ghost');
    const isLightTheme = document.documentElement.dataset.theme === 'light';
    const defs = `<defs>
      <filter id="armShadow" x="-20%" y="-20%" width="140%" height="140%">
        <feDropShadow dx="0" dy="4" stdDeviation="3.5" flood-color="${isLightTheme ? '#18324a' : '#02060c'}" flood-opacity="${isLightTheme ? '0.22' : '0.58'}"/>
      </filter>
      <linearGradient id="linkPearl" x1="0" y1="0" x2="0" y2="1">
        <stop offset="0%" stop-color="${isLightTheme ? '#ffffff' : '#f1f6fb'}"/>
        <stop offset="48%" stop-color="${isLightTheme ? '#dce6f0' : '#cddbe7'}"/>
        <stop offset="100%" stop-color="${isLightTheme ? '#a9bccd' : '#859db2'}"/>
      </linearGradient>
      <linearGradient id="linkTitanium" x1="0" y1="0" x2="0" y2="1">
        <stop offset="0%" stop-color="${isLightTheme ? '#8fa4b8' : '#587188'}"/>
        <stop offset="50%" stop-color="${isLightTheme ? '#677e94' : '#3a4f63'}"/>
        <stop offset="100%" stop-color="${isLightTheme ? '#455a6e' : '#223242'}"/>
      </linearGradient>
      <linearGradient id="linkBlocked" x1="0" y1="0" x2="0" y2="1">
        <stop offset="0%" stop-color="#ff9b85"/>
        <stop offset="55%" stop-color="#e55a42"/>
        <stop offset="100%" stop-color="#9e2d1d"/>
      </linearGradient>
      <radialGradient id="jointHousing" cx="35%" cy="30%" r="70%">
        <stop offset="0%" stop-color="${isLightTheme ? '#6e8396' : '#4a6073'}"/>
        <stop offset="65%" stop-color="${isLightTheme ? '#36495a' : '#223241'}"/>
        <stop offset="100%" stop-color="#121c26"/>
      </radialGradient>
      <radialGradient id="baseFlange" cx="40%" cy="35%" r="68%">
        <stop offset="0%" stop-color="${isLightTheme ? '#607588' : '#3d5264'}"/>
        <stop offset="70%" stop-color="${isLightTheme ? '#354859' : '#1e2e3d'}"/>
        <stop offset="100%" stop-color="#111a24"/>
      </radialGradient>
    </defs>`;
    svg = defs + svg;

    // Bolted industrial base pedestal
    const [bx, by] = pts[0];
    let armGroup = `<g filter="url(#armShadow)">`;
    armGroup += `<rect x="${fmt(bx - 26, 1)}" y="${fmt(by - 26, 1)}" width="52" height="52" rx="10" fill="url(#baseFlange)" stroke="${isLightTheme ? '#2c4154' : '#547088'}" stroke-width="1.5"/>`;
    armGroup += `<circle cx="${fmt(bx, 1)}" cy="${fmt(by, 1)}" r="21" fill="none" stroke="${isLightTheme ? '#9bb0c2' : '#3e596e'}" stroke-width="1.4" stroke-dasharray="4 3"/>`;
    for (const [dx, dy] of [[-18, -18], [18, -18], [18, 18], [-18, 18]]) {
      armGroup += `<circle cx="${fmt(bx + dx, 1)}" cy="${fmt(by + dy, 1)}" r="2.8" fill="#d8e6f2" stroke="#182532" stroke-width="0.9"/>`;
    }

    const violations = new Set((plan.violations ?? []).map(joint => joint.index));
    const accentColors = ['#28b5a8', '#3b8ef3', '#e8823c', '#8f7cf5', '#42b8e0', '#e36b88'];

    // Sculpted progressive tapered industrial links
    for (let i = 0; i < state.count; i++) {
      const [x1, y1] = pts[i], [x2, y2] = pts[i + 1];
      const dx = x2 - x1, dy = y2 - y1;
      const len = Math.hypot(dx, dy);
      if (len < 1) continue;
      const angDeg = Math.atan2(dy, dx) * 180 / Math.PI;
      const wStart = Math.max(6.4, 11.8 - i * 1.15);
      const wEnd = Math.max(4.8, wStart - 1.9);
      const fillUrl = violations.has(i) ? 'url(#linkBlocked)' : (i % 2 === 0 ? 'url(#linkPearl)' : 'url(#linkTitanium)');
      const strokeCol = violations.has(i) ? '#ffb4a2' : (i % 2 === 0 ? (isLightTheme ? '#5f778d' : '#8ea7bc') : (isLightTheme ? '#2c4052' : '#7492ab'));

      // Draw link in local coordinates along +X from (0,0) to (len,0)
      const pathD = `M 0 ${-wStart} L ${fmt(len, 1)} ${-wEnd} A ${wEnd} ${wEnd} 0 0 1 ${fmt(len, 1)} ${wEnd} L 0 ${wStart} A ${wStart} ${wStart} 0 0 1 0 ${-wStart} Z`;
      armGroup += `<g transform="translate(${fmt(x1, 1)},${fmt(y1, 1)}) rotate(${fmt(angDeg, 2)})">`;
      armGroup += `<path d="${pathD}" fill="${fillUrl}" stroke="${strokeCol}" stroke-width="1.15"/>`;
      // Upper specular highlight bevel
      armGroup += `<line x1="6" y1="${fmt(-wStart * 0.56, 1)}" x2="${fmt(Math.max(8, len - 6), 1)}" y2="${fmt(-wEnd * 0.56, 1)}" stroke="rgba(255,255,255,${i % 2 === 0 ? '0.68' : '0.32'})" stroke-width="1.6" stroke-linecap="round"/>`;
      // Machined recessed weight-relief slot on longer links
      if (len > 38) {
        const slotPad = Math.max(15, wStart + 5);
        const slotW = Math.max(8, len - slotPad * 2);
        const slotH = Math.max(2.6, (wStart + wEnd) * 0.22);
        armGroup += `<rect x="${fmt(slotPad, 1)}" y="${fmt(-slotH / 2, 1)}" width="${fmt(slotW, 1)}" height="${fmt(slotH, 1)}" rx="${fmt(slotH / 2, 1)}" fill="${i % 2 === 0 ? 'rgba(26,45,62,0.22)' : 'rgba(10,18,28,0.45)'}" stroke="rgba(255,255,255,0.16)" stroke-width="0.7"/>`;
        // Midpoint cable clamp collar
        const mx = len * 0.5;
        const mw = (wStart + wEnd) * 0.52;
        armGroup += `<rect x="${fmt(mx - 3.2, 1)}" y="${fmt(-mw, 1)}" width="6.4" height="${fmt(mw * 2, 1)}" rx="1.6" fill="#1c2a38" stroke="#6d89a0" stroke-width="0.8"/>`;
      }
      armGroup += `</g>`;
    }

    // Oriented 2-finger mechanical gripper at end-effector
    const lastStart = pts[state.count - 1], lastEnd = pts[state.count];
    const tipAng = Math.atan2(lastEnd[1] - lastStart[1], lastEnd[0] - lastStart[0]) * 180 / Math.PI;
    armGroup += `<g transform="translate(${fmt(lastEnd[0], 1)},${fmt(lastEnd[1], 1)}) rotate(${fmt(tipAng, 2)})">
      <rect x="-2" y="-7.5" width="7.5" height="15" rx="2" fill="#2c3f52" stroke="#8aa6bc" stroke-width="1"/>
      <rect x="5" y="-9.5" width="4.5" height="19" rx="1.2" fill="#9fb5c7" stroke="#223344" stroke-width="0.8"/>
      <path d="M 9.5 -7.5 L 18.5 -7.5 L 21 -4.8 L 19 -3.2 L 9.5 -3.6 Z" fill="#dbe6f0" stroke="#314658" stroke-width="0.9"/>
      <path d="M 9.5 7.5 L 18.5 7.5 L 21 4.8 L 19 3.2 L 9.5 3.6 Z" fill="#dbe6f0" stroke="#314658" stroke-width="0.9"/>
      <rect x="13.5" y="-4.3" width="5.5" height="1.5" rx="0.5" fill="#161d24"/>
      <rect x="13.5" y="2.8" width="5.5" height="1.5" rx="0.5" fill="#161d24"/>
    </g>`;

    // Detailed harmonic-drive joint hubs with 6 radial micro-bolts & anodized ring
    for (let i = 0; i < state.count; i++) {
      const [jx, jy] = pts[i];
      const jr = Math.max(7.8, 13.4 - i * 1.1);
      const accent = violations.has(i) ? '#ff6f59' : accentColors[i % accentColors.length];
      armGroup += `<circle cx="${fmt(jx, 1)}" cy="${fmt(jy, 1)}" r="${fmt(jr, 1)}" fill="url(#jointHousing)" stroke="${accent}" stroke-width="2.1"/>`;
      armGroup += `<circle cx="${fmt(jx, 1)}" cy="${fmt(jy, 1)}" r="${fmt(jr * 0.68, 1)}" fill="none" stroke="rgba(220,238,250,0.35)" stroke-width="0.9"/>`;
      if (jr >= 9.5) {
        for (let b = 0; b < 6; b++) {
          const ba = b * Math.PI / 3;
          armGroup += `<circle cx="${fmt(jx + Math.cos(ba) * jr * 0.66, 1)}" cy="${fmt(jy + Math.sin(ba) * jr * 0.66, 1)}" r="1.15" fill="#dcebf6"/>`;
        }
      }
      armGroup += `<circle cx="${fmt(jx, 1)}" cy="${fmt(jy, 1)}" r="${fmt(jr * 0.28, 1)}" fill="${accent}" stroke="#0e1720" stroke-width="0.8"/>`;
    }
    armGroup += `</g>`;
    svg += armGroup;

    let reference = 0;
    for (let i = 0; i < state.count; i++) {
      const [x, y] = pts[i];
      const delta = frame.q[i];
      if (planar && state.count <= 3) {
        const radius = i === 0 ? 31 : 22;
        const at = angle => [x + radius * Math.cos(angle), y - radius * Math.sin(angle)];
        const from = at(reference), to = at(reference + delta);
        if (Math.abs(delta) > 0.035) {
          svg += line(pts[i], [x + radius * 1.2 * Math.cos(reference), y - radius * 1.2 * Math.sin(reference)], 'scene-angle-ray');
          svg += `<path d="M ${from.join(' ')} A ${radius} ${radius} 0 0 ${delta < 0 ? 1 : 0} ${to.join(' ')}" class="scene-angle"/>`;
        }
        const mid = reference + delta / 2;
        const labelY = y - Math.sin(mid) * (radius + 16) + (i === 0 ? 15 : 0);
        svg += badge([x + Math.cos(mid) * (radius + 17) + (Math.cos(mid) < 0 ? -58 : 3), labelY], `J${i + 1} ${fmt(delta * deg, 0)}°`, 'angle-tag');
        reference += delta;
      } else {
        svg += badge([x + 9, y + (i % 2 ? -12 : 18)], `J${i + 1}`, 'angle-tag');
      }
    }

    svg += circle(target, 12, 'scene-target-ring');
    svg += line([target[0] - 18, target[1]], [target[0] - 8, target[1]], 'scene-target-cross');
    svg += line([target[0] + 8, target[1]], [target[0] + 18, target[1]], 'scene-target-cross');
    svg += line([target[0], target[1] - 18], [target[0], target[1] - 8], 'scene-target-cross');
    svg += line([target[0], target[1] + 8], [target[0], target[1] + 18], 'scene-target-cross');
    svg += circle(actual, 5, 'scene-tip');
    if (atTarget) svg += badge([target[0] + 19, target[1] - 12], '目标 / 末端', 'target-tag');
    else {
      svg += badge([target[0] + 17, target[1] - 13], '目标', 'target-tag');
      svg += badge([actual[0] + 9, actual[1] + 21], answer.kind === 'unreachable' ? '起始末端' : '实际末端', 'tip-tag');
    }
    $('scene').innerHTML = svg;
    const coordinates = p => p.slice(0, planar ? 2 : 3).map(v => fmt(v, 1)).join(', ');
    $('positionReadout').textContent = `目标 (${coordinates(state.target)}) mm`;
    $('tipReadout').textContent = `当前末端 (${coordinates(frame.fk.position)}) mm`;
  }

  function renderMotionChart() {
    const wrap = $('motionChartWrap');
    const canvas = $('motionChart');
    if (!wrap || !canvas) return;
    const show = plan?.kind === 'ready' && $('motionPlayback').open;
    wrap.hidden = !show;
    if (!show) return;
    const channel = $('chartChannel').value;
    const profile = Motion.kinematicsProfile(plan.start, plan.end, playbackDuration / (1000 * state.playbackSpeed), 81);
    const ctx = canvas.getContext('2d');
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = canvas.clientWidth || 620, h = canvas.clientHeight || 110;
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(h * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    const padL = 38, padR = 12, padT = 12, padB = 16;
    const plotW = w - padL - padR, plotH = h - padT - padB;
    let minV = Infinity, maxV = -Infinity;
    for (const sample of profile) {
      for (const v of sample[channel]) {
        if (v < minV) minV = v;
        if (v > maxV) maxV = v;
      }
    }
    if (Math.abs(maxV - minV) < 1e-3) { minV -= 10; maxV += 10; }
    const span = maxV - minV;
    const yOf = v => padT + plotH * (1 - (v - minV) / span);
    const isLight = document.documentElement.dataset.theme === 'light';

    // Zero line
    if (minV <= 0 && maxV >= 0) {
      ctx.strokeStyle = isLight ? '#cbd5e1' : '#2a4254';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(padL, yOf(0));
      ctx.lineTo(w - padR, yOf(0));
      ctx.stroke();
    }
    // Labels
    ctx.fillStyle = isLight ? '#475569' : '#8da7b8';
    ctx.font = '10px ui-monospace, monospace';
    ctx.fillText(fmt(maxV, 0), 4, padT + 8);
    ctx.fillText(fmt(minV, 0), 4, h - padB);

    // Curves per joint
    const count = plan.start.length;
    for (let j = 0; j < count; j++) {
      ctx.strokeStyle = chartColors[j % chartColors.length];
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      profile.forEach((sample, idx) => {
        const x = padL + (idx / (profile.length - 1)) * plotW;
        const y = yOf(sample[channel][j]);
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }
    // Playhead cursor
    const cx = padL + progress * plotW;
    ctx.strokeStyle = isLight ? '#ea580c' : '#ffd28a';
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(cx, padT);
    ctx.lineTo(cx, h - padB);
    ctx.stroke();
  }

  const hasFixedSolution = answer => answer.kind === 'solved' || answer.legalPoses === 'one';

  function renderResult(answer) {
    const solved = hasFixedSolution(answer) || answer.legalPoses === 'continuous';
    const outsideLimits = answer.kind === 'solved' && answer.withinLimits === false;
    const status = answer.kind === 'solved' ? (outsideLimits ? '当前解超限' : '已求得逆解')
      : answer.kind === 'infinite' ? '几何上有无穷多解'
      : answer.kind === 'unreachable' ? '目标不可达' : '暂未找到精确解';
    $('solveStatus').textContent = `● ${status}`;
    $('solveStatus').classList.toggle('warn', !solved || outsideLimits);
    $('angles').innerHTML = answer.q.map((q, i) => `<div class="angle"><span>关节 ${i + 1} · q${i + 1}</span><strong>${answer.kind === 'unreachable' ? '—' : fmt(q * deg) + '°'}</strong></div>`).join('');

    const manipBadge = $('manipBadge');
    if (manipBadge) {
      const condText = Number.isFinite(answer.conditionNumber) ? fmt(answer.conditionNumber, 1) : '∞';
      const singText = answer.singularity === 'singular' ? '奇异位形' : answer.singularity === 'near-singular' ? '接近奇异' : '良好';
      manipBadge.dataset.status = answer.singularity ?? 'healthy';
      $('manipValue').textContent = `${fmt(answer.manipulability ?? 0, 0)} / κ=${condText} · ${singText}`;
    }

    const residual = $('residual');
    residual.classList.toggle('warn', !solved);
    const foldedDetail = {
      none: '当前限位内没有可用姿态。', one: '当前限位内只有一个可用姿态。',
      continuous: '当前限位内仍有连续多组姿态。'
    };
    residual.textContent = answer.kind === 'infinite' ? `${answer.reason}${foldedDetail[answer.legalPoses]}`
      : answer.kind === 'unreachable' ? `${answer.reason}。当前位置没有可用的逆解。`
      : answer.kind === 'approximate' ? `本次迭代的最小回代误差为 ${fmt(answer.residual, 3)} mm。目标仍可能存在精确解，可换关节轴或调整目标重试。`
      : `回代位置误差 ${fmt(answer.residual, 4)} mm。${answer.method === 'analytic' ? '同一目标通常有两种肘部姿态。' : state.count === 1 ? '该模型只有一个关节角。' : '数值法给出一组解。切换 A/B 可尝试另一初值。'}`;
  }

  function renderBranchComparison(alternate, start, limits) {
    const visible = Boolean(alternate);
    $('branchCompare').hidden = !visible;
    $('compareJump').hidden = !visible;
    $('targetJump').hidden = !visible;
    $('branchPicker').hidden = visible;
    $('angles').hidden = visible;
    if (!visible) return;
    $('autoBranch').setAttribute('aria-pressed', String(state.autoBranch));
    const alternateKind = Motion.checkLimits(alternate, start, limits).kind;
    const labels = { ready: '通过', limit: '超限', unreachable: '不可达', ambiguous: '多组可用', approximate: '未收敛' };
    for (const row of $('branchCompare').tBodies[0].rows) {
      const branch = row.dataset.branchRow, active = branch === state.branch;
      const candidate = active ? answer : alternate;
      const kind = active ? plan.kind : alternateKind;
      row.querySelector('button').setAttribute('aria-pressed', String(active));
      candidate.q.forEach((angle, index) => {
        row.cells[index + 1].textContent = hasFixedSolution(candidate) ? `${fmt(angle * deg, 1)}°` : '—';
      });
      row.cells[3].dataset.kind = kind;
      row.cells[3].textContent = candidate.legalPoses === 'none' ? '无可用姿态' : labels[kind];
    }
  }

  let answer, plan, animation, progress = 1;
  const playbackDuration = 2400;
  const outcomes = {
    ready: '关节限位通过',
    limit: '关节超限 · 停止回放',
    unreachable: '目标不可达 · 停止回放',
    approximate: '未找到精确逆解',
    ambiguous: '限位内有连续多组姿态'
  };

  function updatePlayback(value) {
    progress = value;
    const percent = Math.round(progress * 100);
    $('motionProgress').value = percent;
    $('progressReadout').textContent = `${percent}%`;
    renderScene(answer, plan, progress);
    renderMotionChart();
  }

  function stopPlayback() {
    if (animation !== undefined) cancelAnimationFrame(animation);
    animation = undefined;
    $('playMotion').textContent = progress > 0 && progress < 1 ? '继续回放' : '回放轨迹';
  }

  function renderMotion() {
    const ready = plan.kind === 'ready';
    $('motionStatus').textContent = answer.legalPoses === 'none' ? '限位内无可用姿态 · 停止回放' : outcomes[plan.kind];
    $('motionStatus').dataset.kind = plan.kind;
    const detail = {
      unreachable: '目标超出当前几何可达条件，请调整目标。',
      approximate: '数值迭代未收敛到设定误差，请换初值或调整目标。',
      ambiguous: '请选择一个能确定关节姿态的目标后再预演。'
    };
    if (ready) {
      const cartNote = state.showCartesian && cartesianPlan
        ? (cartesianPlan.kind === 'ready' ? ` · MoveL 直线采样通过，约 ${fmt(cartesianPlan.distance, 1)} mm` : ' · MoveL 直线采样未通过')
        : '';
      detail.ready = `最小限位余量 ${fmt(plan.minimumClearance, 1)}° · 关节空间路径约 ${fmt(plan.distance, 1)} mm${cartNote}`;
    }
    if (plan.kind === 'limit') detail.limit = plan.violations.map(joint =>
      `J${joint.index + 1} ${fmt(joint.from, 1)}° → ${fmt(joint.to, 1)}°，限位 ${joint.min}° 至 ${joint.max}°`).join('；');
    $('motionDetail').textContent = detail[plan.kind];
    $('playMotion').disabled = !ready;
    $('motionProgress').disabled = !ready;
    const tolerance = IK.jointLimitToleranceDeg;
    $('pinStart').disabled = !hasFixedSolution(answer) || plan.joints.some(joint => joint.to < joint.min - tolerance || joint.to > joint.max + tolerance);
  }

  function render(scenario = null) {
    stopPlayback();
    document.querySelectorAll('[data-scenario]').forEach(button =>
      button.setAttribute('aria-pressed', button.dataset.scenario === scenario));
    const arm = model(), start = state.start.slice(0, state.count), limits = state.limits.slice(0, state.count);
    const options = { start, limits, reference: dragReference };
    answer = IK.solve(arm, state.target, state.branch, options);
    let alternate;
    if (arm.mode === 'planar' && arm.count === 2) {
      const otherBranch = state.branch === 'a' ? 'b' : 'a';
      alternate = IK.solve(arm, state.target, otherBranch, options);
      if (state.autoBranch && !answer.withinLimits && alternate.withinLimits) {
        state.branch = otherBranch;
        [answer, alternate] = [alternate, answer];
      }
    }
    plan = Motion.evaluate(arm, answer, start, limits);
    cartesianPlan = (state.showCartesian && plan.kind === 'ready')
      ? Motion.evaluateCartesian(arm, start, state.target, state.branch, limits, 31)
      : null;
    if (dragProjection && plan.kind === 'ready') dragReference = answer.q;
    renderControlState();
    updatePlayback(1);
    $('playMotion').textContent = '回放轨迹';
    renderResult(answer);
    renderBranchComparison(alternate, start, limits);
    renderSteps(answer);
    renderMatrices(answer);
    renderMotion();
  }

  $('motionPlayback').addEventListener('toggle', event => {
    $('pathKey').hidden = !event.currentTarget.open;
    if (!event.currentTarget.open) {
      stopPlayback();
      updatePlayback(1);
      $('playMotion').textContent = '回放轨迹';
    } else {
      renderScene(answer, plan, progress);
      renderMotionChart();
    }
  });
  $('showCalculations').addEventListener('click', () => $('calculations').open = true);

  $('playMotion').addEventListener('click', () => {
    if (animation !== undefined) { stopPlayback(); return; }
    let previous = performance.now();
    if (progress >= 1) updatePlayback(0);
    $('playMotion').textContent = '暂停回放';
    const tick = now => {
      const elapsed = progress + Math.max(0, now - previous) * state.playbackSpeed / playbackDuration;
      previous = now;
      if (elapsed >= 1) {
        if (state.loop) {
          updatePlayback(0);
          animation = requestAnimationFrame(tick);
        } else {
          updatePlayback(1);
          stopPlayback();
        }
        return;
      }
      updatePlayback(Math.max(0, elapsed));
      animation = requestAnimationFrame(tick);
    };
    animation = requestAnimationFrame(tick);
  });

  $('motionProgress').addEventListener('input', event => {
    stopPlayback();
    updatePlayback(Number(event.target.value) / 100);
  });
  $('playbackSpeed')?.addEventListener('change', event => {
    state.playbackSpeed = Number(event.target.value) || 1;
    renderMotionChart();
  });
  $('loopMotion')?.addEventListener('change', event => {
    state.loop = event.target.checked;
  });
  $('showCartesian')?.addEventListener('change', event => {
    state.showCartesian = event.target.checked;
    render();
  });
  $('chartChannel')?.addEventListener('change', renderMotionChart);

  $('openInStudio')?.addEventListener('click', () => {
    const payload = {
      source: 'ik-lab',
      mode: state.mode,
      lengths: state.lengths.slice(0, state.count),
      linkAxes: state.mode === 'planar' ? Array(state.count).fill('X') : state.linkAxes.slice(0, state.count),
      axes: state.mode === 'planar' ? Array(state.count).fill('Z') : state.axes.slice(0, state.count),
      anglesDeg: answer.q.map(q => q * deg),
      limits: state.limits.slice(0, state.count)
    };
    LabState.saveSharedArm(payload);
    window.location.href = LabState.buildHandoffUrl('studio.html', payload);
  });

  $('pinStart').addEventListener('click', () => {
    state.start.splice(0, state.count, ...answer.q);
    $('jointLimits').querySelectorAll('[data-start]').forEach((text, index) =>
      text.textContent = `${fmt(state.start[index] * deg, 1)}°`);
    render();
    $('motionDetail').textContent = '已将当前解设为起点。拖动目标点或输入新坐标以规划下一段。';
  });

  $('exportReport').addEventListener('click', () => {
    const report = {
      version: 'RoboLab 2.0', units: { distance: 'mm', angle: 'degree' }, mode: state.mode,
      lengths: state.lengths.slice(0, state.count),
      linkAxes: state.mode === 'planar' ? Array(state.count).fill('X') : state.linkAxes.slice(0, state.count),
      axes: state.mode === 'planar' ? Array(state.count).fill('Z') : state.axes.slice(0, state.count),
      start: state.start.slice(0, state.count).map(q => q * deg), limits: state.limits.slice(0, state.count),
      target: state.target, branch: state.branch, solver: answer.method, solutionStatus: answer.kind,
      manipulability: answer.manipulability, conditionNumber: answer.conditionNumber, singularity: answer.singularity,
      ...(answer.kind === 'infinite' ? { legalPoses: answer.legalPoses } : {}),
      solvedAngles: hasFixedSolution(answer) ? answer.q.map(q => q * deg) : null,
      forwardPosition: hasFixedSolution(answer) ? answer.fk.position : null,
      positionError: hasFixedSolution(answer) || answer.kind === 'approximate' ? answer.residual : null,
      trajectoryStatus: plan.kind, minimumClearance: plan.minimumClearance ?? null,
      violations: plan.violations ?? [], estimatedPathLength: plan.distance ?? null,
      interpolation: plan.kind === 'ready' ? 'quintic joint-space interpolation' : null,
      scope: 'Geometry, manipulability, and joint angle limits. No collision checking or hardware commands.'
    };
    const url = URL.createObjectURL(new Blob([JSON.stringify(report, null, 2)], { type: 'application/json' }));
    const link = document.createElement('a');
    link.href = url;
    link.download = 'robolab-验证报告.json';
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  });

  document.querySelectorAll('[data-scenario]').forEach(button =>
    button.addEventListener('click', () => selectScenario(button.dataset.scenario)));
  $('modeButtons').querySelectorAll('button').forEach(b => b.addEventListener('click', () => setMode(b.dataset.mode)));
  $('axisCount').addEventListener('input', e => setCount(Number(e.target.value)));
  document.querySelectorAll('[data-branch]').forEach(button =>
    button.addEventListener('click', () => { state.branch = button.dataset.branch; render(); }));
  document.querySelectorAll('[data-compare-branch]').forEach(button => button.addEventListener('click', () => {
    state.autoBranch = false;
    state.branch = button.dataset.compareBranch;
    render();
  }));
  $('autoBranch').addEventListener('click', () => { state.autoBranch = true; render(); });
  $('presetReachable').addEventListener('click', reachableExample);
  $('presetFar').addEventListener('click', () => {
    state.target = [rounded(sumLength() * 1.2), rounded(sumLength() * 0.2), state.mode === 'planar' ? 0 : rounded(sumLength() * 0.15)];
    updateTargetInputs();
    render();
  });
  $('presetOrigin').addEventListener('click', () => { state.target = [0, 0, 0]; updateTargetInputs(); render(); });
  $('showReach').addEventListener('change', () => updatePlayback(progress));

  const stage = $('stage');
  const dragThreshold = 4;
  function pointerInStage(x, y) {
    const p = stage.createSVGPoint();
    p.x = x;
    p.y = y;
    return p.matrixTransform(stage.getScreenCTM().inverse());
  }
  stage.addEventListener('pointerdown', event => {
    if (!event.isPrimary || event.button !== 0) return;
    const pointer = pointerInStage(event.clientX, event.clientY), ring = $('scene').querySelector('.scene-target-ring');
    const targetX = ring.cx.baseVal.value, targetY = ring.cy.baseVal.value;
    const onTarget = Math.hypot(pointer.x - targetX, pointer.y - targetY) <= 18;
    drag = { id: event.pointerId, x: event.clientX, y: event.clientY, targetX, targetY, onTarget, offsetX: 0, offsetY: 0 };
    stage.setPointerCapture(drag.id);
  });
  stage.addEventListener('pointermove', event => {
    if (event.pointerId !== drag?.id) return;
    if (!dragProjection) {
      const dx = event.clientX - drag.x, dy = event.clientY - drag.y;
      const distance = Math.hypot(dx, dy);
      if (distance <= dragThreshold) return;
      if (drag.onTarget) {
        const fraction = dragThreshold / distance;
        const edge = pointerInStage(drag.x + dx * fraction, drag.y + dy * fraction);
        drag.offsetX = edge.x - drag.targetX;
        drag.offsetY = edge.y - drag.targetY;
      }
      dragProjection = projection;
      dragReference = plan.kind === 'ready' ? answer.q : undefined;
    }
    const pointer = pointerInStage(event.clientX, event.clientY), { scale, cx, cy } = dragProjection;
    const u = (pointer.x - drag.offsetX - cx) / scale;
    const v = (cy - pointer.y + drag.offsetY) / scale;
    const groundUp = (v - pitchCos * state.target[2]) / pitchSin;
    const [x, y] = state.mode === 'planar' ? [u, v] : [yawCos * u - yawSin * groundUp, yawSin * u + yawCos * groundUp];
    state.target[0] = clampCoordinate(x);
    state.target[1] = clampCoordinate(y);
    updateTargetInputs();
    render();
  });
  stage.addEventListener('lostpointercapture', event => {
    if (event.pointerId !== drag?.id) return;
    const moved = Boolean(dragProjection);
    drag = undefined;
    dragProjection = undefined;
    dragReference = undefined;
    if (moved) renderScene(answer, plan, progress);
  });

  // Phase 4: Interactive Matrix & Jacobian Column-to-Formula Highlighting
  const totalMatrixWrap = $('totalMatrix');
  const jacobianMatrixWrap = $('jacobianMatrix');
  totalMatrixWrap?.addEventListener('pointerover', event => {
    const td = event.target.closest('td[data-col]');
    if (!td) return;
    const col = td.dataset.col;
    totalMatrixWrap.querySelectorAll('td').forEach(el => {
      el.classList.toggle('is-col-hot', el.dataset.col === col && Number(el.dataset.row) < 3);
    });
    const labels = {
      '0': '第 1 列：末端局部 X 轴在基座坐标系中的方向余弦 [r₁₁, r₂₁, r₃₁]ᵀ。',
      '1': '第 2 列：末端局部 Y 轴在基座坐标系中的方向余弦 [r₁₂, r₂₂, r₃₂]ᵀ。',
      '2': '第 3 列：末端局部 Z 轴在基座坐标系中的方向余弦 [r₁₃, r₂₃, r₃₃]ᵀ。',
      '3': '第 4 列：末端原点在基座坐标系中的位置向量 p = [X, Y, Z]ᵀ (mm)。'
    };
    if (labels[col]) $('matrixCheck').textContent = labels[col];
  });
  totalMatrixWrap?.addEventListener('pointerleave', () => {
    totalMatrixWrap.querySelectorAll('td.is-col-hot').forEach(el => el.classList.remove('is-col-hot'));
    if (baseMatrixCheck) $('matrixCheck').textContent = baseMatrixCheck;
  });

  jacobianMatrixWrap?.addEventListener('pointerover', event => {
    const td = event.target.closest('td[data-col]');
    if (!td) return;
    const col = td.dataset.col;
    jacobianMatrixWrap.querySelectorAll('td').forEach(el => {
      el.classList.toggle('is-col-hot', el.dataset.col === col);
    });
    const jIdx = Number(col) + 1;
    $('jacobianNote').textContent = `第 ${jIdx} 列：第 ${jIdx} 关节产生单位角速度 (1 rad/s) 时，末端在各坐标轴的线速度贡献 (mm/s)。`;
  });
  jacobianMatrixWrap?.addEventListener('pointerleave', () => {
    jacobianMatrixWrap.querySelectorAll('td.is-col-hot').forEach(el => el.classList.remove('is-col-hot'));
    if (baseJacobianNote) $('jacobianNote').textContent = baseJacobianNote;
  });

  if (typeof LabState !== 'undefined') {
    LabState.initThemeToggle($('themeToggle'), () => {
      if (answer && plan) renderScene(answer, plan, progress);
      renderMotionChart();
    });
    const incoming = LabState.readHashPayload();
    if (incoming) {
      const count = Math.min(6, incoming.lengths.length);
      state.count = count;
      state.mode = incoming.mode === 'planar' && incoming.axes.every(a => a === 'Z') && (!incoming.linkAxes || incoming.linkAxes.every(a => a === 'X')) ? 'planar' : 'spatial';
      incoming.lengths.slice(0, count).forEach((len, i) => { state.lengths[i] = Math.max(20, Math.min(250, len)); });
      incoming.axes.slice(0, count).forEach((ax, i) => { state.axes[i] = ax; state.linkAxes[i] = incoming.linkAxes?.[i] ?? 'X'; });
      if (Array.isArray(incoming.limits)) {
        incoming.limits.slice(0, count).forEach((pair, i) => {
          if (Array.isArray(pair) && pair.length === 2 && pair.every(Number.isFinite)) {
            const lo = Math.max(-180, Math.min(180, Number(pair[0])));
            const hi = Math.max(-180, Math.min(180, Number(pair[1])));
            state.limits[i] = [Math.min(lo, hi), Math.max(lo, hi)];
          }
        });
      }
      const q = incoming.anglesDeg.slice(0, count).map(radians);
      for (let i = 0; i < count; i++) {
        const [loDeg, hiDeg] = state.limits[i];
        state.start[i] = Math.max(radians(loDeg), Math.min(radians(hiDeg), state.start[i]));
      }
      const fk = IK.forward(model(), q);
      state.target = fk.position.slice();
      if (state.mode === 'planar' && count === 2) state.branch = q[1] > 0 ? 'b' : 'a';
      if (state.mode === 'planar') state.target[2] = 0;
      $('axisCount').value = state.count;
      $('viewTitle').textContent = state.mode === 'planar' ? '平面机械臂' : '空间机械臂 · 斜视投影';
      $('dragHint').textContent = state.mode === 'planar' ? '拖动图中的目标点，可调整 X、Y。' : '拖动图形可调整 X、Y；Z 由右侧输入框控制。';
      buildJointControls();
      if (incoming.droppedPrismatic > 0) {
        $('jointHint').textContent = `已从三维工作台导入 ${count} 个 R 旋转关节（已跳过 ${incoming.droppedPrismatic} 个 P 移动副；本页仅求解 1–6 轴纯旋转串联臂）。`;
      } else if (incoming.truncatedRotary > 0) {
        $('jointHint').textContent = `已从三维工作台导入前 ${count} 个 R 旋转关节。`;
      }
      buildTargetControls();
      buildLimitControls();
      dragReference = q;
      render();
      dragReference = undefined;
    } else {
      selectScenario('normal');
    }
  } else {
    selectScenario('normal');
  }
  window.ikLab = { state, render };
})();
