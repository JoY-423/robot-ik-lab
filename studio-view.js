function createStudioView(canvas, onSelect, onParticleSelect) {
  const { add, subtract, scale, dot, point, position, jointRange, closureTolerance } = RobotStudio;
  const ctx = canvas.getContext('2d');
  const colors = ['#63e8d4', '#9eb4ff', '#f6bc77', '#d2a4ff', '#8ac8ec', '#e6a9ba', '#a9dd81', '#f5dc85'];
  const axes = ['#f3a198', '#94e5ac', '#92baff'];
  const directions = [[1,0,0], [0,1,0], [0,0,1]];
  const metal = '#111d29';
  const carriageHalfLength = 12;
  const rotaryHousingHalfLength = 16;
  const railAllowance = carriageHalfLength + 6;
  const camera = { yaw: 0.72, pitch: 0.5, zoom: 1, center: [0, 0, 100], radius: 230 };
  let scene, workspace, drag, inspected = '', hitTargets = [];
  let particleParts = null, particleStyle = 'surface', particleCut = null, particleIsolated = false;
  let separation = 0, transition;
  const reducedMotion = window.matchMedia('(prefers-reduced-motion: reduce)');

  function shadeColor(hex, factor, lift = 0) {
    const clean = hex.startsWith('#') ? hex.slice(1, 7) : '78e5d1';
    const numeric = parseInt(clean, 16);
    const channels = [(numeric >> 16) & 255, (numeric >> 8) & 255, numeric & 255].map(channel => {
      const scaled = channel * factor;
      return Math.round(Math.max(0, Math.min(255, scaled + (255 - scaled) * lift)));
    });
    return `rgb(${channels.join(',')})`;
  }

  function basis() {
    const { yaw, pitch } = camera;
    const a = Math.cos(yaw), b = Math.sin(yaw), c = Math.cos(pitch), d = Math.sin(pitch);
    return { right: [a, b, 0], up: [-b*d, a*d, c], front: [b*c, -a*c, d] };
  }

  function draw() {
    const { width, height } = canvas.getBoundingClientRect();
    if (!scene || width === 0 || height === 0) return;
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    const pixelsWide = Math.round(width * ratio), pixelsHigh = Math.round(height * ratio);
    if (canvas.width !== pixelsWide || canvas.height !== pixelsHigh) {
      canvas.width = pixelsWide;
      canvas.height = pixelsHigh;
    }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    const { right, up, front } = basis();
    const framing = particleParts ? 0.5 / (1 + separation * 0.5) : 0.42;
    const zoom = Math.min(width, height) * framing * camera.zoom / camera.radius;
    const project = p => {
      const relative = subtract(p, camera.center);
      return [width * 0.5 + dot(relative, right) * zoom, height * 0.5 - dot(relative, up) * zoom];
    };

    function line(a, b, color, size = 1, dashes = []) {
      ctx.beginPath();
      ctx.lineCap = 'round';
      ctx.strokeStyle = color;
      ctx.lineWidth = size;
      ctx.setLineDash(dashes);
      ctx.moveTo(...a);
      ctx.lineTo(...b);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    function circle(center, radius, fill, border) {
      ctx.beginPath();
      ctx.arc(...center, radius, 0, Math.PI * 2);
      ctx.fillStyle = fill;
      ctx.fill();
      ctx.strokeStyle = border;
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }

    function label(value, [x, y], color = '#b0c4d4') {
      ctx.font = '600 11px system-ui, sans-serif';
      ctx.strokeStyle = '#0d1c27';
      ctx.lineWidth = 3;
      ctx.strokeText(value, x, y);
      ctx.fillStyle = color;
      ctx.fillText(value, x, y);
    }

    function tag(value, [x, y], selected) {
      ctx.font = '600 11px system-ui, sans-serif';
      const size = ctx.measureText(value).width + 12;
      x = Math.max(4, Math.min(width - size - 4, x));
      y = Math.max(14, Math.min(height - 6, y));
      ctx.beginPath();
      ctx.roundRect(x, y-13, size, 18, 4);
      ctx.fillStyle = '#10202ded';
      ctx.strokeStyle = selected ? '#dfbc7a' : '#39576b';
      ctx.lineWidth = 1;
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = selected ? '#ffe2a4' : '#d7e6ed';
      ctx.fillText(value, x+6, y);
    }

    function polygon(points, fill, stroke) {
      ctx.beginPath();
      points.forEach((p, i) => i === 0 ? ctx.moveTo(...p) : ctx.lineTo(...p));
      ctx.closePath();
      ctx.fillStyle = fill;
      ctx.strokeStyle = stroke;
      ctx.lineWidth = 1;
      ctx.fill();
      ctx.stroke();
    }

    function plate(outline, below, tint) {
      const top = outline.map(project);
      const bottom = outline.map(p => project(add(p, below)));
      const drawTop = () => polygon(top, tint, '#5a7786');
      const drawBottom = () => polygon(bottom, '#07141d', '#314656');
      const [drawFarFace, drawNearFace] = dot(below, front) > 0
        ? [drawTop, drawBottom]
        : [drawBottom, drawTop];
      drawFarFace();
      top.forEach((p,i)=>{
        const next=(i+1)%outline.length;
        polygon([p,top[next],bottom[next],bottom[i]], '#1a2c39', '#263e4e');
      });
      drawNearFace();
    }

    function tube(start, end, color, radius, selected = false) {
      const dx=end[0]-start[0],dy=end[1]-start[1],distance=Math.hypot(dx,dy);
      if (distance < 0.5) return;
      const normal=[-dy/distance,dx/distance];
      const center=scale(add(start,end),0.5);
      const side=scale(normal,radius);
      const light=subtract(center,side),shade=add(center,side);
      const surface=ctx.createLinearGradient(...light,...shade);
      surface.addColorStop(0,'#b9d6e3');
      surface.addColorStop(0.19,color);
      surface.addColorStop(0.65,color);
      surface.addColorStop(1,'#253b49');
      line(start,end,selected?'#f1d38f':metal,radius*2+4);
      line(start,end,surface,radius*2);
      const shine=scale(normal,-radius*0.48);
      line(add(start,shine),add(end,shine),'#eaffff6e',1);
    }

    function hub(at, color, type, selected) {
      const [x,y]=at;
      const surface=ctx.createRadialGradient(x-3,y-4,1,x,y,10);
      surface.addColorStop(0,'#6b8596');
      surface.addColorStop(0.65,'#304a5c');
      surface.addColorStop(1,'#152736');
      if (selected)circle(at,14,'#f7c96520','#ffda91');
      if (type === 'P') {
        ctx.beginPath();
        ctx.roundRect(x-8,y-7,16,14,3);
        ctx.fillStyle=surface;
        ctx.strokeStyle=color;
        ctx.lineWidth=1.6;
        ctx.fill();
        ctx.stroke();
        line([x-4,y],[x+4,y],'#d6e8ee',1.8);
      } else {
        circle(at,8.5,surface,color);
        circle(at,3,'#bdd0dc','#294050');
      }
    }

    function arrow(start,end,color,size=1.7) {
      line(start,end,color,size);
      const delta=subtract(end,start),length=Math.hypot(...delta);
      if (length<6) return;
      const [dx,dy]=scale(delta,1/length);
      const back=add(end,scale([dx,dy],-6));
      polygon([end,add(back,scale([-dy,dx],3)),add(back,scale([dy,-dx],3))],color,color);
    }

    const extent=Math.max(camera.radius,240)+100;
    const step=extent>600?100:50;
    const range=Math.ceil(extent/step)*step;
    if (particleParts && particleStyle === 'blueprint') {
      const halfStep = step / 2;
      ctx.globalAlpha = 0.34;
      for (let tick = -range + halfStep; tick < range; tick += step) {
        line(project([-range, tick, 0]), project([range, tick, 0]), '#1f5375', 0.8, [2, 4]);
        line(project([tick, -range, 0]), project([tick, range, 0]), '#1f5375', 0.8, [2, 4]);
      }
    }
    if (particleParts) ctx.globalAlpha = particleStyle === 'blueprint' ? 0.82 : (particleStyle === 'nebula' ? 0.32 : 0.44);
    const gridStroke = particleParts && particleStyle === 'blueprint' ? '#2c6c94' : '#2b4052';
    for (let tick=-range;tick<=range;tick+=step) {
      line(project([-range,tick,0]),project([range,tick,0]),tick===0?'#6c5764':gridStroke);
      line(project([tick,-range,0]),project([tick,range,0]),tick===0?'#456c67':gridStroke);
    }
    if (particleParts) ctx.globalAlpha = 1;
    ctx.font='600 11px system-ui, sans-serif';
    const gridLabel=`XY 网格 · ${step} mm`;
    label(gridLabel,[width-ctx.measureText(gridLabel).width-14,21]);

    if (particleParts) {
      drawParticles();
      drawCompass();
      return;
    }

    if (workspace?.kind === 'parallel-lift') {
      const [low, high] = workspace.points.map(project);
      line(low, high, '#78e4c580', 4, [4, 5]);
      for (const end of [low, high]) circle(end, 4, '#122833', '#7ee8cb');
    } else if (workspace?.kind.endsWith('-samples') && workspace.points.length) {
      const serial = workspace.kind === 'serial-samples';
      // Keep a quiet band around the projected arm, including end-on views.
      const body = serial ? scene.chains.flatMap(({ segments }) => segments.flatMap(segment => {
        const { origin, actuator, end, axis, type } = segment;
        const alongAxis = (center, length) => [-length, length].map(offset => add(center, scale(axis, offset)));
        const spans = [[actuator, end], alongAxis(actuator, type === 'P' ? carriageHalfLength : rotaryHousingHalfLength)];
        if (type === 'P') spans.push(alongAxis(origin, jointRange(segment) + railAllowance));
        return spans.map(([start, end]) => {
          const from = project(start);
          const direction = subtract(project(end), from);
          return { from, direction, lengthSquared: dot(direction, direction) };
        });
      })) : [];
      function nearBody([x, y]) {
        return body.some(({ from, direction: [dx, dy], lengthSquared }) => {
          const ox = x - from[0], oy = y - from[1];
          const t = Math.max(0, Math.min(1, (ox * dx + oy * dy) / (lengthSquared || 1)));
          return (ox - dx * t) ** 2 + (oy - dy * t) ** 2 < 17 ** 2;
        });
      }
      const heights = workspace.points.map(p => p[2]);
      const minimum = Math.min(...heights), span = Math.max(...heights) - minimum;
      const layers = [[], [], []], nearLayers = [[], [], []];
      for (const worldPoint of workspace.points) {
        const layer = span < 1e-6 ? 1 : Math.min(2, Math.floor(3 * (worldPoint[2] - minimum) / span));
        const sample = project(worldPoint);
        (serial && nearBody(sample) ? nearLayers : layers)[layer].push(sample);
      }
      const size = serial ? 2 : 2.6;
      function drawSamples(groups, opacity) {
        ctx.globalAlpha = opacity;
        groups.forEach((points, layer) => {
          ctx.fillStyle = ['#81a4f491', '#67d5ce8f', '#a0ebaa94'][layer];
          ctx.beginPath();
          for (const [x, y] of points) ctx.rect(x - size / 2, y - size / 2, size, size);
          ctx.fill();
        });
      }
      ctx.save();
      drawSamples(layers, serial ? 0.58 : 1);
      if (serial) drawSamples(nearLayers, 0.15);
      ctx.restore();
    }

    if (scene.mechanism) {
      drawMechanism(scene.mechanism);
      hitTargets = [];
      drawCompass();
      return;
    }

    const platform=scene.platform;
    const openLoop=platform&&platform.maximumError>closureTolerance;
    const feet=platform?scene.chains.map(chain=>chain.segments[0].origin):[[0,0,0]];
    feet.forEach(origin=>{
      const radius=platform?20:31;
      const rim=Array.from({length:18},(_,i)=>add(origin,[radius*Math.cos(i*Math.PI/9),radius*Math.sin(i*Math.PI/9),0]));
      plate(rim,[0,0,-10],'#263b49');
    });
    const links=scene.chains.flatMap((chain, group)=>chain.segments.map((segment,index)=>{
      return {
        ...segment, group, index,
        key:`${platform?group:'wrist'}:${index}`,
        label:platform?`B${group+1} · J${index+1}`:`J${index+1}`,
        depth:dot(scale(add(segment.end,segment.origin),0.5),front),
        color:colors[group%colors.length]
      };
    }));
    function drawLink(segment) {
      const start=project(segment.origin), moving=project(segment.actuator), end=project(segment.end);
      const selected=segment.key===inspected;
      if(selected){
        const tail=project(add(segment.origin,scale(segment.axis,-33)));
        const tip=project(add(segment.origin,scale(segment.axis,51)));
        line(tail,tip,'#ffe0a0',1.6,[4,4]);
        arrow(project(segment.origin),tip,'#f9d586');
      }
      if(segment.type==='P'){
        const travel=jointRange(segment)+(platform?0:railAllowance);
        const low=project(add(segment.origin,scale(segment.axis,-travel)));
        const high=project(add(segment.origin,scale(segment.axis,travel)));
        if (platform) {
          line(low,high,'#738fa080',4);
          line(start,moving,'#aec3d4',2);
          circle(start,3,'#142835','#718fa0');
        } else {
          // The guide is fixed to the parent link; the carriage travels on the guide.
          tube(low,high,'#55798d',5.5);
          for (const stop of [low, high]) circle(stop,5.5,'#344d5c','#8faabd');
          circle(start,6,'#294657','#bbcfd9');
        }
      }
      tube(moving,end,segment.color,platform?6:7,selected);
      if (!platform) {
        const halfLength=segment.type==='P'?carriageHalfLength:rotaryHousingHalfLength;
        const housingStart=project(add(segment.actuator,scale(segment.axis,-halfLength)));
        const housingEnd=project(add(segment.actuator,scale(segment.axis,halfLength)));
        tube(housingStart,housingEnd,segment.type==='P'?'#89bdbd':'#628092',9,selected);
      }
      hub(moving,segment.color,segment.type,selected);
    }
    const layers=links.map(segment=>({ depth:segment.depth, draw:()=>drawLink(segment) }));
    if (platform&&!openLoop) {
      const normal=platform.matrix.slice(0,3).map(row=>row[2]);
      layers.push({ depth:dot(position(platform.matrix),front),
        draw:()=>plate(platform.outline,scale(normal,-8),'#284a52') });
    }
    layers.sort((a,b)=>a.depth-b.depth).forEach(layer=>layer.draw());
    if (openLoop) {
      platform.outline.forEach((p,i)=>
        line(project(p),project(platform.outline[(i+1)%platform.outline.length]),'#e6b39e',1.6,[4,4]));
    }
    hitTargets=links.flatMap(segment=>{
      const origin={key:segment.key,at:project(segment.origin),depth:segment.depth};
      return segment.type==='P'?[origin,{...origin,at:project(segment.actuator)}]:[origin];
    });

    if (platform) {
      platform.attached.forEach((p,index)=>{
        const target=project(p),actual=project(platform.endpoints[index]);
        if(platform.errors[index]>closureTolerance){
          line(target,actual,'#ffad96',2,[4,4]);
          circle(actual,4,'#f9ae96','#492c26');
          if (platform.errors[index] === platform.maximumError) {
            label(`${platform.maximumError.toFixed(2)} mm`,add(scale(add(target,actual),0.5),[8,-6]),'#ffba9e');
          }
        }
        circle(target,4,'#112433',platform.errors[index]>closureTolerance?'#f9ac98':'#9ce8d7');
      });
    }

    const tool=position(scene.matrix),tip=project(tool);
    const frameLength=Math.max(38,42/zoom);
    circle(tip,7,'#142836','#b7d0dc');
    const reference=platform&&(openLoop||!platform.fullOrientation);
    if (!reference) directions.forEach((axis,index)=>{
      const end=project(point(scene.matrix,scale(axis,frameLength)));
      arrow(tip,end,axes[index],2.3);
      const offset=[end[0]+4,end[1]-4];
      if(Math.hypot(...subtract(end,tip))>8)label('XYZ'[index],offset,axes[index]);
    });
    circle(tip,3,'#ecffff','#31536a');
    const toolLabel=platform?(openLoop?'参考平台中心':'平台中心'):'末端';
    tag(toolLabel,[tip[0]+9,tip[1]+21],false);
    const placed=[];
    for(const segment of [...links].sort((a,b)=>Number(b.key===inspected)-Number(a.key===inspected))){
      const at=project(segment.origin);
      if(placed.some(p=>Math.hypot(...subtract(p,at))<27))continue;
      placed.push(at);
      tag(segment.label,[at[0]+10,at[1]+4],segment.key===inspected);
    }

    drawCompass();

    function drawCompass() {
      const compass = [49, height - 38];
      directions.forEach((axis, index) => {
        const end = [compass[0] + dot(axis, right) * 23, compass[1] - dot(axis, up) * 23];
        line(compass, end, axes[index], 1.6);
        label('XYZ'[index], [end[0] + 3, end[1] + 4], axes[index]);
      });
      label('世界坐标', [19, height - 12]);
    }

    function drawParticles() {
      hitTargets = [];
      const drift = particleCut ? 0 : 64 * separation * (1 - separation);
      const isolatedActive = Boolean(particleIsolated && inspected);
      const activeParts = isolatedActive ? particleParts.filter(part => part.id === inspected) : particleParts;
      const lightRaw = [
        0.42 * front[0] - 0.36 * right[0] + 0.68 * up[0],
        0.42 * front[1] - 0.36 * right[1] + 0.68 * up[1],
        0.42 * front[2] - 0.36 * right[2] + 0.68 * up[2]
      ];
      const lightLen = Math.hypot(...lightRaw) || 1;
      const lightDir = scale(lightRaw, 1 / lightLen);
      const allDepths = particleParts.map(part => dot(add(part.center, scale(part.separation, separation)), front));
      const minDepth = allDepths.length ? Math.min(...allDepths) : 0;
      const depthSpan = allDepths.length ? Math.max(40, Math.max(...allDepths) - minDepth) : 40;
      const orderedParts = activeParts.map(part => {
        const shift = scale(part.separation, separation);
        const partDepth = dot(add(part.center, shift), front);
        const depthRatio = isolatedActive ? 0.88 : Math.max(0, Math.min(1, (partDepth - minDepth) / depthSpan));
        return { part, shift, partDepth, depthRatio };
      }).sort((a, b) => a.partDepth - b.partDepth);

      const edges = [];
      let selectedTag;
      if (particleCut && separation === 0) {
        const { axis, value, ranges } = particleCut;
        const [u, v] = [0, 1, 2].filter(index => index !== axis);
        const pad = 14;
        const corners3d = [[0,0], [1,0], [1,1], [0,1]].map(([i, j]) => {
          const corner = [];
          corner[axis] = value;
          corner[u] = ranges[u][i] + (i ? pad : -pad);
          corner[v] = ranges[v][j] + (j ? pad : -pad);
          return corner;
        });
        const frame = corners3d.map(project);
        polygon(frame, particleStyle === 'blueprint' ? '#3cb4ff10' : '#d9a35b14', '#e9b76a78');
        corners3d.forEach((corner, idx) => {
          const prev = corners3d[(idx + 3) % 4], next = corners3d[(idx + 1) % 4];
          const armA = project(add(corner, scale(subtract(prev, corner), 0.12)));
          const armB = project(add(corner, scale(subtract(next, corner), 0.12)));
          line(frame[idx], armA, '#ffd48ae0', 1.7);
          line(frame[idx], armB, '#ffd48ae0', 1.7);
        });
      }

      function fillDiscs(points, radius) {
        if (!points.length) return;
        ctx.beginPath();
        for (const [x, y] of points) {
          ctx.moveTo(x + radius, y);
          ctx.arc(x, y, radius, 0, Math.PI * 2);
        }
        ctx.fill();
      }

      function fillSquares(points, size) {
        if (!points.length) return;
        const half = size / 2;
        ctx.beginPath();
        for (const [x, y] of points) ctx.rect(x - half, y - half, size, size);
        ctx.fill();
      }

      for (const { part, shift, depthRatio } of orderedParts) {
        const selected = part.id === inspected;
        const faded = !isolatedActive && Boolean(inspected) && !selected;
        const depthTone = 0.62 + 0.44 * depthRatio;
        const hit = (at, depth, radius, end) => hitTargets.push({ key: part.id, at, depth, radius, end });
        let visiblePoint;

        if (particleStyle === 'blueprint') {
          ctx.save();
          for (const [wA, wB, wNormal] of part.wires ?? []) {
            const clipped = StudioParticles.clipSegment(wA, wB, particleCut);
            if (!clipped) continue;
            const [a, b] = clipped.map(point => add(point, shift));
            const pA = project(a), pB = project(b);
            const frontWire = !wNormal || dot(wNormal, front) >= -0.14;
            const lineWidth = selected ? (frontWire ? 1.55 : 0.9) : (frontWire ? 1.08 : 0.72);
            ctx.globalAlpha = faded ? (frontWire ? 0.15 : 0.06) : (frontWire ? 0.48 + 0.46 * depthRatio : 0.22);
            line(
              pA, pB,
              selected ? (frontWire ? '#ffe8ad' : '#bfa36a') : (frontWire ? '#64dcff' : '#3b7fa8'),
              lineWidth,
              frontWire ? [] : [3, 3]
            );
            if (frontWire) hit(pA, dot(scale(add(a, b), 0.5), front), lineWidth / 2, pB);
          }
          const edgePts = [], stipplePts = [], cutRimPts = [];
          part.points.forEach((point, i) => {
            if (particleCut && !StudioParticles.kept(point, particleCut)) return;
            const [x, y, z] = add(point, shift);
            const phase = i * 2.399963;
            const world = drift ? [x + drift * Math.cos(phase), y + drift * Math.sin(phase), z] : [x, y, z];
            const screen = project(world);
            if (screen[0] < -3 || screen[0] > width + 3 || screen[1] < -3 || screen[1] > height + 3) return;
            visiblePoint ??= screen;
            const nearCut = particleCut && Math.abs(point[particleCut.axis] - particleCut.value) < 4.2;
            const isEdge = Boolean(part.edges?.[i]);
            const normal = part.normals?.[i] ?? front;
            const depth = dot(world, front);
            if (nearCut) {
              cutRimPts.push(screen);
              hit(screen, depth, 0.875);
            } else if (isEdge) {
              edgePts.push(screen);
              hit(screen, depth, selected ? 0.925 : 0.7);
            } else if (i % 3 === 0 && dot(normal, front) > -0.12) {
              stipplePts.push(screen);
              hit(screen, depth, 0.5);
            }
          });
          ctx.fillStyle = selected ? '#ffe4a6' : '#56bce8';
          ctx.globalAlpha = faded ? 0.08 : 0.24;
          fillSquares(stipplePts, 1.0);
          ctx.fillStyle = selected ? '#fff3cc' : '#cff5ff';
          ctx.globalAlpha = faded ? 0.2 : (selected ? 0.98 : 0.72 + 0.24 * depthRatio);
          fillSquares(edgePts, selected ? 1.85 : 1.4);
          ctx.fillStyle = '#ffe599';
          ctx.globalAlpha = faded ? 0.34 : 0.95;
          fillSquares(cutRimPts, 1.75);
          if (!faded && (!particleCut || StudioParticles.kept(part.center, particleCut))) {
            const cScreen = project(add(part.center, shift));
            ctx.globalAlpha = selected ? 0.95 : 0.55;
            line([cScreen[0] - 4, cScreen[1]], [cScreen[0] + 4, cScreen[1]], selected ? '#ffe8ad' : '#8fe6ff', 1);
            line([cScreen[0], cScreen[1] - 4], [cScreen[0], cScreen[1] + 4], selected ? '#ffe8ad' : '#8fe6ff', 1);
          }
          ctx.restore();
        } else if (particleStyle === 'nebula') {
          ctx.save();
          ctx.globalCompositeOperation = 'lighter';
          const haloPts = [], corePts = [], starPts = [], cutRimPts = [];
          part.points.forEach((point, i) => {
            if (particleCut && !StudioParticles.kept(point, particleCut)) return;
            const normal = part.normals?.[i] ?? front;
            const phase = i * 2.399963;
            const puff = particleCut ? 0 : 2.1 * Math.sin(phase * 1.7);
            const [x, y, z] = add(add(point, shift), scale(normal, puff));
            const world = drift ? [x + drift * Math.cos(phase), y + drift * Math.sin(phase), z] : [x, y, z];
            const screen = project(world);
            if (screen[0] < -6 || screen[0] > width + 6 || screen[1] < -6 || screen[1] > height + 6) return;
            visiblePoint ??= screen;
            hit(screen, dot(world, front), selected ? 1.85 : 1.48);
            if (particleCut && Math.abs(point[particleCut.axis] - particleCut.value) < 4.5) cutRimPts.push(screen);
            if (i % 2 === 0) haloPts.push(screen);
            corePts.push(screen);
            if (part.edges?.[i] || i % 7 === 0) starPts.push(screen);
          });
          ctx.fillStyle = part.color;
          ctx.globalAlpha = faded ? 0.018 : (selected ? 0.125 : 0.055 + 0.032 * depthRatio);
          fillDiscs(haloPts, (selected ? 4.4 : 3.6) * (0.85 + 0.25 * depthRatio));
          ctx.fillStyle = shadeColor(part.color, 1.06, 0.22);
          ctx.globalAlpha = faded ? 0.065 : (selected ? 0.48 : 0.24 + 0.16 * depthRatio);
          fillDiscs(corePts, selected ? 1.85 : 1.48);
          ctx.fillStyle = selected ? '#fff6d8' : '#eafbff';
          ctx.globalAlpha = faded ? 0.11 : (selected ? 0.9 : 0.62);
          fillDiscs(starPts, selected ? 1.2 : 0.92);
          ctx.fillStyle = '#ffd97d';
          ctx.globalAlpha = faded ? 0.22 : 0.82;
          fillDiscs(cutRimPts, 1.9);
          ctx.restore();
        } else {
          // 'surface': crisp solid depth-shaded beads with dark silhouette backing to separate overlapping parts
          ctx.save();
          const midSize = (1.52 + 0.34 * depthRatio) + (selected ? 0.42 : 0);
          const silhouetteRadius = midSize * 0.5 + 1.15;
          const frontRadius = faded ? midSize * 0.65 : silhouetteRadius;
          const occlusionPts = [], backPts = [], midPts = [], rimPts = [], cutRimPts = [];
          part.points.forEach((point, i) => {
            if (particleCut && !StudioParticles.kept(point, particleCut)) return;
            const [x, y, z] = add(point, shift);
            const phase = i * 2.399963;
            const world = drift ? [x + drift * Math.cos(phase), y + drift * Math.sin(phase), z] : [x, y, z];
            const screen = project(world);
            if (screen[0] < -4 || screen[0] > width + 4 || screen[1] < -4 || screen[1] > height + 4) return;
            visiblePoint ??= screen;
            const normal = part.normals?.[i] ?? front;
            const facing = dot(normal, front);
            const isEdge = Boolean(part.edges?.[i]);
            if (particleCut && Math.abs(point[particleCut.axis] - particleCut.value) < 4.0) {
              if (!faded) occlusionPts.push(screen);
              cutRimPts.push(screen);
              hit(screen, dot(world, front), frontRadius);
              return;
            }
            if (facing < -0.16 && !isEdge) {
              backPts.push(screen);
              hit(screen, dot(world, front), midSize * 0.36);
              return;
            }
            if (!faded) occlusionPts.push(screen);
            hit(screen, dot(world, front), frontRadius);
            const illum = dot(normal, lightDir);
            if (isEdge || Math.abs(facing) < 0.34 || illum > 0.46) rimPts.push(screen);
            else midPts.push(screen);
          });
          if (!faded) {
            ctx.fillStyle = selected ? '#0b1c29' : '#07131d';
            ctx.globalAlpha = selected ? 0.88 : (0.64 + 0.24 * depthRatio);
            fillDiscs(occlusionPts, silhouetteRadius);
          }
          ctx.fillStyle = shadeColor(part.color, 0.44 * depthTone);
          ctx.globalAlpha = faded ? 0.07 : 0.2;
          fillSquares(backPts, midSize * 0.72);
          ctx.fillStyle = shadeColor(part.color, 0.92 * depthTone);
          ctx.globalAlpha = faded ? 0.16 : (selected ? 0.96 : 0.64 + 0.3 * depthRatio);
          fillDiscs(midPts, midSize * 0.58);
          ctx.fillStyle = shadeColor(part.color, 1.1 * depthTone, selected ? 0.4 : 0.26);
          ctx.globalAlpha = faded ? 0.22 : (selected ? 1 : 0.82 + 0.18 * depthRatio);
          fillDiscs(rimPts, midSize * 0.65);
          ctx.fillStyle = '#ffe396';
          ctx.globalAlpha = faded ? 0.35 : 0.96;
          fillDiscs(cutRimPts, midSize * 0.72);
          ctx.restore();
        }

        if (particleCut) {
          for (const edge of StudioParticles.section(part, particleCut)) {
            const world = edge.map(point => add(point, shift));
            const [a, b] = world.map(project);
            const mid = scale(add(world[0], world[1]), 0.5);
            const at = project(mid);
            const edgeDepth = dot(mid, front);
            visiblePoint ??= at;
            edges.push({ key: part.id, a, b, faded, selected, depth: edgeDepth });
          }
        }
        if (selected && visiblePoint) {
          const centerVisible = !particleCut || StudioParticles.kept(part.center, particleCut);
          selectedTag = {
            label: isolatedActive ? `${part.label} · 仅看此件` : part.label,
            at: centerVisible ? project(add(part.center, shift)) : visiblePoint
          };
        }
      }

      edges.sort((a, b) => a.depth - b.depth);
      for (const { key, a, b, faded, selected, depth } of edges) {
        if (!faded) line(a, b, selected ? '#ffae3878' : '#ff9c3650', selected ? 4.8 : 4.0);
        const lineWidth = faded ? 1.05 : (selected ? 2.25 : 1.9);
        line(a, b, faded ? '#edb36b78' : (selected ? '#fff0ba' : '#ffe092'), lineWidth);
        hitTargets.push({ key, at: a, end: b, depth, radius: lineWidth / 2 });
      }
      if (selectedTag) {
        const [x, y] = selectedTag.at;
        tag(selectedTag.label, [x + 10, y - 10], true);
      }
    }

    function drawMechanism(mechanism) {
      const { topology, kind, legs, center } = mechanism;
      const valid = kind === 'valid';
      const sorted = legs.map((leg, index) => ({ leg, index, depth: dot(leg.base, front) }))
        .sort((a, b) => a.depth - b.depth);
      if (topology === 'delta') {
        const deck = legs.map(({ base: [x, y, z] }) => [x * 1.32, y * 1.32, z]);
        const drawDeck = () => plate(deck, [0, 0, -12], '#425f72');
        if (front[2] <= 0) drawDeck();
        for (const { leg, index } of sorted) {
          const color = colors[index];
          tube(project(leg.base), project(leg.elbow), color, 7);
          const pair = leg.elbowPair.map(project);
          if (valid) leg.mounts.forEach((mount, rod) => {
            tube(pair[rod], project(mount), '#98aebb', 2.4);
          });
          line(pair[0], pair[1], '#b5cedb', 6);
          pair.forEach(endpoint => circle(endpoint, 3, '#162939', '#b5cedb'));
        }
        if (front[2] > 0) drawDeck();
        legs.forEach((leg, index) => circle(project(leg.base), 8, '#263a4a', colors[index]));
        if (!valid) return;
        const mounts = legs.flatMap(leg => leg.mounts).sort((a, b) =>
          Math.atan2(a[1]-center[1], a[0]-center[0]) - Math.atan2(b[1]-center[1], b[0]-center[0]));
        plate(mounts, [0, 0, -9], '#276664');
        mounts.forEach(mount => circle(project(mount), 3.5, '#122b32', '#9fe6d8'));
        const tool = add(center, [0, 0, -24]);
        tube(project(center), project(tool), '#8acfcb', 5);
        circle(project(tool), 4, '#16333c', '#a9efe6');
        const tip = project(tool);
        tag('动平台', [tip[0] + 11, tip[1] + 15], false);
        return;
      }

      plate(mechanism.baseOutline, [0, 0, -12], '#38556a');
      for (const { leg, index } of sorted) {
        const base = project(leg.base), mount = project(leg.mount);
        if (valid) {
          const { barrelEnd, shaftStart } = StewartRobot.legSegments(leg);
          tube(project(shaftStart), mount, '#b6d4df', 3);
          tube(base, project(barrelEnd), colors[index], 6);
        } else {
          line(base, mount, leg.withinStroke ? '#7894a3' : '#ff9b87', 2.8, [5, 5]);
        }
        circle(base, 5.2, '#192e3c', '#bbd3e3');
      }
      if (valid) {
        plate(mechanism.platformOutline, mechanism.rotation.map(row => -11 * row[2]), '#397575');
      } else {
        const outline = mechanism.platformOutline.map(project);
        polygon(outline, '#e8a38a24', '#d89882');
      }
      legs.forEach(leg => circle(project(leg.mount), 4, '#172e3b', leg.withinStroke ? '#a4e1d2' : '#ffad97'));
      const tip = project(center);
      tag(valid ? '动平台' : '请求位姿', [tip[0] + 10, tip[1] + 17], !valid);
    }
  }

  function fit() {
    if (!scene) return;
    if (particleParts?.length) {
      fitPoints(particleParts.flatMap(part => part.points));
      return;
    }
    const points = scene.chains.flatMap(chain => chain.segments.flatMap(s => [s.origin, s.actuator, s.end]));
    for (const {segments} of scene.chains) {
      for (const segment of segments) {
        if (segment.type !== 'P') continue;
        const travel = jointRange(segment) + (scene.platform ? 0 : railAllowance);
        for (const side of [-1,1]) points.push(add(segment.origin,scale(segment.axis,side*travel)));
      }
    }
    if (scene.platform) points.push(...scene.platform.outline);
    if (scene.mechanism) {
      const { legs, baseOutline = [], platformOutline = [] } = scene.mechanism;
      points.push(...baseOutline, ...platformOutline);
      for (const leg of legs) {
        points.push(leg.base);
        if (leg.elbow) points.push(...leg.elbowPair, ...(leg.mounts ?? []));
        if (leg.mount) points.push(leg.mount);
      }
    }
    if (workspace) points.push(...workspace.points);
    fitPoints(points);
  }

  function fitPoints(points) {
    const ranges = [0, 1, 2].map(i => [Math.min(...points.map(p => p[i])), Math.max(...points.map(p => p[i]))]);
    camera.center = ranges.map(([low, high]) => (low + high) / 2);
    camera.radius = Math.max(135, Math.hypot(...ranges.map(([low, high]) => high - low)) * 0.57);
    camera.zoom = 1;
    draw();
  }

  function update(result, shouldFit = false, selection = '', reachable = null, particle = null) {
    scene = result;
    workspace = reachable;
    inspected = selection;
    particleParts = particle?.parts ?? null;
    particleStyle = particle?.style ?? 'surface';
    particleCut = particle?.cut ?? null;
    particleIsolated = Boolean(particle?.isolated && selection);
    if (!particle) {
      cancelAnimationFrame(transition);
      transition = undefined;
      separation = 0;
      particleIsolated = false;
    }
    if (shouldFit) fit();
    else draw();
  }

  function selectParticle(key, isolated = particleIsolated) {
    inspected = key;
    particleIsolated = Boolean(isolated && key);
    draw();
  }

  function setParticleDisplay({ style, cut, isolated = particleIsolated }) {
    particleStyle = style;
    particleCut = cut;
    particleIsolated = Boolean(isolated && inspected);
    draw();
  }

  function setExploded(exploded) {
    cancelAnimationFrame(transition);
    transition = undefined;
    const target = Number(exploded);
    if (reducedMotion.matches) {
      separation = target;
      draw();
      return;
    }
    const from = separation, started = performance.now();
    function frame(now) {
      const progress = Math.min(1, (now - started) / 560);
      const eased = progress * progress * (3 - 2 * progress);
      separation = from + (target - from) * eased;
      draw();
      transition = progress < 1 ? requestAnimationFrame(frame) : undefined;
    }
    transition = requestAnimationFrame(frame);
  }

  function orient(view) {
    if (view === 'fit') { fit(); return; }
    [camera.yaw, camera.pitch] = {
      iso: [0.72, 0.5], front: [0, 0], top: [0, Math.PI / 2]
    }[view];
    draw();
  }

  function pointerDistance(target, { at, end }) {
    if (!end) return Math.hypot(...subtract(target, at));
    const segment = subtract(end, at);
    const lengthSquared = dot(segment, segment);
    const offset = subtract(target, at);
    const along = lengthSquared > 0 ? Math.max(0, Math.min(1, dot(offset, segment) / lengthSquared)) : 0;
    return Math.hypot(...subtract(offset, scale(segment, along)));
  }

  canvas.addEventListener('pointerdown', event => {
    if (!event.isPrimary || event.button !== 0) return;
    canvas.setPointerCapture(event.pointerId);
    drag = { start:[event.clientX,event.clientY], last:[event.clientX,event.clientY], moving:false };
  });
  canvas.addEventListener('pointermove', event => {
    if (!drag || !event.isPrimary) return;
    const current=[event.clientX,event.clientY];
    if(!drag.moving && Math.hypot(...subtract(current,drag.start))<5)return;
    drag.moving=true;
    const [dx,dy]=subtract(current,drag.last);
    camera.yaw+=dx*0.009;
    camera.pitch=Math.max(-1.5,Math.min(1.57,camera.pitch+dy*0.009));
    drag.last=current;
    draw();
  });
  canvas.addEventListener('pointerup', event => {
    if (!drag || !event.isPrimary || drag.moving) return;
    const bounds=canvas.getBoundingClientRect();
    const target=[event.clientX-bounds.left,event.clientY-bounds.top];
    let painted, nearest, nearestDistance = 17;
    for (const hit of hitTargets) {
      const distance = pointerDistance(target, hit);
      // A visible mark painted over another takes priority over proximity to its center.
      if (particleParts && distance <= hit.radius) painted = hit;
      if (distance < nearestDistance || (nearest && distance === nearestDistance && hit.depth > nearest.depth)) {
        nearest = hit;
        nearestDistance = distance;
      }
    }
    const hitKey = (painted ?? nearest)?.key ?? '';
    if (particleParts && particleIsolated && inspected && !hitKey) return;
    (particleParts ? onParticleSelect : onSelect)(hitKey);
  });
  canvas.addEventListener('lostpointercapture', () => drag = undefined);
  function zoomBy(factor) {
    const zoom = Math.max(0.35, Math.min(4, camera.zoom * factor));
    if (zoom === camera.zoom) return;
    camera.zoom = zoom;
    draw();
  }
  canvas.addEventListener('wheel', event => {
    event.preventDefault();
    zoomBy(Math.exp(-event.deltaY * 0.001));
  }, { passive: false });
  canvas.addEventListener('keydown', event => {
    const directions = { ArrowLeft: [-1,0], ArrowRight: [1,0], ArrowUp: [0,1], ArrowDown: [0,-1] };
    const direction = directions[event.key];
    if (!direction) return;
    event.preventDefault();
    camera.yaw += direction[0] * 0.13;
    camera.pitch = Math.max(-1.5, Math.min(1.57, camera.pitch + direction[1] * 0.13));
    draw();
  });
  new ResizeObserver(draw).observe(canvas);
  return { update, orient, zoomBy, setExploded, selectParticle, setParticleDisplay };
}
