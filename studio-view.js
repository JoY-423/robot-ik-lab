/* Studio 3D viewport: Three.js WebGL2 PBR renderer with seamless 2D Canvas fallback for headless/test environments. */
function createStudioView(canvas, onSelect, onParticleSelect) {
  if (typeof THREE !== 'undefined' && typeof StudioModels !== 'undefined') {
    try {
      return createWebGLStudioView(canvas, onSelect, onParticleSelect);
    } catch (err) {
      console.warn('WebGL studio view unavailable, falling back to 2D Canvas:', err);
    }
  }
  return createCanvasStudioView(canvas, onSelect, onParticleSelect);
}

// Frame the entire motion once. Manual orbit and zoom remain live during playback.
function studioDemoCamera(sceneData, workspaceData, particleParts, canvas) {
  const id = sceneData.showcase?.id;
  if (!id || workspaceData || particleParts) return;
  if (id !== 'assembly' && sceneData.engineering?.objects.some(o => o.visible)) return;
  if (id === 'axial') return StudioAxial.framing();
  // [azimuth, elevation, aim in mm, radius, minimum horizontal clearance]
  const camera = {
    'default-4dof': [.47,.31,[106,48,55],184,206],
    'scara-4dof': [.39,.31,[123,0,-55],245,264],
    'ur-6dof': [.97,.24,[104,70,91],164,198],
    'puma-6dof': [.99,.16,[105,75,99],170,204],
    'delta-pick': [.27,.13,[0,0,204],302,314],
    'stewart-sim': [.59,.34,[0,0,117],279,281],
    parallel: [.88,.27,[0,0,44],279,283],
    practice: [.54,.27,[105,0,132],220,216],
    assembly: [.4,.265,[30,0,36],460,510]
  }[id];
  if (!camera) return;
  const [yaw,pitch,center,height,width] = camera;
  const aspect = canvas.clientWidth / Math.max(1,canvas.clientHeight);
  const radius = Math.max(height, width/Math.max(1,aspect)) * (canvas.clientWidth < 485 ? 1.045 : 1);
  return {yaw,pitch,center,radius,zoom:1};
}

function createWebGLStudioView(canvas, onSelect, onParticleSelect) {
  const { add, subtract, scale, jointRange, jointBounds } = RobotStudio;
  let renderer;
  try {
    renderer = new THREE.WebGLRenderer({
      canvas,
      antialias: true,
      alpha: true,
      preserveDrawingBuffer: true
    });
  } catch (e) {
    renderer = new THREE.WebGLRenderer({
      canvas,
      antialias: false,
      alpha: true,
      preserveDrawingBuffer: true
    });
  }
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.16;
  renderer.outputEncoding = THREE.sRGBEncoding;

  const threeScene = new THREE.Scene();
  try {
    threeScene.environment = StudioModels.createSoftboxEnv(renderer);
  } catch (envErr) {
    console.warn('PMREM environment map skipped:', envErr);
  }

  // Lighting: 3-point studio rig
  const hemiLight = new THREE.HemisphereLight(0xdff4ff, 0x162635, 0.72);
  hemiLight.position.set(0, 0, 500);
  threeScene.add(hemiLight);

  const keyLight = new THREE.DirectionalLight(0xfff5e8, 1.35);
  keyLight.position.set(340, -280, 520);
  keyLight.castShadow = true;
  keyLight.shadow.mapSize.set(2048, 2048);
  keyLight.shadow.camera.near = 60;
  keyLight.shadow.camera.far = 1600;
  const sc = 420;
  keyLight.shadow.camera.left = -sc;
  keyLight.shadow.camera.right = sc;
  keyLight.shadow.camera.top = sc;
  keyLight.shadow.camera.bottom = -sc;
  keyLight.shadow.bias = -0.0005;
  threeScene.add(keyLight);

  const rimLight = new THREE.DirectionalLight(0x6de9da, 0.65);
  rimLight.position.set(-360, 320, 260);
  threeScene.add(rimLight);

  // Ground shadow receiver
  const shadowMat = new THREE.ShadowMaterial({ opacity: 0.38 });
  const groundPlane = new THREE.Mesh(new THREE.PlaneGeometry(3600, 3600), shadowMat);
  groundPlane.receiveShadow = true;
  groundPlane.position.z = -0.15;
  threeScene.add(groundPlane);

  const hardware = typeof StudioParts !== 'undefined' && typeof StudioHardware !== 'undefined'
    ? StudioHardware.create() : null;
  if (hardware) threeScene.add(hardware.root);

  // World grid group & content groups
  const gridGroup = new THREE.Group();
  const workspaceGroup = new THREE.Group();
  const modelGroup = new THREE.Group();
  const axialLoads = new THREE.Group();
  const workcell = new THREE.Group();
  threeScene.add(workcell);
  let lastObjects, lastPicked, axialRig, axialStroke;
  const particleGroup = new THREE.Group();
  const ellipsoidGroup = new THREE.Group();
  const gizmoGroup = new THREE.Group();
  const matrixHighlightGroup = new THREE.Group();
  const trailGroup = new THREE.Group();
  const targetMarkerGroup = new THREE.Group();
  threeScene.add(gridGroup, workspaceGroup, modelGroup, particleGroup, ellipsoidGroup, gizmoGroup, matrixHighlightGroup, trailGroup, targetMarkerGroup);

  // Cameras (Z-up)
  const perspCamera = new THREE.PerspectiveCamera(36, 1, 5, 8000);
  perspCamera.up.set(0, 0, 1);
  const orthoCamera = new THREE.OrthographicCamera(-300, 300, 300, -300, -3000, 8000);
  orthoCamera.up.set(0, 0, 1);

  let projectionMode = 'perspective';
  let currentTheme = document.documentElement.dataset.theme === 'light' ? 'light' : 'dark';
  let currentEffector = 'gripper';
  let mats = StudioModels.createMaterials(currentTheme);

  const cameraState = {
    yaw: 0.72,
    pitch: 0.3,
    zoom: 1,
    center: [0, 0, 100],
    radius: 260
  };
  const targetCamera = { ...cameraState, center: cameraState.center.slice() };
  let cameraAnimFrame;

  let sceneData = null;
  let workspaceData = null;
  let inspected = '';
  let particleParts = null;
  let particleStyle = 'surface';
  let particleCut = null;
  let particleIsolated = false;
  let separation = 0;
  let explodeAnimFrame;
  let ellipsoidData = null;
  let gizmoState = { enabled: false, center: null, onDrag: null, activeAxis: '', hoverAxis: '' };
  let matrixHighlightState = { matrix: null, mode: '' };
  let cameraChangeCb = null;
  let trailEnabled = false;
  let trailPoints = [];
  const MAX_TRAIL_POINTS = 260;
  let targetMarkerPos = null;
  const reducedMotion = window.matchMedia('(prefers-reduced-motion: reduce)');

  // Sprite textures for particles
  function makeDiscTexture(soft = false) {
    const c = document.createElement('canvas');
    c.width = 64;
    c.height = 64;
    const g = c.getContext('2d');
    const grad = g.createRadialGradient(32, 32, soft ? 2 : 16, 32, 32, 30);
    if (soft) {
      grad.addColorStop(0, 'rgba(255,255,255,1)');
      grad.addColorStop(0.35, 'rgba(255,255,255,0.65)');
      grad.addColorStop(1, 'rgba(255,255,255,0)');
    } else {
      grad.addColorStop(0, 'rgba(255,255,255,1)');
      grad.addColorStop(0.75, 'rgba(255,255,255,0.95)');
      grad.addColorStop(1, 'rgba(255,255,255,0)');
    }
    g.fillStyle = grad;
    g.fillRect(0, 0, 64, 64);
    return new THREE.CanvasTexture(c);
  }
  const crispSprite = makeDiscTexture(false);
  const softSprite = makeDiscTexture(true);

  // Three releases a shader program when its last material is disposed.
  // Let the current synchronous render bind replacement materials first.
  const retired = new Set();
  function releaseMaterials() {
    for (const material of retired) material.dispose();
    retired.clear();
  }

  function clearGroup(group) {
    while (group.children.length) {
      const child = group.children.pop();
      child.traverse?.(node => {
        if (node.isInstancedMesh) node.dispose();
        if (node.geometry && !node.geometry.userData.scanBuffer) node.geometry.dispose();
        if (node.material && node.material !== shadowMat && !Object.values(mats).includes(node.material) && !mats.accents.includes(node.material)) {
          if (!retired.size) queueMicrotask(releaseMaterials);
          if (Array.isArray(node.material)) node.material.forEach(m => retired.add(m));
          else retired.add(node.material);
        }
      });
    }
  }

  function rebuildGrid() {
    clearGroup(gridGroup);
    const table = sceneData?.engineering?.objects.find(obj => obj.kind === 'table' && obj.visible);
    const light = currentTheme === 'light';
    const isBlue = Boolean(particleParts && particleStyle === 'blueprint');
    const extent = Math.ceil(Math.max(cameraState.radius * 1.9, 350) / 50) * 50;
    const step = extent > 700 ? 100 : 50;
    const positions = [];
    const colors = [];
    const majorCol = new THREE.Color(isBlue ? (light ? 0x7cb8e2 : 0x2c6c94) : light ? 0xb8c8d8 : 0x263c4d);
    const xCol = new THREE.Color(light ? 0xd97777 : 0x6b4752);
    const yCol = new THREE.Color(light ? 0x4ea377 : 0x3b665d);

    for (let t = -extent; t <= extent; t += step) {
      const cX = t === 0 ? xCol : majorCol;
      positions.push(-extent, t, 0, extent, t, 0);
      colors.push(cX.r, cX.g, cX.b, cX.r, cX.g, cX.b);
      const cY = t === 0 ? yCol : majorCol;
      positions.push(t, -extent, 0, t, extent, 0);
      colors.push(cY.r, cY.g, cY.b, cY.r, cY.g, cY.b);
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    g.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
    const mat = new THREE.LineBasicMaterial({
      vertexColors: true,
      transparent: true,
      opacity: table ? (light ? 0.7 : 0.31) : particleParts ? (isBlue ? 0.72 : 0.35)
        : light ? .65 : .32
    });
    const grid = new THREE.LineSegments(g, mat);
    if (table) grid.position.z = table.pos[2] - 0.2;
    else if (hardware && !particleParts) grid.position.z = StudioHardware.floor(sceneData);
    groundPlane.position.z = grid.position.z - .15;
    gridGroup.add(grid);

    // Small world origin axes
    const origin = new THREE.Vector3(0, 0, 0.5);
    gridGroup.add(new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), origin, 48, 0xf2796b, 9, 5));
    gridGroup.add(new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), origin, 48, 0x6ce09a, 9, 5));
    gridGroup.add(new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), origin, 48, 0x6fa8ff, 9, 5));
  }

  function rebuildWorkspace() {
    clearGroup(workspaceGroup);
    if (!workspaceData || particleParts) return;
    if (workspaceData.kind === 'parallel-lift' && workspaceData.points.length === 2) {
      const pts = workspaceData.points.map(p => new THREE.Vector3(...p));
      const g = new THREE.BufferGeometry().setFromPoints(pts);
      const l = new THREE.Line(g, new THREE.LineDashedMaterial({ color: 0x74e8d4, dashSize: 6, gapSize: 5 }));
      l.computeLineDistances();
      workspaceGroup.add(l);
      return;
    }
    if (!workspaceData.points?.length) return;
    const pts = workspaceData.points;
    let minZ = Infinity, maxZ = -Infinity;
    for (const p of pts) {
      if (p[2] < minZ) minZ = p[2];
      if (p[2] > maxZ) maxZ = p[2];
    }
    const span = Math.max(1e-5, maxZ - minZ);
    const pos = new Float32Array(pts.length * 3);
    const col = new Float32Array(pts.length * 3);
    const lowC = new THREE.Color(currentTheme === 'light' ? 0x2563eb : 0x6c9bf5);
    const midC = new THREE.Color(currentTheme === 'light' ? 0x0d9488 : 0x5ed6cc);
    const hiC = new THREE.Color(currentTheme === 'light' ? 0x16a34a : 0x9ceea8);
    const tmp = new THREE.Color();

    for (let i = 0; i < pts.length; i++) {
      const [x, y, z] = pts[i];
      pos[i * 3] = x;
      pos[i * 3 + 1] = y;
      pos[i * 3 + 2] = z;
      const t = (z - minZ) / span;
      if (t < 0.5) tmp.lerpColors(lowC, midC, t * 2);
      else tmp.lerpColors(midC, hiC, (t - 0.5) * 2);
      col[i * 3] = tmp.r;
      col[i * 3 + 1] = tmp.g;
      col[i * 3 + 2] = tmp.b;
    }
    const geom = new THREE.BufferGeometry();
    geom.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    geom.setAttribute('color', new THREE.BufferAttribute(col, 3));
    const mat = new THREE.PointsMaterial({
      size: workspaceData.kind === 'serial-samples' ? 5.2 : 6.2,
      map: crispSprite,
      vertexColors: true,
      transparent: true,
      opacity: currentTheme === 'light' ? 0.52 : 0.55,
      depthWrite: false
    });
    workspaceGroup.add(new THREE.Points(geom, mat));
  }

  let particleFilmRig;
  function surfaceSamples(result) {
    if (!hardware || typeof StudioSurface === 'undefined') return;
    if (result.axial && currentEffector === 'laser' && typeof AxialMeshes !== 'undefined') {
      particleFilmRig ??= StudioAxial.build(result.axial);
      particleFilmRig.pose(result.axial,'');
      return StudioSurface.sample(particleFilmRig.root);
    }
    hardware.update(result,currentEffector,'');
    return StudioSurface.sample(hardware.root);
  }

  function rebuildModels() {
    if (hardware) hardware.root.visible = false;
    const { objects, picked } = sceneData?.engineering || {};
    if (objects !== lastObjects || picked !== lastPicked) {
      clearGroup(workcell);
      objects?.forEach((obj, i) => {
        if (obj.visible) workcell.add(StudioModels.buildWorkpiece(obj, i, i === picked));
      });
      lastObjects = objects;
      lastPicked = picked;
    }
    if (sceneData?.axial && !particleParts && currentEffector === 'laser'
        && !sceneData.engineering?.tube && typeof AxialMeshes !== 'undefined') {
      if (!axialRig) {
        clearGroup(modelGroup);
        axialRig = StudioAxial.build(sceneData.axial);
        modelGroup.add(axialRig.root, axialLoads);
      }
      axialRig.pose(sceneData.axial, inspected);
      clearGroup(axialLoads);
      if (sceneData.engineering?.arrows) StudioModels.showLoads(axialLoads, sceneData.engineering.arrows);
      return;
    }
    axialRig = undefined;
    clearGroup(modelGroup);
    if (!sceneData || particleParts) return;
    if (hardware) {
      hardware.update(sceneData, currentEffector, inspected);
      hardware.root.visible = true;
      modelGroup.add(StudioHardware.guides(sceneData, currentTheme, inspected, mats));
      return;
    }
    const opts = { theme: currentTheme, effector: currentEffector };
    if (sceneData.mechanism) {
      const built = sceneData.mechanism.topology === 'delta'
        ? StudioModels.buildDelta(sceneData.mechanism, mats, opts)
        : StudioModels.buildStewart(sceneData.mechanism, mats, opts);
      modelGroup.add(built);
    } else {
      modelGroup.add(StudioModels.buildSerialAndParallel(sceneData, mats, inspected, opts));
    }
  }

  // A continuous cut changes the number of visible points and edges every
  // frame. Reuse their GPU buffers until the underlying robot pose changes.
  const scanBuffers = new Map();
  function scanGeometry(key, positions, colors) {
    let g = scanBuffers.get(key);
    if (!g || g.attributes.position.array.length < positions.length) {
      g?.dispose();
      g = new THREE.BufferGeometry();
      const capacity = 3 * 2 ** Math.ceil(Math.log2(positions.length / 3));
      const attribute = () => new THREE.BufferAttribute(new Float32Array(capacity), 3)
        .setUsage(THREE.DynamicDrawUsage);
      g.setAttribute('position', attribute());
      if (colors) g.setAttribute('color', attribute());
      g.userData.scanBuffer = true;
      scanBuffers.set(key, g);
    }
    function write(attr, values) {
      attr.array.set(values);
      attr.updateRange.count = values.length;
      attr.needsUpdate = true;
    }
    write(g.attributes.position, positions);
    if (colors) write(g.attributes.color, colors);
    g.setDrawRange(0, positions.length / 3);
    g.boundingSphere = null;
    return g;
  }

  function rebuildParticles() {
    clearGroup(particleGroup);
    const hasParticles = Boolean(particleParts);
    const table = sceneData?.engineering?.objects.some(item => item.visible && item.kind === 'table');
    groundPlane.visible = !hasParticles && !table;
    if (!particleParts) return;
    const light = currentTheme === 'light';
    const isolatedActive = Boolean(particleIsolated && inspected);
    const activeParts = isolatedActive ? particleParts.filter(p => p.id === inspected) : particleParts;

    // Global cutaway reference frame (kept visible even when exploded, slightly translucent)
    if (particleCut && particleCut.ranges) {
      const { axis, value, ranges } = particleCut;
      const [u, v] = [0, 1, 2].filter(i => i !== axis);
      const pad = 16;
      const corners = [[0, 0], [1, 0], [1, 1], [0, 1]].map(([i, j]) => {
        const c = [0, 0, 0];
        c[axis] = value;
        c[u] = ranges[u][i] + (i ? pad : -pad);
        c[v] = ranges[v][j] + (j ? pad : -pad);
        return new THREE.Vector3(...c);
      });
      const frameLoop = scanGeometry('plane-frame', [...corners, corners[0]].flatMap(p => p.toArray()));
      particleGroup.add(new THREE.Line(frameLoop, new THREE.LineBasicMaterial({
        color: particleStyle === 'blueprint' ? (light ? 0x0284c7 : 0x5cc8ff) : (light ? 0xb45309 : 0xffd48a),
        transparent: true,
        opacity: separation > 0 ? 0.5 : 0.88
      })));
      // Translucent cutting plane quad
      const quadGeom = scanGeometry('plane', [0,1,2,0,2,3].flatMap(i => corners[i].toArray()));
      particleGroup.add(new THREE.Mesh(quadGeom, new THREE.MeshBasicMaterial({
        color: particleStyle === 'blueprint' ? (light ? 0x0284c7 : 0x38bdf8) : (light ? 0xd97706 : 0xe9b76a),
        transparent: true,
        opacity: separation > 0 ? (light ? 0.07 : 0.05) : (light ? 0.13 : 0.1),
        side: THREE.DoubleSide,
        depthWrite: false
      })));
    }

    for (const part of activeParts) {
      const selected = part.id === inspected;
      const faded = !isolatedActive && Boolean(inspected) && !selected;
      const partObj = new THREE.Group();
      partObj.userData.offset = part.separation;

      // Assembly guide line when exploded
      if (!faded) {
        const gLine = new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(),
          new THREE.Vector3(...part.separation)
        ]);
        const guide = new THREE.Line(gLine, new THREE.LineDashedMaterial({
          color: selected ? (light ? 0xb45309 : 0xffd782) : (light ? 0x33658a : 0x6ea6c4),
          dashSize: 4,
          gapSize: 4,
          transparent: true,
          opacity: light ? 0.65 : 0.45
        }));
        guide.computeLineDistances();
        guide.position.set(...part.center);
        partObj.userData.guide = guide;
        particleGroup.add(guide);
      }

      const positions = [];
      const colors = [];
      const isNebula = particleStyle === 'nebula';
      const isBlue = particleStyle === 'blueprint';
      const baseColor = new THREE.Color(selected ? (light ? '#c2410c' : '#ffe6a3') : part.color);
      if (light && !selected) {
        if (isBlue) baseColor.setHex(0x0369a1);
        else if (isNebula) baseColor.offsetHSL(0.02, 0.24, -0.32);
        else baseColor.offsetHSL(0, 0.14, -0.22);
      }
      const cutColor = new THREE.Color(light ? '#b45309' : '#ffe08a');

      for (let i = 0; i < part.points.length; i++) {
        const pt = part.points[i];
        if (particleCut && !StudioParticles.kept(pt, particleCut)) continue;
        positions.push(pt[0], pt[1], pt[2]);
        const nearCut = particleCut && Math.abs(pt[particleCut.axis] - particleCut.value) < 4.5;
        const c = nearCut ? cutColor : baseColor;
        const brightness = nearCut || isNebula || light ? 1 : part.shading?.[i] ?? 1;
        colors.push(c.r*brightness, c.g*brightness, c.b*brightness);
      }

      if (positions.length) {
        const pg = scanGeometry('points-' + part.id, positions, colors);
        const styleId = isNebula ? 2 : isBlue ? 1 : 0;
        const pMat = new THREE.ShaderMaterial({
          uniforms: {
            uSize: { value: (isNebula ? (selected ? 12.0 : 9.4) : isBlue ? (selected ? 6.0 : 4.5) : (selected ? 7.8 : 6.2))
              * (part.shading ? (isNebula ? .66 : isBlue ? .61 : .88) : 1) },
            uOpacity: { value: faded ? (light ? 0.18 : 0.14) : (isNebula ? (light ? 0.88 : 0.72) : isBlue ? (light ? 0.90 : 0.80) : 0.96) },
            uStyle: { value: styleId },
            uLight: { value: light ? 1 : 0 },
            uPixelRatio: { value: Math.min(window.devicePixelRatio || 1, 2) }
          },
          vertexShader: `
            uniform float uSize;
            uniform float uPixelRatio;
            varying vec3 vColor;
            void main() {
              vColor = color;
              vec4 mvPos = modelViewMatrix * vec4(position, 1.0);
              float persp = projectionMatrix[3][3] > 0.5 ? 1.0 : clamp(380.0 / max(40.0, -mvPos.z), 0.45, 2.2);
              gl_PointSize = uSize * uPixelRatio * persp;
              gl_Position = projectionMatrix * mvPos;
            }
          `,
          fragmentShader: `
            uniform float uOpacity;
            uniform int uStyle;
            uniform int uLight;
            varying vec3 vColor;
            void main() {
              vec2 uv = gl_PointCoord * 2.0 - 1.0;
              float r2 = dot(uv, uv);
              if (r2 > 1.0) discard;
              float r = sqrt(r2);
              vec3 col = vColor;
              float alpha = uOpacity;
              if (uStyle == 2) {
                float glow = exp(-r2 * 2.6);
                if (uLight == 1) {
                  col = mix(vColor * 1.15, vColor * 0.42, glow * 0.65);
                  alpha *= clamp(glow * 1.15, 0.0, 1.0);
                } else {
                  col = mix(vColor, vec3(1.0), glow * 0.42);
                  alpha *= glow;
                }
              } else if (uStyle == 1) {
                float ring = smoothstep(0.45, 0.72, r) * (1.0 - smoothstep(0.84, 1.0, r));
                float core = 1.0 - smoothstep(0.0, 0.48, r);
                alpha *= max(ring * 0.95, core * (uLight == 1 ? 0.72 : 0.55));
              } else {
                vec3 n = vec3(uv.x, -uv.y, sqrt(max(0.0, 1.0 - r2)));
                float diff = clamp(dot(n, normalize(vec3(0.42, 0.52, 0.75))), 0.25, 1.0);
                float spec = pow(clamp(dot(n, normalize(vec3(0.28, 0.35, 0.88))), 0.0, 1.0), 14.0);
                col = vColor * (0.48 + 0.62 * diff) + vec3(uLight == 1 ? 0.16 : 0.22) * spec;
                alpha *= 1.0 - smoothstep(0.82, 1.0, r);
              }
              gl_FragColor = vec4(col, alpha);
            }
          `,
          vertexColors: true,
          transparent: true,
          blending: (isNebula && !light) ? THREE.AdditiveBlending : THREE.NormalBlending,
          depthWrite: (!isNebula || light) && !faded
        });
        const ptsMesh = new THREE.Points(pg, pMat);
        ptsMesh.userData.pickKey = part.id;
        partObj.add(ptsMesh);
      }

      // Blueprint CAD edges
      if (particleStyle === 'blueprint' && part.wires?.length) {
        const wirePos = [];
        for (const [wA, wB] of part.wires) {
          const clipped = StudioParticles.clipSegment(wA, wB, particleCut);
          if (!clipped) continue;
          const [a,b] = clipped;
          wirePos.push(a[0], a[1], a[2], b[0], b[1], b[2]);
        }
        if (wirePos.length) {
          const wg = scanGeometry('edges-' + part.id, wirePos);
          const wLines = new THREE.LineSegments(wg, new THREE.LineBasicMaterial({
            color: selected ? (light ? 0xc2410c : 0xffe8ad) : (light ? 0x0369a1 : 0x5cd6ff),
            transparent: true,
            opacity: faded ? 0.15 : part.shading ? .48 : (light ? 0.88 : 0.78)
          }));
          wLines.userData.pickKey = part.id;
          partObj.add(wLines);
        }
      }

      // Golden cutaway section edges
      if (particleCut) {
        const secPos = [];
        for (const [a, b] of StudioParticles.section(part, particleCut)) {
          secPos.push(a[0], a[1], a[2], b[0], b[1], b[2]);
        }
        if (secPos.length) {
          const sg = scanGeometry('section-' + part.id, secPos);
          const sLines = new THREE.LineSegments(sg, new THREE.LineBasicMaterial({
            color: selected ? (light ? 0x9a3412 : 0xfff0ba) : (light ? 0xb45309 : 0xffd578),
            transparent: true,
            opacity: faded ? 0.32 : 1
          }));
          sLines.userData.pickKey = part.id;
          partObj.add(sLines);

          // Only cap simple teaching primitives. A fan across an assembly
          // would seal through-bores and bridge gaps between separated rods.
          if (!part.section && secPos.length >= 18) {
            let cx = 0, cy = 0, cz = 0;
            const nPts = secPos.length / 3;
            for (let k = 0; k < secPos.length; k += 3) {
              cx += secPos[k]; cy += secPos[k + 1]; cz += secPos[k + 2];
            }
            cx /= nPts; cy /= nPts; cz /= nPts;
            const capVerts = [];
            for (let k = 0; k < secPos.length; k += 6) {
              capVerts.push(cx, cy, cz, secPos[k], secPos[k + 1], secPos[k + 2], secPos[k + 3], secPos[k + 4], secPos[k + 5]);
            }
            const capGeo = new THREE.BufferGeometry();
            capGeo.setAttribute('position', new THREE.Float32BufferAttribute(capVerts, 3));
            const capMesh = new THREE.Mesh(capGeo, new THREE.MeshBasicMaterial({
              color: selected ? (light ? 0xc2410c : 0xffe49e) : (light ? 0xd97706 : 0xf4b961),
              transparent: true,
              opacity: faded ? 0.08 : (light ? 0.30 : 0.24),
              side: THREE.DoubleSide,
              depthWrite: false
            }));
            capMesh.userData.pickKey = part.id;
            partObj.add(capMesh);
          }
        }
      }

      particleGroup.add(partObj);
    }
    positionParticles();
  }

  // Exploding an assembly is a rigid translation. Keep the point buffers,
  // edge buffers and cut contours intact throughout the transition.
  function positionParticles() {
    for (const obj of particleGroup.children) {
      const {offset,guide} = obj.userData;
      if (!offset) continue;
      obj.position.set(...offset).multiplyScalar(separation);
      if (guide) {
        guide.visible = separation > .03;
        guide.scale.setScalar(separation);
      }
    }
  }

  function activeCamera() {
    return projectionMode === 'ortho' ? orthoCamera : perspCamera;
  }

  function updateCameraMatrices(width, height) {
    const aspect = width / Math.max(1, height);
    const { yaw, pitch, zoom, center } = cameraState;
    const radius = cameraState.radius * (1 + .36 * separation);
    const dist = (radius * 2.85) / zoom / Math.min(1, aspect);
    perspCamera.far = Math.max(8000, dist + 3 * radius);
    orthoCamera.far = perspCamera.far;
    const cp = Math.cos(pitch), sp = Math.sin(pitch);
    const cx = center[0] + dist * Math.sin(yaw) * cp;
    const cy = center[1] - dist * Math.cos(yaw) * cp;
    const cz = center[2] + dist * sp;

    perspCamera.aspect = aspect;
    perspCamera.position.set(cx, cy, cz);
    perspCamera.lookAt(center[0], center[1], center[2]);
    perspCamera.updateProjectionMatrix();

    const halfH = (radius * 1.15) / zoom / Math.min(1, aspect);
    orthoCamera.left = -halfH * aspect;
    orthoCamera.right = halfH * aspect;
    orthoCamera.top = halfH;
    orthoCamera.bottom = -halfH;
    orthoCamera.position.set(cx, cy, cz);
    orthoCamera.lookAt(center[0], center[1], center[2]);
    orthoCamera.updateProjectionMatrix();
    if (cameraChangeCb) cameraChangeCb({ yaw, pitch });
  }

  function renderFrame() {
    const rect = canvas.getBoundingClientRect();
    const width = rect.width || canvas.clientWidth || 640;
    const height = rect.height || canvas.clientHeight || 460;
    if (width === 0 || height === 0) return;
    const ratio = renderer.getPixelRatio();
    if (canvas.width !== Math.floor(width * ratio) || canvas.height !== Math.floor(height * ratio)) {
      renderer.setSize(width, height, false);
    }
    updateCameraMatrices(width, height);
    renderer.render(threeScene, activeCamera());
  }

  function animateCameraToTarget() {
    cancelAnimationFrame(cameraAnimFrame);
    if (reducedMotion.matches) {
      Object.assign(cameraState, targetCamera, { center: targetCamera.center.slice() });
      renderFrame();
      return;
    }
    const start = { ...cameraState, center: cameraState.center.slice() };
    const t0 = performance.now();
    const dur = 340;
    function step(now) {
      const p = Math.min(1, (now - t0) / dur);
      const e = 1 - Math.pow(1 - p, 3);
      cameraState.yaw = start.yaw + (targetCamera.yaw - start.yaw) * e;
      cameraState.pitch = start.pitch + (targetCamera.pitch - start.pitch) * e;
      cameraState.zoom = start.zoom + (targetCamera.zoom - start.zoom) * e;
      cameraState.radius = start.radius + (targetCamera.radius - start.radius) * e;
      for (let i = 0; i < 3; i++) {
        cameraState.center[i] = start.center[i] + (targetCamera.center[i] - start.center[i]) * e;
      }
      renderFrame();
      if (p < 1) cameraAnimFrame = requestAnimationFrame(step);
      else cameraAnimFrame = undefined;
    }
    cameraAnimFrame = requestAnimationFrame(step);
  }

  function fit(animate = false) {
    if (!sceneData) return;
    const framing = studioDemoCamera(sceneData,workspaceData,particleParts,canvas);
    if (framing) {
      cancelAnimationFrame(cameraAnimFrame);
      Object.assign(targetCamera, framing);
      if (animate) animateCameraToTarget();
      else {
        Object.assign(cameraState, targetCamera, { center: targetCamera.center.slice() });
        rebuildGrid();
        renderFrame();
      }
      return;
    }
    let points = [];
    if (particleParts?.length) {
      points = particleParts.flatMap(p => p.points);
    } else {
      points = sceneData.chains.flatMap(chain => chain.segments.flatMap(s => [s.origin, s.actuator, s.end]));
      for (const { segments } of sceneData.chains) {
        for (const segment of segments) {
          if (segment.type !== 'P') continue;
          const [segLo, segHi] = jointBounds(segment);
          const pad = sceneData.platform ? 0 : 18;
          points.push(
            add(segment.origin, scale(segment.axis, segLo - pad)),
            add(segment.origin, scale(segment.axis, segHi + pad))
          );
        }
      }
      if (sceneData.platform) points.push(...sceneData.platform.outline);
      if (hardware?.root.visible && !sceneData.mechanism && !sceneData.platform) {
        const bounds = new THREE.Box3().setFromObject(hardware.root);
        if (!bounds.isEmpty()) points.push(bounds.min.toArray(),bounds.max.toArray());
      }
      if (sceneData.mechanism) {
        const { legs, baseOutline = [], platformOutline = [] } = sceneData.mechanism;
        points.push(...baseOutline, ...platformOutline);
        for (const leg of legs) {
          points.push(leg.base);
          if (leg.elbow) points.push(...leg.elbowPair, ...(leg.mounts ?? []));
          if (leg.mount) points.push(leg.mount);
        }
      }
      if (workspaceData?.points?.length) points.push(...workspaceData.points);
      for (const obj of sceneData.engineering?.objects || []) if (obj.visible) points.push(...Engineering.corners(obj));
    }
    if (!points.length) return;
    const ranges = [0, 1, 2].map(i => [Math.min(...points.map(p => p[i])), Math.max(...points.map(p => p[i]))]);
    targetCamera.center = ranges.map(([lo, hi]) => (lo + hi) / 2);
    if (sceneData.engineering?.objects.some(o => o.visible)) {
      // A bounding-box diagonal overestimates the extent of a sparse arm and its reach cloud.
      const [cx, cy, cz] = targetCamera.center;
      const radius = points.reduce((r, [x,y,z]) => Math.max(r, Math.hypot(x-cx, y-cy, z-cz)), 0);
      targetCamera.radius = Math.max(140, radius * (canvas.clientWidth > canvas.clientHeight * 1.15 ? .91 : 1.07));
    } else {
      targetCamera.radius = Math.max(140, Math.hypot(...ranges.map(([lo, hi]) => hi - lo)) * 0.56);
    }
    targetCamera.zoom = 1;
    if (animate) {
      animateCameraToTarget();
    } else {
      cameraState.center = targetCamera.center.slice();
      cameraState.radius = targetCamera.radius;
      cameraState.zoom = 1;
      rebuildGrid();
      renderFrame();
    }
  }

  function update(result, shouldFit = false, selection = '', reachable = null, particle = null) {
    const workspaceChanged = workspaceData !== reachable || Boolean(particleParts) !== Boolean(particle);
    const gridChanged = sceneData?.engineering?.objects !== result.engineering?.objects
      || Boolean(particleParts) !== Boolean(particle) || particleStyle !== (particle?.style ?? 'surface');
    sceneData = result;
    workspaceData = reachable;
    inspected = selection;
    if (particleParts && particleParts !== particle?.parts) {
      for (const g of scanBuffers.values()) g.dispose();
      scanBuffers.clear();
    }
    particleParts = particle?.parts ?? null;
    particleStyle = particle?.style ?? 'surface';
    particleCut = particle?.cut ?? null;
    particleIsolated = Boolean(particle?.isolated && selection);
    if (!particle) {
      cancelAnimationFrame(explodeAnimFrame);
      explodeAnimFrame = undefined;
      separation = 0;
      particleIsolated = false;
    }
    rebuildModels();
    if (sceneData.axialStroke || axialStroke) rebuildTrail();
    if (workspaceChanged) rebuildWorkspace();
    rebuildParticles();
    if (shouldFit) fit(false);
    else {
      if (gridChanged) rebuildGrid();
      renderFrame();
    }
  }

  function selectParticle(key, isolated = particleIsolated) {
    inspected = key;
    particleIsolated = Boolean(isolated && key);
    rebuildParticles();
    renderFrame();
  }

  function setParticleDisplay({ style, cut, isolated = particleIsolated }) {
    const gridChanged = particleStyle !== style;
    particleStyle = style;
    particleCut = cut;
    particleIsolated = Boolean(isolated && inspected);
    if (gridChanged) rebuildGrid();
    rebuildParticles();
    renderFrame();
  }

  function setExploded(exploded) {
    cancelAnimationFrame(explodeAnimFrame);
    explodeAnimFrame = undefined;
    const target = Number(exploded);
    if (reducedMotion.matches) {
      separation = target;
      positionParticles();
      renderFrame();
      return;
    }
    const from = separation, started = performance.now();
    function frame(now) {
      const p = Math.min(1, (now - started) / 520);
      const eased = p * p * (3 - 2 * p);
      separation = from + (target - from) * eased;
      positionParticles();
      renderFrame();
      explodeAnimFrame = p < 1 ? requestAnimationFrame(frame) : undefined;
    }
    explodeAnimFrame = requestAnimationFrame(frame);
  }

  function orient(view) {
    if (view === 'fit') { fit(true); return; }
    const presets = {
      iso: [0.72, 0.5],
      front: [0, 0.02],
      back: [Math.PI, 0.02],
      right: [Math.PI / 2, 0.02],
      left: [-Math.PI / 2, 0.02],
      top: [0, 1.54],
      bottom: [0, -1.52]
    };
    if (!presets[view]) return;
    [targetCamera.yaw, targetCamera.pitch] = presets[view];
    targetCamera.center = cameraState.center.slice();
    targetCamera.radius = cameraState.radius;
    targetCamera.zoom = cameraState.zoom;
    animateCameraToTarget();
  }

  function zoomBy(factor) {
    const z = Math.max(0.35, Math.min(5, cameraState.zoom * factor));
    cameraState.zoom = targetCamera.zoom = z;
    renderFrame();
  }

  function setTheme(theme) {
    currentTheme = theme === 'light' ? 'light' : 'dark';
    mats = StudioModels.createMaterials(currentTheme);
    shadowMat.opacity = currentTheme === 'light' ? 0.20 : 0.38;
    hemiLight.intensity = currentTheme === 'light' ? 0.95 : 0.72;
    rebuildGrid();
    rebuildModels();
    rebuildParticles();
    rebuildWorkspace();
    rebuildEllipsoid();
    rebuildGizmo();
    rebuildMatrixHighlight();
    rebuildTrail();
    rebuildTargetMarker();
    renderFrame();
  }

  function setEffector(type) {
    currentEffector = type || 'gripper';
    rebuildModels();
    renderFrame();
  }

  function setProjection(mode) {
    projectionMode = mode === 'ortho' ? 'ortho' : 'perspective';
    renderFrame();
  }

  function rebuildEllipsoid() {
    clearGroup(ellipsoidGroup);
    if (!ellipsoidData || particleParts) return;
    ellipsoidGroup.add(StudioModels.buildManipulabilityEllipsoid(ellipsoidData, currentTheme));
  }

  function setEllipsoid(data) {
    if (!data && !ellipsoidData) return;
    ellipsoidData = data || null;
    rebuildEllipsoid();
  }

  function rebuildGizmo() {
    clearGroup(gizmoGroup);
    if (!gizmoState.enabled || !gizmoState.center || particleParts) return;
    const hot = gizmoState.activeAxis || gizmoState.hoverAxis;
    gizmoGroup.add(StudioModels.buildTranslationGizmo(gizmoState.center, hot));
  }

  function setGizmo(enabled, center, onDrag) {
    if (!enabled && !gizmoState.enabled) return;
    gizmoState.enabled = Boolean(enabled);
    gizmoState.center = center ? center.slice() : null;
    if (typeof onDrag === 'function') gizmoState.onDrag = onDrag;
    rebuildGizmo();
  }

  function rebuildMatrixHighlight() {
    clearGroup(matrixHighlightGroup);
    if (!matrixHighlightState.matrix || !matrixHighlightState.mode || particleParts) return;
    matrixHighlightGroup.add(StudioModels.buildMatrixHighlight(matrixHighlightState.matrix, matrixHighlightState.mode));
  }

  function setMatrixHighlight(matrix, mode) {
    if (!mode && !matrixHighlightState.mode) return;
    matrixHighlightState = { matrix: matrix || null, mode: mode || '' };
    rebuildMatrixHighlight();
    renderFrame();
  }

  function onCameraChange(cb) {
    cameraChangeCb = typeof cb === 'function' ? cb : null;
    if (cameraChangeCb) cameraChangeCb({ yaw: cameraState.yaw, pitch: cameraState.pitch });
  }

  function rebuildTrail() {
    if (trailEnabled && sceneData?.axialStroke && !particleParts) {
      if (!axialStroke) {
        clearGroup(trailGroup);
        axialStroke = StudioAxial.buildStroke(softSprite, MAX_TRAIL_POINTS);
        trailGroup.add(axialStroke.root);
      }
      axialStroke.draw(sceneData.axialStroke, sceneData.showcase?.id === 'puma-6dof' ? .56 : 1);
      return;
    }
    axialStroke = undefined;
    clearGroup(trailGroup);
    if (!trailEnabled || trailPoints.length < 2 || particleParts) return;
    const n = trailPoints.length;
    const positions = new Float32Array(n * 3);
    const colors = new Float32Array(n * 3);
    const cStart = new THREE.Color(currentTheme === 'light' ? 0x0284c7 : 0x38bdf8);
    const cEnd = new THREE.Color(currentTheme === 'light' ? 0xd97706 : 0x78e5d1);
    const tmp = new THREE.Color();
    for (let i = 0; i < n; i++) {
      const p = trailPoints[i];
      positions[i * 3] = p[0];
      positions[i * 3 + 1] = p[1];
      positions[i * 3 + 2] = p[2];
      tmp.copy(cStart).lerp(cEnd, i / Math.max(1, n - 1));
      colors[i * 3] = tmp.r;
      colors[i * 3 + 1] = tmp.g;
      colors[i * 3 + 2] = tmp.b;
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    const mat = new THREE.LineBasicMaterial({
      vertexColors: true,
      transparent: true,
      opacity: currentTheme === 'light' ? 0.92 : 0.88
    });
    trailGroup.add(new THREE.Line(geo, mat));
  }

  function setTrailEnabled(enabled) {
    trailEnabled = Boolean(enabled);
    rebuildTrail();
    renderFrame();
  }

  function pushTrailPoint(pos) {
    if (!trailEnabled || !pos) return;
    const last = trailPoints[trailPoints.length - 1];
    if (last && Math.hypot(pos[0] - last[0], pos[1] - last[1], pos[2] - last[2]) < 1.8) return;
    trailPoints.push([pos[0], pos[1], pos[2]]);
    if (trailPoints.length > MAX_TRAIL_POINTS) trailPoints.shift();
    rebuildTrail();
  }

  function clearTrail() {
    trailPoints = [];
    axialStroke = undefined;
    if (sceneData) delete sceneData.axialStroke;
    clearGroup(trailGroup);
    renderFrame();
  }

  function rebuildTargetMarker() {
    clearGroup(targetMarkerGroup);
    if (!targetMarkerPos || particleParts) return;
    const g = new THREE.Group();
    g.position.set(targetMarkerPos[0], targetMarkerPos[1], targetMarkerPos[2]);
    const sphere = new THREE.Mesh(
      new THREE.SphereGeometry(5.5, 18, 14),
      new THREE.MeshStandardMaterial({
        color: 0xf87171,
        emissive: 0xef4444,
        emissiveIntensity: 0.45,
        roughness: 0.25,
        metalness: 0.5
      })
    );
    const ring = new THREE.Mesh(
      new THREE.RingGeometry(8.5, 10.5, 32),
      new THREE.MeshBasicMaterial({ color: 0xfca5a5, side: THREE.DoubleSide, transparent: true, opacity: 0.85 })
    );
    g.add(sphere, ring);
    targetMarkerGroup.add(g);
  }

  function setTargetMarker(pos) {
    targetMarkerPos = pos ? [pos[0], pos[1], pos[2]] : null;
    rebuildTargetMarker();
    renderFrame();
  }

  function exportPNG() {
    renderFrame();
    return canvas.toDataURL('image/png');
  }

  // Pointer & Touch interaction (Orbit, Pan, Pinch-to-Zoom, Raycast Pick)
  const raycaster = new THREE.Raycaster();
  raycaster.params.Points.threshold = 12;
  raycaster.params.Line.threshold = 8;
  const activePointers = new Map();
  let drag = null;
  let pinchDist = 0;

  function panByPixels(dx, dy) {
    const rect = canvas.getBoundingClientRect();
    const scaleFactor = (cameraState.radius * 2.2) / (cameraState.zoom * Math.max(1, rect.height));
    const { yaw, pitch } = cameraState;
    const right = [Math.cos(yaw), Math.sin(yaw), 0];
    const up = [-Math.sin(yaw) * Math.sin(pitch), Math.cos(yaw) * Math.sin(pitch), Math.cos(pitch)];
    for (let i = 0; i < 3; i++) {
      cameraState.center[i] -= right[i] * dx * scaleFactor - up[i] * dy * scaleFactor;
    }
    targetCamera.center = cameraState.center.slice();
  }

  function projectRayOnAxis(ray, axisOrigin, axisDir) {
    const w0 = new THREE.Vector3().subVectors(axisOrigin, ray.origin);
    const a = axisDir.dot(axisDir);
    const b = axisDir.dot(ray.direction);
    const c = ray.direction.dot(ray.direction);
    const d = axisDir.dot(w0);
    const e = ray.direction.dot(w0);
    const denom = a * c - b * b;
    if (Math.abs(denom) < 1e-6) return 0;
    return (b * e - c * d) / denom;
  }

  canvas.addEventListener('contextmenu', e => e.preventDefault());

  canvas.addEventListener('pointerdown', event => {
    activePointers.set(event.pointerId, [event.clientX, event.clientY]);
    canvas.setPointerCapture(event.pointerId);
    if (activePointers.size === 2) {
      const pts = [...activePointers.values()];
      pinchDist = Math.hypot(pts[0][0] - pts[1][0], pts[0][1] - pts[1][1]);
      drag = null;
      return;
    }
    if (event.isPrimary) {
      if (gizmoState.enabled && gizmoState.center && !particleParts && event.button === 0 && !event.shiftKey) {
        const rect = canvas.getBoundingClientRect();
        const ndc = new THREE.Vector2(
          ((event.clientX - rect.left) / rect.width) * 2 - 1,
          -((event.clientY - rect.top) / rect.height) * 2 + 1
        );
        raycaster.setFromCamera(ndc, activeCamera());
        const gHits = raycaster.intersectObjects(gizmoGroup.children, true);
        const axisHit = gHits.find(h => h.object?.userData?.gizmoAxis);
        if (axisHit) {
          const axisKey = axisHit.object.userData.gizmoAxis;
          const axisIdx = axisKey === 'x' ? 0 : axisKey === 'y' ? 1 : 2;
          const origin = new THREE.Vector3(...gizmoState.center);
          const dir = new THREE.Vector3(axisIdx === 0 ? 1 : 0, axisIdx === 1 ? 1 : 0, axisIdx === 2 ? 1 : 0);
          const t0 = projectRayOnAxis(raycaster.ray, origin, dir);
          gizmoState.activeAxis = axisKey;
          rebuildGizmo();
          renderFrame();
          drag = {
            start: [event.clientX, event.clientY],
            last: [event.clientX, event.clientY],
            moving: true,
            mode: 'gizmo',
            axisKey,
            axisIdx,
            origin: gizmoState.center.slice(),
            dir,
            t0
          };
          return;
        }
      }
      const mode = (event.button === 2 || event.button === 1 || event.shiftKey) ? 'pan' : 'orbit';
      drag = { start: [event.clientX, event.clientY], last: [event.clientX, event.clientY], moving: false, mode };
    }
  });

  canvas.addEventListener('pointermove', event => {
    if (!activePointers.has(event.pointerId)) {
      if (gizmoState.enabled && gizmoState.center && !particleParts) {
        const rect = canvas.getBoundingClientRect();
        const ndc = new THREE.Vector2(
          ((event.clientX - rect.left) / rect.width) * 2 - 1,
          -((event.clientY - rect.top) / rect.height) * 2 + 1
        );
        raycaster.setFromCamera(ndc, activeCamera());
        const gHits = raycaster.intersectObjects(gizmoGroup.children, true);
        const hover = gHits.find(h => h.object?.userData?.gizmoAxis)?.object?.userData?.gizmoAxis || '';
        if (hover !== gizmoState.hoverAxis) {
          gizmoState.hoverAxis = hover;
          canvas.style.cursor = hover ? 'move' : '';
          rebuildGizmo();
          renderFrame();
        }
      }
      return;
    }
    activePointers.set(event.pointerId, [event.clientX, event.clientY]);
    if (activePointers.size === 2) {
      const pts = [...activePointers.values()];
      const nextDist = Math.hypot(pts[0][0] - pts[1][0], pts[0][1] - pts[1][1]);
      if (pinchDist > 4) zoomBy(nextDist / pinchDist);
      pinchDist = nextDist;
      return;
    }
    if (!drag || !event.isPrimary) return;
    const cur = [event.clientX, event.clientY];
    if (!drag.moving && Math.hypot(cur[0] - drag.start[0], cur[1] - drag.start[1]) < 5) return;
    drag.moving = true;
    const dx = cur[0] - drag.last[0], dy = cur[1] - drag.last[1];
    cancelAnimationFrame(cameraAnimFrame);
    if (drag.mode === 'gizmo') {
      const rect = canvas.getBoundingClientRect();
      const ndc = new THREE.Vector2(
        ((event.clientX - rect.left) / rect.width) * 2 - 1,
        -((event.clientY - rect.top) / rect.height) * 2 + 1
      );
      raycaster.setFromCamera(ndc, activeCamera());
      const t = projectRayOnAxis(raycaster.ray, new THREE.Vector3(...drag.origin), drag.dir);
      const delta = Math.max(-280, Math.min(280, t - drag.t0));
      const nextTarget = drag.origin.slice();
      nextTarget[drag.axisIdx] += delta;
      if (gizmoState.onDrag) gizmoState.onDrag(nextTarget);
      drag.last = cur;
      return;
    } else if (drag.mode === 'pan') {
      panByPixels(dx, dy);
    } else {
      cameraState.yaw += dx * 0.0085;
      cameraState.pitch = Math.max(-1.48, Math.min(1.55, cameraState.pitch + dy * 0.0085));
      targetCamera.yaw = cameraState.yaw;
      targetCamera.pitch = cameraState.pitch;
    }
    drag.last = cur;
    renderFrame();
  });

  canvas.addEventListener('pointerup', event => {
    activePointers.delete(event.pointerId);
    if (!drag || !event.isPrimary) return;
    if (drag.mode === 'gizmo') {
      gizmoState.activeAxis = '';
      rebuildGizmo();
      renderFrame();
    }
    const wasClick = !drag.moving && drag.mode === 'orbit';
    drag = null;
    if (!wasClick) return;

    const rect = canvas.getBoundingClientRect();
    const ndc = new THREE.Vector2(
      ((event.clientX - rect.left) / rect.width) * 2 - 1,
      -((event.clientY - rect.top) / rect.height) * 2 + 1
    );
    raycaster.setFromCamera(ndc, activeCamera());
    const targetGroup = particleParts ? particleGroup : modelGroup;
    const models = hardware?.root.visible ? [targetGroup, hardware.root, workcell] : [targetGroup, workcell];
    const hits = raycaster.intersectObjects(particleParts ? targetGroup.children : models, true);
    let hitKey = '';
    for (const hit of hits) {
      if (hit.object.userData.cellIndex !== undefined) {
        sceneData.engineering.pick(hit.object.userData.cellIndex);
        return;
      }
      if (hit.object?.userData?.pickKey) {
        hitKey = hit.object.userData.pickKey;
        break;
      }
    }
    if (particleParts && particleIsolated && inspected && !hitKey) return;
    (particleParts ? onParticleSelect : onSelect)(hitKey);
  });

  canvas.addEventListener('lostpointercapture', event => {
    activePointers.delete(event.pointerId);
    if (activePointers.size === 0) drag = null;
  });

  canvas.addEventListener('wheel', event => {
    event.preventDefault();
    zoomBy(Math.exp(-event.deltaY * 0.001));
  }, { passive: false });

  canvas.addEventListener('keydown', event => {
    const dirs = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] };
    const d = dirs[event.key];
    if (!d) return;
    event.preventDefault();
    cameraState.yaw += d[0] * 0.13;
    cameraState.pitch = Math.max(-1.48, Math.min(1.55, cameraState.pitch + d[1] * 0.13));
    targetCamera.yaw = cameraState.yaw;
    targetCamera.pitch = cameraState.pitch;
    renderFrame();
  });

  new ResizeObserver(renderFrame).observe(canvas);
  rebuildGrid();

  return {
    update,
    orient,
    zoomBy,
    setExploded,
    selectParticle,
    setParticleDisplay,
    setTheme,
    setEffector,
    setProjection,
    setEllipsoid,
    setGizmo,
    setMatrixHighlight,
    onCameraChange,
    setTrailEnabled,
    pushTrailPoint,
    clearTrail,
    setTargetMarker,
    exportPNG,
    surfaceSamples,
    engine: 'webgl'
  };
}

/* Original 2D Canvas fallback (preserved for headless Node vm tests and non-WebGL environments). */
function createCanvasStudioView(canvas, onSelect, onParticleSelect) {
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
  let trailEnabled = false;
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

    function plate(outline, below, tint, side) {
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
        polygon([p,top[next],bottom[next],bottom[i]], side || '#1a2c39', side || '#263e4e');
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

    const scara = typeof StudioHardware !== 'undefined' && StudioHardware.isScara(scene.joints);
    const floor = !particleParts && !scene.platform && !scene.mechanism && typeof StudioHardware !== 'undefined'
      ? StudioHardware.floor(scene) : 0;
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
      line(project([-range,tick,floor]),project([range,tick,floor]),tick===0?'#6c5764':gridStroke);
      line(project([tick,-range,floor]),project([tick,range,floor]),tick===0?'#456c67':gridStroke);
    }
    if (particleParts) ctx.globalAlpha = 1;
    for (const obj of scene.engineering?.objects || []) {
      if (!obj.visible) continue;
      const p = Engineering.corners(obj).map(project);
      const color = Engineering.materials[obj.material].color;
      for (let n = 0; n < 4; n++) {
        line(p[n], p[(n + 1) % 4], color, 1.4);
        line(p[n + 4], p[(n + 1) % 4 + 4], color, 1.4);
        line(p[n], p[n + 4], color, 1.4);
      }
      label(obj.name, p[4], color);
    }
    ctx.font='600 11px system-ui, sans-serif';
    const gridLabel=`XY 网格 · ${step} mm`;
    if (!scene.axialStroke || width >= 500) label(gridLabel,[width-ctx.measureText(gridLabel).width-14,height-14]);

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

    const rim = (p,r) => Array.from({length:24},(_,i)=>add(p,[r*Math.cos(i*Math.PI/12),r*Math.sin(i*Math.PI/12),0]));
    if (scara && floor < -100) {
      plate(rim([0,0,floor+18],44),[0,0,-18],'#788d9d','#354f60');
      plate(rim([0,0,0],22),[0,0,floor+18],'#cfdae2','#728e9e');
    }
    const transfer = scene.showcase?.transfer;
    if (transfer && !scene.engineering?.objects.some(o=>o.kind==='table' && o.visible)) {
      for (const seat of [transfer.source,transfer.destination]) {
        const r=19*transfer.size;
        plate(rim(add(seat,[0,0,-6]),r*.76),[0,0,floor-seat[2]+6],'#889baa','#6e8798');
        plate(rim(seat,r),[0,0,-6],'#688599');
      }
      const top=add(transfer.position,[0,0,11]);
      plate(rim(top,9*transfer.size),[0,0,-11],'#ffc270','#d98740');
      polygon(rim(top,3*transfer.size).map(project),'#773e16','#f2ae72');
      if (scene.mechanism?.center) {
        const c=scene.mechanism.center;
        tube(project(c),project(add(c,[0,0,-34])),'#d9e9eb',6*zoom);
      }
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
        const pad = platform ? 0 : railAllowance;
        const quill=scara;
        const low=quill ? moving : project(add(segment.origin,scale(segment.axis,segment.min-pad)));
        const high=quill ? project(add(segment.actuator,[0,0,140])) : project(add(segment.origin,scale(segment.axis,segment.max+pad)));
        if (platform) {
          line(low,high,'#738fa080',4);
          line(start,moving,'#aec3d4',2);
          circle(start,3,'#142835','#718fa0');
        } else {
          tube(low,high,'#55798d',5.5);
          for (const stop of [low, high]) circle(stop,5.5,'#344d5c','#8faabd');
          circle(start,6,'#294657','#bbcfd9');
        }
      }
      const stock = scene.engineering?.tube;
      tube(moving,end,stock ? Engineering.materials[stock.material].color : segment.color,platform?6:7,selected);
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
    if (scene.axialStroke) {
      if (trailEnabled) {
        ctx.save();
        ctx.beginPath();
        for (const point of scene.axialStroke) ctx.lineTo(...project(point));
        ctx.lineJoin = ctx.lineCap = 'round';
        ctx.shadowColor = ctx.strokeStyle = '#ff521d';
        ctx.shadowBlur = 9;
        ctx.lineWidth = 4;
        ctx.stroke();
        ctx.strokeStyle = '#fff4d6';
        ctx.lineWidth = 1.6;
        ctx.stroke();
        ctx.restore();
      }
      circle(tip, 4, '#fff4db', '#ff542a');
      if (width >= 500) drawCompass();
      return;
    }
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

    const forces = scene.engineering?.arrows;
    if (forces) {
      for (const { center } of forces.links) arrow(project(center), project(add(center, [0,0,-43])), '#f5ad31');
      const mag = Math.hypot(...forces.tipForceN);
      if (mag > 1e-9) arrow(tip, project(add(forces.tip, scale(forces.tipForceN, 78 / mag))), '#ff526e', 2.2);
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
    const framing = studioDemoCamera(scene,workspace,particleParts,canvas);
    if (framing) {
      Object.assign(camera, framing, { radius: framing.radius * .82 });
      draw();
      return;
    }
    if (particleParts?.length) {
      fitPoints(particleParts.flatMap(part => part.points));
      return;
    }
    const points = scene.chains.flatMap(chain => chain.segments.flatMap(s => [s.origin, s.actuator, s.end]));
    for (const {segments} of scene.chains) {
      for (const segment of segments) {
        if (segment.type !== 'P') continue;
        const pad = scene.platform ? 0 : railAllowance;
        for (const v of [segment.min - pad,segment.max + pad]) points.push(add(segment.origin,scale(segment.axis,v)));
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
    for (const obj of scene.engineering?.objects || []) if (obj.visible) points.push(...Engineering.corners(obj));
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
  return {
    update, orient, zoomBy, setExploded, selectParticle, setParticleDisplay,
    setTrailEnabled(enabled) { trailEnabled = enabled; draw(); },
    clearTrail() { if (scene) { delete scene.axialStroke; draw(); } },
    setTheme() {}, setEffector() {}, setProjection() {}, setEllipsoid() {}, setGizmo() {}, setMatrixHighlight() {}, onCameraChange() {}, pushTrailPoint() {}, setTargetMarker() {}, exportPNG: () => canvas.toDataURL('image/png'),
    engine: 'canvas2d'
  };
}
