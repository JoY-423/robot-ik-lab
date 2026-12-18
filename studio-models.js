/* Procedural industrial 3D robot geometry & PBR material builders for Three.js (Z-up world). */
const StudioModels = (() => {
  if (typeof THREE === 'undefined') return null;

  const Y_UP = new THREE.Vector3(0, 1, 0);
  const Z_UP = new THREE.Vector3(0, 0, 1);

  function createCarbonTexture() {
    if (typeof document === 'undefined') return null;
    const c = document.createElement('canvas');
    c.width = 128;
    c.height = 128;
    const g = c.getContext('2d');
    g.fillStyle = '#141b22';
    g.fillRect(0, 0, 128, 128);
    for (let y = 0; y < 128; y += 8) {
      for (let x = 0; x < 128; x += 8) {
        const phase = ((x + y) / 8) % 2 === 0;
        const grad = g.createLinearGradient(x, y, x + 8, y + 8);
        grad.addColorStop(0, phase ? '#2e3b48' : '#1b242d');
        grad.addColorStop(0.5, phase ? '#3f4f5f' : '#25313d');
        grad.addColorStop(1, '#151c24');
        g.fillStyle = grad;
        g.fillRect(x + (phase ? 0 : 1), y + (phase ? 1 : 0), 7, 6);
      }
    }
    const tex = new THREE.CanvasTexture(c);
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.repeat.set(2, 12);
    return tex;
  }

  function createBrushedMetalTexture() {
    if (typeof document === 'undefined') return null;
    const c = document.createElement('canvas');
    c.width = 128;
    c.height = 128;
    const g = c.getContext('2d');
    g.fillStyle = '#888888';
    g.fillRect(0, 0, 128, 128);
    let seed = 42;
    const rand = () => { seed = (seed * 1664525 + 1013904223) % 4294967296; return seed / 4294967296; };
    for (let y = 0; y < 128; y++) {
      const v = Math.floor(116 + rand() * 38);
      g.fillStyle = `rgb(${v},${v},${v})`;
      g.fillRect(0, y, 128, 1);
      if (rand() > 0.65) {
        const v2 = Math.floor(150 + rand() * 55);
        g.fillStyle = `rgba(${v2},${v2},${v2},0.35)`;
        g.fillRect(Math.floor(rand() * 90), y, Math.floor(20 + rand() * 48), 1);
      }
    }
    const tex = new THREE.CanvasTexture(c);
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.repeat.set(2, 3);
    return tex;
  }

  function createPowderCoatTexture() {
    if (typeof document === 'undefined') return null;
    const c = document.createElement('canvas');
    c.width = 128;
    c.height = 128;
    const g = c.getContext('2d');
    const img = g.createImageData(128, 128);
    let seed = 1337;
    const rand = () => { seed = (seed * 1664525 + 1013904223) % 4294967296; return seed / 4294967296; };
    for (let i = 0; i < img.data.length; i += 4) {
      const v = Math.floor(120 + rand() * 24);
      img.data[i] = v;
      img.data[i + 1] = v;
      img.data[i + 2] = v;
      img.data[i + 3] = 255;
    }
    g.putImageData(img, 0, 0);
    const tex = new THREE.CanvasTexture(c);
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.repeat.set(4, 4);
    return tex;
  }

  function createSoftboxEnv(renderer) {
    const pmrem = new THREE.PMREMGenerator(renderer);
    const envScene = new THREE.Scene();
    envScene.background = new THREE.Color(0x14202c);

    const addPanel = (color, intensity, pos, scale) => {
      const mesh = new THREE.Mesh(
        new THREE.PlaneGeometry(1, 1),
        new THREE.MeshBasicMaterial({ color: new THREE.Color(color).multiplyScalar(intensity), side: THREE.DoubleSide })
      );
      mesh.position.set(...pos);
      mesh.scale.set(...scale);
      mesh.lookAt(0, 0, 0);
      envScene.add(mesh);
    };
    // 6-panel industrial product photography light tent
    addPanel(0xffffff, 2.5, [0, 0, 11], [14, 14, 1]);
    addPanel(0xfff0d8, 2.2, [11, -8, 6], [9, 6, 1]);
    addPanel(0xdbeeff, 1.5, [-10, -7, 5], [7, 5, 1]);
    addPanel(0x7be9dc, 1.5, [-11, 10, 4], [9, 6, 1]);
    addPanel(0xffd7b0, 0.9, [9, 9, 3], [6, 4, 1]);
    addPanel(0x283f52, 0.75, [0, 0, -10], [18, 18, 1]);

    const rt = pmrem.fromScene(envScene, 0.035);
    pmrem.dispose();
    return rt.texture;
  }

  function createMaterials(theme = 'dark') {
    const light = theme === 'light';
    const carbonTex = createCarbonTexture();
    const brushedTex = createBrushedMetalTexture();
    const powderTex = createPowderCoatTexture();
    const MatShell = typeof THREE.MeshPhysicalMaterial === 'function' ? THREE.MeshPhysicalMaterial : THREE.MeshStandardMaterial;

    return {
      shell: new MatShell({
        color: light ? 0xf2f5f8 : 0xe4ebf2,
        roughness: 0.28,
        metalness: 0.14,
        bumpMap: powderTex,
        bumpScale: 0.18,
        clearcoat: 0.62,
        clearcoatRoughness: 0.22
      }),
      shellAlt: new MatShell({
        color: light ? 0x4b5d6e : 0x334454,
        roughness: 0.34,
        metalness: 0.58,
        bumpMap: brushedTex,
        bumpScale: 0.24,
        clearcoat: 0.25,
        clearcoatRoughness: 0.32
      }),
      darkMetal: new THREE.MeshStandardMaterial({
        color: light ? 0x263442 : 0x18222c,
        roughness: 0.30,
        metalness: 0.82,
        bumpMap: brushedTex,
        bumpScale: 0.18
      }),
      brushedAluminum: new THREE.MeshStandardMaterial({
        color: light ? 0xb7c6d3 : 0xa9bac8,
        roughness: 0.24,
        metalness: 0.88,
        bumpMap: brushedTex,
        bumpScale: 0.30
      }),
      chrome: new THREE.MeshStandardMaterial({
        color: 0xf4f9fd,
        roughness: 0.06,
        metalness: 0.98
      }),
      rubber: new THREE.MeshStandardMaterial({
        color: 0x1a2026,
        roughness: 0.88,
        metalness: 0.05,
        bumpMap: powderTex,
        bumpScale: 0.35
      }),
      brass: new THREE.MeshStandardMaterial({
        color: 0xd6a656,
        roughness: 0.24,
        metalness: 0.90
      }),
      carbon: new THREE.MeshStandardMaterial({
        map: carbonTex,
        bumpMap: carbonTex,
        bumpScale: 0.22,
        color: 0xc2d0db,
        roughness: 0.32,
        metalness: 0.28
      }),
      platformTop: new MatShell({
        color: light ? 0x206f72 : 0x245e66,
        roughness: 0.30,
        metalness: 0.58,
        bumpMap: brushedTex,
        bumpScale: 0.2,
        clearcoat: 0.35,
        clearcoatRoughness: 0.28
      }),
      basePlate: new THREE.MeshStandardMaterial({
        color: light ? 0x3b4d5d : 0x202f3d,
        roughness: 0.38,
        metalness: 0.76,
        bumpMap: powderTex,
        bumpScale: 0.25
      }),
      warning: new THREE.MeshStandardMaterial({
        color: 0xf46a52,
        emissive: 0x6b1a0d,
        roughness: 0.32,
        metalness: 0.25,
        transparent: true,
        opacity: 0.86
      }),
      selectedRing: new THREE.MeshStandardMaterial({
        color: 0xffd778,
        emissive: 0xaa6f10,
        roughness: 0.22,
        metalness: 0.65
      }),
      // Industrial anodized metallic collar palette (cobalt, safety orange, teal, titanium-violet...)
      accents: ['#28b5a8', '#2e86de', '#e57c35', '#7f6ae6', '#3ba7d1', '#d6607b', '#5fb865', '#dba83b'].map(hex =>
        new THREE.MeshStandardMaterial({
          color: new THREE.Color(hex),
          roughness: 0.24,
          metalness: 0.64
        })
      )
    };
  }

  function tagPickable(object, key) {
    if (!key) return object;
    object.traverse(child => {
      child.userData.pickKey = key;
    });
    return object;
  }

  function alignCylinder(mesh, startArr, endArr) {
    const a = new THREE.Vector3(...startArr);
    const b = new THREE.Vector3(...endArr);
    const dir = new THREE.Vector3().subVectors(b, a);
    const len = dir.length();
    if (len < 1e-5) {
      mesh.visible = false;
      return 0;
    }
    mesh.position.copy(a).addScaledVector(dir, 0.5);
    mesh.quaternion.setFromUnitVectors(Y_UP, dir.normalize());
    mesh.scale.set(1, len, 1);
    return len;
  }

  function makeCylinderBetween(startArr, endArr, radiusTop, radiusBottom, material, radialSegments = 24) {
    const geom = new THREE.CylinderGeometry(radiusTop, radiusBottom, 1, radialSegments);
    const mesh = new THREE.Mesh(geom, material);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    alignCylinder(mesh, startArr, endArr);
    return mesh;
  }

  function makeBoltedPedestal(origin, radius, height, mats) {
    const group = new THREE.Group();
    group.position.set(origin[0], origin[1], origin[2]);

    // Anti-vibration elastomer base pad
    const pad = new THREE.Mesh(new THREE.CylinderGeometry(radius * 1.14, radius * 1.16, 2.8, 32), mats.rubber);
    pad.rotation.x = Math.PI / 2;
    pad.position.z = -height + 1.4;
    pad.receiveShadow = true;
    group.add(pad);

    // Heavy cast-iron chamfered pedestal body
    const base = new THREE.Mesh(new THREE.CylinderGeometry(radius * 0.96, radius * 1.12, height - 2.4, 32), mats.basePlate);
    base.rotation.x = Math.PI / 2;
    base.position.z = -(height - 2.4) * 0.5;
    base.castShadow = true;
    base.receiveShadow = true;
    group.add(base);

    // CNC machined aluminum swivel collar
    const flange = new THREE.Mesh(new THREE.CylinderGeometry(radius * 0.78, radius * 0.86, 5.2, 28), mats.brushedAluminum);
    flange.rotation.x = Math.PI / 2;
    flange.position.z = 2.6;
    flange.castShadow = true;
    group.add(flange);

    // Dark steel inner bearing seat
    const seat = new THREE.Mesh(new THREE.CylinderGeometry(radius * 0.62, radius * 0.68, 2.6, 24), mats.darkMetal);
    seat.rotation.x = Math.PI / 2;
    seat.position.z = 6.0;
    seat.castShadow = true;
    group.add(seat);

    // 8 stainless hex socket bolts
    const boltGeom = new THREE.CylinderGeometry(2.1, 2.1, 2.8, 6);
    for (let i = 0; i < 8; i++) {
      const a = (i * Math.PI) / 4;
      const bolt = new THREE.Mesh(boltGeom, mats.chrome);
      bolt.rotation.x = Math.PI / 2;
      bolt.position.set(Math.cos(a) * radius * 0.91, Math.sin(a) * radius * 0.91, 1.0);
      group.add(bolt);
    }

    // Side industrial power/signal cable gland
    const gland = new THREE.Mesh(new THREE.CylinderGeometry(3.4, 3.8, 9, 12), mats.darkMetal);
    gland.rotation.z = Math.PI / 2;
    gland.position.set(-radius * 1.04, 0, -height * 0.48);
    group.add(gland);
    return group;
  }

  function makeExtrudedPlate(outline3D, thicknessVec, material, bevel = 1.6) {
    if (!outline3D || outline3D.length < 3) return new THREE.Group();
    const center = new THREE.Vector3();
    outline3D.forEach(p => center.add(new THREE.Vector3(...p)));
    center.divideScalar(outline3D.length);

    const thick = new THREE.Vector3(...thicknessVec);
    const depth = thick.length() || 10;
    const normal = thick.clone().normalize().negate();

    const ref = Math.abs(normal.z) < 0.9 ? Z_UP : new THREE.Vector3(1, 0, 0);
    const u = new THREE.Vector3().crossVectors(ref, normal).normalize();
    const v = new THREE.Vector3().crossVectors(normal, u).normalize();

    const shape = new THREE.Shape();
    outline3D.forEach((p, idx) => {
      const rel = new THREE.Vector3(...p).sub(center);
      const x = rel.dot(u);
      const y = rel.dot(v);
      if (idx === 0) shape.moveTo(x, y);
      else shape.lineTo(x, y);
    });
    shape.closePath();

    const geom = new THREE.ExtrudeGeometry(shape, {
      depth: Math.max(2, depth - bevel * 2),
      bevelEnabled: true,
      bevelThickness: bevel,
      bevelSize: bevel,
      bevelSegments: 2
    });
    geom.translate(0, 0, -(depth - bevel));

    const mesh = new THREE.Mesh(geom, material);
    mesh.castShadow = true;
    mesh.receiveShadow = true;

    const basis = new THREE.Matrix4().makeBasis(u, v, normal);
    mesh.quaternion.setFromRotationMatrix(basis);
    mesh.position.copy(center);
    return mesh;
  }

  function makeAxisTriad(matrix4x4, length = 38) {
    const group = new THREE.Group();
    const origin = new THREE.Vector3(matrix4x4[0][3], matrix4x4[1][3], matrix4x4[2][3]);
    const colors = [0xf2796b, 0x6ce09a, 0x6fa8ff];
    for (let i = 0; i < 3; i++) {
      const dir = new THREE.Vector3(matrix4x4[0][i], matrix4x4[1][i], matrix4x4[2][i]).normalize();
      const arrow = new THREE.ArrowHelper(dir, origin, length, colors[i], length * 0.24, length * 0.14);
      group.add(arrow);
    }
    return group;
  }

  function makeDropLine(pointArr, theme = 'dark') {
    const group = new THREE.Group();
    const [x, y, z] = pointArr;
    if (Math.abs(z) < 2) return group;
    const lineColor = theme === 'light' ? 0x0d9488 : 0x74e8d4;
    const geom = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(x, y, z),
      new THREE.Vector3(x, y, 0.3)
    ]);
    const mat = new THREE.LineDashedMaterial({
      color: lineColor,
      dashSize: 5,
      gapSize: 4,
      transparent: true,
      opacity: 0.65
    });
    const line = new THREE.Line(geom, mat);
    line.computeLineDistances();
    group.add(line);

    const ring = new THREE.Mesh(
      new THREE.RingGeometry(4.5, 6.2, 24),
      new THREE.MeshBasicMaterial({ color: lineColor, side: THREE.DoubleSide, transparent: true, opacity: 0.7 })
    );
    ring.position.set(x, y, 0.4);
    group.add(ring);
    return group;
  }

  function makeEndEffector(matrix4x4, type, mats) {
    const group = new THREE.Group();
    const m = new THREE.Matrix4().set(
      matrix4x4[0][0], matrix4x4[0][1], matrix4x4[0][2], matrix4x4[0][3],
      matrix4x4[1][0], matrix4x4[1][1], matrix4x4[1][2], matrix4x4[1][3],
      matrix4x4[2][0], matrix4x4[2][1], matrix4x4[2][2], matrix4x4[2][3],
      0, 0, 0, 1
    );
    group.applyMatrix4(m);

    // ISO-9409 wrist mounting flange + 4 socket bolts
    const flange = new THREE.Mesh(new THREE.CylinderGeometry(10.5, 11.5, 6.5, 24), mats.brushedAluminum);
    flange.rotation.z = -Math.PI / 2;
    flange.position.x = 3.2;
    flange.castShadow = true;
    group.add(flange);

    const ringCollar = new THREE.Mesh(new THREE.CylinderGeometry(11.2, 11.2, 2.0, 24), mats.darkMetal);
    ringCollar.rotation.z = -Math.PI / 2;
    ringCollar.position.x = 7.0;
    group.add(ringCollar);

    const boltGeo = new THREE.CylinderGeometry(1.1, 1.1, 1.8, 6);
    for (let i = 0; i < 4; i++) {
      const a = (i * Math.PI) / 2 + Math.PI / 4;
      const b = new THREE.Mesh(boltGeo, mats.chrome);
      b.rotation.z = -Math.PI / 2;
      b.position.set(6.8, Math.cos(a) * 7.8, Math.sin(a) * 7.8);
      group.add(b);
    }

    if (type === 'suction') {
      // Brass pneumatic fitting + 3-tier corrugated rubber bellows
      const fitting = new THREE.Mesh(new THREE.CylinderGeometry(3.8, 4.6, 8, 16), mats.brass);
      fitting.rotation.z = -Math.PI / 2;
      fitting.position.x = 12;
      group.add(fitting);
      for (let k = 0; k < 3; k++) {
        const bellows = new THREE.Mesh(new THREE.CylinderGeometry(5.6 + k * 1.4, 7.2 + k * 1.5, 4.2, 20), mats.rubber);
        bellows.rotation.z = -Math.PI / 2;
        bellows.position.x = 18 + k * 3.8;
        bellows.castShadow = true;
        group.add(bellows);
      }
      const lip = new THREE.Mesh(new THREE.CylinderGeometry(12.2, 8.8, 3.6, 24), mats.accents[0]);
      lip.rotation.z = -Math.PI / 2;
      lip.position.x = 29;
      group.add(lip);
    } else if (type === 'laser') {
      const body = new THREE.Mesh(new THREE.BoxGeometry(19, 14, 12), mats.darkMetal);
      body.position.x = 17;
      body.castShadow = true;
      group.add(body);
      const stripe = new THREE.Mesh(new THREE.BoxGeometry(14, 14.4, 2.4), mats.accents[2]);
      stripe.position.x = 16;
      group.add(stripe);
      const bezel = new THREE.Mesh(new THREE.CylinderGeometry(4.4, 4.8, 3.2, 20), mats.brushedAluminum);
      bezel.rotation.z = -Math.PI / 2;
      bezel.position.x = 27.5;
      group.add(bezel);
      const lens = new THREE.Mesh(new THREE.CylinderGeometry(3.0, 3.0, 1.5, 16), mats.warning);
      lens.rotation.z = -Math.PI / 2;
      lens.position.x = 29.0;
      group.add(lens);
      const beam = new THREE.Mesh(
        new THREE.CylinderGeometry(0.55, 0.55, 34, 8),
        new THREE.MeshBasicMaterial({ color: 0xff5a5a, transparent: true, opacity: 0.72 })
      );
      beam.rotation.z = -Math.PI / 2;
      beam.position.x = 46;
      group.add(beam);
    } else {
      // Industrial 2-finger parallel pneumatic/electric gripper
      const palm = new THREE.Mesh(new THREE.BoxGeometry(11, 28, 13), mats.shellAlt);
      palm.position.x = 13.5;
      palm.castShadow = true;
      group.add(palm);

      const rail = new THREE.Mesh(new THREE.BoxGeometry(3.5, 29.5, 4.5), mats.brushedAluminum);
      rail.position.x = 18.5;
      group.add(rail);

      for (const side of [-1, 1]) {
        const carrier = new THREE.Mesh(new THREE.BoxGeometry(5.5, 6.2, 9.5), mats.darkMetal);
        carrier.position.set(20.5, side * 9.5, 0);
        carrier.castShadow = true;
        group.add(carrier);

        const finger = new THREE.Mesh(new THREE.BoxGeometry(17, 3.6, 8.2), mats.brushedAluminum);
        finger.position.set(30.5, side * 9.2, 0);
        finger.castShadow = true;
        group.add(finger);

        const pad = new THREE.Mesh(new THREE.BoxGeometry(10.5, 2.0, 7.6), mats.rubber);
        pad.position.set(33.5, side * 6.8, 0);
        group.add(pad);
      }
    }
    return group;
  }

  function makeUniversalJoint(posArr, mats, scaleFactor = 1) {
    const g = new THREE.Group();
    g.position.set(...posArr);
    const sphere = new THREE.Mesh(new THREE.SphereGeometry(5.8 * scaleFactor, 18, 14), mats.darkMetal);
    sphere.castShadow = true;
    g.add(sphere);
    const pinA = new THREE.Mesh(new THREE.CylinderGeometry(1.8 * scaleFactor, 1.8 * scaleFactor, 15 * scaleFactor, 12), mats.chrome);
    const pinB = pinA.clone();
    pinB.rotation.z = Math.PI / 2;
    g.add(pinA, pinB);
    return g;
  }

  function stockMaterial(id) {
    const stock = Engineering.materials[id];
    return new THREE.MeshStandardMaterial({
      color: new THREE.Color(stock.color).convertSRGBToLinear(), metalness: stock.metal, roughness: 0.5,
      envMapIntensity: 0.58, side: THREE.DoubleSide
    });
  }

  function buildWorkpiece(item, index, selected) {
    const group = new THREE.Group();
    group.position.set(...item.pos);
    group.rotation.z = item.yaw * Math.PI / 180;
    const [w, d, h] = item.size;
    const surface = stockMaterial(item.material);
    function addMesh(geometry, material, x, y, z) {
      const part = new THREE.Mesh(geometry, material);
      part.position.set(x, y, z);
      part.castShadow = part.receiveShadow = true;
      part.userData.cellIndex = index;
      group.add(part);
      return part;
    }
    // Sweep the machined Y-Z section along X. The slot lips are real edges,
    // so an oblique view looks into the deck instead of seeing painted stripes.
    function tSlotDeck(top, slots, dark) {
      const half = d/2, neck = Math.min(2.1,d/36,top*.15);
      const profile = new THREE.Shape();
      profile.moveTo(-half,-top);
      profile.lineTo(-half,-neck);
      profile.lineTo(-half+neck,0);
      for (let s=1; s<slots; s++) {
        const y = d*(s/slots-.5);
        for (const [u,v] of [[-1.5,0],[-1,.07],[-1,.34],[-2.3,.34],[-2.3,.73],
          [2.3,.73],[2.3,.34],[1,.34],[1,.07],[1.5,0]]) profile.lineTo(y+neck*u,-top*v);
        addMesh(new THREE.BoxGeometry(w,4.5*neck,top*.04),dark,0,y,h-.73*top);
      }
      profile.lineTo(half-neck,0);
      profile.lineTo(half,-neck);
      profile.lineTo(half,-top);
      profile.closePath();
      const deck = new THREE.ExtrudeGeometry(profile,{depth:w,bevelEnabled:false});
      deck.rotateX(Math.PI/2).rotateZ(Math.PI/2);
      addMesh(deck,surface,-w/2,0,h);
    }
    if (item.kind === 'table') {
      surface.roughness = 0.68;
      surface.envMapIntensity = 0.32;
      const dark = new THREE.MeshStandardMaterial({ color: 0x0a131e, metalness: 0.6, roughness: 0.48, envMapIntensity: 0.3 });
      const pad = Math.min(32, w / 7, d / 7);
      const top = Math.min(20, h / 4);
      const frame = Math.min(24, w / 8, d / 8, h / 5);
      const slots = Math.max(3, Math.min(19, 2 * Math.floor(d / 94) + 1));
      tSlotDeck(top,slots,dark);
      for (const side of [-1, 1]) {
        const x = side * (w / 2 - pad), y = side * (d / 2 - pad);
        addMesh(new THREE.BoxGeometry(w - 2 * pad, frame, frame), dark, 0, y, h - top - frame / 2);
        addMesh(new THREE.BoxGeometry(frame, d - 2 * pad, frame), dark, x, 0, h - top - frame / 2);
        for (const sign of [-1, 1]) {
          const length = h - top - frame/2;
          addMesh(new THREE.BoxGeometry(frame, frame, length), surface, x, y*sign, h-top-length/2);
          addMesh(new THREE.BoxGeometry(frame*.18, frame*1.01, length), dark, x, y*sign, h-top-length/2);
          addMesh(new THREE.BoxGeometry(frame*1.01, frame*.18, length), dark, x, y*sign, h-top-length/2);
          addMesh(new THREE.CylinderGeometry(frame*.79,frame*.82,frame*.22,24), dark, x, y*sign, frame*.11).rotation.x = Math.PI/2;
          addMesh(new THREE.CylinderGeometry(frame*.32,frame*.32,frame*.31,12), surface, x,y*sign,frame*.37).rotation.x = Math.PI/2;
          const bolt = addMesh(new THREE.CylinderGeometry(frame / 5, frame / 5, 1, 6), dark, x, y * sign, h);
          bolt.rotation.x = Math.PI / 2;
        }
      }
    } else if (item.kind === 'stl') {
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute('position', new THREE.Float32BufferAttribute(item.vertices, 3));
      geometry.computeVertexNormals();
      addMesh(geometry, surface, 0, 0, 0).scale.setScalar(item.scale);
    } else {
      const bevel = Math.min(1.6,w/8,d/8,h/8);
      const a = w/2 - bevel, b = d/2 - bevel;
      const face = new THREE.Shape();
      if (item.kind === 'cylinder') face.absarc(0,0,a,0,2*Math.PI,false);
      else {
        face.moveTo(-a,-b);
        face.lineTo(a,-b);
        face.lineTo(a,b);
        face.lineTo(-a,b);
        face.closePath();
      }
      addMesh(new THREE.ExtrudeGeometry(face,{ depth:h-2*bevel, bevelSegments:2, curveSegments:32,
        bevelSize:bevel, bevelThickness:bevel }), surface, 0,0,bevel);
    }
    if (selected) {
      const extents = new THREE.BoxGeometry(w + 2, d + 2, h + 2);
      const outline = new THREE.LineSegments(new THREE.EdgesGeometry(extents),
        new THREE.LineBasicMaterial({ color: 0x2dd4bf, transparent: true, opacity: 0.9, depthTest: false }));
      extents.dispose();
      outline.position.z = h / 2;
      outline.renderOrder = 9;
      group.add(outline);
    }
    return group;
  }

  function showLoads(root, stats) {
    const draw = (pos, force, length, color) => {
      const direction = new THREE.Vector3(...force);
      if (direction.length() < 1e-9) return;
      const arrow = new THREE.ArrowHelper(direction.normalize(), new THREE.Vector3(...pos), length, color, 13, 9);
      for (const mesh of arrow.children) {
        mesh.material.depthTest = false;
        mesh.material.toneMapped = false;
        mesh.material.transparent = true;
        mesh.renderOrder = 10;
      }
      root.add(arrow);
    };
    for (const link of stats.links) draw(link.center, [0, 0, -1], 43, 0xf5ad31);
    draw(stats.tip, stats.tipForceN, 78, 0xff526e);
  }

  function buildSerialAndParallel(scene, mats, inspected, options = {}) {
    const root = new THREE.Group();
    const { add, subtract, scale, jointBounds, closureTolerance, position } = RobotStudio;
    const platform = scene.platform;
    const openLoop = platform && platform.maximumError > closureTolerance;
    const feet = platform ? scene.chains.map(chain => chain.segments[0].origin) : [[0, 0, 0]];
    const effectorType = options.effector || 'gripper';
    const tube = scene.engineering?.tube;
    const bodyMaterial = tube ? stockMaterial(tube.material) : mats.shell;

    const mounted = scene.engineering?.objects.some(o => o.kind === 'table' && o.visible
      && Math.abs(o.pos[2] + o.size[2] + Engineering.pedestalHeight) < 0.001);
    feet.forEach(origin => {
      root.add(makeBoltedPedestal(origin, platform ? 22 : 36, mounted ? Engineering.pedestalHeight : 15, mats));
    });

    scene.chains.forEach((chain, groupIdx) => {
      const totalSegs = Math.max(1, chain.segments.length);
      chain.segments.forEach((segment, index) => {
        const key = `${platform ? groupIdx : 'wrist'}:${index}`;
        const selected = key === inspected;
        const accentMat = selected ? mats.selectedRing : mats.accents[(platform ? groupIdx : index) % mats.accents.length];
        const partGroup = new THREE.Group();

        // Realistic progressive mechanical tapering from heavy base shoulder to nimble wrist
        const taper = platform ? 0.72 : Math.max(0.62, 1.08 - (index / totalSegs) * 0.42);

        if (segment.type === 'P') {
          const [segLo, segHi] = jointBounds(segment);
          const pad = platform ? 0 : 18;
          const low = add(segment.origin, scale(segment.axis, segLo - pad));
          const high = add(segment.origin, scale(segment.axis, segHi + pad));
          const axisVec = new THREE.Vector3(...segment.axis).normalize();
          const ref = Math.abs(axisVec.z) < 0.9 ? Z_UP : new THREE.Vector3(1, 0, 0);
          const perp = new THREE.Vector3().crossVectors(axisVec, ref).normalize();
          const railOff = (platform ? 4.8 : 7.4) * Math.max(0.85, taper);

          for (const side of [-1, 1]) {
            const o = [perp.x * railOff * side, perp.y * railOff * side, perp.z * railOff * side];
            partGroup.add(makeCylinderBetween(add(low, o), add(high, o), platform ? 2.1 : 3.0, platform ? 2.1 : 3.0, mats.chrome, 16));
          }
          partGroup.add(makeCylinderBetween(low, high, platform ? 1.8 : 2.5, platform ? 1.8 : 2.5, mats.darkMetal, 12));

          for (const stopPt of [low, high]) {
            const cap = new THREE.Mesh(new THREE.CylinderGeometry(platform ? 7 : 10.8, platform ? 7 : 10.8, 7, 18), mats.darkMetal);
            cap.position.set(...stopPt);
            cap.quaternion.setFromUnitVectors(Y_UP, axisVec);
            cap.castShadow = true;
            partGroup.add(cap);
          }

          const cStart = add(segment.actuator, scale(segment.axis, -14));
          const cEnd = add(segment.actuator, scale(segment.axis, 14));
          partGroup.add(makeCylinderBetween(cStart, cEnd, (platform ? 10.5 : 15) * taper, (platform ? 10.5 : 15) * taper, mats.shellAlt, 22));
          const ringStart = add(segment.actuator, scale(segment.axis, -3.2));
          const ringEnd = add(segment.actuator, scale(segment.axis, 3.2));
          partGroup.add(makeCylinderBetween(ringStart, ringEnd, (platform ? 11.2 : 16) * taper, (platform ? 11.2 : 16) * taper, accentMat, 24));
        } else {
          // Harmonic-drive rotary actuator with machined bevels, hex bolts, and anodized collar
          const half = (platform ? 11 : 18.5) * taper;
          const r = (platform ? 10.5 : 16.5) * taper;
          const hStart = add(segment.actuator, scale(segment.axis, -half));
          const hEnd = add(segment.actuator, scale(segment.axis, half));
          partGroup.add(makeCylinderBetween(hStart, hEnd, r, r, mats.shellAlt, 28));

          // Machined aluminum transition rings
          const mA = add(segment.actuator, scale(segment.axis, -half - 2.2));
          const mB = add(segment.actuator, scale(segment.axis, half + 2.2));
          partGroup.add(makeCylinderBetween(mA, hStart, r * 0.90, r * 0.98, mats.brushedAluminum, 24));
          partGroup.add(makeCylinderBetween(hEnd, mB, r * 0.98, r * 0.90, mats.brushedAluminum, 24));

          // Dark steel endcaps
          const capA = add(segment.actuator, scale(segment.axis, -half - 4.6));
          const capB = add(segment.actuator, scale(segment.axis, half + 4.6));
          partGroup.add(makeCylinderBetween(capA, mA, r * 0.72, r * 0.88, mats.darkMetal, 24));
          partGroup.add(makeCylinderBetween(mB, capB, r * 0.88, r * 0.72, mats.darkMetal, 24));

          // Recessed anodized status ring
          const rA = add(segment.actuator, scale(segment.axis, -2.5));
          const rB = add(segment.actuator, scale(segment.axis, 2.5));
          partGroup.add(makeCylinderBetween(rA, rB, r + 1.1, r + 1.1, accentMat, 28));

          // 6 radial stainless socket bolts on both endcap faces
          const axisVec = new THREE.Vector3(...segment.axis).normalize();
          const ref = Math.abs(axisVec.z) < 0.9 ? Z_UP : new THREE.Vector3(1, 0, 0);
          const uVec = new THREE.Vector3().crossVectors(axisVec, ref).normalize();
          const vVec = new THREE.Vector3().crossVectors(axisVec, uVec).normalize();
          const boltGeo = new THREE.CylinderGeometry(1.15 * taper, 1.15 * taper, 1.6, 6);
          const boltQ = new THREE.Quaternion().setFromUnitVectors(Y_UP, axisVec);
          for (const sideSign of [-1, 1]) {
            const faceCenter = new THREE.Vector3(...segment.actuator).addScaledVector(axisVec, sideSign * (half + 4.2));
            for (let b = 0; b < 6; b++) {
              const ang = (b * Math.PI) / 3;
              const bolt = new THREE.Mesh(boltGeo, mats.chrome);
              bolt.position.copy(faceCenter)
                .addScaledVector(uVec, Math.cos(ang) * r * 0.52)
                .addScaledVector(vVec, Math.sin(ang) * r * 0.52);
              bolt.quaternion.copy(boltQ);
              partGroup.add(bolt);
            }
          }
        }

        // Sculpted tapered cast-aluminum link connecting actuator -> end
        const linkVec = subtract(segment.end, segment.actuator);
        const linkLen = Math.hypot(linkVec[0], linkVec[1], linkVec[2]);
        if (linkLen > 2) {
          const rStart = tube ? tube.diameter / 2 : (platform ? 7.2 : 11.8) * taper;
          const rEnd = tube ? rStart : rStart * 0.80;
          partGroup.add(makeCylinderBetween(segment.actuator, segment.end, rEnd, rStart, bodyMaterial, 26));

          // Machined collar rings near both ends of the link
          if (linkLen > 26) {
            const c1A = add(segment.actuator, scale(linkVec, 0.14));
            const c1B = add(segment.actuator, scale(linkVec, 0.20));
            partGroup.add(makeCylinderBetween(c1A, c1B, rStart * 0.98, rStart * 1.02, mats.brushedAluminum, 24));

            const midA = add(segment.actuator, scale(linkVec, 0.46));
            const midB = add(segment.actuator, scale(linkVec, 0.54));
            partGroup.add(makeCylinderBetween(midA, midB, (rStart + rEnd) * 0.54, (rStart + rEnd) * 0.54, mats.darkMetal, 24));

            // Sleek external flexible servo cable conduit running alongside the arm
            const lDir = new THREE.Vector3(...linkVec).normalize();
            const cRef = Math.abs(lDir.z) < 0.9 ? Z_UP : new THREE.Vector3(1, 0, 0);
            const cOff = new THREE.Vector3().crossVectors(lDir, cRef).normalize().multiplyScalar((rStart + rEnd) * 0.52 + 2.0);
            const cableStart = [
              segment.actuator[0] + linkVec[0] * 0.15 + cOff.x,
              segment.actuator[1] + linkVec[1] * 0.15 + cOff.y,
              segment.actuator[2] + linkVec[2] * 0.15 + cOff.z
            ];
            const cableEnd = [
              segment.actuator[0] + linkVec[0] * 0.85 + cOff.x,
              segment.actuator[1] + linkVec[1] * 0.85 + cOff.y,
              segment.actuator[2] + linkVec[2] * 0.85 + cOff.z
            ];
            partGroup.add(makeCylinderBetween(cableStart, cableEnd, 1.8 * taper, 1.8 * taper, mats.rubber, 10));
          }
        }

        if (selected) {
          const dir = new THREE.Vector3(...segment.axis).normalize();
          const orig = new THREE.Vector3(...segment.origin).addScaledVector(dir, -30);
          partGroup.add(new THREE.ArrowHelper(dir, orig, 92, 0xffd782, 13, 7.5));
        }

        tagPickable(partGroup, key);
        root.add(partGroup);
      });
    });

    if (platform) {
      if (!openLoop) {
        const normal = platform.matrix.slice(0, 3).map(row => row[2]);
        root.add(makeExtrudedPlate(platform.outline, scale(normal, -10), mats.platformTop, 1.8));
      } else {
        const pts = [...platform.outline, platform.outline[0]].map(p => new THREE.Vector3(...p));
        const g = new THREE.BufferGeometry().setFromPoints(pts);
        const line = new THREE.Line(g, new THREE.LineDashedMaterial({ color: 0xf49f87, dashSize: 6, gapSize: 4 }));
        line.computeLineDistances();
        root.add(line);
      }
      platform.attached.forEach((p, idx) => {
        const warn = platform.errors[idx] > closureTolerance;
        const ball = new THREE.Mesh(new THREE.SphereGeometry(5.0, 16, 12), warn ? mats.warning : mats.chrome);
        ball.position.set(...p);
        root.add(ball);
        if (warn) {
          const g = new THREE.BufferGeometry().setFromPoints([
            new THREE.Vector3(...p), new THREE.Vector3(...platform.endpoints[idx])
          ]);
          const errLine = new THREE.Line(g, new THREE.LineDashedMaterial({ color: 0xff8c72, dashSize: 4, gapSize: 3 }));
          errLine.computeLineDistances();
          root.add(errLine);
        }
      });
    } else {
      root.add(makeEndEffector(scene.matrix, effectorType, mats));
    }

    const tipPos = position(scene.matrix);
    const reference = platform && (openLoop || !platform.fullOrientation);
    if (!reference) root.add(makeAxisTriad(scene.matrix, 42));
    if (scene.engineering?.arrows) showLoads(root, scene.engineering.arrows);
    root.add(makeDropLine(tipPos, options.theme));
    return root;
  }

  function buildDelta(mechanism, mats, options = {}) {
    const root = new THREE.Group();
    const { legs, kind, center } = mechanism;
    const valid = kind === 'valid';
    const baseHeight = legs[0]?.base[2] ?? 360;

    // Machined overhead hexagonal base ring + central hub
    const deckOutline = [];
    for (let i = 0; i < 6; i++) {
      const a = (i * Math.PI) / 3 - Math.PI / 6;
      const r = i % 2 === 0 ? 150 : 128;
      deckOutline.push([r * Math.cos(a), r * Math.sin(a), baseHeight]);
    }
    root.add(makeExtrudedPlate(deckOutline, [0, 0, -14], mats.basePlate, 2));

    // Top housing cap
    const topCap = new THREE.Mesh(new THREE.CylinderGeometry(52, 62, 16, 24), mats.darkMetal);
    topCap.rotation.x = Math.PI / 2;
    topCap.position.set(0, 0, baseHeight + 8);
    topCap.castShadow = true;
    root.add(topCap);

    legs.forEach((leg, index) => {
      const accent = mats.accents[index % mats.accents.length];
      // Servo motor housing mounted at base pivot
      const tangent = new THREE.Vector3(-leg.base[1], leg.base[0], 0).normalize();
      const mA = new THREE.Vector3(...leg.base).addScaledVector(tangent, -22);
      const mB = new THREE.Vector3(...leg.base).addScaledVector(tangent, 22);
      root.add(makeCylinderBetween(mA.toArray(), mB.toArray(), 13, 13, mats.darkMetal, 20));
      const mRingA = new THREE.Vector3(...leg.base).addScaledVector(tangent, -4);
      const mRingB = new THREE.Vector3(...leg.base).addScaledVector(tangent, 4);
      root.add(makeCylinderBetween(mRingA.toArray(), mRingB.toArray(), 14, 14, accent, 20));

      // Upper active arm (tapered cast aluminum)
      root.add(makeCylinderBetween(leg.base, leg.elbow, 7, 10, mats.shell, 18));
      // Elbow crossbar + spherical joints
      root.add(makeCylinderBetween(leg.elbowPair[0], leg.elbowPair[1], 5, 5, mats.brushedAluminum, 14));
      for (const ep of leg.elbowPair) {
        const ball = new THREE.Mesh(new THREE.SphereGeometry(5, 14, 10), mats.chrome);
        ball.position.set(...ep);
        ball.castShadow = true;
        root.add(ball);
      }

      // Twin parallel carbon-fiber rods
      if (valid && leg.mounts) {
        leg.mounts.forEach((mount, side) => {
          root.add(makeCylinderBetween(leg.elbowPair[side], mount, 2.8, 2.8, mats.carbon, 12));
          const mBall = new THREE.Mesh(new THREE.SphereGeometry(4.4, 14, 10), mats.chrome);
          mBall.position.set(...mount);
          root.add(mBall);
        });
      }
    });

    if (valid && center) {
      const mounts = legs.flatMap(leg => leg.mounts).sort((a, b) =>
        Math.atan2(a[1] - center[1], a[0] - center[0]) - Math.atan2(b[1] - center[1], b[0] - center[0])
      );
      root.add(makeExtrudedPlate(mounts, [0, 0, -10], mats.platformTop, 1.5));

      // Central suction tool
      const stem = new THREE.Mesh(new THREE.CylinderGeometry(6, 7.5, 18, 18), mats.brushedAluminum);
      stem.rotation.x = Math.PI / 2;
      stem.position.set(center[0], center[1], center[2] - 18);
      stem.castShadow = true;
      root.add(stem);

      const cup = new THREE.Mesh(new THREE.CylinderGeometry(5, 11, 8, 20), mats.accents[0]);
      cup.rotation.x = Math.PI / 2;
      cup.position.set(center[0], center[1], center[2] - 30);
      root.add(cup);

      root.add(makeDropLine([center[0], center[1], center[2] - 34], options.theme));
    }
    return root;
  }

  function buildStewart(mechanism, mats, options = {}) {
    const root = new THREE.Group();
    const { legs, kind, center, rotation, baseOutline, platformOutline } = mechanism;
    const valid = kind === 'valid';

    // Machined hexagonal base plate
    root.add(makeExtrudedPlate(baseOutline, [0, 0, -14], mats.basePlate, 2.2));

    legs.forEach((leg, index) => {
      const accent = leg.withinStroke ? mats.accents[index % mats.accents.length] : mats.warning;
      root.add(makeUniversalJoint(leg.base, mats, 1.05));
      root.add(makeUniversalJoint(leg.mount, mats, 0.92));

      if (valid) {
        const { barrelEnd, shaftStart } = StewartRobot.legSegments(leg);
        // Outer anodized actuator barrel
        root.add(makeCylinderBetween(leg.base, barrelEnd, 8.2, 8.8, accent, 18));
        // Machined wiper seal collar at barrel tip
        const dir = new THREE.Vector3(
          barrelEnd[0] - leg.base[0], barrelEnd[1] - leg.base[1], barrelEnd[2] - leg.base[2]
        ).normalize();
        const collarA = new THREE.Vector3(...barrelEnd).addScaledVector(dir, -6).toArray();
        root.add(makeCylinderBetween(collarA, barrelEnd, 9.6, 9.6, mats.darkMetal, 18));
        // Mirror-chrome piston shaft
        root.add(makeCylinderBetween(shaftStart, leg.mount, 4.4, 4.4, mats.chrome, 16));
      } else {
        // Over-stroke / invalid pose visualization
        root.add(makeCylinderBetween(leg.base, leg.mount, 3.2, 3.2, leg.withinStroke ? mats.brushedAluminum : mats.warning, 12));
      }
    });

    if (valid) {
      const thick = rotation.map(row => -11 * row[2]);
      root.add(makeExtrudedPlate(platformOutline, thick, mats.platformTop, 2.0));
      // Build 4x4 matrix for triad
      const m4 = [
        [rotation[0][0], rotation[0][1], rotation[0][2], center[0]],
        [rotation[1][0], rotation[1][1], rotation[1][2], center[1]],
        [rotation[2][0], rotation[2][1], rotation[2][2], center[2]],
        [0, 0, 0, 1]
      ];
      root.add(makeAxisTriad(m4, 36));
    } else {
      const thick = rotation.map(row => -9 * row[2]);
      root.add(makeExtrudedPlate(platformOutline, thick, mats.warning, 1.0));
    }

    root.add(makeDropLine(center, options.theme));
    return root;
  }


  function buildManipulabilityEllipsoid(ellipsoid, theme = 'dark') {
    const group = new THREE.Group();
    if (!ellipsoid || !ellipsoid.center) return group;
    const { center, axes, radii, status } = ellipsoid;
    const isLight = theme === 'light';
    const palette = status === 'singular'
      ? { shell: isLight ? 0xd9483b : 0xf87171, wire: isLight ? 0xb91c1c : 0xfca5a5 }
      : status === 'caution'
        ? { shell: isLight ? 0xd97706 : 0xf59e0b, wire: isLight ? 0xb45309 : 0xfcd34d }
        : { shell: isLight ? 0x0d9488 : 0x5eead4, wire: isLight ? 0x0f766e : 0x99f6e4 };

    const basis = new THREE.Matrix4().makeBasis(
      new THREE.Vector3(...axes[0]),
      new THREE.Vector3(...axes[1]),
      new THREE.Vector3(...axes[2])
    );
    const holder = new THREE.Group();
    holder.position.set(center[0], center[1], center[2]);
    holder.quaternion.setFromRotationMatrix(basis);

    const sphereGeo = new THREE.SphereGeometry(1, 28, 20);
    const shellMat = new THREE.MeshStandardMaterial({
      color: palette.shell,
      roughness: 0.25,
      metalness: 0.08,
      transparent: true,
      opacity: isLight ? 0.20 : 0.24,
      depthWrite: false,
      side: THREE.DoubleSide
    });
    const shell = new THREE.Mesh(sphereGeo, shellMat);
    shell.scale.set(radii[0], radii[1], radii[2]);
    holder.add(shell);

    const wireMat = new THREE.MeshBasicMaterial({
      color: palette.wire,
      wireframe: true,
      transparent: true,
      opacity: isLight ? 0.34 : 0.38,
      depthWrite: false
    });
    const wire = new THREE.Mesh(new THREE.SphereGeometry(1, 14, 10), wireMat);
    wire.scale.set(radii[0], radii[1], radii[2]);
    holder.add(wire);

    // Three principal axes of the ellipsoid
    const axisColors = [0xff8c69, 0x5eead4, 0x60a5fa];
    for (let i = 0; i < 3; i++) {
      const r = radii[i];
      const pts = [new THREE.Vector3(), new THREE.Vector3()];
      pts[0].setComponent(i, -r);
      pts[1].setComponent(i, r);
      const lineGeo = new THREE.BufferGeometry().setFromPoints(pts);
      const lineMat = new THREE.LineBasicMaterial({
        color: axisColors[i],
        transparent: true,
        opacity: 0.85,
        depthTest: false
      });
      const line = new THREE.Line(lineGeo, lineMat);
      line.renderOrder = 15;
      holder.add(line);
    }

    group.add(holder);
    return group;
  }

  function buildTranslationGizmo(center, activeAxis = '') {
    const group = new THREE.Group();
    if (!center) return group;
    group.position.set(center[0], center[1], center[2]);
    group.renderOrder = 25;

    const specs = [
      { key: 'x', dir: new THREE.Vector3(1, 0, 0), color: 0xf87171, active: 0xffe066 },
      { key: 'y', dir: new THREE.Vector3(0, 1, 0), color: 0x34d399, active: 0xffe066 },
      { key: 'z', dir: new THREE.Vector3(0, 0, 1), color: 0x38bdf8, active: 0xffe066 }
    ];
    const shaftLen = 58;
    const coneLen = 16;

    for (const s of specs) {
      const isHot = activeAxis === s.key;
      const col = isHot ? s.active : s.color;
      const q = new THREE.Quaternion().setFromUnitVectors(Y_UP, s.dir);

      const mat = new THREE.MeshBasicMaterial({ color: col, depthTest: false, transparent: true, opacity: isHot ? 1.0 : 0.92 });
      const shaft = new THREE.Mesh(new THREE.CylinderGeometry(isHot ? 2.4 : 1.7, isHot ? 2.4 : 1.7, shaftLen, 12), mat);
      shaft.position.copy(s.dir).multiplyScalar(shaftLen * 0.5);
      shaft.quaternion.copy(q);
      shaft.renderOrder = 26;
      shaft.userData.gizmoAxis = s.key;
      group.add(shaft);

      const cone = new THREE.Mesh(new THREE.ConeGeometry(isHot ? 6.2 : 5.0, coneLen, 16), mat);
      cone.position.copy(s.dir).multiplyScalar(shaftLen + coneLen * 0.45);
      cone.quaternion.copy(q);
      cone.renderOrder = 27;
      cone.userData.gizmoAxis = s.key;
      group.add(cone);

      // Generous invisible hit cylinder for effortless mouse/touch grabbing
      const hitMat = new THREE.MeshBasicMaterial({ visible: false });
      const hit = new THREE.Mesh(new THREE.CylinderGeometry(9.5, 9.5, shaftLen + coneLen + 6, 8), hitMat);
      hit.position.copy(s.dir).multiplyScalar((shaftLen + coneLen) * 0.5);
      hit.quaternion.copy(q);
      hit.userData.gizmoAxis = s.key;
      group.add(hit);
    }

    const core = new THREE.Mesh(
      new THREE.SphereGeometry(5.2, 16, 12),
      new THREE.MeshBasicMaterial({ color: activeAxis ? 0xffe066 : 0xffffff, depthTest: false })
    );
    core.renderOrder = 28;
    group.add(core);
    return group;
  }

  function buildMatrixHighlight(matrix, mode) {
    const group = new THREE.Group();
    if (!matrix || !mode) return group;
    const end = new THREE.Vector3(matrix[0][3], matrix[1][3], matrix[2][3]);

    const addVectorArrow = (from, to, color) => {
      const diff = new THREE.Vector3().subVectors(to, from);
      const len = diff.length();
      if (len < 1e-3) return;
      const dir = diff.clone().divideScalar(len);
      const q = new THREE.Quaternion().setFromUnitVectors(Y_UP, dir);
      const mat = new THREE.MeshBasicMaterial({ color, depthTest: false, transparent: true, opacity: 0.96 });
      const shaftLen = Math.max(2, len - 14);
      const shaft = new THREE.Mesh(new THREE.CylinderGeometry(2.5, 2.5, shaftLen, 14), mat);
      shaft.position.copy(from).addScaledVector(dir, shaftLen * 0.5);
      shaft.quaternion.copy(q);
      shaft.renderOrder = 30;
      group.add(shaft);

      const cone = new THREE.Mesh(new THREE.ConeGeometry(6.5, 16, 16), mat);
      cone.position.copy(from).addScaledVector(dir, shaftLen + 7);
      cone.quaternion.copy(q);
      cone.renderOrder = 31;
      group.add(cone);
    };

    const basisSpecs = [
      { key: 'col0', col: 0, color: 0xff6b6b },
      { key: 'col1', col: 1, color: 0x34d399 },
      { key: 'col2', col: 2, color: 0x38bdf8 }
    ];

    if (mode === 'col3') {
      addVectorArrow(new THREE.Vector3(0, 0, 0), end, 0xffd166);
      const ring = new THREE.Mesh(
        new THREE.TorusGeometry(12, 1.5, 10, 28),
        new THREE.MeshBasicMaterial({ color: 0xffd166, depthTest: false })
      );
      ring.position.copy(end);
      ring.renderOrder = 31;
      group.add(ring);
    } else {
      for (const spec of basisSpecs) {
        if (mode === spec.key || mode === 'rot') {
          const dir = new THREE.Vector3(matrix[0][spec.col], matrix[1][spec.col], matrix[2][spec.col]);
          const tip = end.clone().addScaledVector(dir, 72);
          addVectorArrow(end, tip, spec.color);
        }
      }
    }
    return group;
  }

  return {
    createSoftboxEnv,
    createMaterials,
    makeAxisTriad,
    makeDropLine,
    showLoads,
    buildWorkpiece,
    buildSerialAndParallel,
    buildDelta,
    buildStewart,
    buildManipulabilityEllipsoid,
    buildTranslationGizmo,
    buildMatrixHighlight
  };
})();

if (typeof globalThis !== 'undefined') globalThis.StudioModels = StudioModels;
