/* Procedural industrial 3D robot geometry & PBR material builders for Three.js (Z-up world). */
const StudioModels = (() => {
  if (typeof THREE === 'undefined') return null;

  const Y_UP = new THREE.Vector3(0, 1, 0);
  const Z_UP = new THREE.Vector3(0, 0, 1);

  function createCarbonTexture() {
    if (typeof document === 'undefined') return null;
    const c = document.createElement('canvas');
    c.width = 64;
    c.height = 64;
    const g = c.getContext('2d');
    g.fillStyle = '#1b242c';
    g.fillRect(0, 0, 64, 64);
    g.fillStyle = '#2c3944';
    for (let y = 0; y < 64; y += 8) {
      for (let x = 0; x < 64; x += 8) {
        if (((x + y) / 8) % 2 === 0) g.fillRect(x, y, 6, 4);
        else g.fillRect(x + 2, y + 4, 6, 4);
      }
    }
    const tex = new THREE.CanvasTexture(c);
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.repeat.set(2, 10);
    return tex;
  }

  function createSoftboxEnv(renderer) {
    const pmrem = new THREE.PMREMGenerator(renderer);
    const envScene = new THREE.Scene();
    envScene.background = new THREE.Color(0x162432);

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
    // Overhead softbox + warm key + cool cyan rim
    addPanel(0xffffff, 2.2, [0, 0, 10], [12, 12, 1]);
    addPanel(0xfff1dc, 1.8, [10, -8, 6], [8, 6, 1]);
    addPanel(0x7be9dc, 1.4, [-10, 9, 4], [8, 6, 1]);
    addPanel(0x284359, 0.7, [0, 0, -10], [16, 16, 1]);

    const rt = pmrem.fromScene(envScene, 0.04);
    pmrem.dispose();
    return rt.texture;
  }

  function createMaterials(theme = 'dark') {
    const light = theme === 'light';
    const carbonTex = createCarbonTexture();
    return {
      shell: new THREE.MeshStandardMaterial({
        color: light ? 0xeef3f7 : 0xdbe6ee,
        roughness: 0.36,
        metalness: 0.16
      }),
      shellAlt: new THREE.MeshStandardMaterial({
        color: light ? 0xd2dee8 : 0x3b5368,
        roughness: 0.34,
        metalness: 0.42
      }),
      darkMetal: new THREE.MeshStandardMaterial({
        color: light ? 0x2c3e4f : 0x1b2b38,
        roughness: 0.34,
        metalness: 0.78
      }),
      brushedAluminum: new THREE.MeshStandardMaterial({
        color: light ? 0x9fb2c2 : 0x8ea6b8,
        roughness: 0.28,
        metalness: 0.84
      }),
      chrome: new THREE.MeshStandardMaterial({
        color: 0xeaf4fa,
        roughness: 0.09,
        metalness: 0.96
      }),
      carbon: new THREE.MeshStandardMaterial({
        map: carbonTex,
        color: 0xaabac6,
        roughness: 0.36,
        metalness: 0.28
      }),
      platformTop: new THREE.MeshStandardMaterial({
        color: light ? 0x1f6f70 : 0x255a60,
        roughness: 0.34,
        metalness: 0.55
      }),
      basePlate: new THREE.MeshStandardMaterial({
        color: light ? 0x475c6e : 0x243949,
        roughness: 0.42,
        metalness: 0.7
      }),
      warning: new THREE.MeshStandardMaterial({
        color: 0xf47a60,
        emissive: 0x5c190e,
        roughness: 0.35,
        metalness: 0.25,
        transparent: true,
        opacity: 0.82
      }),
      selectedRing: new THREE.MeshStandardMaterial({
        color: 0xffd782,
        emissive: 0x996515,
        roughness: 0.25,
        metalness: 0.6
      }),
      accents: ['#4ce0c9', '#7fa6ff', '#f5b461', '#c792f5', '#6bc5e8', '#f08ca4', '#98db6e', '#f2d06b'].map(hex =>
        new THREE.MeshStandardMaterial({
          color: new THREE.Color(hex),
          roughness: 0.28,
          metalness: 0.48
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

  function makeCylinderBetween(startArr, endArr, radiusTop, radiusBottom, material, radialSegments = 20) {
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

    // Main base cylinder (extends from z=0 down to z=-height)
    const base = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius * 1.08, height, 28), mats.basePlate);
    base.rotation.x = Math.PI / 2;
    base.position.z = -height * 0.5;
    base.castShadow = true;
    base.receiveShadow = true;
    group.add(base);

    // Upper machined flange ring
    const flange = new THREE.Mesh(new THREE.CylinderGeometry(radius * 0.78, radius * 0.85, 4.5, 24), mats.darkMetal);
    flange.rotation.x = Math.PI / 2;
    flange.position.z = 2.25;
    flange.castShadow = true;
    group.add(flange);

    // 6 mounting hex bolts
    const boltGeom = new THREE.CylinderGeometry(2.2, 2.2, 2.4, 6);
    for (let i = 0; i < 6; i++) {
      const a = (i * Math.PI) / 3;
      const bolt = new THREE.Mesh(boltGeom, mats.chrome);
      bolt.rotation.x = Math.PI / 2;
      bolt.position.set(Math.cos(a) * radius * 0.88, Math.sin(a) * radius * 0.88, 0.8);
      group.add(bolt);
    }
    return group;
  }

  function makeExtrudedPlate(outline3D, thicknessVec, material, bevel = 1.6) {
    if (!outline3D || outline3D.length < 3) return new THREE.Group();
    const center = new THREE.Vector3();
    outline3D.forEach(p => center.add(new THREE.Vector3(...p)));
    center.divideScalar(outline3D.length);

    const thick = new THREE.Vector3(...thicknessVec);
    const depth = thick.length() || 10;
    const normal = thick.clone().normalize().negate(); // outward top normal

    // Build orthonormal basis (u, v, normal) on the plate plane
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
    // Extrude goes along +Z in local coords; shift so local Z=0 is top face and -depth is bottom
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

    // Ground target ring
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

    // Mounting wrist flange along local +X
    const flange = new THREE.Mesh(new THREE.CylinderGeometry(9.5, 10.5, 6, 20), mats.darkMetal);
    flange.rotation.z = -Math.PI / 2;
    flange.position.x = 3;
    flange.castShadow = true;
    group.add(flange);

    if (type === 'suction') {
      const neck = new THREE.Mesh(new THREE.CylinderGeometry(4, 5.5, 12, 16), mats.brushedAluminum);
      neck.rotation.z = -Math.PI / 2;
      neck.position.x = 12;
      group.add(neck);
      const cup = new THREE.Mesh(new THREE.CylinderGeometry(11, 5, 9, 20), mats.accents[0]);
      cup.rotation.z = -Math.PI / 2;
      cup.position.x = 22;
      group.add(cup);
    } else if (type === 'laser') {
      const body = new THREE.Mesh(new THREE.BoxGeometry(16, 12, 10), mats.darkMetal);
      body.position.x = 14;
      group.add(body);
      const lens = new THREE.Mesh(new THREE.CylinderGeometry(3.2, 3.2, 2, 16), mats.warning);
      lens.rotation.z = -Math.PI / 2;
      lens.position.x = 23;
      group.add(lens);
      const beam = new THREE.Mesh(
        new THREE.CylinderGeometry(0.6, 0.6, 28, 8),
        new THREE.MeshBasicMaterial({ color: 0xff5e5e, transparent: true, opacity: 0.65 })
      );
      beam.rotation.z = -Math.PI / 2;
      beam.position.x = 37;
      group.add(beam);
    } else {
      // Default: parallel 2-finger industrial gripper
      const palm = new THREE.Mesh(new THREE.BoxGeometry(8, 24, 12), mats.shellAlt);
      palm.position.x = 10;
      palm.castShadow = true;
      group.add(palm);
      for (const side of [-1, 1]) {
        const finger = new THREE.Mesh(new THREE.BoxGeometry(16, 3.8, 7.5), mats.chrome);
        finger.position.set(21, side * 8.5, 0);
        finger.castShadow = true;
        group.add(finger);
        const pad = new THREE.Mesh(new THREE.BoxGeometry(8, 1.8, 7.2), mats.accents[0]);
        pad.position.set(24.5, side * 6.2, 0);
        group.add(pad);
      }
    }
    return group;
  }

  function makeUniversalJoint(posArr, mats, scaleFactor = 1) {
    const g = new THREE.Group();
    g.position.set(...posArr);
    const sphere = new THREE.Mesh(new THREE.SphereGeometry(5.5 * scaleFactor, 16, 12), mats.darkMetal);
    sphere.castShadow = true;
    g.add(sphere);
    const pinA = new THREE.Mesh(new THREE.CylinderGeometry(1.7 * scaleFactor, 1.7 * scaleFactor, 14 * scaleFactor, 10), mats.chrome);
    const pinB = pinA.clone();
    pinB.rotation.z = Math.PI / 2;
    g.add(pinA, pinB);
    return g;
  }

  function buildSerialAndParallel(scene, mats, inspected, options = {}) {
    const root = new THREE.Group();
    const { add, scale, jointRange, closureTolerance, position } = RobotStudio;
    const platform = scene.platform;
    const openLoop = platform && platform.maximumError > closureTolerance;
    const feet = platform ? scene.chains.map(chain => chain.segments[0].origin) : [[0, 0, 0]];
    const effectorType = options.effector || 'gripper';

    feet.forEach(origin => {
      root.add(makeBoltedPedestal(origin, platform ? 20 : 32, 12, mats));
    });

    scene.chains.forEach((chain, groupIdx) => {
      chain.segments.forEach((segment, index) => {
        const key = `${platform ? groupIdx : 'wrist'}:${index}`;
        const selected = key === inspected;
        const accentMat = selected ? mats.selectedRing : mats.accents[(platform ? groupIdx : index) % mats.accents.length];
        const partGroup = new THREE.Group();

        if (segment.type === 'P') {
          const travel = jointRange(segment) + (platform ? 0 : 18);
          const low = add(segment.origin, scale(segment.axis, -travel));
          const high = add(segment.origin, scale(segment.axis, travel));
          // Build twin chrome rails + central leadscrew
          const axisVec = new THREE.Vector3(...segment.axis).normalize();
          const ref = Math.abs(axisVec.z) < 0.9 ? Z_UP : new THREE.Vector3(1, 0, 0);
          const perp = new THREE.Vector3().crossVectors(axisVec, ref).normalize();
          const railOff = platform ? 4.2 : 6.2;

          for (const side of [-1, 1]) {
            const o = [perp.x * railOff * side, perp.y * railOff * side, perp.z * railOff * side];
            partGroup.add(makeCylinderBetween(add(low, o), add(high, o), platform ? 1.8 : 2.5, platform ? 1.8 : 2.5, mats.chrome, 12));
          }
          partGroup.add(makeCylinderBetween(low, high, platform ? 1.5 : 2.1, platform ? 1.5 : 2.1, mats.darkMetal, 10));

          // End stops
          for (const stopPt of [low, high]) {
            const cap = new THREE.Mesh(new THREE.CylinderGeometry(platform ? 6 : 9, platform ? 6 : 9, 6, 16), mats.darkMetal);
            cap.position.set(...stopPt);
            cap.quaternion.setFromUnitVectors(Y_UP, axisVec);
            cap.castShadow = true;
            partGroup.add(cap);
          }

          // Sliding carriage housing
          const cStart = add(segment.actuator, scale(segment.axis, -12));
          const cEnd = add(segment.actuator, scale(segment.axis, 12));
          partGroup.add(makeCylinderBetween(cStart, cEnd, platform ? 9.5 : 13, platform ? 9.5 : 13, mats.shellAlt, 18));
          // Accent collar on carriage
          const ringStart = add(segment.actuator, scale(segment.axis, -3));
          const ringEnd = add(segment.actuator, scale(segment.axis, 3));
          partGroup.add(makeCylinderBetween(ringStart, ringEnd, platform ? 10.2 : 13.8, platform ? 10.2 : 13.8, accentMat, 20));
        } else {
          // Rotary joint: harmonic drive housing + stepped dark endcaps + glowing accent ring
          const half = platform ? 10 : 16;
          const hStart = add(segment.actuator, scale(segment.axis, -half));
          const hEnd = add(segment.actuator, scale(segment.axis, half));
          const r = platform ? 9.5 : 13.5;
          partGroup.add(makeCylinderBetween(hStart, hEnd, r, r, mats.shellAlt, 24));

          // Stepped endcaps
          const capA = add(segment.actuator, scale(segment.axis, -half - 2.5));
          const capB = add(segment.actuator, scale(segment.axis, half + 2.5));
          partGroup.add(makeCylinderBetween(capA, hStart, r * 0.78, r * 0.92, mats.darkMetal, 20));
          partGroup.add(makeCylinderBetween(hEnd, capB, r * 0.92, r * 0.78, mats.darkMetal, 20));

          // Accent ring in the middle of the joint
          const rA = add(segment.actuator, scale(segment.axis, -2.2));
          const rB = add(segment.actuator, scale(segment.axis, 2.2));
          partGroup.add(makeCylinderBetween(rA, rB, r + 1.0, r + 1.0, accentMat, 24));
        }

        // Sculpted industrial link connecting actuator -> end
        const linkLen = Math.hypot(
          segment.end[0] - segment.actuator[0],
          segment.end[1] - segment.actuator[1],
          segment.end[2] - segment.actuator[2]
        );
        if (linkLen > 2) {
          const linkR = platform ? 6.5 : 8.5;
          partGroup.add(makeCylinderBetween(segment.actuator, segment.end, linkR * 0.86, linkR, mats.shell, 20));
          // Cable clamp / collar band at midpoint
          const midA = add(segment.actuator, scale(RobotStudio.subtract(segment.end, segment.actuator), 0.45));
          const midB = add(segment.actuator, scale(RobotStudio.subtract(segment.end, segment.actuator), 0.55));
          partGroup.add(makeCylinderBetween(midA, midB, linkR * 1.02, linkR * 1.02, mats.darkMetal, 18));
        }

        // Selected joint rotation/translation axis indicator arrow
        if (selected) {
          const dir = new THREE.Vector3(...segment.axis).normalize();
          const orig = new THREE.Vector3(...segment.origin).addScaledVector(dir, -30);
          partGroup.add(new THREE.ArrowHelper(dir, orig, 88, 0xffd782, 12, 7));
        }

        tagPickable(partGroup, key);
        root.add(partGroup);
      });
    });

    if (platform) {
      if (!openLoop) {
        const normal = platform.matrix.slice(0, 3).map(row => row[2]);
        root.add(makeExtrudedPlate(platform.outline, scale(normal, -9), mats.platformTop, 1.5));
      } else {
        const pts = [...platform.outline, platform.outline[0]].map(p => new THREE.Vector3(...p));
        const g = new THREE.BufferGeometry().setFromPoints(pts);
        const line = new THREE.Line(g, new THREE.LineDashedMaterial({ color: 0xf49f87, dashSize: 6, gapSize: 4 }));
        line.computeLineDistances();
        root.add(line);
      }
      platform.attached.forEach((p, idx) => {
        const warn = platform.errors[idx] > closureTolerance;
        const ball = new THREE.Mesh(new THREE.SphereGeometry(4.5, 14, 10), warn ? mats.warning : mats.chrome);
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
    if (!reference) root.add(makeAxisTriad(scene.matrix, 40));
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
    buildSerialAndParallel,
    buildDelta,
    buildStewart,
    buildManipulabilityEllipsoid,
    buildTranslationGizmo,
    buildMatrixHighlight
  };
})();

if (typeof globalThis !== 'undefined') globalThis.StudioModels = StudioModels;
