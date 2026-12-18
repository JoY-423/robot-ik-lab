/* RoboLab's Blender component library. Dimensions and poses stay in the Studio
 * millimetre frame. A pose update reuses the bodies, textures and GPU buffers. */
const StudioHardware = (() => {
  function create() {
    const V = THREE.Vector3, Q = THREE.Quaternion;
    const axis = { X: new V(1,0,0), Y: new V(0,1,0), Z: new V(0,0,1) };
    const rot = (key, angle) => new Q().setFromAxisAngle(axis[key], angle);
    const unit = new Q();
    const pos = a => new V(...a);
    const towards = (from, to) => new Q().setFromUnitVectors(from, to.clone().normalize());
    const asQuat = r => new Q().setFromRotationMatrix(new THREE.Matrix4().set(
      ...r[0].slice(0,3),0, ...r[1].slice(0,3),0, ...r[2].slice(0,3),0, 0,0,0,1));
    const partData = new Map();
    const root = new THREE.Group();
    const pool = [];
    let cursor = 0, selected = '', particleId;

    // UV addresses the film's finish table. One draw call per component even
    // with separate paint, rubber, chrome and engraving on the same housing.
    const colors = new Uint8Array(64), metals = new Uint8Array(64);
    StudioAxial.finishes.forEach((f, i) => {
      if (!f) return;
      const [rgb, metalness, roughness] = f;
      colors.set([rgb >> 16, rgb >> 8 & 255, rgb & 255, 255], i * 4);
      metals.set([0, Math.round(255 * roughness), Math.round(255 * metalness), 255], i * 4);
    });
    const paint = new THREE.DataTexture(colors, 16, 1);
    const pbr = new THREE.DataTexture(metals, 16, 1);
    paint.encoding = THREE.sRGBEncoding;
    paint.needsUpdate = pbr.needsUpdate = true;
    const enamel = new THREE.MeshStandardMaterial({ map: paint, metalnessMap: pbr,
      roughnessMap: pbr, metalness: 1, roughness: 1, envMapIntensity: .58 });
    const highlight = enamel.clone();
    highlight.emissive.setHex(0x077e73);
    const warn = new THREE.MeshStandardMaterial({ color: 0xd91608, emissive: 0x660300, roughness: .38 });
    const stock = new Map();
    const cylinder = new THREE.CylinderGeometry(1, 1, 1, 24).rotateX(Math.PI/2).translate(0,0,.5);
    const plate = new THREE.CylinderGeometry(1, 1, 1, 32).rotateX(Math.PI/2);
    const steel = new THREE.MeshStandardMaterial({ color: 0x687888, roughness: .28, metalness: .75, envMapIntensity: .55 });
    const graphite = new THREE.MeshStandardMaterial({ color: 0x10171e, roughness: .38, metalness: .62, envMapIntensity: .42 });

    function geometry(name) {
      if (partData.has(name)) return partData.get(name);
      const data = StudioParts[name];
      const g = StudioAxial.decodeGeometry(data);
      const uv = new Float32Array(g.attributes.position.count * 2);
      let offset = 0;
      for (const [finish, count] of data.groups) {
        for (let i = 0; i < count; i++) {
          const v = g.index.array[offset++] * 2;
          uv[v] = (finish + .5) / 16;
          uv[v + 1] = .5;
        }
      }
      g.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
      partData.set(name, g);
      return g;
    }

    function put(name, p, q, sx, sy, sz, key = '', material) {
      const g = typeof name === 'string' ? geometry(name) : name;
      const m = material || (key && selected === key ? highlight : enamel);
      let body = pool[cursor++];
      if (!body) {
        body = new THREE.Mesh(g, m);
        body.castShadow = body.receiveShadow = true;
        pool.push(body);
      }
      if (!body.parent) root.add(body);
      body.geometry = g;
      body.material = m;
      body.name = typeof name === 'string' ? name : 'shaft';
      body.userData.pickKey = key;
      body.userData.particleId = particleId;
      body.userData.cellIndex = undefined;
      body.position.copy(p);
      body.quaternion.copy(q);
      body.scale.set(sx, sy, sz);
      return body;
    }

    function uniform(name, p, q, s, key, material) {
      return put(name, p, q, s, s, s, key, material);
    }

    function shaft(name, a, b, width, key, material) {
      const diff = b.clone().sub(a);
      if (diff.lengthSq() < 1e-8) return;
      return put(name, a, towards(axis.Z, diff), width, width,
        diff.length() / (name === cylinder ? 1 : 100), key, material);
    }

    function beam(name, a, b, diameterScale, key, q, tube) {
      const diff = b.clone().sub(a);
      const length = diff.length();
      if (length < .001) return;
      if (tube) {
        // In the load view the exposed stock has the exact analysis diameter.
        if (!stock.has(tube.material)) {
          const color = new THREE.Color(Engineering.materials[tube.material].color).convertSRGBToLinear();
          stock.set(tube.material, new THREE.MeshStandardMaterial({ color, metalness: .58, roughness: .34, envMapIntensity: .54 }));
        }
        const radius = tube.diameter / 2;
        shaft(cylinder, a, b, radius, key, selected === key ? highlight : stock.get(tube.material));
        for (const t of [.19, .82]) {
          const p = a.clone().lerp(b,t);
          put(plate, p, towards(axis.Z, diff), radius * 1.09, radius * 1.09, Math.min(6,.055*length), key, graphite);
        }
      } else {
        put(name, a, q || towards(axis.X, diff), length / 100, diameterScale, diameterScale, key);
      }
    }

    function foot(p, radius, height, key) {
      put('foot', p.clone().addScaledVector(axis.Z, -height), unit, radius/42, radius/42, height/18, key);
    }

    function slide(seg, key, q, size, parallel) {
      const dir = pos(seg.axis), origin = pos(seg.origin), pad = parallel ? 0 : 17;
      const lo = origin.clone().addScaledVector(dir, seg.min - pad);
      const span = seg.max - seg.min + 2 * pad;
      if (span > 0) put('guide', lo, q, size, size, span/100, key).userData.particleId = particleId+'-guide';
      uniform('slider', pos(seg.actuator), q, size, key);
    }

    function toolAt(end, q, type, span, key, gap) {
      const jointPart = particleId;
      particleId = 'tool';
      const start = end.clone().addScaledVector(axis.X.clone().applyQuaternion(q), -span);
      const width = Math.max(.37, Math.min(1.05, span / 37));
      put(type, start, q, span/40, width, width, key);
      if (type === 'gripper') {
        // The finger pad starts 5.05 mm from the centreline in the master mesh.
        const shift = (gap ?? width*6.4) - width*5.05;
        for (const facing of [q, q.clone().multiply(rot('X', Math.PI))]) {
          const at = start.clone().addScaledVector(axis.Z.clone().applyQuaternion(facing), shift);
          put('finger', at, facing, span/40, width, width, key);
        }
      }
      particleId = jointPart;
      return start;
    }

    function serial(data, effector) {
      const { joints } = data;
      const { segments } = data.chains[0];
      const tube = data.engineering?.tube;
      const code = joints.map(j => j.type + j.axis).join('');
      const scara = isScara(joints);
      const cobot = code === 'RZRYRYRYRZRX';
      const puma = code === 'RZRYRYRZRYRZ';
      const waist = joints[0].axis === 'Z' && joints[0].type === 'R' && joints[0].linkAxis === 'Z';
      const table = mounted(data);
      const q = new Q();
      const base = new V();
      particleId = 'base-0';
      if (scara && !table) {
        const low = new V(0,0,-138);
        foot(low, 44, 18, 'wrist:0');
        put('scaraTower', low, rot('Z',.17), 1,1,1.38,'wrist:0');
      } else {
        foot(base, cobot ? 32 : 43, table ? Engineering.pedestalHeight : 18, 'wrist:0');
      }
      joints.forEach((j, i) => {
        particleId = 'joint-0-'+i;
        const seg = segments[i];
        const key = 'wrist:' + i;
        const origin = pos(seg.origin), moving = pos(seg.actuator), end = pos(seg.end);
        if (j.type === 'R') q.multiply(rot(j.axis, j.value * Math.PI/180));
        const linkAxis = j.linkAxis ?? 'X';
        const jointQ = q.clone().multiply(towards(axis.Z, axis[j.axis]));
        const linkQ = q.clone().multiply(towards(axis.X, axis[linkAxis]));
        const last = i === joints.length - 1;
        const size = Math.min(1.2, .63 + j.length/235, Math.max(.49, 1.31 - .155*i));
        if (i === 0 && waist && !last) {
          const width = cobot ? .74 : Math.min(1.04, .62 + j.length/246);
          put('tower', origin, q, width, width, j.length/100, key);
          return;
        }
        const coaxial = j.type === 'P' && j.axis === linkAxis;
        if (j.type === 'P') {
          if (coaxial) uniform('seal', origin, jointQ, size, key).userData.particleId = particleId+'-guide';
          else if (scara) {
            uniform('seal',origin,jointQ,1.15,key).userData.particleId = particleId+'-guide';
            shaft('linear',moving,moving.clone().addScaledVector(axis.Z,140),.97,key);
            if (j.value > 0) shaft(cylinder,origin,moving,7,key,steel);
            uniform('seal',moving,jointQ,.79,key);
          } else slide(seg,key,jointQ,size,false);
        } else {
          const r = scara ? [1.35,1.05,.7,.62][i] : size;
          const depth = scara ? r*.74 : (i===1 && waist ? Math.max(1.21,r*1.1) : r*.92);
          put('bearing', origin, jointQ, r, r, depth, key);
        }
        const isQuill = scara && last;
        if (isQuill) {
          // The last offset is horizontal. Raise the wrist bridge by the length
          // of the downward tool so its contact plane is exactly the FK plane.
          const top = origin.clone().addScaledVector(axis.Z, 28);
          const chuck = toolAt(end, q.clone().multiply(rot('Y',Math.PI/2)), effector, 28, key);
          shaft('linear', origin, top, .86, key);
          beam('coupler', top, chuck, .62, key, linkQ, tube);
          return;
        }
        const stop = last ? toolAt(end, linkQ, effector, Math.min(44,j.length*.75), key, data.showcase?.gap) : end;
        if (coaxial) {
          // The moving section follows the signed travel, including through zero.
          shaft('linear', origin, moving, size, key);
          shaft('linear', moving, stop, .91*size, key);
          put('seal', moving, jointQ, .76*size,.76*size,.46, key);
          return;
        }
        const shape = scara && i < 2 ? 'paddle' : cobot && i===1 ? 'cobot' : cobot && i===2 ? 'forearm'
          : j.length < 74 || last ? 'coupler' : i===1 || (!puma && i===0) ? 'cast' : 'fork';
        const start = scara && i<2 ? moving.clone().addScaledVector(axis.Z,i ? 8 : -8) : moving;
        if (scara && i<2) stop.z = start.z;
        beam(shape, start, stop, (cobot ? 1.01 : .93) * size, key, linkQ, tube);
      });
    }

    function delta(mech) {
      particleId = 'base';
      const height = mech.legs[0]?.base[2] ?? DeltaRobot.geometry.baseHeight;
      put('canopy', new V(0,0,height), unit,1,1,1);
      for (const [index,leg] of mech.legs.entries()) {
        particleId = 'arm-'+index;
        const a = pos(leg.base), b = pos(leg.elbow);
        const angle = Math.atan2(a.y, a.x);
        const tilt = Math.atan2(a.z-b.z, Math.hypot(a.x-b.x,a.y-b.y));
        const linkQ = rot('Z',angle).multiply(rot('Y',tilt));
        put('bearing', a, linkQ.clone().multiply(rot('X',-Math.PI/2)), 1.12,1.12,1.87);
        beam('fork',a,b,.8,'',linkQ);
        const [left, right] = leg.elbowPair.map(pos);
        shaft(cylinder,left,right,5.2,'',graphite);
        for (const elbow of [left,right]) uniform('ball',elbow,unit,1);
        if (mech.kind !== 'valid' || !leg.mounts) continue;
        particleId = 'rods-'+index;
        leg.mounts.forEach((point, i) => {
          const mount = pos(point);
          shaft('tie', i ? right : left, mount, 1.05);
          uniform('ball',mount,unit,.96);
        });
      }
      if (mech.kind === 'valid') {
        particleId = 'platform';
        const c = pos(mech.center);
        uniform('spider', c, unit, 1);
        put('suction', c.addScaledVector(axis.Z,-11), rot('Y',Math.PI/2), .575,.94,.94);
      }
    }

    function stewart(mech) {
      const q = asQuat(mech.rotation);
      particleId = 'base';
      uniform('lowerDeck', new V(), unit, 1);
      particleId = 'platform';
      uniform('movingDeck', pos(mech.center), q, 1, '', mech.kind === 'valid' ? enamel : warn);
      for (const [index,leg] of mech.legs.entries()) {
        particleId = 'leg-'+index;
        const low = pos(leg.base), high = pos(leg.mount);
        const a = Math.atan2(low.y,low.x);
        uniform('clevis', low, rot('Z', a), 1);
        uniform('clevis', high, q.clone().multiply(rot('X',Math.PI)), 1);
        if (leg.withinStroke) {
          const { barrelEnd, shaftStart } = StewartRobot.legSegments(leg);
          shaft('barrel',low,pos(barrelEnd),1.15);
          shaft('piston',pos(shaftStart),high,1.14);
        } else {
          shaft(cylinder,low,high,5.6,'',warn);
        }
      }
    }

    function parallel(data) {
      const platform = data.platform;
      const closed = platform.maximumError <= RobotStudio.closureTolerance;
      for (const [k, chain] of data.chains.entries()) {
        const first = chain.segments[0];
        const low = pos(first.origin);
        if (first.type === 'P' && first.axis[2] === 1) low.z += first.min;
        particleId = 'base-'+k;
        foot(low,28,16,k+':0');
        chain.segments.forEach((seg, i) => {
          particleId = 'joint-'+k+'-'+i;
          const key = k + ':' + i, a = pos(seg.actuator), b = pos(seg.end);
          const q = towards(axis.Z,pos(seg.axis));
          if (seg.type === 'P') slide(seg,key,q,1.04,true);
          else uniform('bearing',a,q,.76,key);
          beam(i ? 'coupler' : 'cobot',a,b,.72,key);
          uniform('ball',b,q,1.25,key);
        });
      }
      if (closed) {
        particleId = 'platform';
        uniform('liftDeck',pos(RobotStudio.position(platform.matrix)),asQuat(platform.matrix),1);
        for (const point of platform.attached) uniform('clevis',pos(point),rot('X',Math.PI),1);
      }
    }

    function update(data, effector, inspected) {
      cursor = 0;
      selected = inspected;
      if (data.mechanism?.topology === 'delta') delta(data.mechanism);
      else if (data.mechanism?.topology === 'stewart') stewart(data.mechanism);
      else if (data.platform) parallel(data);
      else serial(data, effector);
      particleId = undefined;
      data.engineering?.objects.forEach((item,i) => {
        if (item.kind !== 'table' || !item.visible) return;
        const [w,d,h] = item.size;
        const s = Math.min(1,(w-104)/310,(h-20)/65,d/140);
        if (s < .55) return;
        const q = rot('Z',item.yaw*Math.PI/180);
        const p = new V(0,-d/2+21*s,h-20-26*s).applyQuaternion(q).add(pos(item.pos));
        uniform('fascia',p,q,s).userData.cellIndex = i;
      });
      const transfer = data.showcase?.transfer;
      if (transfer && !mounted(data)) {
        const z = floor(data);
        const radius = transfer.size === 1 ? 1 : transfer.size * .82;
        for (const [x,y,top] of [transfer.source, transfer.destination]) {
          const height = Math.min(25, top-z);
          if (top-z > height) put('stand', new V(x,y,z), unit, radius,radius,(top-z-height)/100);
          put('nest', new V(x,y,top-height), unit, radius,radius,height/25);
        }
        put('blank', pos(transfer.position), unit, transfer.size,transfer.size,1);
      }
      while (root.children.length > cursor) root.remove(root.children.at(-1));
    }

    return { root, update };
  }

  function mounted(data) {
    return data.engineering?.objects.some(o => o.kind === 'table' && o.visible
      && Math.abs(o.pos[2] + o.size[2] + Engineering.pedestalHeight) < .001);
  }

  function isScara(joints) {
    return joints?.map(j=>j.type+j.axis).join('') === 'RZRZPZRZ'
      && joints.every(j => (j.linkAxis ?? 'X') === 'X');
  }

  function floor(data) {
    if (!data || data.axial || data.mechanism?.topology === 'delta') return 0;
    if (data.mechanism) return -36;
    if (data.platform) return Math.min(...data.chains.map(({segments:[s]}) =>
      (s.type === 'P' && s.axis[2] === 1 ? s.min : 0) - 16));
    if (mounted(data)) return -Engineering.pedestalHeight;
    return isScara(data.joints) ? -156 : -18;
  }

  function guides(data, theme, inspected, mats) {
    const root = new THREE.Group(), platform = data.platform;
    const mech = data.mechanism;
    if (mech && !mech.center) return root;
    const matrix = mech ? (mech.rotation || [[1,0,0],[0,1,0],[0,0,1]]).map((v,i)=>[...v,mech.center[i]]) : data.matrix;
    const tip = RobotStudio.position(matrix);
    if (platform && platform.maximumError > RobotStudio.closureTolerance) {
      // A broken closure must never be made to look like a rigid assembly.
      function gap(points, color) {
        const geometry = new THREE.BufferGeometry().setFromPoints(points.map(p=>new THREE.Vector3(...p)));
        const line = new THREE.Line(geometry,new THREE.LineDashedMaterial({color,dashSize:5,gapSize:3,depthTest:false}));
        line.computeLineDistances();
        line.renderOrder = 8;
        root.add(line);
      }
      gap([...platform.outline, platform.outline[0]],0xffaf75);
      platform.attached.forEach((p,i) => {
        if (platform.errors[i] <= RobotStudio.closureTolerance) return;
        const ball = new THREE.Mesh(new THREE.SphereGeometry(5,12,8),mats.warning);
        ball.position.set(...p);
        root.add(ball);
        gap([p,platform.endpoints[i]],0xff6258);
      });
    } else if (data.showcase?.id === 'ur-6dof') {
      root.add(StudioModels.makeAxisTriad(matrix, 32));
      const point = new THREE.Mesh(new THREE.SphereGeometry(3,12,8),new THREE.MeshBasicMaterial({color:0xff6b38}));
      point.position.set(...tip);
      root.add(point);
    } else if (!data.showcase && (!platform || platform.fullOrientation) && (!mech || mech.kind === 'valid')) {
      root.add(StudioModels.makeAxisTriad(matrix,mech ? 34 : 29));
    }
    if (inspected) {
      const [branch,i] = inspected.split(':');
      const seg = data.chains[branch==='wrist'?0:+branch]?.segments[+i];
      if (seg) {
        const dir = new THREE.Vector3(...seg.axis);
        root.add(new THREE.ArrowHelper(dir,new THREE.Vector3(...seg.origin).addScaledVector(dir,-28),83,0xffc55a,11,6));
      }
    }
    if (!data.showcase) root.add(StudioModels.makeDropLine(tip,theme));
    if (data.engineering?.arrows) StudioModels.showLoads(root,data.engineering.arrows);
    return root;
  }

  return { create, floor, isScara, guides };
})();
