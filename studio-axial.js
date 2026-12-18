/* AXIAL • film model at 40% scale. Classic scripts also work from a local file. */
const StudioAxial = (() => {
  let pending;
  function load() {
    if (!pending) {
      pending = new Promise(resolve => {
        const script = document.createElement('script');
        script.src = 'assets/axial-meshes.js';
        script.onload = () => resolve(typeof AxialMeshes !== 'undefined');
        script.onerror = () => {
          pending = undefined;
          script.remove();
          resolve(false);
        };
        document.head.append(script);
      });
    }
    return pending;
  }

  // Material IDs follow the film's casting, machined parts, seals, enamel and markings.
  const finishes = [
    null,
    [0xf7f6ef, .17, .29], [0xb2bbc3, .68, .34], [0xd4dae2, .86, .24],
    [0x697587, .78, .31], [0x303747, .66, .32], [0x191b20, .04, .53],
    [0x0a0b10, .24, .38], [0xff3915, .29, .24], [0xff4515, .10, .23, 0xff2400],
    [0xffdbab, .04, .2, 0xff7824], [0xf1f7f7, .1, .41],
    [0x121820, .01, .47], [0xc47a43, .71, .26]
  ];

  function decode(encoded) {
    const binary = atob(encoded);
    return Uint8Array.from(binary, c => c.charCodeAt(0));
  }

  function decodeGeometry(data) {
    const packed = new DataView(decode(data.vertices).buffer);
    const count = packed.byteLength / 9;
    const positions = new Float32Array(count * 3);
    const normals = new Int8Array(count * 3);
    for (let i = 0; i < count; i++) {
      for (let k = 0; k < 3; k++) {
        positions[i * 3 + k] = packed.getInt16(i * 9 + k * 2, true) / 100;
        normals[i * 3 + k] = packed.getInt8(i * 9 + 6 + k);
      }
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geometry.setAttribute('normal', new THREE.BufferAttribute(normals, 3, true));
    geometry.setIndex(new THREE.BufferAttribute(new Uint16Array(decode(data.indices).buffer), 1));
    return geometry;
  }

  function rigidBody(data, key) {
    const geometry = decodeGeometry(data);
    let offset = 0;
    const materials = data.groups.map(([id, size], index) => {
      geometry.addGroup(offset, size, index);
      offset += size;
      const [color, metalness, roughness, emissive = 0] = finishes[id];
      const material = new THREE.MeshStandardMaterial({ color, metalness, roughness, emissive, envMapIntensity: .58 });
      // The bundled Three.js r147 uses legacy colour management.
      material.color.convertSRGBToLinear();
      material.userData.emission = emissive;
      return material;
    });
    const mesh = new THREE.Mesh(geometry, materials);
    mesh.userData.pickKey = key;
    mesh.castShadow = mesh.receiveShadow = true;
    return mesh;
  }

  function build(joints) {
    const root = new THREE.Group();
    const base = rigidBody(AxialMeshes[0], 'wrist:0');
    base.userData.particleId = 'base-0';
    root.add(base);
    let parent = root;
    const axes = joints.map((joint, i) => {
      const part = rigidBody(AxialMeshes[i + 1], 'wrist:' + i);
      part.userData.particleId = 'joint-0-'+i;
      if (i) {
        const prev = joints[i - 1];
        part.position[(prev.linkAxis ?? 'X').toLowerCase()] = prev.length;
      }
      parent.add(part);
      parent = part;
      return part;
    });
    function pose(values, selected) {
      axes.forEach((body, i) => {
        const joint = values[i];
        body.rotation[joint.axis.toLowerCase()] = joint.value * Math.PI / 180;
        for (const mat of body.material) {
          mat.emissive.setHex(selected === body.userData.pickKey ? 0x077e73 : mat.userData.emission);
        }
      });
    }
    return { root, pose };
  }

  // Use real millimetre-scale segments with depth testing so the stroke orbits with the arm.
  function buildStroke(sprite, capacity) {
    const root = new THREE.Group();
    const layers = [[1.22, 0xfff2c9, 1], [2.3, 0xff3b10, .64], [5, 0xff4012, .14]].map(([radius, color, opacity]) => {
      const mesh = new THREE.InstancedMesh(new THREE.CylinderGeometry(radius, radius, 1, 10, 1),
        new THREE.MeshBasicMaterial({ color, transparent: opacity < 1, opacity, depthWrite: opacity === 1, toneMapped: false }),
        capacity);
      mesh.material.color.convertSRGBToLinear();
      mesh.frustumCulled = false;
      mesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
      root.add(mesh);
      return mesh;
    });
    const glow = new THREE.Sprite(new THREE.SpriteMaterial({ map: sprite, color: 0xff6220, toneMapped: false,
      blending: THREE.AdditiveBlending, depthWrite: false }));
    glow.scale.set(38, 38, 1);
    root.add(glow);
    const up = new THREE.Vector3(0, 1, 0);
    const delta = new THREE.Vector3();
    const part = new THREE.Object3D();
    function draw(points, thickness = 1) {
      part.scale.x = part.scale.z = thickness;
      glow.scale.set(38*thickness,38*thickness,1);
      let n = 0;
      for (let i = 1; i < points.length; i++) {
        const [x, y, z] = points[i - 1];
        delta.fromArray(points[i]).sub(part.position.set(x, y, z));
        const length = delta.length();
        if (length < .0001) continue;
        part.position.addScaledVector(delta, .5);
        part.scale.y = length + .36*thickness;
        part.quaternion.setFromUnitVectors(up, delta.normalize());
        part.updateMatrix();
        for (const mesh of layers) mesh.setMatrixAt(n, part.matrix);
        n++;
      }
      for (const mesh of layers) {
        mesh.count = n;
        mesh.instanceMatrix.needsUpdate = true;
      }
      glow.position.fromArray(points[points.length - 1]);
    }
    return { root, draw };
  }

  // Normal to the drawing plane, with just enough elevation to see the pedestal.
  function framing() {
    return { yaw: 25 * Math.PI / 180, pitch: .105, zoom: 1, center: [178, -39, 218], radius: 342 };
  }
  return { load, build, buildStroke, framing, decodeGeometry, finishes };
})();
