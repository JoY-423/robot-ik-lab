const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const THREE = require('../vendor/three.min.js');
const E = require('../engineering-core');
const R = require('../studio-core');
const Delta = require('../delta-core');
const Stewart = require('../stewart-core');
const D = require('../studio-demos');
const P = require('../studio-presets');
const particles = require('../studio-particles');

const ctx = vm.createContext({THREE,atob,RobotStudio:R,Engineering:E,DeltaRobot:Delta,StewartRobot:Stewart});
for (const name of ['assets/studio-parts.js','studio-axial.js','studio-hardware.js','studio-models.js','studio-surface.js']) {
  vm.runInContext(fs.readFileSync(path.join(__dirname,'..',name),'utf8'),ctx,{filename:name});
}
const [H,A,parts,models] = vm.runInContext('[StudioHardware, StudioAxial, StudioParts, StudioModels]',ctx);
const surface = vm.runInContext('StudioSurface',ctx);
const close = (a,b) => assert.ok(Math.hypot(...R.subtract(a,b))<1e-5, a+' ≠ '+b);
function world(mesh,point=[0,0,0]) {
  mesh.updateWorldMatrix(true,false);
  return mesh.localToWorld(new THREE.Vector3(...point)).toArray();
}
const find = (rig,name) => rig.root.children.filter(m=>m.name===name);
function serial(rig,id,t) {
  const arm = id==='practice' ? D.practice() : id==='assembly' ? E.exampleScene() : P.get(id);
  const {joints,effector,objects=[]} = arm;
  const q = E.sample(E.parseCSV(D.recording(id),joints),t);
  joints.forEach((j,i)=>{j.value=q[i]});
  const chain = R.forward(joints);
  const tip = R.position(chain.matrix);
  const data = {joints,chains:[chain],matrix:chain.matrix,engineering:{objects},showcase:D.frame(id,t,tip)};
  rig.update(data,effector,'');
  return {tip,effector,chain,data};
}

test('packed industrial parts have valid triangles, normals and disjoint material ranges', () => {
  for (const [name,part] of Object.entries(parts)) {
    const {attributes,index} = A.decodeGeometry(part);
    const n = attributes.position.count;
    assert.ok(n>0 && n<=65536 && attributes.normal.count===n,name);
    assert.ok(attributes.position.array.every(Number.isFinite));
    const owner = new Uint8Array(n);
    let count = 0;
    for (const [finish,size] of part.groups) {
      assert.ok(A.finishes[finish] && size%3===0 && size>0);
      for (let i=0; i<size; i++) {
        const v = index.array[count++];
        if (v>=n || (owner[v] && owner[v]!==finish)) assert.fail(name);
        owner[v] = finish;
      }
    }
    assert.equal(index.count,count,name);
    assert.ok(owner.every(v=>v>0));
  }
});

test('tools follow FK at non-key frames and bodies keep their pick IDs across motion', () => {
  const rig = H.create();
  for (const id of ['default-4dof','scara-4dof','ur-6dof','puma-6dof','practice','assembly']) {
    for (const f of [0,.193,.525,.848,1]) {
      const {tip,effector,chain} = serial(rig,id,D.get(id).duration*f);
      const tool = find(rig,effector)[0];
      close(world(tool,[40,0,0]),tip);
      const tags = rig.root.children.map(m=>m.userData.pickKey);
      for (const [i,seg] of chain.segments.entries()) {
        const tag='wrist:'+i;
        assert.ok(tags.includes(tag),id+' '+tag);
        if (seg.type==='R' && i>0) {
          const bearing = find(rig,'bearing').find(m=>m.userData.pickKey===tag);
          close(world(bearing),seg.origin);
          close(new THREE.Vector3(0,0,1).applyQuaternion(bearing.quaternion).toArray(),seg.axis);
        }
      }
      assert.equal(find(rig,'finger').length,effector==='gripper' ? 2 : 0);
      assert.ok(rig.root.children.every(m=>m.matrixWorld.elements.every(Number.isFinite)));
    }
  }
});

test('gripper pads close around the sleeve and the mesh pool survives a workcell switch', () => {
  const rig=H.create();
  const frame = t=>serial(rig,'default-4dof',t);
  frame(.5);
  const pool=rig.root.children.slice();
  const width = () => {
    const [a,b]=find(rig,'finger').map(m=>world(m,[36.8,0,5.05]));
    return Math.hypot(...R.subtract(a,b));
  };
  assert.ok(width()>24);
  const {tip,data}=frame(3.1);
  assert.ok(Math.abs(width()-18.2)<1e-6);
  close(world(find(rig,'blank')[0],[0,0,5.5]),tip);
  for (const [i,seat] of find(rig,'nest').entries()) {
    close(world(seat,[0,0,25]),data.showcase.transfer[i?'destination':'source']);
  }
  assert.ok(pool.every((obj,i)=>obj===rig.root.children[i]));
  const cell=serial(rig,'assembly',1);
  assert.equal(find(rig,'fascia')[0].userData.cellIndex,0);
  assert.equal(H.floor(cell.data),-E.pedestalHeight);
  frame(4);
  assert.ok(rig.root.children.every(m=>m.userData.cellIndex===undefined));
});

test('Delta tie rods connect every ball pair and the cup meets the sleeve', () => {
  const rig=H.create();
  for (const t of [0,1,2.11,3,4.3,5]) {
    const target=D.sample('delta-pick',t);
    const mech=Delta.evaluate(Delta.inverse(target).angles);
    rig.update({mechanism:{...mech,topology:'delta'},showcase:D.frame('delta-pick',t,mech.center)});
    const ties=find(rig,'tie');
    assert.equal(ties.length,6);
    for (const [k,leg] of mech.legs.entries()) {
      for (const i of [0,1]) {
        close(world(ties[2*k+i]),leg.elbowPair[i]);
        close(world(ties[2*k+i],[0,0,100]),leg.mounts[i]);
      }
    }
    if (t>=1 && t<=4.3) close(world(find(rig,'suction')[0],[40,0,0]),world(find(rig,'blank')[0],[0,0,11]));
  }
});

test('Stewart actuator meshes follow calculated cylinder segments and invalid legs are flagged', () => {
  const rig=H.create();
  for (const t of [0,1.61,3.3,5.1,7.7]) {
    const mech=Stewart.evaluate(D.sample('stewart-sim',t));
    rig.update({mechanism:{...mech,topology:'stewart'}});
    close(world(find(rig,'movingDeck')[0]),mech.center);
    for (const [i,leg] of mech.legs.entries()) {
      const {barrelEnd,shaftStart}=Stewart.legSegments(leg);
      close(world(find(rig,'barrel')[i]),leg.base);
      close(world(find(rig,'barrel')[i],[0,0,100]),barrelEnd);
      close(world(find(rig,'piston')[i]),shaftStart);
      close(world(find(rig,'piston')[i],[0,0,100]),leg.mount);
    }
  }
  const invalid=Stewart.evaluate([0,0,450,0,0,0]);
  rig.update({mechanism:{...invalid,topology:'stewart'}});
  assert.equal(find(rig,'shaft').length,6);
  assert.equal(find(rig,'piston').length,0);
});

test('a broken three-branch linkage never displays a rigid moving deck', () => {
  const rig=H.create();
  for (const t of [0,2.9,4,5.8,7]) {
    const branches=D.sample('parallel',t).map(value=>[{type:'P',axis:'Z',value,length:75}]);
    const data=R.evaluate({topology:'parallel',branches,wrist:[]});
    rig.update(data);
    assert.equal(find(rig,'liftDeck').length,t>2 && t<5 ? 0 : 1);
    assert.equal(H.floor(data),-116);
  }
});

test('the slotted workbench retains the scene footprint, height and selection ID', () => {
  const table=E.exampleScene().objects[0];
  const group=models.buildWorkpiece(table,2,false);
  assert.ok(group.children.every(m=>m.userData.cellIndex===2));
  const box=new THREE.Box3().setFromObject(group);
  assert.ok(Math.abs(box.min.z-table.pos[2])<1e-5);
  close(box.getSize(new THREE.Vector3()).toArray().slice(0,2),table.size.slice(0,2));
  assert.ok(Math.abs(box.max.z+E.pedestalHeight)<=.5);
});

test('industrial particles share tagged meshes, repeat exactly and cut on all three axes', () => {
  const rig=H.create();
  const {data}=serial(rig,'scara-4dof',2);
  const build=()=>particles.build(data,surface.sample(rig.root));
  const first=build(), second=build();
  assert.deepEqual(first.map(p=>p.id),particles.build(data).map(p=>p.id));
  const total=first.reduce((n,p)=>n+p.points.length,0);
  assert.ok(total>=24000 && total<24100);
  const bounds=particles.bounds(first);
  first.forEach((p,i)=>{
    assert.deepEqual(p.points.slice(0,5),second[i].points.slice(0,5));
    assert.equal(p.shading.length,p.points.length);
    assert.ok(p.wires.length>0);
    assert.ok(p.points.every(point=>point.every((v,k)=>v>=bounds[k][0]-1e-4 && v<=bounds[k][1]+1e-4)));
  });
  for (const [axis,[min,max]] of bounds.entries()) {
    const value=(min+max)/2;
    const segments=first.flatMap(p=>particles.section(p,{axis,value}));
    assert.ok(segments.length>0);
    assert.ok(segments.flat().every(p=>Math.abs(p[axis]-value)<1e-6));
    assert.ok(first.every(p=>!particles.section(p,{axis,value:max+1}).length));
  }
});

test('a cut through the paired Delta rods keeps the two separate contours', () => {
  const rig=H.create();
  const mech=Delta.evaluate([25,25,25]);
  const data={mechanism:{...mech,topology:'delta'}};
  rig.update(data);
  const samples=particles.build(data,surface.sample(rig.root));
  const [a,b]=mech.legs[0].elbowPair;
  const side=R.scale(R.subtract(a,b),.5/Delta.geometry.halfRodSpacing);
  const value=(a[2]+mech.legs[0].mounts[0][2])/2;
  const lines=particles.section(samples.find(p=>p.id==='rods-0'),{axis:2,value});
  const offsets=lines.flat().map(p=>R.dot(R.subtract(p,mech.legs[0].elbow),side));
  assert.ok(offsets.some(v=>v>7) && offsets.some(v=>v< -7));
  assert.ok(offsets.every(v=>Math.abs(v)>7));
});
