const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const D = require('../studio-demos');
const R = require('../studio-core');
const E = require('../engineering-core');
const presets = require('../studio-presets');
const Delta = require('../delta-core');
const Stewart = require('../stewart-core');
const distance = (a,b) => Math.hypot(...R.subtract(a,b));

function recording(id) {
  const {joints} = id === 'practice' ? D.practice() : id === 'assembly' ? E.exampleScene() : presets.get(id);
  const track = E.parseCSV(D.recording(id),joints);
  function pose(t) {
    const q = E.sample(track,t);
    return R.forward(joints.map((j,i) => ({...j,value:q[i]})));
  }
  return {joints, track, pose, tip:t => R.position(pose(t).matrix)};
}

test('every original preset, the closure lesson and both workcells have a local demo', () => {
  const keys = [...presets.list().map(p => p.id),'parallel','practice','assembly'];
  assert.deepEqual(D.clips.map(c=>c.id).sort(),keys.sort());
  for (const {id,duration,action,note} of D.clips) {
    assert.ok(duration > 0 && action && note);
    const img = fs.readFileSync(path.join(__dirname,'../assets/demos',id+'.webp'));
    assert.equal(img.toString('ascii',8,12),'WEBP');
  }
});

test('serial demos pass the CSV importer with every timestamp and joint limit checked', () => {
  for (const {id,duration} of D.clips) {
    if (['parallel','delta-pick','stewart-sim'].includes(id)) continue;
    const {track,joints} = recording(id);
    assert.equal(track.duration,duration * (id==='axial' ? .5 : 1));
    assert.equal(joints[0].axis,'Z');
    if (id !== 'scara-4dof') assert.equal(joints[0].linkAxis,'Z');
    for (const {q} of track.rows) assert.ok(q.every(Number.isFinite));
  }
});

test('scene reload restores only exact simulated demos, preserving ordinary recordings', () => {
  for (const id of ['default-4dof','scara-4dof','axial','ur-6dof','puma-6dof','practice','assembly']) {
    const arm = id === 'practice' ? D.practice() : id === 'assembly' ? E.exampleScene() : presets.get(id);
    const scene = { ...arm, csv:D.recording(id), replay:{simulated:true} };
    assert.equal(D.identify(scene),id);
    assert.equal(D.identify({...scene, replay:{simulated:false}}),undefined);
    assert.equal(D.identify({...scene, csv:E.exampleCSV(arm.joints)}),undefined);
    const joints = arm.joints.map(j => ({...j}));
    joints[0].min = R.jointBounds(joints[0])[0] - 1;
    assert.equal(D.identify({...scene, joints}),undefined);
    assert.equal(D.identify({...scene, effector:'other'}),undefined);
  }
});

test('pickup, release and reverse scrubbing place each sleeve on its actual seat', () => {
  for (const id of ['default-4dof','scara-4dof','delta-pick']) {
    const delta = id==='delta-pick';
    const tip = delta ? t=>Delta.evaluate(Delta.inverse(D.sample(id,t)).angles).center : recording(id).tip;
    const offset = delta ? 45 : id==='default-4dof' ? 5.5 : 11;
    const at = f => {
      const t = f*D.get(id).duration;
      return D.frame(id,t,tip(t));
    };
    const {source,destination} = at(0).transfer;
    assert.ok(distance(source,destination)>100);
    for (const f of [1,.89,.82,.69,.54,.38,.24,.17,0]) {
      const {transfer:{position},gap} = at(f);
      if (f<=.24) assert.ok(distance(position,source)<1e-5);
      if (f>=.82) assert.ok(distance(position,destination)<1e-5);
      if (f>=.17 && f<=.89) {
        const target = R.add(position,[0,0,offset]);
        assert.ok(distance(target,tip(f*D.get(id).duration))<1e-5);
      }
      if (id==='default-4dof' && (f===0 || f===.54 || f===1)) {
        assert.equal(gap,f===.54 ? 9.1 : 13);
      }
    }
    assert.ok(at(.5).transfer.position[2]>source[2]+50);
  }
});

test('UR changes orientation and holds the TCP including between recorded samples', () => {
  const {pose,tip} = recording('ur-6dof');
  const initial = tip(0);
  for (let i=0; i<=6000; i++) assert.ok(distance(tip(i*7/6000),initial)<.0004);
  const axis = t => pose(t).matrix.slice(0,3).map(row => row[2]);
  assert.ok(distance(axis(1.8),axis(4.5))>1);
});

test('PUMA closes a 45 mm vertical circle without overrunning the trail', () => {
  const {tip,track} = recording('puma-6dof');
  const yaw = 36*Math.PI/180;
  for (let i=0; i<=1200; i++) {
    const [x,y,z] = tip(i/200);
    assert.ok(Math.abs(x*Math.sin(yaw)-y*Math.cos(yaw))<1e-6);
    assert.ok(Math.abs(Math.hypot(Math.hypot(x,y)-238,z-123)-45)<.013);
  }
  assert.ok(track.rows.length<=260);
  assert.ok(distance(tip(0),tip(6))<1e-6);
  assert.ok(distance(tip(0),tip(3))>89.99);
});

test('all Delta demo samples assemble, and every Stewart cylinder stays in stroke', () => {
  for (let i=0; i<=600; i++) {
    const target = D.sample('delta-pick',5*i/600);
    const inverse = Delta.inverse(target);
    assert.equal(inverse.kind,'valid');
    const actual = Delta.evaluate(inverse.angles);
    assert.equal(actual.kind,'valid');
    assert.ok(distance(actual.center,target)<1e-6);
    assert.ok(actual.maxRodError<1e-6);
    const pose = D.sample('stewart-sim',8*i/600);
    const platform = Stewart.evaluate(pose);
    assert.equal(platform.kind,'valid');
    assert.ok(platform.legs.every(leg=>leg.withinStroke));
    assert.ok(pose.every((v,k)=>v>=Stewart.poseRanges[k][0] && v<=Stewart.poseRanges[k][1]));
  }
  assert.deepEqual(D.sample('stewart-sim',0),D.sample('stewart-sim',8));
});

test('the closure exercise visibly breaks the loop, holds it open and recovers', () => {
  for (const t of [0,1.5,2.8,3.5,4.1,5.4,7]) {
    const branches = D.sample('parallel',t).map(value=>[{type:'P',axis:'Z',value,length:75}]);
    const {platform} = R.evaluate({topology:'parallel',branches,wrist:[]});
    assert.equal(platform.maximumError>R.closureTolerance,t>=2.8 && t<=4.1);
  }
});

test('the three-axis demo reads the documented exercise and the five-axis demo uses the scene load', () => {
  const src = fs.readFileSync(path.join(__dirname,'../examples/workcell.csv'),'utf8');
  assert.equal(D.recording('practice'),src.trim().replace(/\r/g,''));
  const {track,joints} = recording('practice');
  assert.equal(E.sample(track,3)[2],joints[2].max);
  assert.equal(joints[2].max,60);
  const assembly = E.exampleScene();
  assert.equal(assembly.load.payload,1.5);
  assert.equal(D.recording('assembly'),assembly.csv);
  const {pose} = recording('assembly');
  const force = t=>E.statics(pose(t).segments,assembly.load).efforts[3];
  assert.equal(force(0).unit,'N');
  assert.notEqual(force(0).holding,force(2).holding);
});
