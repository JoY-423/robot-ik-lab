/* Short classroom motions. Joint values are degrees or mm. A pickup is a
 * scripted visual cue, not collision detection, contact or a control command. */
const StudioDemos = (() => {
  const E = typeof module === 'undefined' ? Engineering : require('./engineering-core.js');
  const R = typeof module === 'undefined' ? RobotStudio : require('./studio-core.js');
  const P = typeof module === 'undefined' ? StudioPresets : require('./studio-presets.js');
  const rad = Math.PI / 180;
  const { cos, sin, atan2, acos, sqrt, hypot } = Math;
  const clips = [
    ['default-4dof','伸缩四轴','径向移载',6, '伸出 J3，保持夹爪向下，转运套筒。'],
    ['axial','AXIAL 六轴','激光绘标',4,'让笔尖在竖直平面画出 RoboLab 六边形。'],
    ['scara-4dof','SCARA','平面装配',6, '先垂直提起，再沿水平面转位、下降。'],
    ['ur-6dof','UR 协作臂','定点换姿',7, '观察腕部如何转动，并查看夹爪中心偏离起点的距离。'],
    ['puma-6dof','PUMA 560','圆弧描线',6, '激光头在竖直平面描出半径 45 mm 的圆。'],
    ['delta-pick','Delta','双位分拣',5, '三组双拉杆保持动平台水平，吸盘左右搬运。'],
    ['stewart-sim','Stewart','六缸调平',8,'观察平台俯仰、滚转、偏航和回正时的缸长。'],
    ['parallel','闭环练习','偏差与闭合',7,'故意错开一条支链，再同步升降恢复闭合。'],
    ['practice','三轴工位','行程检查',8,'观察第 3 秒，J3 刚好达到 60 mm 上限。'],
    ['assembly','五轴工位','负载回放',8,'观察 1.5 kg 负载下各轴的静态力矩和推力。']
  ].map(([id, name, action, duration, note]) => ({id, name, action, duration, note}));
  const get = id => clips.find(c => c.id === id);
  const smooth = f => f*f*f*(10+f*(-15+6*f));
  function between(keys,t) {
    if (t <= keys[0][0]) return keys[0].slice(1);
    for (let i=1; i<keys.length; i++) {
      const a=keys[i-1], b=keys[i];
      if (t > b[0]) continue;
      const s=smooth((t-a[0])/(b[0]-a[0]));
      return a.slice(1).map((v,k) => v+(b[k+1]-v)*s);
    }
    return keys.at(-1).slice(1);
  }

  // Solve two pitch joints in the vertical radial plane. Positive Y rotation
  // moves a local +X link down, so z is measured down from the shoulder.
  function planar(x,z,l1,l2) {
    const beta=acos((x*x+z*z-l1*l1-l2*l2)/(2*l1*l2));
    return [(atan2(z,x)-atan2(l2*sin(beta),l1+l2*cos(beta)))/rad,beta/rad];
  }

  const transfers = {
    'default-4dof': { source:[-16,182,30], destination:[53,238,30], lift:100 },
    'scara-4dof': { source:[3,-70,-92], destination:[68,-48,-92], lift:-32 },
    'delta-pick': { source:[-60,-37,169], destination:[70,24,169], lift:226 }
  };

  function sample(id, t) {
    if (transfers[id]) {
      const { source:a, destination:b, lift }=transfers[id];
      const f=t/get(id).duration;
      const up=[a[0],a[1],lift], over=[b[0],b[1],lift];
      const [x,y,z]=between([[0,...up],[.17,...a],[.24,...a],[.38,...up],[.69,...over],
        [.82,...b],[.89,...b],[1,...over]], f);
      if (id==='delta-pick') return [x,y,z];
      if (id==='scara-4dof') return [x,y,z,-x-y];
      const shoulder=atan2(42-z,y)/rad;
      return [x,shoulder,hypot(y,42-z)-168,90-shoulder];
    }
    if (id==='ur-6dof') {
      // Compensate wrist yaw with base rotation and pitch with elbow reach.
      const [pitch,yaw,roll]=between([[0,0,0,0],[1.8,-32,27,68],[4.5,24,-32,-85],
        [5.75,9,17,28],[7,0,0,0]],t);
      const cross=82*sin(yaw*rad), span=52+82*cos(yaw*rad);
      const radial=sqrt(260**2-cross**2);
      const [q2,q3]=planar(radial-span*cos(pitch*rad),-52-span*sin(pitch*rad),128,112);
      return [34-atan2(cross,radial)/rad,q2,q3,pitch-q2-q3,yaw,roll];
    }
    if (id==='puma-6dof') {
      const a=Math.PI-2*Math.PI*smooth(t/6), pitch=24;
      const [q2,q3]=planar(238+45*cos(a)-78*cos(pitch*rad),
        64-123-45*sin(a)-78*sin(pitch*rad),124,150);
      return [36,q2,q3,0,pitch-q2-q3,0];
    }
    if (id==='stewart-sim') {
      return between([[0,0,0,250,0,0,0],[1.6,20,0,245,0,15,-12],[3.3,-12,4,255,14,-6,13],
        [5,-10,12,242,-12,5,-10],[6.5,0,0,260,0,0,22],[8,0,0,250,0,0,0]],t);
    }
    if (id==='parallel') {
      return between([[0,0,0,0],[1.5,52,52,52],[2.8,52,-15,52],[4.1,52,-15,52],
        [5.4,52,52,52],[7,0,0,0]],t);
    }
    throw new Error('Unknown motion: '+id);
  }

  function practice() {
    const joints=[
      {type:'R',axis:'Z',linkAxis:'Z',length:100,min:-120,max:120,value:0},
      {type:'R',axis:'Y',length:180,min:-90,max:60,value:-20},
      {type:'P',axis:'Z',length:60,min:0,max:60,value:0}
    ];
    // Same physical chain and samples as the offline URDF and CSV exercise.
    const csv = ['time_s,J1_deg,J2_deg,J3_mm','0,0,-20,0','0.5,15,-35,20','2,30,-10,40',
      '3,15,-25,60','4,0,-38,45','5,-20,-25,20','6,-30,-15,5','7,-15,-30,10','8,0,-20,0'].join('\n');
    return {joints, csv, effector:'gripper', topology:'serial', id:'practice', name:'三轴工位 · 行程检查', note:get('practice').note};
  }

  const cache = new Map();
  function recording(id) {
    if (id === 'practice') return practice().csv;
    if (id === 'axial') return P.get('axial').csv;
    if (id === 'assembly') return E.exampleScene().csv;
    if (!cache.has(id)) {
      const joints=P.get(id).joints;
      const lines=[E.exampleCSV(joints).split('\n')[0]];
      // 100 Hz includes every grip transition exactly. The wrist needs finer
      // samples for a stationary TCP. Keep the circle inside the trail buffer.
      const hz = id === 'ur-6dof' ? 240 : id === 'puma-6dof' ? 40 : 100;
      for (let i=0; i<=get(id).duration*hz; i++) {
        const t=i/hz;
        lines.push([t,...sample(id,t)].map(v=>+v.toFixed(8)).join(','));
      }
      const csv=lines.join('\n');
      E.parseCSV(csv,joints);
      cache.set(id,csv);
    }
    return cache.get(id);
  }


  // Restore a lesson only when both the arm and the entire built-in recording
  // match. A user CSV with the same column count must remain ordinary data.
  function identify(scene) {
    if (!scene.replay?.simulated || !scene.csv) return;
    for (const {id} of clips) {
      const ref = id === 'assembly' ? E.exampleScene() : id === 'practice' ? practice() : P.get(id);
      if (!ref?.joints || ref.joints.length!==scene.joints.length || scene.effector!==ref.effector) continue;
      if (ref.joints.every((joint,i)=>{
        const j=scene.joints[i];
        return joint.type===j.type && joint.axis===j.axis && joint.length===j.length
          && (joint.linkAxis??'X')===(j.linkAxis??'X')
          && R.jointBounds(joint).every((v,k)=>v===R.jointBounds(j)[k]);
      }) && scene.csv===recording(id)) return id;
    }
  }

  function contact(id, f) {
    const q=sample(id, get(id).duration*f);
    if (id==='delta-pick') return q;
    const joints=P.get(id).joints.map((j,i)=>({...j,value:q[i]}));
    return R.position(R.forward(joints).matrix);
  }

  // Positions are the bases of the brass sleeves. In flight the workpiece
  // follows the actual FK/IK point, even when the playback is scrubbed.
  function frame(id,t,tip) {
    const { action, duration }=get(id);
    const f=t/duration;
    if (id === 'ur-6dof') {
      const drift = hypot(...R.subtract(tip, contact(id,0)));
      return {id, phase:action, drift};
    }
    if (!transfers[id]) return {id, phase:action};
    const grip=id==='default-4dof', delta=id==='delta-pick';
    const offset=grip ? -5.5 : delta ? -45 : -11;
    const seat=([x,y,z])=>[x,y,z+offset];
    const source=seat(contact(id,.2)), destination=seat(contact(id,.85));
    const position=f<.24 ? source : f>.82 ? destination : seat(tip);
    const size=grip ? 1 : delta ? 1.9 : 1.55;
    const gap=grip ? between([[0,13],[.17,13],[.24,9.1],[.82,9.1],[.89,13],[1,13]],f)[0] : undefined;
    const phase=f<.17 ? '靠近' : f<.24 ? (grip ? '夹紧' : '吸取') : f<.38 ? '提起'
      : f<.69 ? '转运' : f<.82 ? '下降' : f<.89 ? '释放' : '撤离';
    return {id, phase, gap, transfer:{source,destination,position,size}};
  }

  return { clips, get, sample, recording, practice, frame, identify };
})();
if (typeof module !== 'undefined') module.exports = StudioDemos;
