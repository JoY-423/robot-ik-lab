/* Pure kinematics functions. Angles are radians; distances are millimetres. */
const IK = (() => {
  const I = () => [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]];
  const mul = (a,b) => a.map(row => b[0].map((_,j) => row.reduce((sum,v,k) => sum+v*b[k][j],0)));
  const pos = t => [t[0][3],t[1][3],t[2][3]];
  const axisUnit = axis => axis==='X'?[1,0,0]:axis==='Y'?[0,1,0]:[0,0,1];
  const cross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
  const rotateVector = (t,v) => [0,1,2].map(i=>t[i][0]*v[0]+t[i][1]*v[1]+t[i][2]*v[2]);
  function rotation(axis,q){
    const c=Math.cos(q),s=Math.sin(q);
    if(axis==='X')return [[1,0,0,0],[0,c,-s,0],[0,s,c,0],[0,0,0,1]];
    if(axis==='Y')return [[c,0,s,0],[0,1,0,0],[-s,0,c,0],[0,0,0,1]];
    return [[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]];
  }
  function localTransform(axis,q,length){const tx=I();tx[0][3]=length;return mul(rotation(axis,q),tx)}
  function forward(model,q){
    let t=I();const origins=[],axes=[],points=[[0,0,0]],locals=[],cumulative=[];
    for(let i=0;i<model.count;i++){
      origins.push(pos(t));
      axes.push(rotateVector(t,axisUnit(model.mode==='planar'?'Z':model.axes[i])));
      const a=localTransform(model.mode==='planar'?'Z':model.axes[i],q[i],model.lengths[i]);
      t=mul(t,a);locals.push(a);cumulative.push(t);points.push(pos(t));
    }
    return {matrix:t,position:pos(t),origins,axes,points,locals,cumulative};
  }
  function jacobian(model,fk){
    const rows=model.mode==='planar'?2:3;
    return Array.from({length:rows},(_,r)=>Array.from({length:model.count},(_,i)=>{
      const d=fk.position.map((v,k)=>v-fk.origins[i][k]);
      return cross(fk.axes[i],d)[r];
    }));
  }
  function linearSolve(matrix,rhs){
    const n=rhs.length,a=matrix.map((row,i)=>[...row,rhs[i]]);
    for(let i=0;i<n;i++){
      let pivot=i;for(let r=i+1;r<n;r++)if(Math.abs(a[r][i])>Math.abs(a[pivot][i]))pivot=r;
      if(Math.abs(a[pivot][i])<1e-12)return null;
      [a[i],a[pivot]]=[a[pivot],a[i]];
      const d=a[i][i];for(let c=i;c<=n;c++)a[i][c]/=d;
      for(let r=0;r<n;r++)if(r!==i){const f=a[r][i];for(let c=i;c<=n;c++)a[r][c]-=f*a[i][c]}
    }
    return a.map(row=>row[n]);
  }
  const wrap=q=>Math.atan2(Math.sin(q),Math.cos(q));
  const clamp=(value,min,max)=>Math.max(min,Math.min(max,value));
  const exactTolerance=0.25;
  const positionTolerance=0.01;
  const degreesToRadians=Math.PI/180;
  function equivalentAngle(angle,[min,max],reference=angle){
    const turn=2*Math.PI,epsilon=1e-10;
    const first=Math.ceil((min-angle-epsilon)/turn),last=Math.floor((max-angle+epsilon)/turn);
    if(first>last)return undefined;
    const winding=clamp(Math.round((reference-angle)/turn),first,last);
    return clamp(angle+winding*turn,min,max);
  }
  function analyticalTwoLink(model,target,branch){
    const [l1,l2]=model.lengths,[x,y]=target,r=Math.hypot(x,y),min=Math.abs(l1-l2),max=l1+l2;
    if(r>max+1e-8||r<min-1e-8)return {kind:'unreachable',method:'analytic',reason:'目标距离不满足 |L₁−L₂| ≤ r ≤ L₁+L₂',r,min,max,q:[0,0]};
    if(r<1e-8&&Math.abs(l1-l2)<1e-8)return {kind:'infinite',method:'analytic',reason:'两段等长且目标在原点：q₁ 可任意取值，q₂ = ±180°',r,min,max,D:-1,q:[0,Math.PI]};
    const D=Math.max(-1,Math.min(1,(r*r-l1*l1-l2*l2)/(2*l1*l2)));
    const q2=Math.atan2((branch==='a'?-1:1)*Math.sqrt(Math.max(0,1-D*D)),D);
    const q1=Math.atan2(y,x)-Math.atan2(l2*Math.sin(q2),l1+l2*Math.cos(q2));
    return {kind:'solved',method:'analytic',q:[wrap(q1),q2],D,r,min,max,iterations:0};
  }
  function iterate(model,target,seed,bounds){
    const initial=seed.slice(0,model.count).map((angle,index)=>{
      if(!bounds)return angle;
      return equivalentAngle(angle,bounds[index])??clamp(wrap(angle),...bounds[index]);
    });
    const m=model.mode==='planar'?2:3;let q=initial,best=null,firstDelta=null;
    for(let iteration=0;iteration<220;iteration++){
      const fk=forward(model,q),error=target.slice(0,m).map((v,i)=>v-fk.position[i]);
      const residual=Math.hypot(...error);
      if(!best||residual<best.residual)best={q:q.slice(),residual,iterations:iteration};
      if(residual<0.05)break;
      const j=jacobian(model,fk),lambda=6+Math.min(40,residual*0.08);
      const a=Array.from({length:m},(_,r)=>Array.from({length:m},(_,c)=>
        j[r].reduce((sum,v,k)=>sum+v*j[c][k],0)+(r===c?lambda*lambda:0)));
      const u=linearSolve(a,error);if(!u)break;
      const delta=Array.from({length:model.count},(_,i)=>u.reduce((sum,v,r)=>sum+j[r][i]*v,0));
      const size=Math.hypot(...delta),scale=size>0.38?0.38/size:1;
      const next=q.map((v,i)=>bounds?clamp(v+delta[i]*scale,...bounds[i]):wrap(v+delta[i]*scale));
      if(iteration===0)firstDelta=delta.map((v,i)=>bounds?next[i]-q[i]:v*scale);
      if(bounds&&next.every((value,index)=>Math.abs(value-q[index])<1e-12))break;
      q=next;
    }
    return {...best,seed:initial,firstDelta};
  }
  function selectExact(candidates,branch,anchor,continuing){
    const exact=candidates.filter(candidate=>candidate.residual<exactTolerance);
    const sign=branch==='a'?-1:1;
    const preferred=exact.filter(candidate=>candidate.q.length<2||Math.sign(candidate.q[1])===sign);
    const pool=!continuing&&preferred.length?preferred:exact;
    const distance=candidate=>Math.hypot(...candidate.q.map((angle,index)=>angle-anchor[index]));
    return pool.sort((a,b)=>(anchor?distance(a)-distance(b):0)||a.residual-b.residual)[0];
  }
  function excludedByAxes(model,target,length){
    if(model.mode!=='spatial')return false;
    const axis=model.axes[0];
    if(!model.axes.slice(0,model.count).every(value=>value===axis))return false;
    if(axis==='Z')return Math.abs(target[2])>positionTolerance;
    if(axis==='Y')return Math.abs(target[1])>positionTolerance;
    return Math.hypot(target[0]-length,target[1],target[2])>positionTolerance;
  }
  function numerical(model,target,branch,{start,reference,bounds}){
    const m=model.mode==='planar'?2:3,r=Math.hypot(...target.slice(0,m));
    const lengths=model.lengths.slice(0,model.count),max=lengths.reduce((a,b)=>a+b,0);
    const min=Math.max(0,2*Math.max(...lengths)-max);
    const anchor=reference??start;
    const result={method:'numeric',r,min,max};
    if(r>max+positionTolerance||r<min-positionTolerance||excludedByAxes(model,target,max)){
      const q=anchor?.slice(0,model.count)??Array(model.count).fill(0);
      return {...result,kind:'unreachable',q,seed:q.slice(),firstDelta:null,iterations:0,
        reason:'目标不满足当前模型的必要几何条件，确定不可达'};
    }
    // A drag normally moves the target slightly. Continue from the last legal solution
    // before trying other configurations that could jump to a different branch.
    if(reference){
      const continued=iterate(model,target,reference,bounds);
      if(continued.residual<exactTolerance)return {...result,...continued,kind:'solved'};
    }
    const base=Math.atan2(target[1],target[0]);
    const sign=branch==='a'?-1:1;
    const patterns=[
      [base,sign*0.75,-sign*1.1,0.35,-0.45,0.2],
      [base,sign*1.4,-sign*1.6,-0.7,0.8,-0.4],
      [base+0.5,sign*0.4,sign*1.2,-1.1,0.5,0.8],
      [base-0.5,sign*2,-sign*0.8,0.9,-1.2,0.3],
      [base,0,0,0,0,0]
    ];
    for(let k=0;k<8;k++)patterns.push(Array.from({length:6},(_,i)=>
      i===0?base+(k-3.5)*0.27:Math.sin((k+1)*(i+2)*2.39)*2.2));
    if(start)patterns.unshift(start);
    const bounded=bounds?patterns.map(seed=>iterate(model,target,seed,bounds)):[];
    let best=selectExact(bounded,branch,anchor,Boolean(reference));
    if(!best){
      // An unconstrained solution still explains which limit blocks a trajectory.
      const candidates=patterns.map(seed=>iterate(model,target,seed));
      if(bounds){
        const legal=candidates.flatMap(candidate=>{
          const q=candidate.q.map((angle,index)=>equivalentAngle(angle,bounds[index],anchor?.[index]));
          return q.includes(undefined)?[]:[{...candidate,q}];
        });
        best=selectExact(legal,branch,anchor,Boolean(reference));
      }
      best??=selectExact(candidates,branch,anchor,Boolean(reference))??
        [...bounded,...candidates].sort((a,b)=>a.residual-b.residual)[0];
    }
    return {...result,...best,kind:best.residual<exactTolerance?'solved':'approximate',
      reason:'本次数值迭代未找到满足误差阈值的解'};
  }
  // The trajectory UI supplies joint limits in degrees and seed angles in radians.
  function solve(model,target,branch,{start,limits,reference}={}){
    const bounds=limits?.slice(0,model.count).map(pair=>pair.map(value=>value*degreesToRadians));
    const analytic=model.mode==='planar'&&model.count===2;
    const answer=analytic?analyticalTwoLink(model,target,branch):numerical(model,target,branch,{start,reference,bounds});
    if(analytic&&bounds&&answer.kind==='solved'){
      const anchor=reference??start;
      answer.q=answer.q.map((angle,index)=>equivalentAngle(angle,bounds[index],anchor?.[index])??angle);
    }
    const fk=forward(model,answer.q),j=jacobian(model,fk);
    const m=model.mode==='planar'?2:3;
    answer.fk=fk;answer.jacobian=j;
    answer.residual=Math.hypot(...target.slice(0,m).map((v,i)=>v-fk.position[i]));
    return answer;
  }
  return {I,mul,rotation,localTransform,forward,jacobian,solve};
})();
if(typeof module!=='undefined'&&module.exports)module.exports=IK;
