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
  function localTransform(axis,q,length,linkAxis='X'){
    const tx=I();
    tx['XYZ'.indexOf(linkAxis)][3]=length;
    return mul(rotation(axis,q),tx);
  }
  function forward(model,q){
    let t=I();const origins=[],axes=[],points=[[0,0,0]],locals=[],cumulative=[];
    for(let i=0;i<model.count;i++){
      origins.push(pos(t));
      axes.push(rotateVector(t,axisUnit(model.mode==='planar'?'Z':model.axes[i])));
      const a=localTransform(model.mode==='planar'?'Z':model.axes[i],q[i],model.lengths[i],
        model.mode==='planar'?'X':model.linkAxes?.[i]);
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
  function symmetricEigenvalues(matrix){
    const n=matrix.length;
    const a=matrix.map(row=>row.slice());
    for(let iter=0;iter<24;iter++){
      let p=0,q=1,maxOff=0;
      for(let i=0;i<n;i++){
        for(let j=i+1;j<n;j++){
          const v=Math.abs(a[i][j]);
          if(v>maxOff){maxOff=v;p=i;q=j;}
        }
      }
      if(maxOff<1e-10)break;
      const angle=0.5*Math.atan2(2*a[p][q],a[q][q]-a[p][p]);
      const c=Math.cos(angle),s=Math.sin(angle);
      const app=a[p][p],aqq=a[q][q],apq=a[p][q];
      a[p][p]=c*c*app-2*s*c*apq+s*s*aqq;
      a[q][q]=s*s*app+2*s*c*apq+c*c*aqq;
      a[p][q]=a[q][p]=0;
      for(let k=0;k<n;k++){
        if(k!==p&&k!==q){
          const akp=a[k][p],akq=a[k][q];
          a[k][p]=a[p][k]=c*akp-s*akq;
          a[k][q]=a[q][k]=s*akp+c*akq;
        }
      }
    }
    return Array.from({length:n},(_,i)=>Math.max(0,a[i][i])).sort((x,y)=>y-x);
  }
  function manipulabilityMetrics(j){
    const m=j.length;
    const jjt=Array.from({length:m},(_,r)=>Array.from({length:m},(_,c)=>
      j[r].reduce((sum,v,k)=>sum+v*j[c][k],0)));
    const eigs=symmetricEigenvalues(jjt);
    const sigmas=eigs.map(v=>Math.sqrt(v));
    const sigmaMax=sigmas[0]||0;
    const sigmaMin=sigmas[sigmas.length-1]||0;
    const det=eigs.reduce((prod,v)=>prod*v,1);
    const index=Math.sqrt(Math.max(0,det));
    const conditionNumber=sigmaMin>1e-7?sigmaMax/sigmaMin:Infinity;
    const status=sigmaMin<1e-3||conditionNumber>80?'singular':conditionNumber>20?'near-singular':'healthy';
    return {index,sigmaMin,sigmaMax,conditionNumber,status};
  }
  function linearSolve(matrix,rhs){
    const n=rhs.length,a=matrix.map((row,i)=>[...row,rhs[i]]);
    for(let i=0;i<n;i++){
      let pivot=i;for(let r=i+1;r<n;r++)if(Math.abs(a[r][i])>Math.abs(a[pivot][i]))pivot=r;
      if(Math.abs(a[pivot][i])<1e-12)return null;
      [a[i],a[pivot]]=[a[pivot],a[i]];
      const d=a[i][i];for(let c=i;c<=n;c++)a[i][c]/=d;
      for(let r=0;r<n;r++)if(r!==i){const f=a[r][i];for(let c=i;c<=n;c++)a[r][c]-=f*a[i][c];}
    }
    return a.map(row=>row[n]);
  }
  const wrap=q=>Math.atan2(Math.sin(q),Math.cos(q));
  const clamp=(value,min,max)=>Math.max(min,Math.min(max,value));
  const exactTolerance=0.25;
  const positionTolerance=0.01;
  const degreesToRadians=Math.PI/180;
  const jointLimitToleranceDeg=1e-8;
  function equivalentAngle(angle,[min,max],reference=angle){
    const turn=2*Math.PI,epsilon=jointLimitToleranceDeg*degreesToRadians;
    const first=Math.ceil((min-angle-epsilon)/turn),last=Math.floor((max-angle+epsilon)/turn);
    if(first>last)return undefined;
    const winding=clamp(Math.round((reference-angle)/turn),first,last);
    return clamp(angle+winding*turn,min,max);
  }
  function foldedPlanarPose([base,elbow],anchor){
    const baseAngle=clamp(anchor?.[0]??0,...base);
    const elbowAngle=equivalentAngle(Math.PI,elbow,anchor?.[1]);
    const legalPoses=elbowAngle===undefined?'none':base[0]===base[1]?'one':'continuous';
    const nearestHalfTurn=elbow[0]+elbow[1]<0?-Math.PI:Math.PI;
    return {legalPoses,q:[baseAngle,elbowAngle??nearestHalfTurn]};
  }
  function analyticalTwoLink(model,target,branch,bounds,anchor){
    const [l1,l2]=model.lengths,[x,y]=target,r=Math.hypot(x,y),min=Math.abs(l1-l2),max=l1+l2;
    const result={method:'analytic',r,min,max,iterations:0};
    const unreachable={...result,kind:'unreachable',withinLimits:false,reason:'目标距离不满足 |L₁−L₂| ≤ r ≤ L₁+L₂'};
    const roundoff=32*Number.EPSILON*max;
    if(r>max+roundoff||r<min-roundoff)return unreachable;
    if(min===0&&r<=roundoff){
      const folded=foldedPlanarPose(bounds??[[-Math.PI,Math.PI],[-Math.PI,Math.PI]],anchor);
      return {...result,...folded,kind:'infinite',withinLimits:folded.legalPoses!=='none',
        reason:'两段等长且目标在原点，几何上 q₁ 可任意取值，q₂ = ±180°。',D:-1};
    }

    // Use the gaps to the endpoint radii to avoid cancellation near q₂ = 0 or ±π.
    const radius=r-min<=roundoff?min:max-r<=roundoff?max:r;
    const divisor=2*Math.sqrt(l1*l2);
    const sinHalf=Math.sqrt((max-radius)*(max+radius))/divisor;
    const cosHalf=Math.sqrt((radius-min)*(radius+min))/divisor;
    const sign=branch==='a'?-1:1;
    const q2=sign*2*Math.atan2(sinHalf,cosHalf);
    const offset=Math.atan2(2*l2*sign*sinHalf*cosHalf,l1-l2+2*l2*cosHalf*cosHalf);
    const q=[wrap(Math.atan2(y,x)-offset),q2];
    if(radius===min||radius===max){
      const [fx,fy]=forward(model,q).position;
      if(Math.hypot(fx-x,fy-y)>2*roundoff)return unreachable;
    }
    const legal=bounds&&q.map((angle,index)=>equivalentAngle(angle,bounds[index],anchor?.[index]));
    const D=radius===min?-1:radius===max?1:clamp(1-2*sinHalf*sinHalf,-1,1);
    return {...result,kind:'solved',q:legal?q.map((angle,index)=>legal[index]??angle):q,
      withinLimits:legal&&!legal.includes(undefined),D};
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
      const j=jacobian(model,fk);
      const jjt=Array.from({length:m},(_,r)=>Array.from({length:m},(_,c)=>
        j[r].reduce((sum,v,k)=>sum+v*j[c][k],0)));
      const eigs=symmetricEigenvalues(jjt);
      const sigmaMin=Math.sqrt(eigs[eigs.length-1]||0);
      // Adaptive damping: stronger near singularity, lighter in well-conditioned regions.
      const singularityBoost=sigmaMin<18?(18-sigmaMin)*0.65:0;
      const lambda=4+Math.min(36,residual*0.07)+singularityBoost;
      const a=jjt.map((row,r)=>row.map((val,c)=>val+(r===c?lambda*lambda:0)));
      const u=linearSolve(a,error);if(!u)break;
      const delta=Array.from({length:model.count},(_,i)=>u.reduce((sum,v,r)=>sum+j[r][i]*v,0));
      const size=Math.hypot(...delta),baseScale=size>0.38?0.38/size:1;
      // Backtracking line search to prevent overshooting near boundaries or singularities.
      let stepScale=baseScale;
      let next=q.map((v,i)=>bounds?clamp(v+delta[i]*stepScale,...bounds[i]):wrap(v+delta[i]*stepScale));
      for(let attempt=0;attempt<3;attempt++){
        const trialFk=forward(model,next);
        const trialRes=Math.hypot(...target.slice(0,m).map((v,i)=>v-trialFk.position[i]));
        if(trialRes<=residual+0.5)break;
        stepScale*=0.5;
        next=q.map((v,i)=>bounds?clamp(v+delta[i]*stepScale,...bounds[i]):wrap(v+delta[i]*stepScale));
      }
      if(iteration===0)firstDelta=delta.map((v,i)=>bounds?next[i]-q[i]:v*stepScale);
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
    const k='XYZ'.indexOf(axis);
    const fixed=model.lengths.slice(0,model.count).reduce((s,l,i)=>s+((model.linkAxes?.[i]??'X')===axis?l:0),0);
    if(fixed===length)return Math.hypot(...target.map((v,i)=>i===k?v-fixed:v))>positionTolerance;
    return Math.abs(target[k]-fixed)>positionTolerance;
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
  function solve(model,target,branch,{start,limits,reference}={}){
    const bounds=limits?.slice(0,model.count).map(pair=>pair.map(value=>value*degreesToRadians));
    const answer=model.mode==='planar'&&model.count===2
      ?analyticalTwoLink(model,target,branch,bounds,start)
      :numerical(model,target,branch,{start,reference,bounds});
    if(answer.kind==='unreachable')answer.q=start?.slice(0,model.count)??Array(model.count).fill(0);
    const fk=forward(model,answer.q),j=jacobian(model,fk);
    const m=model.mode==='planar'?2:3;
    const manip=manipulabilityMetrics(j);
    answer.fk=fk;answer.jacobian=j;
    answer.manipulability=manip.index;
    answer.conditionNumber=manip.conditionNumber;
    answer.singularity=manip.status;
    answer.residual=answer.kind==='unreachable'?null:Math.hypot(...target.slice(0,m).map((v,i)=>v-fk.position[i]));
    return answer;
  }
  return {
    I,mul,rotation,localTransform,forward,jacobian,solve,
    analyticalTwoLink,foldedPlanarPose,jointLimitToleranceDeg,manipulabilityMetrics
  };
})();
if(typeof module!=='undefined'&&module.exports)module.exports=IK;
