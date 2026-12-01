(() => {
  const $=id=>document.getElementById(id);
  const deg=180/Math.PI, radians=x=>x/deg;
  const defaultLengths=[160,110,90,80,70,60];
  const defaultAxes=['Z','Y','Y','X','Y','Z'];
  const exampleAngles=[32,-38,58,-24,22,-18].map(radians);
  const defaultStart=[25,-60,22,0,0,0].map(radians);
  const defaultLimits=()=>[[-110,110],[-135,135],[-150,150],[-150,150],[-150,150],[-150,150]];
  const scenarios={normal:[150,125,0],limit:[-170,80,0],far:[295,75,0]};
  const state={mode:'planar',count:2,lengths:defaultLengths.slice(),axes:defaultAxes.slice(),
    target:scenarios.normal.slice(),branch:'a',start:defaultStart.slice(),limits:defaultLimits()};
  const fmt=(x,d=2)=>Math.abs(x)<0.5*10**-d?(0).toFixed(d):x.toFixed(d);
  const model=()=>({mode:state.mode,count:state.count,lengths:state.lengths,axes:state.axes});
  const rounded=x=>Math.round(x);
  const precise=x=>Math.round(x*1000)/1000;
  const clampCoordinate=x=>Math.max(-1600,Math.min(1600,x));
  const sumLength=()=>state.lengths.slice(0,state.count).reduce((a,b)=>a+b,0);

  function reachableExample(){
    const pose=IK.forward(model(),exampleAngles);
    state.target=pose.position.map(precise);
    if(state.mode==='planar')state.target[2]=0;
    updateTargetInputs();render();
  }
  function buildJointControls(){
    $('jointControls').innerHTML=Array.from({length:state.count},(_,i)=>{
      const options=['X','Y','Z'].map(axis=>`<option value="${axis}" ${state.axes[i]===axis?'selected':''}>${axis} 轴</option>`).join('');
      return `<div class="jointrow"><div class="jointtop"><strong>关节 ${i+1}</strong>${state.mode==='spatial'?`<select data-axis="${i}" aria-label="第 ${i+1} 关节旋转轴">${options}</select>`:'<span>绕 Z 轴</span>'}<span id="lengthValue${i}">${state.lengths[i]} mm</span></div><input data-length="${i}" aria-label="第 ${i+1} 连杆长度" type="range" min="40" max="220" step="1" value="${state.lengths[i]}"></div>`;
    }).join('');
    $('jointHint').textContent=state.mode==='planar'?'平面关节统一绕局部 Z 轴旋转。':'空间关节轴相对于该关节的局部坐标系定义。';
    $('jointControls').querySelectorAll('[data-length]').forEach(input=>input.addEventListener('input',()=>{
      const i=Number(input.dataset.length);state.lengths[i]=Number(input.value);$(`lengthValue${i}`).textContent=`${input.value} mm`;render();
    }));
    $('jointControls').querySelectorAll('[data-axis]').forEach(select=>select.addEventListener('change',()=>{
      state.axes[Number(select.dataset.axis)]=select.value;reachableExample();
    }));
  }
  function buildTargetControls(){
    const names=state.mode==='planar'?['X','Y']:['X','Y','Z'];
    $('targetControls').innerHTML=names.map((name,i)=>`<label class="coord">${name} 坐标 / mm<input type="number" data-coordinate="${i}" min="-1600" max="1600" step="any" value="${state.target[i]}" inputmode="decimal"></label>`).join('');
    $('targetControls').querySelectorAll('input').forEach(input=>{
      const index=Number(input.dataset.coordinate);
      input.addEventListener('input',()=>{
        if(!Number.isFinite(input.valueAsNumber))return;
        state.target[index]=clampCoordinate(input.valueAsNumber);render();
      });
      input.addEventListener('change',()=>input.value=state.target[index]);
    });
  }
  function updateTargetInputs(){
    $('targetControls').querySelectorAll('input').forEach(input=>input.value=state.target[Number(input.dataset.coordinate)]);
  }
  function setMode(mode){
    if(state.mode===mode)return;
    state.mode=mode;state.count=mode==='planar'?2:3;$('axisCount').value=state.count;
    $('viewTitle').textContent=mode==='planar'?'平面机械臂':'空间机械臂 · 斜视投影';
    $('dragHint').textContent=mode==='planar'?'拖动图中的目标点，可调整 X、Y。':'拖动图形可调整 X、Y；Z 由右侧输入框控制。';
    buildJointControls();buildTargetControls();buildLimitControls();reachableExample();
  }
  function setCount(count){
    state.count=count;buildJointControls();buildLimitControls();reachableExample();
  }
  function selectScenario(name){
    Object.assign(state,{mode:'planar',count:2,lengths:defaultLengths.slice(),axes:defaultAxes.slice(),
      target:scenarios[name].slice(),branch:'a',start:defaultStart.slice(),limits:defaultLimits()});
    $('axisCount').value=state.count;
    $('viewTitle').textContent='平面机械臂';
    $('dragHint').textContent='拖动图中的目标点，可调整 X、Y。';
    buildJointControls();buildTargetControls();buildLimitControls();render(name);
  }
  function buildLimitControls(){
    $('jointLimits').innerHTML=state.limits.slice(0,state.count).map(([min,max],index)=>`
      <fieldset class="limit-row" data-joint="${index}">
        <legend>J${index+1} · 起点 <span data-start>${fmt(state.start[index]*deg,1)}°</span></legend>
        <label>下限<input aria-label="关节 ${index+1} 下限" type="number" min="-180" max="180" step="any" value="${min}" required></label>
        <label>上限<input aria-label="关节 ${index+1} 上限" type="number" min="-180" max="180" step="any" value="${max}" required></label>
      </fieldset>`).join('');
    $('jointLimits').querySelectorAll('fieldset').forEach(row=>{
      const inputs=[...row.querySelectorAll('input')];
      inputs.forEach(input=>input.addEventListener('change',()=>{
        const values=inputs.map(field=>field.valueAsNumber);
        if(inputs.some(field=>!field.validity.valid)||values[0]>values[1]){
          input.setCustomValidity(values[0]>values[1]?'下限必须小于或等于上限。':'请输入 −180° 至 180° 的角度。');
          input.reportValidity();
          input.setCustomValidity('');
          inputs.forEach((field,i)=>field.value=state.limits[Number(row.dataset.joint)][i]);
          return;
        }
        state.limits[Number(row.dataset.joint)]=values;
        render();
      }));
    });
  }
  function renderControlState(){
    $('countValue').textContent=`${state.count} 轴`;
    document.querySelectorAll('#modeButtons button').forEach(button=>{
      const active=button.dataset.mode===state.mode;button.classList.toggle('active',active);button.setAttribute('aria-pressed',active);
    });
    document.querySelectorAll('#branchButtons button').forEach(button=>{
      const active=button.dataset.branch===state.branch;button.classList.toggle('active',active);button.setAttribute('aria-pressed',active);
    });
    $('branchButtons').style.opacity=state.count===1?'0.55':'1';
    document.querySelectorAll('#branchButtons button').forEach(b=>b.disabled=state.count===1);
  }
  function matrixTable(matrix,highlightLast=true){
    return `<div class="matrixscroll"><table class="matrixtable" aria-label="数值矩阵"><tbody>${matrix.map(row=>`<tr>${row.map((x,j)=>`<td class="${highlightLast&&j===row.length-1?'lastcol':''}">${fmt(x,3)}</td>`).join('')}</tr>`).join('')}</tbody></table></div>`;
  }
  function renderMatrices(answer){
    const fk=answer.fk;
    $('finalMatrixTitle').textContent=`总变换 T₀${state.count}`;
    $('totalMatrix').innerHTML=matrixTable(fk.matrix);
    $('matrixCheck').textContent=`${answer.kind==='unreachable'||answer.kind==='approximate'?'此矩阵对应参考姿态；末位移列为':'末位移列给出'} p = (${fk.position.map(v=>fmt(v)).join(', ')}) mm；左上 3 × 3 为末端方向。`;
    $('jacobianSize').textContent=`${answer.jacobian.length} × ${state.count} · mm/rad`;
    $('jacobianMatrix').innerHTML=matrixTable(answer.jacobian,false);
    $('jacobianNote').textContent=answer.method==='analytic'?'这里显示解析解位置处的 J；平面二轴角度由余弦定理直接求得。':'J 的第 i 列 = 关节轴方向 × (末端位置 − 关节位置)，取平面 XY 或空间 XYZ 分量。';
    const open=new Set([...$('matrixSteps').querySelectorAll('details[open]')].map(e=>Number(e.dataset.step)));
    $('matrixSteps').innerHTML=fk.locals.map((a,i)=>`<details class="card" data-step="${i}" ${open.has(i)||(!open.size&&i===0)?'open':''}><summary><strong>第 ${i+1} 轴 · ${state.mode==='planar'?'Z':state.axes[i]} 轴</strong><span>q${i+1} = ${fmt(answer.q[i]*deg)}°　L${i+1} = ${state.lengths[i]} mm</span></summary><div class="pair"><div><h4>A${i+1} = R${state.mode==='planar'?'Z':state.axes[i]}(q${i+1}) · Tₓ(L${i+1})</h4>${matrixTable(a)}</div><div><h4>T₀${i+1} = ${i===0?'I':'T₀'+i} · A${i+1}</h4>${matrixTable(fk.cumulative[i])}</div></div></details>`).join('');
  }
  function renderSteps(answer){
    const target=state.target,computed=answer.fk.position,items=[];
    if(answer.method==='analytic'){
      const r=Math.hypot(target[0],target[1]);
      items.push(['01','目标距基座','r = √(x² + y²)',`r = <strong>${fmt(r)} mm</strong>；可达半径从 ${fmt(Math.abs(state.lengths[0]-state.lengths[1]))} 到 ${fmt(sumLength())} mm。`]);
      items.push(['02','余弦定理求肘角','D = (r² − L₁² − L₂²)/(2L₁L₂)',answer.D===undefined?'距离越界，没有实数肘角。':`D = <strong>${fmt(answer.D,4)}</strong>；q₂ = atan2(±√(1−D²), D) = <strong>${fmt(answer.q[1]*deg)}°</strong>。`]);
      items.push(['03','求基座角','q₁ = atan2(y,x) − atan2(L₂sin q₂,L₁+L₂cos q₂)',answer.kind==='unreachable'?'没有实数逆解，无法求基座角。':answer.kind==='infinite'?'原点处目标方向没有唯一值，q₁ 可以任意取。':`目标方向为 ${fmt(Math.atan2(target[1],target[0])*deg)}°；q₁ = <strong>${fmt(answer.q[0]*deg)}°</strong>。`]);
      items.push(['04','正解回代','p′ = T₀² [0,0,0,1]ᵀ',`回代 p′ = (${fmt(computed[0])}, ${fmt(computed[1])}) mm；与目标的距离误差 ${fmt(answer.residual,4)} mm。`]);
      $('methodLabel').textContent='平面二轴 · 解析法';
    }else{
      const start=IK.forward(model(),answer.seed);const firstError=target.slice(0,state.mode==='planar'?2:3).map((v,i)=>v-start.position[i]);
      const delta=answer.firstDelta?answer.firstDelta.map(v=>`${fmt(v*deg)}°`).join(', '):'已满足目标';
      items.push(['01','确定模型与目标','Aᵢ = R轴(qᵢ) · Tₓ(Lᵢ)',`${state.count} 个旋转关节，目标 p = (${target.slice(0,state.mode==='planar'?2:3).map(v=>fmt(v)).join(', ')}) mm。${answer.kind==='unreachable'?' 几何条件已判定不可达；以下迭代仅作参考。':''}`]);
      items.push(['02','先做一次正运动学','T₀ⁿ = A₁ A₂ ⋯ Aₙ',`选中初值的末端 p₀ = (${start.position.slice(0,state.mode==='planar'?2:3).map(v=>fmt(v)).join(', ')}) mm；初始位置误差 e₀ = (${firstError.map(v=>fmt(v)).join(', ')}) mm。`]);
      items.push(['03','雅可比修正关节角','Δq = Jᵀ(JJᵀ + λ²I)⁻¹ e',`第一步角度修正 Δq ≈ (${delta})；下方显示最终位置处的 J。`]);
      items.push(['04','重复并回代','qₖ₊₁ = qₖ + Δq',`迭代 ${answer.iterations} 次；回代 p′ = (${computed.slice(0,state.mode==='planar'?2:3).map(v=>fmt(v)).join(', ')}) mm，误差 <strong>${fmt(answer.residual,4)} mm</strong>。`]);
      $('methodLabel').textContent=`${state.mode==='planar'?'平面':'空间'} ${state.count} 轴 · 阻尼最小二乘迭代`;
    }
    $('steps').innerHTML=items.map(([n,title,formula,body])=>`<article class="card step"><div class="stepnum">STEP ${n}</div><h3>${title}</h3><div class="formula">${formula}</div><p>${body}</p></article>`).join('');
  }
  let projection, dragProjection;
  function renderScene(answer, plan, progress){
    const planar=state.mode==='planar';
    const extent=Math.max(sumLength(),Math.hypot(...state.target),180);
    const scale=dragProjection?.scale??(planar?209:177)/extent;
    const cx=340,cy=260;
    projection={scale,cx,cy};
    const project=([x,y,z])=>planar?[cx+x*scale,cy-y*scale]:[cx+(0.86*x-0.5*y)*scale,cy+(0.33*x+0.48*y-z)*scale];
    const line=(a,b,cls)=>`<line x1="${a[0]}" y1="${a[1]}" x2="${b[0]}" y2="${b[1]}" class="${cls}"/>`;
    const circle=([x,y],r,cls)=>`<circle cx="${x}" cy="${y}" r="${r}" class="${cls}"/>`;
    const text=([x,y],value,cls)=>`<text x="${x}" y="${y}" class="${cls}">${value}</text>`;
    function badge([x,y],value,cls=''){
      const width=value.length*7+13;
      const left=Math.max(8,Math.min(672-width,x));
      const top=Math.max(15,Math.min(508,y));
      return `<g class="scene-badge ${cls}"><rect x="${left}" y="${top-13}" width="${width}" height="19" rx="5"/>${text([left+6,top],value,'')}</g>`;
    }
    const tickPower=10**Math.floor(Math.log10(52/scale));
    const tick=[1,2,5,10].map(x=>x*tickPower).find(x=>x*scale>=38)??10*tickPower;
    const gridLimit=Math.ceil(extent*1.18/tick)*tick;
    let svg='';
    if(planar){
      const reach=sumLength();
      const longest=Math.max(...state.lengths.slice(0,state.count));
      const outer=reach*scale,inner=Math.max(0,2*longest-reach)*scale;
      const ring=r=>`M ${cx-r} ${cy} a ${r} ${r} 0 1 0 ${2*r} 0 a ${r} ${r} 0 1 0 ${-2*r} 0`;
      if($('showReach').checked)svg+=`<path class="scene-reach" fill-rule="evenodd" d="${ring(outer)} ${inner>0&&inner<outer?ring(inner):''}" ${inner===outer?'style="fill:none"':''}/>`;
      for(let value=-gridLimit;value<=gridLimit;value+=tick){
        const cls=value===0?'scene-axis':'scene-grid';
        svg+=line(project([value,-gridLimit,0]),project([value,gridLimit,0]),cls);
        svg+=line(project([-gridLimit,value,0]),project([gridLimit,value,0]),cls);
        const [x,y]=project([value,value,0]);
        if(value!==0&&x>27&&x<650)svg+=text([x+3,cy+15],value,'scene-tick');
        if(value!==0&&y>25&&y<495)svg+=text([cx+6,y-4],value,'scene-tick');
      }
      svg+=text([648,cy-9],'X','scene-axis-name scene-x');
      svg+=text([cx+33,23],'Y','scene-axis-name scene-y');
      svg+=text([18,26],'XY 平面 · mm','scene-caption');
    }else{
      for(let value=-gridLimit;value<=gridLimit;value+=tick){
        svg+=line(project([value,-gridLimit,0]),project([value,gridLimit,0]),'scene-grid');
        svg+=line(project([-gridLimit,value,0]),project([gridLimit,value,0]),'scene-grid');
      }
      ['X','Y','Z'].forEach((axis,i)=>{
        const end=[0,0,0];end[i]=extent*0.91;
        const position=project(end),cls=`scene-${axis.toLowerCase()}`;
        svg+=line(project([0,0,0]),position,`scene-world-axis ${cls}`);
        svg+=text([position[0]+8,position[1]-6],axis,`scene-axis-name ${cls}`);
      });
      svg+=text([18,26],'空间轴测 · mm','scene-caption');
    }

    const startPose=IK.forward(model(),state.start);
    const frame=plan.kind==='ready'?Motion.frameAt(model(),plan.start,plan.end,progress):
      answer.kind==='unreachable'?{fk:startPose,q:state.start}:{fk:answer.fk,q:answer.q};
    if(plan.kind==='ready'){
      const trace=plan.points.map(p=>project(p).map(v=>fmt(v,1)).join(',')).join(' ');
      svg+=`<polyline class="scene-motion" points="${trace}"/>`;
      if(plan.distance>1)svg+=circle(project(startPose.position),5,'scene-origin');
    }
    const pts=frame.fk.points.map(project);
    const actual=project(frame.fk.position),target=project(state.target);
    const atTarget=Math.hypot(...frame.fk.position.map((value,i)=>value-state.target[i]))<=0.25;
    if(answer.kind==='approximate')svg+=line(actual,target,'scene-ghost');
    svg+=circle(pts[0],21,'scene-base')+circle(pts[0],15,'scene-base-rim');
    const violations=new Set((plan.violations??[]).map(joint=>joint.index));
    for(let i=0;i<state.count;i++){
      const tone=violations.has(i)?'blocked':i%2?'alt':'';
      svg+=line(pts[i],pts[i+1],'scene-link-shadow');
      svg+=line(pts[i],pts[i+1],`scene-link ${tone}`);
      svg+=line(pts[i],pts[i+1],'scene-link-edge');
    }
    for(let i=0;i<state.count;i++){
      svg+=circle(pts[i],i===0?10:8,'scene-joint')+circle(pts[i],3,'scene-joint-pin');
    }

    let reference=0;
    for(let i=0;i<state.count;i++){
      const [x,y]=pts[i];
      const delta=frame.q[i];
      if(planar&&state.count<=3){
        const radius=i===0?31:22;
        const at=angle=>[x+radius*Math.cos(angle),y-radius*Math.sin(angle)];
        const from=at(reference),to=at(reference+delta);
        if(Math.abs(delta)>0.035){
          svg+=line(pts[i],[x+radius*1.2*Math.cos(reference),y-radius*1.2*Math.sin(reference)],'scene-angle-ray');
          svg+=`<path d="M ${from.join(' ')} A ${radius} ${radius} 0 0 ${delta<0?1:0} ${to.join(' ')}" class="scene-angle"/>`;
        }
        const mid=reference+delta/2;
        const labelY=y-Math.sin(mid)*(radius+16)+(i===0?15:0);
        svg+=badge([x+Math.cos(mid)*(radius+17)+(Math.cos(mid)<0?-58:3),labelY],`J${i+1} ${fmt(delta*deg,0)}°`,'angle-tag');
        reference+=delta;
      }else{
        svg+=badge([x+9,y+(i%2?-12:18)],`J${i+1}`,'angle-tag');
      }
    }

    svg+=circle(target,12,'scene-target-ring');
    svg+=line([target[0]-18,target[1]],[target[0]-8,target[1]],'scene-target-cross');
    svg+=line([target[0]+8,target[1]],[target[0]+18,target[1]],'scene-target-cross');
    svg+=line([target[0],target[1]-18],[target[0],target[1]-8],'scene-target-cross');
    svg+=line([target[0],target[1]+8],[target[0],target[1]+18],'scene-target-cross');
    svg+=circle(actual,5,'scene-tip');
    if(atTarget)svg+=badge([target[0]+19,target[1]-12],'目标 / 末端','target-tag');
    else{
      svg+=badge([target[0]+17,target[1]-13],'目标','target-tag');
      svg+=badge([actual[0]+9,actual[1]+21],answer.kind==='unreachable'?'起始末端':'实际末端','tip-tag');
    }
    $('scene').innerHTML=svg;
    const coordinates=p=>p.slice(0,planar?2:3).map(v=>fmt(v,1)).join(', ');
    $('positionReadout').textContent=`目标 (${coordinates(state.target)}) mm`;
    $('tipReadout').textContent=`当前末端 (${coordinates(frame.fk.position)}) mm`;
  }
  function renderResult(answer){
    const solved=answer.kind==='solved'||answer.kind==='infinite';
    const status=answer.kind==='solved'?'● 已求得逆解':answer.kind==='infinite'?'● 无穷多组解':answer.kind==='unreachable'?'● 目标不可达':'● 暂未找到精确解';
    $('solveStatus').textContent=status;$('solveStatus').classList.toggle('warn',!solved);
    $('angles').innerHTML=answer.q.map((q,i)=>`<div class="angle"><span>关节 ${i+1} · q${i+1}</span><strong>${answer.kind==='unreachable'?'—':fmt(q*deg)+'°'}</strong></div>`).join('');
    const residual=$('residual');residual.classList.toggle('warn',!solved);
    residual.textContent=answer.kind==='infinite'?answer.reason:answer.kind==='unreachable'?`${answer.reason}。当前位置没有可用的逆解。`:answer.kind==='approximate'?`本次迭代的最小回代误差为 ${fmt(answer.residual,3)} mm；可换目标或关节轴重试。此结果不证明目标不可达。`:`回代位置误差 ${fmt(answer.residual,4)} mm。${answer.method==='analytic'?'同一目标通常有两种肘部姿态。':state.count===1?'该模型只有一个关节角。':'数值法给出一组解；切换 A/B 可尝试另一初值。'}`;
  }
  let answer, plan, animation, progress=1;
  const playbackDuration=2400;
  const outcomes={
    ready:'关节限位通过',
    limit:'关节超限 · 停止回放',
    unreachable:'目标不可达 · 停止回放',
    approximate:'未找到精确逆解',
    ambiguous:'目标处有无穷组解'
  };
  function updatePlayback(value){
    progress=value;
    const percent=Math.round(progress*100);
    $('motionProgress').value=percent;
    $('progressReadout').textContent=`${percent}%`;
    renderScene(answer,plan,progress);
  }
  function stopPlayback(){
    if(animation!==undefined)cancelAnimationFrame(animation);
    animation=undefined;
    $('playMotion').textContent=progress>0&&progress<1?'继续回放':'回放轨迹';
  }
  function renderMotion(){
    const ready=plan.kind==='ready';
    $('motionStatus').textContent=outcomes[plan.kind];
    $('motionStatus').dataset.kind=plan.kind;
    const detail={
      unreachable:'目标超出当前几何可达条件，请调整目标。',
      approximate:'数值迭代未收敛到设定误差，请换初值或调整目标。',
      ambiguous:'请选择一个能确定关节姿态的目标后再预演。'
    };
    if(ready)detail.ready=`最小限位余量 ${fmt(plan.minimumClearance,1)}° · 末端路径约 ${fmt(plan.distance,1)} mm`;
    if(plan.kind==='limit')detail.limit=plan.violations.map(joint=>
      `J${joint.index+1} ${fmt(joint.from,1)}° → ${fmt(joint.to,1)}°，限位 ${joint.min}° 至 ${joint.max}°`).join('；');
    $('motionDetail').textContent=detail[plan.kind];
    $('playMotion').disabled=!ready;
    $('motionProgress').disabled=!ready;
    $('pinStart').disabled=answer.kind!=='solved'||plan.joints.some(joint=>joint.to<joint.min-1e-8||joint.to>joint.max+1e-8);
  }
  function render(scenario=null){
    stopPlayback();
    document.querySelectorAll('[data-scenario]').forEach(button=>
      button.setAttribute('aria-pressed',button.dataset.scenario===scenario));
    renderControlState();
    $('reachControl').hidden=state.mode!=='planar';
    answer=IK.solve(model(),state.target,state.branch);
    plan=Motion.evaluate(model(),answer,state.start.slice(0,state.count),state.limits.slice(0,state.count));
    updatePlayback(1);
    $('playMotion').textContent='回放轨迹';
    renderResult(answer);renderSteps(answer);renderMatrices(answer);renderMotion();
  }
  $('playMotion').addEventListener('click',()=>{
    if(animation!==undefined){stopPlayback();return}
    const begin=performance.now()-playbackDuration*(progress===1?0:progress);
    $('playMotion').textContent='暂停回放';
    const tick=now=>{
      updatePlayback(Math.max(0,Math.min(1,(now-begin)/playbackDuration)));
      if(progress===1)stopPlayback();
      else animation=requestAnimationFrame(tick);
    };
    animation=requestAnimationFrame(tick);
  });
  $('motionProgress').addEventListener('input',event=>{
    stopPlayback();updatePlayback(Number(event.target.value)/100);stopPlayback();
  });
  $('pinStart').addEventListener('click',()=>{
    state.start.splice(0,state.count,...answer.q);
    $('jointLimits').querySelectorAll('[data-start]').forEach((text,index)=>
      text.textContent=`${fmt(state.start[index]*deg,1)}°`);
    render();
    $('motionDetail').textContent='已将当前解设为起点。拖动目标点或输入新坐标以规划下一段。';
  });
  $('exportReport').addEventListener('click',()=>{
    const report={
      version:'RoboLab 1.0',units:{distance:'mm',angle:'degree'},mode:state.mode,
      lengths:state.lengths.slice(0,state.count),
      axes:state.mode==='planar'?Array(state.count).fill('Z'):state.axes.slice(0,state.count),
      start:state.start.slice(0,state.count).map(q=>q*deg),limits:state.limits.slice(0,state.count),
      target:state.target,branch:state.branch,solver:answer.method,solutionStatus:answer.kind,
      solvedAngles:answer.kind==='solved'?answer.q.map(q=>q*deg):null,
      forwardPosition:answer.kind==='solved'?answer.fk.position:null,
      positionError:answer.kind==='solved'||answer.kind==='approximate'?answer.residual:null,
      trajectoryStatus:plan.kind,minimumClearance:plan.minimumClearance??null,
      violations:plan.violations??[],estimatedPathLength:plan.distance??null,
      interpolation:plan.kind==='ready'?'quintic joint-space interpolation':null,
      scope:'Geometry and joint angle limits only. No collision checking or hardware commands.'
    };
    const url=URL.createObjectURL(new Blob([JSON.stringify(report,null,2)],{type:'application/json'}));
    const link=document.createElement('a');
    link.href=url;link.download='robolab-验证报告.json';link.click();
    setTimeout(()=>URL.revokeObjectURL(url),1000);
  });
  document.querySelectorAll('[data-scenario]').forEach(button=>
    button.addEventListener('click',()=>selectScenario(button.dataset.scenario)));
  $('modeButtons').querySelectorAll('button').forEach(b=>b.addEventListener('click',()=>setMode(b.dataset.mode)));
  $('axisCount').addEventListener('input',e=>setCount(Number(e.target.value)));
  $('branchButtons').querySelectorAll('button').forEach(b=>b.addEventListener('click',()=>{state.branch=b.dataset.branch;render()}));
  $('presetReachable').addEventListener('click',reachableExample);
  $('presetFar').addEventListener('click',()=>{state.target=[rounded(sumLength()*1.2),rounded(sumLength()*0.2),state.mode==='planar'?0:rounded(sumLength()*0.15)];updateTargetInputs();render()});
  $('presetOrigin').addEventListener('click',()=>{state.target=[0,0,0];updateTargetInputs();render()});
  $('showReach').addEventListener('change',()=>updatePlayback(progress));
  const stage=$('stage');
  function dragPoint(event){
    const p=stage.createSVGPoint();p.x=event.clientX;p.y=event.clientY;
    const scene=p.matrixTransform(stage.getScreenCTM().inverse());const {scale,cx,cy}=projection;
    let x,y;
    if(state.mode==='planar'){x=(scene.x-cx)/scale;y=(cy-scene.y)/scale}
    else{const u=(scene.x-cx)/scale,v=(scene.y-cy)/scale+state.target[2],det=0.86*0.48+0.5*0.33;x=(0.48*u+0.5*v)/det;y=(0.86*v-0.33*u)/det}
    state.target[0]=clampCoordinate(rounded(x));
    state.target[1]=clampCoordinate(rounded(y));
    updateTargetInputs();render();
  }
  stage.addEventListener('pointerdown',event=>{
    if(!event.isPrimary||event.button!==0)return;
    dragProjection=projection;stage.setPointerCapture(event.pointerId);dragPoint(event);
  });
  stage.addEventListener('pointermove',event=>{if(event.isPrimary&&dragProjection)dragPoint(event)});
  stage.addEventListener('lostpointercapture',()=>{
    dragProjection=undefined;renderScene(answer,plan,progress);
  });
  selectScenario('normal');
  window.ikLab={state,render};
})();
