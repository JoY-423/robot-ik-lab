/* A deliberately bounded Chinese command language. No evaluation or network calls. */
const StudioCommand = (() => {
  const E = typeof module === 'undefined' ? Engineering : require('./engineering-core.js');
  const presets = typeof module === 'undefined' ? StudioPresets : require('./studio-presets.js');
  const num = '([+-]?(?:\\d+\\.?\\d*|\\.\\d+))';
  const unit = '(毫米|厘米|公分|米|mm|cm|m)?';
  const mm = (v, u) => Number(v) * (['厘米', 'cm', '公分'].includes(u) ? 10 : ['米','m'].includes(u) ? 1000 : 1);
  const action = '(?:(?:改|设|调|变|放|移|转|增大|缩小)(?:置|整)?(?:成|到|为|至|在)?|是|取|为|=|:)?';
  const numberAfter = (s, key) => {
    const m = s.match(new RegExp('(?:' + key + ')' + action + num + unit));
    return m ? mm(m[1], m[2]) : undefined;
  };
  const materialOf = s => /铝|alumi/.test(s) ? 'aluminum' : /钢|steel/.test(s) ? 'steel' : /abs|塑料/.test(s) ? 'abs' : null;
  const axisNumber = /(?:j|第)(\d+)(?:号|个|根)?(?:关节|连杆|杆|轴)?|(?:关节|连杆)(\d+)/;
  const update = /修改|改成|改为|改到|改大|调到|设置|换成|设为|设成|移动|移到|放在|置于|转到|旋转|把|更改|调整|它|这个|刚才/;

  function normalize(raw) {
    return raw.normalize('NFKC').toLowerCase().replace(/\r?\n/g, ';').replace(/\s+/g, '').replace(/[−–—]/g, '-')
      .replace(/[一二两三四五六七八九十](?=(?:根|个|号)?(?:关节|连杆|轴|自由度|杆))/g, d => '〇一二三四五六七八九十'.indexOf(d === '两' ? '二' : d))
      .replace(/第([1-8])个?(?:旋转|移动)关节/g, '第$1关节').replace(/(?<!正)负(?=\d)/g, '-')
      .replace(/(?<![长宽高深厚径\d.])(\d+(?:\.\d+)?)(毫米|厘米|公分|米|mm|cm|m)(长|宽|高|深|厚)(?!度|\d)/g, '$3$1$2')
      .replace(/[、,](?=(?:长|宽|高|深|厚|直径|边长|半径)(?:度)?(?:为|是|=)?\d)/g, '')
      .replace(/[、,](?=[xyz](?:坐标)?[=:])/g, '')
      .replace(/挪动|挪/g,'移').replace(/桌子|桌面平台|工作桌|操作台/g, '工作台')
      .replace(/限制在|限制为|限位在/g, '限位').replace(/(?:放在|放到|置于)工作台上(?:面)?/g, '放至台面');
  }

  function robot(s) {
    const count = s.match(/(\d+)(?:个)?(?:自由度|轴|关节|dof)/);
    if (/delta|并联|stewart|六足/.test(s)) throw new Error('并联机构请在经典构型库中选择。当前对话编辑串联臂。');
    const sequence = s.match(/[rp][xyz](?:[-/、]?[rp][xyz])*/);
    if (sequence) {
      const pairs = sequence[0].toUpperCase().match(/[RP][XYZ]/g);
      if (count && Number(count[1]) !== pairs.length) throw new Error('轴数与关节序列不一致');
      const joints = pairs.map(([type, axis]) => ({ type, axis, value: 0, length: type === 'P' ? 60 : 100 }));
      if (pairs[0] === 'RZ' && ['RY', 'RX'].includes(pairs[1])) joints[0].linkAxis = 'Z';
      return { name: pairs.join('–') + ' 串联臂', joints, effector: 'gripper' };
    }
    if (/scara|puma|ur\d*|协作臂/.test(s)) {
      const id = s.includes('scara') ? 'scara-4dof' : s.includes('puma') ? 'puma-6dof' : 'ur-6dof';
      const preset = presets.get(id);
      if (count && Number(count[1]) !== preset.joints.length) throw new Error('轴数和所选机械臂预设不一致');
      return preset;
    }
    const n = count ? Number(count[1]) : /平面|二连杆|2连杆/.test(s) ? 2 : 6;
    if (n < 1 || n > 8) throw new Error('请选择 1 至 8 轴的串联机械臂');
    const planar = s.includes('平面') || (n === 2 && !/空间|立体/.test(s));
    const preset = presets.get('ur-6dof');
    const joints = Array.from({ length: n }, (_, i) => {
      if (planar) return { type: 'R', axis: 'Z', value: i === 0 ? 30 : (i%2 ? -55 : 55),
        length: n === 2 ? [160, 110][i] : 95 };
      return preset.joints[i] || { type: 'R', axis: i === 6 ? 'Y' : 'Z', value: 0, length: 42 };
    });
    return { name: `${n} 轴${planar ? '平面' : '空间'}机械臂`, joints, effector: 'gripper' };
  }

  function editPart(part, s) {
    const mat = materialOf(s);
    if (mat) part.material = mat;
    const oldHeight = part.size[2];
    const dimension = num + unit;
    const size = s.match(new RegExp(dimension + '[x×*乘]' + dimension + '(?:[x×*乘]' + dimension + ')?'));
    const dims = ['长度|(?<!边)长', '宽度|宽|深度|深', '高度|(?<!抬)高|厚度|厚'].map(k => numberAfter(s, k));
    const edge = numberAfter(s, '边长');
    const radius = numberAfter(s, '半径');
    const diameter = numberAfter(s, '直径|ø|φ') ?? (radius === undefined ? undefined : 2 * radius);
    if (part.kind === 'stl' && (size || edge !== undefined || dims.some(n => n !== undefined) || diameter !== undefined)) {
      throw new Error('STL 使用等比缩放，请输入“缩放为 2 倍”');
    }
    if (edge !== undefined) part.size = [edge,edge,edge];
    if (size) {
      const common = size[6] || size[4] || size[2];
      part.size[0] = mm(size[1], size[2] || common);
      if (part.kind === 'cylinder' && !size[5]) part.size[2] = mm(size[3], size[4] || common);
      else part.size[1] = mm(size[3], size[4] || common);
      if (size[5]) part.size[2] = mm(size[5], size[6] || common);
    }
    dims.forEach((v, i) => { if (v !== undefined) part.size[i] = v; });
    if (diameter !== undefined) {
      if (part.kind !== 'cylinder') throw new Error('直径适用于圆柱工件');
      part.size[0] = diameter;
    }
    const scale = numberAfter(s, '缩放比例|缩放');
    if (scale !== undefined) {
      if (part.kind === 'stl') part.scale = scale;
      else part.size = part.size.map(v => v * scale);
    }
    if (part.kind === 'table') part.pos[2] += oldHeight - part.size[2];
    const xyz = s.match(new RegExp('(?:坐标|位置|移到|放在|移动到|置于)(?:为|到|在)?[:(]*' + num + '[,、]' + num + '[,、]' + num + '\\)?' + unit));
    if (xyz) part.pos = xyz.slice(1, 4).map(n => mm(n, xyz[4]));
    for (const [i, key] of ['x', 'y', 'z'].entries()) {
      const coords = size ? s.replace(size[0], '') : s;
      const shift = coords.match(new RegExp(key + '(?:轴)?(正|负)?(?:方向)?(?:平移|移动|偏移)' + num + unit));
      if (shift) part.pos[i] += (shift[1] === '负' ? -1 : 1) * mm(shift[2], shift[3]);
      else {
        const v = numberAfter(coords, key + '(?:轴|坐标)?');
        if (v !== undefined) part.pos[i] = v;
      }
    }
    for (const [direction, i, sign] of [['左',0,-1],['右',0,1],['前',1,1],['后',1,-1],['上|抬高',2,1],['下|降低',2,-1]]) {
      const delta = numberAfter(s, '(?:' + direction + ')(?:移|移动|平移)?');
      if (delta !== undefined) part.pos[i] += delta * sign;
    }
    const turn = numberAfter(s, '旋转|偏航角|转动');
    if (turn !== undefined) part.yaw = turn;
    if (/隐藏/.test(s)) part.visible = false;
    if (/显示|恢复/.test(s)) part.visible = true;
  }

  // Work with a small copy. STL vertex arrays are immutable and can be shared.
  function run(text, scene, selection = -1) {
    const input = normalize(text);
    if (!input || input.length > 360) throw new Error('请用 1 至 360 个字符描述模型或修改参数');
    let joints = scene.joints.map(j => ({ ...j })), effector = scene.effector;
    const objects = scene.objects.slice(), load = { ...scene.load, force: scene.load.force.slice() };
    const replies = [];
    let armChanged = false, loadChanged = false, objectsChanged = false;
    const parts = input.replace(/(?:[,，]?(?:然后|接着|并且|同时|再(?=放|加|创建|生成|添|摆)|并(?=放|加|创建|生成|添|设)))/g, ';')
      .replace(/(?:和|以及)(?=一[个张台块只套])/g, ';')
      .split(/[;。！!]+|,(?![+\-.\d])/).filter(Boolean);
    if (!parts.length) throw new Error('请输入建模指令');
    for (const s of parts) {
      const start = replies.length;
      if (/不要|取消|删除全部|清空|不需要|不想/.test(s)) throw new Error('请直接描述要生成或调整的对象。可在场景树中删除工件。');
      if (/球体|球形|圆锥|圆环|齿轮|螺纹|六边形|开孔|打孔/.test(s)) throw new Error('此形状请从 CAD 导出 STL，再到场景树中导入。');
      const indexMatch = s.match(axisNumber);
      const settingJoint = indexMatch && (/限位|范围|角度|转到|旋转|伸出|位置|行程|长度|改|设|连杆|杆长|轴向|转动|移动|沿[xyz]|绕[xyz]|[=°]/.test(s));
      const createArm = !settingJoint && /机械臂|机器人|机械手|协作臂|scara|puma|ur\d|[0-9](?:轴|自由度|连杆)|平面臂|[rp][xyz][-、/]?[rp][xyz]/.test(s)
        && (!/材质|材料|负载|连杆外径|壁厚/.test(s) || /生成|建|想要|创建|一台|[0-9]轴/.test(s));
      if (createArm) {
        const arm = robot(s);
        joints = arm.joints;
        effector = arm.effector;
        armChanged = true;
        selection = -1;
        replies.push(`已切换到${arm.name}`);
      }
      const lengths = !settingJoint && s.match(/(?:各杆长度|连杆长度|杆长度|杆长)(?:分别)?(?:设为|为|是|改成|改为|=|:)?([\d.]+(?:毫米|厘米|公分|米|mm|cm|m)?(?:[,、/和][\d.]+(?:毫米|厘米|公分|米|mm|cm|m)?)*)/);
      if (lengths) {
        const list = lengths[1].split(/[,、/和]/).map(n => n.match(new RegExp('^' + num + unit + '$')));
        if (list.some(n => !n)) throw new Error('杆长格式无效');
        const values = list.map(n => mm(n[1], n[2] || list[list.length - 1][2]));
        if (values.length !== 1 && values.length !== joints.length) throw new Error(`请给出 1 个统一杆长或 ${joints.length} 个杆长`);
        joints.forEach((j, i) => { j.length = values[i] ?? values[0]; });
        armChanged = true;
        replies.push('杆长 ' + joints.map(j => j.length).join(' / ') + ' mm');
      }
      if (settingJoint) {
        const i = Number(indexMatch[1] || indexMatch[2]) - 1, j = joints[i];
        if (!j) throw new Error(`当前机械臂只有 ${joints.length} 个关节`);
        const rest = s.slice(indexMatch.index + indexMatch[0].length)
          .replace(/((?:限位|行程|范围)(?:为|是|设为|改为|改成|设置为|=|:)?)(?:正负|±|\+\/-)(\d+(?:\.\d+)?)/, '$1-$2到$2');
        const bounds = rest.match(new RegExp('(?:限位|范围|行程)' + action + '[\\[(]?' + num + unit + '(?:°|度)?(?:到|至|~|、|,|-)' + num + unit));
        const axis = rest.match(/(?:绕|沿|轴向|轴改为|方向|[rp])(?:改成|为|设为)?([xyz])/);
        const changeType = /移动副|移动关节|直线关节|沿[xyz]轴?移动|(?:改为|设为|改成)p/.test(rest) ? 'P'
          : /转动副|旋转关节|转动关节|绕[xyz]轴?旋转|(?:改为|设为|改成)r/.test(rest) ? 'R' : '';
        const value = rest.match(new RegExp(num + unit));
        if (/材质|材料/.test(rest)) throw new Error('截面材料对所有连杆统一生效。请试试“连杆改成碳钢”。');
        if (changeType && j.type !== changeType) {
          joints[i] = { type: changeType, axis: j.axis, value: 0, length: j.length,
            ...(j.linkAxis ? { linkAxis: j.linkAxis } : {}) };
          replies.push(`J${i+1} 切换到 ${changeType} 副，已恢复该类型的默认限位`);
        }
        if (axis) {
          joints[i].axis = axis[1].toUpperCase();
          replies.push(`J${i+1} 轴向 ${joints[i].axis}`);
        }
        const joint = joints[i];
        const unitLabel = joint.type === 'P' ? 'mm' : '°';
        if (bounds) {
          if (joint.type === 'R' ? bounds[2] || bounds[4] : /度|°/.test(rest)) throw new Error(`J${i+1} 使用 ${unitLabel}`);
          joint.min = mm(bounds[1], bounds[2] || bounds[4]);
          joint.max = mm(bounds[3], bounds[4] || bounds[2]);
          const previous = joint.value;
          joint.value = Math.max(joint.min, Math.min(joint.max, joint.value));
          replies.push(`J${i+1} 限位 ${joint.min} 至 ${joint.max}${unitLabel}${previous === joint.value ? '' : '，关节量调整到 ' + joint.value + unitLabel}`);
        } else if (/限位|范围|行程/.test(rest)) {
          throw new Error('请写出完整的限位，例如“J2 限位 -90 到 60 度”');
        } else if (value && /杆|长度|长/.test(s)) {
          joint.length = mm(value[1], value[2]);
          replies.push(`J${i+1} 杆长 ${joint.length} mm`);
        } else if (value) {
          if (joint.type === 'R' ? value[2] : /度|°/.test(rest)) throw new Error(`J${i+1} 使用 ${unitLabel}`);
          joint.value = mm(value[1], value[2]);
          replies.push(`J${i+1} 调至 ${joint.value}${unitLabel}`);
        } else if (!axis && !changeType) throw new Error('请给出关节量、轴向、杆长或限位');
        armChanged = true;
      }
      const tool = /吸盘/.test(s) ? 'suction' : /夹爪/.test(s) ? 'gripper' : /激光测头/.test(s) ? 'laser' : null;
      if (tool) {
        effector = tool;
        armChanged = true;
        replies.push('已更新末端执行器');
      }
      const payload = s.match(new RegExp('(?:末端)?(?:负载|载重|载荷|挂重)' + action + num + '(公斤|千克|kg|克|g)?'));
      if (payload) {
        load.payload = Number(payload[1]) / (['g','克'].includes(payload[2]) ? 1000 : 1);
        loadChanged = true;
        replies.push(`末端负载 ${load.payload} kg`);
      }
      const kind = /圆柱|圆棒|圆盘/.test(s) ? 'cylinder' : /方块|长方体|立方体|正方体|矩形块|方形/.test(s) ? 'box'
        : /工作台/.test(s) ? 'table' : /工件|零件/.test(s) ? 'part' : null;
      const mat = materialOf(s);
      const refersToArm = /机械臂|连杆|杆件|机械手|机器人/.test(s);
      const changePart = kind || (!refersToArm && !settingJoint && !payload && !createArm && !lengths && !tool
        && (update.test(s) || mat || /位置|坐标|[xyz]=|向[上下左右前后]|缩放|长\d|宽\d|高\d|直径|半径|隐藏|显示|放至台面/.test(s)));
      if (changePart && !(mat && !kind && selection < 0 && !/它/.test(s))) {
        const adding = kind && (!update.test(s) || /添加|创建|生成|增加|放一|放置一|建一|加一|我想要/.test(s)) && !/隐藏|显示|删除|移除/.test(s);
        if (adding && /工件|零件/.test(s) && /球|多边形|锥形|异形/.test(s)) throw new Error('该工件请通过 STL 导入');
        if (adding) {
          selection = objects.length;
          objects.push(E.objectFor(kind === 'part' ? 'box' : kind, selection, objects));
        } else if (kind) {
          const matches = o => kind === 'part' ? o.kind !== 'table' : o.kind === kind;
          if (!objects[selection] || !matches(objects[selection])) selection = objects.map(matches).lastIndexOf(true);
        }
        const original = objects[selection];
        if (!original) throw new Error('请先在场景树中选中要调整的工件，或输入“添加一个方块工件”');
        if (/删除|移除/.test(s)) {
          replies.push('已移除' + original.name);
          objects.splice(selection, 1);
          selection = objects.length - 1;
        } else {
          const part = { ...original, pos: original.pos.slice(), size: original.size.slice() };
          const onTable = part.kind !== 'table' && /工作台上|放至台面/.test(s);
          if (onTable) {
            const table = objects.find(o => o.kind === 'table' && o.visible);
            if (!table) throw new Error('请先添加工作台');
            if (Math.abs(part.pos[0] - table.pos[0]) > table.size[0] / 2 || Math.abs(part.pos[1] - table.pos[1]) > table.size[1] / 2) {
              part.pos = table.pos.slice();
            }
            part.pos[2] = table.pos[2] + table.size[2];
          }
          editPart(part, s);
          if (!adding && !onTable && ['size','pos','yaw','scale','visible','material'].every(k => String(part[k]) === String(original[k]))) {
            throw new Error('没有识别到参数变化。试试“把它向右移动 40 mm”或“旋转 30 度”。');
          }
          objects[selection] = part;
          replies.push((adding ? '已添加' : '已更新') + part.name + ' · ' + E.materials[part.material].label);
        }
        objectsChanged = true;
      } else if (mat) {
        load.material = mat;
        loadChanged = true;
        replies.push('连杆材料 ' + E.materials[mat].label);
      }
      for (const [key, label] of [['diameter','外径'], ['wall','壁厚']]) {
        const v = numberAfter(s, label);
        if (v !== undefined) {
          load[key] = v;
          loadChanged = true;
          replies.push(`${label} ${v} mm`);
        }
      }
      if (start === replies.length) throw new Error(`没能识别“${s.slice(0, 36)}”。试试下方的建模示例。`);
    }
    return { joints: E.validateArm(joints), effector, load: E.validateLoad(load),
      objects: objectsChanged ? E.validateObjects(objects) : scene.objects, selection, armChanged, loadChanged,
      objectsChanged, response: replies.filter((r, i) => r !== replies[i - 1]).join('。') + '。' };
  }

  return { run };
})();
if (typeof module !== 'undefined' && module.exports) module.exports = StudioCommand;
