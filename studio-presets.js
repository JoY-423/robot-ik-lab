/* Classic industrial robot presets for RoboLab 2.0 Studio */
const StudioPresets = (() => {
  const presets = [
    {
      id: 'default-4dof',
      name: '默认 4-DOF 混联臂（R-R-P-R）',
      topology: 'serial',
      effector: 'gripper',
      note: '首段沿 +Z 竖立，J1 绕 Z 回转。观察肩部俯仰、伸缩臂 P 副与腕部俯仰的联动。',
      joints: [
        { type: 'R', axis: 'Z', value: 30, length: 104, linkAxis: 'Z' },
        { type: 'R', axis: 'Y', value: -27, length: 110 },
        { type: 'P', axis: 'X', value: 35, length: 58 },
        { type: 'R', axis: 'Y', value: 42, length: 62 }
      ]
    },
    {
      id: 'scara-4dof',
      name: 'SCARA 平面装配臂（R-R-P-R）',
      topology: 'serial',
      effector: 'suction',
      note: '典型 3C 电子高速装配构型：前两轴绕 Z 轴平面定位，第 3 轴 Z 向垂直升降，第 4 轴末端定向。',
      joints: [
        { type: 'R', axis: 'Z', value: 28, length: 130 },
        { type: 'R', axis: 'Z', value: -58, length: 105 },
        { type: 'P', axis: 'Z', value: -36, length: 42 },
        { type: 'R', axis: 'Z', value: 30, length: 34 }
      ]
    },
    {
      id: 'ur-6dof',
      name: 'UR 风格 6-DOF 协作臂',
      topology: 'serial',
      effector: 'gripper',
      note: '工业协作机械臂经典构型：腰转 + 大臂/小臂/腕部三平行 Y 轴 + 末端双转轴，工作空间近似球壳。',
      joints: [
        { type: 'R', axis: 'Z', value: 25, length: 52, linkAxis: 'Z' },
        { type: 'R', axis: 'Y', value: -42, length: 128 },
        { type: 'R', axis: 'Y', value: 68, length: 112 },
        { type: 'R', axis: 'Y', value: -26, length: 52 },
        { type: 'R', axis: 'Z', value: 35, length: 46 },
        { type: 'R', axis: 'X', value: 18, length: 36 }
      ]
    },
    {
      id: 'puma-6dof',
      name: 'PUMA 560 经典 6 轴工业臂',
      topology: 'serial',
      effector: 'laser',
      note: '机器人学教材标准 6R 构型（Pieper 腕部解耦）：前 3 轴定位置，后 3 轴 Z-Y-Z 球形腕定姿态。',
      joints: [
        { type: 'R', axis: 'Z', value: 36, length: 64, linkAxis: 'Z' },
        { type: 'R', axis: 'Y', value: -34, length: 124 },
        { type: 'R', axis: 'Y', value: 62, length: 102 },
        { type: 'R', axis: 'Z', value: 45, length: 48 },
        { type: 'R', axis: 'Y', value: 32, length: 44 },
        { type: 'R', axis: 'Z', value: -20, length: 34 }
      ]
    },
    {
      id: 'delta-pick',
      name: 'Delta 高速分拣构型（逆解模式）',
      topology: 'delta',
      deltaMode: 'ik',
      target: [48, -32, 205],
      note: '三自由度纯平移并联构型，切入解析逆解 IK 模式，可直接拖拽 3D Gizmo 或目标滑块观察高速分拣位姿。'
    },
    {
      id: 'stewart-sim',
      name: 'Stewart 六自由度姿态平台',
      topology: 'stewart',
      pose: [22, -16, 252, 12, -10, 16],
      note: '六支链空间全姿态并联平台，常用于飞行模拟与精密隔振；右侧同步监测六缸行程与球铰最大摆角。'
    }
  ];

  function list() {
    return presets.map(p => ({ ...p, joints: p.joints ? p.joints.map(j => ({ ...j })) : undefined }));
  }

  function get(id) {
    const found = presets.find(p => p.id === id);
    if (!found) return null;
    return { ...found, joints: found.joints ? found.joints.map(j => ({ ...j })) : undefined };
  }

  return { list, get };
})();

if (typeof globalThis !== 'undefined') globalThis.StudioPresets = StudioPresets;
if (typeof module !== 'undefined' && module.exports) module.exports = StudioPresets;
