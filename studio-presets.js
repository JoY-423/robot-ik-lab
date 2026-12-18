/* Classic industrial robot presets for RoboLab 2.0 Studio */
const StudioPresets = (() => {
  // AXIAL, 10.5–12.5 s in the film. Embedded for direct file:// playback.
  const axialCSV = `time_s,J1_deg,J2_deg,J3_deg,J4_deg,J5_deg,J6_deg
0.0000000,-22.667,-8.571,8.153,0,47.918,21.835
0.0333333,-22.31,-8.132,7.393,0,48.365,19.195
0.0666667,-21.36,-6.921,5.296,0,49.594,17.319
0.1000000,-20.012,-5.082,2.107,0,51.447,16.18
0.1333333,-18.457,-2.757,-1.934,0,53.775,15.709
0.1666667,-16.861,-0.105,-6.568,0,56.423,15.794
0.2000000,-15.357,2.69,-11.486,0,59.212,16.273
0.2333333,-14.053,5.402,-16.299,0,61.925,16.979
0.2666667,-13.032,7.758,-20.515,0,64.288,17.891
0.3000000,-12.364,9.43,-23.527,0,65.97,19.027
0.3333333,-12.123,10.063,-24.671,0,66.608,20.404
0.3666667,-11.884,10.388,-24.662,0,66.148,22.033
0.4000000,-11.251,11.292,-24.676,0,64.916,23.927
0.4333333,-10.35,12.683,-24.799,0,63.145,26.094
0.4666667,-9.308,14.462,-25.117,0,61.07,28.541
0.5000000,-8.233,16.508,-25.673,0,58.915,31.271
0.5333333,-7.217,18.663,-26.453,0,56.874,34.287
0.5666667,-6.331,20.739,-27.373,0,55.105,37.59
0.6000000,-5.633,22.517,-28.28,0,53.732,41.178
0.6333333,-5.176,23.757,-28.976,0,52.845,45.048
0.6666667,-5.011,24.221,-29.249,0,52.527,49.196
0.7000000,-5.011,24.043,-28.215,0,51.42,53.614
0.7333333,-5.011,23.63,-25.516,0,48.45,58.295
0.7666667,-5.011,23.2,-21.794,0,44.15,63.23
0.8000000,-5.011,22.945,-17.636,0,39.024,68.407
0.8333333,-5.011,22.976,-13.509,0,33.534,73.816
0.8666667,-5.011,23.313,-9.755,0,28.11,79.442
0.9000000,-5.011,23.884,-6.61,0,23.17,85.273
0.9333333,-5.011,24.537,-4.228,0,19.126,91.292
0.9666667,-5.011,25.073,-2.715,0,16.394,97.484
1.0000000,-5.011,25.29,-2.179,0,15.389,103.833
1.0333333,-5.176,24.953,-1.248,0,14.669,110.32
1.0666667,-5.633,24.074,1.23,0,12.728,116.928
1.1000000,-6.331,22.866,4.768,0,9.894,123.639
1.1333333,-7.217,21.539,8.896,0,6.481,130.432
1.1666667,-8.233,20.267,13.198,0,2.785,137.289
1.2000000,-9.308,19.176,17.321,0,-0.913,144.189
1.2333333,-10.35,18.34,20.962,0,-4.329,151.114
1.2666667,-11.251,17.776,23.859,0,-7.167,158.043
1.3000000,-11.884,17.46,25.775,0,-9.109,164.955
1.3333333,-12.123,17.358,26.47,0,-9.828,171.832
1.3666667,-12.364,16.729,26.815,0,-9.418,178.653
1.4000000,-13.032,15.02,27.712,0,-8.264,185.399
1.4333333,-14.053,12.495,28.937,0,-6.46,192.05
1.4666667,-15.357,9.429,30.263,0,-4.108,198.588
1.5000000,-16.861,6.104,31.501,0,-1.355,204.994
1.5333333,-18.457,2.81,32.52,0,1.586,211.251
1.5666667,-20.012,-0.17,33.26,0,4.439,217.341
1.6000000,-21.36,-2.576,33.725,0,6.883,223.249
1.6333333,-22.31,-4.178,33.967,0,8.585,228.959
1.6666667,-22.667,-4.761,34.041,0,9.22,234.457
1.7000000,-22.667,-5.112,33.454,0,10.41,239.728
1.7333333,-22.667,-5.982,31.817,0,13.601,244.761
1.7666667,-22.667,-7.049,29.292,0,18.201,249.545
1.8000000,-22.667,-8.022,26.053,0,23.637,254.069
1.8333333,-22.667,-8.712,22.322,0,29.39,258.326
1.8666667,-22.667,-9.046,18.381,0,34.997,262.307
1.9000000,-22.667,-9.066,14.575,0,40.047,266.009
1.9333333,-22.667,-8.887,11.304,0,44.147,269.426
1.9666667,-22.667,-8.67,9.012,0,46.906,272.557
2.0000000,-22.667,-8.571,8.153,0,47.918,275.402`;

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
      id: 'axial',
      name: 'AXIAL 六轴臂 · 画六边形',
      topology: 'serial',
      effector: 'laser',
      note: 'J1 绕竖直 Z 轴回转。激光笔沿竖直平面绘制边长 98 mm 的 RoboLab 六边形。',
      csv: axialCSV,
      joints: [
        { type: 'R', axis: 'Z', linkAxis: 'Z', length: 168, value: -22.667, min: -130, max: 130 },
        { type: 'R', axis: 'Y', linkAxis: 'Z', length: 240.8, value: -8.571, min: -90, max: 90 },
        { type: 'R', axis: 'Y', linkAxis: 'X', length: 99.6, value: 8.153, min: -110, max: 110 },
        { type: 'R', axis: 'X', linkAxis: 'X', length: 130.8, value: 0, min: -180, max: 180 },
        { type: 'R', axis: 'Y', linkAxis: 'X', length: 56.8, value: 47.918, min: -100, max: 100 },
        { type: 'R', axis: 'X', linkAxis: 'X', length: 69.6, value: 21.835, min: -360, max: 360 }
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

  // Keep the film mesh on pose edits and scene reloads, never stretch it over a different arm.
  const axial = presets.find(p => p.id === 'axial');
  function isAxial(joints) {
    return joints.length === axial.joints.length && axial.joints.every((joint, i) => {
      const candidate = joints[i];
      return candidate.type === joint.type && candidate.axis === joint.axis
        && (candidate.linkAxis ?? 'X') === joint.linkAxis && candidate.length === joint.length;
    });
  }

  return { list, get, isAxial };
})();

if (typeof globalThis !== 'undefined') globalThis.StudioPresets = StudioPresets;
if (typeof module !== 'undefined' && module.exports) module.exports = StudioPresets;
