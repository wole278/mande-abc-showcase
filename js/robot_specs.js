/**
 * JiShen-PIADP Robot Kinematic & Digital Twin SSOT (matching `library_owned/robots/specs/*.json`
 * and `core_cpp/kinematics/fk_solver.cpp`).
 */

export const ROBOT_SPECS = {
  ier7_910_mi: {
    id: 'ier7_910_mi',
    name: 'ESTUN iER7-910-MI',
    subtitle: '600 mm 工业机台 · 7 kg 负载 · ±0.03 mm · 已实机联调',
    baseZ: 0.600,
    pedestalHeightM: 0.600,
    maxReachMm: 917,
    calibratedWristReachMm: 918.5513,
    sign: [-1, 1, 1, -1, 1, -1],
    zeroOffsetDeg: [0, 0, 0, 0, 0, 0],
    eulerConvention: 'ZYX_flange_Ry90',
    gate3TolMm: 0.01,
    zeroPoseFlangeLocalMm: [565.5853, 0.0, 862.3467],
    zeroPoseFlangeWorldMm: [565.5853, 0.0, 1462.3467],
    tcpOffsetM: [0.136, 0.0, -0.142],
    defaultQDeg: [0, -12, 46, 0, -34, 0],
    cameraPreset: { pos: [1.75, 1.55, 1.48], target: [0.36, 0.92, 0.0] },
    workbench: {
      centerX: 0.54,
      centerY: 0.0,
      sizeX: 0.58,
      sizeY: 0.72,
      topZ: 0.720,
    },
    toolGlb: '/api/library/robots/ier7_910_mi/fly_vision_tool.glb',
    links: [
      { name: 'base_link', parentXyz: [0, 0, 0], axis: null, glb: '/api/library/robots/ier7_910_mi/base_link.glb' },
      { name: 'link1', joint: 'J1', parentXyz: [0, 0, 0], axis: [0, 0, 1], limitDeg: [-170, 170], glb: '/api/library/robots/ier7_910_mi/link1.glb' },
      { name: 'link2', joint: 'J2', parentXyz: [0.0393777, 0, 0.3910000], axis: [0, 1, 0], limitDeg: [-80, 135], glb: '/api/library/robots/ier7_910_mi/link2.glb' },
      { name: 'link3', joint: 'J3', parentXyz: [0, 0, 0.4311600], axis: [0, 1, 0], limitDeg: [-190, 65], glb: '/api/library/robots/ier7_910_mi/link3.glb' },
      { name: 'link4', joint: 'J4', parentXyz: [0, 0, 0.0401867], axis: [1, 0, 0], limitDeg: [-190, 190], glb: '/api/library/robots/ier7_910_mi/link4.glb' },
      { name: 'link5', joint: 'J5', parentXyz: [0.4462076, 0, 0], axis: [0, 1, 0], limitDeg: [-120, 120], glb: '/api/library/robots/ier7_910_mi/link5.glb' },
      { name: 'link6', joint: 'J6', parentXyz: [0.0800000, 0, 0], axis: [1, 0, 0], limitDeg: [-360, 360], glb: '/api/library/robots/ier7_910_mi/link6.glb' },
    ],
  },
  ier12_2000_hw: {
    id: 'ier12_2000_hw',
    name: 'ESTUN iER12-2000-HW',
    subtitle: '地面钢板底座 · 12 kg 中空腕 · 2015 mm 臂展',
    baseZ: 0.0,
    pedestalHeightM: 0.0,
    maxReachMm: 2015,
    tcpOffsetM: [0.23, 0.0, -0.045],
    defaultQDeg: [0, -2, -8, 0, 100, 0],
    cameraPreset: { pos: [2.85, 1.95, 2.35], target: [0.80, 0.90, 0.0] },
    workbench: {
      centerX: 1.28,
      centerY: 0.0,
      sizeX: 0.70,
      sizeY: 1.10,
      topZ: 0.730,
    },
    toolGlb: null,
    links: [
      { name: 'base_link', parentXyz: [0, 0, 0], axis: null, glb: '/api/library/robots/ier12_2000_hw/base_link.glb' },
      { name: 'link1', joint: 'J1', parentXyz: [0, 0, 0], axis: [0, 0, 1], limitDeg: [-170, 170], glb: '/api/library/robots/ier12_2000_hw/link1.glb' },
      { name: 'link2', joint: 'J2', parentXyz: [0.200, 0, 0.500], axis: [0, 1, 0], limitDeg: [-100, 155], glb: '/api/library/robots/ier12_2000_hw/link2.glb' },
      { name: 'link3', joint: 'J3', parentXyz: [0, 0, 0.760], axis: [0, 1, 0], limitDeg: [-160, 86], glb: '/api/library/robots/ier12_2000_hw/link3.glb' },
      { name: 'link4', joint: 'J4', parentXyz: [0, 0, 0.200], axis: [1, 0, 0], limitDeg: [-200, 200], glb: '/api/library/robots/ier12_2000_hw/link4.glb' },
      { name: 'link5', joint: 'J5', parentXyz: [1.036, 0, 0], axis: [0, 1, 0], limitDeg: [-135, 135], glb: '/api/library/robots/ier12_2000_hw/link5.glb' },
      { name: 'link6', joint: 'J6', parentXyz: [0.100, 0, 0], axis: [1, 0, 0], limitDeg: [-210, 210], glb: '/api/library/robots/ier12_2000_hw/link6.glb' },
    ],
  },
  yanshi01: {
    id: 'yanshi01',
    name: 'YanShi01 人形机器人',
    subtitle: '23-DoF 浮动基座 · 38.1 kg · O6 灵巧手 · MuJoCo 物理仿真（离线锁死）',
    kinematicTopology: 'floating_base_tree',
    dof: 23,
    floatingBase: true,
    realRobotDispatchLocked: true,
    totalMassKg: 38.099299,
    baseZ: 0.7066,
    pedestalHeightM: 0.0,
    maxReachMm: 580,
    tcpOffsetM: [0.149, 0.001, 0.0],
    defaultQDeg: [
      -15.0, 0.0, 0.0, 30.0, 0.0, -15.0,
      -15.0, 0.0, 0.0, 30.0, 0.0, -15.0,
      0.0,
      0.0, 10.0, 0.0, 20.0, 0.0,
      0.0, -10.0, 0.0, 20.0, 0.0,
    ],
    defaultPosesDeg: {
      zero: new Array(23).fill(0),
      stand: [
        -15.0, 0.0, 0.0, 30.0, 0.0, -15.0,
        -15.0, 0.0, 0.0, 30.0, 0.0, -15.0,
        0.0,
        0.0, 10.0, 0.0, 20.0, 0.0,
        0.0, -10.0, 0.0, 20.0, 0.0,
      ],
      walk_ready: [
        -14.0, 0.0, 0.0, 29.5, 0.0, -13.7,
        -14.0, 0.0, 0.0, 29.5, 0.0, -13.7,
        0.0,
        0.0, 10.2, -2.7, 45.0, 0.0,
        0.0, -9.7, 0.4, 45.0, 0.0,
      ],
      squat: [
        -34.0, 0.0, 0.0, 68.0, 0.0, -34.0,
        -34.0, 0.0, 0.0, 68.0, 0.0, -34.0,
        0.0,
        -18.0, 8.0, 0.0, 36.0, 0.0,
        -18.0, -8.0, 0.0, 36.0, 0.0,
      ],
      calib_guard: [
        -15.0, 0.0, 0.0, 30.0, 0.0, -15.0,
        -15.0, 0.0, 0.0, 30.0, 0.0, -15.0,
        0.0,
        -60.0, 0.0, -16.5, -14.3, -19.6,
        -60.0, 0.0, 16.5, -14.3, 19.6,
      ],
    },
    cameraPreset: { pos: [1.58, 1.15, 1.38], target: [0.02, 0.62, 0.0] },
    workbench: null,
    toolGlb: null,
    footSole: {
      lengthMm: 205.0,
      widthMm: 68.0,
      heelMm: -74.5,
      toeMm: 130.5,
      thicknessMm: 7.0,
      mountM: [0.025, 0.0, -0.04],
    },
    joints: [
      { sdkIndex: 0,  name: 'left_hip_pitch_joint',      label: '左髋 Pitch',  group: 'left_leg',  limitDeg: [-150, 150], axis: [0, 1, 0] },
      { sdkIndex: 1,  name: 'left_hip_roll_joint',       label: '左髋 Roll',   group: 'left_leg',  limitDeg: [-10, 80],   axis: [1, 0, 0] },
      { sdkIndex: 2,  name: 'left_hip_yaw_joint',        label: '左髋 Yaw',    group: 'left_leg',  limitDeg: [-150, 150], axis: [0, 0, 1] },
      { sdkIndex: 3,  name: 'left_knee_pitch_joint',     label: '左膝 Pitch',  group: 'left_leg',  limitDeg: [-1, 135],   axis: [0, 1, 0] },
      { sdkIndex: 4,  name: 'left_ankle_roll_joint',     label: '左踝 Roll',   group: 'left_leg',  limitDeg: [-25, 25],   axis: [1, 0, 0] },
      { sdkIndex: 5,  name: 'left_ankle_pitch_joint',    label: '左踝 Pitch',  group: 'left_leg',  limitDeg: [-45, 45],   axis: [0, 1, 0] },
      { sdkIndex: 6,  name: 'right_hip_pitch_joint',     label: '右髋 Pitch',  group: 'right_leg', limitDeg: [-150, 150], axis: [0, 1, 0] },
      { sdkIndex: 7,  name: 'right_hip_roll_joint',      label: '右髋 Roll',   group: 'right_leg', limitDeg: [-80, 10],   axis: [1, 0, 0] },
      { sdkIndex: 8,  name: 'right_hip_yaw_joint',       label: '右髋 Yaw',    group: 'right_leg', limitDeg: [-150, 150], axis: [0, 0, 1] },
      { sdkIndex: 9,  name: 'right_knee_pitch_joint',    label: '右膝 Pitch',  group: 'right_leg', limitDeg: [-1, 135],   axis: [0, 1, 0] },
      { sdkIndex: 10, name: 'right_ankle_roll_joint',    label: '右踝 Roll',   group: 'right_leg', limitDeg: [-25, 25],   axis: [1, 0, 0] },
      { sdkIndex: 11, name: 'right_ankle_pitch_joint',   label: '右踝 Pitch',  group: 'right_leg', limitDeg: [-45, 45],   axis: [0, 1, 0] },
      { sdkIndex: 12, name: 'waist_yaw_joint',           label: '腰部 Yaw',    group: 'waist',     limitDeg: [-150, 150], axis: [0, 0, 1] },
      { sdkIndex: 13, name: 'left_shoulder_pitch_joint', label: '左肩 Pitch',  group: 'left_arm',  limitDeg: [-170, 170], axis: [0, 1, 0] },
      { sdkIndex: 14, name: 'left_shoulder_roll_joint',  label: '左肩 Roll',   group: 'left_arm',  limitDeg: [-10, 160],  axis: [1, 0, 0] },
      { sdkIndex: 15, name: 'left_shoulder_yaw_joint',   label: '左肩 Yaw',    group: 'left_arm',  limitDeg: [-105, 105], axis: [0, 0, 1] },
      { sdkIndex: 16, name: 'left_elbow_pitch_joint',    label: '左肘 Pitch',  group: 'left_arm',  limitDeg: [-18, 90],   axis: [0, 1, 0] },
      { sdkIndex: 17, name: 'left_wrist_yaw_joint',      label: '左腕 Yaw',    group: 'left_arm',  limitDeg: [-105, 105], axis: [1, 0, 0] },
      { sdkIndex: 18, name: 'right_shoulder_pitch_joint', label: '右肩 Pitch', group: 'right_arm', limitDeg: [-170, 170], axis: [0, 1, 0] },
      { sdkIndex: 19, name: 'right_shoulder_roll_joint',  label: '右肩 Roll',  group: 'right_arm', limitDeg: [-160, 10],  axis: [1, 0, 0] },
      { sdkIndex: 20, name: 'right_shoulder_yaw_joint',   label: '右肩 Yaw',   group: 'right_arm', limitDeg: [-105, 105], axis: [0, 0, 1] },
      { sdkIndex: 21, name: 'right_elbow_pitch_joint',    label: '右肘 Pitch', group: 'right_arm', limitDeg: [-18, 90],   axis: [0, 1, 0] },
      { sdkIndex: 22, name: 'right_wrist_yaw_joint',      label: '右腕 Yaw',   group: 'right_arm', limitDeg: [-105, 105], axis: [1, 0, 0] },
    ],
    links: [
      { name: 'base_link', parent: null, sdkIndex: null, parentXyz: [0, 0, 0], parentRpy: [0, 0, 0], axis: null, glb: '/api/library/robots/yanshi01/base_link.glb' },
      { name: 'waist_yaw_link', parent: 'base_link', joint: 'waist_yaw_joint', sdkIndex: 12, parentXyz: [0, 0, 0.015], parentRpy: [0, 0, 0], axis: [0, 0, 1], limitDeg: [-150, 150], glb: '/api/library/robots/yanshi01/waist_yaw_link.glb' },
      { name: 'torso_link', parent: 'waist_yaw_link', sdkIndex: null, parentXyz: [0, 0, 0.2604], parentRpy: [0, 0, 0], axis: null, glb: '/api/library/robots/yanshi01/torso_link.glb' },
      { name: 'imu_link', parent: 'torso_link', sdkIndex: null, parentXyz: [0.07875, 0, -0.2068], parentRpy: [0, 0, 0], axis: null, glb: '/api/library/robots/yanshi01/imu_link.glb' },
      { name: 'camera_link', parent: 'torso_link', sdkIndex: null, parentXyz: [0.071504, 0, 0.1798], parentRpy: [0, 0.5236, 0], axis: null, glb: '/api/library/robots/yanshi01/camera_link.glb' },
      { name: 'left_upper_arm_pitch_link', parent: 'torso_link', joint: 'left_shoulder_pitch_joint', sdkIndex: 13, parentXyz: [0, 0.09365, 0], parentRpy: [0, 0, 0], axis: [0, 1, 0], limitDeg: [-170, 170], glb: '/api/library/robots/yanshi01/left_upper_arm_pitch_link.glb' },
      { name: 'left_upper_arm_roll_link', parent: 'left_upper_arm_pitch_link', joint: 'left_shoulder_roll_joint', sdkIndex: 14, parentXyz: [0, 0.082, 0], parentRpy: [0, 0, 0], axis: [1, 0, 0], limitDeg: [-10, 160], glb: '/api/library/robots/yanshi01/left_upper_arm_roll_link.glb' },
      { name: 'left_upper_arm_yaw_link', parent: 'left_upper_arm_roll_link', joint: 'left_shoulder_yaw_joint', sdkIndex: 15, parentXyz: [0, 0, -0.105], parentRpy: [0, 0, 0], axis: [0, 0, 1], limitDeg: [-105, 105], glb: '/api/library/robots/yanshi01/left_upper_arm_yaw_link.glb' },
      { name: 'left_lower_arm_pitch_link', parent: 'left_upper_arm_yaw_link', joint: 'left_elbow_pitch_joint', sdkIndex: 16, parentXyz: [0, 0, -0.105], parentRpy: [0, 0, 0], axis: [0, 1, 0], limitDeg: [-18, 90], glb: '/api/library/robots/yanshi01/left_lower_arm_pitch_link.glb' },
      { name: 'left_hand_yaw_link', parent: 'left_lower_arm_pitch_link', joint: 'left_wrist_yaw_joint', sdkIndex: 17, parentXyz: [0.105, 0, 0], parentRpy: [0, 0, 0], axis: [1, 0, 0], limitDeg: [-105, 105], glb: '/api/library/robots/yanshi01/left_hand_yaw_link.glb' },
      { name: 'left_end_effector_link', parent: 'left_hand_yaw_link', sdkIndex: null, parentXyz: [0.08, 0, 0], parentRpy: [0, 0, 0], axis: null, glb: '/api/library/robots/yanshi01/left_end_effector_link.glb' },
      { name: 'right_upper_arm_pitch_link', parent: 'torso_link', joint: 'right_shoulder_pitch_joint', sdkIndex: 18, parentXyz: [0, -0.09365, 0], parentRpy: [0, 0, 0], axis: [0, 1, 0], limitDeg: [-170, 170], glb: '/api/library/robots/yanshi01/right_upper_arm_pitch_link.glb' },
      { name: 'right_upper_arm_roll_link', parent: 'right_upper_arm_pitch_link', joint: 'right_shoulder_roll_joint', sdkIndex: 19, parentXyz: [0, -0.082, 0], parentRpy: [0, 0, 0], axis: [1, 0, 0], limitDeg: [-160, 10], glb: '/api/library/robots/yanshi01/right_upper_arm_roll_link.glb' },
      { name: 'right_upper_arm_yaw_link', parent: 'right_upper_arm_roll_link', joint: 'right_shoulder_yaw_joint', sdkIndex: 20, parentXyz: [0, 0, -0.105], parentRpy: [0, 0, 0], axis: [0, 0, 1], limitDeg: [-105, 105], glb: '/api/library/robots/yanshi01/right_upper_arm_yaw_link.glb' },
      { name: 'right_lower_arm_pitch_link', parent: 'right_upper_arm_yaw_link', joint: 'right_elbow_pitch_joint', sdkIndex: 21, parentXyz: [0, 0, -0.105], parentRpy: [0, 0, 0], axis: [0, 1, 0], limitDeg: [-18, 90], glb: '/api/library/robots/yanshi01/right_lower_arm_pitch_link.glb' },
      { name: 'right_hand_yaw_link', parent: 'right_lower_arm_pitch_link', joint: 'right_wrist_yaw_joint', sdkIndex: 22, parentXyz: [0.105, 0, 0], parentRpy: [0, 0, 0], axis: [1, 0, 0], limitDeg: [-105, 105], glb: '/api/library/robots/yanshi01/right_hand_yaw_link.glb' },
      { name: 'right_end_effector_link', parent: 'right_hand_yaw_link', sdkIndex: null, parentXyz: [0.08, 0, 0], parentRpy: [0, 0, 0], axis: null, glb: '/api/library/robots/yanshi01/right_end_effector_link.glb' },
      { name: 'left_thigh_pitch_link', parent: 'base_link', joint: 'left_hip_pitch_joint', sdkIndex: 0, parentXyz: [0, 0.048521, -0.076847], parentRpy: [-0.2618, 0, 0], axis: [0, 1, 0], limitDeg: [-150, 150], glb: '/api/library/robots/yanshi01/left_thigh_pitch_link.glb' },
      { name: 'left_thigh_roll_link', parent: 'left_thigh_pitch_link', joint: 'left_hip_roll_joint', sdkIndex: 1, parentXyz: [0, 0.074, 0], parentRpy: [0.2618, 0, 0], axis: [1, 0, 0], limitDeg: [-10, 80], glb: '/api/library/robots/yanshi01/left_thigh_roll_link.glb' },
      { name: 'left_thigh_yaw_link', parent: 'left_thigh_roll_link', joint: 'left_hip_yaw_joint', sdkIndex: 2, parentXyz: [0, 0, -0.0875], parentRpy: [0, 0, 0], axis: [0, 0, 1], limitDeg: [-150, 150], glb: '/api/library/robots/yanshi01/left_thigh_yaw_link.glb' },
      { name: 'left_shank_pitch_link', parent: 'left_thigh_yaw_link', joint: 'left_knee_pitch_joint', sdkIndex: 3, parentXyz: [0, 0, -0.2031], parentRpy: [0, 0, 0], axis: [0, 1, 0], limitDeg: [-1, 135], glb: '/api/library/robots/yanshi01/left_shank_pitch_link.glb' },
      { name: 'left_foot_roll_link', parent: 'left_shank_pitch_link', joint: 'left_ankle_roll_joint', sdkIndex: 4, parentXyz: [0, 0, -0.28], parentRpy: [0, 0, 0], axis: [1, 0, 0], limitDeg: [-25, 25], glb: '/api/library/robots/yanshi01/left_foot_roll_link.glb' },
      { name: 'left_foot_pitch_link', parent: 'left_foot_roll_link', joint: 'left_ankle_pitch_joint', sdkIndex: 5, parentXyz: [0, 0, 0], parentRpy: [0, 0, 0], axis: [0, 1, 0], limitDeg: [-45, 45], glb: '/api/library/robots/yanshi01/left_foot_pitch_link.glb' },
      { name: 'right_thigh_pitch_link', parent: 'base_link', joint: 'right_hip_pitch_joint', sdkIndex: 6, parentXyz: [0, -0.048521, -0.076847], parentRpy: [0.2618, 0, 0], axis: [0, 1, 0], limitDeg: [-150, 150], glb: '/api/library/robots/yanshi01/right_thigh_pitch_link.glb' },
      { name: 'right_thigh_roll_link', parent: 'right_thigh_pitch_link', joint: 'right_hip_roll_joint', sdkIndex: 7, parentXyz: [0, -0.074, 0], parentRpy: [-0.2618, 0, 0], axis: [1, 0, 0], limitDeg: [-80, 10], glb: '/api/library/robots/yanshi01/right_thigh_roll_link.glb' },
      { name: 'right_thigh_yaw_link', parent: 'right_thigh_roll_link', joint: 'right_hip_yaw_joint', sdkIndex: 8, parentXyz: [0, 0, -0.0875], parentRpy: [0, 0, 0], axis: [0, 0, 1], limitDeg: [-150, 150], glb: '/api/library/robots/yanshi01/right_thigh_yaw_link.glb' },
      { name: 'right_shank_pitch_link', parent: 'right_thigh_yaw_link', joint: 'right_knee_pitch_joint', sdkIndex: 9, parentXyz: [0, 0, -0.2031], parentRpy: [0, 0, 0], axis: [0, 1, 0], limitDeg: [-1, 135], glb: '/api/library/robots/yanshi01/right_shank_pitch_link.glb' },
      { name: 'right_foot_roll_link', parent: 'right_shank_pitch_link', joint: 'right_ankle_roll_joint', sdkIndex: 10, parentXyz: [0, 0, -0.28], parentRpy: [0, 0, 0], axis: [1, 0, 0], limitDeg: [-25, 25], glb: '/api/library/robots/yanshi01/right_foot_roll_link.glb' },
      { name: 'right_foot_pitch_link', parent: 'right_foot_roll_link', joint: 'right_ankle_pitch_joint', sdkIndex: 11, parentXyz: [0, 0, 0], parentRpy: [0, 0, 0], axis: [0, 1, 0], limitDeg: [-45, 45], glb: '/api/library/robots/yanshi01/right_foot_pitch_link.glb' },
    ],
  },
};

export function getRobotSpec(id) {
  const key = String(id || 'ier7_910_mi').toLowerCase().replace(/-/g, '_');
  return ROBOT_SPECS[key] || ROBOT_SPECS.ier7_910_mi;
}

export function isTreeHumanoidSpec(spec) {
  return spec?.kinematicTopology === 'floating_base_tree';
}

export function getRobotDof(spec) {
  if (!spec) return 6;
  if (Number.isFinite(Number(spec.dof))) return Number(spec.dof);
  if (Array.isArray(spec.joints)) return spec.joints.length;
  return 6;
}

export function getRobotJointMeta(spec) {
  if (Array.isArray(spec?.joints) && spec.joints.length > 0) {
    return spec.joints;
  }
  const out = [];
  for (let i = 0; i < 6; i++) {
    const lk = spec?.links?.[i + 1];
    out.push({
      sdkIndex: i,
      name: lk?.joint || `J${i + 1}`,
      label: lk?.joint || `J${i + 1}`,
      group: 'arm',
      limitDeg: lk?.limitDeg || [-180, 180],
      axis: lk?.axis || [0, 0, 1],
    });
  }
  return out;
}
