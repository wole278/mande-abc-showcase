import * as THREE from '../vendor/three/build/three.module.js';
import { getRobotSpec, isTreeHumanoidSpec, getRobotDof, getRobotJointMeta } from './robot_specs.js';
import {
  buildToolAssembly,
  buildEnvironmentElement,
  buildRobotBaseMount,
  sampleConveyorPath,
} from './parametric_assets.js';
import { buildSimProductGroup } from './sim_products.js';
import { PickPlaceCellEngine } from './pick_place_sim.js';
import {
  ConstraintFrameGizmo,
  EntityTransformGizmo,
  measureConstraintFrameErrorMm,
} from './gizmo_3d.js';
import { PostureCellVisual, evaluatePostureCellLocal } from './posture_cell.js';
import {
  CONTACT_EPS_M,
  collectEntityOBBsInFW,
  testMovingSetPenetration,
  auditFullScenePenetrations,
  computeSupportLiftMm,
  computeSnapToSupportDeltaZMm,
} from './physics_guard.js';

const DEG2RAD = Math.PI / 180;

export const MODELING_DATUM_ROLES = {
  locate: { label: '定位基点', colorHex: 0xf59e0b, css: '#f59e0b' },
  capture: { label: '拍照基点', colorHex: 0x06b6d4, css: '#06b6d4' },
  home: { label: '待机原点', colorHex: 0x60a5fa, css: '#60a5fa' },
  work: { label: '作业基点', colorHex: 0x34d399, css: '#34d399' },
  custom: { label: '自定义基点', colorHex: 0xa78bfa, css: '#a78bfa' },
};

export function isMotionEntity(ent) {
  if (!ent) return false;
  if (ent.kind === 'robot' || ent.kind === 'external_axis') return true;
  if (ent.kind === 'environment') {
    return ent.templateId === 'env_conveyor';
  }
  return false;
}

/**
 * JiShen-PIADP Phase 2 · Entity-Component Multi-Robot Project Scene Engine
 *
 * Manages:
 *  - Explicit Global World Origin F_W (0, 0, 0)
 *  - Arbitrary combinations of same-model / mixed-model robots (upright / inverted / wall)
 *  - 7th-axis Linear Rails T_W_Bi(s) & 1/2-axis Positioners (6+1 / 6+2 / 6+3 chains)
 *  - Parametric Constraint Frames with 0.000 mm 6-way Gizmo sync
 *  - Unified Click-to-Select + EntityTransformGizmo + PostureCell ("身前三尺") envelopes
 *  - Multi-robot + external-axis keyframe recording & zero-drift replay verification
 */
export class ProjectSceneEngine {
  constructor(parentZUpGroup, loadGlbCachedFn, callbacks = {}) {
    this.rootGroup = new THREE.Group();
    this.rootGroup.name = 'project_scene_root';
    this.rootGroup.visible = false;
    parentZUpGroup.add(this.rootGroup);

    this.loadGlbCached = loadGlbCachedFn;
    this.callbacks = callbacks;

    this.entitiesLayer = new THREE.Group();
    this.rootGroup.add(this.entitiesLayer);

    // Prominent World Origin F_W (0,0,0) visual triad & calibration ring
    this.fwMarker = this._createWorldOriginMarker();
    this.rootGroup.add(this.fwMarker);

    // Physical anti-penetration visual alert boxes (red wireframes for any overlapping entity)
    this.penetrationLayer = new THREE.Group();
    this.penetrationLayer.name = 'penetration_alert_layer';
    this.rootGroup.add(this.penetrationLayer);
    this.lastPenetrationBlock = null;
    this.lastPenetrationAudit = { ok: true, count: 0, maxDepthMm: 0, hits: [] };
    this.liveHumanoidPhysicsActive = false;

    // Unified World-Coordinate Multi-Robot smooth spline trajectory layer (color-coded per robot in F_W)
    this.worldTrajectoriesLayer = new THREE.Group();
    this.worldTrajectoriesLayer.name = 'world_multirobot_trajectories_layer';
    this.rootGroup.add(this.worldTrajectoriesLayer);

    // 3D Modeling Datum markers layer (locate/capture/home/work datums in F_W, strictly visual-only)
    this.datumsLayer = new THREE.Group();
    this.datumsLayer.name = 'modeling_datums_layer';
    this.datumsLayer.userData.physicalRole = 'visual_effect';
    this.datumsLayer.userData.isNonCollidableVisual = true;
    this.rootGroup.add(this.datumsLayer);
    this.showDatumMarkers = true;

    // Interactive Fig.1 Oblique Partition Line & Co-directional Wavefront Arrows layer (visual-only)
    this.obliquePartitionLayer = new THREE.Group();
    this.obliquePartitionLayer.name = 'oblique_partition_layer';
    this.obliquePartitionLayer.userData.physicalRole = 'visual_effect';
    this.obliquePartitionLayer.userData.isNonCollidableVisual = true;
    this.rootGroup.add(this.obliquePartitionLayer);

    // Gizmos
    this.constraintGizmo = new ConstraintFrameGizmo();
    this.entityGizmo = new EntityTransformGizmo();
    this.rootGroup.add(this.entityGizmo.group);

    // Active recipe state
    this.recipe = this.createEmptyRecipe('scene_untitled', '新建多机项目场景');
    this.selectedEntityId = null;
    this.toolJogActive = false;

    // Runtime map: entityId -> { entity, root, mountAnchor, jointGroups, toolMount, toolVfx, postureCell, pickRoot }
    this.runtimeMap = new Map();

    // Keyframe playback state
    this.playing = false;
    this.playTimeSec = 0;
    this._elapsedSec = 0;
    this._lastBuildToken = 0;

    // Dynamic multi-station Pick-and-Place, splitting & layered boxing choreography engine
    this.pickPlaceSim = new PickPlaceCellEngine(this);
  }

  _createWorldOriginMarker() {
    const grp = new THREE.Group();
    grp.name = 'world_origin_FW';
    const ring = new THREE.Mesh(
      new THREE.RingGeometry(0.14, 0.175, 48),
      new THREE.MeshBasicMaterial({ color: 0x4c8df6, transparent: true, opacity: 0.72, side: THREE.DoubleSide })
    );
    ring.position.z = 0.004;
    const crossGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-0.24, 0, 0.005), new THREE.Vector3(0.24, 0, 0.005),
      new THREE.Vector3(0, -0.24, 0.005), new THREE.Vector3(0, 0.24, 0.005),
    ]);
    const cross = new THREE.LineSegments(crossGeo, new THREE.LineBasicMaterial({ color: 0x60a5fa }));
    const axes = new THREE.AxesHelper(0.55);
    axes.position.z = 0.006;
    grp.add(ring, cross, axes);
    return grp;
  }

  createEmptyRecipe(id, name) {
    return {
      schemaVersion: '2.0',
      id,
      name,
      customerId: null,
      projectId: null,
      description: '',
      worldOrigin: {
        id: 'F_W_001',
        label: '产线统一世界零点 F_W (0, 0, 0)',
        offsetMm: [0, 0, 0],
        rotationDeg: [0, 0, 0],
      },
      clearancePolicy: {
        projectDefaultEnvClearanceMm: 30.0,
        minHardFloorMm: 2.0,
        pairOverrides: [],
      },
      entities: [],
      keyframes: [],
      revision: 0,
      updatedAtUtc: '',
      sha256: '',
    };
  }

  /** Built-in multi-robot showcase preset for instant Phase 2 Gate verification. */
  createPresetRecipe(presetKey) {
    if (presetKey === 'dual_mixed_cell') {
      return {
        schemaVersion: '2.0',
        id: 'dual_mixed_workcell',
        name: '异型双机(iER7+iER12) + 7轴地轨 + 双轴变位机 + 龙门约束框',
        customerId: null,
        projectId: null,
        description: '一源多机混编样板：iER7-910-MI 挂地轨第7轴视觉飞拍，iER12-2000-HW 固定弧焊，双轴变位机承载工件',
        worldOrigin: { id: 'F_W_001', label: '约束框架中心地面 F_W (0,0,0)', offsetMm: [0, 0, 0], rotationDeg: [0, 0, 0] },
        entities: [
          {
            id: 'frame_main',
            kind: 'constraint_frame',
            templateId: 'env_constraint_frame',
            name: '主作业约束框架',
            parentId: null,
            poseMmDeg: [100, 0, 0, 0, 0, 0],
            params: { style: 'gantry', lengthMm: 3600, widthMm: 2600, heightMm: 2500, profileMm: 60, groundClearanceMm: 0, postCount: 6, showSafeWall: 1 },
          },
          {
            id: 'rail_1',
            kind: 'external_axis',
            templateId: 'env_linear_rail',
            name: '第7轴重型地轨',
            parentId: null,
            poseMmDeg: [-820, 0, 0, 0, 0, 90],
            params: { mountStyle: 'floor', strokeMm: 2200, widthMm: 520, heightMm: 320, sMm: -350 },
          },
          {
            id: 'pos_2ax_1',
            kind: 'external_axis',
            templateId: 'env_positioner_2ax',
            name: '双轴L型变位机',
            parentId: null,
            poseMmDeg: [150, 0, 0, 0, 0, 0],
            params: { tableDiameterMm: 700, baseHeightMm: 720, theta1Deg: 10, theta2Deg: 0 },
          },
          {
            id: 'robot_ier7_1',
            kind: 'robot',
            templateId: 'ier7_910_mi',
            name: 'iER7-飞拍视觉机 #1 (挂地轨)',
            parentId: 'rail_1',
            mountSlot: 'carriage',
            poseMmDeg: [0, 0, 0, 0, 0, -90],
            qDeg: [0, -14, 44, 0, -30, 0],
            mountMode: 'upright',
            toolId: 'vision_2d_fly',
            toolParams: { wdMm: 145, fovWMm: 120, fovHMm: 90, dofMm: 16, tiltDeg: 0, lightIntensity: 90 },
            toolOffsetMm: [136, 0, -142],
            showPostureCell: true,
            controllerChannel: 'ERC3_CH1 (offline)',
            params: {},
          },
          {
            id: 'robot_ier12_2',
            kind: 'robot',
            templateId: 'ier12_2000_hw',
            name: 'iER12-中空腕弧焊机 #2',
            parentId: null,
            poseMmDeg: [1480, -150, 0, 0, 0, 180],
            qDeg: [6, 8, -16, 0, 82, 0],
            mountMode: 'upright',
            toolId: 'weld_arc',
            toolParams: { tcpReference: 'wire_tip', diameterMm: 3.6, stickoutMm: 15, tiltDeg: 22, wireFeedMMin: 7.0 },
            toolOffsetMm: [241, 0, 44],
            showPostureCell: true,
            controllerChannel: 'ERC3_CH2 (offline)',
            params: {},
          },
          {
            id: 'fence_front',
            kind: 'environment',
            templateId: 'env_light_curtain',
            name: '前侧安全光栅',
            parentId: null,
            poseMmDeg: [100, -1780, 0, 0, 0, 0],
            params: { spanMm: 2200, heightMm: 1600 },
          },
        ],
        keyframes: [
          {
            id: 'kf_0',
            label: 'T0 · 初始待命位',
            timeSec: 0,
            states: {
              rail_1: { sMm: -550 },
              pos_2ax_1: { theta1Deg: 0, theta2Deg: 0 },
              robot_ier7_1: { qDeg: [-15, -18, 48, 0, -30, 0] },
              robot_ier12_2: { qDeg: [18, 2, -12, 0, 86, 0] },
            },
          },
          {
            id: 'kf_1',
            label: 'T1 · 导轨进位 + 变位机倾翻协同',
            timeSec: 2.0,
            states: {
              rail_1: { sMm: 220 },
              pos_2ax_1: { theta1Deg: 25, theta2Deg: 90 },
              robot_ier7_1: { qDeg: [10, -8, 36, 0, -28, 15] },
              robot_ier12_2: { qDeg: [-12, 16, -24, 0, 74, -20] },
            },
          },
          {
            id: 'kf_2',
            label: 'T2 · 复检收尾回位',
            timeSec: 4.0,
            states: {
              rail_1: { sMm: -350 },
              pos_2ax_1: { theta1Deg: 10, theta2Deg: 180 },
              robot_ier7_1: { qDeg: [0, -14, 44, 0, -30, 0] },
              robot_ier12_2: { qDeg: [6, 8, -16, 0, 82, 0] },
            },
          },
        ],
        revision: 0,
        updatedAtUtc: '',
        sha256: '',
      };
    }

    if (presetKey === 'dual_same_ier7') {
      return {
        schemaVersion: '2.0',
        id: 'dual_ier7_spray_glue',
        name: '一机型多态双 iER7（正装喷涂 + 倒吊涂胶）+ 7轴导轨 + 约束框',
        customerId: null,
        projectId: null,
        description: '验证同一机型 iER7-910-MI 在世界零点 F_W 下正装与倒吊多态协同',
        worldOrigin: { id: 'F_W_001', label: '产线原点 F_W (0,0,0)', offsetMm: [0, 0, 0], rotationDeg: [0, 0, 0] },
        entities: [
          {
            id: 'frame_1',
            kind: 'constraint_frame',
            templateId: 'env_constraint_frame',
            name: '单元约束框架',
            parentId: null,
            poseMmDeg: [0, 0, 0, 0, 0, 0],
            params: { style: 'open', lengthMm: 2600, widthMm: 1800, heightMm: 2300, profileMm: 50, groundClearanceMm: 0, postCount: 4, showSafeWall: 1 },
          },
          {
            id: 'rail_floor',
            kind: 'external_axis',
            templateId: 'env_linear_rail',
            name: '地轨第7轴',
            parentId: null,
            poseMmDeg: [0, -520, 0, 0, 0, 0],
            params: { mountStyle: 'floor', strokeMm: 1800, widthMm: 460, heightMm: 280, sMm: -300 },
          },
          {
            id: 'robot_ier7_a',
            kind: 'robot',
            templateId: 'ier7_910_mi',
            name: 'iER7 #A · 正装喷涂（挂地轨）',
            parentId: 'rail_floor',
            mountSlot: 'carriage',
            poseMmDeg: [0, 0, 0, 0, 0, 90],
            qDeg: [0, -10, 42, 0, -32, 0],
            mountMode: 'upright',
            toolId: 'spray_air',
            toolParams: { pattern: 'fan', widthMm: 120, distanceMm: 200, fanAngleDeg: 0 },
            toolOffsetMm: [122, 0, 0],
            showPostureCell: true,
            controllerChannel: 'ERC3_A',
            params: {},
          },
          {
            id: 'robot_ier7_b',
            kind: 'robot',
            templateId: 'ier7_910_mi',
            name: 'iER7 #B · 倒吊精密涂胶',
            parentId: null,
            poseMmDeg: [240, 420, 2240, 180, 0, -90],
            qDeg: [0, -15, 38, 0, -25, 0],
            mountMode: 'inverted',
            toolId: 'glue_needle',
            toolParams: { diameterMm: 1.0, flowRateMlMin: 4.5, visualBoost: 2.0, beadColor: '#38bdf8' },
            toolOffsetMm: [170, 0, 0],
            showPostureCell: true,
            controllerChannel: 'ERC3_B',
            params: {},
          },
          {
            id: 'wb_center',
            kind: 'environment',
            templateId: 'env_workbench',
            name: '中央作业台',
            parentId: null,
            poseMmDeg: [0, 100, 0, 0, 0, 0],
            params: { lengthMm: 1100, widthMm: 680, heightMm: 740 },
          },
        ],
        keyframes: [
          {
            id: 'kf_0',
            label: 'T0 · 双机同步起点',
            timeSec: 0,
            states: {
              rail_floor: { sMm: -400 },
              robot_ier7_a: { qDeg: [-12, -10, 42, 0, -32, 0] },
              robot_ier7_b: { qDeg: [15, -15, 38, 0, -25, 0] },
            },
          },
          {
            id: 'kf_1',
            label: 'T1 · 协同作业中点',
            timeSec: 2.0,
            states: {
              rail_floor: { sMm: 400 },
              robot_ier7_a: { qDeg: [18, -4, 34, 0, -30, 0] },
              robot_ier7_b: { qDeg: [-20, -6, 30, 0, -24, 0] },
            },
          },
        ],
        revision: 0,
        updatedAtUtc: '',
        sha256: '',
      };
    }

    return this.createEmptyRecipe('blank_world_fw', '空世界零点场景');
  }

  setVisible(visible) {
    this.rootGroup.visible = Boolean(visible);
    if (!visible) {
      this.playing = false;
    }
  }

  async loadRecipe(recipe) {
    this.playing = false;
    this.playTimeSec = 0;
    this.recipe = JSON.parse(JSON.stringify(recipe));
    if (!this.recipe.entities) this.recipe.entities = [];
    if (!this.recipe.keyframes) this.recipe.keyframes = [];
    if (!this.recipe.worldOrigin) {
      this.recipe.worldOrigin = { id: 'F_W_001', label: 'F_W (0,0,0)', offsetMm: [0, 0, 0], rotationDeg: [0, 0, 0] };
    }
    if (!this.recipe.clearancePolicy || typeof this.recipe.clearancePolicy !== 'object') {
      this.recipe.clearancePolicy = {
        projectDefaultEnvClearanceMm: 30.0,
        minHardFloorMm: 2.0,
        pairOverrides: [],
      };
    } else {
      if (!Number.isFinite(Number(this.recipe.clearancePolicy.projectDefaultEnvClearanceMm))) {
        this.recipe.clearancePolicy.projectDefaultEnvClearanceMm = 30.0;
      }
      if (!Number.isFinite(Number(this.recipe.clearancePolicy.minHardFloorMm))) {
        this.recipe.clearancePolicy.minHardFloorMm = 2.0;
      }
      if (!Array.isArray(this.recipe.clearancePolicy.pairOverrides)) {
        this.recipe.clearancePolicy.pairOverrides = [];
      }
    }
    // Migrate legacy virtual-focus/spray-plume catalog offsets to exact physical hardware exit TCPs
    const LEGACY_TOOL_OFFSETS = {
      vision_3d_laser: { from: [[275, 0, 0]], to: [92, 0, 0] },
      vision_stereo: { from: [[405, 0, 0]], to: [94, 0, 0] },
      spray_air: { from: [[320, 0, 0], [140, 0, -90]], to: [122, 0, 0] },
      spray_rotary: { from: [[375, 0, 0]], to: [122, 0, 0] },
      spray_micro: { from: [[215, 0, 0]], to: [122, 0, 0] },
      glue_needle: { from: [[0, 0, -165]], to: [170, 0, 0] },
      custom_dual_tcp: { from: [[260, -60, 0]], to: [120, -60, 0] },
    };
    for (const e of this.recipe.entities) {
      if (!e.clearance || typeof e.clearance !== 'object') {
        e.clearance = { mode: 'inherit', clearanceMm: null, note: '' };
      }
      if (!Array.isArray(e.modelingDatums)) {
        e.modelingDatums = [];
      }
      if (e.kind === 'robot' && e.toolId && Array.isArray(e.toolOffsetMm) && e.toolOffsetMm.length === 3) {
        const rule = LEGACY_TOOL_OFFSETS[e.toolId];
        if (rule) {
          const matchesLegacy = rule.from.some(
            (v) => Math.abs(Number(e.toolOffsetMm[0]) - v[0]) < 1.5 &&
                   Math.abs(Number(e.toolOffsetMm[1]) - v[1]) < 1.5 &&
                   Math.abs(Number(e.toolOffsetMm[2]) - v[2]) < 1.5
          );
          if (matchesLegacy) e.toolOffsetMm = [...rule.to];
        }
      }
    }
    if (this.selectedEntityId && !this.recipe.entities.some((e) => e.id === this.selectedEntityId)) {
      this.selectedEntityId = null;
    }
    await this.rebuildAll();
    this.syncSelectionVisuals();
    if (this.pickPlaceSim) {
      this.pickPlaceSim.attachToRecipe(this.recipe);
    }
  }

  getEntity(id) {
    return this.recipe.entities.find((e) => e.id === id) || null;
  }

  _generateUniqueEntityId(kind, preferredId = null) {
    const existing = new Set((this.recipe?.entities || []).map((e) => e.id));
    const sanitize = (s) => String(s || '').replace(/[^A-Za-z0-9_-]/g, '_');
    if (preferredId) {
      const clean = sanitize(preferredId);
      if (clean && !existing.has(clean)) return clean;
    }
    const prefix = sanitize(kind || 'ent') || 'ent';
    let seq = (this.recipe?.entities?.length || 0) + 1;
    let candidate = `${prefix}_${Date.now().toString(36).slice(-5)}_${seq}`;
    while (existing.has(candidate)) {
      seq += 1;
      candidate = `${prefix}_${Date.now().toString(36).slice(-5)}_${seq}_${Math.random().toString(36).slice(2, 5)}`;
    }
    return candidate;
  }

  addEntity(entityDef) {
    const idx = this.recipe.entities.length + 1;
    const uniqueId = this._generateUniqueEntityId(entityDef.kind, entityDef.id || null);
    const ent = {
      id: uniqueId,
      kind: entityDef.kind,
      templateId: entityDef.templateId,
      name: entityDef.name || uniqueId,
      parentId: entityDef.parentId || null,
      mountSlot: entityDef.mountSlot || null,
      poseMmDeg: Array.isArray(entityDef.poseMmDeg) ? [...entityDef.poseMmDeg] : [0, 0, 0, 0, 0, 0],
      qDeg: entityDef.qDeg ? [...entityDef.qDeg] : (entityDef.kind === 'robot' ? getRobotSpec(entityDef.templateId).defaultQDeg.slice() : null),
      mountMode: entityDef.mountMode || (entityDef.kind === 'robot' ? 'upright' : null),
      toolId: entityDef.toolId || (entityDef.kind === 'robot' ? (entityDef.templateId === 'ier12_2000_hw' ? 'weld_arc' : 'vision_2d_fly') : null),
      toolParams: entityDef.toolParams ? { ...entityDef.toolParams } : {},
      toolOffsetMm: entityDef.toolOffsetMm ? [...entityDef.toolOffsetMm] : null,
      showPostureCell: entityDef.kind === 'robot' ? (entityDef.showPostureCell !== false) : null,
      controllerChannel: entityDef.controllerChannel || (entityDef.kind === 'robot' ? `ERC3_CH${idx}` : null),
      clearance: entityDef.clearance
        ? { ...entityDef.clearance }
        : { mode: 'inherit', clearanceMm: null, note: '' },
      modelingDatums: Array.isArray(entityDef.modelingDatums)
        ? JSON.parse(JSON.stringify(entityDef.modelingDatums))
        : [],
      params: entityDef.params ? { ...entityDef.params } : {},
    };
    this.recipe.entities.push(ent);
    return this.rebuildAll().then(() => {
      if (!entityDef.preserveExactPose && ent.kind !== 'constraint_frame') {
        this.findCollisionFreePose(ent.id, ent.poseMmDeg);
      }
      this.auditAllPenetrations();
      this.selectEntity(ent.id);
      return ent;
    });
  }

  removeEntity(entityId) {
    // Detach any children referencing this entity
    for (const e of this.recipe.entities) {
      if (e.parentId === entityId) {
        e.parentId = null;
        e.mountSlot = null;
      }
    }
    this.recipe.entities = this.recipe.entities.filter((e) => e.id !== entityId);
    if (this.selectedEntityId === entityId) {
      this.selectedEntityId = null;
    }
    return this.rebuildAll().then(() => this.syncSelectionVisuals());
  }

  /**
   * Deep-clones an entity with guaranteed unique ID, fresh point UIDs (for products),
   * clean reset of solved trajectory/plan telemetry, and a small offset so the clone is visible.
   */
  duplicateEntity(entityId) {
    const src = this.getEntity(entityId);
    if (!src) return Promise.resolve(null);
    const cloned = JSON.parse(JSON.stringify(src));
    const existingNames = new Set((this.recipe?.entities || []).map((e) => String(e.name || '')));
    const baseLabel = String(src.name || src.id).replace(/\s*\(副本(?:\s*\d+)?\)\s*$/, '').trim();
    let copyName = `${baseLabel} (副本)`;
    let copyNum = 2;
    while (existingNames.has(copyName)) {
      copyName = `${baseLabel} (副本 ${copyNum++})`;
    }

    cloned.id = this._generateUniqueEntityId(src.kind);
    cloned.name = copyName;

    // Detach single-slot carriage mount so cloned robot/product does not collide on top of same carriage
    if (cloned.mountSlot === 'carriage') {
      const srcRt = this.runtimeMap.get(src.id);
      if (srcRt) {
        this.rootGroup.updateMatrixWorld(true);
        const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
        const matW = new THREE.Matrix4().multiplyMatrices(invRoot, srcRt.root.matrixWorld);
        const pos = new THREE.Vector3();
        const quat = new THREE.Quaternion();
        matW.decompose(pos, quat, new THREE.Vector3());
        const eul = new THREE.Euler().setFromQuaternion(quat, 'XYZ');
        cloned.poseMmDeg = [
          Math.round(pos.x * 1000) + 180,
          Math.round(pos.y * 1000),
          Math.round(pos.z * 1000),
          Math.round((eul.x * 180) / Math.PI),
          Math.round((eul.y * 180) / Math.PI),
          Math.round((eul.z * 180) / Math.PI),
        ];
      }
      cloned.parentId = null;
      cloned.mountSlot = null;
    } else {
      const p = Array.isArray(cloned.poseMmDeg) ? [...cloned.poseMmDeg] : [0, 0, 0, 0, 0, 0];
      p[0] = (Number(p[0]) || 0) + 140;
      cloned.poseMmDeg = p;
    }

    if (cloned.kind === 'robot') {
      const robotCount = this.recipe.entities.filter((e) => e.kind === 'robot').length + 1;
      cloned.controllerChannel = `ERC3_CH${robotCount} (offline)`;
    }

    if (cloned.kind === 'product' && cloned.params) {
      cloned.params.workcellPlan = null;
      cloned.params.trajectoryLocalPts = [];
      cloned.params.trajectorySamples = [];
      if (Array.isArray(cloned.params.taskPoints)) {
        const randTag = Math.random().toString(36).slice(2, 6);
        cloned.params.taskPoints = cloned.params.taskPoints.map((pt, i) => ({
          ...pt,
          uid: (typeof crypto !== 'undefined' && typeof crypto.randomUUID === 'function')
            ? `pt_${crypto.randomUUID()}`
            : `pt_${Date.now().toString(36)}_${randTag}_${i}`,
          execSeq: 0,
          qDeg: null,
          railSM: 0,
          assignedRobotId: null,
          assignedRobotIdx: null,
          assignedRobotLabel: null,
          suggestedRobotId: null,
          suggestedRobotName: null,
          failureStage: 'none',
          collidingEntity: null,
          anomaly: false,
          reasons: [],
        }));
      }
      if (cloned.params.processSpec) {
        cloned.params.processSpec.lastStatusKind = 'pending';
        cloned.params.processSpec.lastStatusText = '已复制产品实体与点位（独立唯一 UID），请重新规划轨迹';
        cloned.params.processSpec.lastReceiptMeta = '';
      }
    }

    if (Array.isArray(cloned.modelingDatums)) {
      cloned.modelingDatums = cloned.modelingDatums.map((d, i) => ({
        ...d,
        id: `datum_${Date.now().toString(36)}_${i}_${Math.random().toString(36).slice(2, 5)}`,
      }));
    }

    this.recipe.entities.push(cloned);
    return this.rebuildAll().then(() => {
      if (cloned.kind !== 'constraint_frame') {
        this.findCollisionFreePose(cloned.id, cloned.poseMmDeg);
      }
      this.auditAllPenetrations();
      this.selectEntity(cloned.id);
      return cloned;
    });
  }

  async rebuildAll() {
    const token = ++this._lastBuildToken;

    // Detach gizmos before clearing layer
    if (this.constraintGizmo.group.parent) {
      this.constraintGizmo.group.parent.remove(this.constraintGizmo.group);
    }
    if (this.entityGizmo.group.parent) {
      this.entityGizmo.group.parent.remove(this.entityGizmo.group);
    }

    while (this.entitiesLayer.children.length) {
      const child = this.entitiesLayer.children[0];
      this.entitiesLayer.remove(child);
      this._disposeProceduralSubtree(child);
    }
    this.runtimeMap.clear();

    // Topological sort: parents before children
    const byId = new Map(this.recipe.entities.map((e) => [e.id, e]));
    const ordered = [];
    const visited = new Set();
    const visit = (ent, stack = new Set()) => {
      if (!ent || visited.has(ent.id)) return;
      if (stack.has(ent.id)) return; // guard cycle
      stack.add(ent.id);
      if (ent.parentId && byId.has(ent.parentId)) {
        visit(byId.get(ent.parentId), stack);
      }
      visited.add(ent.id);
      ordered.push(ent);
    };
    for (const ent of this.recipe.entities) visit(ent);

    // Preload fly_vision_tool GLB once if needed
    const flyGlb = await this.loadGlbCached('/api/library/robots/ier7_910_mi/fly_vision_tool.glb');
    if (token !== this._lastBuildToken) return;

    for (const ent of ordered) {
      const rt = await this._buildSingleEntityRuntime(ent, flyGlb);
      if (token !== this._lastBuildToken) return;
      this.runtimeMap.set(ent.id, rt);

      const parentRt = ent.parentId ? this.runtimeMap.get(ent.parentId) : null;
      let attachTarget = parentRt?.mountAnchor || parentRt?.root || this.entitiesLayer;
      if (parentRt && ent.mountSlot === 'stationary_base') {
        attachTarget = parentRt.root;
      } else if (parentRt?.envMeta?.stationAnchors?.length && typeof ent.mountSlot === 'string') {
        const m = /^station_(\d+)$/.exec(ent.mountSlot);
        if (m) {
          const idx = Math.min(parentRt.envMeta.stationAnchors.length - 1, Number(m[1]));
          if (parentRt.envMeta.stationAnchors[idx]) {
            attachTarget = parentRt.envMeta.stationAnchors[idx];
          }
        }
      }
      attachTarget.add(rt.root);
    }

    // Auto-seat any entity whose solid geometry sinks below floor (Z=0) or parent mount surface (z=0)
    this.rootGroup.updateMatrixWorld(true);
    for (const ent of ordered) {
      this._seatEntityOnSupportIfSunken(ent);
    }

    this.rootGroup.add(this.entityGizmo.group);
    this.auditAllPenetrations();
    this.syncSelectionVisuals();
    this.rebuildDatumMarkers();
  }

  async _buildSingleEntityRuntime(ent, flyGlb) {
    const root = new THREE.Group();
    root.name = `ent_${ent.id}`;
    this._applyPoseToObject(root, ent.poseMmDeg);

    const rt = {
      entity: ent,
      root,
      mountAnchor: null,
      jointGroups: [],
      toolMount: null,
      toolVfx: null,
      postureCell: null,
      postureMetrics: null,
      boundsMeta: null,
    };

    if (ent.kind === 'robot') {
      const spec = getRobotSpec(ent.templateId);
      const robotInner = new THREE.Group();
      root.add(robotInner);

      if (isTreeHumanoidSpec(spec)) {
        const baseGroup = new THREE.Group();
        baseGroup.name = 'robot_base_link_frame';
        baseGroup.position.z = spec.baseZ || 0.7066;
        robotInner.add(baseGroup);
        rt.baseGroup = baseGroup;
        rt.baseMountZ = spec.baseZ || 0.7066;

        const dof = getRobotDof(spec);
        rt.jointGroups = new Array(dof).fill(null);
        const linkMap = new Map();

        // Build exact kinematic-graph self-collision exemption pairs (graph distance <= 2 hops
        // in the branching link tree, so directly hinged joints & shared housings never false-alarm).
        const idxByLinkName = new Map(spec.links.map((cfg, idx) => [cfg.name, idx]));
        const adj = spec.links.map(() => new Set());
        spec.links.forEach((cfg, idx) => {
          if (cfg.parent && idxByLinkName.has(cfg.parent)) {
            const pIdx = idxByLinkName.get(cfg.parent);
            adj[idx].add(pIdx);
            adj[pIdx].add(idx);
          }
        });
        const exemptPairs = new Set();
        for (let i = 0; i < spec.links.length; i++) {
          for (const n1 of adj[i]) {
            const lo1 = i < n1 ? i : n1;
            const hi1 = i < n1 ? n1 : i;
            exemptPairs.add(`${lo1}:${hi1}`);
            for (const n2 of adj[n1]) {
              if (n2 === i) continue;
              const lo2 = i < n2 ? i : n2;
              const hi2 = i < n2 ? n2 : i;
              exemptPairs.add(`${lo2}:${hi2}`);
            }
          }
        }
        root.userData.selfCollisionExemptPairs = exemptPairs;

        for (const cfg of spec.links) {
          const parentObj = cfg.parent ? (linkMap.get(cfg.parent) || baseGroup) : baseGroup;
          const off = new THREE.Group();
          off.position.set(cfg.parentXyz[0], cfg.parentXyz[1], cfg.parentXyz[2]);
          if (Array.isArray(cfg.parentRpy)) {
            off.rotation.order = 'ZYX';
            off.rotation.set(cfg.parentRpy[0] || 0, cfg.parentRpy[1] || 0, cfg.parentRpy[2] || 0);
          }
          parentObj.add(off);
          const rot = new THREE.Group();
          rot.name = cfg.joint || cfg.name;
          off.add(rot);
          if (cfg.axis && cfg.sdkIndex !== null && cfg.sdkIndex !== undefined) {
            rt.jointGroups[cfg.sdkIndex] = { group: rot, axis: cfg.axis, name: cfg.joint };
          }
          linkMap.set(cfg.name, rot);
        }

        rt.toolMount = new THREE.Group();
        baseGroup.add(rt.toolMount);

        await Promise.all(
          spec.links.map(async (cfg, idx) => {
            const glb = await this.loadGlbCached(cfg.glb);
            if (!glb) return;
            const clone = glb.clone(true);
            clone.traverse((obj) => {
              if (obj.isMesh) {
                obj.userData.sceneEntityId = ent.id;
                obj.userData.selfCollisionGroup = idx;
                if (!obj.userData.partLabel) obj.userData.partLabel = cfg.name;
              }
            });
            const target = linkMap.get(cfg.name);
            if (target) target.add(clone);
          })
        );

        const initQ = Array.isArray(ent.qDeg) && ent.qDeg.length === dof ? ent.qDeg : spec.defaultQDeg.slice();
        ent.qDeg = initQ;
        this._applyRobotJoints(rt, initQ);
      } else {
        // Built-in robot base mount (floor_direct / pedestal_adjustable / integrated_cabinet / external_mounted)
        const rawBaseMount = ent.params?.baseMount || { mode: 'floor_direct', heightMm: 0, widthMm: 480, depthMm: 760 };
        const effectiveBaseMount = ent.parentId ? { ...rawBaseMount, mode: 'external_mounted' } : rawBaseMount;
        const baseMountBuilt = buildRobotBaseMount(effectiveBaseMount, spec);
        baseMountBuilt.group.traverse((obj) => {
          if (obj.isMesh) {
            obj.userData.sceneEntityId = ent.id;
            obj.userData.selfCollisionGroup = -1;
            if (!obj.userData.partLabel) obj.userData.partLabel = '底座机台';
          }
        });
        robotInner.add(baseMountBuilt.group);

        let parent = robotInner;
        const baseGroup = new THREE.Group();
        baseGroup.name = 'robot_base_link_frame';
        baseGroup.position.z = baseMountBuilt.mountZ || 0;
        robotInner.add(baseGroup);
        rt.baseGroup = baseGroup;
        rt.baseMountZ = baseMountBuilt.mountZ || 0;
        parent = baseGroup;

        for (let i = 1; i <= 6; i++) {
          const cfg = spec.links[i];
          const off = new THREE.Group();
          off.position.set(cfg.parentXyz[0], cfg.parentXyz[1], cfg.parentXyz[2]);
          parent.add(off);
          const rot = new THREE.Group();
          rot.name = cfg.joint;
          off.add(rot);
          rt.jointGroups.push({ group: rot, axis: cfg.axis });
          parent = rot;
        }

        rt.toolMount = new THREE.Group();
        parent.add(rt.toolMount);

        // Load robot link GLBs concurrently
        await Promise.all(
          spec.links.map(async (cfg, idx) => {
            const glb = await this.loadGlbCached(cfg.glb);
            if (!glb) return;
            const clone = glb.clone(true);
            clone.traverse((obj) => {
              if (obj.isMesh) {
                obj.userData.sceneEntityId = ent.id;
                obj.userData.selfCollisionGroup = idx;
                if (!obj.userData.partLabel) obj.userData.partLabel = cfg.name || cfg.joint || `link${idx}`;
              }
            });
            const target = idx === 0 ? baseGroup : rt.jointGroups[idx - 1].group;
            target.add(clone);
          })
        );

        // Attach configured end-effector tool (coaxially aligned to +X flange unless custom 90° 2D fly camera)
        if (ent.toolId) {
          const toolBuilt = buildToolAssembly(ent.toolId, ent.toolParams || {}, {
            flyGlbClone: ent.toolId === 'vision_2d_fly' ? flyGlb : null,
            alignToFlange: true,
          });
          toolBuilt.group.traverse((obj) => {
            if (obj.isMesh) {
              obj.userData.sceneEntityId = ent.id;
              obj.userData.selfCollisionGroup = 7;
              if (!obj.userData.partLabel && !obj.userData.isNonCollidableVisual && !obj.userData.isToolVfx) {
                obj.userData.partLabel = obj.name ? `末端:${obj.name}` : `末端工具(${ent.toolId})`;
              }
            }
          });
          rt.toolMount.add(toolBuilt.group);
          rt.toolVfx = toolBuilt;
          rt.toolMountOrientation = toolBuilt.mountOrientation || 'axial_flange';
        }

        // Attach PostureCell ("身前三尺") comfort zone envelope in base frame F_Bi
        rt.postureCell = new PostureCellVisual(spec);
        rt.postureCell.group.name = 'posture_cell_visual';
        rt.postureCell.group.userData.physicalRole = 'visual_effect';
        rt.postureCell.group.userData.isNonCollidableVisual = true;
        rt.postureCell.group.visible = ent.showPostureCell !== false;
        baseGroup.add(rt.postureCell.group);

        this._applyRobotJoints(rt, ent.qDeg || spec.defaultQDeg);
      }
    } else if (ent.kind === 'product') {
      const simProductId = typeof ent.params?.simProductId === 'string' ? ent.params.simProductId : '';
      const url = typeof ent.params?.glbUrl === 'string' ? ent.params.glbUrl : '';
      const allowedUrl = url.startsWith('/api/projects/') || url.startsWith('/api/library/');
      if (simProductId) {
        const proc = buildSimProductGroup(simProductId, { scale: Number(ent.params?.scale ?? 1.0) });
        proc.traverse((obj) => {
          if (obj.isMesh) {
            obj.castShadow = true;
            obj.receiveShadow = true;
            obj.userData.sceneEntityId = ent.id;
          }
        });
        root.add(proc);
      } else if (allowedUrl) {
        const glb = await this.loadGlbCached(url);
        if (glb) {
          const clone = glb.clone(true);
          clone.traverse((obj) => {
            if (obj.isMesh) {
              obj.castShadow = true;
              obj.receiveShadow = true;
              obj.userData.sceneEntityId = ent.id;
            }
          });
          root.add(clone);
        }
      } else {
        const box = new THREE.Mesh(
          new THREE.BoxGeometry(0.32, 0.24, 0.14),
          new THREE.MeshStandardMaterial({ color: 0x3b82f6, metalness: 0.45, roughness: 0.35 })
        );
        box.position.z = 0.07;
        box.userData.sceneEntityId = ent.id;
        root.add(box);
      }

      // Stage A: Attach live F_P -> F_W task waypoint & trajectory overlay directly to product root
      rt.taskOverlayGroup = new THREE.Group();
      rt.taskOverlayGroup.name = `task_overlay_${ent.id}`;
      rt.taskOverlayGroup.userData.physicalRole = 'visual_effect';
      rt.taskOverlayGroup.userData.isNonCollidableVisual = true;
      root.add(rt.taskOverlayGroup);
      if (Array.isArray(ent.params?.taskPoints) && ent.params.taskPoints.length) {
        this._populateProductTaskOverlayGroup(
          rt.taskOverlayGroup,
          ent.params.taskPoints,
          ent.params.trajectoryLocalPts || [],
          -1
        );
      }
    } else {
      const built = buildEnvironmentElement(ent.templateId, ent.params || {});
      built.group.traverse((obj) => {
        if (obj.isMesh) obj.userData.sceneEntityId = ent.id;
      });
      built.group.userData.boundsM = built.meta?.boundsM || null;
      root.add(built.group);
      rt.mountAnchor = built.mountAnchor;
      rt.boundsMeta = built.meta?.boundsM || null;
      rt.envMeta = built.meta || null;
      rt.envGroup = built.group;
    }

    return rt;
  }

  _applyPoseToObject(obj, poseMmDeg) {
    const p = poseMmDeg || [0, 0, 0, 0, 0, 0];
    obj.position.set((p[0] || 0) / 1000, (p[1] || 0) / 1000, (p[2] || 0) / 1000);
    obj.rotation.order = 'XYZ';
    obj.rotation.set((p[3] || 0) * DEG2RAD, (p[4] || 0) * DEG2RAD, (p[5] || 0) * DEG2RAD);
  }

  /**
   * Single Source of Truth for a robot's PHYSICAL hardware TCP offset in Link6 flange frame (meters).
   * Always represents the solid tool exit/tip (lens/ring-light face, spray nozzle mouth, weld wire/nozzle tip,
   * glue needle tip, ultrasonic horn face) — NEVER a virtual optical focal point or air spray landing spot.
   * Shared 1:1 by C++20 planner, PostureCell, and Three.js dense trajectory rendering.
   */
  resolveRobotPhysicalTcpOffsetM(ent, rt = null) {
    if (!ent) return [0, 0, 0];
    if (!ent.toolId) return [0, 0, 0];
    if (
      Array.isArray(ent.toolOffsetMm) &&
      ent.toolOffsetMm.length === 3 &&
      ent.toolOffsetMm.every((v) => Number.isFinite(Number(v)))
    ) {
      return [
        Number(ent.toolOffsetMm[0]) / 1000,
        Number(ent.toolOffsetMm[1]) / 1000,
        Number(ent.toolOffsetMm[2]) / 1000,
      ];
    }
    const runtime = rt || this.runtimeMap.get(ent.id);
    if (Array.isArray(runtime?.toolVfx?.tcpLocalM) && runtime.toolVfx.tcpLocalM.length === 3) {
      return [...runtime.toolVfx.tcpLocalM];
    }
    const spec = getRobotSpec(ent.templateId);
    return [...spec.tcpOffsetM];
  }

  _applyRobotJoints(rt, qDeg) {
    const spec = getRobotSpec(rt.entity.templateId);
    const dof = getRobotDof(spec);
    for (let i = 0; i < dof && i < rt.jointGroups.length; i++) {
      const entry = rt.jointGroups[i];
      if (!entry) continue;
      const { group, axis } = entry;
      const rad = Number(qDeg[i] || 0) * DEG2RAD;
      group.rotation.set(axis[0] * rad, axis[1] * rad, axis[2] * rad);
    }
    if (isTreeHumanoidSpec(spec)) {
      rt.postureMetrics = null;
      return;
    }
    const tcpOffM = this.resolveRobotPhysicalTcpOffsetM(rt.entity, rt);
    rt.postureMetrics = evaluatePostureCellLocal(spec, qDeg, tcpOffM);
    if (rt.postureCell) {
      rt.postureCell.group.visible = rt.entity.showPostureCell !== false;
      rt.postureCell.updateFromMetrics(rt.postureMetrics);
    }
  }

  /**
   * Returns effective [minDeg, maxDeg] per axis for a robot entity (6-axis or 23-DoF humanoid),
   * intersecting hardware datasheet bounds with user-configured jointConstraints.
   */
  getEffectiveRobotJointLimits(entityOrId) {
    const ent = typeof entityOrId === 'string' ? this.getEntity(entityOrId) : entityOrId;
    const spec = getRobotSpec(ent?.templateId || 'ier7_910_mi');
    const jointMeta = getRobotJointMeta(spec);
    const jc = ent?.jointConstraints || null;
    const limits = [];
    for (let i = 0; i < jointMeta.length; i++) {
      const [hwLo, hwHi] = jointMeta[i].limitDeg;
      const cfgLo = Array.isArray(jc?.minDeg) && Number.isFinite(Number(jc.minDeg[i])) ? Number(jc.minDeg[i]) : hwLo;
      const cfgHi = Array.isArray(jc?.maxDeg) && Number.isFinite(Number(jc.maxDeg[i])) ? Number(jc.maxDeg[i]) : hwHi;
      const lo = Math.max(hwLo, Math.min(hwHi - 2, cfgLo));
      const hi = Math.min(hwHi, Math.max(lo + 2, cfgHi));
      limits.push([lo, hi]);
    }
    return limits;
  }

  /** Fast live update for robot joints without rebuilding meshes (60fps), guarded against physical penetration. */
  setRobotJoints(entityId, qDeg, { enforceNoPenetration = true } = {}) {
    const ent = this.getEntity(entityId);
    const rt = this.runtimeMap.get(entityId);
    if (!ent || !rt || ent.kind !== 'robot') return null;
    const spec = getRobotSpec(ent.templateId);
    const dof = getRobotDof(spec);

    const prevQ = Array.isArray(ent.qDeg) && ent.qDeg.length === dof ? [...ent.qDeg] : spec.defaultQDeg.slice();
    const effLimits = this.getEffectiveRobotJointLimits(ent);
    const targetQ = qDeg.map((v, i) => {
      const [lo, hi] = effLimits[i] || [-360, 360];
      const clamped = Math.max(lo, Math.min(hi, Number(v) || 0));
      return Math.round(clamped * 1000) / 1000;
    });

    if (!enforceNoPenetration || isTreeHumanoidSpec(spec)) {
      ent.qDeg = targetQ;
      this._applyRobotJoints(rt, ent.qDeg);
      return rt.postureMetrics;
    }

    const movingIds = this._getSubtreeEntityIds(entityId);
    const floorExempt = this._getFloorExemptEntityIds();
    const baseObbMap = this._collectAllEntityOBBs();
    const prevCheck = testMovingSetPenetration(movingIds, baseObbMap, floorExempt, CONTACT_EPS_M);

    this._applyRobotJoints(rt, targetQ);
    const targetObbMap = this._updateSubsetOBBs(baseObbMap, movingIds);
    const targetCheck = testMovingSetPenetration(movingIds, targetObbMap, floorExempt, CONTACT_EPS_M);

    if (targetCheck.penetrated) {
      if (prevCheck.penetrated && targetCheck.maxDepthM < prevCheck.maxDepthM - 1e-4) {
        // Allow escaping from an already-penetrating state
        ent.qDeg = targetQ;
        this.lastPenetrationBlock = null;
        this.auditAllPenetrations();
        return rt.postureMetrics;
      }

      let finalQ = prevQ;
      if (!prevCheck.penetrated) {
        let lo = 0;
        let hi = 1;
        for (let iter = 0; iter < 10; iter++) {
          const mid = (lo + hi) * 0.5;
          const midQ = prevQ.map((v, k) => v + (targetQ[k] - v) * mid);
          this._applyRobotJoints(rt, midQ);
          const midMap = this._updateSubsetOBBs(baseObbMap, movingIds);
          const midCheck = testMovingSetPenetration(movingIds, midMap, floorExempt, CONTACT_EPS_M, { checkSelfCollision: false });
          if (midCheck.penetrated) hi = mid;
          else lo = mid;
        }
        finalQ = prevQ.map((v, k) => Math.round((v + (targetQ[k] - v) * lo) * 1000) / 1000);
      }

      ent.qDeg = finalQ;
      this._applyRobotJoints(rt, ent.qDeg);
      this._recordPenetrationBlock(entityId, targetCheck.deepest);
      this.auditAllPenetrations();
      return rt.postureMetrics;
    }

    ent.qDeg = targetQ;
    this.lastPenetrationBlock = null;
    this.auditAllPenetrations();
    return rt.postureMetrics;
  }

  /** Fast live pose update without rebuilding meshes, with smart zero-penetration clamping & rider coupling. */
  setEntityPose(entityId, poseMmDeg, { enforceNoPenetration = true } = {}) {
    const ent = this.getEntity(entityId);
    const rt = this.runtimeMap.get(entityId);
    if (!ent || !rt) return { ok: false, clamped: false, poseMmDeg: null };

    const prevPose = Array.isArray(ent.poseMmDeg) ? [...ent.poseMmDeg] : [0, 0, 0, 0, 0, 0];
    const targetPose = poseMmDeg.map((v) => Math.round(Number(v) * 1000) / 1000);

    // Identify unmounted products physically resting on this carrier (e.g., conveyor/workbench)
    // so moving/lifting the carrier smoothly moves/lifts its resting products without phantom collisions.
    const riderEntries = (!ent.parentId && (ent.kind === 'environment' || ent.kind === 'external_axis'))
      ? this._findUnmountedRidersOnSurface(entityId).map((rEnt) => ({
          ent: rEnt,
          rt: this.runtimeMap.get(rEnt.id),
          prevPose: Array.isArray(rEnt.poseMmDeg) ? [...rEnt.poseMmDeg] : [0, 0, 0, 0, 0, 0],
        })).filter((x) => Boolean(x.rt))
      : [];

    const applyCarrierAndRiders = (candPose) => {
      this._applyPoseToObject(rt.root, candPose);
      if (!riderEntries.length) return;
      const dx = (candPose[0] || 0) - (prevPose[0] || 0);
      const dy = (candPose[1] || 0) - (prevPose[1] || 0);
      const dz = (candPose[2] || 0) - (prevPose[2] || 0);
      for (const r of riderEntries) {
        const rp = [
          Math.round((r.prevPose[0] + dx) * 1000) / 1000,
          Math.round((r.prevPose[1] + dy) * 1000) / 1000,
          Math.round((r.prevPose[2] + dz) * 1000) / 1000,
          r.prevPose[3],
          r.prevPose[4],
          r.prevPose[5],
        ];
        r.candPose = rp;
        this._applyPoseToObject(r.rt.root, rp);
      }
    };

    const commitRiders = () => {
      for (const r of riderEntries) {
        if (r.candPose) r.ent.poseMmDeg = [...r.candPose];
      }
    };

    if (!enforceNoPenetration) {
      ent.poseMmDeg = targetPose;
      applyCarrierAndRiders(targetPose);
      commitRiders();
      this.syncSelectionVisuals();
      return { ok: true, clamped: false, poseMmDeg: [...ent.poseMmDeg] };
    }

    const movingIds = this._getSubtreeEntityIds(entityId);
    for (const r of riderEntries) {
      for (const rid of this._getSubtreeEntityIds(r.ent.id)) movingIds.add(rid);
    }
    const floorExempt = this._getFloorExemptEntityIds();
    const baseObbMap = this._collectAllEntityOBBs();
    const prevCheck = testMovingSetPenetration(movingIds, baseObbMap, floorExempt, CONTACT_EPS_M, { checkSelfCollision: false });

    applyCarrierAndRiders(targetPose);
    const targetObbMap = this._updateSubsetOBBs(baseObbMap, movingIds);
    const targetCheck = testMovingSetPenetration(movingIds, targetObbMap, floorExempt, CONTACT_EPS_M, { checkSelfCollision: false });

    if (targetCheck.penetrated) {
      // Smart Escape / Non-Worsening Rule when ALREADY in a penetrating state:
      // Never deadlock all 6 DOF! Allow orthogonal adjustments as long as we do NOT introduce
      // any new blocker pair and do NOT worsen penetration depth (or sink deeper below floor).
      let allowNonWorseningEscape = false;
      if (prevCheck.penetrated) {
        const prevPairSet = new Set(prevCheck.hits.map((h) => `${h.idA}|${h.idB}`));
        const hasNewBlocker = targetCheck.hits.some((h) => !prevPairSet.has(`${h.idA}|${h.idB}`));
        const prevFloorDepth = prevCheck.hits
          .filter((h) => h.idB === '__floor__')
          .reduce((m, h) => Math.max(m, h.depth), 0);
        const nextFloorDepth = targetCheck.hits
          .filter((h) => h.idB === '__floor__')
          .reduce((m, h) => Math.max(m, h.depth), 0);
        const floorWorsened = nextFloorDepth > prevFloorDepth + 0.0005;
        if (!hasNewBlocker && !floorWorsened && targetCheck.maxDepthM <= prevCheck.maxDepthM + 0.0005) {
          allowNonWorseningEscape = true;
        } else if (targetCheck.maxDepthM < prevCheck.maxDepthM - 1e-4 && !floorWorsened) {
          allowNonWorseningEscape = true;
        }
      }

      if (allowNonWorseningEscape) {
        ent.poseMmDeg = targetPose;
        commitRiders();
        this.lastPenetrationBlock = null;
        this.auditAllPenetrations();
        this.syncSelectionVisuals();
        return { ok: true, clamped: false, poseMmDeg: [...ent.poseMmDeg] };
      }

      let finalPose = prevPose;
      if (!prevCheck.penetrated) {
        // Binary-search exact contact point along prevPose -> targetPose (< 0.1 mm precision)
        let lo = 0;
        let hi = 1;
        for (let iter = 0; iter < 10; iter++) {
          const mid = (lo + hi) * 0.5;
          const midPose = prevPose.map((v, k) => v + (targetPose[k] - v) * mid);
          applyCarrierAndRiders(midPose);
          const midMap = this._updateSubsetOBBs(baseObbMap, movingIds);
          const midCheck = testMovingSetPenetration(movingIds, midMap, floorExempt, CONTACT_EPS_M, { checkSelfCollision: false });
          if (midCheck.penetrated) hi = mid;
          else lo = mid;
        }
        finalPose = prevPose.map((v, k) => Math.round((v + (targetPose[k] - v) * lo) * 1000) / 1000);
      }

      ent.poseMmDeg = finalPose;
      applyCarrierAndRiders(ent.poseMmDeg);
      commitRiders();
      const block = this._recordPenetrationBlock(entityId, targetCheck.deepest);
      this.auditAllPenetrations();
      this.syncSelectionVisuals();
      return { ok: false, clamped: true, poseMmDeg: [...ent.poseMmDeg], block };
    }

    ent.poseMmDeg = targetPose;
    commitRiders();
    this.lastPenetrationBlock = null;
    this.auditAllPenetrations();
    this.syncSelectionVisuals();
    return { ok: true, clamped: false, poseMmDeg: [...ent.poseMmDeg] };
  }

  /* ==================== Unified Physical Anti-Penetration Engine ==================== */

  _getSubtreeEntityIds(entityId) {
    const ids = new Set([entityId]);
    let grew = true;
    while (grew) {
      grew = false;
      for (const e of this.recipe.entities) {
        if (e.parentId && ids.has(e.parentId) && !ids.has(e.id)) {
          ids.add(e.id);
          grew = true;
        }
      }
    }
    return ids;
  }

  _getFloorExemptEntityIds() {
    const exempt = new Set();
    for (const [id, rt] of this.runtimeMap.entries()) {
      if (rt?.envMeta?.floorEmbedded) exempt.add(id);
    }
    return exempt;
  }

  _collectAllEntityOBBs() {
    this.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
    const map = new Map();
    for (const [id, rt] of this.runtimeMap.entries()) {
      map.set(id, collectEntityOBBsInFW(rt, invRoot));
    }
    return map;
  }

  _updateSubsetOBBs(baseObbMap, subsetIds) {
    this.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
    const next = new Map(baseObbMap);
    for (const id of subsetIds) {
      const rt = this.runtimeMap.get(id);
      if (rt) next.set(id, collectEntityOBBsInFW(rt, invRoot));
    }
    return next;
  }

  _recordPenetrationBlock(entityId, deepestHit) {
    const isSelf = Boolean(deepestHit?.selfCollision || (deepestHit?.idA && deepestHit.idA === deepestHit.idB));
    const blockerId = isSelf ? '__self__' : (deepestHit?.idB || '__unknown__');
    const blockerName = isSelf
      ? (deepestHit?.partB ? `本体自碰撞[${deepestHit.partB}]` : '机器人本体自碰撞')
      : (blockerId === '__floor__'
          ? '地面 (Z = 0 mm)'
          : (this.getEntity(blockerId)?.name || blockerId));
    const baseActor = this.getEntity(entityId)?.name || entityId;
    const actorName = isSelf && deepestHit?.partA ? `${baseActor}[${deepestHit.partA}]` : baseActor;
    const block = {
      entityId,
      actorName,
      blockerId,
      blockerName,
      selfCollision: isSelf,
      depthMm: deepestHit ? Math.round(deepestHit.depth * 10000) / 10 : 0,
      clamped: true,
      ts: Date.now(),
    };
    this.lastPenetrationBlock = block;
    if (this.callbacks.onPenetrationBlocked) {
      this.callbacks.onPenetrationBlocked(block);
    }
    return block;
  }

  _seatEntityOnSupportIfSunken(ent) {
    const rt = this.runtimeMap.get(ent.id);
    if (!rt) return 0;
    if (rt.envMeta?.floorEmbedded) return 0;
    // Skip inverted overhead-mounted robots whose arm intentionally hangs below carriage (-Z)
    const parentEnt = ent.parentId ? this.getEntity(ent.parentId) : null;
    if (parentEnt?.templateId === 'env_linear_rail' && String(parentEnt.params?.mountStyle || 'floor') === 'overhead') {
      return 0;
    }
    const attachTarget = rt.root.parent || this.entitiesLayer;
    attachTarget.updateMatrixWorld(true);
    const liftMm = computeSupportLiftMm(rt, attachTarget.matrixWorld);
    if (liftMm > 0.1) {
      ent.poseMmDeg = Array.isArray(ent.poseMmDeg) ? [...ent.poseMmDeg] : [0, 0, 0, 0, 0, 0];
      ent.poseMmDeg[2] = Math.round(((ent.poseMmDeg[2] || 0) + liftMm) * 1000) / 1000;
      this._applyPoseToObject(rt.root, ent.poseMmDeg);
      this.rootGroup.updateMatrixWorld(true);
    }
    return liftMm;
  }

  /** Snaps an entity flush onto its support surface (floor or parent mountAnchor, 0.0 mm gap). */
  snapEntityToSupport(entityId) {
    const ent = this.getEntity(entityId);
    const rt = this.runtimeMap.get(entityId);
    if (!ent || !rt) return { ok: false, deltaZMm: 0 };
    this.rootGroup.updateMatrixWorld(true);
    const attachTarget = rt.root.parent || this.entitiesLayer;
    const deltaZMm = computeSnapToSupportDeltaZMm(rt, attachTarget.matrixWorld);
    if (Math.abs(deltaZMm) < 0.05) return { ok: true, deltaZMm: 0 };
    const nextPose = [...(ent.poseMmDeg || [0, 0, 0, 0, 0, 0])];
    nextPose[2] = Math.round(((nextPose[2] || 0) + deltaZMm) * 1000) / 1000;
    const res = this.setEntityPose(entityId, nextPose, { enforceNoPenetration: true });
    return { ...res, deltaZMm };
  }

  /** Finds a collision-free XY placement (and flush Z seating) for a newly added entity. */
  findCollisionFreePose(entityId, initialPoseMmDeg) {
    const ent = this.getEntity(entityId);
    const rt = this.runtimeMap.get(entityId);
    if (!ent || !rt) return initialPoseMmDeg;

    this._seatEntityOnSupportIfSunken(ent);
    const movingIds = this._getSubtreeEntityIds(entityId);
    const floorExempt = this._getFloorExemptEntityIds();
    const basePose = [...ent.poseMmDeg];

    let obbMap = this._collectAllEntityOBBs();
    if (!testMovingSetPenetration(movingIds, obbMap, floorExempt, CONTACT_EPS_M, { checkSelfCollision: false }).penetrated) {
      return ent.poseMmDeg;
    }

    // If mounted on a parent (e.g., product on conveyor/table), try lifting slightly if side-guard collided
    if (ent.parentId) {
      const check = testMovingSetPenetration(movingIds, obbMap, floorExempt, CONTACT_EPS_M, { checkSelfCollision: false });
      if (check.deepest?.mtv) {
        const tryLift = [...basePose];
        tryLift[2] = Math.round((tryLift[2] + Math.max(10, check.deepest.depth * 1000 + 2)) * 10) / 10;
        this._applyPoseToObject(rt.root, tryLift);
        const liftedMap = this._updateSubsetOBBs(obbMap, movingIds);
        if (!testMovingSetPenetration(movingIds, liftedMap, floorExempt, CONTACT_EPS_M, { checkSelfCollision: false }).penetrated) {
          ent.poseMmDeg = tryLift;
          return ent.poseMmDeg;
        }
      }
      this._applyPoseToObject(rt.root, basePose);
      return ent.poseMmDeg;
    }

    // World-mounted entity: spiral outward in XY (step 250 mm, up to 3.5 m radius)
    const stepMm = 250;
    for (let ring = 1; ring <= 14; ring++) {
      const r = ring * stepMm;
      const samples = ring * 8;
      for (let s = 0; s < samples; s++) {
        const ang = (s / samples) * Math.PI * 2;
        const cand = [...basePose];
        cand[0] = Math.round(basePose[0] + Math.cos(ang) * r);
        cand[1] = Math.round(basePose[1] + Math.sin(ang) * r);
        this._applyPoseToObject(rt.root, cand);
        const testMap = this._updateSubsetOBBs(obbMap, movingIds);
        if (!testMovingSetPenetration(movingIds, testMap, floorExempt, CONTACT_EPS_M, { checkSelfCollision: false }).penetrated) {
          ent.poseMmDeg = cand;
          return ent.poseMmDeg;
        }
      }
    }
    this._applyPoseToObject(rt.root, basePose);
    return ent.poseMmDeg;
  }

  _formatPenetrationHit(h) {
    if (!h) return null;
    const isSelf = Boolean(h.selfCollision || (h.idA && h.idA === h.idB));
    const baseNameA = this.getEntity(h.idA)?.name || h.idA;
    const baseNameB = isSelf
      ? '本体自碰撞'
      : (h.idB === '__floor__' ? '地面 (Z = 0)' : (this.getEntity(h.idB)?.name || h.idB));
    const labelA = h.partA ? `${baseNameA}[${h.partA}]` : baseNameA;
    const labelB = h.partB ? `${baseNameB}[${h.partB}]` : baseNameB;
    const depthMm = Number.isFinite(h.depthMm)
      ? h.depthMm
      : Math.round((Number(h.depth || 0) * 1000) * 10) / 10;
    return {
      ...h,
      selfCollision: isSelf,
      nameA: baseNameA,
      nameB: baseNameB,
      labelA,
      labelB,
      depthMm,
    };
  }

  /**
   * Builds a lightweight static-entity OBB cache for continuous UOS playback / lookahead
   * so every-frame Dual-BVH hard zero-penetration checks only update moving robots (<0.4ms/frame).
   */
  captureStaticObbCache(movingEntityIds = []) {
    const movingSet = new Set(movingEntityIds || []);
    this.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
    const staticObbMap = new Map();
    for (const [id, rt] of this.runtimeMap.entries()) {
      if (movingSet.has(id)) continue;
      staticObbMap.set(id, collectEntityOBBsInFW(rt, invRoot));
    }
    return {
      movingSet,
      invRoot,
      staticObbMap,
      floorExempt: this._getFloorExemptEntityIds(),
      entityCount: this.runtimeMap.size,
    };
  }

  _applyMotionPoseBundle(poseBundle) {
    for (const item of poseBundle) {
      const ent = this.getEntity(item.robotEntityId);
      const rt = this.runtimeMap.get(item.robotEntityId);
      if (ent && rt && Array.isArray(item.qDeg)) {
        this._applyRobotJoints(rt, item.qDeg);
      }
      if (item.railEntityId && Number.isFinite(item.railSM)) {
        const railRt = this.runtimeMap.get(item.railEntityId);
        if (railRt?.mountAnchor) {
          railRt.mountAnchor.position.x = item.railSM;
        }
      }
    }
    this.rootGroup.updateMatrixWorld(true);
  }

  _buildMovingObbMap(poseBundle, cache) {
    const map = new Map(cache.staticObbMap);
    const movingIds = new Set();
    for (const item of poseBundle) {
      const rRt = this.runtimeMap.get(item.robotEntityId);
      if (rRt) {
        movingIds.add(item.robotEntityId);
        map.set(item.robotEntityId, collectEntityOBBsInFW(rRt, cache.invRoot));
      }
      if (item.railEntityId) {
        const railRt = this.runtimeMap.get(item.railEntityId);
        if (railRt) {
          movingIds.add(item.railEntityId);
          map.set(item.railEntityId, collectEntityOBBsInFW(railRt, cache.invRoot));
        }
      }
    }
    return { map, movingIds };
  }

  /**
   * Atomic zero-penetration multi-robot commit for continuous playback & timeline scrubbing.
   * NEVER commits a colliding pose to the 3D scene: if targetPoses would penetrate any solid
   * mesh or floor (> 0.5 mm), binary-searches back along [prevPoses -> targetPoses] to lock
   * strictly outside the 0.0 mm surface boundary and returns the prevented impact details.
   */
  commitRobotsMotionGuarded(prevPoses, targetPoses, cache = null) {
    const movingList = [];
    for (const item of targetPoses || []) {
      movingList.push(item.robotEntityId);
      if (item.railEntityId) movingList.push(item.railEntityId);
    }
    const activeCache =
      cache && cache.entityCount === this.runtimeMap.size
        ? cache
        : this.captureStaticObbCache(movingList);

    const commitEntities = (poses) => {
      this._applyMotionPoseBundle(poses);
      for (const item of poses) {
        const ent = this.getEntity(item.robotEntityId);
        if (ent && Array.isArray(item.qDeg)) {
          ent.qDeg = item.qDeg.map((v) => Math.round((Number(v) || 0) * 1000) / 1000);
        }
        if (item.railEntityId && Number.isFinite(item.railSM)) {
          const railEnt = this.getEntity(item.railEntityId);
          if (railEnt?.params) {
            railEnt.params.sMm = Math.round(item.railSM * 1000 * 10) / 10;
          }
        }
      }
    };

    // 1. Test candidate target poses via exact Dual-BVH BEFORE committing
    this._applyMotionPoseBundle(targetPoses);
    const { map: targetMap, movingIds } = this._buildMovingObbMap(targetPoses, activeCache);
    const targetCheck = testMovingSetPenetration(movingIds, targetMap, activeCache.floorExempt, CONTACT_EPS_M);

    if (!targetCheck.penetrated) {
      commitEntities(targetPoses);
      return { ok: true, blocked: false, hit: null, safePoses: targetPoses, cache: activeCache };
    }

    // 2. Check previous poses to distinguish fresh impact vs escaping a pre-existing penetration
    this._applyMotionPoseBundle(prevPoses);
    const { map: prevMap } = this._buildMovingObbMap(prevPoses, activeCache);
    const prevCheck = testMovingSetPenetration(movingIds, prevMap, activeCache.floorExempt, CONTACT_EPS_M);

    if (prevCheck.penetrated && targetCheck.maxDepthM < prevCheck.maxDepthM - 1e-4) {
      commitEntities(targetPoses);
      return { ok: true, blocked: false, hit: null, safePoses: targetPoses, cache: activeCache };
    }

    // 3. Hard zero-penetration boundary lock: binary-search exact contact-free pose along prev -> target
    let safePoses = prevPoses.map((p) => ({
      ...p,
      qDeg: p.qDeg.slice(),
    }));
    if (!prevCheck.penetrated) {
      let lo = 0;
      let hi = 1;
      for (let iter = 0; iter < 8; iter++) {
        const mid = (lo + hi) * 0.5;
        const midPoses = prevPoses.map((p, idx) => {
          const t = targetPoses[idx] || p;
          return {
            robotEntityId: p.robotEntityId,
            railEntityId: p.railEntityId,
            qDeg: p.qDeg.map((v, j) => v + ((t.qDeg[j] ?? v) - v) * mid),
            railSM: Number(p.railSM || 0) + (Number(t.railSM || 0) - Number(p.railSM || 0)) * mid,
          };
        });
        this._applyMotionPoseBundle(midPoses);
        const { map: midMap } = this._buildMovingObbMap(midPoses, activeCache);
        const midCheck = testMovingSetPenetration(movingIds, midMap, activeCache.floorExempt, CONTACT_EPS_M);
        if (midCheck.penetrated) hi = mid;
        else lo = mid;
      }
      safePoses = prevPoses.map((p, idx) => {
        const t = targetPoses[idx] || p;
        return {
          robotEntityId: p.robotEntityId,
          railEntityId: p.railEntityId,
          qDeg: p.qDeg.map((v, j) => v + ((t.qDeg[j] ?? v) - v) * lo),
          railSM: Number(p.railSM || 0) + (Number(t.railSM || 0) - Number(p.railSM || 0)) * lo,
        };
      });
    }

    commitEntities(safePoses);
    const hit = this._formatPenetrationHit(targetCheck.deepest);
    const actorId = hit?.idA && movingIds.has(hit.idA) ? hit.idA : (targetPoses[0]?.robotEntityId || '');
    this._recordPenetrationBlock(actorId, targetCheck.deepest);
    this.auditAllPenetrations();
    // Keep the exact prevented impact point highlighted in penetrationLayer even though depth is now 0.0 mm
    if (hit?.contactPoint) {
      this._syncPenetrationAlertVisuals(targetMap, [hit]);
    }
    return { ok: false, blocked: true, hit, safePoses, cache: activeCache };
  }

  /**
   * Zero-flicker synchronous lookahead Dual-BVH probe for advance collision pre-warning.
   * Restores the exact current poses unconditionally before returning.
   */
  probeRobotsMotionFuture(currentPoses, futurePoses, cache = null) {
    const movingList = [];
    for (const item of futurePoses || []) {
      movingList.push(item.robotEntityId);
      if (item.railEntityId) movingList.push(item.railEntityId);
    }
    const activeCache =
      cache && cache.entityCount === this.runtimeMap.size
        ? cache
        : this.captureStaticObbCache(movingList);
    try {
      this._applyMotionPoseBundle(futurePoses);
      const { map: futMap, movingIds } = this._buildMovingObbMap(futurePoses, activeCache);
      const check = testMovingSetPenetration(movingIds, futMap, activeCache.floorExempt, CONTACT_EPS_M);
      if (check.penetrated) {
        return { willCollide: true, hit: this._formatPenetrationHit(check.deepest), cache: activeCache };
      }
      return { willCollide: false, hit: null, cache: activeCache };
    } finally {
      this._applyMotionPoseBundle(currentPoses);
    }
  }

  /** Converts a world-frame (F_W) point in meters into a product entity's local frame (F_P). */
  worldPointToProductLocal(productEntityId, worldPtM) {
    const rt = this.runtimeMap.get(productEntityId);
    if (!rt || !rt.root || !worldPtM) return null;
    this.rootGroup.updateMatrixWorld(true);
    const invProd = new THREE.Matrix4().copy(rt.root.matrixWorld).invert();
    const v = Array.isArray(worldPtM)
      ? new THREE.Vector3(worldPtM[0], worldPtM[1], worldPtM[2])
      : new THREE.Vector3(worldPtM.x, worldPtM.y, worldPtM.z);
    // worldPtM is in rootGroup (F_W) frame -> transform to Three.js world then to product local
    v.applyMatrix4(this.rootGroup.matrixWorld).applyMatrix4(invProd);
    return [
      Math.round(v.x * 100000) / 100000,
      Math.round(v.y * 100000) / 100000,
      Math.round(v.z * 100000) / 100000,
    ];
  }

  /** Returns the primary YanShi01 / tree-humanoid robot entity in the current project, if any. */
  getPrimaryYanShi01Entity() {
    const ents = this.recipe?.entities || [];
    return ents.find((e) => e.kind === 'robot' && isTreeHumanoidSpec(getRobotSpec(e.templateId))) || null;
  }

  /** Toggles live MuJoCo physics mode (clears static AABB red boxes since MuJoCo enforces real rigid-body contacts). */
  setLiveHumanoidPhysicsActive(active) {
    this.liveHumanoidPhysicsActive = Boolean(active);
    if (this.liveHumanoidPhysicsActive) {
      this.lastPenetrationBlock = null;
      this.lastPenetrationAudit = { ok: true, count: 0, maxDepthMm: 0, hits: [] };
      this._syncPenetrationAlertVisuals(new Map(), []);
    }
  }

  /** Drives a project YanShi01 entity's floating pelvis + 23 joints directly from live 60 Hz MuJoCo telemetry. */
  applyYanShi01PhysicsState(entityId, st) {
    const ent = this.getEntity(entityId);
    const rt = this.runtimeMap.get(entityId);
    if (!ent || !rt || !st) return null;
    const spec = getRobotSpec(ent.templateId);
    if (!isTreeHumanoidSpec(spec)) return null;

    if (rt.baseGroup && Array.isArray(st.base_pos) && st.base_pos.length === 3) {
      rt.baseGroup.position.set(
        Number(st.base_pos[0] || 0),
        Number(st.base_pos[1] || 0),
        Number(st.base_pos[2] || 0)
      );
    }
    if (rt.baseGroup && Array.isArray(st.base_quat_wxyz) && st.base_quat_wxyz.length === 4) {
      const [w, x, y, z] = st.base_quat_wxyz;
      rt.baseGroup.quaternion.set(Number(x || 0), Number(y || 0), Number(z || 0), Number(w ?? 1));
    }
    if (Array.isArray(st.q_deg) && st.q_deg.length === getRobotDof(spec)) {
      ent.qDeg = st.q_deg.map((v) => Math.round(Number(v || 0) * 1000) / 1000);
      this._applyRobotJoints(rt, ent.qDeg);
    }

    const ox = Number(ent.poseMmDeg?.[0] || 0) / 1000;
    const oy = Number(ent.poseMmDeg?.[1] || 0) / 1000;
    const oz = Number(ent.poseMmDeg?.[2] || 0) / 1000;
    const bp = Array.isArray(st.base_pos) ? st.base_pos : [0, 0, spec.baseZ || 0.7066];
    return {
      worldOffsetM: [ox, oy, oz],
      worldBasePosM: [ox + Number(bp[0] || 0), oy + Number(bp[1] || 0), oz + Number(bp[2] || 0)],
    };
  }

  /** Restores a project YanShi01 entity back to static standing origin pose. */
  resetYanShi01PhysicsPose(entityId) {
    const ent = this.getEntity(entityId);
    const rt = this.runtimeMap.get(entityId);
    if (!ent || !rt) return;
    const spec = getRobotSpec(ent.templateId);
    if (!isTreeHumanoidSpec(spec)) return;
    if (rt.baseGroup) {
      rt.baseGroup.position.set(0, 0, spec.baseZ || 0.7066);
      rt.baseGroup.quaternion.identity();
    }
    ent.qDeg = spec.defaultQDeg.slice();
    this._applyRobotJoints(rt, ent.qDeg);
  }

  /** Full-scene physical penetration audit across all entities and floor, updating red alert visuals. */
  auditAllPenetrations() {
    if (this.liveHumanoidPhysicsActive && this.getPrimaryYanShi01Entity()) {
      this.lastPenetrationAudit = { ok: true, count: 0, maxDepthMm: 0, hits: [] };
      this._syncPenetrationAlertVisuals(new Map(), []);
      return this.lastPenetrationAudit;
    }
    const obbMap = this._collectAllEntityOBBs();
    const floorExempt = this._getFloorExemptEntityIds();
    const raw = auditFullScenePenetrations(obbMap, floorExempt, CONTACT_EPS_M);
    const hits = raw.hits.map((h) => this._formatPenetrationHit(h));
    this.lastPenetrationAudit = {
      ok: hits.length === 0,
      count: hits.length,
      maxDepthMm: raw.maxDepthMm,
      hits,
    };
    this._syncPenetrationAlertVisuals(obbMap, hits);
    return this.lastPenetrationAudit;
  }

  _syncPenetrationAlertVisuals(obbMap, hits) {
    while (this.penetrationLayer.children.length) {
      const c = this.penetrationLayer.children[0];
      this.penetrationLayer.remove(c);
      c.traverse?.((node) => {
        if (node.geometry) node.geometry.dispose();
        if (node.material) node.material.dispose();
      });
    }
    if (!hits.length) return;
    const badIds = new Set();
    for (const h of hits) {
      if (h.idA && h.idA !== '__floor__') badIds.add(h.idA);
      if (h.idB && h.idB !== '__floor__') badIds.add(h.idB);

      // Pinpoint exact 3D mesh-mesh collision contact point in F_W
      if (h.contactPoint) {
        const marker = new THREE.Mesh(
          new THREE.SphereGeometry(0.014, 16, 12),
          new THREE.MeshBasicMaterial({
            color: 0xff2244,
            transparent: true,
            opacity: 0.92,
            depthTest: false,
          })
        );
        marker.position.copy(h.contactPoint);
        marker.renderOrder = 30;
        marker.userData.physicalRole = 'visual_effect';
        marker.userData.isNonCollidableVisual = true;
        this.penetrationLayer.add(marker);

        const halo = new THREE.Mesh(
          new THREE.SphereGeometry(0.032, 16, 12),
          new THREE.MeshBasicMaterial({
            color: 0xff4466,
            wireframe: true,
            transparent: true,
            opacity: 0.65,
            depthTest: false,
          })
        );
        halo.position.copy(h.contactPoint);
        halo.renderOrder = 29;
        halo.userData.physicalRole = 'visual_effect';
        halo.userData.isNonCollidableVisual = true;
        this.penetrationLayer.add(halo);
      }
    }
    for (const id of badIds) {
      const col = obbMap.get(id);
      if (!col || col.empty) continue;
      const box = new THREE.Box3(col.aabbMin.clone(), col.aabbMax.clone());
      const helper = new THREE.Box3Helper(box, 0xef4444);
      helper.userData.physicalRole = 'visual_effect';
      helper.userData.isNonCollidableVisual = true;
      this.penetrationLayer.add(helper);
    }
  }

  /** Iteratively resolves all detected penetrations across the entire scene along MTV / support normal. */
  resolveAllPenetrations(maxIters = 20) {
    let resolvedSteps = 0;
    const invRoot = new THREE.Matrix4();

    for (let iter = 0; iter < maxIters; iter++) {
      const audit = this.auditAllPenetrations();
      if (audit.ok) break;
      // Rigid-body pose shifts cannot resolve articulated intra-robot joint self-collision
      const hit = audit.hits.find((h) => !(h.selfCollision || h.idA === h.idB));
      if (!hit) break;

      if (hit.idB === '__floor__') {
        const entA = this.getEntity(hit.idA);
        const rtA = this.runtimeMap.get(hit.idA);
        if (!entA || !rtA) break;
        const lifted = this._seatEntityOnSupportIfSunken(entA);
        if (lifted <= 0.05) {
          entA.poseMmDeg[2] = Math.round(((entA.poseMmDeg[2] || 0) + hit.depth * 1000 + 1) * 10) / 10;
          this._applyPoseToObject(rtA.root, entA.poseMmDeg);
        }
        resolvedSteps++;
        continue;
      }

      const entA = this.getEntity(hit.idA);
      const entB = this.getEntity(hit.idB);
      if (!entA || !entB) break;

      // Prefer moving the child if parent-child, or non-constraint_frame entity
      let moveEnt = entA;
      let mtvFW = hit.mtv.clone(); // pushes A away from B
      if (entB.parentId === entA.id) {
        moveEnt = entB;
        mtvFW.negate();
      } else if (entA.kind === 'constraint_frame' && entB.kind !== 'constraint_frame') {
        moveEnt = entB;
        mtvFW.negate();
      }

      const rtMove = this.runtimeMap.get(moveEnt.id);
      if (!rtMove) break;
      const attachTarget = rtMove.root.parent || this.entitiesLayer;
      this.rootGroup.updateMatrixWorld(true);
      invRoot.copy(this.rootGroup.matrixWorld).invert();

      // Convert MTV from F_W into attachTarget local vector
      const matRootToParent = new THREE.Matrix4()
        .copy(attachTarget.matrixWorld)
        .invert()
        .multiply(this.rootGroup.matrixWorld);
      const rotOnly = new THREE.Matrix3().setFromMatrix4(matRootToParent);
      const deltaLocalM = mtvFW.clone().applyMatrix3(rotOnly);
      const padM = 0.002; // 2 mm clean separation margin
      const len = deltaLocalM.length();
      if (len < 1e-6) break;
      deltaLocalM.multiplyScalar((len + padM) / len);

      // Keep floor-mounted entities from being pushed underground
      if (!moveEnt.parentId && (moveEnt.poseMmDeg[2] || 0) + deltaLocalM.z * 1000 < 0) {
        deltaLocalM.z = Math.max(0, -(moveEnt.poseMmDeg[2] || 0) / 1000);
      }

      moveEnt.poseMmDeg[0] = Math.round(((moveEnt.poseMmDeg[0] || 0) + deltaLocalM.x * 1000) * 10) / 10;
      moveEnt.poseMmDeg[1] = Math.round(((moveEnt.poseMmDeg[1] || 0) + deltaLocalM.y * 1000) * 10) / 10;
      moveEnt.poseMmDeg[2] = Math.round(((moveEnt.poseMmDeg[2] || 0) + deltaLocalM.z * 1000) * 10) / 10;
      this._applyPoseToObject(rtMove.root, moveEnt.poseMmDeg);
      resolvedSteps++;
    }

    const finalAudit = this.auditAllPenetrations();
    this.syncSelectionVisuals();
    return { resolvedSteps, audit: finalAudit };
  }

  /** Returns the world-frame support surface Z (meters) for a carrier entity (conveyor/workbench/positioner). */
  _getCarrierSupportSurfaceZInFW(carrierId) {
    const rt = this.runtimeMap.get(carrierId);
    if (!rt) return null;
    this.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
    if (rt.mountAnchor) {
      const p = new THREE.Vector3();
      rt.mountAnchor.getWorldPosition(p);
      p.applyMatrix4(invRoot);
      return p.z;
    }
    const col = collectEntityOBBsInFW(rt, invRoot);
    return (!col.empty && Number.isFinite(col.aabbMax.z)) ? col.aabbMax.z : null;
  }

  /**
   * Finds top-level (`parentId == null`) products physically resting on or overlapping the top surface
   * of `carrierId` (e.g., a robot dog sitting on a conveyor belt without explicit parentId binding).
   */
  _findUnmountedRidersOnSurface(carrierId) {
    const carrierRt = this.runtimeMap.get(carrierId);
    if (!carrierRt) return [];
    this.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
    const colC = collectEntityOBBsInFW(carrierRt, invRoot);
    if (colC.empty) return [];
    const surfZ = this._getCarrierSupportSurfaceZInFW(carrierId) ?? colC.aabbMax.z;
    const riders = [];

    for (const other of this.recipe.entities) {
      if (other.id === carrierId || other.parentId) continue;
      if (other.kind !== 'product') continue;
      const rtO = this.runtimeMap.get(other.id);
      if (!rtO) continue;
      const colO = collectEntityOBBsInFW(rtO, invRoot);
      if (colO.empty) continue;

      const cx = (colO.aabbMin.x + colO.aabbMax.x) * 0.5;
      const cy = (colO.aabbMin.y + colO.aabbMax.y) * 0.5;
      const inXY =
        cx >= colC.aabbMin.x - 0.08 &&
        cx <= colC.aabbMax.x + 0.08 &&
        cy >= colC.aabbMin.y - 0.08 &&
        cy <= colC.aabbMax.y + 0.08;
      if (!inXY) continue;

      // Resting on top (within ±85 mm of belt surface) OR currently sunken inside the carrier volume
      const nearTop = Math.abs(colO.aabbMin.z - surfZ) <= 0.085;
      const sunkenInside = colO.aabbMin.z < surfZ + 0.02 && colO.aabbMax.z > colC.aabbMin.z - 0.02;
      if (nearTop || sunkenInside) {
        riders.push(other);
      }
    }
    return riders;
  }

  /** Mounts a product cleanly onto a carrier's mountAnchor (zero gap, zero penetration). */
  async attachProductToCarrier(productId, carrierId) {
    const prod = this.getEntity(productId);
    const carrier = this.getEntity(carrierId);
    if (!prod || !carrier) return false;
    prod.parentId = carrier.id;
    prod.poseMmDeg = [0, 0, 0, 0, 0, Number(prod.poseMmDeg?.[5] || 0)];
    await this.rebuildAll();
    this.snapEntityToSupport(prod.id);
    this.auditAllPenetrations();
    return true;
  }

  /** Updates parametric properties and rebuilds affected subtrees, keeping resting products lifted flush on carriers. */
  async updateEntityParams(entityId, patchParams) {
    const ent = this.getEntity(entityId);
    if (!ent) return;
    const isCarrier = ent.kind === 'environment' || ent.kind === 'external_axis';
    const oldSurfZ = isCarrier ? this._getCarrierSupportSurfaceZInFW(entityId) : null;
    const unmountedRiders = isCarrier ? this._findUnmountedRidersOnSurface(entityId) : [];

    ent.params = { ...(ent.params || {}), ...patchParams };
    await this.rebuildAll();

    // Support-carrier coupling: lift/lower unmounted products resting on this conveyor/table
    // so raising a conveyor NEVER plunges into the product!
    if (isCarrier && unmountedRiders.length > 0 && oldSurfZ !== null) {
      const newSurfZ = this._getCarrierSupportSurfaceZInFW(entityId);
      if (newSurfZ !== null) {
        const deltaZMm = (newSurfZ - oldSurfZ) * 1000;
        const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
        for (const rEnt of unmountedRiders) {
          const rRt = this.runtimeMap.get(rEnt.id);
          if (!rRt) continue;
          rEnt.poseMmDeg = Array.isArray(rEnt.poseMmDeg) ? [...rEnt.poseMmDeg] : [0, 0, 0, 0, 0, 0];
          rEnt.poseMmDeg[2] = Math.round(((rEnt.poseMmDeg[2] || 0) + deltaZMm) * 10) / 10;
          this._applyPoseToObject(rRt.root, rEnt.poseMmDeg);
          this.rootGroup.updateMatrixWorld(true);
          // Ensure rider bottom sits flush >= newSurfZ (zero sink into raised belt)
          const colR = collectEntityOBBsInFW(rRt, invRoot);
          if (!colR.empty && colR.aabbMin.z < newSurfZ - 0.0002) {
            const extraLiftMm = Math.ceil((newSurfZ - colR.aabbMin.z) * 10000) / 10;
            rEnt.poseMmDeg[2] = Math.round(((rEnt.poseMmDeg[2] || 0) + extraLiftMm) * 10) / 10;
            this._applyPoseToObject(rRt.root, rEnt.poseMmDeg);
          }
        }
        this.rootGroup.updateMatrixWorld(true);
        this.auditAllPenetrations();
        this.syncSelectionVisuals();
      }
    }
  }

  selectEntity(entityId, { silent = false } = {}) {
    this.selectedEntityId = entityId || null;
    this.syncSelectionVisuals();
    this.rebuildDatumMarkers();
    if (!silent && this.callbacks.onSelectionChanged) {
      this.callbacks.onSelectionChanged(this.getEntity(this.selectedEntityId));
    }
  }

  syncSelectionVisuals() {
    if (this.constraintGizmo.group.parent) {
      this.constraintGizmo.group.parent.remove(this.constraintGizmo.group);
    }
    this.constraintGizmo.group.visible = false;
    this.entityGizmo.group.visible = false;

    const ent = this.getEntity(this.selectedEntityId);
    const rt = this.selectedEntityId ? this.runtimeMap.get(this.selectedEntityId) : null;
    if (!ent || !rt) return;

    this.rootGroup.updateMatrixWorld(true);

    if (ent.kind === 'constraint_frame') {
      rt.root.add(this.constraintGizmo.group);
      this.constraintGizmo.syncToParams(ent.params || {});
      this.constraintGizmo.group.visible = true;
    } else {
      // Attach 3D XYZ translation gizmo aligned with parent/F_W translation axes
      // so dragging +/-X/Y/Z always matches poseMmDeg[0..2] 1:1 even when entity is rotated 180 deg!
      const posWorld = new THREE.Vector3();
      rt.root.getWorldPosition(posWorld);
      const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
      posWorld.applyMatrix4(invRoot);
      this.entityGizmo.group.position.copy(posWorld);

      const parentRt = ent.parentId ? this.runtimeMap.get(ent.parentId) : null;
      const parentObj = parentRt?.mountAnchor || parentRt?.root || null;
      if (parentObj) {
        const rootQuat = new THREE.Quaternion();
        const parentQuat = new THREE.Quaternion();
        this.rootGroup.getWorldQuaternion(rootQuat);
        parentObj.getWorldQuaternion(parentQuat);
        this.entityGizmo.group.quaternion.copy(rootQuat.invert().multiply(parentQuat));
      } else {
        this.entityGizmo.group.quaternion.identity();
      }
      this.entityGizmo.group.visible = true;
    }
  }

  /** Measures dimensional error (mm) for the selected constraint frame (Hard Gate ①). */
  getSelectedConstraintFrameSyncCheck() {
    const ent = this.getEntity(this.selectedEntityId);
    const rt = this.selectedEntityId ? this.runtimeMap.get(this.selectedEntityId) : null;
    if (!ent || !rt || ent.kind !== 'constraint_frame') return null;
    return measureConstraintFrameErrorMm(rt.envGroup, ent.params);
  }

  /** Evaluates whether any robot TCP violates any constraint frame's interior bounds. */
  checkConstraintViolations() {
    this.rootGroup.updateMatrixWorld(true);
    const frames = this.recipe.entities.filter((e) => e.kind === 'constraint_frame');
    const robots = this.recipe.entities.filter((e) => e.kind === 'robot');
    const violations = [];
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();

    for (const r of robots) {
      const rRt = this.runtimeMap.get(r.id);
      if (!rRt || !rRt.postureMetrics) continue;
      const tcpLocal = new THREE.Vector3(...rRt.postureMetrics.tcpLocalM);
      const tcpWorldThree = tcpLocal.clone().applyMatrix4(rRt.root.matrixWorld);
      const tcpFW = tcpWorldThree.applyMatrix4(invRoot);

      for (const f of frames) {
        const fRt = this.runtimeMap.get(f.id);
        if (!fRt) continue;
        const invFrame = new THREE.Matrix4().copy(fRt.root.matrixWorld).invert();
        const tcpInFrame = tcpLocal.clone().applyMatrix4(rRt.root.matrixWorld).applyMatrix4(invFrame);
        const L = Number(f.params?.lengthMm ?? 2400) / 1000;
        const W = Number(f.params?.widthMm ?? 1800) / 1000;
        const H = Number(f.params?.heightMm ?? 2200) / 1000;
        const zBase = Number(f.params?.groundClearanceMm ?? 0) / 1000;
        if (
          Math.abs(tcpInFrame.x) > L * 0.5 ||
          Math.abs(tcpInFrame.y) > W * 0.5 ||
          tcpInFrame.z < zBase ||
          tcpInFrame.z > zBase + H
        ) {
          violations.push({
            robotId: r.id,
            robotName: r.name,
            frameId: f.id,
            frameName: f.name,
            tcpFwMm: [Math.round(tcpFW.x * 1000), Math.round(tcpFW.y * 1000), Math.round(tcpFW.z * 1000)],
          });
        }
      }
    }
    return violations;
  }

  /** Captures all robots + external axes into a new timeline keyframe. */
  captureKeyframe(label) {
    const states = {};
    for (const ent of this.recipe.entities) {
      if (ent.kind === 'robot') {
        states[ent.id] = { qDeg: [...(ent.qDeg || [0, 0, 0, 0, 0, 0])] };
      } else if (ent.kind === 'external_axis') {
        const st = {};
        if (ent.params?.sMm !== undefined) st.sMm = Number(ent.params.sMm);
        if (ent.params?.theta1Deg !== undefined) st.theta1Deg = Number(ent.params.theta1Deg);
        if (ent.params?.theta2Deg !== undefined) st.theta2Deg = Number(ent.params.theta2Deg);
        states[ent.id] = st;
      }
    }
    const lastT = this.recipe.keyframes.length
      ? this.recipe.keyframes[this.recipe.keyframes.length - 1].timeSec
      : -2.0;
    const kf = {
      id: `kf_${this.recipe.keyframes.length}`,
      label: label || `T${this.recipe.keyframes.length} · 协同关键帧`,
      timeSec: Math.round((lastT + 2.0) * 100) / 100,
      states,
    };
    this.recipe.keyframes.push(kf);
    return kf;
  }

  /** Applies interpolated keyframe state at timeSec (clamped by default; loop=true for playback). */
  applyTimelineAt(timeSec, loop = false) {
    const kfs = this.recipe.keyframes;
    if (!kfs || !kfs.length) return;
    if (kfs.length === 1) {
      this._applyKeyframeSnapshot(kfs[0].states);
      return;
    }
    const maxT = Math.max(0.01, kfs[kfs.length - 1].timeSec);
    const tClamped = loop
      ? (((timeSec % maxT) + maxT) % maxT)
      : Math.max(0, Math.min(maxT, timeSec));

    let a = kfs[0];
    let b = kfs[kfs.length - 1];
    for (let i = 0; i < kfs.length - 1; i++) {
      if (tClamped >= kfs[i].timeSec && tClamped <= kfs[i + 1].timeSec) {
        a = kfs[i];
        b = kfs[i + 1];
        break;
      }
    }
    const span = Math.max(1e-6, b.timeSec - a.timeSec);
    const u = Math.max(0, Math.min(1, (tClamped - a.timeSec) / span));

    const blended = {};
    for (const ent of this.recipe.entities) {
      const sa = a.states?.[ent.id];
      const sb = b.states?.[ent.id];
      if (!sa && !sb) continue;
      if (ent.kind === 'robot') {
        const qa = sa?.qDeg || ent.qDeg || [0, 0, 0, 0, 0, 0];
        const qb = sb?.qDeg || qa;
        blended[ent.id] = { qDeg: qa.map((v, k) => v + (qb[k] - v) * u) };
      } else if (ent.kind === 'external_axis') {
        const out = {};
        for (const key of ['sMm', 'theta1Deg', 'theta2Deg']) {
          if (sa?.[key] !== undefined || sb?.[key] !== undefined) {
            const va = Number(sa?.[key] ?? ent.params?.[key] ?? 0);
            const vb = Number(sb?.[key] ?? va);
            out[key] = va + (vb - va) * u;
          }
        }
        blended[ent.id] = out;
      }
    }
    this._applyKeyframeSnapshot(blended);
  }

  _applyKeyframeSnapshot(states) {
    for (const [id, st] of Object.entries(states || {})) {
      const ent = this.getEntity(id);
      const rt = this.runtimeMap.get(id);
      if (!ent || !rt) continue;
      if (ent.kind === 'robot' && Array.isArray(st.qDeg)) {
        ent.qDeg = st.qDeg.map((v) => Math.round(v * 1000) / 1000);
        this._applyRobotJoints(rt, ent.qDeg);
      } else if (ent.kind === 'external_axis') {
        if (st.sMm !== undefined && rt.mountAnchor && ent.templateId === 'env_linear_rail') {
          const halfStrokeMm = Math.max(500, Number(ent.params?.strokeMm ?? 2600) * 0.5);
          const clampedS = Math.max(-halfStrokeMm, Math.min(halfStrokeMm, Number(st.sMm)));
          ent.params.sMm = Math.round(clampedS * 1000) / 1000;
          rt.mountAnchor.position.x = ent.params.sMm / 1000;
        }
        if (st.theta1Deg !== undefined && rt.mountAnchor) {
          ent.params.theta1Deg = Math.round(st.theta1Deg * 1000) / 1000;
          if (ent.templateId === 'env_positioner_1ax') {
            rt.mountAnchor.rotation.x = ent.params.theta1Deg * DEG2RAD;
          } else if (ent.templateId === 'env_positioner_2ax' && rt.mountAnchor.parent) {
            rt.mountAnchor.parent.rotation.y = ent.params.theta1Deg * DEG2RAD;
          } else if (ent.templateId === 'env_rotary_table') {
            rt.mountAnchor.rotation.z = ent.params.theta1Deg * DEG2RAD;
          }
        }
        if (st.theta2Deg !== undefined && rt.mountAnchor && ent.templateId === 'env_positioner_2ax') {
          ent.params.theta2Deg = Math.round(st.theta2Deg * 1000) / 1000;
          rt.mountAnchor.rotation.z = ent.params.theta2Deg * DEG2RAD;
        }
      }
    }
    this.syncSelectionVisuals();
  }

  /** Captures exact world-space coordinates, orientations & joint/axis states of all entities for zero-drift verification. */
  captureWorldStateSnapshot() {
    this.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
    const rootQuatInv = new THREE.Quaternion();
    this.rootGroup.getWorldQuaternion(rootQuatInv);
    rootQuatInv.invert();
    const out = {};
    for (const ent of this.recipe.entities) {
      const rt = this.runtimeMap.get(ent.id);
      if (!rt) continue;
      const wp = new THREE.Vector3();
      const wq = new THREE.Quaternion();
      rt.root.getWorldPosition(wp);
      rt.root.getWorldQuaternion(wq);
      wp.applyMatrix4(invRoot);
      wq.premultiply(rootQuatInv);
      const snap = {
        worldMm: [
          Math.round(wp.x * 1e6) / 1e3,
          Math.round(wp.y * 1e6) / 1e3,
          Math.round(wp.z * 1e6) / 1e3,
        ],
        worldQuat: [wq.x, wq.y, wq.z, wq.w],
      };
      if (ent.kind === 'robot') {
        snap.qDeg = [...(ent.qDeg || [0, 0, 0, 0, 0, 0])];
        if (rt.postureMetrics) {
          const baseObj = rt.baseGroup || rt.root;
          const tcpW = new THREE.Vector3(...rt.postureMetrics.tcpLocalM)
            .applyMatrix4(baseObj.matrixWorld)
            .applyMatrix4(invRoot);
          snap.tcpWorldMm = [
            Math.round(tcpW.x * 1e6) / 1e3,
            Math.round(tcpW.y * 1e6) / 1e3,
            Math.round(tcpW.z * 1e6) / 1e3,
          ];
        }
      }
      if (ent.kind === 'external_axis') {
        snap.sMm = ent.params?.sMm ?? null;
        snap.theta1Deg = ent.params?.theta1Deg ?? null;
        snap.theta2Deg = ent.params?.theta2Deg ?? null;
      }
      if (ent.kind === 'constraint_frame') {
        snap.dimsMm = [ent.params?.lengthMm, ent.params?.widthMm, ent.params?.heightMm];
      }
      out[ent.id] = snap;
    }
    return out;
  }

  /** Computes max positional/orientation/joint/axis/dimension drift between two world snapshots. */
  static compareWorldSnapshots(snapA, snapB) {
    const keysA = Object.keys(snapA || {});
    const keysB = Object.keys(snapB || {});
    if (keysA.length !== keysB.length) {
      return { matched: false, maxPosDriftMm: 9999, maxJointDriftDeg: 9999 };
    }
    let maxPosDriftMm = 0;
    let maxJointDriftDeg = 0;
    for (const id of keysA) {
      const a = snapA[id];
      const b = snapB?.[id];
      if (!b) return { matched: false, maxPosDriftMm: 9999, maxJointDriftDeg: 9999 };
      for (let k = 0; k < 3; k++) {
        maxPosDriftMm = Math.max(maxPosDriftMm, Math.abs((a.worldMm[k] || 0) - (b.worldMm[k] || 0)));
        if (a.tcpWorldMm && b.tcpWorldMm) {
          maxPosDriftMm = Math.max(maxPosDriftMm, Math.abs((a.tcpWorldMm[k] || 0) - (b.tcpWorldMm[k] || 0)));
        }
        if (a.dimsMm && b.dimsMm) {
          maxPosDriftMm = Math.max(maxPosDriftMm, Math.abs((a.dimsMm[k] || 0) - (b.dimsMm[k] || 0)));
        }
      }
      if (a.worldQuat && b.worldQuat) {
        const dot = Math.min(
          1,
          Math.abs(
            a.worldQuat[0] * b.worldQuat[0] +
            a.worldQuat[1] * b.worldQuat[1] +
            a.worldQuat[2] * b.worldQuat[2] +
            a.worldQuat[3] * b.worldQuat[3]
          )
        );
        const angleDeg = (2 * Math.acos(dot)) * (180 / Math.PI);
        maxJointDriftDeg = Math.max(maxJointDriftDeg, angleDeg);
      }
      if (a.qDeg && b.qDeg) {
        for (let k = 0; k < 6; k++) {
          maxJointDriftDeg = Math.max(maxJointDriftDeg, Math.abs((a.qDeg[k] || 0) - (b.qDeg[k] || 0)));
        }
      }
      if (a.sMm !== null && a.sMm !== undefined && b.sMm !== null && b.sMm !== undefined) {
        maxPosDriftMm = Math.max(maxPosDriftMm, Math.abs(a.sMm - b.sMm));
      }
      for (const ak of ['theta1Deg', 'theta2Deg']) {
        if (a[ak] !== null && a[ak] !== undefined && b[ak] !== null && b[ak] !== undefined) {
          maxJointDriftDeg = Math.max(maxJointDriftDeg, Math.abs(a[ak] - b[ak]));
        }
      }
    }
    return {
      matched: true,
      maxPosDriftMm: Math.round(maxPosDriftMm * 10000) / 10000,
      maxJointDriftDeg: Math.round(maxJointDriftDeg * 10000) / 10000,
    };
  }

  /**
   * Computes exact F_W world-frame robot base pose (position in m + XYZ Euler deg)
   * and optional 7th-axis rail vector directly from the Three.js scene graph,
   * avoiding non-commutative Euler addition bugs on rotated/overhead/inverted mounts!
   */
  getRobotWorldFkInputs(entityId) {
    const ent = this.getEntity(entityId);
    const rt = this.runtimeMap.get(entityId);
    if (!ent || !rt || ent.kind !== 'robot') return null;

    this.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
    const baseObj = rt.baseGroup || rt.root;
    const matFW = new THREE.Matrix4().multiplyMatrices(invRoot, baseObj.matrixWorld);
    const pos = new THREE.Vector3();
    const quat = new THREE.Quaternion();
    const scl = new THREE.Vector3();
    matFW.decompose(pos, quat, scl);
    const euler = new THREE.Euler().setFromQuaternion(quat, 'XYZ');
    const baseEulerXyzDeg = [
      euler.x * (180 / Math.PI),
      euler.y * (180 / Math.PI),
      euler.z * (180 / Math.PI),
    ];

    let basePosWorldM = [pos.x, pos.y, pos.z];
    let railAxisWorld = [0, 0, 0];
    let railSM = 0;

    if (ent.parentId) {
      const parentEnt = this.getEntity(ent.parentId);
      const parentRt = this.runtimeMap.get(ent.parentId);
      if (parentEnt && parentRt && parentEnt.templateId === 'env_linear_rail') {
        // Extract exact world +X travel axis of the rail in F_W and back-compute s=0 anchor
        const pMatFW = new THREE.Matrix4().multiplyMatrices(invRoot, parentRt.root.matrixWorld);
        const railXAxis = new THREE.Vector3(1, 0, 0).transformDirection(pMatFW).normalize();
        const halfStrokeMm = Math.max(500, Number(parentEnt.params?.strokeMm ?? 2600) * 0.5);
        const clampedSMm = Math.max(-halfStrokeMm, Math.min(halfStrokeMm, Number(parentEnt.params?.sMm || 0)));
        railSM = clampedSMm / 1000;
        railAxisWorld = [railXAxis.x, railXAxis.y, railXAxis.z];
        basePosWorldM = [
          pos.x - railAxisWorld[0] * railSM,
          pos.y - railAxisWorld[1] * railSM,
          pos.z - railAxisWorld[2] * railSM,
        ];
      }
    }

    return { basePosWorldM, baseEulerXyzDeg, railAxisWorld, railSM };
  }

  /* ==================== Stage A: Product Task Overlay & Frame Mapping (F_P <-> F_W) ==================== */

  static ROBOT_ASSIGN_PALETTE = [0x38bdf8, 0xf59e0b, 0xa78bfa, 0xec4899, 0x14b8a6, 0xfb7185];

  updateProductTaskOverlay(entityId, points = [], trajectoryLocalPts = [], selectedIndex = -1, opts = {}) {
    const rt = this.runtimeMap.get(entityId);
    if (!rt || !rt.taskOverlayGroup) return;
    while (rt.taskOverlayGroup.children.length) {
      const ch = rt.taskOverlayGroup.children[0];
      rt.taskOverlayGroup.remove(ch);
      this._disposeProceduralSubtree(ch);
    }
    this._populateProductTaskOverlayGroup(rt.taskOverlayGroup, points, trajectoryLocalPts, selectedIndex, opts);
  }

  _populateProductTaskOverlayGroup(group, points = [], trajectoryLocalPts = [], selectedIndex = -1, opts = {}) {
    if (!Array.isArray(points) || !points.length) return;
    const count = Math.min(points.length, 2000);
    const dummy = new THREE.Object3D();
    const colorByRobot = Boolean(opts?.colorByRobot);
    const checkedSet = opts?.checkedIndices instanceof Set ? opts.checkedIndices : null;
    const robotIds = Array.isArray(opts?.robotIds)
      ? opts.robotIds
      : this.recipe.entities.filter((e) => e.kind === 'robot').map((e) => e.id);

    const COLOR_PASS_GREEN = 0x22c55e;
    const COLOR_PASS_EMISSIVE = 0x15803d;
    const COLOR_WARN_RED = 0xef4444;
    const COLOR_WARN_EMISSIVE = 0xb91c1c;
    const COLOR_SKIP_GRAY = 0x64748b;
    const COLOR_CHECKED_YELLOW = 0xfde047;

    const resolvePointHex = (p) => {
      if (p.anomaly) return COLOR_WARN_RED;
      if (p.assignMode === 'skip') return COLOR_SKIP_GRAY;
      if (!colorByRobot) return COLOR_PASS_GREEN;
      const effId = p.preferredRobotId || p.assignedRobotId || null;
      if (!effId) return COLOR_PASS_GREEN;
      const ri = robotIds.indexOf(effId);
      return ri >= 0
        ? ProjectSceneEngine.ROBOT_ASSIGN_PALETTE[ri % ProjectSceneEngine.ROBOT_ASSIGN_PALETTE.length]
        : COLOR_PASS_GREEN;
    };

    const sphereGeo = new THREE.SphereGeometry(0.0032, 12, 10);
    const normMat = new THREE.MeshStandardMaterial({
      color: colorByRobot ? 0xffffff : COLOR_PASS_GREEN,
      emissive: colorByRobot ? 0x1e293b : COLOR_PASS_EMISSIVE,
      emissiveIntensity: colorByRobot ? 0.35 : 0.45,
      transparent: true,
      opacity: colorByRobot ? 0.90 : 0.78,
      depthWrite: false,
    });
    const skipMat = new THREE.MeshStandardMaterial({
      color: COLOR_SKIP_GRAY,
      emissive: 0x334155,
      emissiveIntensity: 0.2,
      transparent: true,
      opacity: 0.55,
      depthWrite: false,
    });
    const anomMat = new THREE.MeshStandardMaterial({
      color: COLOR_WARN_RED,
      emissive: COLOR_WARN_EMISSIVE,
      emissiveIntensity: 1.05,
    });
    const pinGeo = new THREE.SphereGeometry(0.0016, 8, 8);
    const greenPinMat = new THREE.MeshBasicMaterial({ color: colorByRobot ? 0xffffff : COLOR_PASS_GREEN });
    const redPinMat = new THREE.MeshBasicMaterial({ color: COLOR_WARN_RED });
    const filterMode = opts?.filterMode || 'all';

    const normList = [];
    const normIndices = [];
    const normColors = [];
    const skipList = [];
    const skipIndices = [];
    const anomList = [];
    const anomIndices = [];
    const checkedCoords = [];
    const greenStemCoords = [];
    const greenStemColors = [];
    const redStemCoords = [];
    const greenPinCoords = [];
    const greenPinIndices = [];
    const greenPinColors = [];
    const redPinCoords = [];
    const redPinIndices = [];
    const tmpCol = new THREE.Color();

    for (let i = 0; i < count; i++) {
      const p = points[i];
      const lp = p.localPos;
      const ln = p.localNormal || [0, 0, 1];
      const aim = Array.isArray(p.customAimOutLocal) && p.customAimOutLocal.length === 3
        ? p.customAimOutLocal
        : ln;
      if (!Array.isArray(lp)) continue;
      const isAnom = Boolean(p.anomaly);
      const isSkip = p.assignMode === 'skip';
      if (filterMode === 'valid' && (isAnom || isSkip) && i !== selectedIndex) continue;
      if (filterMode === 'invalid' && !isAnom && i !== selectedIndex) continue;
      if (filterMode === 'skip' && !isSkip && i !== selectedIndex) continue;
      const isChecked = Boolean(checkedSet && checkedSet.has(i));
      const dM = (Number(p.standoffMm) || 0) / 1000;
      const tcp = [lp[0] + aim[0] * dM, lp[1] + aim[1] * dM, lp[2] + aim[2] * dM];
      const hex = resolvePointHex(p);

      if (isChecked) {
        checkedCoords.push(tcp);
      }

      if (isAnom) {
        redPinCoords.push(lp);
        redPinIndices.push(i);
        redStemCoords.push(lp[0], lp[1], lp[2], tcp[0], tcp[1], tcp[2]);
      } else {
        greenPinCoords.push(lp);
        greenPinIndices.push(i);
        greenPinColors.push(hex);
        greenStemCoords.push(lp[0], lp[1], lp[2], tcp[0], tcp[1], tcp[2]);
        tmpCol.setHex(hex);
        greenStemColors.push(tmpCol.r, tmpCol.g, tmpCol.b, tmpCol.r, tmpCol.g, tmpCol.b);
      }

      if (i === selectedIndex) {
        const selMesh = new THREE.Mesh(
          sphereGeo,
          new THREE.MeshStandardMaterial({
            color: hex,
            emissive: isAnom ? COLOR_WARN_EMISSIVE : hex,
            emissiveIntensity: 0.75,
          })
        );
        selMesh.position.set(tcp[0], tcp[1], tcp[2]);
        selMesh.scale.setScalar(1.65);
        selMesh.userData.isTaskPointMarker = true;
        selMesh.userData.taskPointIndex = i;
        group.add(selMesh);

        const halo = new THREE.Mesh(
          new THREE.SphereGeometry(0.0062, 12, 10),
          new THREE.MeshBasicMaterial({
            color: isChecked ? COLOR_CHECKED_YELLOW : (isAnom ? COLOR_WARN_RED : 0x38bdf8),
            wireframe: true,
            transparent: true,
            opacity: 0.95,
          })
        );
        halo.position.set(tcp[0], tcp[1], tcp[2]);
        group.add(halo);
      } else if (isAnom) {
        anomList.push(tcp);
        anomIndices.push(i);
      } else if (isSkip) {
        skipList.push(tcp);
        skipIndices.push(i);
      } else {
        normList.push({ tcp, scale: isChecked ? 1.35 : 0.95 });
        normIndices.push(i);
        normColors.push(hex);
      }
    }

    if (greenPinCoords.length) {
      const pins = new THREE.InstancedMesh(pinGeo, greenPinMat, greenPinCoords.length);
      for (let i = 0; i < greenPinCoords.length; i++) {
        dummy.position.set(greenPinCoords[i][0], greenPinCoords[i][1], greenPinCoords[i][2]);
        dummy.scale.setScalar(1);
        dummy.updateMatrix();
        pins.setMatrixAt(i, dummy.matrix);
        if (colorByRobot) {
          tmpCol.setHex(greenPinColors[i]);
          pins.setColorAt(i, tmpCol);
        }
      }
      pins.instanceMatrix.needsUpdate = true;
      if (pins.instanceColor) pins.instanceColor.needsUpdate = true;
      pins.userData.isTaskPointMarker = true;
      pins.userData.taskPointIndices = greenPinIndices;
      group.add(pins);
    }

    if (redPinCoords.length) {
      const pins = new THREE.InstancedMesh(pinGeo, redPinMat, redPinCoords.length);
      for (let i = 0; i < redPinCoords.length; i++) {
        dummy.position.set(redPinCoords[i][0], redPinCoords[i][1], redPinCoords[i][2]);
        dummy.scale.setScalar(1.25);
        dummy.updateMatrix();
        pins.setMatrixAt(i, dummy.matrix);
      }
      pins.instanceMatrix.needsUpdate = true;
      pins.userData.isTaskPointMarker = true;
      pins.userData.taskPointIndices = redPinIndices;
      group.add(pins);
    }

    if (normList.length) {
      const mesh = new THREE.InstancedMesh(sphereGeo, normMat, normList.length);
      for (let i = 0; i < normList.length; i++) {
        dummy.position.set(normList[i].tcp[0], normList[i].tcp[1], normList[i].tcp[2]);
        dummy.scale.setScalar(normList[i].scale);
        dummy.updateMatrix();
        mesh.setMatrixAt(i, dummy.matrix);
        if (colorByRobot) {
          tmpCol.setHex(normColors[i]);
          mesh.setColorAt(i, tmpCol);
        }
      }
      mesh.instanceMatrix.needsUpdate = true;
      if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
      mesh.userData.isTaskPointMarker = true;
      mesh.userData.taskPointIndices = normIndices;
      group.add(mesh);
    }

    if (skipList.length) {
      const mesh = new THREE.InstancedMesh(sphereGeo, skipMat, skipList.length);
      for (let i = 0; i < skipList.length; i++) {
        dummy.position.set(skipList[i][0], skipList[i][1], skipList[i][2]);
        dummy.scale.setScalar(0.68);
        dummy.updateMatrix();
        mesh.setMatrixAt(i, dummy.matrix);
      }
      mesh.instanceMatrix.needsUpdate = true;
      mesh.userData.isTaskPointMarker = true;
      mesh.userData.taskPointIndices = skipIndices;
      group.add(mesh);
    }

    if (anomList.length) {
      const mesh = new THREE.InstancedMesh(sphereGeo, anomMat, anomList.length);
      for (let i = 0; i < anomList.length; i++) {
        dummy.position.set(anomList[i][0], anomList[i][1], anomList[i][2]);
        dummy.scale.setScalar(1.38);
        dummy.updateMatrix();
        mesh.setMatrixAt(i, dummy.matrix);
      }
      mesh.instanceMatrix.needsUpdate = true;
      mesh.userData.isTaskPointMarker = true;
      mesh.userData.taskPointIndices = anomIndices;
      group.add(mesh);

      // 无效/异常点醒目警示外环，便于在密集有效点中一眼定位
      const anomHaloGeo = new THREE.SphereGeometry(0.0068, 10, 8);
      const anomHaloMat = new THREE.MeshBasicMaterial({
        color: COLOR_WARN_RED,
        wireframe: true,
        transparent: true,
        opacity: 0.78,
      });
      const anomHaloMesh = new THREE.InstancedMesh(anomHaloGeo, anomHaloMat, anomList.length);
      for (let i = 0; i < anomList.length; i++) {
        dummy.position.set(anomList[i][0], anomList[i][1], anomList[i][2]);
        dummy.scale.setScalar(1.0);
        dummy.updateMatrix();
        anomHaloMesh.setMatrixAt(i, dummy.matrix);
      }
      anomHaloMesh.instanceMatrix.needsUpdate = true;
      anomHaloMesh.userData.isTaskPointMarker = true;
      anomHaloMesh.userData.taskPointIndices = anomIndices;
      group.add(anomHaloMesh);
    }

    if (checkedCoords.length) {
      const chkGeo = new THREE.SphereGeometry(0.0052, 10, 8);
      const chkMat = new THREE.MeshBasicMaterial({
        color: COLOR_CHECKED_YELLOW,
        wireframe: true,
        transparent: true,
        opacity: 0.92,
      });
      const chkMesh = new THREE.InstancedMesh(chkGeo, chkMat, checkedCoords.length);
      for (let i = 0; i < checkedCoords.length; i++) {
        dummy.position.set(checkedCoords[i][0], checkedCoords[i][1], checkedCoords[i][2]);
        dummy.scale.setScalar(1);
        dummy.updateMatrix();
        chkMesh.setMatrixAt(i, dummy.matrix);
      }
      chkMesh.instanceMatrix.needsUpdate = true;
      group.add(chkMesh);
    }

    if (greenStemCoords.length) {
      const sg = new THREE.BufferGeometry();
      sg.setAttribute('position', new THREE.Float32BufferAttribute(greenStemCoords, 3));
      if (colorByRobot) {
        sg.setAttribute('color', new THREE.Float32BufferAttribute(greenStemColors, 3));
        group.add(new THREE.LineSegments(sg, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.65 })));
      } else {
        group.add(new THREE.LineSegments(sg, new THREE.LineBasicMaterial({ color: COLOR_PASS_GREEN, transparent: true, opacity: 0.56 })));
      }
    }
    if (redStemCoords.length) {
      const rg = new THREE.BufferGeometry();
      rg.setAttribute('position', new THREE.Float32BufferAttribute(redStemCoords, 3));
      group.add(new THREE.LineSegments(rg, new THREE.LineBasicMaterial({ color: COLOR_WARN_RED, transparent: true, opacity: 0.90 })));
    }

    if (Array.isArray(trajectoryLocalPts) && trajectoryLocalPts.length > 1) {
      const greenTraj = [];
      const redTraj = [];
      const sameLen = trajectoryLocalPts.length === points.length;
      const anyAnom = points.some((pt) => Boolean(pt?.anomaly));
      for (let i = 0; i < trajectoryLocalPts.length - 1; i++) {
        const a = trajectoryLocalPts[i];
        const b = trajectoryLocalPts[i + 1];
        const segRed = sameLen
          ? (Boolean(points[i]?.anomaly) || Boolean(points[i + 1]?.anomaly))
          : anyAnom;
        const target = segRed ? redTraj : greenTraj;
        target.push(a[0], a[1], a[2], b[0], b[1], b[2]);
      }
      if (greenTraj.length) {
        const tg = new THREE.BufferGeometry();
        tg.setAttribute('position', new THREE.Float32BufferAttribute(greenTraj, 3));
        group.add(new THREE.LineSegments(tg, new THREE.LineBasicMaterial({ color: COLOR_PASS_GREEN, transparent: true, opacity: 0.95 })));
      }
      if (redTraj.length) {
        const tr = new THREE.BufferGeometry();
        tr.setAttribute('position', new THREE.Float32BufferAttribute(redTraj, 3));
        group.add(new THREE.LineSegments(tr, new THREE.LineBasicMaterial({ color: COLOR_WARN_RED, transparent: true, opacity: 0.98 })));
      }
    }
  }

  /**
   * Renders smooth continuous multi-robot trajectories directly in World Frame F_W
   * using STRICT TWO-COLOR semantics ONLY:
   *   - Feasible / Cleared Green (#22C55E): verified collision-free & limit-safe trajectory spans
   *   - Warning / Blocked Red (#EF4444): any colliding, out-of-limits, or rehearsal-flagged spans
   */
  updateWorldMultiRobotTrajectories(tracks = [], { invalid = false, pointAssignments = null } = {}) {
    while (this.worldTrajectoriesLayer.children.length) {
      const ch = this.worldTrajectoriesLayer.children[0];
      this.worldTrajectoriesLayer.remove(ch);
      this._disposeProceduralSubtree(ch);
    }
    if (!Array.isArray(tracks) || !tracks.length) return;

    const COLOR_PASS_GREEN = 0x22c55e;
    const COLOR_WARN_RED = 0xef4444;

    const anyTrackHasSegmentFalse = tracks.some(
      (tr) => Array.isArray(tr?.denseFeasible) && tr.denseFeasible.some((ok) => ok === false)
    );

    const resolveTrackSampleFeasibility = (tr, pts) => {
      const n = pts.length;
      if (Array.isArray(tr.denseFeasible) && tr.denseFeasible.length === n) {
        if (invalid && !anyTrackHasSegmentFalse) {
          return new Array(n).fill(false);
        }
        return tr.denseFeasible.map((v) => Boolean(v));
      }
      const kfs = Array.isArray(tr.keyframes) ? tr.keyframes : [];
      const times = Array.isArray(tr.denseTimesS) && tr.denseTimesS.length === n ? tr.denseTimesS : null;
      const trackHardFail = tr.cableTwistOk === false || (invalid && !kfs.some((k) => Number(k.statusFlags || 0) !== 0));
      if (trackHardFail) {
        return new Array(n).fill(false);
      }
      if (times && kfs.length >= 2 && kfs.some((k) => Number(k.statusFlags || 0) !== 0)) {
        const badWins = [];
        for (let i = 0; i < kfs.length - 1; i++) {
          if (Number(kfs[i].statusFlags || 0) !== 0 || Number(kfs[i + 1].statusFlags || 0) !== 0) {
            badWins.push([Number(kfs[i].tStartS || 0), Number(kfs[i + 1].tEndS || kfs[i + 1].tStartS || 0)]);
          }
        }
        return times.map((t) => !badWins.some(([s, e]) => t >= s - 1e-4 && t <= e + 1e-4));
      }
      const fallbackOk = !(invalid || Number(tr.anomalyCount || 0) > 0 || tr.cableTwistOk === false);
      return new Array(n).fill(fallbackOk);
    };

    for (let r = 0; r < tracks.length; r++) {
      const tr = tracks[r];
      const pts = tr?.densePathWorldM;
      if (!Array.isArray(pts) || pts.length < 2) continue;

      const sampleOk = resolveTrackSampleFeasibility(tr, pts);
      const greenCoords = [];
      const redCoords = [];

      for (let i = 0; i < pts.length - 1; i++) {
        const a = pts[i];
        const b = pts[i + 1];
        const segOk = sampleOk[i] && sampleOk[i + 1];
        const dst = segOk ? greenCoords : redCoords;
        dst.push(
          Number(a[0]) || 0, Number(a[1]) || 0, Number(a[2]) || 0,
          Number(b[0]) || 0, Number(b[1]) || 0, Number(b[2]) || 0
        );
      }

      if (greenCoords.length) {
        const geoG = new THREE.BufferGeometry();
        geoG.setAttribute('position', new THREE.Float32BufferAttribute(greenCoords, 3));
        this.worldTrajectoriesLayer.add(
          new THREE.LineSegments(
            geoG,
            new THREE.LineBasicMaterial({ color: COLOR_PASS_GREEN, transparent: true, opacity: 0.95 })
          )
        );
      }
      if (redCoords.length) {
        const geoR = new THREE.BufferGeometry();
        geoR.setAttribute('position', new THREE.Float32BufferAttribute(redCoords, 3));
        this.worldTrajectoriesLayer.add(
          new THREE.LineSegments(
            geoR,
            new THREE.LineBasicMaterial({ color: COLOR_WARN_RED, transparent: true, opacity: 0.98 })
          )
        );
      }

      const trackHasAnyRed = redCoords.length > 0 || Number(tr.anomalyCount || 0) > 0 || tr.cableTwistOk === false;
      const markerColor = trackHasAnyRed ? COLOR_WARN_RED : COLOR_PASS_GREEN;

      // Start marker strictly in pass-green or warning-red
      const startSph = new THREE.Mesh(
        new THREE.SphereGeometry(0.0085, 12, 10),
        new THREE.MeshBasicMaterial({ color: markerColor })
      );
      startSph.position.set(pts[0][0], pts[0][1], pts[0][2]);
      this.worldTrajectoriesLayer.add(startSph);

      if (Array.isArray(tr.barrierMarkersWorldM)) {
        for (const bp of tr.barrierMarkersWorldM) {
          const ring = new THREE.Mesh(
            new THREE.OctahedronGeometry(0.014, 0),
            new THREE.MeshBasicMaterial({ color: markerColor, wireframe: true })
          );
          ring.position.set(bp[0], bp[1], bp[2]);
          this.worldTrajectoriesLayer.add(ring);
        }
      }

      // Highlight colliding / invalid keyframes with bright red warning orbs
      if (Array.isArray(tr.keyframes)) {
        for (const kf of tr.keyframes) {
          if ((Number(kf.statusFlags || 0) !== 0 || kf.rehearsalBlocked) && Array.isArray(kf.tcpWorldM)) {
            const warnOrb = new THREE.Mesh(
              new THREE.SphereGeometry(0.016, 12, 10),
              new THREE.MeshBasicMaterial({ color: COLOR_WARN_RED, wireframe: true })
            );
            warnOrb.position.set(kf.tcpWorldM[0], kf.tcpWorldM[1], kf.tcpWorldM[2]);
            this.worldTrajectoriesLayer.add(warnOrb);
          }
        }
      }
    }
  }

  /**
   * Builds non-obstructing translucent fixture/environment ghost OBB specs transformed
   * into the selected product's local frame F_P (T_P_E = T_W_P^-1 * T_W_E).
   */
  buildFixtureGhostSpecsForProduct(productEntityId) {
    const prodRt = this.runtimeMap.get(productEntityId);
    if (!prodRt) return [];
    this.rootGroup.updateMatrixWorld(true);
    const invProdWorld = new THREE.Matrix4().copy(prodRt.root.matrixWorld).invert();
    const ghosts = [];

    for (const ent of this.recipe.entities) {
      if (ent.id === productEntityId) continue;
      if (!['environment', 'external_axis'].includes(ent.kind)) continue;
      const rt = this.runtimeMap.get(ent.id);
      if (!rt) continue;

      const box = new THREE.Box3();
      rt.root.traverse((obj) => {
        if (obj.isMesh && obj.userData.sceneEntityId === ent.id) {
          box.expandByObject(obj);
        }
      });
      if (box.isEmpty()) continue;

      const invEnt = new THREE.Matrix4().copy(rt.root.matrixWorld).invert();
      const corners = [
        new THREE.Vector3(box.min.x, box.min.y, box.min.z),
        new THREE.Vector3(box.max.x, box.min.y, box.min.z),
        new THREE.Vector3(box.min.x, box.max.y, box.min.z),
        new THREE.Vector3(box.max.x, box.max.y, box.min.z),
        new THREE.Vector3(box.min.x, box.min.y, box.max.z),
        new THREE.Vector3(box.max.x, box.min.y, box.max.z),
        new THREE.Vector3(box.min.x, box.max.y, box.max.z),
        new THREE.Vector3(box.max.x, box.max.y, box.max.z),
      ];
      const localBox = new THREE.Box3();
      for (const c of corners) localBox.expandByPoint(c.applyMatrix4(invEnt));
      const size = localBox.getSize(new THREE.Vector3());
      const center = localBox.getCenter(new THREE.Vector3());

      // Relative matrix from entity local frame -> product F_P frame
      const relMat = new THREE.Matrix4().multiplyMatrices(invProdWorld, rt.root.matrixWorld);
      const centerInProd = center.clone().applyMatrix4(relMat);
      if (centerInProd.length() > 1.8) continue; // Only include nearby workcell fixtures/tables

      ghosts.push({
        entityId: ent.id,
        name: ent.name,
        sizeM: [Math.max(0.02, size.x), Math.max(0.02, size.y), Math.max(0.02, size.z)],
        centerLocalM: [center.x, center.y, center.z],
        matrix4Elements: relMat.toArray(),
      });
    }
    return ghosts;
  }

  /**
   * Computes exact relative transform T_B_P from a project robot's base frame to a product's F_P frame,
   * enabling accurate single-robot IK solving inside the multi-robot F_W workcell.
   */
  getProductRelativeToRobotBase(productEntityId, robotEntityId) {
    const prodRt = this.runtimeMap.get(productEntityId);
    const robotRt = this.runtimeMap.get(robotEntityId);
    const robotEnt = this.getEntity(robotEntityId);
    if (!prodRt || !robotRt || !robotEnt) return null;

    this.rootGroup.updateMatrixWorld(true);
    const baseObj = robotRt.baseGroup || robotRt.root;
    const invRobot = new THREE.Matrix4().copy(baseObj.matrixWorld).invert();
    const matBP = new THREE.Matrix4().multiplyMatrices(invRobot, prodRt.root.matrixWorld);

    // Note: Planner Worker uses robot base at Z = spec.baseZ (pedestal height), whereas ProjectScene robot root starts at Z = 0.
    // Shift Z by +spec.baseZ so Worker's kinematic origin aligns 1:1 with ProjectScene's robot baseGroup!
    const spec = getRobotSpec(robotEnt.templateId);
    const pos = new THREE.Vector3();
    const quat = new THREE.Quaternion();
    const scl = new THREE.Vector3();
    matBP.decompose(pos, quat, scl);
    return {
      robotSpec: spec,
      originInRobotBaseM: [pos.x, pos.y, pos.z + spec.baseZ],
      rotMatrixBP: new THREE.Matrix3().setFromMatrix4(matBP),
      invRotMatrixPB: new THREE.Matrix3().setFromMatrix4(matBP).invert(),
    };
  }

  /**
   * Stage B: Extracts physical workcell obstacle OBBs (workbenches, fixtures, rails, neighbor robots)
   * expressed in the bound robot's base frame (with +spec.baseZ alignment) for backend dual-track
   * 30 mm hierarchical clearance verification and C++20 collision checking.
   */
  extractWorkcellObstaclesForRobot(robotEntityId, excludeIds = []) {
    const robotRt = this.runtimeMap.get(robotEntityId);
    const robotEnt = this.getEntity(robotEntityId);
    if (!robotRt || !robotEnt) return [];

    const skip = new Set([robotEntityId, ...(excludeIds || [])]);
    // Also skip direct ancestor carrier (e.g. rail carriage carrying this robot) and constraint_frame outer shell
    if (robotEnt.parentId) skip.add(robotEnt.parentId);

    this.rootGroup.updateMatrixWorld(true);
    const baseObj = robotRt.baseGroup || robotRt.root;
    const invRobot = new THREE.Matrix4().copy(baseObj.matrixWorld).invert();
    const spec = getRobotSpec(robotEnt.templateId);
    const obstacles = [];

    for (const ent of this.recipe.entities) {
      if (skip.has(ent.id)) continue;
      if (ent.kind === 'constraint_frame') continue; // constraint frame is an enclosing boundary, not a solid interior block
      const rt = this.runtimeMap.get(ent.id);
      if (!rt) continue;

      const clr = ent.clearance && typeof ent.clearance === 'object'
        ? {
            mode: ent.clearance.mode === 'override' ? 'override' : 'inherit',
            clearanceMm: ent.clearance.mode === 'override' ? Number(ent.clearance.clearanceMm) : null,
            note: String(ent.clearance.note || ''),
          }
        : { mode: 'inherit', clearanceMm: null, note: '' };

      // Curved / looped conveyors emit per-segment OBBs so collision avoidance follows the true curve
      if (ent.templateId === 'env_conveyor' && Array.isArray(rt.envMeta?.obstacleBoxes) && rt.envMeta.obstacleBoxes.length > 1) {
        const matBE = new THREE.Matrix4().multiplyMatrices(invRobot, rt.root.matrixWorld);
        for (let si = 0; si < rt.envMeta.obstacleBoxes.length; si++) {
          const seg = rt.envMeta.obstacleBoxes[si];
          const segMat = new THREE.Matrix4()
            .makeTranslation(seg.cx, seg.cy, seg.cz)
            .multiply(new THREE.Matrix4().makeRotationZ(seg.yawRad || 0));
          const matSegInRobot = new THREE.Matrix4().multiplyMatrices(matBE, segMat);
          const pos = new THREE.Vector3();
          const q = new THREE.Quaternion();
          matSegInRobot.decompose(pos, q, new THREE.Vector3());
          const pureR = new THREE.Matrix4().makeRotationFromQuaternion(q);
          const e = pureR.elements;
          obstacles.push({
            entityId: `${ent.id}_seg${si}`,
            name: `${ent.name} #${si + 1}`,
            centerRobotM: [
              Math.round(pos.x * 10000) / 10000,
              Math.round(pos.y * 10000) / 10000,
              Math.round((pos.z + spec.baseZ) * 10000) / 10000,
            ],
            halfExtentsM: [
              Math.max(0.01, Math.round(seg.sx * 0.5 * 10000) / 10000),
              Math.max(0.01, Math.round(seg.sy * 0.5 * 10000) / 10000),
              Math.max(0.01, Math.round(seg.sz * 0.5 * 10000) / 10000),
            ],
            rot3x3: [e[0], e[4], e[8], e[1], e[5], e[9], e[2], e[6], e[10]],
            clearance: clr,
          });
        }
        continue;
      }

      const boxWorld = new THREE.Box3();
      rt.root.traverse((obj) => {
        if (obj.isMesh && obj.userData.sceneEntityId === ent.id) {
          boxWorld.expandByObject(obj);
        }
      });
      if (boxWorld.isEmpty()) continue;

      // Compute tight local OBB of entity in its own root frame
      const invEnt = new THREE.Matrix4().copy(rt.root.matrixWorld).invert();
      const corners = [
        new THREE.Vector3(boxWorld.min.x, boxWorld.min.y, boxWorld.min.z),
        new THREE.Vector3(boxWorld.max.x, boxWorld.min.y, boxWorld.min.z),
        new THREE.Vector3(boxWorld.min.x, boxWorld.max.y, boxWorld.min.z),
        new THREE.Vector3(boxWorld.max.x, boxWorld.max.y, boxWorld.min.z),
        new THREE.Vector3(boxWorld.min.x, boxWorld.min.y, boxWorld.max.z),
        new THREE.Vector3(boxWorld.max.x, boxWorld.min.y, boxWorld.max.z),
        new THREE.Vector3(boxWorld.min.x, boxWorld.max.y, boxWorld.max.z),
        new THREE.Vector3(boxWorld.max.x, boxWorld.max.y, boxWorld.max.z),
      ];
      const localBox = new THREE.Box3();
      for (const c of corners) localBox.expandByPoint(c.applyMatrix4(invEnt));
      const size = localBox.getSize(new THREE.Vector3());
      const centerLocal = localBox.getCenter(new THREE.Vector3());
      if (size.x < 0.005 && size.y < 0.005 && size.z < 0.005) continue;

      // Relative transform from entity local -> robot base frame
      const matBE = new THREE.Matrix4().multiplyMatrices(invRobot, rt.root.matrixWorld);
      const centerInRobot = centerLocal.clone().applyMatrix4(matBE);
      const q = new THREE.Quaternion();
      matBE.decompose(new THREE.Vector3(), q, new THREE.Vector3());
      const pureR = new THREE.Matrix4().makeRotationFromQuaternion(q);
      const e = pureR.elements; // column-major
      const rot3x3 = [
        e[0], e[4], e[8],
        e[1], e[5], e[9],
        e[2], e[6], e[10],
      ];

      obstacles.push({
        entityId: ent.id,
        name: ent.name,
        centerRobotM: [
          Math.round(centerInRobot.x * 10000) / 10000,
          Math.round(centerInRobot.y * 10000) / 10000,
          Math.round((centerInRobot.z + spec.baseZ) * 10000) / 10000,
        ],
        halfExtentsM: [
          Math.max(0.005, Math.round(size.x * 0.5 * 10000) / 10000),
          Math.max(0.005, Math.round(size.y * 0.5 * 10000) / 10000),
          Math.max(0.005, Math.round(size.z * 0.5 * 10000) / 10000),
        ],
        rot3x3,
        clearance: clr,
      });
    }
    return obstacles;
  }

  /**
   * Stage D: Extracts coupled 7th-axis rail and 2-axis positioner bounds in robot base frame.
   */
  extractExternalAxisConfigs(robotEntityId, productEntityId) {
    const robotEnt = this.getEntity(robotEntityId);
    const robotRt = this.runtimeMap.get(robotEntityId);
    const prodEnt = this.getEntity(productEntityId);
    if (!robotEnt || !robotRt) return { externalRail: null, externalPositioner: null, railEntityId: null, posEntityId: null };

    this.rootGroup.updateMatrixWorld(true);
    const baseObj = robotRt.baseGroup || robotRt.root;
    const invRobot = new THREE.Matrix4().copy(baseObj.matrixWorld).invert();
    const spec = getRobotSpec(robotEnt.templateId);

    let externalRail = null;
    let railEntityId = null;
    if (robotEnt.parentId) {
      const parentEnt = this.getEntity(robotEnt.parentId);
      const parentRt = this.runtimeMap.get(robotEnt.parentId);
      if (parentEnt && parentRt && parentEnt.templateId === 'env_linear_rail') {
        const matBR = new THREE.Matrix4().multiplyMatrices(invRobot, parentRt.root.matrixWorld);
        const railAxis = new THREE.Vector3(1, 0, 0).transformDirection(matBR).normalize();
        const halfStrokeM = Math.max(0.25, Number(parentEnt.params?.strokeMm ?? 2200) * 0.0005);
        externalRail = {
          enabled: true,
          axisRobot: [railAxis.x, railAxis.y, railAxis.z],
          minM: -halfStrokeM,
          maxM: halfStrokeM,
          currentM: Number(parentEnt.params?.sMm || 0) / 1000,
          maxVelMS: 1.2,
        };
        railEntityId = parentEnt.id;
      }
    }

    let externalPositioner = null;
    let posEntityId = null;
    if (prodEnt?.parentId) {
      const pParent = this.getEntity(prodEnt.parentId);
      const pRt = this.runtimeMap.get(prodEnt.parentId);
      if (pParent && pRt && (pParent.templateId?.includes('positioner') || pParent.templateId === 'env_rotary_table')) {
        const matBP = new THREE.Matrix4().multiplyMatrices(invRobot, pRt.root.matrixWorld);
        const hMm =
          pParent.templateId === 'env_rotary_table'
            ? Number(pParent.params?.heightMm ?? 750)
            : pParent.templateId === 'env_positioner_1ax'
              ? Number(pParent.params?.centerHeightMm ?? 850)
              : Number(pParent.params?.baseHeightMm ?? 720);
        const center = new THREE.Vector3(0, 0, Math.max(0, hMm / 1000)).applyMatrix4(matBP);
        const isRotaryOnly = pParent.templateId === 'env_rotary_table';
        externalPositioner = {
          enabled: true,
          centerRobotM: [center.x, center.y, center.z + spec.baseZ],
          tiltMinDeg: isRotaryOnly ? 0 : -45,
          tiltMaxDeg: isRotaryOnly ? 0 : 45,
          rotMinDeg: -180,
          rotMaxDeg: 180,
        };
        posEntityId = pParent.id;
      }
    }

    return { externalRail, externalPositioner, railEntityId, posEntityId };
  }

  /**
   * Updates a conveyor entity's workstation mountAnchor pose smoothly along its path without full rebuild,
   * guarded against physical penetration of any mounted workpieces.
   */
  updateConveyorWorkstationAnchor(entityId, progressPct, { enforceNoPenetration = true } = {}) {
    const rt = this.runtimeMap.get(entityId);
    const ent = this.getEntity(entityId);
    if (!rt || !rt.mountAnchor || !rt.envMeta?.conveyorPath) return { ok: false, progressPct };

    const targetPct = Math.max(0, Math.min(100, Number(progressPct)));
    const prevPct = Math.max(0, Math.min(100, Number(ent?.params?.workstationProgress ?? 50)));
    const beltZ = rt.envMeta.beltZ || 0.75;

    const applyPct = (pct) => {
      const pose = sampleConveyorPath(rt.envMeta.conveyorPath, pct / 100);
      rt.mountAnchor.position.set(pose.x, pose.y, beltZ);
      rt.mountAnchor.rotation.z = pose.heading;
    };

    if (!enforceNoPenetration) {
      applyPct(targetPct);
      return { ok: true, progressPct: targetPct };
    }

    const childIds = this._getSubtreeEntityIds(entityId);
    childIds.delete(entityId); // Only children ride on the moving workstation anchor
    if (childIds.size === 0) {
      applyPct(targetPct);
      return { ok: true, progressPct: targetPct };
    }

    const floorExempt = this._getFloorExemptEntityIds();
    const baseObbMap = this._collectAllEntityOBBs();
    const prevCheck = testMovingSetPenetration(childIds, baseObbMap, floorExempt, CONTACT_EPS_M, { checkSelfCollision: false });

    applyPct(targetPct);
    const targetMap = this._updateSubsetOBBs(baseObbMap, childIds);
    const targetCheck = testMovingSetPenetration(childIds, targetMap, floorExempt, CONTACT_EPS_M, { checkSelfCollision: false });

    if (targetCheck.penetrated && !(prevCheck.penetrated && targetCheck.maxDepthM < prevCheck.maxDepthM - 1e-4)) {
      let finalPct = prevPct;
      if (!prevCheck.penetrated) {
        let lo = 0;
        let hi = 1;
        for (let iter = 0; iter < 10; iter++) {
          const mid = (lo + hi) * 0.5;
          applyPct(prevPct + (targetPct - prevPct) * mid);
          const midMap = this._updateSubsetOBBs(baseObbMap, childIds);
          if (testMovingSetPenetration(childIds, midMap, floorExempt, CONTACT_EPS_M, { checkSelfCollision: false }).penetrated) hi = mid;
          else lo = mid;
        }
        finalPct = Math.round((prevPct + (targetPct - prevPct) * lo) * 10) / 10;
      }
      applyPct(finalPct);
      if (ent?.params) ent.params.workstationProgress = finalPct;
      this._recordPenetrationBlock(entityId, targetCheck.deepest);
      this.auditAllPenetrations();
      return { ok: false, clamped: true, progressPct: finalPct };
    }

    this.lastPenetrationBlock = null;
    this.auditAllPenetrations();
    return { ok: true, clamped: false, progressPct: targetPct };
  }

  /**
   * Detects conveyors or 7th-axis linear rails crossing a constraint_frame boundary and
   * opens matching pass-through portals automatically.
   */
  autoDetectFramePassThrough(frameEntityId) {
    const frameEnt = this.getEntity(frameEntityId);
    const frameRt = this.runtimeMap.get(frameEntityId);
    if (!frameEnt || !frameRt || frameEnt.kind !== 'constraint_frame') return { openedSides: [] };

    this.rootGroup.updateMatrixWorld(true);
    const invFrame = new THREE.Matrix4().copy(frameRt.root.matrixWorld).invert();
    const hx = Math.max(0.2, Number(frameEnt.params?.lengthMm ?? 2400) / 2000);
    const hy = Math.max(0.2, Number(frameEnt.params?.widthMm ?? 1800) / 2000);
    const zBase = Math.max(0, Number(frameEnt.params?.groundClearanceMm ?? 0) / 1000);

    const sidesHit = new Set();
    const sideUBounds = {};
    const recordSideHit = (sideKey, uLo, uHi) => {
      sidesHit.add(sideKey);
      if (!sideUBounds[sideKey]) {
        sideUBounds[sideKey] = { minU: uLo, maxU: uHi };
      } else {
        sideUBounds[sideKey].minU = Math.min(sideUBounds[sideKey].minU, uLo);
        sideUBounds[sideKey].maxU = Math.max(sideUBounds[sideKey].maxU, uHi);
      }
    };
    let maxOpeningW = 0;
    let minBot = 999;
    let maxTop = 0;

    for (const ent of this.recipe.entities) {
      if (ent.id === frameEntityId) continue;
      if (ent.templateId !== 'env_conveyor' && ent.templateId !== 'env_linear_rail') continue;
      const rt = this.runtimeMap.get(ent.id);
      if (!rt) continue;

      const boxW = new THREE.Box3().setFromObject(rt.root);
      if (boxW.isEmpty()) continue;
      const corners = [
        new THREE.Vector3(boxW.min.x, boxW.min.y, boxW.min.z),
        new THREE.Vector3(boxW.max.x, boxW.min.y, boxW.min.z),
        new THREE.Vector3(boxW.min.x, boxW.max.y, boxW.min.z),
        new THREE.Vector3(boxW.max.x, boxW.max.y, boxW.min.z),
        new THREE.Vector3(boxW.min.x, boxW.min.y, boxW.max.z),
        new THREE.Vector3(boxW.max.x, boxW.min.y, boxW.max.z),
        new THREE.Vector3(boxW.min.x, boxW.max.y, boxW.max.z),
        new THREE.Vector3(boxW.max.x, boxW.max.y, boxW.max.z),
      ];
      const lb = new THREE.Box3();
      for (const c of corners) lb.expandByPoint(c.applyMatrix4(invFrame));

      const overlapsY = lb.max.y > -hy + 0.05 && lb.min.y < hy - 0.05;
      const overlapsX = lb.max.x > -hx + 0.05 && lb.min.x < hx - 0.05;

      if (overlapsY && lb.min.x < -hx + 0.08 && lb.max.x > -hx - 0.08) {
        recordSideHit('sideNegX', lb.min.y, lb.max.y);
      }
      if (overlapsY && lb.max.x > hx - 0.08 && lb.min.x < hx + 0.08) {
        recordSideHit('sidePosX', lb.min.y, lb.max.y);
      }
      if (overlapsX && lb.min.y < -hy + 0.08 && lb.max.y > -hy - 0.08) {
        recordSideHit('sideNegY', lb.min.x, lb.max.x);
      }
      if (overlapsX && lb.max.y > hy - 0.08 && lb.min.y < hy + 0.08) {
        recordSideHit('sidePosY', lb.min.x, lb.max.x);
      }

      if (sidesHit.size) {
        minBot = Math.min(minBot, Math.max(0, lb.min.z - zBase));
        maxTop = Math.max(maxTop, lb.max.z - zBase + 0.45);
      }
    }

    if (sidesHit.size) {
      const offsetKeyMap = {
        sideNegX: 'openingOffsetNegXMm',
        sidePosX: 'openingOffsetPosXMm',
        sidePosY: 'openingOffsetPosYMm',
        sideNegY: 'openingOffsetNegYMm',
      };
      frameEnt.params = frameEnt.params || {};
      for (const k of sidesHit) {
        frameEnt.params[k] = 'pass_through';
        const b = sideUBounds[k];
        if (b) {
          maxOpeningW = Math.max(maxOpeningW, b.maxU - b.minU + 0.30);
          const midMm = Math.round((((b.minU + b.maxU) * 0.5) * 1000) / 20) * 20;
          frameEnt.params[offsetKeyMap[k]] = Math.max(-4000, Math.min(4000, midMm));
        }
      }
      frameEnt.params.openingWidthMm = Math.round(Math.max(500, Math.min(2800, maxOpeningW * 1000)) / 20) * 20;
      frameEnt.params.openingBottomMm = minBot < 0.15 ? 0 : Math.round((minBot * 1000) / 20) * 20;
      frameEnt.params.openingTopMm = Math.round(Math.max(800, Math.min(2400, maxTop * 1000)) / 20) * 20;
    }
    return { openedSides: [...sidesHit] };
  }

  /**
   * Unified World Brain: Transforms product F_P task points into global world frame F_W.
   * Preserves customAimOutLocal (dragged normal direction) alongside raw surface normal.
   */
  getProductTaskPointsInWorld(productEntityId, taskPoints = []) {
    const prodRt = this.runtimeMap.get(productEntityId);
    if (!prodRt) return [];
    this.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
    const matWP = new THREE.Matrix4().multiplyMatrices(invRoot, prodRt.root.matrixWorld);
    const normMat = new THREE.Matrix3().getNormalMatrix(matWP);

    return taskPoints.map((pt, idx) => {
      const p = new THREE.Vector3(pt.localPos[0], pt.localPos[1], pt.localPos[2]).applyMatrix4(matWP);
      const n = new THREE.Vector3(pt.localNormal[0], pt.localNormal[1], pt.localNormal[2]).applyMatrix3(normMat).normalize();
      let aim = n;
      if (Array.isArray(pt.customAimOutLocal) && pt.customAimOutLocal.length === 3) {
        aim = new THREE.Vector3(pt.customAimOutLocal[0], pt.customAimOutLocal[1], pt.customAimOutLocal[2])
          .applyMatrix3(normMat)
          .normalize();
      }
      return {
        uid: pt.uid || `pt_${idx}`,
        id: pt.id || `T${idx + 1}`,
        worldPosM: [p.x, p.y, p.z],
        worldNormal: [n.x, n.y, n.z],
        worldAimOut: [aim.x, aim.y, aim.z],
        standoffMm: Number(pt.standoffMm ?? 145),
        dwellSec: Number(pt.cycleSpec?.dwellSec ?? 0),
        rollDeg: Number.isFinite(Number(pt.rollDeg)) ? Number(pt.rollDeg) : 0,
        segMode: pt.segMode || null,
        preferredRobotId: pt.preferredRobotId || null,
        assignMode: pt.assignMode || (pt.preferredRobotId ? 'hard_lock' : 'auto'),
        groupId: Number(pt.groupId ?? 0),
      };
    });
  }

  /**
   * Projects all product task points (both surface anchor & TCP tip) into viewport screen coordinates
   * (px relative to canvas top-left) so 3D marquee box-select & click-pick work in World View F_W.
   */
  projectProductPointsToScreen(productEntityId, taskPoints = [], camera, canvasRect) {
    const prodRt = this.runtimeMap.get(productEntityId);
    if (!prodRt || !camera || !canvasRect || !taskPoints.length) return [];
    this.rootGroup.updateMatrixWorld(true);
    const matWorld = prodRt.root.matrixWorld;
    const out = [];
    const vSurf = new THREE.Vector3();
    const vTcp = new THREE.Vector3();
    for (let i = 0; i < taskPoints.length; i++) {
      const pt = taskPoints[i];
      const lp = pt?.localPos;
      if (!Array.isArray(lp)) continue;
      const ln = pt.localNormal || [0, 0, 1];
      const aim = Array.isArray(pt.customAimOutLocal) && pt.customAimOutLocal.length === 3 ? pt.customAimOutLocal : ln;
      const dM = (Number(pt.standoffMm) || 0) / 1000;
      vSurf.set(lp[0], lp[1], lp[2]).applyMatrix4(matWorld).project(camera);
      vTcp.set(lp[0] + aim[0] * dM, lp[1] + aim[1] * dM, lp[2] + aim[2] * dM).applyMatrix4(matWorld).project(camera);
      if (vTcp.z > 1.0 && vSurf.z > 1.0) continue;
      const sx = (vSurf.x * 0.5 + 0.5) * canvasRect.width;
      const sy = (-vSurf.y * 0.5 + 0.5) * canvasRect.height;
      const tx = (vTcp.x * 0.5 + 0.5) * canvasRect.width;
      const ty = (-vTcp.y * 0.5 + 0.5) * canvasRect.height;
      out.push({ idx: i, sx, sy, tx, ty, depth: vTcp.z });
    }
    return out;
  }

  /**
   * Renders the interactive Fig.1 Oblique Partition Plane & Co-directional Wavefront Arrows in F_W.
   * Pure visual overlay (non-collidable), strictly matching C++20 COOP_WAVEFRONT_OBLIQUE geometry.
   */
  updateObliquePartitionOverlay(productEntityId, cfg = null) {
    while (this.obliquePartitionLayer.children.length) {
      const ch = this.obliquePartitionLayer.children[0];
      this.obliquePartitionLayer.remove(ch);
      this._disposeProceduralSubtree(ch);
    }
    if (!cfg || !cfg.visible || !productEntityId) return;
    const robots = this.getAllRobotPlacementsInWorld(productEntityId);
    if (robots.length < 2) return;
    const prodEnt = this.getEntity(productEntityId);
    const pts = prodEnt?.params?.taskPoints || [];
    const worldPts = this.getProductTaskPointsInWorld(productEntityId, pts);
    if (!worldPts.length) return;

    // Canonical horizontal dual-robot axes matching C++20 unified_brain.cpp
    const dx = robots[1].baseWorldM[0] - robots[0].baseWorldM[0];
    const dy = robots[1].baseWorldM[1] - robots[0].baseWorldM[1];
    const dxy = Math.hypot(dx, dy);
    const uLat = dxy > 1e-4 ? new THREE.Vector3(dx / dxy, dy / dxy, 0) : new THREE.Vector3(1, 0, 0);
    const uLong = new THREE.Vector3(-uLat.y, uLat.x, 0);

    const center = new THREE.Vector3();
    let minZ = 1e9, maxZ = -1e9, maxLong = 0.25, maxLat = 0.20;
    for (const p of worldPts) {
      center.x += p.worldPosM[0];
      center.y += p.worldPosM[1];
      center.z += p.worldPosM[2];
      minZ = Math.min(minZ, p.worldPosM[2]);
      maxZ = Math.max(maxZ, p.worldPosM[2]);
    }
    center.multiplyScalar(1 / worldPts.length);
    for (const p of worldPts) {
      const rx = p.worldPosM[0] - center.x;
      const ry = p.worldPosM[1] - center.y;
      maxLong = Math.max(maxLong, Math.abs(rx * uLong.x + ry * uLong.y) + 0.14);
      maxLat = Math.max(maxLat, Math.abs(rx * uLat.x + ry * uLat.y) + 0.10);
    }

    const alpha = Math.max(-65, Math.min(65, Number(cfg.obliqueAngleDeg ?? 28))) * (Math.PI / 180);
    const offsetM = Math.max(-0.6, Math.min(0.6, (Number(cfg.obliqueOffsetMm ?? 0) || 0) / 1000));
    const sweepDir = Number(cfg.sweepDirection ?? 1) < 0 ? -1 : 1;

    // Partition line direction in XY: x_lat = offsetM + y_long * tan(alpha)
    const lineDir = new THREE.Vector3()
      .addScaledVector(uLong, Math.cos(alpha))
      .addScaledVector(uLat, Math.sin(alpha))
      .normalize();
    const lineOrigin = center.clone().addScaledVector(uLat, offsetM);
    const halfLen = Math.max(0.36, maxLong * 1.18);
    const zTop = maxZ + 0.22;
    const zBot = Math.max(0.02, minZ - 0.04);
    const zMid = 0.5 * (zTop + zBot);
    const ribbonH = Math.max(0.24, zTop - zBot);

    const pA = lineOrigin.clone().addScaledVector(lineDir, -halfLen);
    const pB = lineOrigin.clone().addScaledVector(lineDir, halfLen);

    // 1. Crisp top & bottom glowing oblique divider lines
    const topGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(pA.x, pA.y, zTop),
      new THREE.Vector3(pB.x, pB.y, zTop),
    ]);
    const topLine = new THREE.Line(topGeo, new THREE.LineBasicMaterial({ color: 0xfde047, transparent: true, opacity: 0.95 }));
    this.obliquePartitionLayer.add(topLine);

    // 2. Subtle translucent vertical divider ribbon
    const ribbonGeo = new THREE.PlaneGeometry(halfLen * 2, ribbonH);
    const ribbonMat = new THREE.MeshBasicMaterial({
      color: 0xfde047,
      transparent: true,
      opacity: 0.12,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const ribbon = new THREE.Mesh(ribbonGeo, ribbonMat);
    ribbon.position.set(lineOrigin.x, lineOrigin.y, zMid);
    // Align plane local +X to lineDir, local +Y to world +Z
    const planeNorm = new THREE.Vector3().crossVectors(lineDir, new THREE.Vector3(0, 0, 1)).normalize();
    const rotM = new THREE.Matrix4().makeBasis(lineDir, new THREE.Vector3(0, 0, 1), planeNorm);
    ribbon.quaternion.setFromRotationMatrix(rotM);
    this.obliquePartitionLayer.add(ribbon);

    // 3. Co-directional sweep arrows for R1 (cyan) & R2 (amber) showing Fig.1 synchronized flow
    const arrowDir = uLong.clone().multiplyScalar(-sweepDir).normalize();
    const arrowLen = Math.max(0.24, maxLong * 0.72);
    const startShift = maxLong * 0.42 * sweepDir;
    const r1Start = center.clone()
      .addScaledVector(uLat, -Math.max(0.18, maxLat * 0.85))
      .addScaledVector(uLong, startShift);
    r1Start.z = zTop + 0.02;
    const r2Start = center.clone()
      .addScaledVector(uLat, Math.max(0.18, maxLat * 0.85))
      .addScaledVector(uLong, startShift);
    r2Start.z = zTop + 0.02;

    this.obliquePartitionLayer.add(
      new THREE.ArrowHelper(arrowDir, r1Start, arrowLen, 0x38bdf8, 0.065, 0.04),
      new THREE.ArrowHelper(arrowDir, r2Start, arrowLen, 0xf59e0b, 0.065, 0.04)
    );
  }

  /**
   * Unified World Brain: Collects all robot placements in F_W (using exact baseGroup transform,
   * tool orientation, current seed joints, joint/cable-twist constraints, and coupled external rails).
   */
  getAllRobotPlacementsInWorld(productEntityId = null) {
    this.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
    const out = [];
    for (const ent of this.recipe.entities) {
      if (ent.kind !== 'robot') continue;
      const rt = this.runtimeMap.get(ent.id);
      if (!rt) continue;
      const baseObj = rt.baseGroup || rt.root;
      const matWR = new THREE.Matrix4().multiplyMatrices(invRoot, baseObj.matrixWorld);
      const pos = new THREE.Vector3();
      const quat = new THREE.Quaternion();
      matWR.decompose(pos, quat, new THREE.Vector3());
      const euler = new THREE.Euler().setFromQuaternion(quat, 'XYZ');
      const spec = getRobotSpec(ent.templateId);
      const tcpOffM = this.resolveRobotPhysicalTcpOffsetM(ent, rt);
      const toolId = ent.toolId || 'vision_2d_fly';
      const extAxes = productEntityId ? this.extractExternalAxisConfigs(ent.id, productEntityId) : null;
      const startDatum = this.getRobotPlanStartDatum(ent.id);
      let seedQDeg = Array.isArray(ent.qDeg) && ent.qDeg.length === 6 ? [...ent.qDeg] : [...spec.defaultQDeg];
      let effectiveRail = extAxes?.externalRail ? { ...extAxes.externalRail } : null;
      if (startDatum?.state) {
        if (Array.isArray(startDatum.state.qDeg) && startDatum.state.qDeg.length === 6) {
          seedQDeg = startDatum.state.qDeg.map((v) => Number(v) || 0);
        }
        if (effectiveRail && Number.isFinite(Number(startDatum.state.railSMm))) {
          effectiveRail.currentM = Number(startDatum.state.railSMm) / 1000;
        }
      }
      out.push({
        entityId: ent.id,
        name: ent.name || ent.id,
        robotModel: ent.templateId,
        toolId,
        toolMountOrientation: toolId === 'vision_2d_fly' ? 'elbow_90_custom' : 'axial_flange',
        baseWorldM: [pos.x, pos.y, pos.z],
        baseEulerXyzDeg: [euler.x * (180 / Math.PI), euler.y * (180 / Math.PI), euler.z * (180 / Math.PI)],
        tcpOffsetM: tcpOffM,
        seedQDeg,
        planStartDatumName: startDatum ? startDatum.name : null,
        planStartDatumRole: startDatum ? startDatum.role : null,
        jointConstraints: ent.jointConstraints || null,
        clearance: ent.clearance || { mode: 'inherit', clearanceMm: null, note: '' },
        externalRail: effectiveRail,
        railEntityId: extAxes?.railEntityId || null,
      });
    }
    return out;
  }

  /**
   * Animates conveyor belt stripes, photoelectric arrival sensor, and workstation carrier progress
   * for production-line Infeed -> Arrival -> Inspection -> Outfeed cycling.
   */
  setConveyorFeedVisualState(entityId, { progressPct, beltScrollDeltaFrac = 0, sensorState = 'AT_STATION', riderProductIds = [] } = {}) {
    const rt = this.runtimeMap.get(entityId);
    const ent = this.getEntity(entityId);
    if (!rt || !rt.envMeta?.conveyorPath) return false;
    const pathInfo = rt.envMeta.conveyorPath;
    const beltZ = rt.envMeta.beltZ || 0.75;

    // 1. Scroll yellow belt direction stripes or spin powered rollers along conveyor path
    if (Array.isArray(rt.envMeta.beltStripes) && rt.envMeta.beltStripes.length) {
      rt.envMeta.beltScrollFrac = ((rt.envMeta.beltScrollFrac || 0) + beltScrollDeltaFrac) % 1;
      if (rt.envMeta.beltScrollFrac < 0) rt.envMeta.beltScrollFrac += 1;
      for (const stripe of rt.envMeta.beltStripes) {
        const baseF = Number(stripe.userData.baseFrac || 0);
        const f = (baseF + rt.envMeta.beltScrollFrac) % 1;
        const sp = sampleConveyorPath(pathInfo, f);
        stripe.position.set(sp.x, sp.y, beltZ + 0.0004);
        stripe.rotation.z = sp.heading;
      }
    }
    if (Array.isArray(rt.envMeta.rollerMeshes) && rt.envMeta.rollerMeshes.length && beltScrollDeltaFrac !== 0) {
      const spinRad = (beltScrollDeltaFrac * (pathInfo.totalLength || 2.0)) / 0.025;
      for (const roller of rt.envMeta.rollerMeshes) {
        roller.rotation.y += spinRad;
      }
    }

    // 2. Update photoelectric arrival sensor laser & indicator lamp
    const arrived = sensorState === 'AT_STATION';
    if (rt.envMeta.sensorBeam?.material) {
      rt.envMeta.sensorBeam.material.color.setHex(arrived ? 0x34d399 : 0xf59e0b);
      rt.envMeta.sensorBeam.material.opacity = arrived ? 0.82 : 0.45;
    }
    if (rt.envMeta.sensorLamp?.material) {
      rt.envMeta.sensorLamp.material.color.setHex(arrived ? 0x34d399 : 0xf59e0b);
      rt.envMeta.sensorLamp.material.emissive.setHex(arrived ? 0x10b981 : 0xd97706);
    }

    // 3. Move mountAnchor (and any unmounted riders on the belt) smoothly to progressPct
    if (Number.isFinite(Number(progressPct)) && rt.mountAnchor) {
      const clampedPct = Math.max(2, Math.min(98, Number(progressPct)));
      const prevPosLocal = rt.mountAnchor.position.clone();
      const pose = sampleConveyorPath(pathInfo, clampedPct / 100);
      rt.mountAnchor.position.set(pose.x, pose.y, beltZ);
      rt.mountAnchor.rotation.z = pose.heading;

      // Sync unmounted riders sitting on the belt by exact world delta
      if (riderProductIds.length > 0) {
        this.rootGroup.updateMatrixWorld(true);
        const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
        const matWE = new THREE.Matrix4().multiplyMatrices(invRoot, rt.root.matrixWorld);
        const prevW = prevPosLocal.clone().applyMatrix4(matWE);
        const nextW = new THREE.Vector3(pose.x, pose.y, beltZ).applyMatrix4(matWE);
        const dxMm = (nextW.x - prevW.x) * 1000;
        const dyMm = (nextW.y - prevW.y) * 1000;
        const dzMm = (nextW.z - prevW.z) * 1000;
        for (const pid of riderProductIds) {
          const pEnt = this.getEntity(pid);
          const pRt = this.runtimeMap.get(pid);
          if (!pEnt || !pRt || pEnt.parentId === entityId) continue;
          pEnt.poseMmDeg = Array.isArray(pEnt.poseMmDeg) ? [...pEnt.poseMmDeg] : [0, 0, 0, 0, 0, 0];
          pEnt.poseMmDeg[0] = Math.round((pEnt.poseMmDeg[0] + dxMm) * 100) / 100;
          pEnt.poseMmDeg[1] = Math.round((pEnt.poseMmDeg[1] + dyMm) * 100) / 100;
          pEnt.poseMmDeg[2] = Math.round((pEnt.poseMmDeg[2] + dzMm) * 100) / 100;
          this._applyPoseToObject(pRt.root, pEnt.poseMmDeg);
        }
      }
      if (ent?.params) ent.params.workstationProgress = Math.round(clampedPct * 10) / 10;
    }
    return true;
  }

  /**
   * Encodes a Float32Array as little-endian IEEE-754 bytes in Base64 for zero-copy
   * Rust/C++20 exact triangle-mesh BVH transmission (`WorkcellMeshObstacleInput.trianglesF32B64`).
   */
  static _encodeFloat32ArrayToBase64(f32) {
    if (!f32 || f32.length === 0) return '';
    // Ensure little-endian byte order regardless of host CPU endianness
    const testBuf = new ArrayBuffer(2);
    new DataView(testBuf).setUint16(0, 0x0102, true);
    const isLittleEndian = new Uint8Array(testBuf)[0] === 0x02;
    let bytes;
    if (isLittleEndian) {
      bytes = new Uint8Array(f32.buffer, f32.byteOffset, f32.byteLength);
    } else {
      const ab = new ArrayBuffer(f32.length * 4);
      const dv = new DataView(ab);
      for (let i = 0; i < f32.length; i++) dv.setFloat32(i * 4, f32[i], true);
      bytes = new Uint8Array(ab);
    }
    const chunkSize = 0x8000;
    const parts = [];
    for (let i = 0; i < bytes.length; i += chunkSize) {
      const end = Math.min(bytes.length, i + chunkSize);
      let chunkStr = '';
      for (let k = i; k < end; k++) {
        chunkStr += String.fromCharCode(bytes[k]);
      }
      parts.push(chunkStr);
    }
    return btoa(parts.join(''));
  }

  /**
   * Unified World Brain: Extracts exact solid triangle meshes of workpiece/product entities
   * directly in World Frame F_W (meters) for C++20 exact Triangle-BVH collision checking,
   * eliminating coarse outer-OBB false positives inside concave cavities and openings.
   */
  extractWorkpieceMeshesWorld(excludeIds = [], { workpieceEntityId = null, maxTotalTriangles = 40000 } = {}) {
    const skip = new Set(excludeIds || []);
    if (workpieceEntityId) skip.delete(workpieceEntityId);
    this.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();

    const targets = [];
    let grandTotalTris = 0;
    for (const ent of this.recipe.entities) {
      if (skip.has(ent.id)) continue;
      const isTarget = ent.kind === 'product' || (workpieceEntityId && ent.id === workpieceEntityId);
      if (!isTarget) continue;
      const rt = this.runtimeMap.get(ent.id);
      if (!rt) continue;
      const col = collectEntityOBBsInFW(rt, invRoot);
      if (col.empty || !col.obbs.length) continue;

      let entTris = 0;
      for (const o of col.obbs) {
        if (o.triBvh && o.triBvh.triCount > 0) entTris += o.triBvh.triCount;
      }
      if (entTris <= 0) continue;
      grandTotalTris += entTris;
      targets.push({ ent, obbs: col.obbs, rawTriCount: entTris });
    }

    if (!targets.length) return [];

    const budget = Math.max(2000, Math.min(220000, Number(maxTotalTriangles) || 160000));
    const stride = grandTotalTris > budget ? Math.ceil(grandTotalTris / budget) : 1;
    const out = [];

    for (const { ent, obbs } of targets) {
      let estCount = 0;
      for (const o of obbs) {
        if (o.triBvh && o.triBvh.triCount > 0) estCount += Math.ceil(o.triBvh.triCount / stride);
      }
      if (estCount <= 0) continue;
      const buf = new Float32Array(estCount * 9);
      let writeIdx = 0;

      for (const o of obbs) {
        const bvh = o.triBvh;
        if (!bvh || !bvh.triCount || !bvh.triVerts || !o.matFW) continue;
        const m = o.matFW.elements;
        const m0 = m[0], m1 = m[1], m2 = m[2];
        const m4 = m[4], m5 = m[5], m6 = m[6];
        const m8 = m[8], m9 = m[9], m10 = m[10];
        const m12 = m[12], m13 = m[13], m14 = m[14];
        const tv = bvh.triVerts;
        const tc = bvh.triCount;

        for (let t = 0; t < tc; t += stride) {
          if (writeIdx + 9 > buf.length) break;
          const base = t * 9;
          const ax = tv[base],     ay = tv[base + 1], az = tv[base + 2];
          const bx = tv[base + 3], by = tv[base + 4], bz = tv[base + 5];
          const cx = tv[base + 6], cy = tv[base + 7], cz = tv[base + 8];

          buf[writeIdx + 0] = m0 * ax + m4 * ay + m8 * az + m12;
          buf[writeIdx + 1] = m1 * ax + m5 * ay + m9 * az + m13;
          buf[writeIdx + 2] = m2 * ax + m6 * ay + m10 * az + m14;

          buf[writeIdx + 3] = m0 * bx + m4 * by + m8 * bz + m12;
          buf[writeIdx + 4] = m1 * bx + m5 * by + m9 * bz + m13;
          buf[writeIdx + 5] = m2 * bx + m6 * by + m10 * bz + m14;

          buf[writeIdx + 6] = m0 * cx + m4 * cy + m8 * cz + m12;
          buf[writeIdx + 7] = m1 * cx + m5 * cy + m9 * cz + m13;
          buf[writeIdx + 8] = m2 * cx + m6 * cy + m10 * cz + m14;
          writeIdx += 9;
        }
      }

      if (writeIdx < 9) continue;
      const trimmed = writeIdx === buf.length ? buf : buf.subarray(0, writeIdx);
      const clr = ent.clearance && typeof ent.clearance === 'object'
        ? {
            mode: ent.clearance.mode === 'override' ? 'override' : 'inherit',
            clearanceMm: ent.clearance.mode === 'override' ? Number(ent.clearance.clearanceMm) : null,
            note: String(ent.clearance.note || ''),
          }
        : { mode: 'inherit', clearanceMm: null, note: '' };

      out.push({
        entityId: ent.id,
        name: ent.name || ent.id,
        isWorkpiece: true,
        clearance: clr,
        trianglesF32B64: ProjectSceneEngine._encodeFloat32ArrayToBase64(trimmed),
      });
    }
    return out;
  }

  /**
   * Unified World Brain: Extracts ALL physical workcell obstacle OBBs directly in World Frame F_W:
   *  - Conveyors (exact gap-free deck + belt + twin raised side-guard rails)
   *  - Constraint frames (solid structural pillars, crossbeams & walls, preserving hollow interior)
   *  - Target workpiece/product (skipped here when already exported via exact `workpieceMeshesWorld`)
   *  - All other solid environment/external-axis/fixture entities (per-mesh OBBs preserving hollows)
   */
  extractWorldObstaclesForBrain(excludeIds = [], { workpieceEntityId = null, meshExportedEntityIds = null } = {}) {
    const skip = new Set(excludeIds || []);
    if (workpieceEntityId) skip.delete(workpieceEntityId); // Always include workpiece unless covered by exact mesh BVH
    const meshCovered = new Set(meshExportedEntityIds || []);
    for (const mid of meshCovered) skip.add(mid);
    this.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
    const obstacles = [];

    const pushObbList = (ent, obbList, clr, isWorkpiece) => {
      // Compact dense CAD GLBs (e.g. >16 meshes) into spatially clustered AABB buckets so C++20 BVH stays <25ms
      let items = obbList;
      if (items.length > 16) {
        const minAll = new THREE.Vector3(Infinity, Infinity, Infinity);
        const maxAll = new THREE.Vector3(-Infinity, -Infinity, -Infinity);
        for (const o of items) {
          minAll.min(o.aabbMin);
          maxAll.max(o.aabbMax);
        }
        const span = maxAll.clone().sub(minAll);
        const nx = span.x > 0.12 ? 3 : 1;
        const ny = span.y > 0.12 ? 3 : 1;
        const nz = span.z > 0.12 ? 2 : 1;
        const buckets = new Map();
        for (const o of items) {
          const ix = Math.min(nx - 1, Math.max(0, Math.floor(((o.c.x - minAll.x) / Math.max(1e-4, span.x)) * nx)));
          const iy = Math.min(ny - 1, Math.max(0, Math.floor(((o.c.y - minAll.y) / Math.max(1e-4, span.y)) * ny)));
          const iz = Math.min(nz - 1, Math.max(0, Math.floor(((o.c.z - minAll.z) / Math.max(1e-4, span.z)) * nz)));
          const key = `${ix}_${iy}_${iz}`;
          if (!buckets.has(key)) {
            buckets.set(key, {
              min: o.aabbMin.clone(),
              max: o.aabbMax.clone(),
            });
          } else {
            const b = buckets.get(key);
            b.min.min(o.aabbMin);
            b.max.max(o.aabbMax);
          }
        }
        items = [];
        for (const b of buckets.values()) {
          const c = b.min.clone().add(b.max).multiplyScalar(0.5);
          const e = b.max.clone().sub(b.min).multiplyScalar(0.5);
          items.push({
            c,
            u: [new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1)],
            e: [e.x, e.y, e.z],
          });
        }
      }

      for (let oi = 0; oi < items.length; oi++) {
        const o = items[oi];
        if (o.e[0] < 0.002 && o.e[1] < 0.002 && o.e[2] < 0.002) continue;
        // Row-major rotation matrix whose columns are u[0], u[1], u[2]
        const rot3x3 = [
          o.u[0].x, o.u[1].x, o.u[2].x,
          o.u[0].y, o.u[1].y, o.u[2].y,
          o.u[0].z, o.u[1].z, o.u[2].z,
        ];
        obstacles.push({
          entityId: items.length > 1 ? `${ent.id}_part${oi}` : ent.id,
          name: ent.name,
          centerRobotM: [
            Math.round(o.c.x * 10000) / 10000,
            Math.round(o.c.y * 10000) / 10000,
            Math.round(o.c.z * 10000) / 10000,
          ],
          halfExtentsM: [
            Math.max(0.004, Math.round(o.e[0] * 10000) / 10000),
            Math.max(0.004, Math.round(o.e[1] * 10000) / 10000),
            Math.max(0.004, Math.round(o.e[2] * 10000) / 10000),
          ],
          rot3x3,
          clearance: clr,
          isWorkpiece,
        });
      }
    };

    for (const ent of this.recipe.entities) {
      if (skip.has(ent.id)) continue;
      if (ent.kind === 'robot') continue; // Robots are checked dynamically via 4D link-capsule sweeps
      const rt = this.runtimeMap.get(ent.id);
      if (!rt) continue;

      const isWorkpiece = Boolean(workpieceEntityId && ent.id === workpieceEntityId);
      const clr = ent.clearance && typeof ent.clearance === 'object'
        ? {
            mode: ent.clearance.mode === 'override' ? 'override' : 'inherit',
            clearanceMm: ent.clearance.mode === 'override' ? Number(ent.clearance.clearanceMm) : null,
            note: String(ent.clearance.note || ''),
          }
        : { mode: 'inherit', clearanceMm: null, note: '' };

      if (ent.templateId === 'env_conveyor' && Array.isArray(rt.envMeta?.obstacleBoxes) && rt.envMeta.obstacleBoxes.length > 0) {
        const matWE = new THREE.Matrix4().multiplyMatrices(invRoot, rt.root.matrixWorld);
        for (let si = 0; si < rt.envMeta.obstacleBoxes.length; si++) {
          const seg = rt.envMeta.obstacleBoxes[si];
          const segMat = new THREE.Matrix4()
            .makeTranslation(seg.cx, seg.cy, seg.cz)
            .multiply(new THREE.Matrix4().makeRotationZ(seg.yawRad || 0));
          const matSegW = new THREE.Matrix4().multiplyMatrices(matWE, segMat);
          const pos = new THREE.Vector3();
          const q = new THREE.Quaternion();
          matSegW.decompose(pos, q, new THREE.Vector3());
          const pureR = new THREE.Matrix4().makeRotationFromQuaternion(q);
          const e = pureR.elements;
          obstacles.push({
            entityId: `${ent.id}_seg${si}`,
            name: ent.name,
            centerRobotM: [
              Math.round(pos.x * 10000) / 10000,
              Math.round(pos.y * 10000) / 10000,
              Math.round(pos.z * 10000) / 10000,
            ],
            halfExtentsM: [
              Math.max(0.008, Math.round(seg.sx * 0.5 * 10000) / 10000),
              Math.max(0.008, Math.round(seg.sy * 0.5 * 10000) / 10000),
              Math.max(0.008, Math.round(seg.sz * 0.5 * 10000) / 10000),
            ],
            rot3x3: [e[0], e[4], e[8], e[1], e[5], e[9], e[2], e[6], e[10]],
            clearance: clr,
            isWorkpiece: false,
          });
        }
        continue;
      }

      // Use exact per-mesh solid OBBs (preserving hollow interiors of constraint frames, CNC enclosures, racks, and concave products!)
      const col = collectEntityOBBsInFW(rt, invRoot);
      if (!col.empty) {
        pushObbList(ent, col.obbs, clr, isWorkpiece);
      }
    }
    return obstacles;
  }

  /**
   * Extracts active constraint frame interior AABB in World Frame F_W (if any).
   */
  extractWorldConstraintBox() {
    this.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
    for (const ent of this.recipe.entities) {
      if (ent.kind !== 'constraint_frame') continue;
      const rt = this.runtimeMap.get(ent.id);
      if (!rt) continue;
      const L = (Number(ent.params?.lengthMm) || 2400) / 1000;
      const W = (Number(ent.params?.widthMm) || 1800) / 1000;
      const H = (Number(ent.params?.heightMm) || 1600) / 1000;
      const gnd = (Number(ent.params?.groundClearanceMm) || 0) / 1000;
      const prof = (Number(ent.params?.profileMm) || 50) / 1000;
      const matWF = new THREE.Matrix4().multiplyMatrices(invRoot, rt.root.matrixWorld);
      const corners = [
        new THREE.Vector3(-L / 2 + prof, -W / 2 + prof, gnd + prof),
        new THREE.Vector3(L / 2 - prof, -W / 2 + prof, gnd + prof),
        new THREE.Vector3(-L / 2 + prof, W / 2 - prof, gnd + prof),
        new THREE.Vector3(L / 2 - prof, W / 2 - prof, gnd + prof),
        new THREE.Vector3(-L / 2 + prof, -W / 2 + prof, gnd + H - prof),
        new THREE.Vector3(L / 2 - prof, -W / 2 + prof, gnd + H - prof),
        new THREE.Vector3(-L / 2 + prof, W / 2 - prof, gnd + H - prof),
        new THREE.Vector3(L / 2 - prof, W / 2 - prof, gnd + H - prof),
      ];
      const box = new THREE.Box3();
      for (const c of corners) box.expandByPoint(c.applyMatrix4(matWF));
      return {
        minM: [box.min.x, box.min.y, box.min.z],
        maxM: [box.max.x, box.max.y, box.max.z],
        wallMarginM: 0.03,
      };
    }
    return null;
  }

  /* ==================== Pointer / Gizmo Interaction Hooks ==================== */

  handlePointerDown(raycaster, camera) {
    if (!this.rootGroup.visible) return false;
    const ent = this.getEntity(this.selectedEntityId);

    // 1. Check 6-way Constraint Frame Gizmo handles first
    if (ent && ent.kind === 'constraint_frame' && this.constraintGizmo.group.visible) {
      const hits = raycaster.intersectObjects(this.constraintGizmo.getPickMeshes(), false);
      if (hits.length > 0) {
        return this.constraintGizmo.beginDrag(hits[0], raycaster, camera, ent.params || {}, ent.poseMmDeg || [0, 0, 0, 0, 0, 0]);
      }
    }

    // 2. Check Entity XYZ Transform Gizmo
    if (ent && ent.kind !== 'constraint_frame' && this.entityGizmo.group.visible) {
      const hits = raycaster.intersectObjects(this.entityGizmo.getPickMeshes(), false);
      if (hits.length > 0) {
        return this.entityGizmo.beginDrag(hits[0], raycaster, camera, ent.poseMmDeg || [0, 0, 0, 0, 0, 0]);
      }
    }
    return false;
  }

  handlePointerMove(raycaster, shiftKey = false) {
    if (!this.rootGroup.visible) return false;
    const ent = this.getEntity(this.selectedEntityId);

    if (this.constraintGizmo.dragging && ent && ent.kind === 'constraint_frame') {
      const res = this.constraintGizmo.updateDrag(raycaster, shiftKey);
      if (res) {
        const prevParams = { ...(ent.params || {}) };
        const prevPose = [...(ent.poseMmDeg || [0, 0, 0, 0, 0, 0])];
        const movingIds = this._getSubtreeEntityIds(ent.id);
        const floorExempt = this._getFloorExemptEntityIds();
        const baseObbMap = this._collectAllEntityOBBs();
        const prevCheck = testMovingSetPenetration(movingIds, baseObbMap, floorExempt, CONTACT_EPS_M);

        const rebuildFrame = (paramsObj, poseArr) => {
          ent.params = paramsObj;
          ent.poseMmDeg = poseArr;
          const rt = this.runtimeMap.get(ent.id);
          if (!rt) return;
          this._applyPoseToObject(rt.root, ent.poseMmDeg);
          if (rt.envGroup) {
            rt.root.remove(rt.envGroup);
            this._disposeProceduralSubtree(rt.envGroup);
          }
          const rebuilt = buildEnvironmentElement('env_constraint_frame', ent.params);
          rebuilt.group.traverse((obj) => {
            if (obj.isMesh) obj.userData.sceneEntityId = ent.id;
          });
          rebuilt.group.userData.boundsM = rebuilt.meta?.boundsM || null;
          rt.root.add(rebuilt.group);
          rt.envGroup = rebuilt.group;
          rt.boundsMeta = rebuilt.meta?.boundsM || null;
        };

        rebuildFrame(res.params, res.poseMmDeg);
        const nextObbMap = this._updateSubsetOBBs(baseObbMap, movingIds);
        const nextCheck = testMovingSetPenetration(movingIds, nextObbMap, floorExempt, CONTACT_EPS_M);
        if (nextCheck.penetrated && !(prevCheck.penetrated && nextCheck.maxDepthM < prevCheck.maxDepthM - 1e-4)) {
          rebuildFrame(prevParams, prevPose);
          this._recordPenetrationBlock(ent.id, nextCheck.deepest);
        } else {
          this.lastPenetrationBlock = null;
        }
        this.auditAllPenetrations();
        this.syncSelectionVisuals();
        if (this.callbacks.onGizmoUpdated) {
          this.callbacks.onGizmoUpdated(ent, res);
        }
      }
      return true;
    }

    if (this.entityGizmo.dragging && ent) {
      const res = this.entityGizmo.updateDrag(raycaster, shiftKey);
      if (res) {
        this.setEntityPose(ent.id, res.poseMmDeg, { enforceNoPenetration: true });
        if (this.callbacks.onGizmoUpdated) {
          this.callbacks.onGizmoUpdated(ent, res);
        }
      }
      return true;
    }

    // Hover feedback on ConstraintFrameGizmo
    if (ent && ent.kind === 'constraint_frame' && this.constraintGizmo.group.visible) {
      const hits = raycaster.intersectObjects(this.constraintGizmo.getPickMeshes(), false);
      this.constraintGizmo.setHover(hits.length > 0 ? hits[0].object : null);
    }
    return false;
  }

  pickTaskPoint(raycaster) {
    if (!this.rootGroup.visible) return null;
    const targets = [];
    const ownerMap = new Map();
    for (const [eid, rt] of this.runtimeMap.entries()) {
      if (rt?.entity?.kind !== 'product' || !rt.taskOverlayGroup || !rt.taskOverlayGroup.visible) continue;
      rt.taskOverlayGroup.traverse((obj) => {
        if (obj.isMesh && obj.userData?.isTaskPointMarker) {
          targets.push(obj);
          ownerMap.set(obj, eid);
        }
      });
    }
    if (!targets.length) return null;
    const hits = raycaster.intersectObjects(targets, false);
    for (const h of hits) {
      const obj = h.object;
      let pointIndex = -1;
      if (obj.isInstancedMesh && typeof h.instanceId === 'number') {
        const mapArr = obj.userData?.taskPointIndices;
        if (Array.isArray(mapArr) && h.instanceId >= 0 && h.instanceId < mapArr.length) {
          pointIndex = mapArr[h.instanceId];
        }
      } else if (typeof obj.userData?.taskPointIndex === 'number') {
        pointIndex = obj.userData.taskPointIndex;
      }
      if (pointIndex >= 0) {
        return { entityId: ownerMap.get(obj) || null, pointIndex };
      }
    }
    return null;
  }

  handlePointerUp(raycaster, wasClick) {
    if (!this.rootGroup.visible) return false;
    if (this.constraintGizmo.dragging) {
      this.constraintGizmo.endDrag();
      return true;
    }
    if (this.entityGizmo.dragging) {
      this.entityGizmo.endDrag();
      return true;
    }
    if (!wasClick) return false;

    // 优先拾取产品上的 3D 标记点位（仅当宿主注册了 onTaskPointSelected 回调时启用）
    if (typeof this.callbacks.onTaskPointSelected === 'function') {
      const ptHit = this.pickTaskPoint(raycaster);
      if (ptHit) {
        this.callbacks.onTaskPointSelected(ptHit);
        return true;
      }
    }

    // Unified click-to-select any scene entity
    const hits = raycaster.intersectObjects(this.entitiesLayer.children, true);
    for (const h of hits) {
      const eid = h.object?.userData?.sceneEntityId;
      if (eid && this.runtimeMap.has(eid)) {
        this.selectEntity(eid);
        return true;
      }
    }
    return false;
  }

  updateFrame(dt) {
    if (!this.rootGroup.visible) return;
    this._elapsedSec += dt;

    if (this.playing && this.recipe.keyframes.length >= 2) {
      this.playTimeSec += dt;
      this.applyTimelineAt(this.playTimeSec, true);
      if (this.callbacks.onTimelineTick) {
        const maxT = Math.max(0.01, this.recipe.keyframes[this.recipe.keyframes.length - 1].timeSec);
        this.callbacks.onTimelineTick(this.playTimeSec % maxT, maxT);
      }
    }

    // Update dynamic Pick-and-Place choreography engine if active
    if (this.pickPlaceSim?.active) {
      this.pickPlaceSim.update(dt);
    }

    // Update attached tool VFX on all robots in scene
    for (const rt of this.runtimeMap.values()) {
      if (rt.toolVfx?.updateVfx) {
        rt.toolVfx.updateVfx(dt, this.toolJogActive, this._elapsedSec);
      }
    }
  }

  // ==================== Modeling Datums (拍照基点 / 定位基点 / 运动基准) ====================

  setDatumMarkersVisible(visible) {
    this.showDatumMarkers = Boolean(visible);
    this.datumsLayer.visible = this.showDatumMarkers;
  }

  /** Computes current key reference point of a motion entity in global F_W (mm). */
  computeEntityMarkerWorldMm(entityId) {
    const ent = this.getEntity(entityId);
    const rt = this.runtimeMap.get(entityId);
    if (!ent || !rt) return null;

    this.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.rootGroup.matrixWorld).invert();
    const pt = new THREE.Vector3();

    if (ent.kind === 'robot') {
      if (rt.toolMount) {
        const tcpOffM = this.resolveRobotPhysicalTcpOffsetM(ent, rt);
        pt.set(tcpOffM[0], tcpOffM[1], tcpOffM[2]);
        rt.toolMount.localToWorld(pt);
      } else {
        rt.root.getWorldPosition(pt);
      }
    } else if (ent.kind === 'external_axis') {
      if (ent.templateId === 'env_rotary_table' && rt.stationAnchors?.length > 0) {
        rt.stationAnchors[0].getWorldPosition(pt);
      } else if (rt.mountAnchor) {
        if (ent.templateId === 'env_positioner_1ax' || ent.templateId === 'env_positioner_2ax') {
          pt.set(0.18, 0, 0.04);
          rt.mountAnchor.localToWorld(pt);
        } else {
          rt.mountAnchor.getWorldPosition(pt);
        }
      } else {
        rt.root.getWorldPosition(pt);
      }
    } else if (ent.kind === 'environment' && ent.templateId === 'env_conveyor') {
      if (rt.mountAnchor) {
        rt.mountAnchor.getWorldPosition(pt);
      } else {
        rt.root.getWorldPosition(pt);
      }
    } else {
      rt.root.getWorldPosition(pt);
    }

    pt.applyMatrix4(invRoot);
    return [
      Math.round(pt.x * 10000) / 10,
      Math.round(pt.y * 10000) / 10,
      Math.round(pt.z * 10000) / 10,
    ];
  }

  /** Captures the current motion-axis state snapshot of a robot or movable element. */
  captureEntityMotionState(entityId) {
    const ent = this.getEntity(entityId);
    if (!ent || !isMotionEntity(ent)) return null;

    if (ent.kind === 'robot') {
      const spec = getRobotSpec(ent.templateId);
      const qDeg = (Array.isArray(ent.qDeg) && ent.qDeg.length === 6 ? ent.qDeg : spec.defaultQDeg)
        .map((v) => Math.round((Number(v) || 0) * 1000) / 1000);
      const state = { qDeg };
      const parentEnt = ent.parentId ? this.getEntity(ent.parentId) : null;
      if (parentEnt && parentEnt.kind === 'external_axis' && parentEnt.templateId === 'env_linear_rail') {
        state.railSMm = Math.round((Number(parentEnt.params?.sMm) || 0) * 100) / 100;
      }
      return state;
    }

    if (ent.kind === 'external_axis') {
      if (ent.templateId === 'env_linear_rail') {
        return { sMm: Math.round((Number(ent.params?.sMm) || 0) * 100) / 100 };
      }
      if (ent.templateId === 'env_positioner_2ax') {
        return {
          theta1Deg: Math.round((Number(ent.params?.theta1Deg) || 0) * 100) / 100,
          theta2Deg: Math.round((Number(ent.params?.theta2Deg) || 0) * 100) / 100,
        };
      }
      return { theta1Deg: Math.round((Number(ent.params?.theta1Deg) || 0) * 100) / 100 };
    }

    if (ent.kind === 'environment' && ent.templateId === 'env_conveyor') {
      return {
        workstationProgress: Math.round((Number(ent.params?.workstationProgress ?? 50)) * 100) / 100,
      };
    }

    return {};
  }

  /** Adds or updates a modeling datum on a motion entity and refreshes 3D target markers. */
  addOrUpdateEntityDatum(entityId, datumInput = {}) {
    const ent = this.getEntity(entityId);
    if (!ent || !isMotionEntity(ent)) return null;
    if (!Array.isArray(ent.modelingDatums)) ent.modelingDatums = [];

    const role = MODELING_DATUM_ROLES[datumInput.role] ? datumInput.role : 'locate';
    const roleLabel = MODELING_DATUM_ROLES[role].label;
    const rawName = String(datumInput.name || '').trim();
    const existingIdx = datumInput.id
      ? ent.modelingDatums.findIndex((d) => d.id === datumInput.id)
      : -1;

    const id = existingIdx >= 0
      ? ent.modelingDatums[existingIdx].id
      : (String(datumInput.id || `datum_${role}_${Date.now().toString(36).slice(-4)}_${ent.modelingDatums.length + 1}`)
          .replace(/[^A-Za-z0-9_-]/g, '_'));
    const name = rawName || `${roleLabel} #${ent.modelingDatums.length + 1}`;
    const state = datumInput.state && typeof datumInput.state === 'object'
      ? JSON.parse(JSON.stringify(datumInput.state))
      : this.captureEntityMotionState(entityId);
    const markerWorldMm = Array.isArray(datumInput.markerWorldMm) && datumInput.markerWorldMm.length === 3
      ? datumInput.markerWorldMm.map((v) => Math.round((Number(v) || 0) * 10) / 10)
      : this.computeEntityMarkerWorldMm(entityId);

    const record = {
      id,
      name,
      role,
      useAsPlanStart: Boolean(
        datumInput.useAsPlanStart !== undefined
          ? datumInput.useAsPlanStart
          : (existingIdx >= 0 ? ent.modelingDatums[existingIdx].useAsPlanStart : false)
      ),
      state: state || {},
      markerWorldMm: markerWorldMm || null,
      notes: String(datumInput.notes ?? (existingIdx >= 0 ? ent.modelingDatums[existingIdx].notes : '')),
    };

    if (record.useAsPlanStart && ent.kind === 'robot') {
      for (const d of ent.modelingDatums) {
        if (d.id !== id) d.useAsPlanStart = false;
      }
    }

    if (existingIdx >= 0) {
      ent.modelingDatums[existingIdx] = record;
    } else {
      ent.modelingDatums.push(record);
    }

    this.rebuildDatumMarkers();
    return record;
  }

  removeEntityDatum(entityId, datumId) {
    const ent = this.getEntity(entityId);
    if (!ent || !Array.isArray(ent.modelingDatums)) return false;
    const before = ent.modelingDatums.length;
    ent.modelingDatums = ent.modelingDatums.filter((d) => d.id !== datumId);
    if (ent.modelingDatums.length !== before) {
      this.rebuildDatumMarkers();
      return true;
    }
    return false;
  }

  /** Toggles which modeling datum is pinned as the robot's planning start/return reference. */
  setEntityPlanStartDatum(entityId, datumId) {
    const ent = this.getEntity(entityId);
    if (!ent || ent.kind !== 'robot' || !Array.isArray(ent.modelingDatums)) return null;
    let active = null;
    for (const d of ent.modelingDatums) {
      if (d.id === datumId) {
        d.useAsPlanStart = !d.useAsPlanStart;
        if (d.useAsPlanStart) active = d;
      } else {
        d.useAsPlanStart = false;
      }
    }
    this.rebuildDatumMarkers();
    return active;
  }

  getRobotPlanStartDatum(entityId) {
    const ent = this.getEntity(entityId);
    if (!ent || ent.kind !== 'robot' || !Array.isArray(ent.modelingDatums)) return null;
    return ent.modelingDatums.find((d) => d.useAsPlanStart) || null;
  }

  /** Drives a robot or movable element to the specified modeling datum (simulation mode, penetration-guarded). */
  async applyEntityDatum(entityId, datumId, { enforceNoPenetration = true } = {}) {
    const ent = this.getEntity(entityId);
    if (!ent || !Array.isArray(ent.modelingDatums)) {
      return { ok: false, reason: '实体或基点不存在' };
    }
    const datum = ent.modelingDatums.find((d) => d.id === datumId);
    if (!datum) return { ok: false, reason: '未找到指定建模基点' };
    const st = datum.state || {};

    if (ent.kind === 'robot') {
      if (st.railSMm !== undefined && ent.parentId) {
        const parentEnt = this.getEntity(ent.parentId);
        if (parentEnt && parentEnt.kind === 'external_axis' && parentEnt.templateId === 'env_linear_rail') {
          await this.updateEntityParams(parentEnt.id, { sMm: Number(st.railSMm) || 0 });
        }
      }
      if (Array.isArray(st.qDeg) && st.qDeg.length === 6) {
        this.setRobotJoints(entityId, st.qDeg, { enforceNoPenetration });
        if (this.lastPenetrationBlock && this.lastPenetrationBlock.entityId === entityId) {
          return {
            ok: false,
            blocked: true,
            reason: `定位至「${datum.name}」触发物理防穿透拦截（${this.lastPenetrationBlock.message || '检测到碰撞'}）`,
          };
        }
      }
      datum.markerWorldMm = this.computeEntityMarkerWorldMm(entityId);
      this.rebuildDatumMarkers();
      return { ok: true, datum };
    }

    if (ent.kind === 'external_axis') {
      const patch = {};
      if (st.sMm !== undefined) patch.sMm = Number(st.sMm) || 0;
      if (st.theta1Deg !== undefined) patch.theta1Deg = Number(st.theta1Deg) || 0;
      if (st.theta2Deg !== undefined) patch.theta2Deg = Number(st.theta2Deg) || 0;
      await this.updateEntityParams(entityId, patch);
      datum.markerWorldMm = this.computeEntityMarkerWorldMm(entityId);
      this.rebuildDatumMarkers();
      return { ok: true, datum };
    }

    if (ent.kind === 'environment' && ent.templateId === 'env_conveyor') {
      const pct = Math.max(0, Math.min(100, Number(st.workstationProgress ?? 50)));
      const res = this.updateConveyorWorkstationAnchor(entityId, pct, { enforceNoPenetration });
      if (ent.params) ent.params.workstationProgress = res.progressPct;
      else ent.params = { workstationProgress: res.progressPct };
      datum.markerWorldMm = this.computeEntityMarkerWorldMm(entityId);
      this.rebuildDatumMarkers();
      return { ok: !res.blocked, blocked: Boolean(res.blocked), datum };
    }

    return { ok: false, reason: '该实体不支持运动基点跳转' };
  }

  /** Rebuilds visual-only 3D target markers for all entity modeling datums in F_W. */
  rebuildDatumMarkers() {
    while (this.datumsLayer.children.length > 0) {
      const ch = this.datumsLayer.children.pop();
      this._disposeProceduralSubtree(ch);
    }
    this.datumsLayer.visible = this.showDatumMarkers;

    for (const ent of this.recipe.entities) {
      if (!Array.isArray(ent.modelingDatums) || ent.modelingDatums.length === 0) continue;
      const isSelectedEnt = ent.id === this.selectedEntityId;
      for (const datum of ent.modelingDatums) {
        const m = datum.markerWorldMm;
        if (!Array.isArray(m) || m.length !== 3 || !m.every((v) => Number.isFinite(Number(v)))) continue;

        const roleSpec = MODELING_DATUM_ROLES[datum.role] || MODELING_DATUM_ROLES.locate;
        const colorHex = roleSpec.colorHex;
        const scale = isSelectedEnt ? 1.0 : 0.72;
        const opacity = isSelectedEnt ? 0.94 : 0.45;

        const grp = new THREE.Group();
        grp.name = `datum_marker_${ent.id}_${datum.id}`;
        grp.position.set(Number(m[0]) / 1000, Number(m[1]) / 1000, Number(m[2]) / 1000);
        grp.userData.physicalRole = 'visual_effect';
        grp.userData.isNonCollidableVisual = true;

        // Core target sphere
        const core = new THREE.Mesh(
          new THREE.SphereGeometry(0.014 * scale, 12, 10),
          new THREE.MeshBasicMaterial({ color: colorHex, transparent: true, opacity })
        );
        // Horizontal reticle ring
        const ring = new THREE.Mesh(
          new THREE.RingGeometry(0.032 * scale, 0.042 * scale, 28),
          new THREE.MeshBasicMaterial({
            color: colorHex,
            transparent: true,
            opacity: opacity * 0.85,
            side: THREE.DoubleSide,
          })
        );
        // 3D crosshair axes
        const arm = 0.056 * scale;
        const crossGeo = new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(-arm, 0, 0), new THREE.Vector3(arm, 0, 0),
          new THREE.Vector3(0, -arm, 0), new THREE.Vector3(0, arm, 0),
          new THREE.Vector3(0, 0, -arm * 0.75), new THREE.Vector3(0, 0, arm * 0.75),
        ]);
        const cross = new THREE.LineSegments(
          crossGeo,
          new THREE.LineBasicMaterial({ color: colorHex, transparent: true, opacity })
        );
        grp.add(core, ring, cross);

        // Highlight outer halo when pinned as planning start datum
        if (datum.useAsPlanStart) {
          const halo = new THREE.Mesh(
            new THREE.RingGeometry(0.052 * scale, 0.062 * scale, 32),
            new THREE.MeshBasicMaterial({
              color: 0xffffff,
              transparent: true,
              opacity: isSelectedEnt ? 0.9 : 0.5,
              side: THREE.DoubleSide,
            })
          );
          grp.add(halo);
        }

        grp.traverse((node) => {
          node.userData.physicalRole = 'visual_effect';
          node.userData.isNonCollidableVisual = true;
        });
        this.datumsLayer.add(grp);
      }
    }
  }

  _disposeProceduralSubtree(obj) {
    if (!obj) return;
    obj.traverse((node) => {
      if (node.userData?.fromGlbCache || node.userData?.shared) return;
      if (node.geometry && typeof node.geometry.dispose === 'function') {
        node.geometry.dispose();
      }
      if (node.material) {
        if (Array.isArray(node.material)) {
          node.material.forEach((m) => m && typeof m.dispose === 'function' && m.dispose());
        } else if (typeof node.material.dispose === 'function') {
          node.material.dispose();
        }
      }
    });
  }
}
