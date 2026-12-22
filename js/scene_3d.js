import * as THREE from '../vendor/three/build/three.module.js';
import { OrbitControls } from '../vendor/three/examples/jsm/controls/OrbitControls.js';
import { GLTFLoader } from '../vendor/three/examples/jsm/loaders/GLTFLoader.js';
import { getRobotSpec, isTreeHumanoidSpec } from './robot_specs.js';
import { buildToolAssembly, buildEnvironmentElement } from './parametric_assets.js';
import { ConstraintFrameGizmo, measureConstraintFrameErrorMm } from './gizmo_3d.js';
import { PostureCellVisual, evaluatePostureCellLocal } from './posture_cell.js';
import { ProjectSceneEngine } from './project_scene.js';

const DEG2RAD = Math.PI / 180;
const MAX_POINTS = 2000;

/**
 * JiShen-PIADP Phase 1b · Unified Three.js Industrial Digital Twin Engine
 *
 * Highlights:
 *  - Single WebGLRenderer seamlessly reparented across Home / Products / Assets pages
 *  - Z-Up Engineering Coordinate System (matching ESTUN CAD & C++20 FK 1:1)
 *  - Strict cold-start blank workspace (`activeProduct = null`)
 *  - InstancedMesh rendering for 300-2000 waypoints at >= 60 fps (1 draw call per category)
 *  - Strict Two-Color Waypoint & Trajectory Visual Spec:
 *      Feasible / Cleared = Pass Green (#22C55E, 1.0x; Selected 1.45x)
 *      Warning / Collision / Anomaly = Alert Red (#EF4444, 1.25x; Selected 1.45x)
 *      3D `Pn` labels hidden by default (debug toggleable)
 */
export class PiadpScene3D {
  constructor(initialHostEl, callbacks = {}) {
    this.hostEl = initialHostEl;
    this.callbacks = callbacks;
    this.theme = 'dark';
    this.robotId = 'ier7_910_mi';
    this.stageMode = 'workspace'; // 'workspace' | 'product_floating' | 'asset_stage' | 'project_scene' | 'project_marking_isolated'
    this.markingEnabled = false;
    this.isolatedMarkingEnabled = false;
    this.showLabels = false;
    this.isolatedShowLabels = false;
    this.selectedPointIndex = -1;
    this.isolatedSelectedPointIndex = -1;
    this.points = [];
    this.isolatedPoints = [];
    this.trajectoryTcpPts = [];
    this.isolatedTrajectoryPts = [];

    this.glbCache = new Map();
    this.loader = new GLTFLoader();
    this.loader.setWithCredentials(true);

    // WebGL Renderer
    this.renderer = new THREE.WebGLRenderer({
      antialias: true,
      powerPreference: 'high-performance',
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.12;
    this.hostEl.appendChild(this.renderer.domElement);

    // Scene & Camera
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(42, 1.6, 0.03, 40);
    this.pipCamera = new THREE.PerspectiveCamera(42, 1.5, 0.05, 50);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.minDistance = 0.20;
    this.controls.maxDistance = 10.0;

    // Z-Up Engineering Root
    this.zUpRoot = new THREE.Group();
    this.zUpRoot.rotation.x = -Math.PI / 2;
    this.scene.add(this.zUpRoot);

    // Scene Groups
    this.floorGroup = new THREE.Group();
    this.mountGroup = new THREE.Group();
    this.workbenchGroup = new THREE.Group();
    this.robotRoot = new THREE.Group();
    this.humanoidOverlayGroup = new THREE.Group();
    this.humanoidOverlayGroup.visible = false;
    this.floatingBaseGroup = null;
    this._humanoidStabilityVisuals = null;
    this.arenaScaleMode = 'standard'; // 'standard' (10x10m) | 'yanshi_100m' (100x100m Olympic arena)
    this._projectHumanoidOverlayActive = false;
    this.followCameraEnabled = true;
    this._lastFollowBaseZUp = null;
    this.productRoot = new THREE.Group();
    this.pointsGroup = new THREE.Group();
    this.labelsGroup = new THREE.Group();
    this.floatingStageGroup = new THREE.Group();
    this.floatingStageGroup.visible = false;

    // Stage A: Pure Product Floating Inspection Stage (ZERO robots, benches, fixtures, or frames)
    this.productFloatingGroup = new THREE.Group();
    this.productFloatingGroup.visible = false;

    // Stage A: Project Page Independent Floating 3D Rotation Marking Stage (ZERO obstructing bodies)
    this.isolatedMarkingGroup = new THREE.Group();
    this.isolatedMarkingGroup.visible = false;

    this.zUpRoot.add(
      this.floorGroup,
      this.mountGroup,
      this.workbenchGroup,
      this.robotRoot,
      this.humanoidOverlayGroup,
      this.productRoot,
      this.pointsGroup,
      this.labelsGroup,
      this.floatingStageGroup,
      this.productFloatingGroup,
      this.isolatedMarkingGroup
    );

    // Phase 2: Floating Stage interactive state & Entity-Component Project Scene Engine
    this.floatingAutoRotate = false;
    this.productFloatingAutoRotate = false;
    this.floatingToolJogActive = false;
    this.floatingVfx = null;
    this.floatingAssetSpec = null;
    this.floatingConstraintParams = null;
    this.floatingEnvGroup = null;
    this.floatingRulerGroup = null;
    this.floatingEnvelopeGroup = null;
    this.floatingConstraintGizmo = new ConstraintFrameGizmo();
    this.floatingStageGroup.add(this.floatingConstraintGizmo.group);

    // Product floating & isolated marking runtime state
    this.productFloatingMeshRoot = null;
    this.productFloatingRulerGroup = null;
    this.productFloatingBBoxGroup = null;
    this.productFloatingRadius = 0.35;
    this.isolatedPivotGroup = null;
    this.isolatedProductMeshRoot = null;
    this.isolatedGhostGroup = null;
    this.isolatedPointsGroup = null;
    this.isolatedLabelsGroup = null;
    this.isolatedProductMeshes = [];
    this.isolatedCenterLocal = new THREE.Vector3();
    this.isolatedRadius = 0.35;
    this._isoNormPickMap = [];
    this._isoAnomPickMap = [];
    this._isoToken = 0;

    // Isolated marking bottom-right World Reference PiP state & scratch math
    this.pipControls = null;
    this._pipControlsEl = null;
    this._pipCameraInitialized = false;
    this.isolatedPipConfig = {
      enabled: false,
      syncView: false,
      productEntityId: null,
      primaryRobotId: null,
      viewportEl: null,
      markersEl: null,
      onSyncViewChanged: null,
    };
    this._pipMarkerEls = new Map();
    this._pipRenderSize = new THREE.Vector2();
    this._pipBox = new THREE.Box3();
    this._pipEntBox = new THREE.Box3();
    this._pipTarget = new THREE.Vector3();
    this._pipSize = new THREE.Vector3();
    this._pipDir = new THREE.Vector3();
    this._pipProj = new THREE.Vector3();
    this._pipQuatA = new THREE.Quaternion();
    this._pipQuatB = new THREE.Quaternion();

    this.projectScene = new ProjectSceneEngine(
      this.zUpRoot,
      (url) => this._loadGlbCached(url),
      {
        onSelectionChanged: (ent) => this.callbacks.onProjectEntitySelected?.(ent),
        onTaskPointSelected: (hit) => this.callbacks.onProjectTaskPointSelected?.(hit),
        onGizmoUpdated: (ent, info) => this.callbacks.onProjectGizmoUpdated?.(ent, info),
        onPenetrationBlocked: (block) => this.callbacks.onProjectPenetrationBlocked?.(block),
        onTimelineTick: (t, maxT) => this.callbacks.onProjectTimelineTick?.(t, maxT),
      }
    );

    this._lastFrameMs = performance.now();
    this._stageElapsedSec = 0;
    this._floatingToken = 0;

    this.jointGroups = [];
    this.toolMountGroup = null;
    this.productMeshes = [];
    this.productBounds = null;
    this.activeProductMeta = null;

    // Raycaster & scratch helpers (zero GC allocation during picking)
    this.raycaster = new THREE.Raycaster();
    this.pointerNdc = new THREE.Vector2();
    this._pointerDownPos = { x: 0, y: 0 };
    this._dummy = new THREE.Object3D();
    this._tmpVec = new THREE.Vector3();
    this._tmpMat4 = new THREE.Matrix4();
    this._normPickMap = [];
    this._anomPickMap = [];
    this._labelCache = new Map();

    // Live FPS tracking
    this._fpsFrames = 0;
    this._fpsWindowStart = performance.now();
    this.currentFps = 60;

    this._setupLights();
    this._setupFloor();
    this._setupPointAndTrajectoryVisuals();
    this._setupFloatingStageDecor();
    this._setupProductFloatingStage();
    this._setupIsolatedMarkingStage();
    this.setTheme('dark');
    this.loadRobot(this.robotId);
    this._bindPointerEvents();
    this.resize();
  }

  _setupLights() {
    this.hemiLight = new THREE.HemisphereLight(0xdce8ff, 0x1c2433, 0.95);
    this.scene.add(this.hemiLight);

    this.keyLight = new THREE.DirectionalLight(0xffffff, 1.45);
    this.keyLight.position.set(3.2, 4.8, 3.0);
    this.keyLight.castShadow = true;
    this.keyLight.shadow.mapSize.set(1024, 1024);
    this.keyLight.shadow.camera.near = 0.5;
    this.keyLight.shadow.camera.far = 14;
    const d = 2.4;
    this.keyLight.shadow.camera.left = -d;
    this.keyLight.shadow.camera.right = d;
    this.keyLight.shadow.camera.top = d;
    this.keyLight.shadow.camera.bottom = -d;
    this.scene.add(this.keyLight);
    this.scene.add(this.keyLight.target);

    this.fillLight = new THREE.DirectionalLight(0x93c5fd, 0.55);
    this.fillLight.position.set(-2.8, 2.2, -2.4);
    this.scene.add(this.fillLight);
  }

  _setupFloor() {
    // 1. Standard industrial workcell floor (10m x 10m)
    this.stdFloorGroup = new THREE.Group();
    const floorGeo = new THREE.PlaneGeometry(10, 10);
    this.floorMat = new THREE.MeshStandardMaterial({
      color: 0x161b24,
      roughness: 0.92,
      metalness: 0.08,
    });
    const floorMesh = new THREE.Mesh(floorGeo, this.floorMat);
    floorMesh.receiveShadow = true;
    this.stdFloorGroup.add(floorMesh);

    this.gridHelper = new THREE.GridHelper(6.0, 24, 0x334155, 0x1f2735);
    this.gridHelper.rotation.x = Math.PI / 2;
    this.gridHelper.position.z = 0.001;
    this.stdFloorGroup.add(this.gridHelper);

    const fwAxes = new THREE.AxesHelper(0.35);
    fwAxes.position.z = 0.003;
    this.stdFloorGroup.add(fwAxes);
    this.floorGroup.add(this.stdFloorGroup);

    // 2. YanShi01 100m x 100m Olympic Biomechanics World Arena ([-50m, +50m] x [-50m, +50m])
    this.arena100mGroup = new THREE.Group();
    this.arena100mGroup.visible = false;

    const arenaFloorGeo = new THREE.PlaneGeometry(100, 100);
    this.arenaFloorMat = new THREE.MeshStandardMaterial({
      color: 0x111722,
      roughness: 0.94,
      metalness: 0.05,
    });
    const arenaFloor = new THREE.Mesh(arenaFloorGeo, this.arenaFloorMat);
    arenaFloor.receiveShadow = true;
    this.arena100mGroup.add(arenaFloor);

    // 10m major world grid covering full 100m x 100m arena
    this.arenaMajorGrid = new THREE.GridHelper(100, 10, 0x3b82f6, 0x1e293b);
    this.arenaMajorGrid.rotation.x = Math.PI / 2;
    this.arenaMajorGrid.position.z = 0.0012;
    this.arena100mGroup.add(this.arenaMajorGrid);

    // 1m fine athletic calibration grid around origin (20m x 20m center zone)
    this.arenaFineGrid = new THREE.GridHelper(20, 20, 0x334155, 0x1a2434);
    this.arenaFineGrid.rotation.x = Math.PI / 2;
    this.arenaFineGrid.position.z = 0.0016;
    this.arena100mGroup.add(this.arenaFineGrid);

    // Olympic 3-lane athletic straightaway along +X (x in [-5m, +45m], width 3.6m)
    this.arenaTrackMat = new THREE.MeshStandardMaterial({
      color: 0x241a24,
      roughness: 0.88,
      metalness: 0.04,
    });
    const trackMesh = new THREE.Mesh(new THREE.PlaneGeometry(50, 3.6), this.arenaTrackMat);
    trackMesh.position.set(20.0, 0.0, 0.0020);
    trackMesh.receiveShadow = true;
    this.arena100mGroup.add(trackMesh);

    // Lane dividers (y = -1.8, -0.6, +0.6, +1.8) + start line (x = 0) + 5m distance ticks
    const lanePts = [];
    for (const ly of [-1.8, -0.6, 0.6, 1.8]) {
      lanePts.push(new THREE.Vector3(-5, ly, 0.0028), new THREE.Vector3(45, ly, 0.0028));
    }
    this.arena100mGroup.add(new THREE.LineSegments(
      new THREE.BufferGeometry().setFromPoints(lanePts),
      new THREE.LineBasicMaterial({ color: 0x94a3b8, transparent: true, opacity: 0.55 })
    ));

    // Emerald start line at x = 0
    this.arena100mGroup.add(new THREE.LineSegments(
      new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0, -1.8, 0.0032),
        new THREE.Vector3(0, 1.8, 0.0032),
      ]),
      new THREE.LineBasicMaterial({ color: 0x22c55e, transparent: true, opacity: 0.92 })
    ));

    // Distance gate markers along +X (1m..4m subtle, 5m..45m major)
    const tickPts = [];
    for (let x = 1; x <= 4; x += 1) {
      tickPts.push(new THREE.Vector3(x, -0.6, 0.0030), new THREE.Vector3(x, 0.6, 0.0030));
    }
    for (let x = 5; x <= 45; x += 5) {
      tickPts.push(new THREE.Vector3(x, -1.8, 0.0030), new THREE.Vector3(x, 1.8, 0.0030));
    }
    this.arena100mGroup.add(new THREE.LineSegments(
      new THREE.BufferGeometry().setFromPoints(tickPts),
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.62 })
    ));

    // 100m x 100m world perimeter boundary line at ±50m + corner safety beacons
    const borderPts = [
      new THREE.Vector3(-50, -50, 0.015),
      new THREE.Vector3(50, -50, 0.015),
      new THREE.Vector3(50, 50, 0.015),
      new THREE.Vector3(-50, 50, 0.015),
    ];
    this.arena100mGroup.add(new THREE.LineLoop(
      new THREE.BufferGeometry().setFromPoints(borderPts),
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.72 })
    ));
    const beaconGeo = new THREE.CylinderGeometry(0.18, 0.22, 1.6, 12);
    beaconGeo.rotateX(Math.PI / 2);
    const beaconMat = new THREE.MeshStandardMaterial({
      color: 0x38bdf8,
      emissive: 0x0284c7,
      emissiveIntensity: 0.45,
      roughness: 0.35,
    });
    for (const [bx, by] of [[-50, -50], [50, -50], [50, 50], [-50, 50]]) {
      const pole = new THREE.Mesh(beaconGeo, beaconMat);
      pole.position.set(bx, by, 0.8);
      this.arena100mGroup.add(pole);
    }

    const arenaAxes = new THREE.AxesHelper(0.65);
    arenaAxes.position.z = 0.004;
    this.arena100mGroup.add(arenaAxes);
    this.floorGroup.add(this.arena100mGroup);
  }

  /** Switches between standard 10x10m industrial cell and YanShi01 100x100m Olympic world arena. */
  setArenaScaleMode(mode) {
    const is100m = mode === 'yanshi_100m';
    this.arenaScaleMode = is100m ? 'yanshi_100m' : 'standard';
    if (this.stdFloorGroup) this.stdFloorGroup.visible = !is100m;
    if (this.arena100mGroup) this.arena100mGroup.visible = is100m;

    this.camera.far = is100m ? 260 : 40;
    this.camera.updateProjectionMatrix();
    this.controls.maxDistance = is100m ? 92.0 : 10.0;

    if (this.scene.fog && this.scene.fog.isFogExp2) {
      this.scene.fog.density = is100m
        ? (this.theme === 'light' ? 0.0045 : 0.0065)
        : (this.theme === 'light' ? 0.045 : 0.06);
    }

    const sd = is100m ? 4.2 : 2.4;
    this.keyLight.shadow.camera.left = -sd;
    this.keyLight.shadow.camera.right = sd;
    this.keyLight.shadow.camera.top = sd;
    this.keyLight.shadow.camera.bottom = -sd;
    this.keyLight.shadow.camera.far = is100m ? 24 : 14;
    this.keyLight.shadow.camera.updateProjectionMatrix();

    if (!is100m) {
      this._lastFollowBaseZUp = null;
      this.keyLight.position.set(3.2, 4.8, 3.0);
      this.keyLight.target.position.set(0, 0, 0);
      this.keyLight.target.updateMatrixWorld();
    }
  }

  setProjectHumanoidOverlayVisible(visible) {
    this._projectHumanoidOverlayActive = Boolean(visible);
    if (this.stageMode === 'project_scene') {
      this.humanoidOverlayGroup.visible = this._projectHumanoidOverlayActive;
    }
  }

  setFollowCameraEnabled(enabled) {
    this.followCameraEnabled = Boolean(enabled);
    if (!this.followCameraEnabled) {
      this._lastFollowBaseZUp = null;
    }
  }

  resetFollowCameraAnchor() {
    this._lastFollowBaseZUp = null;
  }

  frameYanShiCloseup(basePosZUp = [0, 0, 0.70]) {
    const bx = Number(basePosZUp?.[0] || 0);
    const by = Number(basePosZUp?.[1] || 0);
    const bz = Number(basePosZUp?.[2] || 0.70);
    // Z-up (x, y, z) -> Three.js world (x, z, -y)
    this.controls.target.set(bx, Math.max(0.45, bz), -by);
    this.camera.position.set(bx + 2.15, Math.max(1.2, bz + 0.75), -by + 1.95);
    this.controls.update();
    this._lastFollowBaseZUp = [bx, by, bz];
    this.keyLight.position.set(bx + 3.2, 4.8, -by + 3.0);
    this.keyLight.target.position.set(bx, 0, -by);
    this.keyLight.target.updateMatrixWorld();
  }

  frameArenaOverview() {
    this._lastFollowBaseZUp = null;
    this.controls.target.set(8.0, 0.0, 0.0);
    this.camera.position.set(-22.0, 32.0, 34.0);
    this.controls.update();
  }

  updateFollowCamera(basePosZUp) {
    if (!Array.isArray(basePosZUp) || basePosZUp.length < 3) return;
    const bx = Number(basePosZUp[0] || 0);
    const by = Number(basePosZUp[1] || 0);
    const bz = Number(basePosZUp[2] || 0);
    // Keep shadow camera centered on YanShi01 anywhere across the 100x100m arena
    this.keyLight.position.set(bx + 3.2, 4.8, -by + 3.0);
    this.keyLight.target.position.set(bx, 0, -by);
    this.keyLight.target.updateMatrixWorld();

    if (!this.followCameraEnabled) return;
    if (!this._lastFollowBaseZUp) {
      this._lastFollowBaseZUp = [bx, by, bz];
      return;
    }
    const dx = bx - this._lastFollowBaseZUp[0];
    const dy = by - this._lastFollowBaseZUp[1];
    this._lastFollowBaseZUp = [bx, by, bz];
    // Skip jump teleport spikes (e.g. reset to origin handled separately)
    if (Math.hypot(dx, dy) > 1.5) return;
    // Z-up (dx, dy, 0) -> Three.js world (dx, 0, -dy)
    this.controls.target.x += dx;
    this.controls.target.z -= dy;
    this.camera.position.x += dx;
    this.camera.position.z -= dy;
  }

  _setupPointAndTrajectoryVisuals() {
    const baseRad = 0.0026;
    const sphereGeo = new THREE.SphereGeometry(baseRad, 14, 12);

    // Strict Two-Color Policy: Feasible Green (#22C55E) / Warning Red (#EF4444)
    // 1. Feasible waypoints: Pass Green (#22C55E / Emissive #15803D, 1.0x)
    this.normalMat = new THREE.MeshStandardMaterial({
      color: 0x22c55e,
      emissive: 0x15803d,
      emissiveIntensity: 0.48,
      roughness: 0.3,
      metalness: 0.08,
      transparent: true,
      opacity: 0.72,
      depthWrite: false,
    });
    this.normalInstanced = new THREE.InstancedMesh(sphereGeo, this.normalMat, MAX_POINTS);
    this.normalInstanced.count = 0;
    this.normalInstanced.frustumCulled = false;
    this.pointsGroup.add(this.normalInstanced);

    // 2. Warning/Anomaly waypoints: Bright Red (#EF4444 / Emissive #B91C1C, 1.25x)
    this.anomalyMat = new THREE.MeshStandardMaterial({
      color: 0xef4444,
      emissive: 0xb91c1c,
      emissiveIntensity: 0.95,
      roughness: 0.3,
      metalness: 0.1,
    });
    this.anomalyInstanced = new THREE.InstancedMesh(sphereGeo, this.anomalyMat, MAX_POINTS);
    this.anomalyInstanced.count = 0;
    this.anomalyInstanced.frustumCulled = false;
    this.pointsGroup.add(this.anomalyInstanced);

    // 3. Selected waypoint: strictly green (feasible) or red (warning) at 1.45x + matching wireframe halo
    this.selectedMat = new THREE.MeshStandardMaterial({
      color: 0x22c55e,
      emissive: 0x15803d,
      emissiveIntensity: 0.95,
      roughness: 0.25,
      metalness: 0.12,
    });
    this.selectedMesh = new THREE.Mesh(sphereGeo, this.selectedMat);
    this.selectedMesh.scale.setScalar(1.45);
    this.selectedMesh.visible = false;
    this.pointsGroup.add(this.selectedMesh);

    // 4. Surface anchor pins (feasible green / warning red)
    const pinGeo = new THREE.SphereGeometry(0.0014, 8, 8);
    const pinMat = new THREE.MeshBasicMaterial({ color: 0x22c55e });
    this.anchorInstanced = new THREE.InstancedMesh(pinGeo, pinMat, MAX_POINTS);
    this.anchorInstanced.count = 0;
    this.anchorInstanced.frustumCulled = false;
    this.pointsGroup.add(this.anchorInstanced);

    const anomPinMat = new THREE.MeshBasicMaterial({ color: 0xef4444 });
    this.anomalyAnchorInstanced = new THREE.InstancedMesh(pinGeo, anomPinMat, MAX_POINTS);
    this.anomalyAnchorInstanced.count = 0;
    this.anomalyAnchorInstanced.frustumCulled = false;
    this.pointsGroup.add(this.anomalyAnchorInstanced);

    // 5. Stems connecting surface pins to TCP waypoints (green feasible / red warning)
    const stemGeo = new THREE.BufferGeometry();
    this.stemPositions = new Float32Array(MAX_POINTS * 2 * 3);
    stemGeo.setAttribute('position', new THREE.BufferAttribute(this.stemPositions, 3));
    stemGeo.setDrawRange(0, 0);
    this.stemLines = new THREE.LineSegments(
      stemGeo,
      new THREE.LineBasicMaterial({ color: 0x22c55e, transparent: true, opacity: 0.52 })
    );
    this.stemLines.frustumCulled = false;
    this.pointsGroup.add(this.stemLines);

    const anomStemGeo = new THREE.BufferGeometry();
    this.anomStemPositions = new Float32Array(MAX_POINTS * 2 * 3);
    anomStemGeo.setAttribute('position', new THREE.BufferAttribute(this.anomStemPositions, 3));
    anomStemGeo.setDrawRange(0, 0);
    this.anomalyStemLines = new THREE.LineSegments(
      anomStemGeo,
      new THREE.LineBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0.90 })
    );
    this.anomalyStemLines.frustumCulled = false;
    this.pointsGroup.add(this.anomalyStemLines);

    // 6. Trajectory lines: strict two-color green (#22C55E) / red (#EF4444) segments
    const trajGeo = new THREE.BufferGeometry();
    this.trajPositions = new Float32Array(MAX_POINTS * 2 * 3);
    trajGeo.setAttribute('position', new THREE.BufferAttribute(this.trajPositions, 3));
    trajGeo.setDrawRange(0, 0);
    this.trajectoryLine = new THREE.LineSegments(
      trajGeo,
      new THREE.LineBasicMaterial({ color: 0x22c55e, transparent: true, opacity: 0.95 })
    );
    this.trajectoryLine.frustumCulled = false;
    this.pointsGroup.add(this.trajectoryLine);

    const trajRedGeo = new THREE.BufferGeometry();
    this.trajRedPositions = new Float32Array(MAX_POINTS * 2 * 3);
    trajRedGeo.setAttribute('position', new THREE.BufferAttribute(this.trajRedPositions, 3));
    trajRedGeo.setDrawRange(0, 0);
    this.trajectoryRedLine = new THREE.LineSegments(
      trajRedGeo,
      new THREE.LineBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0.98 })
    );
    this.trajectoryRedLine.frustumCulled = false;
    this.pointsGroup.add(this.trajectoryRedLine);

    // 7. Marking hover reticle
    this.hoverRing = new THREE.Mesh(
      new THREE.RingGeometry(0.004, 0.007, 20),
      new THREE.MeshBasicMaterial({ color: 0x22c55e, side: THREE.DoubleSide, depthTest: false })
    );
    this.hoverRing.visible = false;
    this.hoverRing.renderOrder = 25;
    this.zUpRoot.add(this.hoverRing);
  }

  _setupFloatingStageDecor() {
    const innerRing = new THREE.Mesh(
      new THREE.RingGeometry(0.46, 0.48, 72),
      new THREE.MeshBasicMaterial({ color: 0x4c8df6, transparent: true, opacity: 0.42, side: THREE.DoubleSide })
    );
    innerRing.position.z = -0.02;
    const outerRing = new THREE.Mesh(
      new THREE.RingGeometry(0.54, 0.55, 72),
      new THREE.MeshBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.24, side: THREE.DoubleSide })
    );
    outerRing.position.z = -0.02;

    this.floatingRulerGroup = new THREE.Group();
    const rulerGrid = new THREE.GridHelper(3.0, 30, 0x38bdf8, 0x243044);
    rulerGrid.rotation.x = Math.PI / 2;
    rulerGrid.position.z = -0.025;
    this.floatingRulerGroup.add(rulerGrid);

    this.floatingEnvelopeGroup = new THREE.Group();
    this.floatingEnvelopeGroup.visible = false;

    this.floatingAssetRoot = new THREE.Group();
    this.floatingStageGroup.add(
      innerRing,
      outerRing,
      this.floatingRulerGroup,
      new THREE.AxesHelper(0.32),
      this.floatingAssetRoot,
      this.floatingEnvelopeGroup
    );
  }

  _setupProductFloatingStage() {
    this.productFloatingRulerGroup = new THREE.Group();
    const rulerGrid = new THREE.GridHelper(1.6, 16, 0x38bdf8, 0x243044);
    rulerGrid.rotation.x = Math.PI / 2;
    rulerGrid.position.z = -0.22;
    const haloRing = new THREE.Mesh(
      new THREE.RingGeometry(0.32, 0.335, 64),
      new THREE.MeshBasicMaterial({ color: 0x4c8df6, transparent: true, opacity: 0.32, side: THREE.DoubleSide })
    );
    haloRing.position.z = -0.218;
    this.productFloatingRulerGroup.add(rulerGrid, haloRing);

    this.productFloatingMeshRoot = new THREE.Group();
    this.productFloatingBBoxGroup = new THREE.Group();
    this.productFloatingBBoxGroup.visible = false;
    this.productFloatingAxes = new THREE.AxesHelper(0.18);

    this.productFloatingGroup.add(
      this.productFloatingRulerGroup,
      this.productFloatingMeshRoot,
      this.productFloatingBBoxGroup,
      this.productFloatingAxes
    );
  }

  _setupIsolatedMarkingStage() {
    this.isolatedPivotGroup = new THREE.Group();
    this.isolatedProductMeshRoot = new THREE.Group();
    this.isolatedGhostGroup = new THREE.Group();
    this.isolatedGhostGroup.visible = false;
    this.isolatedPointsGroup = new THREE.Group();
    this.isolatedLabelsGroup = new THREE.Group();
    this.isolatedLabelsGroup.visible = false;
    this.isolatedAxes = new THREE.AxesHelper(0.16);

    const sphereGeo = new THREE.SphereGeometry(0.0028, 14, 12);
    this.isoNormalMat = new THREE.MeshStandardMaterial({
      color: 0xffffff,
      emissive: 0x1e293b,
      emissiveIntensity: 0.35,
      roughness: 0.28,
      metalness: 0.12,
      transparent: true,
      opacity: 0.90,
    });
    this.isoNormalInstanced = new THREE.InstancedMesh(sphereGeo, this.isoNormalMat, MAX_POINTS);
    this.isoNormalInstanced.count = 0;
    this.isoNormalInstanced.frustumCulled = false;

    this.isoCheckedInstanced = new THREE.InstancedMesh(
      new THREE.SphereGeometry(0.0052, 10, 8),
      new THREE.MeshBasicMaterial({
        color: 0xfde047,
        wireframe: true,
        transparent: true,
        opacity: 0.92,
      }),
      MAX_POINTS
    );
    this.isoCheckedInstanced.count = 0;
    this.isoCheckedInstanced.frustumCulled = false;

    this.isoAnomalyInstanced = new THREE.InstancedMesh(sphereGeo, this.anomalyMat, MAX_POINTS);
    this.isoAnomalyInstanced.count = 0;
    this.isoAnomalyInstanced.frustumCulled = false;

    this.isoSelectedMat = new THREE.MeshStandardMaterial({
      color: 0x22c55e,
      emissive: 0x15803d,
      emissiveIntensity: 0.95,
      roughness: 0.25,
      metalness: 0.12,
    });
    this.isoSelectedMesh = new THREE.Mesh(sphereGeo, this.isoSelectedMat);
    this.isoSelectedMesh.scale.setScalar(1.45);
    this.isoSelectedMesh.visible = false;

    const pinGeo = new THREE.SphereGeometry(0.0016, 8, 8);
    const pinMat = new THREE.MeshBasicMaterial({ color: 0x22c55e });
    this.isoAnchorInstanced = new THREE.InstancedMesh(pinGeo, pinMat, MAX_POINTS);
    this.isoAnchorInstanced.count = 0;
    this.isoAnchorInstanced.frustumCulled = false;

    const isoAnomPinMat = new THREE.MeshBasicMaterial({ color: 0xef4444 });
    this.isoAnomalyAnchorInstanced = new THREE.InstancedMesh(pinGeo, isoAnomPinMat, MAX_POINTS);
    this.isoAnomalyAnchorInstanced.count = 0;
    this.isoAnomalyAnchorInstanced.frustumCulled = false;

    const stemGeo = new THREE.BufferGeometry();
    this.isoStemPositions = new Float32Array(MAX_POINTS * 2 * 3);
    stemGeo.setAttribute('position', new THREE.BufferAttribute(this.isoStemPositions, 3));
    stemGeo.setDrawRange(0, 0);
    this.isoStemLines = new THREE.LineSegments(
      stemGeo,
      new THREE.LineBasicMaterial({ color: 0x22c55e, transparent: true, opacity: 0.58 })
    );
    this.isoStemLines.frustumCulled = false;

    const customStemGeo = new THREE.BufferGeometry();
    this.isoCustomStemPositions = new Float32Array(MAX_POINTS * 2 * 3);
    customStemGeo.setAttribute('position', new THREE.BufferAttribute(this.isoCustomStemPositions, 3));
    customStemGeo.setDrawRange(0, 0);
    // Strict two-color: red stems for anomaly/warning points
    this.isoCustomStemLines = new THREE.LineSegments(
      customStemGeo,
      new THREE.LineBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0.92 })
    );
    this.isoCustomStemLines.frustumCulled = false;

    // Ghost reference line showing original surface normal of selected point during/after drag
    const origNormGeo = new THREE.BufferGeometry();
    this.isoOrigNormPositions = new Float32Array(6);
    origNormGeo.setAttribute('position', new THREE.BufferAttribute(this.isoOrigNormPositions, 3));
    this.isoOrigNormalGhost = new THREE.Line(
      origNormGeo,
      new THREE.LineBasicMaterial({ color: 0x94a3b8, transparent: true, opacity: 0.55 })
    );
    this.isoOrigNormalGhost.visible = false;
    this.isoOrigNormalGhost.frustumCulled = false;

    // Interactive Constant-Radius Spherical Tip Drag Gizmo (strict green/red status tint)
    this.isoDragHandleMesh = new THREE.Group();
    this._isoDragHandleBallMat = new THREE.MeshStandardMaterial({
      color: 0x22c55e,
      emissive: 0x15803d,
      emissiveIntensity: 0.95,
      roughness: 0.25,
      metalness: 0.15,
    });
    this._isoDragHandleHaloMat = new THREE.MeshBasicMaterial({
      color: 0x22c55e,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.85,
    });
    const handleBall = new THREE.Mesh(
      new THREE.SphereGeometry(0.0056, 18, 14),
      this._isoDragHandleBallMat
    );
    const handleHalo = new THREE.Mesh(
      new THREE.RingGeometry(0.0074, 0.0094, 24),
      this._isoDragHandleHaloMat
    );
    this.isoDragHandleMesh.add(handleBall, handleHalo);
    this.isoDragHandleMesh.visible = false;
    this.isoDragHandleMesh.renderOrder = 30;

    this.isoDragHandleProxy = new THREE.Mesh(
      new THREE.SphereGeometry(0.0145, 12, 10),
      new THREE.MeshBasicMaterial({ visible: false })
    );
    this.isoDragHandleProxy.visible = false;

    this.isoDragGuideSphere = new THREE.Mesh(
      new THREE.SphereGeometry(1.0, 22, 14),
      new THREE.MeshBasicMaterial({
        color: 0x22c55e,
        wireframe: true,
        transparent: true,
        opacity: 0.17,
        depthWrite: false,
      })
    );
    this.isoDragGuideSphere.visible = false;
    this._isoDragState = null;

    const trajGeo = new THREE.BufferGeometry();
    this.isoTrajPositions = new Float32Array(MAX_POINTS * 2 * 3);
    trajGeo.setAttribute('position', new THREE.BufferAttribute(this.isoTrajPositions, 3));
    trajGeo.setDrawRange(0, 0);
    this.isoTrajectoryLine = new THREE.LineSegments(
      trajGeo,
      new THREE.LineBasicMaterial({ color: 0x22c55e, transparent: true, opacity: 0.96 })
    );
    this.isoTrajectoryLine.frustumCulled = false;

    const trajRedGeo = new THREE.BufferGeometry();
    this.isoTrajRedPositions = new Float32Array(MAX_POINTS * 2 * 3);
    trajRedGeo.setAttribute('position', new THREE.BufferAttribute(this.isoTrajRedPositions, 3));
    trajRedGeo.setDrawRange(0, 0);
    this.isoTrajectoryRedLine = new THREE.LineSegments(
      trajRedGeo,
      new THREE.LineBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0.98 })
    );
    this.isoTrajectoryRedLine.frustumCulled = false;

    this.isolatedHoverRing = new THREE.Mesh(
      new THREE.RingGeometry(0.0038, 0.0068, 24),
      new THREE.MeshBasicMaterial({ color: 0x22c55e, side: THREE.DoubleSide, depthTest: false })
    );
    this.isolatedHoverRing.visible = false;
    this.isolatedHoverRing.renderOrder = 26;

    this.isoRuntimeCollisionGroup = new THREE.Group();
    this.isoRuntimeCollisionGroup.name = 'iso_runtime_collision_group';

    this.isolatedPointsGroup.add(
      this.isoNormalInstanced,
      this.isoCheckedInstanced,
      this.isoAnomalyInstanced,
      this.isoSelectedMesh,
      this.isoAnchorInstanced,
      this.isoAnomalyAnchorInstanced,
      this.isoStemLines,
      this.isoCustomStemLines,
      this.isoOrigNormalGhost,
      this.isoDragHandleMesh,
      this.isoDragHandleProxy,
      this.isoDragGuideSphere,
      this.isoTrajectoryLine,
      this.isoTrajectoryRedLine,
      this.isoRuntimeCollisionGroup
    );

    this.isolatedPivotGroup.add(
      this.isolatedProductMeshRoot,
      this.isolatedAxes,
      this.isolatedGhostGroup,
      this.isolatedPointsGroup,
      this.isolatedLabelsGroup,
      this.isolatedHoverRing
    );

    this.isolatedMarkingGroup.add(this.isolatedPivotGroup);
  }

  setTheme(theme) {
    this.theme = theme === 'light' ? 'light' : 'dark';
    const is100m = this.arenaScaleMode === 'yanshi_100m';
    if (this.theme === 'light') {
      this.scene.background = new THREE.Color(0xeef2f7);
      this.scene.fog = new THREE.FogExp2(0xeef2f7, is100m ? 0.0045 : 0.045);
      this.floorMat.color.setHex(0xe2e8f0);
      if (this.arenaFloorMat) this.arenaFloorMat.color.setHex(0xdce4f0);
      if (this.arenaTrackMat) this.arenaTrackMat.color.setHex(0xcbd5e1);
      this.hemiLight.intensity = 1.15;
      this.renderer.toneMappingExposure = 1.04;
    } else {
      this.scene.background = new THREE.Color(0x141821);
      this.scene.fog = new THREE.FogExp2(0x141821, is100m ? 0.0065 : 0.06);
      this.floorMat.color.setHex(0x161b24);
      if (this.arenaFloorMat) this.arenaFloorMat.color.setHex(0x111722);
      if (this.arenaTrackMat) this.arenaTrackMat.color.setHex(0x241a24);
      this.hemiLight.intensity = 0.95;
      this.renderer.toneMappingExposure = 1.14;
    }
  }

  reparentTo(newHostEl) {
    if (!newHostEl || newHostEl === this.hostEl) {
      this.resize();
      return;
    }
    this.hostEl = newHostEl;
    newHostEl.appendChild(this.renderer.domElement);
    this.resize();
  }

  resize() {
    if (!this.hostEl) return;
    const w = Math.max(240, this.hostEl.clientWidth);
    const h = Math.max(200, this.hostEl.clientHeight);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h, false);
  }

  setStageMode(mode, assetKey = null) {
    // Normalize legacy mode name 'product_studio' -> 'product_floating'
    const resolved = mode === 'product_studio' ? 'product_floating' : mode;
    this.stageMode = resolved;

    const isWorkspace = resolved === 'workspace';
    const isProductFloating = resolved === 'product_floating';
    const isAssetStage = resolved === 'asset_stage';
    const isProjectScene = resolved === 'project_scene';
    const isIsolatedMarking = resolved === 'project_marking_isolated';

    // Strict physical isolation: Product Page & Isolated Marking show ZERO robots, pedestals, workbenches, or floor!
    this.floorGroup.visible = isWorkspace || isProjectScene;
    this.mountGroup.visible = isWorkspace;
    this.workbenchGroup.visible = isWorkspace;
    this.robotRoot.visible = isWorkspace;
    this.humanoidOverlayGroup.visible =
      (isWorkspace && isTreeHumanoidSpec(getRobotSpec(this.robotId))) ||
      (isProjectScene && this._projectHumanoidOverlayActive);
    this.productRoot.visible = isWorkspace;
    this.pointsGroup.visible = isWorkspace;
    this.labelsGroup.visible = isWorkspace && this.showLabels;
    this.productFloatingGroup.visible = isProductFloating;
    this.floatingStageGroup.visible = isAssetStage;
    this.projectScene.setVisible(isProjectScene);
    this.isolatedMarkingGroup.visible = isIsolatedMarking;

    if (!isIsolatedMarking) {
      this.isolatedHoverRing.visible = false;
    }
    if (!isWorkspace) {
      this.hoverRing.visible = false;
    }

    if (isAssetStage && assetKey) {
      this.showFloatingAsset(assetKey);
    } else if (isProjectScene) {
      this.camera.position.set(3.4, 2.75, 3.35);
      this.controls.target.set(0.2, 0.85, 0.0);
      this.controls.update();
    } else if (isProductFloating) {
      this.focusOnProduct();
    } else if (isIsolatedMarking) {
      this.focusOnIsolatedProduct();
    } else if (isWorkspace) {
      this.resetCamera();
    }
  }

  setProductFloatingOptions({ autoRotate, showRuler, showBBox } = {}) {
    if (autoRotate !== undefined) this.productFloatingAutoRotate = Boolean(autoRotate);
    if (showRuler !== undefined && this.productFloatingRulerGroup) {
      this.productFloatingRulerGroup.visible = Boolean(showRuler);
    }
    if (showBBox !== undefined && this.productFloatingBBoxGroup) {
      this.productFloatingBBoxGroup.visible = Boolean(showBBox);
    }
  }

  setOrbitViewPreset(preset, radiusHint = null) {
    const t = this.controls.target.clone();
    const curDist = this.camera.position.distanceTo(t);
    const dist = Math.max(0.26, radiusHint ? radiusHint * 2.45 : curDist);
    // Remember Three.js scene is Y-up while zUpRoot rotates -90 deg around X:
    // Engineering +X = World +X, Engineering +Y = World -Z, Engineering +Z = World +Y
    if (preset === 'front') {
      this.camera.position.set(t.x, t.y, t.z + dist);
    } else if (preset === 'back') {
      this.camera.position.set(t.x, t.y, t.z - dist);
    } else if (preset === 'side') {
      this.camera.position.set(t.x + dist, t.y, t.z);
    } else if (preset === 'top') {
      this.camera.position.set(t.x + 0.005, t.y + dist, t.z + 0.005);
    } else if (preset === 'bottom') {
      this.camera.position.set(t.x + 0.005, t.y - dist, t.z + 0.005);
    } else {
      this.camera.position.set(t.x + dist * 0.62, t.y + dist * 0.54, t.z + dist * 0.62);
    }
    this.controls.update();
  }

  setFloatingStageOptions({ autoRotate, showRuler, showEnvelope, toolJog } = {}) {
    if (autoRotate !== undefined) this.floatingAutoRotate = Boolean(autoRotate);
    if (showRuler !== undefined && this.floatingRulerGroup) {
      this.floatingRulerGroup.visible = Boolean(showRuler);
    }
    if (showEnvelope !== undefined && this.floatingEnvelopeGroup) {
      this.floatingEnvelopeGroup.visible = Boolean(showEnvelope);
    }
    if (toolJog !== undefined) this.floatingToolJogActive = Boolean(toolJog);
  }

  setFloatingViewPreset(preset) {
    const t = this.controls.target.clone();
    const dist = Math.max(0.55, this.camera.position.distanceTo(t));
    if (preset === 'front') {
      this.camera.position.set(t.x + dist, t.y, t.z);
    } else if (preset === 'side') {
      this.camera.position.set(t.x, t.y, t.z + dist);
    } else if (preset === 'top') {
      this.camera.position.set(t.x + 0.01, t.y + dist, t.z);
    } else {
      this.camera.position.set(t.x + dist * 0.62, t.y + dist * 0.52, t.z + dist * 0.62);
    }
    this.controls.update();
  }

  /**
   * Renders any Robot, Parametric End-Effector Tool (with live Jog VFX), or
   * 6-Category Discrete Manufacturing Environment inside the Floating Inspection Stage.
   */
  async showFloatingInspectionItem({ kind, id, params = {}, showPostureCell = true, keepCamera = false }) {
    const token = ++this._floatingToken;
    this._clearGroup(this.floatingAssetRoot, true);
    this._clearGroup(this.floatingEnvelopeGroup, true);
    this.floatingAssetRoot.rotation.set(0, 0, 0);
    this.floatingVfx = null;
    this.floatingEnvGroup = null;
    this.floatingConstraintParams = null;
    this.floatingConstraintGizmo.group.visible = false;
    this.floatingAssetSpec = { kind, id, params: { ...params } };

    if (kind === 'tool') {
      const flyGlb = id === 'vision_2d_fly'
        ? await this._loadGlbCached('/api/library/robots/ier7_910_mi/fly_vision_tool.glb')
        : null;
      if (token !== this._floatingToken) return null;
      const built = buildToolAssembly(id, params, { flyGlbClone: flyGlb, showTestBed: true });
      // Elevate tool so flange sits cleanly at Z = 0.36 m with VFX projecting down toward Z = 0
      built.group.position.set(0, 0, 0.36);
      this.floatingAssetRoot.add(built.group);
      this.floatingVfx = built;
      this._buildFloatingEnvelope(built.group);
      if (!keepCamera) {
        if (id === 'vision_2d_fly') {
          this.camera.position.set(0.56, 0.42, 0.52);
          this.controls.target.set(0.11, 0.25, 0);
        } else {
          this.camera.position.set(0.56, 0.42, 0.56);
          this.controls.target.set(0, 0.22, 0);
        }
        this.controls.update();
      }
      return { tcpLocalM: built.tcpLocalM };
    }

    if (kind === 'environment') {
      const built = buildEnvironmentElement(id, params);
      built.group.userData.boundsM = built.meta?.boundsM || null;
      this.floatingAssetRoot.add(built.group);
      this.floatingEnvGroup = built.group;
      this._buildFloatingEnvelope(built.group);

      if (id === 'env_constraint_frame') {
        this.floatingConstraintParams = { ...params };
        this.floatingConstraintGizmo.syncToParams(this.floatingConstraintParams);
        this.floatingConstraintGizmo.group.visible = true;
      }

      if (!keepCamera) {
        const box = new THREE.Box3().setFromObject(built.group);
        const size = box.getSize(new THREE.Vector3());
        const center = box.getCenter(new THREE.Vector3());
        const radius = Math.max(0.55, size.length() * 0.65);
        this.controls.target.set(center.x, center.y, center.z);
        this.camera.position.set(center.x + radius * 1.15, center.y + radius * 0.85, center.z + radius * 1.15);
        this.controls.update();
      }
      const syncErr = id === 'env_constraint_frame'
        ? measureConstraintFrameErrorMm(built.group, params)
        : null;
      return { meta: built.meta, syncErr };
    }

    // Default: Robot inspection (with PostureCell comfort zone option for 6-axis arms)
    const spec = getRobotSpec(id || 'ier7_910_mi');
    const grp = new THREE.Group();
    const qDeg = Array.isArray(params.qDeg) ? params.qDeg : spec.defaultQDeg;

    if (isTreeHumanoidSpec(spec)) {
      const baseGrp = new THREE.Group();
      baseGrp.position.set(0, 0, spec.baseZ || 0.7066);
      grp.add(baseGrp);
      const linkMap = new Map();
      const loaded = await Promise.all(spec.links.map((cfg) => this._loadGlbCached(cfg.glb)));
      if (token !== this._floatingToken) return null;
      for (let i = 0; i < spec.links.length; i++) {
        const cfg = spec.links[i];
        const parentObj = cfg.parent ? (linkMap.get(cfg.parent) || baseGrp) : baseGrp;
        const off = new THREE.Group();
        off.position.set(cfg.parentXyz[0], cfg.parentXyz[1], cfg.parentXyz[2]);
        if (Array.isArray(cfg.parentRpy)) {
          off.rotation.order = 'ZYX';
          off.rotation.set(cfg.parentRpy[0] || 0, cfg.parentRpy[1] || 0, cfg.parentRpy[2] || 0);
        }
        parentObj.add(off);
        const rot = new THREE.Group();
        off.add(rot);
        if (cfg.axis && cfg.sdkIndex !== null && cfg.sdkIndex !== undefined) {
          const q = Number(qDeg[cfg.sdkIndex] || 0) * DEG2RAD;
          rot.rotation.set(cfg.axis[0] * q, cfg.axis[1] * q, cfg.axis[2] * q);
        }
        const glb = loaded[i];
        if (glb) rot.add(glb.clone(true));
        linkMap.set(cfg.name, rot);
      }
      grp.scale.setScalar(0.95);
      this.floatingAssetRoot.add(grp);
      this._buildFloatingEnvelope(grp);
      if (!keepCamera) {
        this.camera.position.set(1.52, 1.12, 1.48);
        this.controls.target.set(0, 0.62, 0);
        this.controls.update();
      }
      return { robotId: spec.id };
    }

    let parent = grp;
    for (let i = 0; i < spec.links.length; i++) {
      const cfg = spec.links[i];
      const off = new THREE.Group();
      off.position.set(cfg.parentXyz[0], cfg.parentXyz[1], cfg.parentXyz[2]);
      parent.add(off);
      const glb = await this._loadGlbCached(cfg.glb);
      if (token !== this._floatingToken) return null;
      if (glb) off.add(glb.clone(true));
      if (cfg.axis) {
        const q = (qDeg[i - 1] || 0) * DEG2RAD;
        if (cfg.axis[0]) off.rotation.x = q;
        if (cfg.axis[1]) off.rotation.y = q;
        if (cfg.axis[2]) off.rotation.z = q;
      }
      parent = off;
    }
    if (spec.toolGlb) {
      const toolGlb = await this._loadGlbCached(spec.toolGlb);
      if (token !== this._floatingToken) return null;
      if (toolGlb) parent.add(toolGlb.clone(true));
    }
    if (showPostureCell) {
      const pc = new PostureCellVisual(spec);
      pc.updateFromMetrics(evaluatePostureCellLocal(spec, qDeg, spec.tcpOffsetM));
      grp.add(pc.group);
    }
    const scale = spec.id === 'ier12_2000_hw' ? 0.58 : 0.92;
    grp.scale.setScalar(scale);
    this.floatingAssetRoot.add(grp);
    this._buildFloatingEnvelope(grp);
    if (!keepCamera) {
      this.camera.position.set(1.42, 1.12, 1.42);
      this.controls.target.set(0, 0.52, 0);
      this.controls.update();
    }
    return { robotId: spec.id };
  }

  _buildFloatingEnvelope(targetObj) {
    this._clearGroup(this.floatingEnvelopeGroup);
    this.floatingStageGroup.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(targetObj);
    if (box.isEmpty()) return;
    const invStage = new THREE.Matrix4().copy(this.floatingStageGroup.matrixWorld).invert();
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
    for (const c of corners) localBox.expandByPoint(c.applyMatrix4(invStage));
    const size = localBox.getSize(new THREE.Vector3());
    const center = localBox.getCenter(new THREE.Vector3());
    const wire = new THREE.LineSegments(
      new THREE.EdgesGeometry(new THREE.BoxGeometry(size.x, size.y, size.z)),
      new THREE.LineBasicMaterial({ color: 0xfacc15, transparent: true, opacity: 0.72 })
    );
    wire.position.copy(center);
    this.floatingEnvelopeGroup.add(wire);
  }

  async showFloatingAsset(assetKey) {
    const key = String(assetKey || 'ier7_910_mi');
    if (key === 'fly_vision_tool') {
      return this.showFloatingInspectionItem({ kind: 'tool', id: 'vision_2d_fly' });
    }
    return this.showFloatingInspectionItem({ kind: 'robot', id: key });
  }

  async loadRobot(robotId) {
    this.robotId = robotId;
    const spec = getRobotSpec(robotId);

    this._buildMountAndWorkbench(spec);
    this._clearGroup(this.robotRoot);
    this.jointGroups = [];
    this.floatingBaseGroup = null;

    if (isTreeHumanoidSpec(spec)) {
      const baseGroup = new THREE.Group();
      baseGroup.name = 'floating_base_link';
      baseGroup.position.set(0, 0, spec.baseZ || 0.7066);
      this.robotRoot.add(baseGroup);
      this.floatingBaseGroup = baseGroup;

      const linkMap = new Map();
      const dof = spec.dof || 23;
      this.jointGroups = new Array(dof).fill(null);

      for (const cfg of spec.links) {
        const parentObj = cfg.parent ? (linkMap.get(cfg.parent) || baseGroup) : baseGroup;
        const off = new THREE.Group();
        off.name = `off_${cfg.name}`;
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
          this.jointGroups[cfg.sdkIndex] = { group: rot, axis: cfg.axis, name: cfg.joint };
        }
        linkMap.set(cfg.name, rot);
      }

      this.toolMountGroup = new THREE.Group();
      this._ensureHumanoidStabilityOverlay();
      this.humanoidOverlayGroup.visible = this.stageMode === 'workspace';
      this.setJointsDeg(spec.defaultQDeg);
      this.resetCamera();

      await Promise.all(
        spec.links.map(async (cfg) => {
          const glb = await this._loadGlbCached(cfg.glb);
          if (!glb || this.robotId !== robotId) return;
          const target = linkMap.get(cfg.name);
          if (target) target.add(glb.clone(true));
        })
      );
      return;
    }

    this.humanoidOverlayGroup.visible = false;
    const baseGroup = new THREE.Group();
    baseGroup.position.set(0, 0, spec.baseZ);
    this.robotRoot.add(baseGroup);

    let parent = baseGroup;
    for (let i = 1; i <= 6; i++) {
      const cfg = spec.links[i];
      const off = new THREE.Group();
      off.position.set(cfg.parentXyz[0], cfg.parentXyz[1], cfg.parentXyz[2]);
      parent.add(off);
      const rot = new THREE.Group();
      rot.name = cfg.joint;
      off.add(rot);
      this.jointGroups.push({ group: rot, axis: cfg.axis });
      parent = rot;
    }

    this.toolMountGroup = new THREE.Group();
    parent.add(this.toolMountGroup);

    this.setJointsDeg(spec.defaultQDeg);
    this.resetCamera();

    // Load all link GLBs concurrently
    await Promise.all(
      spec.links.map(async (cfg, idx) => {
        const glb = await this._loadGlbCached(cfg.glb);
        if (!glb || this.robotId !== robotId) return;
        const target = idx === 0 ? baseGroup : this.jointGroups[idx - 1].group;
        target.add(glb.clone(true));
      })
    );

    if (spec.toolGlb && this.robotId === robotId) {
      const tool = await this._loadGlbCached(spec.toolGlb);
      if (tool && this.robotId === robotId) {
        this.toolMountGroup.add(tool.clone(true));
      }
    }
  }

  _buildMountAndWorkbench(spec) {
    this._clearGroup(this.mountGroup);
    this._clearGroup(this.workbenchGroup);

    // Floating-base humanoid stands directly on true z=0 physics ground (no pedestal/workbench)
    if (isTreeHumanoidSpec(spec) || !spec.workbench) {
      const ringGeo = new THREE.RingGeometry(0.42, 0.435, 64);
      const ringMat = new THREE.MeshBasicMaterial({
        color: 0x38bdf8,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.42,
      });
      const ring = new THREE.Mesh(ringGeo, ringMat);
      ring.position.set(0, 0, 0.0012);
      const axisCross = new THREE.AxesHelper(0.32);
      axisCross.position.set(0, 0, 0.002);
      this.mountGroup.add(ring, axisCross);
      return;
    }

    const steelMat = new THREE.MeshStandardMaterial({ color: 0x263142, metalness: 0.72, roughness: 0.42 });
    const plateMat = new THREE.MeshStandardMaterial({ color: 0x3b485e, metalness: 0.78, roughness: 0.34 });

    if (spec.pedestalHeightM > 0.05) {
      const H = spec.pedestalHeightM;
      const foot = new THREE.Mesh(new THREE.BoxGeometry(0.48, 0.48, 0.025), plateMat);
      foot.position.set(0, 0, 0.0125);
      foot.castShadow = true;
      foot.receiveShadow = true;
      const col = new THREE.Mesh(new THREE.BoxGeometry(0.32, 0.32, H - 0.05), steelMat);
      col.position.set(0, 0, 0.025 + (H - 0.05) * 0.5);
      col.castShadow = true;
      col.receiveShadow = true;
      const top = new THREE.Mesh(new THREE.BoxGeometry(0.40, 0.40, 0.025), plateMat);
      top.position.set(0, 0, H - 0.0125);
      top.castShadow = true;
      top.receiveShadow = true;
      this.mountGroup.add(foot, col, top);
    } else {
      const plate = new THREE.Mesh(new THREE.BoxGeometry(0.74, 0.74, 0.025), plateMat);
      plate.position.set(-0.04, 0, 0.0125);
      plate.receiveShadow = true;
      this.mountGroup.add(plate);
    }

    // Workbench table (pure clean industrial table — NO product preloaded!)
    const wb = spec.workbench;
    const topThick = 0.036;
    const tableTop = new THREE.Mesh(
      new THREE.BoxGeometry(wb.sizeX, wb.sizeY, topThick),
      new THREE.MeshStandardMaterial({ color: 0x2b3444, metalness: 0.45, roughness: 0.55 })
    );
    tableTop.position.set(wb.centerX, wb.centerY, wb.topZ - topThick * 0.5);
    tableTop.receiveShadow = true;
    tableTop.castShadow = true;
    this.workbenchGroup.add(tableTop);

    // 4 extruded aluminum frame legs
    const legH = wb.topZ - topThick;
    const legGeo = new THREE.BoxGeometry(0.04, 0.04, legH);
    const legMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.65, roughness: 0.35 });
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        const leg = new THREE.Mesh(legGeo, legMat);
        leg.position.set(
          wb.centerX + sx * (wb.sizeX * 0.5 - 0.03),
          wb.centerY + sy * (wb.sizeY * 0.5 - 0.03),
          legH * 0.5
        );
        leg.castShadow = true;
        this.workbenchGroup.add(leg);
      }
    }
  }

  _ensureHumanoidStabilityOverlay() {
    if (this._humanoidStabilityVisuals) return;
    const g = this.humanoidOverlayGroup;

    // 1. Support polygon fill + outline
    const polyFillMat = new THREE.MeshBasicMaterial({
      color: 0x10b981,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.22,
      depthWrite: false,
    });
    const polyFill = new THREE.Mesh(new THREE.BufferGeometry(), polyFillMat);
    polyFill.position.z = 0.0022;
    polyFill.renderOrder = 8;

    const polyLineMat = new THREE.LineBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.95 });
    const polyLine = new THREE.LineLoop(new THREE.BufferGeometry(), polyLineMat);
    polyLine.position.z = 0.0032;

    // 2. Left & Right DXF 205x68 mm foot sole outlines
    const makeSoleLine = () => new THREE.LineLoop(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.92 })
    );
    const leftSoleLine = makeSoleLine();
    const rightSoleLine = makeSoleLine();

    // 3. 3D CoM sphere + plumb line + ground projection disk
    const comSphere = new THREE.Mesh(
      new THREE.SphereGeometry(0.026, 20, 16),
      new THREE.MeshStandardMaterial({
        color: 0xf59e0b,
        emissive: 0xd97706,
        emissiveIntensity: 0.65,
        roughness: 0.25,
        metalness: 0.2,
      })
    );
    comSphere.renderOrder = 15;

    const plumbGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0, 0),
      new THREE.Vector3(0, 0, 0.65),
    ]);
    const plumbLine = new THREE.Line(
      plumbGeo,
      new THREE.LineBasicMaterial({ color: 0xfbbf24, transparent: true, opacity: 0.85 })
    );

    const comProjMat = new THREE.MeshBasicMaterial({
      color: 0x22c55e,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.92,
    });
    const comProjDisk = new THREE.Mesh(new THREE.CircleGeometry(0.017, 24), comProjMat);
    comProjDisk.position.z = 0.0045;
    comProjDisk.renderOrder = 12;

    // 4. Capture Point (xi) ring + CoM->xi velocity vector line
    const cpRingMat = new THREE.MeshBasicMaterial({
      color: 0xe879f9,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.95,
    });
    const cpRing = new THREE.Mesh(new THREE.RingGeometry(0.014, 0.024, 28), cpRingMat);
    cpRing.position.z = 0.0052;
    cpRing.renderOrder = 14;

    const cpVecGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0, 0.005),
      new THREE.Vector3(0, 0, 0.005),
    ]);
    const cpVecLine = new THREE.Line(
      cpVecGeo,
      new THREE.LineBasicMaterial({ color: 0xe879f9, transparent: true, opacity: 0.9 })
    );

    // 5. Ground CoM locomotion trail across the 100x100m world arena
    const trailGeo = new THREE.BufferGeometry();
    const comTrailLine = new THREE.Line(
      trailGeo,
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.88 })
    );
    comTrailLine.frustumCulled = false;
    comTrailLine.visible = false;

    g.add(polyFill, polyLine, leftSoleLine, rightSoleLine, comSphere, plumbLine, comProjDisk, cpRing, cpVecLine, comTrailLine);
    this._humanoidStabilityVisuals = {
      polyFill,
      polyFillMat,
      polyLine,
      polyLineMat,
      leftSoleLine,
      rightSoleLine,
      comSphere,
      plumbLine,
      comProjDisk,
      comProjMat,
      cpRing,
      cpRingMat,
      cpVecLine,
      comTrailLine,
    };
  }

  /** Updates live CoM, DXF dual-foot support polygon, Capture Point (xi) and ground trail (works in Home & Projects). */
  updateHumanoidStabilityOverlay(st, worldOffsetM = [0, 0, 0]) {
    if (!st) return;
    this._ensureHumanoidStabilityOverlay();
    const v = this._humanoidStabilityVisuals;
    if (!v) return;

    const ox = Number(worldOffsetM?.[0] || 0);
    const oy = Number(worldOffsetM?.[1] || 0);
    const oz = Number(worldOffsetM?.[2] || 0);
    this.humanoidOverlayGroup.position.set(ox, oy, oz);

    const stable = Number(st.support_margin_m ?? -1) > 0;
    const cpStable = Number(st.capture_point_margin_m ?? -1) > 0;

    // Update support polygon fill & outline
    const poly = Array.isArray(st.support_polygon_xy) ? st.support_polygon_xy : [];
    if (poly.length >= 3) {
      const shape = new THREE.Shape();
      shape.moveTo(poly[0][0], poly[0][1]);
      for (let i = 1; i < poly.length; i++) shape.lineTo(poly[i][0], poly[i][1]);
      shape.closePath();
      v.polyFill.geometry.dispose();
      v.polyFill.geometry = new THREE.ShapeGeometry(shape);
      v.polyFill.visible = true;
      v.polyFillMat.color.setHex(stable ? 0x10b981 : 0xef4444);

      const linePts = poly.map((p) => new THREE.Vector3(p[0], p[1], 0));
      v.polyLine.geometry.dispose();
      v.polyLine.geometry = new THREE.BufferGeometry().setFromPoints(linePts);
      v.polyLine.visible = true;
      v.polyLineMat.color.setHex(stable ? 0x34d399 : 0xf87171);
    } else {
      v.polyFill.visible = false;
      v.polyLine.visible = false;
    }

    // Update DXF left & right sole outlines in world coordinates
    const soles = st.sole_outlines_world || {};
    const contact = st.foot_contact || {};
    const updateSole = (lineObj, side) => {
      const pts = soles[side];
      if (Array.isArray(pts) && pts.length >= 3) {
        const vecs = pts.map((p) => new THREE.Vector3(p[0], p[1], Math.max(0.0028, p[2] + 0.0028)));
        lineObj.geometry.dispose();
        lineObj.geometry = new THREE.BufferGeometry().setFromPoints(vecs);
        const cState = contact[side];
        lineObj.material.color.setHex(cState === 'full' ? 0x22d3ee : cState === 'partial' ? 0xf59e0b : 0x64748b);
        lineObj.visible = true;
      } else {
        lineObj.visible = false;
      }
    };
    updateSole(v.leftSoleLine, 'left');
    updateSole(v.rightSoleLine, 'right');

    // Update 3D CoM sphere, plumb line, and ground projection disk
    if (Array.isArray(st.com_xyz) && st.com_xyz.length === 3) {
      const [cx, cy, cz] = st.com_xyz;
      v.comSphere.position.set(cx, cy, cz);
      v.comProjDisk.position.set(cx, cy, 0.0045);
      v.comProjMat.color.setHex(stable ? 0x22c55e : 0xef4444);

      const posAttr = v.plumbLine.geometry.getAttribute('position');
      posAttr.setXYZ(0, cx, cy, 0.0045);
      posAttr.setXYZ(1, cx, cy, cz);
      posAttr.needsUpdate = true;
    }

    // Update Capture Point (xi) marker & vector from CoM projection
    if (Array.isArray(st.capture_point_xy) && st.capture_point_xy.length === 2 && Array.isArray(st.com_ground_xy)) {
      const [px, py] = st.capture_point_xy;
      const [gx, gy] = st.com_ground_xy;
      v.cpRing.position.set(px, py, 0.0052);
      v.cpRingMat.color.setHex(cpStable ? 0xe879f9 : 0xf43f5e);
      const vAttr = v.cpVecLine.geometry.getAttribute('position');
      vAttr.setXYZ(0, gx, gy, 0.0052);
      vAttr.setXYZ(1, px, py, 0.0052);
      vAttr.needsUpdate = true;
    }

    // Update ground CoM locomotion trail across the 100x100m arena
    const trail = Array.isArray(st.com_trail_xy) ? st.com_trail_xy : [];
    if (trail.length >= 2) {
      const tPts = trail.map((p) => new THREE.Vector3(Number(p[0] || 0), Number(p[1] || 0), 0.0065));
      v.comTrailLine.geometry.dispose();
      v.comTrailLine.geometry = new THREE.BufferGeometry().setFromPoints(tPts);
      v.comTrailLine.visible = true;
    } else {
      v.comTrailLine.visible = false;
    }
  }

  /** Updates YanShi01 floating pelvis pose, 23 joints, and live stability overlays at 60 Hz. */
  updateHumanoidPhysicsState(st) {
    if (!st || !isTreeHumanoidSpec(getRobotSpec(this.robotId))) return;
    if (this.floatingBaseGroup && Array.isArray(st.base_pos) && st.base_pos.length === 3) {
      this.floatingBaseGroup.position.set(st.base_pos[0], st.base_pos[1], st.base_pos[2]);
    }
    if (this.floatingBaseGroup && Array.isArray(st.base_quat_wxyz) && st.base_quat_wxyz.length === 4) {
      const [w, x, y, z] = st.base_quat_wxyz;
      this.floatingBaseGroup.quaternion.set(x, y, z, w);
    }
    if (Array.isArray(st.q_deg)) {
      this.setJointsDeg(st.q_deg);
    }
    this.updateHumanoidStabilityOverlay(st, [0, 0, 0]);
  }

  setJointsDeg(qDeg) {
    if (!Array.isArray(qDeg) || qDeg.length === 0) return;
    const n = Math.min(qDeg.length, this.jointGroups.length);
    for (let i = 0; i < n; i++) {
      const entry = this.jointGroups[i];
      if (!entry) continue;
      const { group, axis } = entry;
      const rad = Number(qDeg[i] || 0) * DEG2RAD;
      group.rotation.set(axis[0] * rad, axis[1] * rad, axis[2] * rad);
    }
  }

  /** Strict Cold-Start Blank State: removes product, points, and trajectory cleanly. */
  clearProduct() {
    this._clearGroup(this.productRoot);
    this._clearGroup(this.productFloatingMeshRoot, true);
    this._clearGroup(this.productFloatingBBoxGroup, true);
    this.productFloatingMeshRoot.rotation.set(0, 0, 0);
    this.productFloatingAxes.position.set(0, 0, 0);
    this.productMeshes = [];
    this.productBounds = null;
    this.activeProductMeta = null;
    this.productFloatingRadius = 0.35;
    this.setWaypoints([], [], -1);
    this.hoverRing.visible = false;
  }

  async loadProductGlb(url, meta = {}) {
    this.clearProduct();
    const glb = await this._loadGlbCached(url);
    if (!glb) throw new Error(`Failed to load product GLB: ${url}`);
    return this._mountLoadedProductObject(glb, { ...meta, url });
  }

  loadProceduralProduct(group, meta = {}) {
    this.clearProduct();
    if (!group) throw new Error('Missing procedural product group');
    return this._mountLoadedProductObject(group, meta);
  }

  _mountLoadedProductObject(sourceObj, meta = {}) {
    const spec = getRobotSpec(this.robotId);
    const origin = [spec.workbench.centerX, spec.workbench.centerY, spec.workbench.topZ];
    const clone = sourceObj.clone(true);
    clone.position.set(origin[0], origin[1], origin[2]);

    const meshes = [];
    let triangleCount = 0;
    clone.traverse((obj) => {
      if (obj.isMesh) {
        obj.castShadow = true;
        obj.receiveShadow = true;
        meshes.push(obj);
        const geo = obj.geometry;
        if (geo) {
          triangleCount += geo.index ? Math.floor(geo.index.count / 3) : Math.floor((geo.attributes.position?.count || 0) / 3);
        }
      }
    });

    this.productRoot.add(clone);
    this.productMeshes = meshes;

    // Build pure zero-gravity centered floating product clone for Product Page (NO robot/workbench!)
    const floatClone = sourceObj.clone(true);
    floatClone.traverse((obj) => {
      if (obj.isMesh) {
        obj.castShadow = true;
        obj.receiveShadow = true;
      }
    });
    const localBox = new THREE.Box3().setFromObject(floatClone);
    const localSize = localBox.isEmpty() ? new THREE.Vector3(0.3, 0.2, 0.15) : localBox.getSize(new THREE.Vector3());
    const localCenter = localBox.isEmpty() ? new THREE.Vector3(0, 0, 0) : localBox.getCenter(new THREE.Vector3());

    const pivot = new THREE.Group();
    floatClone.position.set(-localCenter.x, -localCenter.y, -localCenter.z);
    pivot.add(floatClone);
    this.productFloatingMeshRoot.rotation.set(0, 0, 0);
    this.productFloatingMeshRoot.add(pivot);

    // Position local axes at true F_P origin relative to centered product & ruler below product
    this.productFloatingAxes.position.set(-localCenter.x, -localCenter.y, -localCenter.z);
    const halfZ = Math.max(0.08, localSize.z * 0.5);
    this.productFloatingRulerGroup.position.set(0, 0, -halfZ - 0.04);

    // Optional bounding-box wireframe around centered product
    const bboxWire = new THREE.LineSegments(
      new THREE.EdgesGeometry(new THREE.BoxGeometry(localSize.x, localSize.y, localSize.z)),
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.78 })
    );
    this.productFloatingBBoxGroup.add(bboxWire);

    this.productFloatingRadius = Math.max(0.18, localSize.length() * 0.5);

    const dimensionsMm = [
      Math.round(localSize.x * 1000 * 10) / 10,
      Math.round(localSize.y * 1000 * 10) / 10,
      Math.round(localSize.z * 1000 * 10) / 10,
    ];
    const bboxMinMm = localBox.isEmpty() ? [0, 0, 0] : [
      Math.round(localBox.min.x * 1000 * 10) / 10,
      Math.round(localBox.min.y * 1000 * 10) / 10,
      Math.round(localBox.min.z * 1000 * 10) / 10,
    ];
    const bboxMaxMm = localBox.isEmpty() ? [0, 0, 0] : [
      Math.round(localBox.max.x * 1000 * 10) / 10,
      Math.round(localBox.max.y * 1000 * 10) / 10,
      Math.round(localBox.max.z * 1000 * 10) / 10,
    ];

    this.activeProductMeta = {
      ...meta,
      originWorldM: origin,
      dimensionsMm,
      bboxMinMm,
      bboxMaxMm,
      meshCount: meshes.length,
      triangleCount,
    };
    this.productBounds = new THREE.Box3().setFromObject(clone);
    this.focusOnProduct();
    return {
      originWorldM: origin,
      meshCount: meshes.length,
      triangleCount,
      dimensionsMm,
      bboxMinMm,
      bboxMaxMm,
    };
  }

  focusOnProduct() {
    if (this.stageMode === 'product_floating') {
      const r = Math.max(0.18, this.productFloatingRadius || 0.35);
      const dist = r * 2.45;
      this.controls.target.set(0, 0, 0);
      this.camera.position.set(dist * 0.62, dist * 0.54, dist * 0.62);
      this.controls.update();
      return;
    }
    const spec = getRobotSpec(this.robotId);
    const wb = spec.workbench;
    // Remember zUpRoot rotates -90 deg around X: zUp(x,y,z) -> world(x, z, -y)
    this.controls.target.set(wb.centerX, wb.topZ + 0.08, -wb.centerY);
    this.camera.position.set(wb.centerX + 0.56, wb.topZ + 0.56, -wb.centerY + 0.52);
    this.controls.update();
  }

  /* ==================== Stage A: Project Page Independent Floating Marking ==================== */

  /**
   * Loads a single project product entity into the completely unobstructed 360-deg floating
   * marking stage (F_P centered at world origin) with optional translucent fixture ghosts.
   */
  async enterIsolatedMarking({ sourceObject = null, glbUrl, fixtureGhosts = [], points = [], trajectoryLocalPts = [], selectedIndex = -1, keepCamera = false } = {}) {
    const token = ++this._isoToken;
    this._clearGroup(this.isolatedProductMeshRoot, true);
    this._clearGroup(this.isolatedGhostGroup, true);
    this.isolatedProductMeshes = [];

    let objRoot = null;
    if (sourceObject) {
      objRoot = sourceObject.clone(true);
    } else {
      const allowedUrl = typeof glbUrl === 'string' && (glbUrl.startsWith('/api/projects/') || glbUrl.startsWith('/api/library/'));
      if (allowedUrl) {
        const glb = await this._loadGlbCached(glbUrl);
        if (token !== this._isoToken) return null;
        if (glb) objRoot = glb.clone(true);
      }
    }
    if (!objRoot) {
      const box = new THREE.Mesh(
        new THREE.BoxGeometry(0.32, 0.24, 0.14),
        new THREE.MeshStandardMaterial({ color: 0x3b82f6, metalness: 0.45, roughness: 0.35 })
      );
      box.position.z = 0.07;
      objRoot = box;
    }

    const meshes = [];
    objRoot.traverse((obj) => {
      if (obj.isMesh) {
        obj.castShadow = true;
        obj.receiveShadow = true;
        meshes.push(obj);
      }
    });
    this.isolatedProductMeshRoot.add(objRoot);
    this.isolatedProductMeshes = meshes;

    // Compute exact product bounding box in F_P and shift pivot by -center so OrbitControls rotates cleanly 360 deg around center
    const localBox = new THREE.Box3().setFromObject(objRoot);
    const localSize = localBox.isEmpty() ? new THREE.Vector3(0.32, 0.24, 0.14) : localBox.getSize(new THREE.Vector3());
    const localCenter = localBox.isEmpty() ? new THREE.Vector3(0, 0, 0.07) : localBox.getCenter(new THREE.Vector3());
    this.isolatedCenterLocal.copy(localCenter);
    this.isolatedRadius = Math.max(0.18, localSize.length() * 0.5);
    this.isolatedPivotGroup.position.set(-localCenter.x, -localCenter.y, -localCenter.z);

    // Optional translucent non-pickable fixture/environment ghosts transformed into F_P
    const ghostMat = new THREE.MeshBasicMaterial({
      color: 0xf59e0b,
      transparent: true,
      opacity: 0.16,
      wireframe: false,
      depthWrite: false,
      side: THREE.DoubleSide,
    });
    const ghostWireMat = new THREE.LineBasicMaterial({
      color: 0xfbbf24,
      transparent: true,
      opacity: 0.45,
    });
    for (const g of fixtureGhosts || []) {
      const grp = new THREE.Group();
      if (g.matrix4Elements && g.matrix4Elements.length === 16) {
        const m = new THREE.Matrix4().fromArray(g.matrix4Elements);
        grp.applyMatrix4(m);
      }
      const boxGeo = new THREE.BoxGeometry(g.sizeM[0], g.sizeM[1], g.sizeM[2]);
      const mesh = new THREE.Mesh(boxGeo, ghostMat);
      mesh.position.set(g.centerLocalM[0], g.centerLocalM[1], g.centerLocalM[2]);
      mesh.raycast = () => {}; // Never obstruct marking raycasts!
      const wire = new THREE.LineSegments(new THREE.EdgesGeometry(boxGeo), ghostWireMat);
      wire.position.copy(mesh.position);
      wire.raycast = () => {};
      grp.add(mesh, wire);
      this.isolatedGhostGroup.add(grp);
    }

    this.setIsolatedWaypoints(points, trajectoryLocalPts, selectedIndex);
    this.setStageMode('project_marking_isolated');
    if (!keepCamera) {
      this.focusOnIsolatedProduct();
    }
    return {
      meshCount: meshes.length,
      dimensionsMm: [
        Math.round(localSize.x * 1000 * 10) / 10,
        Math.round(localSize.y * 1000 * 10) / 10,
        Math.round(localSize.z * 1000 * 10) / 10,
      ],
    };
  }

  focusOnIsolatedProduct() {
    const r = Math.max(0.18, this.isolatedRadius || 0.35);
    const dist = r * 2.45;
    this.controls.target.set(0, 0, 0);
    this.camera.position.set(dist * 0.62, dist * 0.54, dist * 0.62);
    this.controls.update();
  }

  setIsolatedMarkingEnabled(enabled) {
    this.isolatedMarkingEnabled = Boolean(enabled);
    this.renderer.domElement.classList.toggle('cursor-crosshair', this.isolatedMarkingEnabled || this.markingEnabled);
    if (!this.isolatedMarkingEnabled) {
      this.isolatedHoverRing.visible = false;
    }
  }

  setIsolatedFixtureGhostVisible(visible) {
    if (this.isolatedGhostGroup) {
      this.isolatedGhostGroup.visible = Boolean(visible);
    }
  }

  setIsolatedShowLabels(show) {
    this.isolatedShowLabels = Boolean(show);
    if (this.isolatedLabelsGroup) {
      this.isolatedLabelsGroup.visible = this.isolatedShowLabels;
    }
    if (this.isolatedShowLabels) {
      this._rebuildIsolatedLabels();
    } else if (this.isolatedLabelsGroup) {
      this._clearGroup(this.isolatedLabelsGroup);
    }
  }

  /** Configures the bottom-right World Reference PiP mini-viewport shown during isolated floating marking. */
  setIsolatedWorldPip(cfg = {}) {
    const prevMarkersEl = this.isolatedPipConfig.markersEl;
    const { resetCamera = false, ...rest } = cfg;
    Object.assign(this.isolatedPipConfig, rest);

    if (this.isolatedPipConfig.viewportEl && this.isolatedPipConfig.viewportEl !== this._pipControlsEl) {
      if (this.pipControls) {
        this.pipControls.dispose();
        this.pipControls = null;
      }
      this._pipControlsEl = this.isolatedPipConfig.viewportEl;
      this.pipControls = new OrbitControls(this.pipCamera, this._pipControlsEl);
      this.pipControls.enableDamping = true;
      this.pipControls.dampingFactor = 0.08;
      this.pipControls.enableZoom = true;
      this.pipControls.enableRotate = true;
      this.pipControls.enablePan = true;
      this.pipControls.minDistance = 0.45;
      this.pipControls.maxDistance = 14.0;
      this.pipControls.maxPolarAngle = Math.PI * 0.495;
      this.pipControls.addEventListener('start', () => {
        if (this.isolatedPipConfig.syncView) {
          this.isolatedPipConfig.syncView = false;
          this.isolatedPipConfig.onSyncViewChanged?.(false);
        }
      });
    }
    if (this.pipControls) {
      this.pipControls.enabled = Boolean(this.isolatedPipConfig.enabled);
    }

    if (this.isolatedPipConfig.enabled && (resetCamera || !this._pipCameraInitialized)) {
      this.resetIsolatedWorldPipCamera();
    }

    if (!this.isolatedPipConfig.enabled || (prevMarkersEl && prevMarkersEl !== this.isolatedPipConfig.markersEl)) {
      if (prevMarkersEl) prevMarkersEl.innerHTML = '';
      this._pipMarkerEls.clear();
    }
  }

  /** Resets the interactive World Reference PiP camera to frame the project workstation cleanly. */
  resetIsolatedWorldPipCamera() {
    const prevRootVis = this.projectScene.rootGroup.visible;
    this.projectScene.setVisible(true);
    this.projectScene.rootGroup.updateMatrixWorld(true);

    this._pipBox.makeEmpty();
    if (this.projectScene.entitiesLayer && this.projectScene.entitiesLayer.children.length) {
      this._pipBox.setFromObject(this.projectScene.entitiesLayer);
    }
    if (this._pipBox.isEmpty()) {
      this._pipTarget.set(0, 0.85, 0);
      this._pipSize.set(2.4, 1.8, 2.4);
    } else {
      this._pipBox.getCenter(this._pipTarget);
      this._pipBox.getSize(this._pipSize);
    }
    this.projectScene.setVisible(prevRootVis);

    const radius = Math.min(4.6, Math.max(1.35, this._pipSize.length() * 0.5));
    const pipDist = Math.max(3.1, radius * 2.15);
    this._pipDir.set(3.4, 2.55, 3.35).normalize();

    this.pipCamera.position.copy(this._pipTarget).addScaledVector(this._pipDir, pipDist);
    this.pipCamera.up.set(0, 1, 0);
    if (this.pipControls) {
      this.pipControls.target.copy(this._pipTarget);
      this.pipControls.update();
    } else {
      this.pipCamera.lookAt(this._pipTarget);
    }
    this._pipCameraInitialized = true;
  }

  _renderIsolatedWorldPip() {
    const cfg = this.isolatedPipConfig;
    if (this.stageMode !== 'project_marking_isolated' || !cfg.enabled || !cfg.viewportEl) return;

    const canvasRect = this.renderer.domElement.getBoundingClientRect();
    const pipRect = cfg.viewportEl.getBoundingClientRect();
    if (pipRect.width < 40 || pipRect.height < 40 || canvasRect.width < 1 || canvasRect.height < 1) return;

    this.renderer.getSize(this._pipRenderSize);
    const scaleX = this._pipRenderSize.x / canvasRect.width;
    const scaleY = this._pipRenderSize.y / canvasRect.height;
    const vx = Math.max(0, Math.round((pipRect.left - canvasRect.left) * scaleX));
    const vyFromTop = Math.round((pipRect.top - canvasRect.top) * scaleY);
    const vw = Math.min(this._pipRenderSize.x - vx, Math.round(pipRect.width * scaleX));
    const vh = Math.min(this._pipRenderSize.y, Math.round(pipRect.height * scaleY));
    const vy = Math.max(0, this._pipRenderSize.y - vyFromTop - vh);
    if (vw < 20 || vh < 20) return;

    const prevGizmoVis = this.projectScene.entityGizmo?.group?.visible ?? false;
    this.isolatedMarkingGroup.visible = false;
    this.floorGroup.visible = true;
    this.projectScene.setVisible(true);
    if (this.projectScene.entityGizmo?.group) {
      this.projectScene.entityGizmo.group.visible = false;
    }
    this.projectScene.rootGroup.updateMatrixWorld(true);

    if (!this._pipCameraInitialized) {
      this.resetIsolatedWorldPipCamera();
      this.projectScene.setVisible(true);
    }

    this.pipCamera.aspect = vw / vh;
    this.pipCamera.updateProjectionMatrix();

    if (cfg.syncView) {
      // Optional view sync: match the main isolated camera's direction relative to product's F_W orientation
      const target = this.pipControls ? this.pipControls.target : this._pipTarget;
      const curDist = Math.max(0.8, this.pipCamera.position.distanceTo(target));
      this._pipDir.subVectors(this.camera.position, this.controls.target);
      if (this._pipDir.lengthSq() < 1e-6) {
        this._pipDir.set(3.4, 2.55, 3.35);
      }
      this._pipDir.normalize();
      this.zUpRoot.getWorldQuaternion(this._pipQuatA);
      this._pipDir.applyQuaternion(this._pipQuatA.invert());

      const prodRt = cfg.productEntityId ? this.projectScene.runtimeMap.get(cfg.productEntityId) : null;
      if (prodRt?.root) {
        prodRt.root.getWorldQuaternion(this._pipQuatB);
      } else {
        this.zUpRoot.getWorldQuaternion(this._pipQuatB);
      }
      this._pipDir.applyQuaternion(this._pipQuatB).normalize();
      if (this._pipDir.y < 0.24) {
        this._pipDir.y = 0.24;
        this._pipDir.normalize();
      }
      this.pipCamera.position.copy(target).addScaledVector(this._pipDir, curDist);
      this.pipCamera.up.set(0, 1, 0);
      this.pipCamera.lookAt(target);
    } else if (this.pipControls) {
      this.pipControls.update();
    }
    this.pipCamera.updateMatrixWorld(true);

    this.renderer.setScissorTest(true);
    this.renderer.setScissor(vx, vy, vw, vh);
    this.renderer.setViewport(vx, vy, vw, vh);
    this.renderer.clearDepth();
    this.renderer.render(this.scene, this.pipCamera);
    this.renderer.setScissorTest(false);
    this.renderer.setViewport(0, 0, this._pipRenderSize.x, this._pipRenderSize.y);

    this._updatePipOverlayMarkers(pipRect.width, pipRect.height);

    if (this.projectScene.entityGizmo?.group) {
      this.projectScene.entityGizmo.group.visible = prevGizmoVis;
    }
    this.projectScene.setVisible(false);
    this.floorGroup.visible = false;
    this.isolatedMarkingGroup.visible = true;
  }

  _updatePipOverlayMarkers(pipW, pipH) {
    const cfg = this.isolatedPipConfig;
    const container = cfg.markersEl;
    if (!container) return;

    const ents = this.projectScene.recipe?.entities || [];
    const activeKeys = new Set();

    const placeMarker = (key, label, className, worldPos, clampBottomPad = 24) => {
      activeKeys.add(key);
      this._pipProj.copy(worldPos).project(this.pipCamera);
      let el = this._pipMarkerEls.get(key);
      if (!el) {
        el = document.createElement('div');
        container.appendChild(el);
        this._pipMarkerEls.set(key, el);
      }
      if (this._pipProj.z < -1 || this._pipProj.z > 1) {
        el.style.display = 'none';
        return;
      }
      const rawX = (this._pipProj.x * 0.5 + 0.5) * pipW;
      const rawY = (-this._pipProj.y * 0.5 + 0.5) * pipH;
      const px = Math.max(30, Math.min(pipW - 30, rawX));
      const py = Math.max(24, Math.min(pipH - clampBottomPad, rawY));
      if (el.className !== className) el.className = className;
      if (el.textContent !== label) el.textContent = label;
      el.style.display = 'inline-flex';
      el.style.left = `${px.toFixed(1)}px`;
      el.style.top = `${py.toFixed(1)}px`;
    };

    let robotIdx = 0;
    for (const ent of ents) {
      if (ent.kind !== 'robot') continue;
      robotIdx += 1;
      const rt = this.projectScene.runtimeMap.get(ent.id);
      if (!rt?.root) continue;
      this._pipEntBox.setFromObject(rt.root);
      if (this._pipEntBox.isEmpty()) continue;
      this._pipEntBox.getCenter(this._pipProj);
      const anchor = new THREE.Vector3(this._pipProj.x, this._pipEntBox.max.y + 0.08, this._pipProj.z);
      const m = String(ent.name || '').match(/#\s*(\d+)/);
      const numTag = m ? `#${m[1]}` : `#${robotIdx}`;
      const isPrimary = Boolean(cfg.primaryRobotId && ent.id === cfg.primaryRobotId);
      const label = isPrimary ? `★ 主作业 ${numTag}` : `机器人 ${numTag}`;
      const cls = isPrimary ? 'iso-pip-marker robot-primary' : 'iso-pip-marker robot-secondary';
      placeMarker(`robot:${ent.id}`, label, cls, anchor, 26);
    }

    if (cfg.productEntityId) {
      const prodRt = this.projectScene.runtimeMap.get(cfg.productEntityId);
      if (prodRt?.root) {
        this._pipEntBox.setFromObject(prodRt.root);
        if (!this._pipEntBox.isEmpty()) {
          const c = this._pipEntBox.getCenter(new THREE.Vector3());
          c.y = this._pipEntBox.max.y + 0.06;
          placeMarker(`prod:${cfg.productEntityId}`, '◎ 产品', 'iso-pip-marker product-tag', c, 24);
        }
      }
    }

    for (const [k, el] of this._pipMarkerEls.entries()) {
      if (!activeKeys.has(k)) {
        el.remove();
        this._pipMarkerEls.delete(k);
      }
    }
  }

  /** Updates waypoints & trajectory inside isolated F_P floating marking stage (coordinates in F_P meters). */
  setIsolatedWaypoints(points, trajectoryLocalPts = null, selectedIndex = this.isolatedSelectedPointIndex, opts = {}) {
    this.isolatedPoints = Array.isArray(points) ? points : [];
    if (Array.isArray(trajectoryLocalPts)) {
      this.isolatedTrajectoryPts = trajectoryLocalPts;
    }
    this.isolatedSelectedPointIndex = selectedIndex;
    const colorByRobot = Boolean(opts?.colorByRobot);
    const checkedSet = opts?.checkedIndices instanceof Set ? opts.checkedIndices : null;
    const robotIds = Array.isArray(opts?.robotIds) ? opts.robotIds : [];
    const palette = ProjectSceneEngine.ROBOT_ASSIGN_PALETTE || [0x38bdf8, 0xf59e0b, 0xa78bfa, 0xec4899];
    const tmpCol = new THREE.Color();

    const resolveIsoHex = (p) => {
      if (p.anomaly) return 0xef4444;
      if (p.assignMode === 'skip') return 0x64748b;
      if (!colorByRobot) return 0x22c55e;
      const effId = p.preferredRobotId || p.assignedRobotId || null;
      if (!effId) return 0x22c55e;
      const ri = robotIds.indexOf(effId);
      return ri >= 0 ? palette[ri % palette.length] : 0x22c55e;
    };

    let normCount = 0;
    let anomCount = 0;
    let checkedCount = 0;
    let greenPinCount = 0;
    let redPinCount = 0;
    let stemVerts = 0;
    let redStemVerts = 0;
    this._isoNormPickMap = [];
    this._isoAnomPickMap = [];
    this.isoSelectedMesh.visible = false;
    this.isoDragHandleMesh.visible = false;
    this.isoDragHandleProxy.visible = false;
    this.isoOrigNormalGhost.visible = false;

    const count = Math.min(this.isolatedPoints.length, MAX_POINTS);
    for (let i = 0; i < count; i++) {
      const p = this.isolatedPoints[i];
      const lp = p.localPos;
      const ln = p.localNormal || [0, 0, 1];
      const hasCustom = Array.isArray(p.customAimOutLocal) && p.customAimOutLocal.length === 3;
      const aim = hasCustom ? p.customAimOutLocal : ln;
      if (!lp) continue;
      const isAnom = Boolean(p.anomaly);
      const isSkip = p.assignMode === 'skip';
      const isChecked = Boolean(checkedSet && checkedSet.has(i));
      const dM = (Number(p.standoffMm) || 0) / 1000;
      const tcpLocal = [
        lp[0] + aim[0] * dM,
        lp[1] + aim[1] * dM,
        lp[2] + aim[2] * dM,
      ];
      const ptHex = resolveIsoHex(p);

      if (isChecked) {
        this._dummy.position.set(tcpLocal[0], tcpLocal[1], tcpLocal[2]);
        this._dummy.scale.setScalar(1.0);
        this._dummy.updateMatrix();
        this.isoCheckedInstanced.setMatrixAt(checkedCount++, this._dummy.matrix);
      }

      this._dummy.position.set(lp[0], lp[1], lp[2]);
      this._dummy.scale.setScalar(isAnom ? 1.15 : 1.0);
      this._dummy.updateMatrix();
      if (isAnom) {
        this.isoAnomalyAnchorInstanced.setMatrixAt(redPinCount++, this._dummy.matrix);
        const cOff = redStemVerts * 3;
        this.isoCustomStemPositions[cOff + 0] = lp[0];
        this.isoCustomStemPositions[cOff + 1] = lp[1];
        this.isoCustomStemPositions[cOff + 2] = lp[2];
        this.isoCustomStemPositions[cOff + 3] = tcpLocal[0];
        this.isoCustomStemPositions[cOff + 4] = tcpLocal[1];
        this.isoCustomStemPositions[cOff + 5] = tcpLocal[2];
        redStemVerts += 2;
      } else {
        this.isoAnchorInstanced.setMatrixAt(greenPinCount++, this._dummy.matrix);
        const sOff = stemVerts * 3;
        this.isoStemPositions[sOff + 0] = lp[0];
        this.isoStemPositions[sOff + 1] = lp[1];
        this.isoStemPositions[sOff + 2] = lp[2];
        this.isoStemPositions[sOff + 3] = tcpLocal[0];
        this.isoStemPositions[sOff + 4] = tcpLocal[1];
        this.isoStemPositions[sOff + 5] = tcpLocal[2];
        stemVerts += 2;
      }

      if (i === this.isolatedSelectedPointIndex) {
        const selColor = ptHex;
        const selEmissive = isAnom ? 0xb91c1c : (colorByRobot ? ptHex : 0x15803d);
        this.isoSelectedMat.color.setHex(selColor);
        this.isoSelectedMat.emissive.setHex(selEmissive);
        this._isoDragHandleBallMat.color.setHex(selColor);
        this._isoDragHandleBallMat.emissive.setHex(selEmissive);
        this._isoDragHandleHaloMat.color.setHex(selColor);
        this.isoDragGuideSphere.material.color.setHex(selColor);

        this.isoSelectedMesh.position.set(tcpLocal[0], tcpLocal[1], tcpLocal[2]);
        this.isoSelectedMesh.scale.setScalar(1.45);
        this.isoSelectedMesh.visible = true;

        // Place prominent draggable tip handle & pick proxy at the selected tip
        this.isoDragHandleMesh.position.set(tcpLocal[0], tcpLocal[1], tcpLocal[2]);
        const aimV = new THREE.Vector3(aim[0], aim[1], aim[2]).normalize();
        this.isoDragHandleMesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), aimV);
        this.isoDragHandleMesh.visible = true;

        this.isoDragHandleProxy.position.set(tcpLocal[0], tcpLocal[1], tcpLocal[2]);
        this.isoDragHandleProxy.visible = true;

        if (dM > 0.002) {
          this.isoOrigNormPositions[0] = lp[0];
          this.isoOrigNormPositions[1] = lp[1];
          this.isoOrigNormPositions[2] = lp[2];
          this.isoOrigNormPositions[3] = lp[0] + ln[0] * dM;
          this.isoOrigNormPositions[4] = lp[1] + ln[1] * dM;
          this.isoOrigNormPositions[5] = lp[2] + ln[2] * dM;
          this.isoOrigNormalGhost.geometry.attributes.position.needsUpdate = true;
          this.isoOrigNormalGhost.visible = hasCustom;
        }
      } else if (isAnom) {
        this._dummy.position.set(tcpLocal[0], tcpLocal[1], tcpLocal[2]);
        this._dummy.scale.setScalar(1.25);
        this._dummy.updateMatrix();
        this.isoAnomalyInstanced.setMatrixAt(anomCount, this._dummy.matrix);
        this._isoAnomPickMap[anomCount] = i;
        anomCount += 1;
      } else {
        this._dummy.position.set(tcpLocal[0], tcpLocal[1], tcpLocal[2]);
        this._dummy.scale.setScalar(isSkip ? 0.72 : (isChecked ? 1.32 : 1.0));
        this._dummy.updateMatrix();
        this.isoNormalInstanced.setMatrixAt(normCount, this._dummy.matrix);
        tmpCol.setHex(ptHex);
        this.isoNormalInstanced.setColorAt(normCount, tmpCol);
        this._isoNormPickMap[normCount] = i;
        normCount += 1;
      }
    }

    this.isoNormalInstanced.count = normCount;
    this.isoNormalInstanced.instanceMatrix.needsUpdate = true;
    if (this.isoNormalInstanced.instanceColor) this.isoNormalInstanced.instanceColor.needsUpdate = true;
    this.isoNormalInstanced.computeBoundingSphere();

    this.isoCheckedInstanced.count = checkedCount;
    this.isoCheckedInstanced.instanceMatrix.needsUpdate = true;
    this.isoCheckedInstanced.computeBoundingSphere();

    this.isoAnomalyInstanced.count = anomCount;
    this.isoAnomalyInstanced.instanceMatrix.needsUpdate = true;
    this.isoAnomalyInstanced.computeBoundingSphere();

    this.isoAnchorInstanced.count = greenPinCount;
    this.isoAnchorInstanced.instanceMatrix.needsUpdate = true;

    this.isoAnomalyAnchorInstanced.count = redPinCount;
    this.isoAnomalyAnchorInstanced.instanceMatrix.needsUpdate = true;

    this.isoStemLines.geometry.attributes.position.needsUpdate = true;
    this.isoStemLines.geometry.setDrawRange(0, stemVerts);

    this.isoCustomStemLines.geometry.attributes.position.needsUpdate = true;
    this.isoCustomStemLines.geometry.setDrawRange(0, redStemVerts);

    const tCount = Math.min(this.isolatedTrajectoryPts.length, MAX_POINTS);
    const sameLen = tCount === this.isolatedPoints.length;
    const anyIsoAnom = this.isolatedPoints.some((pt) => Boolean(pt?.anomaly));
    let greenTrajVerts = 0;
    let redTrajVerts = 0;
    for (let i = 0; i < tCount - 1; i++) {
      const a = this.isolatedTrajectoryPts[i];
      const b = this.isolatedTrajectoryPts[i + 1];
      const segRed = sameLen
        ? (Boolean(this.isolatedPoints[i]?.anomaly) || Boolean(this.isolatedPoints[i + 1]?.anomaly))
        : anyIsoAnom;
      if (segRed) {
        const o = redTrajVerts * 3;
        this.isoTrajRedPositions[o + 0] = a[0]; this.isoTrajRedPositions[o + 1] = a[1]; this.isoTrajRedPositions[o + 2] = a[2];
        this.isoTrajRedPositions[o + 3] = b[0]; this.isoTrajRedPositions[o + 4] = b[1]; this.isoTrajRedPositions[o + 5] = b[2];
        redTrajVerts += 2;
      } else {
        const o = greenTrajVerts * 3;
        this.isoTrajPositions[o + 0] = a[0]; this.isoTrajPositions[o + 1] = a[1]; this.isoTrajPositions[o + 2] = a[2];
        this.isoTrajPositions[o + 3] = b[0]; this.isoTrajPositions[o + 4] = b[1]; this.isoTrajPositions[o + 5] = b[2];
        greenTrajVerts += 2;
      }
    }
    this.isoTrajectoryLine.geometry.attributes.position.needsUpdate = true;
    this.isoTrajectoryLine.geometry.setDrawRange(0, greenTrajVerts);
    this.isoTrajectoryLine.visible = greenTrajVerts > 0;

    this.isoTrajectoryRedLine.geometry.attributes.position.needsUpdate = true;
    this.isoTrajectoryRedLine.geometry.setDrawRange(0, redTrajVerts);
    this.isoTrajectoryRedLine.visible = redTrajVerts > 0;

    if (this.isolatedShowLabels) {
      this._rebuildIsolatedLabels();
    }
    if (opts && 'runtimeCollisionInfo' in opts) {
      this.setIsolatedRuntimeCollisionMarker(opts.runtimeCollisionInfo);
    }
  }

  /** Renders runtime collision/intercept marker & segment label directly in isolated F_P view. */
  setIsolatedRuntimeCollisionMarker(info) {
    if (!this.isoRuntimeCollisionGroup) return;
    this._clearGroup(this.isoRuntimeCollisionGroup);
    if (!info || !Array.isArray(info.contactLocalM) || info.contactLocalM.length !== 3) return;
    const [cx, cy, cz] = info.contactLocalM;

    const core = new THREE.Mesh(
      new THREE.SphereGeometry(0.012, 16, 12),
      new THREE.MeshBasicMaterial({
        color: 0xff2244,
        transparent: true,
        opacity: 0.94,
        depthTest: false,
      })
    );
    core.position.set(cx, cy, cz);
    core.renderOrder = 35;

    const halo = new THREE.Mesh(
      new THREE.SphereGeometry(0.026, 16, 12),
      new THREE.MeshBasicMaterial({
        color: 0xff4466,
        wireframe: true,
        transparent: true,
        opacity: 0.78,
        depthTest: false,
      })
    );
    halo.position.set(cx, cy, cz);
    halo.renderOrder = 34;

    const labelText = info.shortLabel || `⛔ 拦截点 ${info.segLabel || ''}`.trim();
    const labelSprite = this._createLabelSprite(labelText, '#ef4444');
    labelSprite.position.set(cx, cy, cz + 0.042);
    labelSprite.renderOrder = 36;

    this.isoRuntimeCollisionGroup.add(core, halo, labelSprite);
  }

  _rebuildIsolatedLabels() {
    this._clearGroup(this.isolatedLabelsGroup);
    if (!this.isolatedShowLabels) return;
    const maxLabels = Math.min(this.isolatedPoints.length, 250);
    for (let i = 0; i < maxLabels; i++) {
      const p = this.isolatedPoints[i];
      if (!p.localPos) continue;
      const ln = (Array.isArray(p.customAimOutLocal) && p.customAimOutLocal.length === 3)
        ? p.customAimOutLocal
        : (p.localNormal || [0, 0, 1]);
      const dM = (Number(p.standoffMm) || 0) / 1000;
      const text = p.execSeq ? `#${p.execSeq} ${p.id}` : p.id;
      const border = p.anomaly ? '#ef4444' : '#22c55e';
      const sp = this._createLabelSprite(text, border);
      sp.position.set(
        p.localPos[0] + ln[0] * (dM + 0.016),
        p.localPos[1] + ln[1] * (dM + 0.016),
        p.localPos[2] + ln[2] * (dM + 0.016)
      );
      this.isolatedLabelsGroup.add(sp);
    }
  }

  /** Samples N surface points in F_P from the currently isolated product mesh (supports full 3D normals). */
  sampleIsolatedProductSurfacePoints(count, allowAllOrientations = false) {
    if (!this.isolatedProductMeshes.length) return [];
    this.scene.updateMatrixWorld(true);
    const invPivot = new THREE.Matrix4().copy(this.isolatedPivotGroup.matrixWorld).invert();
    const invPivotNormal = new THREE.Matrix3().getNormalMatrix(invPivot);
    const meshNormalMat = new THREE.Matrix3();
    const pt = new THREE.Vector3();
    const nm = new THREE.Vector3();
    const candidates = [];

    for (const mesh of this.isolatedProductMeshes) {
      const posAttr = mesh.geometry?.attributes?.position;
      const normAttr = mesh.geometry?.attributes?.normal;
      if (!posAttr || posAttr.count < 3) continue;
      meshNormalMat.getNormalMatrix(mesh.matrixWorld);
      const stride = Math.max(1, Math.floor(posAttr.count / Math.max(60, Math.ceil(count / this.isolatedProductMeshes.length) * 4)));
      for (let i = 0; i < posAttr.count; i += stride) {
        pt.fromBufferAttribute(posAttr, i).applyMatrix4(mesh.matrixWorld).applyMatrix4(invPivot);
        if (normAttr) {
          nm.fromBufferAttribute(normAttr, i).applyMatrix3(meshNormalMat).applyMatrix3(invPivotNormal).normalize();
        } else {
          nm.set(0, 0, 1);
        }
        if (allowAllOrientations || nm.z >= 0.25) {
          candidates.push({
            localPos: [
              Math.round(pt.x * 10000) / 10000,
              Math.round(pt.y * 10000) / 10000,
              Math.round(pt.z * 10000) / 10000,
            ],
            localNormal: [
              Math.round(nm.x * 1000) / 1000,
              Math.round(nm.y * 1000) / 1000,
              Math.round(nm.z * 1000) / 1000,
            ],
          });
        }
      }
    }

    if (!candidates.length) return [];
    const out = [];
    const step = Math.max(1, Math.floor(candidates.length / count));
    for (let i = 0; i < candidates.length && out.length < count; i += step) {
      out.push(candidates[i]);
    }
    return out;
  }

  resetCamera() {
    const spec = getRobotSpec(this.robotId);
    this.camera.position.set(...spec.cameraPreset.pos);
    this.controls.target.set(...spec.cameraPreset.target);
    this.controls.update();
  }

  setMarkingEnabled(enabled) {
    this.markingEnabled = Boolean(enabled);
    this.renderer.domElement.classList.toggle('cursor-crosshair', this.markingEnabled);
    if (!this.markingEnabled) {
      this.hoverRing.visible = false;
    }
  }

  setShowLabels(show) {
    this.showLabels = Boolean(show);
    this.labelsGroup.visible = this.showLabels && this.stageMode !== 'asset_stage';
    if (this.showLabels) {
      this._rebuildLabels();
    } else {
      this._clearGroup(this.labelsGroup);
    }
  }

  /**
   * High-performance batched waypoint & trajectory update (InstancedMesh + single LineSegments).
   * Handles 300-2000 points in < 1 ms per update!
   */
  setWaypoints(points, trajectoryTcpPts = null, selectedIndex = this.selectedPointIndex) {
    this.points = Array.isArray(points) ? points : [];
    if (Array.isArray(trajectoryTcpPts)) {
      this.trajectoryTcpPts = trajectoryTcpPts;
    }
    this.selectedPointIndex = selectedIndex;

    let normCount = 0;
    let anomCount = 0;
    let greenPinCount = 0;
    let redPinCount = 0;
    let stemVerts = 0;
    let anomStemVerts = 0;
    this._normPickMap = [];
    this._anomPickMap = [];
    this.selectedMesh.visible = false;

    const count = Math.min(this.points.length, MAX_POINTS);
    for (let i = 0; i < count; i++) {
      const p = this.points[i];
      const tcp = p.tcpWorldM;
      const surf = p.surfWorldM;
      if (!tcp || !surf) continue;
      const isAnom = Boolean(p.anomaly);

      // Surface pin + stem strictly green (feasible) or red (warning)
      this._dummy.position.set(surf[0], surf[1], surf[2]);
      this._dummy.scale.setScalar(isAnom ? 1.15 : 1.0);
      this._dummy.updateMatrix();
      if (isAnom) {
        this.anomalyAnchorInstanced.setMatrixAt(redPinCount++, this._dummy.matrix);
        const sOff = anomStemVerts * 3;
        this.anomStemPositions[sOff + 0] = surf[0];
        this.anomStemPositions[sOff + 1] = surf[1];
        this.anomStemPositions[sOff + 2] = surf[2];
        this.anomStemPositions[sOff + 3] = tcp[0];
        this.anomStemPositions[sOff + 4] = tcp[1];
        this.anomStemPositions[sOff + 5] = tcp[2];
        anomStemVerts += 2;
      } else {
        this.anchorInstanced.setMatrixAt(greenPinCount++, this._dummy.matrix);
        const sOff = stemVerts * 3;
        this.stemPositions[sOff + 0] = surf[0];
        this.stemPositions[sOff + 1] = surf[1];
        this.stemPositions[sOff + 2] = surf[2];
        this.stemPositions[sOff + 3] = tcp[0];
        this.stemPositions[sOff + 4] = tcp[1];
        this.stemPositions[sOff + 5] = tcp[2];
        stemVerts += 2;
      }

      if (i === this.selectedPointIndex) {
        // Selected point: 1.45x in strict feasible green or warning red
        this.selectedMat.color.setHex(isAnom ? 0xef4444 : 0x22c55e);
        this.selectedMat.emissive.setHex(isAnom ? 0xb91c1c : 0x15803d);
        this.selectedMesh.position.set(tcp[0], tcp[1], tcp[2]);
        this.selectedMesh.scale.setScalar(1.45);
        this.selectedMesh.visible = true;
      } else if (isAnom) {
        // Warning point: Bright Red 1.25x
        this._dummy.position.set(tcp[0], tcp[1], tcp[2]);
        this._dummy.scale.setScalar(1.25);
        this._dummy.updateMatrix();
        this.anomalyInstanced.setMatrixAt(anomCount, this._dummy.matrix);
        this._anomPickMap[anomCount] = i;
        anomCount += 1;
      } else {
        // Feasible point: Pass Green 1.0x
        this._dummy.position.set(tcp[0], tcp[1], tcp[2]);
        this._dummy.scale.setScalar(1.0);
        this._dummy.updateMatrix();
        this.normalInstanced.setMatrixAt(normCount, this._dummy.matrix);
        this._normPickMap[normCount] = i;
        normCount += 1;
      }
    }

    this.normalInstanced.count = normCount;
    this.normalInstanced.instanceMatrix.needsUpdate = true;
    this.normalInstanced.computeBoundingSphere();

    this.anomalyInstanced.count = anomCount;
    this.anomalyInstanced.instanceMatrix.needsUpdate = true;
    this.anomalyInstanced.computeBoundingSphere();

    this.anchorInstanced.count = greenPinCount;
    this.anchorInstanced.instanceMatrix.needsUpdate = true;

    this.anomalyAnchorInstanced.count = redPinCount;
    this.anomalyAnchorInstanced.instanceMatrix.needsUpdate = true;

    this.stemLines.geometry.attributes.position.needsUpdate = true;
    this.stemLines.geometry.setDrawRange(0, stemVerts);

    this.anomalyStemLines.geometry.attributes.position.needsUpdate = true;
    this.anomalyStemLines.geometry.setDrawRange(0, anomStemVerts);

    // Trajectory strict two-color green (#22C55E) / red (#EF4444) segments
    const tCount = Math.min(this.trajectoryTcpPts.length, MAX_POINTS);
    const sameLen = tCount === this.points.length;
    const anyAnom = this.points.some((pt) => Boolean(pt?.anomaly));
    let greenTrajVerts = 0;
    let redTrajVerts = 0;
    for (let i = 0; i < tCount - 1; i++) {
      const a = this.trajectoryTcpPts[i];
      const b = this.trajectoryTcpPts[i + 1];
      const segRed = sameLen
        ? (Boolean(this.points[i]?.anomaly) || Boolean(this.points[i + 1]?.anomaly))
        : anyAnom;
      if (segRed) {
        const o = redTrajVerts * 3;
        this.trajRedPositions[o + 0] = a[0]; this.trajRedPositions[o + 1] = a[1]; this.trajRedPositions[o + 2] = a[2];
        this.trajRedPositions[o + 3] = b[0]; this.trajRedPositions[o + 4] = b[1]; this.trajRedPositions[o + 5] = b[2];
        redTrajVerts += 2;
      } else {
        const o = greenTrajVerts * 3;
        this.trajPositions[o + 0] = a[0]; this.trajPositions[o + 1] = a[1]; this.trajPositions[o + 2] = a[2];
        this.trajPositions[o + 3] = b[0]; this.trajPositions[o + 4] = b[1]; this.trajPositions[o + 5] = b[2];
        greenTrajVerts += 2;
      }
    }
    this.trajectoryLine.geometry.attributes.position.needsUpdate = true;
    this.trajectoryLine.geometry.setDrawRange(0, greenTrajVerts);
    this.trajectoryLine.visible = greenTrajVerts > 0;

    this.trajectoryRedLine.geometry.attributes.position.needsUpdate = true;
    this.trajectoryRedLine.geometry.setDrawRange(0, redTrajVerts);
    this.trajectoryRedLine.visible = redTrajVerts > 0;

    if (this.showLabels) {
      this._rebuildLabels();
    }
  }

  _rebuildLabels() {
    this._clearGroup(this.labelsGroup);
    if (!this.showLabels) return;
    const maxLabels = Math.min(this.points.length, 250);
    for (let i = 0; i < maxLabels; i++) {
      const p = this.points[i];
      if (!p.tcpWorldM) continue;
      const text = p.execSeq ? `#${p.execSeq} ${p.id}` : p.id;
      const border = p.anomaly ? '#ef4444' : '#22c55e';
      const sp = this._createLabelSprite(text, border);
      sp.position.set(p.tcpWorldM[0], p.tcpWorldM[1], p.tcpWorldM[2] + 0.016);
      this.labelsGroup.add(sp);
    }
  }

  _createLabelSprite(text, borderColor) {
    const key = `${text}|${borderColor}`;
    let cached = this._labelCache.get(key);
    if (!cached) {
      const canvas = document.createElement('canvas');
      const ctx = canvas.getContext('2d');
      ctx.font = '600 22px "JetBrains Mono", Consolas, monospace';
      const tw = Math.ceil(ctx.measureText(text).width);
      canvas.width = Math.max(48, tw + 20);
      canvas.height = 36;
      ctx.font = '600 22px "JetBrains Mono", Consolas, monospace';
      ctx.fillStyle = 'rgba(17, 19, 24, 0.88)';
      ctx.strokeStyle = borderColor;
      ctx.lineWidth = 3;
      ctx.fillRect(2, 2, canvas.width - 4, canvas.height - 4);
      ctx.strokeRect(2, 2, canvas.width - 4, canvas.height - 4);
      ctx.fillStyle = '#f8fafc';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(text, canvas.width / 2, canvas.height / 2);

      const tex = new THREE.CanvasTexture(canvas);
      const mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false });
      cached = { mat, aspect: canvas.width / canvas.height };
      if (this._labelCache.size > 300) {
        const firstKey = this._labelCache.keys().next().value;
        const old = this._labelCache.get(firstKey);
        if (old) {
          old.mat.map.dispose();
          old.mat.dispose();
        }
        this._labelCache.delete(firstKey);
      }
      this._labelCache.set(key, cached);
    }
    const sp = new THREE.Sprite(cached.mat);
    sp.scale.set(0.018 * cached.aspect, 0.018, 1);
    sp.userData.shared = true;
    return sp;
  }

  /** Generates N realistic surface points via fast mesh vertex sampling for 300-point stress test. */
  sampleProductSurfacePoints(count) {
    if (!this.activeProductMeta || !this.productMeshes.length) return [];
    const origin = this.activeProductMeta.originWorldM;
    const out = [];
    const worldPos = new THREE.Vector3();
    const worldNorm = new THREE.Vector3();
    const invZUp = new THREE.Matrix4().copy(this.zUpRoot.matrixWorld).invert();
    const normalMat = new THREE.Matrix3();

    this.scene.updateMatrixWorld(true);

    // Collect valid mesh surfaces with upward-facing triangles
    const candidates = [];
    for (const mesh of this.productMeshes) {
      const posAttr = mesh.geometry?.attributes?.position;
      const normAttr = mesh.geometry?.attributes?.normal;
      if (!posAttr || posAttr.count < 3) continue;
      normalMat.getNormalMatrix(mesh.matrixWorld);
      const stride = Math.max(1, Math.floor(posAttr.count / Math.max(60, Math.ceil(count / this.productMeshes.length) * 4)));
      for (let i = 0; i < posAttr.count; i += stride) {
        worldPos.fromBufferAttribute(posAttr, i).applyMatrix4(mesh.matrixWorld);
        // Convert world Three.js -> zUp engineering coords
        worldPos.applyMatrix4(invZUp);
        if (normAttr) {
          worldNorm.fromBufferAttribute(normAttr, i).applyMatrix3(normalMat).normalize();
          // Rotate normal from Three.js Y-up to Z-up (+90 deg around X)
          const ny = worldNorm.y;
          const nz = worldNorm.z;
          worldNorm.set(worldNorm.x, -nz, ny).normalize();
        } else {
          worldNorm.set(0, 0, 1);
        }
        if (worldNorm.z >= 0.35 && worldPos.z >= origin[2] + 0.015) {
          candidates.push({
            localPos: [
              Math.round((worldPos.x - origin[0]) * 10000) / 10000,
              Math.round((worldPos.y - origin[1]) * 10000) / 10000,
              Math.round((worldPos.z - origin[2]) * 10000) / 10000,
            ],
            localNormal: [
              Math.round(worldNorm.x * 1000) / 1000,
              Math.round(worldNorm.y * 1000) / 1000,
              Math.round(worldNorm.z * 1000) / 1000,
            ],
          });
        }
      }
    }

    if (!candidates.length) {
      // Fallback grid over product top bbox
      for (let i = 0; i < count; i++) {
        const cols = Math.ceil(Math.sqrt(count));
        const r = Math.floor(i / cols);
        const c = i % cols;
        const lx = -0.15 + (c / Math.max(1, cols - 1)) * 0.30;
        const ly = -0.15 + (r / Math.max(1, cols - 1)) * 0.30;
        out.push({ localPos: [lx, ly, 0.115], localNormal: [0, 0, 1] });
      }
      return out;
    }

    const step = Math.max(1, Math.floor(candidates.length / count));
    for (let i = 0; i < candidates.length && out.length < count; i += step) {
      out.push(candidates[i]);
    }
    return out;
  }

  /**
   * Enables/disables 3D viewport Marquee Box-Select & Click-Pick for assigning fly-shot points
   * to any robot body (works in BOTH World Scene F_W and Isolated Floating Marking F_P!).
   */
  setBoxAssignMode(enabled, opts = {}) {
    this._boxAssignEnabled = Boolean(enabled);
    this._boxAssignOpts = {
      marqueeEl: opts.marqueeEl ?? this._boxAssignOpts?.marqueeEl ?? null,
      getProductContext: opts.getProductContext ?? this._boxAssignOpts?.getProductContext ?? null,
      onPointsPicked: opts.onPointsPicked ?? this._boxAssignOpts?.onPointsPicked ?? null,
    };
    this._boxDragState = null;
    if (this._boxAssignOpts.marqueeEl) {
      this._boxAssignOpts.marqueeEl.classList.add('hidden');
    }
    this.renderer.domElement.style.cursor = this._boxAssignEnabled ? 'crosshair' : '';
    if (!this._boxAssignEnabled) {
      this.controls.enabled = true;
    }
  }

  _projectActiveProductPointsToScreen(canvasRect) {
    const ctx = this._boxAssignOpts?.getProductContext?.();
    if (!ctx || !ctx.points?.length) return [];
    if (this.stageMode === 'project_marking_isolated') {
      this.isolatedPivotGroup.updateMatrixWorld(true);
      const matWorld = this.isolatedPivotGroup.matrixWorld;
      const out = [];
      const vSurf = new THREE.Vector3();
      const vTcp = new THREE.Vector3();
      for (let i = 0; i < ctx.points.length; i++) {
        const pt = ctx.points[i];
        const lp = pt?.localPos;
        if (!Array.isArray(lp)) continue;
        const ln = pt.localNormal || [0, 0, 1];
        const aim = Array.isArray(pt.customAimOutLocal) && pt.customAimOutLocal.length === 3 ? pt.customAimOutLocal : ln;
        const dM = (Number(pt.standoffMm) || 0) / 1000;
        vSurf.set(lp[0], lp[1], lp[2]).applyMatrix4(matWorld).project(this.camera);
        vTcp.set(lp[0] + aim[0] * dM, lp[1] + aim[1] * dM, lp[2] + aim[2] * dM).applyMatrix4(matWorld).project(this.camera);
        if (vTcp.z > 1.0 && vSurf.z > 1.0) continue;
        out.push({
          idx: i,
          sx: (vSurf.x * 0.5 + 0.5) * canvasRect.width,
          sy: (-vSurf.y * 0.5 + 0.5) * canvasRect.height,
          tx: (vTcp.x * 0.5 + 0.5) * canvasRect.width,
          ty: (-vTcp.y * 0.5 + 0.5) * canvasRect.height,
          depth: vTcp.z,
        });
      }
      return out;
    }
    return this.projectScene.projectProductPointsToScreen(ctx.productId, ctx.points, this.camera, canvasRect);
  }

  _bindPointerEvents() {
    const dom = this.renderer.domElement;

    dom.addEventListener('pointerdown', (e) => {
      this._pointerDownPos.x = e.clientX;
      this._pointerDownPos.y = e.clientY;

      if (e.button !== 0) return;

      // 3D Viewport Box-Select / Click-Pick for flexible Robot Point Assignment (World F_W & Isolated F_P)
      if (this._boxAssignEnabled && (this.stageMode === 'project_scene' || this.stageMode === 'project_marking_isolated')) {
        const rect = dom.getBoundingClientRect();
        this._boxDragState = {
          startX: e.clientX - rect.left,
          startY: e.clientY - rect.top,
          curX: e.clientX - rect.left,
          curY: e.clientY - rect.top,
          shiftKey: e.shiftKey,
          altKey: e.altKey,
          rect,
        };
        this.controls.enabled = false;
        const mEl = this._boxAssignOpts?.marqueeEl;
        if (mEl) {
          mEl.style.left = `${this._boxDragState.startX}px`;
          mEl.style.top = `${this._boxDragState.startY}px`;
          mEl.style.width = '0px';
          mEl.style.height = '0px';
          mEl.classList.remove('hidden');
        }
        return;
      }

      this._updatePointerNdc(e);
      this.raycaster.setFromCamera(this.pointerNdc, this.camera);

      // Phase 2: Floating Stage Constraint Frame 6-way Gizmo drag
      if (this.stageMode === 'asset_stage' && this.floatingConstraintGizmo.group.visible && this.floatingConstraintParams) {
        const hits = this.raycaster.intersectObjects(this.floatingConstraintGizmo.getPickMeshes(), false);
        if (hits.length > 0) {
          const started = this.floatingConstraintGizmo.beginDrag(
            hits[0],
            this.raycaster,
            this.camera,
            this.floatingConstraintParams,
            [0, 0, 0, 0, 0, 0],
            true
          );
          if (started) {
            this.controls.enabled = false;
            return;
          }
        }
      }

      // Phase 2: Project Scene Gizmo drag (Constraint Frame 6-way or Entity XYZ)
      if (this.stageMode === 'project_scene') {
        if (this.projectScene.handlePointerDown(this.raycaster, this.camera)) {
          this.controls.enabled = false;
          return;
        }
      }

      // Stage A+: Isolated Floating Marking — Constant-Radius Spherical Yellow-Handle Tip Drag!
      if (this.stageMode === 'project_marking_isolated' && this.isolatedPoints.length > 0) {
        let hitIdx = -1;
        if (this.isoDragHandleProxy.visible && this.isolatedSelectedPointIndex >= 0) {
          const hHits = this.raycaster.intersectObject(this.isoDragHandleProxy, false);
          if (hHits.length > 0) hitIdx = this.isolatedSelectedPointIndex;
        }
        if (hitIdx < 0) {
          const isoPickTargets = [];
          if (this.isoSelectedMesh.visible) isoPickTargets.push(this.isoSelectedMesh);
          if (this.isoNormalInstanced.count > 0) isoPickTargets.push(this.isoNormalInstanced);
          if (this.isoAnomalyInstanced.count > 0) isoPickTargets.push(this.isoAnomalyInstanced);
          if (isoPickTargets.length) {
            const ptHits = this.raycaster.intersectObjects(isoPickTargets, false);
            if (ptHits.length > 0) {
              const h = ptHits[0];
              if (h.object === this.isoSelectedMesh) {
                hitIdx = this.isolatedSelectedPointIndex;
              } else if (h.instanceId !== undefined) {
                hitIdx = h.object === this.isoAnomalyInstanced
                  ? this._isoAnomPickMap[h.instanceId]
                  : this._isoNormPickMap[h.instanceId];
              }
            }
          }
        }
        if (hitIdx >= 0 && hitIdx < this.isolatedPoints.length) {
          const pt = this.isolatedPoints[hitIdx];
          const lp = pt?.localPos;
          const ln = pt?.localNormal || [0, 0, 1];
          const aim = (Array.isArray(pt?.customAimOutLocal) && pt.customAimOutLocal.length === 3)
            ? pt.customAimOutLocal
            : ln;
          const standoffM = Math.max(0.01, (Number(pt?.standoffMm) || 0) / 1000);
          if (lp) {
            this.isolatedPivotGroup.updateMatrixWorld(true);
            const surfLocal = new THREE.Vector3(lp[0], lp[1], lp[2]);
            const aimLocal = new THREE.Vector3(aim[0], aim[1], aim[2]).normalize();
            const origNormLocal = new THREE.Vector3(ln[0], ln[1], ln[2]).normalize();
            const tipLocal = surfLocal.clone().addScaledVector(aimLocal, standoffM);
            const tipWorld = tipLocal.clone().applyMatrix4(this.isolatedPivotGroup.matrixWorld);
            const camDir = new THREE.Vector3();
            this.camera.getWorldDirection(camDir);
            const dragPlaneWorld = new THREE.Plane().setFromNormalAndCoplanarPoint(camDir.negate(), tipWorld);

            this._isoDragState = {
              pointIndex: hitIdx,
              startX: e.clientX,
              startY: e.clientY,
              surfLocal,
              origNormLocal,
              curAimLocal: aimLocal.clone(),
              standoffM,
              dragPlaneWorld,
              moved: false,
              lastAimLocal: [aimLocal.x, aimLocal.y, aimLocal.z],
              lastStandoffMm: Number(pt.standoffMm) || 0,
            };
            this.controls.enabled = false;
            this.isoDragGuideSphere.position.copy(surfLocal);
            this.isoDragGuideSphere.scale.setScalar(standoffM);
            this.isoDragGuideSphere.visible = true;
            dom.style.cursor = 'grabbing';
            if (hitIdx !== this.isolatedSelectedPointIndex) {
              this.callbacks.onIsolatedPointSelected?.(hitIdx);
            }
            return;
          }
        }
      }
    });

    dom.addEventListener('pointermove', (e) => {
      if (this._boxDragState) {
        const b = this._boxDragState;
        const rect = dom.getBoundingClientRect();
        b.rect = rect;
        b.curX = e.clientX - rect.left;
        b.curY = e.clientY - rect.top;
        const mEl = this._boxAssignOpts?.marqueeEl;
        if (mEl) {
          const x = Math.min(b.startX, b.curX);
          const y = Math.min(b.startY, b.curY);
          const w = Math.abs(b.curX - b.startX);
          const h = Math.abs(b.curY - b.startY);
          mEl.style.left = `${x}px`;
          mEl.style.top = `${y}px`;
          mEl.style.width = `${w}px`;
          mEl.style.height = `${h}px`;
          mEl.classList.toggle('hidden', w < 4 && h < 4);
        }
        return;
      }

      this._updatePointerNdc(e);
      this.raycaster.setFromCamera(this.pointerNdc, this.camera);

      // Phase 2: Floating Stage Constraint Frame Gizmo active drag / hover
      if (this.stageMode === 'asset_stage' && this.floatingConstraintGizmo.group.visible) {
        if (this.floatingConstraintGizmo.dragging) {
          const res = this.floatingConstraintGizmo.updateDrag(this.raycaster, e.shiftKey);
          if (res) {
            this.floatingConstraintParams = res.params;
            this._clearGroup(this.floatingAssetRoot, true);
            const rebuilt = buildEnvironmentElement('env_constraint_frame', res.params);
            rebuilt.group.userData.boundsM = rebuilt.meta?.boundsM || null;
            this.floatingAssetRoot.add(rebuilt.group);
            this.floatingEnvGroup = rebuilt.group;
            this._buildFloatingEnvelope(rebuilt.group);
            const syncErr = measureConstraintFrameErrorMm(rebuilt.group, res.params);
            this.callbacks.onFloatingConstraintChanged?.(res.params, syncErr, res.handleId);
          }
          return;
        }
        const hits = this.raycaster.intersectObjects(this.floatingConstraintGizmo.getPickMeshes(), false);
        this.floatingConstraintGizmo.setHover(hits.length > 0 ? hits[0].object : null);
        return;
      }

      // Phase 2: Project Scene Gizmo drag / hover
      if (this.stageMode === 'project_scene') {
        this.projectScene.handlePointerMove(this.raycaster, e.shiftKey);
        return;
      }

      // Stage A: Project Page Independent Floating 3D Rotation Marking — spherical drag + hover reticle
      if (this.stageMode === 'project_marking_isolated') {
        if (this._isoDragState) {
          const ds = this._isoDragState;
          if (!ds.moved && Math.hypot(e.clientX - ds.startX, e.clientY - ds.startY) < 4) {
            return;
          }
          const hitWorld = new THREE.Vector3();
          if (this.raycaster.ray.intersectPlane(ds.dragPlaneWorld, hitWorld)) {
            this.isolatedPivotGroup.updateMatrixWorld(true);
            const hitLocal = this.isolatedPivotGroup.worldToLocal(hitWorld.clone());
            const delta = hitLocal.sub(ds.surfLocal);
            if (e.shiftKey) {
              // Shift + Drag: adjust standoff distance along current aim direction
              const newDistM = Math.max(0.005, Math.min(0.8, delta.dot(ds.curAimLocal)));
              ds.standoffM = newDistM;
              ds.lastStandoffMm = Math.round(newDistM * 10000) / 10;
              ds.moved = true;
              this.isoDragGuideSphere.scale.setScalar(newDistM);
            } else if (delta.lengthSq() > 1e-8) {
              // Standard Drag: constant-radius spherical normal drag (strictly preserves standoffM!)
              const dir = delta.normalize();
              // Soft hemisphere guard: allow up to ~98 deg tilt from surface normal, preventing solid penetration
              const dotN = dir.dot(ds.origNormLocal);
              if (dotN < -0.15) {
                dir.addScaledVector(ds.origNormLocal, -0.15 - dotN).normalize();
              }
              ds.curAimLocal.copy(dir);
              ds.lastAimLocal = [
                Math.round(dir.x * 100000) / 100000,
                Math.round(dir.y * 100000) / 100000,
                Math.round(dir.z * 100000) / 100000,
              ];
              ds.moved = true;
            }
            const newTip = ds.surfLocal.clone().addScaledVector(ds.curAimLocal, ds.standoffM);
            this.isoDragHandleMesh.position.copy(newTip);
            this.isoDragHandleMesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), ds.curAimLocal);
            this.isoDragHandleProxy.position.copy(newTip);
            this.isoSelectedMesh.position.copy(newTip);
            this.callbacks.onIsolatedPointNormalDragged?.(ds.pointIndex, ds.lastAimLocal, {
              final: false,
              standoffMm: ds.lastStandoffMm,
            });
          }
          return;
        }

        // Hover grab cue over draggable tip handles
        const grabTargets = [];
        if (this.isoDragHandleProxy.visible) grabTargets.push(this.isoDragHandleProxy);
        if (this.isoNormalInstanced.count > 0) grabTargets.push(this.isoNormalInstanced);
        if (this.isoAnomalyInstanced.count > 0) grabTargets.push(this.isoAnomalyInstanced);
        if (grabTargets.length && this.raycaster.intersectObjects(grabTargets, false).length > 0) {
          dom.style.cursor = 'grab';
          this.isolatedHoverRing.visible = false;
          return;
        }
        dom.style.cursor = this.isolatedMarkingEnabled ? 'crosshair' : '';

        if (!this.isolatedMarkingEnabled || !this.isolatedProductMeshes.length) {
          this.isolatedHoverRing.visible = false;
          return;
        }
        const hits = this.raycaster.intersectObjects(this.isolatedProductMeshes, false);
        if (hits.length > 0) {
          const hit = hits[0];
          const ptLocal = this.isolatedPivotGroup.worldToLocal(hit.point.clone());
          let normalLocal = new THREE.Vector3(0, 0, 1);
          if (hit.face) {
            const worldNorm = hit.face.normal.clone().transformDirection(hit.object.matrixWorld).normalize();
            if (worldNorm.dot(this.raycaster.ray.direction) > 0) worldNorm.negate();
            const invPivot = new THREE.Matrix4().copy(this.isolatedPivotGroup.matrixWorld).invert();
            normalLocal = worldNorm.transformDirection(invPivot).normalize();
          }
          this.isolatedHoverRing.position.copy(ptLocal).addScaledVector(normalLocal, 0.0018);
          this.isolatedHoverRing.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), normalLocal);
          this.isolatedHoverRing.visible = true;
        } else {
          this.isolatedHoverRing.visible = false;
        }
        return;
      }

      if (!this.markingEnabled || !this.productMeshes.length || this.stageMode !== 'workspace') {
        this.hoverRing.visible = false;
        return;
      }
      const hits = this.raycaster.intersectObjects(this.productMeshes, false);
      if (hits.length > 0) {
        const ptZUp = this.zUpRoot.worldToLocal(hits[0].point.clone());
        this.hoverRing.position.set(ptZUp.x, ptZUp.y, ptZUp.z + 0.002);
        this.hoverRing.visible = true;
      } else {
        this.hoverRing.visible = false;
      }
    });

    const finishBoxDrag = (e) => {
      if (!this._boxDragState) return false;
      const b = this._boxDragState;
      this._boxDragState = null;
      this.controls.enabled = true;
      const mEl = this._boxAssignOpts?.marqueeEl;
      if (mEl) mEl.classList.add('hidden');
      const rect = dom.getBoundingClientRect();
      const endX = e ? (e.clientX - rect.left) : b.curX;
      const endY = e ? (e.clientY - rect.top) : b.curY;
      const w = Math.abs(endX - b.startX);
      const h = Math.abs(endY - b.startY);
      const shiftKey = Boolean(e?.shiftKey || b.shiftKey);
      const altKey = Boolean(e?.altKey || b.altKey);
      const projected = this._projectActiveProductPointsToScreen(rect);
      if (w >= 6 || h >= 6) {
        const minX = Math.min(b.startX, endX);
        const maxX = Math.max(b.startX, endX);
        const minY = Math.min(b.startY, endY);
        const maxY = Math.max(b.startY, endY);
        const picked = [];
        for (const p of projected) {
          const inTcp = p.tx >= minX && p.tx <= maxX && p.ty >= minY && p.ty <= maxY;
          const inSurf = p.sx >= minX && p.sx <= maxX && p.sy >= minY && p.sy <= maxY;
          if (inTcp || inSurf) picked.push(p.idx);
        }
        const mode = altKey ? 'subtract' : (shiftKey ? 'add' : 'replace');
        this._boxAssignOpts?.onPointsPicked?.(picked, mode);
      } else {
        // Click pick nearest point within 16px
        let bestIdx = -1;
        let bestDist = 16;
        for (const p of projected) {
          const dTcp = Math.hypot(p.tx - endX, p.ty - endY);
          const dSurf = Math.hypot(p.sx - endX, p.sy - endY);
          const d = Math.min(dTcp, dSurf);
          if (d < bestDist) {
            bestDist = d;
            bestIdx = p.idx;
          }
        }
        if (bestIdx >= 0) {
          const mode = altKey ? 'subtract' : (shiftKey ? 'add' : 'toggle');
          this._boxAssignOpts?.onPointsPicked?.([bestIdx], mode);
        }
      }
      return true;
    };

    const finishIsoNormalDrag = () => {
      if (!this._isoDragState) return false;
      const ds = this._isoDragState;
      this._isoDragState = null;
      this.controls.enabled = true;
      this.isoDragGuideSphere.visible = false;
      dom.style.cursor = this.isolatedMarkingEnabled ? 'crosshair' : '';
      if (ds.moved) {
        this.callbacks.onIsolatedPointNormalDragged?.(ds.pointIndex, ds.lastAimLocal, {
          final: true,
          standoffMm: ds.lastStandoffMm,
        });
      }
      return true;
    };
    window.addEventListener('pointerup', (e) => {
      finishBoxDrag(e);
      finishIsoNormalDrag();
    });
    window.addEventListener('pointercancel', () => {
      if (this._boxDragState) {
        this._boxDragState = null;
        this.controls.enabled = true;
        this._boxAssignOpts?.marqueeEl?.classList.add('hidden');
      }
      finishIsoNormalDrag();
    });

    dom.addEventListener('pointerup', (e) => {
      if (e.button !== 0) return;
      if (this._boxDragState) {
        finishBoxDrag(e);
        return;
      }
      if (this._isoDragState) {
        finishIsoNormalDrag();
        return;
      }
      const moveDist = Math.hypot(
        e.clientX - this._pointerDownPos.x,
        e.clientY - this._pointerDownPos.y
      );

      if (this.floatingConstraintGizmo.dragging) {
        this.floatingConstraintGizmo.endDrag();
        this.controls.enabled = true;
        return;
      }

      if (this.stageMode === 'project_scene') {
        this._updatePointerNdc(e);
        this.raycaster.setFromCamera(this.pointerNdc, this.camera);
        this.projectScene.handlePointerUp(this.raycaster, moveDist <= 5);
        this.controls.enabled = true;
        return;
      }

      // Stage A: Project Page Independent Floating 3D Rotation Marking click/pick
      if (this.stageMode === 'project_marking_isolated') {
        if (moveDist > 5) return;
        this._updatePointerNdc(e);
        this.raycaster.setFromCamera(this.pointerNdc, this.camera);

        // 1. Pick isolated waypoint sphere first (3D <-> list sync)
        const isoPickTargets = [];
        if (this.isoNormalInstanced.count > 0) isoPickTargets.push(this.isoNormalInstanced);
        if (this.isoAnomalyInstanced.count > 0) isoPickTargets.push(this.isoAnomalyInstanced);
        if (isoPickTargets.length) {
          const ptHits = this.raycaster.intersectObjects(isoPickTargets, false);
          if (ptHits.length > 0 && ptHits[0].instanceId !== undefined) {
            const hit = ptHits[0];
            const origIdx = hit.object === this.isoAnomalyInstanced
              ? this._isoAnomPickMap[hit.instanceId]
              : this._isoNormPickMap[hit.instanceId];
            if (origIdx !== undefined && this.callbacks.onIsolatedPointSelected) {
              this.callbacks.onIsolatedPointSelected(origIdx);
              return;
            }
          }
        }

        // 2. Unobstructed 360-deg surface marking directly in product local frame F_P
        if (this.isolatedMarkingEnabled && this.isolatedProductMeshes.length) {
          const t0 = performance.now();
          const hits = this.raycaster.intersectObjects(this.isolatedProductMeshes, false);
          if (hits.length > 0) {
            const hit = hits[0];
            const ptLocal = this.isolatedPivotGroup.worldToLocal(hit.point.clone());
            let normalLocal = new THREE.Vector3(0, 0, 1);
            if (hit.face) {
              const worldNorm = hit.face.normal.clone().transformDirection(hit.object.matrixWorld).normalize();
              if (worldNorm.dot(this.raycaster.ray.direction) > 0) worldNorm.negate();
              const invPivot = new THREE.Matrix4().copy(this.isolatedPivotGroup.matrixWorld).invert();
              normalLocal = worldNorm.transformDirection(invPivot).normalize();
            }
            const pickMs = Math.round((performance.now() - t0) * 100) / 100;
            this.callbacks.onIsolatedSurfaceMarked?.({
              localPos: [
                Math.round(ptLocal.x * 10000) / 10000,
                Math.round(ptLocal.y * 10000) / 10000,
                Math.round(ptLocal.z * 10000) / 10000,
              ],
              localNormal: [
                Math.round(normalLocal.x * 1000) / 1000,
                Math.round(normalLocal.y * 1000) / 1000,
                Math.round(normalLocal.z * 1000) / 1000,
              ],
              pickMs,
            });
          }
        }
        return;
      }

      if (moveDist > 5 || this.stageMode !== 'workspace') return;

      this._updatePointerNdc(e);
      this.raycaster.setFromCamera(this.pointerNdc, this.camera);

      // 1. Check waypoint sphere selection first (bidirectional sync with list!)
      const pickTargets = [];
      if (this.normalInstanced.count > 0) pickTargets.push(this.normalInstanced);
      if (this.anomalyInstanced.count > 0) pickTargets.push(this.anomalyInstanced);
      if (pickTargets.length) {
        const ptHits = this.raycaster.intersectObjects(pickTargets, false);
        if (ptHits.length > 0 && ptHits[0].instanceId !== undefined) {
          const hit = ptHits[0];
          const origIdx = hit.object === this.anomalyInstanced
            ? this._anomPickMap[hit.instanceId]
            : this._normPickMap[hit.instanceId];
          if (origIdx !== undefined && this.callbacks.onPointSelected) {
            this.callbacks.onPointSelected(origIdx);
            return;
          }
        }
      }

      // 2. Surface marking click (< 2ms raycast, strictly decoupled from trajectory planning!)
      if (this.markingEnabled && this.productMeshes.length && this.activeProductMeta) {
        const t0 = performance.now();
        const hits = this.raycaster.intersectObjects(this.productMeshes, false);
        if (hits.length > 0) {
          const hit = hits[0];
          const ptZUp = this.zUpRoot.worldToLocal(hit.point.clone());
          let normalZUp = new THREE.Vector3(0, 0, 1);
          if (hit.face) {
            const worldNormal = hit.face.normal
              .clone()
              .transformDirection(hit.object.matrixWorld)
              .normalize();
            normalZUp.set(worldNormal.x, -worldNormal.z, worldNormal.y).normalize();
            if (normalZUp.z < 0.05) normalZUp.set(0, 0, 1);
          }
          const origin = this.activeProductMeta.originWorldM;
          const pickMs = Math.round((performance.now() - t0) * 100) / 100;
          if (this.callbacks.onSurfaceMarked) {
            this.callbacks.onSurfaceMarked({
              localPos: [
                Math.round((ptZUp.x - origin[0]) * 10000) / 10000,
                Math.round((ptZUp.y - origin[1]) * 10000) / 10000,
                Math.round((ptZUp.z - origin[2]) * 10000) / 10000,
              ],
              localNormal: [
                Math.round(normalZUp.x * 1000) / 1000,
                Math.round(normalZUp.y * 1000) / 1000,
                Math.round(normalZUp.z * 1000) / 1000,
              ],
              pickMs,
            });
          }
        }
      }
    });

    // Safety net: restore OrbitControls if pointer is released outside the WebGL canvas
    const releaseAnyGizmo = () => {
      if (this.floatingConstraintGizmo.dragging) {
        this.floatingConstraintGizmo.endDrag();
        this.controls.enabled = true;
      }
      if (this.projectScene.constraintGizmo.dragging || this.projectScene.entityGizmo.dragging) {
        this.projectScene.constraintGizmo.endDrag();
        this.projectScene.entityGizmo.endDrag();
        this.controls.enabled = true;
      }
    };
    window.addEventListener('pointerup', releaseAnyGizmo);
    window.addEventListener('pointercancel', releaseAnyGizmo);
  }

  _updatePointerNdc(e) {
    const rect = this.renderer.domElement.getBoundingClientRect();
    this.pointerNdc.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
    this.pointerNdc.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
  }

  _loadGlbCached(url) {
    if (this.glbCache.has(url)) {
      return Promise.resolve(this.glbCache.get(url));
    }
    return new Promise((resolve) => {
      this.loader.load(
        url,
        (gltf) => {
          gltf.scene.traverse((obj) => {
            obj.userData.fromGlbCache = true;
            if (obj.isMesh) {
              obj.castShadow = true;
              obj.receiveShadow = true;
            }
          });
          this.glbCache.set(url, gltf.scene);
          resolve(gltf.scene);
        },
        undefined,
        () => resolve(null)
      );
    });
  }

  _clearGroup(grp, disposeProcedural = false) {
    while (grp.children.length) {
      const child = grp.children[0];
      grp.remove(child);
      if (disposeProcedural) {
        child.traverse((node) => {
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
  }

  renderFrame() {
    const now = performance.now();
    const dt = Math.min(0.05, Math.max(0.001, (now - this._lastFrameMs) / 1000));
    this._lastFrameMs = now;
    this._stageElapsedSec += dt;

    this.controls.update();
    if (this.stageMode === 'asset_stage') {
      if (this.floatingAutoRotate && !this.floatingConstraintGizmo.dragging && !this.floatingConstraintGizmo.group.visible) {
        this.floatingAssetRoot.rotation.z += dt * 0.35;
      }
      if (this.floatingVfx?.updateVfx) {
        this.floatingVfx.updateVfx(dt, this.floatingToolJogActive, this._stageElapsedSec);
      }
    } else if (this.stageMode === 'product_floating') {
      if (this.productFloatingAutoRotate) {
        this.productFloatingMeshRoot.rotation.z += dt * 0.35;
        this.productFloatingBBoxGroup.rotation.z = this.productFloatingMeshRoot.rotation.z;
      }
    } else if (this.stageMode === 'project_scene') {
      this.projectScene.updateFrame(dt);
    }

    this.renderer.render(this.scene, this.camera);
    if (this.stageMode === 'project_marking_isolated' && this.isolatedPipConfig.enabled) {
      this._renderIsolatedWorldPip();
    }

    this._fpsFrames += 1;
    if (now - this._fpsWindowStart >= 500) {
      this.currentFps = Math.round((this._fpsFrames * 1000) / (now - this._fpsWindowStart));
      this._fpsFrames = 0;
      this._fpsWindowStart = now;
    }
  }
}
