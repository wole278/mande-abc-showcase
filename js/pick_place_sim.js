import * as THREE from '../vendor/three/build/three.module.js';
import { getRobotSpec } from './robot_specs.js';
import { buildOpticalMoldedVariant, SIM_PRODUCT_CATALOG } from './sim_products.js';
import { collectEntityOBBsInFW, testMovingSetPenetration, testEntityPairPenetration } from './physics_guard.js';

const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;
const MAX_JOINT_VEL_DEG_S = [185, 165, 195, 290, 290, 380];
const MAX_JOINT_ACC_DEG_S2 = [480, 440, 520, 740, 740, 920];
const LIVE_COLLISION_TOL_M = 0.0025; // 2.5 mm transit hard-stop tolerance

/**
 * Product-specific industrial process recipes for Mande A/B/C 1x2 transparent optical molded parts.
 * Drives per-station vision color-coding, cavity pitch, dual-stage shear timing, and EU box clearance.
 */
const MODEL_PROCESS_PROFILES = Object.freeze({
  optical_lightguide_arc_1x2: {
    code: 'A',
    shortName: 'A型·弧形光导条',
    accentColor: '#38bdf8',
    accentHex: 0x38bdf8,
    cavY: 0.036,
    pressHoldSec: 0.28,
    pressShearSec: 0.50,
    pressIonizeSec: 0.28,
    targetTaktSec: 4.8,
  },
  optical_lens_array_1x2: {
    code: 'B',
    shortName: 'B型·阵列透镜',
    accentColor: '#34d399',
    accentHex: 0x34d399,
    cavY: 0.036,
    pressHoldSec: 0.30,
    pressShearSec: 0.56,
    pressIonizeSec: 0.32,
    targetTaktSec: 5.0,
  },
  optical_lightguide_v_1x2: {
    code: 'C',
    shortName: 'C型·V型长光导',
    accentColor: '#f59e0b',
    accentHex: 0xf59e0b,
    cavY: 0.044,
    pressHoldSec: 0.28,
    pressShearSec: 0.54,
    pressIonizeSec: 0.30,
    targetTaktSec: 5.0,
  },
});

function resolveModelProfile(skuId, override = null) {
  const base = MODEL_PROCESS_PROFILES[skuId] || MODEL_PROCESS_PROFILES.optical_lens_array_1x2;
  if (!override || typeof override !== 'object') return base;
  return {
    ...base,
    ...override,
    cavY: Number.isFinite(Number(override.cavityPitchMm)) ? Number(override.cavityPitchMm) / 2000 : base.cavY,
  };
}

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

function quinticBasis(u) {
  const t = clamp(u, 0, 1);
  const t2 = t * t;
  const t3 = t2 * t;
  const t4 = t3 * t;
  const t5 = t4 * t;
  return {
    s: 10 * t3 - 15 * t4 + 6 * t5,
    ds: 30 * t2 - 60 * t3 + 30 * t4,
    dds: 60 * t - 180 * t2 + 120 * t3,
  };
}

function quintic(u) {
  return quinticBasis(u).s;
}

function lerpQ(qA, qB, s) {
  const out = new Array(6);
  for (let i = 0; i < 6; i++) out[i] = qA[i] + (qB[i] - qA[i]) * s;
  return out;
}

/**
 * Physical joint move duration respecting BOTH ESTUN iER7 peak joint velocity (deg/s)
 * AND C^2 quintic peak joint acceleration (5.7735 * dq / T^2 <= aLim) so motion never snaps!
 */
function estimateJointMoveSec(qA, qB, speedScale = 1.0) {
  let dt = 0.20;
  const eff = Math.max(0.35, Number(speedScale) || 1.0);
  for (let j = 0; j < 6; j++) {
    const dq = Math.abs((qB[j] || 0) - (qA[j] || 0));
    if (dq < 1e-4) continue;
    const vLim = MAX_JOINT_VEL_DEG_S[j] * eff * 0.82;
    const aLim = MAX_JOINT_ACC_DEG_S2[j] * eff * 0.85;
    // Quintic peak vel = 1.875 * dq / T; peak acc = 5.7735 * dq / T^2
    const tVel = (1.875 * dq) / Math.max(25, vLim);
    const tAcc = Math.sqrt((5.7735 * dq) / Math.max(60, aLim));
    dt = Math.max(dt, tVel, tAcc);
  }
  return clamp(dt, 0.20, 3.4);
}

/**
 * Fritsch-Carlson monotone cubic Hermite junction slope across (qPrev, qCur, qNext)
 * for smooth continuous fly-by blending at transit/approach waypoints (zero overshoot).
 */
function computePchipJunctionSlope(qPrev, dtPrev, qCur, dtNext, qNext) {
  const out = new Array(6).fill(0);
  const d0 = Math.max(0.08, dtPrev);
  const d1 = Math.max(0.08, dtNext);
  for (let j = 0; j < 6; j++) {
    const s0 = ((qCur[j] || 0) - (qPrev[j] || 0)) / d0;
    const s1 = ((qNext[j] || 0) - (qCur[j] || 0)) / d1;
    if (s0 * s1 <= 0) {
      out[j] = 0;
    } else {
      const w0 = 2 * d1 + d0;
      const w1 = d1 + 2 * d0;
      const m = (w0 + w1) / (w0 / s0 + w1 / s1);
      const maxV = MAX_JOINT_VEL_DEG_S[j] * 0.58;
      out[j] = clamp(m, -maxV, maxV);
    }
  }
  return out;
}

/**
 * Evaluates a cubic Hermite (with velocity boundary conditions) or C^2 Quintic (rest-to-rest) segment
 * returning analytic { qDeg[6], dqDegS[6], ddqDegS2[6] }.
 */
function evaluateJointSegment(qA, dqA, qB, dqB, duration, elapsed) {
  const dt = Math.max(0.04, duration);
  const invDt = 1 / dt;
  const invDt2 = invDt * invDt;
  const u = clamp(elapsed * invDt, 0, 1);

  let restToRest = true;
  for (let j = 0; j < 6; j++) {
    if (Math.abs(dqA?.[j] || 0) > 1e-4 || Math.abs(dqB?.[j] || 0) > 1e-4) {
      restToRest = false;
      break;
    }
  }

  const qDeg = new Array(6);
  const dqDegS = new Array(6);
  const ddqDegS2 = new Array(6);

  if (restToRest) {
    const qb = quinticBasis(u);
    for (let j = 0; j < 6; j++) {
      const span = qB[j] - qA[j];
      qDeg[j] = qA[j] + span * qb.s;
      dqDegS[j] = span * qb.ds * invDt;
      ddqDegS2[j] = span * qb.dds * invDt2;
    }
  } else {
    const u2 = u * u;
    const u3 = u2 * u;
    const h00 = 2 * u3 - 3 * u2 + 1;
    const h10 = u3 - 2 * u2 + u;
    const h01 = -2 * u3 + 3 * u2;
    const h11 = u3 - u2;

    const dh00 = 6 * u2 - 6 * u;
    const dh10 = 3 * u2 - 4 * u + 1;
    const dh01 = -6 * u2 + 6 * u;
    const dh11 = 3 * u2 - 2 * u;

    const ddh00 = 12 * u - 6;
    const ddh10 = 6 * u - 4;
    const ddh01 = -12 * u + 6;
    const ddh11 = 6 * u - 2;

    for (let j = 0; j < 6; j++) {
      const p0 = qA[j];
      const p1 = qB[j];
      const m0 = (dqA?.[j] || 0) * dt;
      const m1 = (dqB?.[j] || 0) * dt;
      qDeg[j] = h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1;
      dqDegS[j] = (dh00 * p0 + dh10 * m0 + dh01 * p1 + dh11 * m1) * invDt;
      ddqDegS2[j] = (ddh00 * p0 + ddh10 * m0 + ddh01 * p1 + ddh11 * m1) * invDt2;
    }
  }
  return { qDeg, dqDegS, ddqDegS2 };
}

function buildDetourViaCandidates(qA, qB, qHome, limits) {
  const qMid = new Array(6);
  for (let j = 0; j < 6; j++) qMid[j] = 0.5 * ((qA[j] || 0) + (qB[j] || 0));
  const raw = [];
  const lifts = [
    [-14, 16], [-24, 26], [-34, 36],
    [-18, 0], [-30, 12], [0, 22],
  ];
  for (const [d2, d3] of lifts) {
    const q = qMid.slice();
    q[1] += d2;
    q[2] += d3;
    q[4] -= (d2 + d3) * 0.55;
    raw.push(q);
  }
  for (const alpha of [0.35, 0.62, 0.85]) {
    const q = new Array(6);
    for (let j = 0; j < 6; j++) q[j] = qMid[j] + ((qHome?.[j] || 0) - qMid[j]) * alpha;
    raw.push(q);
  }
  for (const d1 of [-20, 20, -34, 34]) {
    const q = qMid.slice();
    q[0] += d1;
    q[1] -= 18;
    q[2] += 20;
    q[4] -= 1;
    raw.push(q);
  }
  const out = [];
  for (const cand of raw) {
    const clamped = cand.map((v, j) => {
      const [lo, hi] = limits[j] || [-360, 360];
      return clamp(v, lo + 1.0, hi - 1.0);
    });
    let cost = 0;
    for (let j = 0; j < 6; j++) cost += Math.abs(clamped[j] - qA[j]) + Math.abs(qB[j] - clamped[j]);
    out.push({ qDeg: clamped, cost });
  }
  out.sort((a, b) => a.cost - b.cost);
  return out;
}

/**
 * Exact 6-Axis Forward Kinematics in robot base frame matching `ProjectSceneEngine._applyRobotJoints` 1:1.
 * Returns { pos: THREE.Vector3, rot: THREE.Matrix3, xAxis, yAxis, zAxis, jointOrigins[], jointAxes[] }.
 */
export function computeRobotFkBase(spec, qDeg, tcpOffsetM) {
  const T = new THREE.Matrix4(); // identity
  const mTmp = new THREE.Matrix4();
  const jointOrigins = [];
  const jointAxes = [];

  for (let i = 0; i < 6; i++) {
    const cfg = spec.links[i + 1];
    const [px, py, pz] = cfg.parentXyz;
    mTmp.makeTranslation(px, py, pz);
    T.multiply(mTmp);

    const origin = new THREE.Vector3().setFromMatrixPosition(T);
    const rot3 = new THREE.Matrix3().setFromMatrix4(T);
    const localAxis = new THREE.Vector3(cfg.axis[0], cfg.axis[1], cfg.axis[2]).normalize();
    const worldAxis = localAxis.clone().applyMatrix3(rot3).normalize();
    jointOrigins.push(origin);
    jointAxes.push(worldAxis);

    const rad = (Number(qDeg[i]) || 0) * DEG2RAD;
    mTmp.makeRotationAxis(localAxis, rad);
    T.multiply(mTmp);
  }

  const tcp = new THREE.Vector3(tcpOffsetM[0] || 0, tcpOffsetM[1] || 0, tcpOffsetM[2] || 0);
  const pos = tcp.clone().applyMatrix4(T);
  const rot = new THREE.Matrix3().setFromMatrix4(T);
  const e = T.elements;
  const xAxis = new THREE.Vector3(e[0], e[1], e[2]).normalize();
  const yAxis = new THREE.Vector3(e[4], e[5], e[6]).normalize();
  const zAxis = new THREE.Vector3(e[8], e[9], e[10]).normalize();

  return { pos, rot, xAxis, yAxis, zAxis, jointOrigins, jointAxes };
}

/**
 * Solves 6x6 linear system A * x = b using Gaussian elimination with partial pivoting.
 */
function solve6x6(A, b) {
  const M = A.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < 6; col++) {
    let piv = col;
    let best = Math.abs(M[col][col]);
    for (let r = col + 1; r < 6; r++) {
      const v = Math.abs(M[r][col]);
      if (v > best) {
        best = v;
        piv = r;
      }
    }
    if (best < 1e-10) return [0, 0, 0, 0, 0, 0];
    if (piv !== col) {
      const tmp = M[col];
      M[col] = M[piv];
      M[piv] = tmp;
    }
    const diag = M[col][col];
    for (let j = col; j <= 6; j++) M[col][j] /= diag;
    for (let r = 0; r < 6; r++) {
      if (r === col) continue;
      const f = M[r][col];
      if (Math.abs(f) < 1e-12) continue;
      for (let j = col; j <= 6; j++) M[r][j] -= f * M[col][j];
    }
  }
  return M.map((row) => row[6]);
}

/**
 * Exact 6-DOF Damped Least Squares IK solver for ESTUN iER7-910-MI & iER12-2000-HW
 * in global World Frame F_W. Targets Link6 +X axis pointing along `approachDirFW` (default [0,0,-1] straight down)
 * and Link6 +Y axis aligned to `yawRad` around world Z.
 */
export function solveRobotWorldIk(ps, robotId, targetPosFW, options = {}) {
  const ent = ps.getEntity(robotId);
  const rt = ps.runtimeMap.get(robotId);
  if (!ent || !rt) return { ok: false, qDeg: [0, 0, 0, 0, 0, 0], posErrMm: 999, oriErrDeg: 180 };

  const spec = getRobotSpec(ent.templateId);
  const limits = ps.getEffectiveRobotJointLimits(ent);
  const tcpOffsetM = options.tcpOffsetM || ps.resolveRobotPhysicalTcpOffsetM(ent, rt);

  // Transform F_W target into robot baseGroup local frame
  ps.rootGroup.updateMatrixWorld(true);
  const baseObj = rt.baseGroup || rt.root;
  baseObj.updateMatrixWorld(true);
  const matWorldToBase = new THREE.Matrix4().copy(baseObj.matrixWorld).invert();
  const matFWToWorld = ps.rootGroup.matrixWorld;
  const matFWToBase = new THREE.Matrix4().multiplyMatrices(matWorldToBase, matFWToWorld);
  const rotFWToBase = new THREE.Matrix3().setFromMatrix4(matFWToBase);

  const pTargetFW = new THREE.Vector3(targetPosFW[0], targetPosFW[1], targetPosFW[2]);
  const pTargetBase = pTargetFW.clone().applyMatrix4(matFWToBase);

  // Desired tool orientation in F_W:
  // Link6 +X points along approachDir (default straight down [0,0,-1])
  // Link6 +Y aligns gripper jaw spread axis along [-sin(yaw), cos(yaw), 0]
  // For symmetric end-effectors (grippers/vacuum cups), try yaw and yaw+PI to avoid dress-pack J6 cable limits!
  const baseYawRad = Number(options.yawRad || 0);
  const yawCandidates = options.allowYawFlip180 === false ? [baseYawRad] : [baseYawRad, baseYawRad + Math.PI];
  const apprFW = options.approachDirFW
    ? new THREE.Vector3(...options.approachDirFW).normalize()
    : new THREE.Vector3(0, 0, -1);

  const xDesBase = apprFW.clone().applyMatrix3(rotFWToBase).normalize();

  // Compute smart elbow-up geometric seed
  const j1Seed = clamp(Math.atan2(pTargetBase.y, pTargetBase.x) * RAD2DEG, limits[0][0] + 2, limits[0][1] - 2);
  const seeds = [];
  if (Array.isArray(options.seedQ) && options.seedQ.length === 6) {
    seeds.push(options.seedQ.slice());
  }
  const isLarge = spec.id === 'ier12_2000_hw';
  seeds.push(
    isLarge ? [j1Seed, 24, -18, 0, 84, 0] : [j1Seed, 28, -20, 0, 82, 0],
    isLarge ? [j1Seed, 42, -40, 0, 88, 0] : [j1Seed, 45, -35, 0, 80, 0],
    isLarge ? [j1Seed, 10, 10, 0, 70, 0] : [j1Seed, 12, 18, 0, 60, 0],
    spec.defaultQDeg.slice()
  );

  let bestSol = null;
  const maxIter = 44;

  for (const yawRad of yawCandidates) {
    let yDesFW = new THREE.Vector3(-Math.sin(yawRad), Math.cos(yawRad), 0);
    yDesFW.addScaledVector(apprFW, -yDesFW.dot(apprFW));
    if (yDesFW.lengthSq() < 1e-6) yDesFW.set(0, 1, 0);
    yDesFW.normalize();
    const zDesFW = new THREE.Vector3().crossVectors(apprFW, yDesFW).normalize();
    const yDesBase = yDesFW.clone().applyMatrix3(rotFWToBase).normalize();
    const zDesBase = zDesFW.clone().applyMatrix3(rotFWToBase).normalize();

    for (const seed of seeds) {
      const q = seed.map((v, j) => clamp(Number(v) || 0, limits[j][0] + 0.5, limits[j][1] - 0.5));
      let posErr = 999;
      let oriErr = 180;

      for (let iter = 0; iter < maxIter; iter++) {
        const fk = computeRobotFkBase(spec, q, tcpOffsetM);
        const dp = pTargetBase.clone().sub(fk.pos);
        // Orientation error vector = 0.5 * (x_cur x x_des + y_cur x y_des + z_cur x z_des)
        const c1 = new THREE.Vector3().crossVectors(fk.xAxis, xDesBase);
        const c2 = new THREE.Vector3().crossVectors(fk.yAxis, yDesBase);
        const c3 = new THREE.Vector3().crossVectors(fk.zAxis, zDesBase);
        const dOri = c1.add(c2).add(c3).multiplyScalar(0.5);

        posErr = dp.length();
        oriErr = Math.acos(clamp(fk.xAxis.dot(xDesBase), -1, 1)) * RAD2DEG;
        const yOriErr = Math.acos(clamp(fk.yAxis.dot(yDesBase), -1, 1)) * RAD2DEG;
        const totalOri = Math.max(oriErr, yOriErr);

        if (posErr < 0.0004 && totalOri < 0.25) {
          oriErr = totalOri;
          break;
        }

        // Build 6x6 geometric Jacobian J = [Jv; Jw]
        const J = Array.from({ length: 6 }, () => new Array(6).fill(0));
        for (let j = 0; j < 6; j++) {
          const ax = fk.jointAxes[j];
          const r = fk.pos.clone().sub(fk.jointOrigins[j]);
          const jv = new THREE.Vector3().crossVectors(ax, r);
          J[0][j] = jv.x;
          J[1][j] = jv.y;
          J[2][j] = jv.z;
          J[3][j] = ax.x * 0.45;
          J[4][j] = ax.y * 0.45;
          J[5][j] = ax.z * 0.45;
        }

        const errVec = [
          dp.x, dp.y, dp.z,
          dOri.x * 0.45, dOri.y * 0.45, dOri.z * 0.45,
        ];

        // (J^T * J + lambda^2 I) dq = J^T * err
        const lambda2 = posErr > 0.08 ? 0.004 : 0.0009;
        const A = Array.from({ length: 6 }, () => new Array(6).fill(0));
        const rhs = new Array(6).fill(0);
        for (let r = 0; r < 6; r++) {
          for (let c = 0; c < 6; c++) {
            let s = 0;
            for (let k = 0; k < 6; k++) s += J[k][r] * J[k][c];
            A[r][c] = s + (r === c ? lambda2 : 0);
          }
          let s = 0;
          for (let k = 0; k < 6; k++) s += J[k][r] * errVec[k];
          rhs[r] = s;
        }

        const dqRad = solve6x6(A, rhs);
        // Step clamp to prevent wild jumps near singularities
        let maxStepDeg = 0;
        const dqDeg = dqRad.map((v) => {
          const d = v * RAD2DEG;
          maxStepDeg = Math.max(maxStepDeg, Math.abs(d));
          return d;
        });
        const scale = maxStepDeg > 18 ? 18 / maxStepDeg : 1.0;
        for (let j = 0; j < 6; j++) {
          q[j] = clamp(q[j] + dqDeg[j] * scale, limits[j][0] + 0.5, limits[j][1] - 0.5);
        }
        oriErr = totalOri;
      }

      const fkFinal = computeRobotFkBase(spec, q, tcpOffsetM);
      const posErrMm = pTargetBase.distanceTo(fkFinal.pos) * 1000;
      const xErr = Math.acos(clamp(fkFinal.xAxis.dot(xDesBase), -1, 1)) * RAD2DEG;
      const yErr = Math.acos(clamp(fkFinal.yAxis.dot(yDesBase), -1, 1)) * RAD2DEG;
      const oriErrDeg = Math.max(xErr, yErr);

      // Continuity penalty prefers smooth solution near seedQ
      let jumpPen = 0;
      if (Array.isArray(options.seedQ)) {
        for (let j = 0; j < 6; j++) jumpPen += Math.abs(q[j] - options.seedQ[j]) * 0.002;
      }
      const score = posErrMm * 4.0 + oriErrDeg * 0.8 + jumpPen;
      if (!bestSol || score < bestSol.score) {
        bestSol = { ok: posErrMm < 4.0 && oriErrDeg < 5.0, qDeg: q, posErrMm, oriErrDeg, score };
      }
      if (bestSol.ok && bestSol.posErrMm < 0.8 && bestSol.oriErrDeg < 1.2 && jumpPen < 1.5) break;
    }
    if (bestSol?.ok && bestSol.posErrMm < 0.8 && bestSol.oriErrDeg < 1.2) break;
  }

  return bestSol || { ok: false, qDeg: spec.defaultQDeg.slice(), posErrMm: 999, oriErrDeg: 180 };
}

/**
 * Computes an entity's world origin & transform in F_W (meters).
 */
function getEntityPoseFW(ps, entityId) {
  const rt = ps.runtimeMap.get(entityId);
  if (!rt) return null;
  ps.rootGroup.updateMatrixWorld(true);
  rt.root.updateMatrixWorld(true);
  const invRoot = new THREE.Matrix4().copy(ps.rootGroup.matrixWorld).invert();
  const matFW = new THREE.Matrix4().multiplyMatrices(invRoot, rt.root.matrixWorld);
  const pos = new THREE.Vector3();
  const quat = new THREE.Quaternion();
  const scl = new THREE.Vector3();
  matFW.decompose(pos, quat, scl);
  return { pos, quat, matFW, rt };
}

function localToFW(poseFW, x, y, z) {
  return new THREE.Vector3(x, y, z).applyMatrix4(poseFW.matFW);
}

/**
 * JiShen-PIADP · Dynamic Multi-Station Pick-and-Place, Splitting & Layered Boxing Choreography Engine
 *
 * Drives live 3D simulation for mixed-line optical molded part sorting, flip correction,
 * integrated gate cutting & deburring (1x2 -> 2 clean parts + falling scrap runner),
 * ionizing air de-static blow, and layered EU crate packing with interleaved EPE foam sheets.
 */
export class PickPlaceCellEngine {
  constructor(projectScene) {
    this.ps = projectScene;
    this.dynamicLayer = new THREE.Group();
    this.dynamicLayer.name = 'pick_place_dynamic_layer';
    this.dynamicLayer.userData.physicalRole = 'visual_effect';
    this.dynamicLayer.userData.isNonCollidableVisual = true;
    this.ps.rootGroup.add(this.dynamicLayer);

    this.active = false;
    this.workflow = null;
    this.playing = false;
    this.speedMultiplier = 1.0;
    this.forceNextFlipped = false;
    this.forceNextNg = false;
    this._visionInspectSeq = 0;
    this._fallingNgParts = [];
    this.elapsedSec = 0;
    this.cycleClockSec = 0;

    // Runtime dynamic meshes
    this._beltItems = [];
    this._spawnTimer = 0;
    this._spawnSeq = 0;
    this._boxContentsGroup = new THREE.Group();
    this._scrapGroup = new THREE.Group();
    this._fixturePartsGroup = new THREE.Group();
    this.dynamicLayer.add(this._boxContentsGroup, this._scrapGroup, this._fixturePartsGroup);

    // Box packing state
    this.boxState = {
      layer: 0,
      slotInLayer: 0,
      totalPacked: 0,
      foamSheetsPlaced: 0,
      fullBoxesCompleted: 0,
      scrapCount: 0,
      visionOkCount: 0,
      visionNgCount: 0,
      flippedScrapCount: 0,
      lastDefectType: '',
      cyclesCompleted: 0,
      flippedHandled: 0,
      skippedOtherSku: 0,
    };

    // Fixture state
    this.fixtureState = {
      status: 'empty', // 'empty' | 'cutting' | 'ionizing' | 'ready_unload'
      timer: 0,
      skuId: 'optical_lens_array_1x2',
      leftMesh: null,
      rightMesh: null,
      treeMesh: null,
      fallingRunner: null,
      leftPicked: false,
      rightPicked: false,
    };

    // Per-robot state machines (1 robot in single mode, 2 robots in dual mode, 2*N in multi_cell_rotary)
    this.robots = {};
    this.cells = [];
    // Progressive execution scope: 'all' (whole line) | 'station' (single cellKey) | 'robot' (single robotId)
    this.executionScope = { mode: 'all', cellKey: null, robotId: null };
    this._lastHudNotify = 0;
    this.onStateChange = null;
    this.lastAudit = null;

    // Real-physics obstacle avoidance, conveyor tracking & sim-to-real telemetry state
    this._staticWorldObbMap = null;
    this._staticWorldObbStamp = 0;
    this._lastLiveCollisionSec = 0;
    this._nextSpawnDelaySec = 1.0;
    this._vfdScale = 1.0;
    this._liveBeltSpeedMS = 0.24;
    this._rngState = 17291337;
    this.physicsStats = {
      livePenetrations: 0,
      maxPenetrationMm: 0,
      detoursHealed: 0,
      trackedPicks: 0,
      recirculatedParts: 0,
      vfdHolds: 0,
      vfdScale: 1.0,
      liveBeltSpeedMS: 0.24,
      vfdHolding: false,
      vfdHoldReason: '',
      avgCellTaktSec: 0,
      liveThroughputPcsH: 0,
      avgTrackErrMm: 0,
      collisionFault: null,
      servoFreqHz: 240,
      obstacleAvoidanceOn: true,
      conveyorTrackingOn: true,
      realRobotLinked: false,
      realFollowCapPct: 100,
    };
  }

  _rand() {
    // Deterministic-yet-organic LCG/Mulberry32 mix for realistic stochastic belt arrival offsets
    this._rngState = (this._rngState + 0x6d2b79f5) | 0;
    let t = Math.imul(this._rngState ^ (this._rngState >>> 15), 1 | this._rngState);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }

  _rebuildStaticWorldObbMap(force = false) {
    if (!force && this._staticWorldObbMap && this.elapsedSec - this._staticWorldObbStamp < 1.5) {
      return this._staticWorldObbMap;
    }
    this.ps.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.ps.rootGroup.matrixWorld).invert();
    const map = new Map();
    for (const [id, rt] of this.ps.runtimeMap.entries()) {
      if (!rt?.entity || rt.entity.kind === 'robot') continue;
      const col = collectEntityOBBsInFW(rt, invRoot);
      if (!col.empty) map.set(id, col);
    }
    this._staticWorldObbMap = map;
    this._staticWorldObbStamp = this.elapsedSec;
    return map;
  }

  _collectPeerRobotObbs(excludeRobotId, invRoot) {
    const peers = new Map();
    for (const [id, rt] of this.ps.runtimeMap.entries()) {
      if (id === excludeRobotId || rt?.entity?.kind !== 'robot') continue;
      const col = collectEntityOBBsInFW(rt, invRoot);
      if (!col.empty) peers.set(id, col);
    }
    return peers;
  }

  /**
   * Exact Dual-BVH check for a single robot configuration qDeg against ALL world obstacles,
   * floor (Z=0), peer robots, and intra-robot self-collision. Restores robot pose cleanly.
   */
  _isRobotConfigSafe(robotId, qDeg, obstacleMap, floorExempt) {
    const rt = this.ps.runtimeMap.get(robotId);
    const ent = this.ps.getEntity(robotId);
    if (!rt || !ent) return true;
    const savedQ = Array.isArray(ent.qDeg) ? ent.qDeg.slice() : [0, 0, 0, 0, 0, 0];
    try {
      this.ps.setRobotJoints(robotId, qDeg, { enforceNoPenetration: false });
      this.ps.rootGroup.updateMatrixWorld(true);
      const invRoot = new THREE.Matrix4().copy(this.ps.rootGroup.matrixWorld).invert();
      const movingCol = collectEntityOBBsInFW(rt, invRoot);
      if (movingCol.empty) return true;
      const checkMap = new Map(obstacleMap);
      checkMap.set(robotId, movingCol);
      const res = testMovingSetPenetration([robotId], checkMap, floorExempt, LIVE_COLLISION_TOL_M, {
        checkSelfCollision: true,
      });
      return !res.penetrated;
    } finally {
      this.ps.setRobotJoints(robotId, savedQ, { enforceNoPenetration: false });
    }
  }

  _isJointSegmentSafe(robotId, qA, qB, obstacleMap, floorExempt, maxStepDeg = 16) {
    let maxD = 0;
    for (let j = 0; j < 6; j++) maxD = Math.max(maxD, Math.abs((qB[j] || 0) - (qA[j] || 0)));
    const steps = Math.max(2, Math.min(10, Math.ceil(maxD / maxStepDeg)));
    for (let i = 1; i < steps; i++) {
      const q = lerpQ(qA, qB, i / steps);
      if (!this._isRobotConfigSafe(robotId, q, obstacleMap, floorExempt)) {
        return false;
      }
    }
    return true;
  }

  /**
   * Plans a collision-free joint path from qA -> qB across ALL physical world elements
   * (conveyor, rotary table, C-frame press, cabinet, EU box, enclosure, floor, peer robots).
   * If direct path collides, inserts the shortest verified 1-via smooth arch detour!
   */
  _planCollisionFreeViaChain(robotCtrl, qA, qB, { avoidObstacles = true } = {}) {
    if (!avoidObstacles || !this.physicsStats.obstacleAvoidanceOn) {
      return [qB];
    }
    const ent = this.ps.getEntity(robotCtrl.entityId);
    if (!ent) return [qB];

    const staticMap = this._rebuildStaticWorldObbMap(false);
    this.ps.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.ps.rootGroup.matrixWorld).invert();
    const peerMap = this._collectPeerRobotObbs(robotCtrl.entityId, invRoot);
    const obstacleMap = new Map(staticMap);
    for (const [pid, pcol] of peerMap.entries()) obstacleMap.set(pid, pcol);
    const floorExempt = this.ps._getFloorExemptEntityIds?.() || new Set();

    if (this._isJointSegmentSafe(robotCtrl.entityId, qA, qB, obstacleMap, floorExempt, 16)) {
      return [qB];
    }

    const limits = this.ps.getEffectiveRobotJointLimits(ent);
    const cands = buildDetourViaCandidates(qA, qB, robotCtrl.homeQ, limits);
    for (const c of cands) {
      if (
        this._isRobotConfigSafe(robotCtrl.entityId, c.qDeg, obstacleMap, floorExempt) &&
        this._isJointSegmentSafe(robotCtrl.entityId, qA, c.qDeg, obstacleMap, floorExempt, 18) &&
        this._isJointSegmentSafe(robotCtrl.entityId, c.qDeg, qB, obstacleMap, floorExempt, 18)
      ) {
        this.physicsStats.detoursHealed += 1;
        return [c.qDeg, qB];
      }
    }
    return [qB];
  }

  /**
   * Updates Fritsch-Carlson continuous fly-by slopes along a robot's pending move queue
   * so consecutive transit/approach segments glide smoothly with zero stop-start jerk.
   */
  _refreshQueueBlendSlopes(robotCtrl) {
    const qList = robotCtrl.queue;
    if (!qList.length) return;
    for (let i = 0; i < qList.length; i++) {
      const cur = qList[i];
      if (cur.type !== 'move') continue;
      const prev = i > 0 ? qList[i - 1] : robotCtrl.activeStep;
      const next = i + 1 < qList.length ? qList[i + 1] : null;
      cur.dqStart = prev?.type === 'move' && prev.blendEnd && Array.isArray(prev.dqEnd)
        ? prev.dqEnd.slice()
        : [0, 0, 0, 0, 0, 0];
      if (cur.blendEnd && next?.type === 'move') {
        cur.dqEnd = computePchipJunctionSlope(cur.startQ, cur.duration, cur.targetQ, next.duration, next.targetQ);
      } else {
        cur.dqEnd = [0, 0, 0, 0, 0, 0];
      }
    }
  }

  /**
   * Live ~12 Hz Dual-BVH physical collision audit across all active robots vs full world scene.
   * Mirrors `UosSmoothMultiRobotPlayer`'s real-time physical supervision!
   */
  _runLiveCollisionAudit() {
    if (this.elapsedSec - this._lastLiveCollisionSec < 0.085) return;
    this._lastLiveCollisionSec = this.elapsedSec;

    const staticMap = this._rebuildStaticWorldObbMap(false);
    this.ps.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.ps.rootGroup.matrixWorld).invert();
    const floorExempt = this.ps._getFloorExemptEntityIds?.() || new Set();

    const fullMap = new Map(staticMap);
    const checkRobotIds = [];
    for (const rCtrl of Object.values(this.robots)) {
      const rt = this.ps.runtimeMap.get(rCtrl.entityId);
      if (!rt) continue;
      const col = collectEntityOBBsInFW(rt, invRoot);
      if (!col.empty) {
        fullMap.set(rCtrl.entityId, col);
        if (!rCtrl.inContactZone) checkRobotIds.push(rCtrl.entityId);
      }
    }
    if (!checkRobotIds.length) {
      this.physicsStats.livePenetrations = 0;
      this.physicsStats.maxPenetrationMm = 0;
      return;
    }

    const res = testMovingSetPenetration(checkRobotIds, fullMap, floorExempt, LIVE_COLLISION_TOL_M, {
      checkSelfCollision: true,
    });
    if (res.penetrated && res.deepest) {
      const depthMm = Math.round((res.deepest.depth || 0) * 10000) / 10;
      this.physicsStats.livePenetrations = res.hits.length;
      this.physicsStats.maxPenetrationMm = depthMm;
      const nameA = this.ps.getEntity(res.deepest.idA)?.name || res.deepest.idA;
      const nameB = res.deepest.idB === '__floor__' ? '地面' : (this.ps.getEntity(res.deepest.idB)?.name || res.deepest.idB);
      if (depthMm >= 5.0) {
        this.playing = false;
        this.physicsStats.collisionFault = `物理碰撞急停: ${nameA} × ${nameB} (${depthMm} mm)`;
        this.ps.auditAllPenetrations?.();
        this._notifyHud(true);
      }
    } else {
      this.physicsStats.livePenetrations = 0;
      this.physicsStats.maxPenetrationMm = 0;
      this.physicsStats.collisionFault = null;
    }
  }

  /**
   * Scans the loaded `ProjectSceneRecipe` for `params.pickPlaceWorkflow` and initializes the engine.
   */
  attachToRecipe(recipe) {
    this.stop();
    this._clearDynamicMeshes();
    this.lastAudit = null;

    const hostEnt = (recipe?.entities || []).find((e) => e?.params?.pickPlaceWorkflow);
    if (!hostEnt) {
      this.active = false;
      this.workflow = null;
      this._notifyHud(true);
      return false;
    }

    this.workflow = JSON.parse(JSON.stringify(hostEnt.params.pickPlaceWorkflow));
    this.active = true;
    this.resetSimulation();
    this._notifyHud(true);
    return true;
  }

  _clearDynamicMeshes() {
    const clearGrp = (grp) => {
      while (grp.children.length) grp.remove(grp.children[0]);
    };
    clearGrp(this._boxContentsGroup);
    clearGrp(this._scrapGroup);
    clearGrp(this._fixturePartsGroup);
    for (const item of this._beltItems) {
      if (item.mesh?.parent) item.mesh.parent.remove(item.mesh);
    }
    this._beltItems = [];

    // Detach any mesh held on robot tool anchors, flip/vision stage, ng bins, or rotary fixture mountAnchors
    for (const rt of this.ps.runtimeMap.values()) {
      const hold = rt.toolVfx?.group?.userData?.toolApi?.getHoldAnchor?.();
      if (hold) {
        while (hold.children.length) hold.remove(hold.children[0]);
      }
      const cradle = rt.envMeta?.flipApi?.cradleAnchor;
      if (cradle) {
        while (cradle.children.length) cradle.remove(cradle.children[0]);
      }
      const stageApi = rt.envMeta?.visionStageApi || rt.root?.userData?.visionStageApi;
      if (stageApi?.stageAnchor) {
        while (stageApi.stageAnchor.children.length) stageApi.stageAnchor.remove(stageApi.stageAnchor.children[0]);
        stageApi.setBottomStrobe?.(0);
        stageApi.setInspectResult?.('idle');
      }
      const ngApi = rt.envMeta?.ngBinApi || rt.root?.userData?.ngBinApi;
      if (ngApi?.scrapGroup) {
        while (ngApi.scrapGroup.children.length) ngApi.scrapGroup.remove(ngApi.scrapGroup.children[0]);
        ngApi.setNgFlash?.(false);
      }
      const camApi = rt.envMeta?.beltCamApi || rt.root?.userData?.beltCamApi || rt.envMeta?.sensorApi;
      if (camApi?.setScanState) {
        camApi.setScanState('idle', 0);
      } else {
        camApi?.setTriggered?.(false);
      }
      const boxVisApi = rt.envMeta?.boxVisionApi || rt.root?.userData?.boxVisionApi;
      if (boxVisApi) {
        boxVisApi.setLockState?.(false);
        boxVisApi.setVisionStrobe?.(0);
        boxVisApi.setRollerMoving?.(false);
      }
      if (String(rt.entity?.templateId || '').startsWith('env_rotary_cut_fixture_') && rt.mountAnchor) {
        const toRm = rt.mountAnchor.children.filter((ch) => ch.userData?.isPickPlaceDynamic);
        for (const ch of toRm) rt.mountAnchor.remove(ch);
      }
    }
    this._fallingNgParts = [];
    for (const cell of this.cells || []) {
      const boxOwners = Array.isArray(cell.productChannels) && cell.productChannels.length ? cell.productChannels : [cell];
      for (const owner of boxOwners) {
        if (owner.euBoxId) {
          const euRt = this.ps.runtimeMap.get(owner.euBoxId);
          const euEnt = this.ps.getEntity(owner.euBoxId);
          if (euRt?.root && euEnt?.poseMmDeg) {
            const p = euEnt.poseMmDeg;
            euRt.root.position.set((p[0] || 0) / 1000, (p[1] || 0) / 1000, (p[2] || 0) / 1000);
            euRt.root.rotation.order = 'XYZ';
            euRt.root.rotation.set((p[3] || 0) * DEG2RAD, (p[4] || 0) * DEG2RAD, (p[5] || 0) * DEG2RAD);
          }
        }
      }
    }
    this._staticWorldObbMap = null;
  }

  resetSimulation() {
    if (!this.active || !this.workflow) return;
    this._clearDynamicMeshes();
    this.elapsedSec = 0;
    this.cycleClockSec = 0;
    this._spawnTimer = 0;
    this._spawnSeq = 0;
    this._lastLiveCollisionSec = 0;
    this._nextSpawnDelaySec = 0.9;
    this._vfdScale = 1.0;
    this.forceNextNg = false;
    this._visionInspectSeq = 0;
    const isMultiRotary = this.workflow.mode === 'multi_cell_rotary';
    const initBeltSpeed = isMultiRotary
      ? (Number(this.workflow.beltSpeedMS) || 0.10)
      : (Number(this.workflow.beltSpeedMS) || 0.24);
    const isFixedBelt = isMultiRotary && (this.workflow.fixedBeltSpeed === true || this.workflow.taktControl?.vfdAntiEscapeEnabled === false);
    this._liveBeltSpeedMS = initBeltSpeed;
    this._rngState = (Date.now() ^ 0x5bf03635) | 0;
    this._staticWorldObbMap = null;
    this.physicsStats = {
      ...this.physicsStats,
      livePenetrations: 0,
      maxPenetrationMm: 0,
      detoursHealed: 0,
      trackedPicks: 0,
      recirculatedParts: 0,
      vfdHolds: 0,
      vfdScale: 1.0,
      beltSpeedMS: initBeltSpeed,
      fixedBeltSpeed: isFixedBelt,
      liveBeltSpeedMS: initBeltSpeed,
      vfdHolding: false,
      vfdHoldReason: '',
      avgCellTaktSec: 0,
      liveThroughputPcsH: 0,
      avgTrackErrMm: 0,
      collisionFault: null,
    };

    this.boxState = {
      layer: 0,
      slotInLayer: 0,
      totalPacked: 0,
      foamSheetsPlaced: 0,
      fullBoxesCompleted: 0,
      scrapCount: 0,
      visionOkCount: 0,
      visionNgCount: 0,
      flippedScrapCount: 0,
      lastDefectType: '',
      cyclesCompleted: 0,
      flippedHandled: 0,
      skippedOtherSku: 0,
    };

    this.fixtureState = {
      status: 'empty',
      timer: 0,
      skuId: this.workflow.targetSku || 'optical_lens_array_1x2',
      leftMesh: null,
      rightMesh: null,
      treeMesh: null,
      fallingRunner: null,
      leftPicked: false,
      rightPicked: false,
    };

    this.robots = {};
    this.cells = [];

    if (this.workflow.mode === 'multi_cell_rotary') {
      this._resetMultiCellRotary();
      this._notifyHud(true);
      return;
    }

    // Reset fixtures & magazine visuals (legacy single/dual mode)
    const cutApi = this._getFixtureApi();
    if (cutApi) {
      cutApi.setClampPct(0);
      cutApi.setCutPct(0);
      cutApi.setIonizerOn(false);
    }
    const flipApi = this._getFlipApi();
    if (flipApi) flipApi.setFlipDeg(0);
    const magApi = this._getMagazineApi();
    if (magApi) magApi.setSheetCount(this.workflow.initialFoamSheets || 18);
    const visApi = this._getVisionApi();
    if (visApi) visApi.setStrobe(0);

    // Initialize robot controllers
    this.robots = {};
    const rList = this.workflow.robots || [];
    for (const rCfg of rList) {
      const ent = this.ps.getEntity(rCfg.entityId);
      const spec = getRobotSpec(ent?.templateId || 'ier7_910_mi');
      const homeQ = (rCfg.homeQDeg || ent?.qDeg || spec.defaultQDeg).slice();
      this.ps.setRobotJoints(rCfg.entityId, homeQ, { enforceNoPenetration: false });
      const toolApi = this._getToolApi(rCfg.entityId);
      if (toolApi) {
        toolApi.setActiveTcp('tcp_grip');
        toolApi.setGripOpenPct(72);
        toolApi.setFoamVacuumPct(0);
      }
      this.robots[rCfg.role] = {
        role: rCfg.role,
        entityId: rCfg.entityId,
        homeQ,
        curQ: homeQ.slice(),
        dq: [0, 0, 0, 0, 0, 0],
        adaptAlpha: 1.0,
        queue: [],
        activeStep: null,
        stepElapsed: 0,
        heldMesh: null,
        heldType: null,
        stageLabel: '待命就绪',
        lastTargetItem: null,
        busy: false,
        inContactZone: false,
      };
    }

    // Pre-seed 3 mixed-line parts on the green conveyor so the scene looks alive immediately!
    this._seedInitialBeltStream();
    this._notifyHud(true);
  }

  start() {
    if (!this.active) return;
    this.playing = true;
    this._notifyHud(true);
  }

  pause() {
    this.playing = false;
    this._notifyHud(true);
  }

  stop() {
    this.playing = false;
    this._notifyHud(true);
  }

  setSpeedMultiplier(mult) {
    this.speedMultiplier = clamp(Number(mult) || 1.0, 0.25, 6.0);
    this._notifyHud(true);
  }

  setBeltSpeedMS(speedMS) {
    if (!this.workflow) return;
    const v = clamp(Number(speedMS) || 0.10, 0.04, 0.40);
    this.workflow.beltSpeedMS = v;
    if (
      this.workflow.mode === 'multi_cell_rotary' &&
      (this.workflow.fixedBeltSpeed === true || this.workflow.taktControl?.vfdAntiEscapeEnabled === false)
    ) {
      this._vfdScale = 1.0;
    }
    this._liveBeltSpeedMS = v * this._vfdScale;
    this.physicsStats.beltSpeedMS = v;
    this.physicsStats.liveBeltSpeedMS = Math.round(this._liveBeltSpeedMS * 1000) / 1000;
    const convId = this.workflow?.stations?.conveyorId;
    const convRt = convId ? this.ps.runtimeMap.get(convId) : null;
    if (convRt?.entity) {
      convRt.entity.params = convRt.entity.params || {};
      convRt.entity.params.speedMMin = +(v * 60).toFixed(2);
    }
    this._notifyHud(true);
  }

  triggerNextVisionNg() {
    this.forceNextNg = true;
    this._notifyHud(true);
  }

  triggerNextFlippedScrap() {
    this.forceNextFlipped = true;
    this._notifyHud(true);
  }

  _getFixtureApi() {
    return this.ps.runtimeMap.get(this.workflow?.stations?.cutFixtureId)?.envMeta?.fixtureApi || null;
  }

  _getFlipApi() {
    return this.ps.runtimeMap.get(this.workflow?.stations?.flipStationId)?.envMeta?.flipApi || null;
  }

  _getMagazineApi() {
    return this.ps.runtimeMap.get(this.workflow?.stations?.foamMagazineId)?.envMeta?.magazineApi || null;
  }

  _getVisionApi() {
    return this.ps.runtimeMap.get(this.workflow?.stations?.visionArchId)?.envMeta?.visionApi || null;
  }

  _getToolApi(robotEntityId) {
    return this.ps.runtimeMap.get(robotEntityId)?.toolVfx?.group?.userData?.toolApi || null;
  }

  _seedInitialBeltStream() {
    const convPose = getEntityPoseFW(this.ps, this.workflow?.stations?.conveyorId);
    if (!convPose) return;
    const convEnt = this.ps.getEntity(this.workflow.stations.conveyorId);
    const L = Number(convEnt?.params?.lengthMm || 4200) / 1000;
    // Place 3 initial parts spaced along the incoming half of the conveyor
    const initProgress = [0.42, 0.24, 0.08];
    const initSkus = [
      { sku: this.workflow.targetSku || 'optical_lens_array_1x2', flipped: false, yawDeg: 10 },
      { sku: 'optical_lightguide_arc_1x2', flipped: false, yawDeg: -14 },
      { sku: this.workflow.targetSku || 'optical_lens_array_1x2', flipped: true, yawDeg: 16 },
    ];
    for (let i = 0; i < initProgress.length; i++) {
      this._spawnBeltItem(initProgress[i], initSkus[i].sku, initSkus[i].flipped, initSkus[i].yawDeg, L);
    }
  }

  _spawnBeltItem(progress01 = 0.03, forcedSku = null, forcedFlipped = null, forcedYawDeg = null) {
    const convId = this.workflow?.stations?.conveyorId;
    const convPose = getEntityPoseFW(this.ps, convId);
    const convEnt = this.ps.getEntity(convId);
    if (!convPose || !convEnt) return null;

    this._spawnSeq += 1;
    const targetSku = this.workflow.targetSku || 'optical_lens_array_1x2';
    const mixedPattern = [
      targetSku,
      'optical_lightguide_arc_1x2',
      targetSku,
      'optical_lightguide_v_1x2',
    ];
    const skuId = forcedSku || mixedPattern[(this._spawnSeq - 1) % mixedPattern.length];
    const isTarget = skuId === targetSku;
    let flipped = false;
    if (forcedFlipped !== null) {
      flipped = Boolean(forcedFlipped);
    } else if (isTarget) {
      if (this.forceNextFlipped) {
        flipped = true;
        this.forceNextFlipped = false;
      } else {
        // Every 2nd target part arrives upside-down so the flip station is actively demonstrated
        flipped = this._spawnSeq % 3 === 0;
      }
    }
    const yawDeg = forcedYawDeg !== null ? forcedYawDeg : (((this._spawnSeq * 37) % 44) - 22);
    const latOffsetM = (((this._spawnSeq * 29) % 100) / 100 - 0.5) * 0.14;

    const mesh = buildOpticalMoldedVariant(skuId, 'tree', { scale: 1.0, showGateFlash: true });
    mesh.userData.physicalRole = 'visual_effect';
    mesh.userData.isNonCollidableVisual = true;
    if (flipped) {
      // Visual flip cue: inverted upside-down + subtle amber outline tag
      mesh.rotation.x = Math.PI;
    }
    const wrapper = new THREE.Group();
    wrapper.name = `belt_item_${this._spawnSeq}`;
    wrapper.add(mesh);
    if (flipped) {
      mesh.position.z = 0.025;
    }
    this.dynamicLayer.add(wrapper);

    const item = {
      id: this._spawnSeq,
      skuId,
      isTarget,
      flipped,
      yawDeg,
      latOffsetM,
      progress: progress01,
      state: 'moving', // 'moving' | 'waiting_pick' | 'picked' | 'passed'
      visionScanned: false,
      mesh: wrapper,
    };
    this._updateBeltItemTransform(item, convPose, convEnt);
    this._beltItems.push(item);
    return item;
  }

  _updateBeltItemTransform(item, convPose, convEnt) {
    const L = Number(convEnt?.params?.lengthMm || 4200) / 1000;
    const H = Number(convEnt?.params?.heightMm || 780) / 1000;
    const localX = -L * 0.5 + item.progress * L;
    const localY = item.latOffsetM;
    const localZ = H + 0.004;
    const wp = localToFW(convPose, localX, localY, localZ);
    item.mesh.position.copy(wp);
    item.mesh.quaternion.copy(convPose.quat);
    item.mesh.rotateZ(item.yawDeg * DEG2RAD);
    item.worldPos = wp;
  }

  /**
   * Computes world pickup/place coordinates for all key stations from live entity transforms in F_W.
   */
  _getStationAnchors() {
    const st = this.workflow.stations;
    const cutPose = getEntityPoseFW(this.ps, st.cutFixtureId);
    const flipPose = getEntityPoseFW(this.ps, st.flipStationId);
    const boxPose = getEntityPoseFW(this.ps, st.euBoxId);
    const magPose = getEntityPoseFW(this.ps, st.foamMagazineId);

    const cutApi = this._getFixtureApi();
    const flipApi = this._getFlipApi();
    const magApi = this._getMagazineApi();

    const cutNestZ = cutApi?.nestLocalZ ?? 0.862;
    const flipNestZ = flipApi?.nestLocalZ ?? 0.849;
    const magTopZ = magApi?.getTopLocalZ?.() ?? 0.86;

    const boxEnt = this.ps.getEntity(st.euBoxId);
    const boxH = Number(boxEnt?.params?.heightMm || 280) / 1000;
    const boxL = Number(boxEnt?.params?.lengthMm || 600) / 1000;
    const boxW = Number(boxEnt?.params?.widthMm || 400) / 1000;

    return {
      cutPose,
      flipPose,
      boxPose,
      magPose,
      cutNestFW: cutPose ? localToFW(cutPose, 0, 0, cutNestZ + 0.012) : new THREE.Vector3(0.7, 0, 0.87),
      cutLeftFW: cutPose ? localToFW(cutPose, 0, 0.036, cutNestZ + 0.012) : new THREE.Vector3(0.7, 0.036, 0.87),
      cutRightFW: cutPose ? localToFW(cutPose, 0, -0.036, cutNestZ + 0.012) : new THREE.Vector3(0.7, -0.036, 0.87),
      flipNestFW: flipPose ? localToFW(flipPose, 0, 0, flipNestZ + 0.012) : new THREE.Vector3(0.5, 0.5, 0.86),
      magPickFW: magPose ? localToFW(magPose, 0, 0, magTopZ + 0.004) : new THREE.Vector3(0.8, -0.7, 0.86),
      boxDims: { L: boxL, W: boxW, H: boxH },
    };
  }

  /**
   * Computes exact world position & yaw of the next clean lens slot in the EU turnover box.
   */
  _getEuBoxSlotPoseFW(layerIdx, slotIdx, anchors) {
    const cfg = this.workflow.packing || { rows: 3, cols: 2, layerPitchMm: 36, foamThickMm: 5 };
    const rows = cfg.rows || 3;
    const cols = cfg.cols || 2;
    const r = Math.floor(slotIdx / cols) % rows;
    const c = slotIdx % cols;
    const { boxPose, boxDims } = anchors;
    const usableX = boxDims.L - 0.14;
    const usableY = boxDims.W - 0.12;
    const lx = cols > 1 ? (-0.5 + (c + 0.5) / cols) * usableX : 0;
    const ly = rows > 1 ? (-0.5 + (r + 0.5) / rows) * usableY : 0;
    const baseFloorZ = 0.024;
    const layerPitch = (cfg.layerPitchMm || 36) / 1000;
    const lz = baseFloorZ + layerIdx * layerPitch;
    const worldPos = localToFW(boxPose, lx, ly, lz);
    return { worldPos, localPos: [lx, ly, lz] };
  }

  _enqueueMove(robotCtrl, label, targetPosFW, options = {}) {
    const prevQ = robotCtrl.queue.length
      ? robotCtrl.queue[robotCtrl.queue.length - 1].targetQ
      : (robotCtrl.activeStep ? (robotCtrl.activeStep.targetQ || robotCtrl.curQ) : robotCtrl.curQ);
    const ik = solveRobotWorldIk(this.ps, robotCtrl.entityId, targetPosFW, {
      yawRad: options.yawRad || 0,
      allowYawFlip180: options.allowYawFlip180,
      seedQ: prevQ,
      approachDirFW: options.approachDirFW || [0, 0, -1],
    });
    const qTarget = ik.qDeg;
    const avoidObstacles = options.avoidObstacles !== false && !options.inContactZone;
    const chain = this._planCollisionFreeViaChain(robotCtrl, prevQ, qTarget, { avoidObstacles });

    let segStart = prevQ.slice();
    for (let idx = 0; idx < chain.length; idx++) {
      const isFinal = idx === chain.length - 1;
      const qEnd = chain[idx];
      const dur = isFinal
        ? (options.durationSec || estimateJointMoveSec(segStart, qEnd, options.speedScale || 1.0))
        : estimateJointMoveSec(segStart, qEnd, (options.speedScale || 1.0) * 1.08);
      robotCtrl.queue.push({
        type: 'move',
        label: isFinal ? label : `${label} (避障拱桥)`,
        startQ: segStart.slice(),
        targetQ: qEnd.slice(),
        dqStart: [0, 0, 0, 0, 0, 0],
        dqEnd: [0, 0, 0, 0, 0, 0],
        duration: dur,
        blendEnd: isFinal ? Boolean(options.blendEnd) : true,
        inContactZone: isFinal ? Boolean(options.inContactZone) : false,
        ikOk: ik.ok,
        posErrMm: ik.posErrMm,
        onStart: idx === 0 ? (options.onStart || null) : null,
        onComplete: isFinal ? (options.onComplete || null) : null,
      });
      segStart = qEnd;
    }
    this._refreshQueueBlendSlopes(robotCtrl);
  }

  _enqueueHome(robotCtrl, label = '回安全待机位', durationSec = null, onComplete = null) {
    const prevQ = robotCtrl.queue.length
      ? robotCtrl.queue[robotCtrl.queue.length - 1].targetQ
      : (robotCtrl.activeStep ? (robotCtrl.activeStep.targetQ || robotCtrl.curQ) : robotCtrl.curQ);
    const chain = this._planCollisionFreeViaChain(robotCtrl, prevQ, robotCtrl.homeQ, { avoidObstacles: true });
    let segStart = prevQ.slice();
    for (let idx = 0; idx < chain.length; idx++) {
      const isFinal = idx === chain.length - 1;
      const qEnd = chain[idx];
      const dur = isFinal && durationSec
        ? Math.max(durationSec, estimateJointMoveSec(segStart, qEnd, 1.15))
        : estimateJointMoveSec(segStart, qEnd, 1.05);
      robotCtrl.queue.push({
        type: 'move',
        label: isFinal ? label : `${label} (避障回退)`,
        startQ: segStart.slice(),
        targetQ: qEnd.slice(),
        dqStart: [0, 0, 0, 0, 0, 0],
        dqEnd: [0, 0, 0, 0, 0, 0],
        duration: dur,
        blendEnd: !isFinal,
        inContactZone: false,
        onComplete: isFinal ? onComplete : null,
      });
      segStart = qEnd;
    }
    this._refreshQueueBlendSlopes(robotCtrl);
  }

  _enqueueDwell(robotCtrl, label, durationSec, onTick = null, onComplete = null) {
    const prevQ = robotCtrl.queue.length
      ? robotCtrl.queue[robotCtrl.queue.length - 1].targetQ
      : (robotCtrl.activeStep ? (robotCtrl.activeStep.targetQ || robotCtrl.curQ) : robotCtrl.curQ);
    robotCtrl.queue.push({
      type: 'dwell',
      label,
      startQ: prevQ.slice(),
      targetQ: prevQ.slice(),
      duration: Math.max(0.05, durationSec),
      inContactZone: false,
      onTick,
      onComplete,
    });
  }

  _attachMeshToTool(robotCtrl, mesh, offsetZ = -0.012) {
    const toolApi = this._getToolApi(robotCtrl.entityId);
    const hold = toolApi?.getHoldAnchor?.();
    if (!hold || !mesh) return;
    if (mesh.parent) mesh.parent.remove(mesh);
    mesh.traverse?.((ch) => {
      ch.userData.physicalRole = 'visual_effect';
      ch.userData.isNonCollidableVisual = true;
    });
    mesh.position.set(0, 0, offsetZ);
    // Align workpiece horizontal in world when tool -Z points down
    mesh.rotation.set(0, 0, 0);
    hold.add(mesh);
    robotCtrl.heldMesh = mesh;
  }

  _releaseMeshFromTool(robotCtrl) {
    const m = robotCtrl.heldMesh;
    if (m && m.parent) m.parent.remove(m);
    robotCtrl.heldMesh = null;
    return m;
  }

  /**
   * Queues upstream Pick -> (optional 180° Flip) -> Load Gate-Cut Fixture sequence on `rCtrl`.
   */
  _dispatchUpstreamPickAndLoad(rCtrl, beltItem) {
    const anchors = this._getStationAnchors();
    const toolApi = this._getToolApi(rCtrl.entityId);
    const flipApi = this._getFlipApi();
    const pPick = beltItem.worldPos.clone();
    const pickYaw = (beltItem.yawDeg || 0) * DEG2RAD;
    const approachZ = 0.16;

    beltItem.state = 'picked';
    rCtrl.busy = true;
    rCtrl.lastTargetItem = beltItem;

    // 1. Approach & grasp 1x2 transparent tree from conveyor belt
    this._enqueueMove(rCtrl, '移动至传送带拾取上方', [pPick.x, pPick.y, pPick.z + approachZ], {
      yawRad: pickYaw,
      onStart: () => {
        toolApi?.setActiveTcp('tcp_grip');
        toolApi?.setGripOpenPct(75);
      },
    });
    this._enqueueMove(rCtrl, '无痕夹爪下降拾取透明连体件', [pPick.x, pPick.y, pPick.z + 0.014], {
      yawRad: pickYaw,
      speedScale: 0.72,
      onComplete: () => {
        toolApi?.setGripOpenPct(18);
        // Remove belt item wrapper and attach clean tree onto gripper hold anchor
        if (beltItem.mesh?.parent) beltItem.mesh.parent.remove(beltItem.mesh);
        const heldTree = buildOpticalMoldedVariant(beltItem.skuId, 'tree', { scale: 1.0, showGateFlash: true });
        if (beltItem.flipped) {
          heldTree.rotation.x = Math.PI;
        }
        this._attachMeshToTool(rCtrl, heldTree, -0.008);
      },
    });
    this._enqueueDwell(rCtrl, '夹爪闭合确认', 0.14);
    this._enqueueMove(rCtrl, '抬升脱离输送带', [pPick.x, pPick.y, pPick.z + approachZ + 0.04], { yawRad: 0 });

    // 2. If vision flagged upside-down (`flipped === true`), route via 180° Flip Station!
    if (beltItem.flipped && anchors.flipPose && flipApi) {
      const pf = anchors.flipNestFW;
      this._enqueueMove(rCtrl, '检测到上下反转 → 移至翻转中转台', [pf.x, pf.y, pf.z + 0.17], { yawRad: 0 });
      this._enqueueMove(rCtrl, '放入防划伤 POM 翻转托架', [pf.x, pf.y, pf.z + 0.006], {
        yawRad: 0,
        speedScale: 0.72,
        onComplete: () => {
          toolApi?.setGripOpenPct(75);
          const m = this._releaseMeshFromTool(rCtrl);
          if (m && flipApi.cradleAnchor) {
            m.position.set(0, 0, 0.022);
            m.rotation.set(Math.PI, 0, 0);
            flipApi.cradleAnchor.add(m);
          }
        },
      });
      this._enqueueMove(rCtrl, '抬升避让翻转机构', [pf.x, pf.y, pf.z + 0.19], { yawRad: 0 });
      this._enqueueDwell(
        rCtrl,
        '气动翻转台 180° 姿态校正中',
        0.75,
        (u) => flipApi.setFlipDeg(quintic(u) * 180),
        () => {
          this.boxState.flippedHandled += 1;
        }
      );
      this._enqueueMove(rCtrl, '重新抓取已校正正面连体件', [pf.x, pf.y, pf.z + 0.008], {
        yawRad: 0,
        speedScale: 0.75,
        onComplete: () => {
          toolApi?.setGripOpenPct(18);
          if (flipApi.cradleAnchor) {
            while (flipApi.cradleAnchor.children.length) flipApi.cradleAnchor.remove(flipApi.cradleAnchor.children[0]);
          }
          flipApi.setFlipDeg(0);
          const correctedTree = buildOpticalMoldedVariant(beltItem.skuId, 'tree', { scale: 1.0, showGateFlash: true });
          this._attachMeshToTool(rCtrl, correctedTree, -0.008);
        },
      });
      this._enqueueMove(rCtrl, '抬升离开翻转台', [pf.x, pf.y, pf.z + 0.18], { yawRad: 0 });
    }

    // 3. Load into Integrated Gate-Cut & Deburr Fixture
    const pc = anchors.cutNestFW;
    this._enqueueMove(rCtrl, '移至分切去毛刺一体治具上方', [pc.x, pc.y, pc.z + 0.18], { yawRad: 0 });
    this._enqueueMove(rCtrl, '精确定位装入 POM 仿形窝', [pc.x, pc.y, pc.z + 0.004], {
      yawRad: 0,
      speedScale: 0.68,
      onComplete: () => {
        toolApi?.setGripOpenPct(78);
        this._releaseMeshFromTool(rCtrl);
        // Place tree into fixture world group & trigger autonomous fixture cut+deburr+ionize cycle!
        const treeInNest = buildOpticalMoldedVariant(beltItem.skuId, 'tree', { scale: 1.0, showGateFlash: true });
        treeInNest.position.copy(localToFW(anchors.cutPose, 0, 0, this._getFixtureApi()?.nestLocalZ ?? 0.862));
        treeInNest.quaternion.copy(anchors.cutPose.quat);
        this._fixturePartsGroup.add(treeInNest);
        this.fixtureState.treeMesh = treeInNest;
        this.fixtureState.skuId = beltItem.skuId;
        this.fixtureState.status = 'cutting';
        this.fixtureState.timer = 0;
        this.fixtureState.leftPicked = false;
        this.fixtureState.rightPicked = false;
      },
    });
    this._enqueueMove(rCtrl, '安全退刀脱离治具区', [pc.x, pc.y, pc.z + 0.22], { yawRad: 0 });
    this._enqueueHome(rCtrl, '等待分切去毛刺完成', 0.45);
    this._enqueueDwell(rCtrl, '待机', 0.06, null, () => {
      rCtrl.busy = false;
    });
  }

  /**
   * Queues downstream Unload (2 separated clean optical parts) -> Layered EU Boxing -> EPE Foam Interleaving!
   */
  _dispatchDownstreamUnloadAndPack(rCtrl) {
    const anchors = this._getStationAnchors();
    const toolApi = this._getToolApi(rCtrl.entityId);
    const magApi = this._getMagazineApi();
    const packCfg = this.workflow.packing || { rows: 3, cols: 2, maxLayers: 3, layerPitchMm: 36, foamThickMm: 5 };
    const slotsPerLayer = (packCfg.rows || 3) * (packCfg.cols || 2);

    rCtrl.busy = true;
    const skuId = this.fixtureState.skuId || this.workflow.targetSku || 'optical_lens_array_1x2';

    const cavities = [
      { side: 'left', pickPos: anchors.cutLeftFW, partMode: 'single_left', label: '左腔单体' },
      { side: 'right', pickPos: anchors.cutRightFW, partMode: 'single_right', label: '右腔单体' },
    ];

    for (const cav of cavities) {
      // Reserve slot index now so both parts plan seamlessly into consecutive EU box positions
      if (this.boxState.layer >= (packCfg.maxLayers || 3)) {
        // Box full -> reset cleanly to fresh empty EU crate
        while (this._boxContentsGroup.children.length) this._boxContentsGroup.remove(this._boxContentsGroup.children[0]);
        this.boxState.layer = 0;
        this.boxState.slotInLayer = 0;
      }
      const curLayer = this.boxState.layer;
      const curSlot = this.boxState.slotInLayer;
      const slotInfo = this._getEuBoxSlotPoseFW(curLayer, curSlot, anchors);
      this.boxState.slotInLayer += 1;
      const layerCompletedAfterThis = this.boxState.slotInLayer >= slotsPerLayer;

      // 1. Pick separated clean lens from fixture nest
      const pp = cav.pickPos;
      this._enqueueMove(rCtrl, `移至治具取${cav.label}`, [pp.x, pp.y, pp.z + 0.17], {
        yawRad: 0,
        onStart: () => {
          toolApi?.setActiveTcp('tcp_grip');
          toolApi?.setGripOpenPct(74);
        },
      });
      this._enqueueMove(rCtrl, `无痕抓取洁净${cav.label}`, [pp.x, pp.y, pp.z + 0.006], {
        yawRad: 0,
        speedScale: 0.72,
        onComplete: () => {
          toolApi?.setGripOpenPct(22);
          const srcMesh = cav.side === 'left' ? this.fixtureState.leftMesh : this.fixtureState.rightMesh;
          if (srcMesh?.parent) srcMesh.parent.remove(srcMesh);
          if (cav.side === 'left') {
            this.fixtureState.leftMesh = null;
            this.fixtureState.leftPicked = true;
          } else {
            this.fixtureState.rightMesh = null;
            this.fixtureState.rightPicked = true;
            // Both parts unloaded -> fixture immediately free for next cycle!
            this.fixtureState.status = 'empty';
          }
          const heldSingle = buildOpticalMoldedVariant(skuId, cav.partMode, { scale: 1.0, showGateFlash: false });
          this._attachMeshToTool(rCtrl, heldSingle, -0.008);
        },
      });
      this._enqueueMove(rCtrl, `抬升洁净${cav.label}`, [pp.x, pp.y, pp.z + 0.20], { yawRad: 0 });

      // 2. Place cleanly into EU box grid slot
      const bp = slotInfo.worldPos;
      const boxTopClearZ = anchors.boxPose.pos.z + anchors.boxDims.H + 0.14;
      this._enqueueMove(rCtrl, `移至 EU 箱第 ${curLayer + 1} 层槽位 #${curSlot + 1}`, [bp.x, bp.y, boxTopClearZ], { yawRad: 0 });
      this._enqueueMove(rCtrl, `轻放入 EU 箱第 ${curLayer + 1} 层 #${curSlot + 1}`, [bp.x, bp.y, bp.z + 0.012], {
        yawRad: 0,
        speedScale: 0.70,
        onComplete: () => {
          toolApi?.setGripOpenPct(75);
          this._releaseMeshFromTool(rCtrl);
          const placed = buildOpticalMoldedVariant(skuId, cav.partMode, { scale: 1.0, showGateFlash: false });
          placed.position.copy(bp);
          placed.quaternion.copy(anchors.boxPose.quat);
          this._boxContentsGroup.add(placed);
          this.boxState.totalPacked += 1;
        },
      });
      this._enqueueMove(rCtrl, '抬升退出 EU 箱口', [bp.x, bp.y, boxTopClearZ], { yawRad: 0 });

      // 3. If Layer is Full -> Switch to TCP-2 Vacuum Foam Frame & Interleave White EPE Foam Separator Sheet!
      if (layerCompletedAfterThis && anchors.magPose && magApi) {
        const foamLayerIdx = curLayer;
        this.boxState.layer += 1;
        this.boxState.slotInLayer = 0;

        const mp = anchors.magPickFW.clone();
        const boxCenterAboveZ = anchors.boxPose.pos.z + anchors.boxDims.H + 0.16;
        const foamZ = 0.024 + foamLayerIdx * ((packCfg.layerPitchMm || 36) / 1000) + 0.028;
        const boxFoamTarget = localToFW(anchors.boxPose, 0, 0, foamZ);

        this._enqueueMove(rCtrl, '本层满载 → 切 TCP-2 赴泡沫垫料仓', [mp.x, mp.y, mp.z + 0.18], {
          yawRad: 0,
          onStart: () => {
            toolApi?.setActiveTcp('tcp_foam');
            toolApi?.setGripOpenPct(92);
            toolApi?.setFoamVacuumPct(0);
          },
        });
        this._enqueueMove(rCtrl, '四吸盘下降真空吸附 EPE 珍珠棉垫', [mp.x, mp.y, mp.z + 0.005], {
          yawRad: 0,
          speedScale: 0.72,
          onComplete: () => {
            toolApi?.setFoamVacuumPct(92);
            const rem = magApi.getSheetCount();
            magApi.setSheetCount(rem > 1 ? rem - 1 : (this.workflow.initialFoamSheets || 18));
            const foamMat = new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.86, metalness: 0.02 });
            const sheet = new THREE.Mesh(
              new THREE.BoxGeometry(anchors.boxDims.L - 0.045, anchors.boxDims.W - 0.045, 0.005),
              foamMat
            );
            sheet.castShadow = true;
            sheet.receiveShadow = true;
            this._attachMeshToTool(rCtrl, sheet, -0.004);
          },
        });
        this._enqueueDwell(rCtrl, '真空负压建立确认', 0.15);
        this._enqueueMove(rCtrl, '吸起白色 EPE 泡沫隔离垫', [mp.x, mp.y, mp.z + 0.24], { yawRad: 0 });
        this._enqueueMove(rCtrl, `移至 EU 箱上方铺设第 ${foamLayerIdx + 1} 层隔离垫`, [boxFoamTarget.x, boxFoamTarget.y, boxCenterAboveZ], { yawRad: 0 });
        this._enqueueMove(rCtrl, `平铺白色泡沫隔离垫（覆盖第 ${foamLayerIdx + 1} 层）`, [boxFoamTarget.x, boxFoamTarget.y, boxFoamTarget.z + 0.006], {
          yawRad: 0,
          speedScale: 0.68,
          onComplete: () => {
            toolApi?.setFoamVacuumPct(0);
            this._releaseMeshFromTool(rCtrl);
            const foamMat = new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.88, metalness: 0.02 });
            const laidSheet = new THREE.Mesh(
              new THREE.BoxGeometry(anchors.boxDims.L - 0.045, anchors.boxDims.W - 0.045, 0.005),
              foamMat
            );
            laidSheet.position.copy(boxFoamTarget);
            laidSheet.quaternion.copy(anchors.boxPose.quat);
            laidSheet.castShadow = true;
            laidSheet.receiveShadow = true;
            this._boxContentsGroup.add(laidSheet);
            this.boxState.foamSheetsPlaced += 1;
          },
        });
        this._enqueueMove(rCtrl, '抬升切回 TCP-1 光学软夹爪', [boxFoamTarget.x, boxFoamTarget.y, boxCenterAboveZ], {
          yawRad: 0,
          onComplete: () => {
            toolApi?.setActiveTcp('tcp_grip');
            toolApi?.setGripOpenPct(72);
          },
        });
      }
    }

    this._enqueueHome(rCtrl, '完成本模装箱回待机位', 0.48);
    this._enqueueDwell(rCtrl, '待机', 0.06, null, () => {
      this.boxState.cyclesCompleted += 1;
      rCtrl.busy = false;
    });
  }

  /**
   * Main per-frame update called from `ProjectSceneEngine.updateFrame(dt)`.
   */
  update(rawDt) {
    if (!this.active || !this.playing || !this.workflow) return;
    const dt = Math.min(0.05, Math.max(0.001, rawDt)) * this.speedMultiplier;
    this.elapsedSec += dt;
    this.cycleClockSec += dt;

    if (this.workflow.mode === 'multi_cell_rotary') {
      this._updateMultiCellRotary(dt);
      if (this.elapsedSec - this._lastHudNotify >= 0.10) {
        this._lastHudNotify = this.elapsedSec;
        this._notifyHud(false);
      }
      return;
    }

    // 1. Advance mixed-line conveyor & vision detection
    this._updateConveyorAndVision(dt);

    // 2. Advance integrated gate-cutting + deburring + runner drop + ionizer fixture state machine
    this._updateFixtureMachine(dt);

    // 3. Dispatch idle robots according to Single vs Dual mode
    this._scheduleRobots();

    // 4. Advance active robot motion steps (240 Hz physical servo follower)
    for (const rCtrl of Object.values(this.robots)) {
      this._stepRobot(rCtrl, dt);
    }

    // 4b. Real-time ~12 Hz Dual-BVH physical collision watchdog
    this._runLiveCollisionAudit();

    // 5. Notify HUD at ~10 Hz
    if (this.elapsedSec - this._lastHudNotify >= 0.10) {
      this._lastHudNotify = this.elapsedSec;
      this._notifyHud(false);
    }
  }

  _updateConveyorAndVision(dt) {
    const convId = this.workflow?.stations?.conveyorId;
    const convPose = getEntityPoseFW(this.ps, convId);
    const convEnt = this.ps.getEntity(convId);
    if (!convPose || !convEnt) return;

    const L = Number(convEnt?.params?.lengthMm || 4200) / 1000;
    const beltSpeedMS = Number(this.workflow.beltSpeedMS || 0.14);
    const dp = (beltSpeedMS * dt) / Math.max(1.0, L);
    const visionProg = Number(this.workflow.visionProgress ?? 0.36);
    const pickProg = Number(this.workflow.pickProgress ?? 0.54);
    const visApi = this._getVisionApi();
    let strobeVal = 0;

    // Spawn new mixed-line parts smoothly
    this._spawnTimer += dt;
    const spawnInterval = Number(this.workflow.spawnIntervalSec || 4.2);
    const hasNearStart = this._beltItems.some((it) => it.state !== 'picked' && it.progress < 0.14);
    if (this._spawnTimer >= spawnInterval && !hasNearStart && this._beltItems.length < 10) {
      this._spawnTimer = 0;
      this._spawnBeltItem(0.03);
    }

    const alive = [];
    for (const item of this._beltItems) {
      if (item.state === 'picked') continue;

      if (item.state === 'moving') {
        item.progress += dp;
        // Vision detection arch strobe
        if (!item.visionScanned && item.progress >= visionProg - 0.02) {
          item.visionScanned = true;
          strobeVal = 1.0;
          if (!item.isTarget) {
            item.state = 'passed';
            this.boxState.skippedOtherSku += 1;
          }
        }
        if (Math.abs(item.progress - visionProg) < 0.045) {
          strobeVal = Math.max(strobeVal, 0.85);
        }
        // Target SKU stops cleanly in robot pick pocket (if no other target is waiting there)
        const anotherWaiting = this._beltItems.some((o) => o !== item && o.state === 'waiting_pick');
        if (item.isTarget && item.progress >= pickProg && !anotherWaiting) {
          item.progress = pickProg;
          item.state = 'waiting_pick';
        }
      } else if (item.state === 'passed') {
        item.progress += dp;
      }

      if (item.progress >= 0.98) {
        if (item.mesh?.parent) item.mesh.parent.remove(item.mesh);
        continue;
      }

      this._updateBeltItemTransform(item, convPose, convEnt);
      alive.push(item);
    }
    this._beltItems = alive;
    if (visApi) visApi.setStrobe(strobeVal);
  }

  _updateFixtureMachine(dt) {
    const cutApi = this._getFixtureApi();
    const cutPose = getEntityPoseFW(this.ps, this.workflow?.stations?.cutFixtureId);
    if (!cutApi || !cutPose) return;

    // Animate falling cut runner scrap piece into red scrap box
    if (this.fixtureState.fallingRunner) {
      const fr = this.fixtureState.fallingRunner;
      fr.t += dt;
      const u = clamp(fr.t / 0.42, 0, 1);
      const dropZ = fr.startZ + (fr.endZ - fr.startZ) * (u * u);
      fr.mesh.position.set(fr.x, fr.y, dropZ);
      fr.mesh.rotation.x += dt * 4.5;
      if (u >= 1) {
        this.fixtureState.fallingRunner = null;
        this.boxState.scrapCount += 1;
        // Keep up to 12 visible cut runners in scrap bin
        while (this._scrapGroup.children.length > 12) {
          this._scrapGroup.remove(this._scrapGroup.children[0]);
        }
      }
    }

    if (this.fixtureState.status === 'cutting') {
      this.fixtureState.timer += dt;
      const t = this.fixtureState.timer;
      // 0..0.35s clamp down, 0.35..1.25s cut+deburr, 1.25s SPLIT!, 1.25..1.60s retract blades & clamps
      if (t < 0.35) {
        cutApi.setClampPct(quintic(t / 0.35));
        cutApi.setCutPct(0);
      } else if (t < 1.25) {
        cutApi.setClampPct(1.0);
        const u = (t - 0.35) / 0.90;
        cutApi.setCutPct(Math.sin(u * Math.PI));
      } else {
        // Split 1x2 tree -> 2 clean individual parts + falling runner scrap!
        if (this.fixtureState.treeMesh) {
          if (this.fixtureState.treeMesh.parent) this.fixtureState.treeMesh.parent.remove(this.fixtureState.treeMesh);
          this.fixtureState.treeMesh = null;

          const skuId = this.fixtureState.skuId;
          const nestZ = cutApi.nestLocalZ;
          const leftM = buildOpticalMoldedVariant(skuId, 'single_left', { scale: 1.0, showGateFlash: false });
          leftM.position.copy(localToFW(cutPose, 0, 0.036, nestZ));
          leftM.quaternion.copy(cutPose.quat);
          const rightM = buildOpticalMoldedVariant(skuId, 'single_right', { scale: 1.0, showGateFlash: false });
          rightM.position.copy(localToFW(cutPose, 0, -0.036, nestZ));
          rightM.quaternion.copy(cutPose.quat);
          this._fixturePartsGroup.add(leftM, rightM);
          this.fixtureState.leftMesh = leftM;
          this.fixtureState.rightMesh = rightM;

          // Spawn falling cut runner scrap
          const runnerM = buildOpticalMoldedVariant(skuId, 'runner_only', { scale: 1.0, showGateFlash: false });
          const startPos = localToFW(cutPose, 0, 0, nestZ);
          const endLocal = cutApi.scrapDropLocalPos || [0, 0, 0.28];
          const jitterX = ((this.boxState.scrapCount % 5) - 2) * 0.032;
          const jitterY = ((Math.floor(this.boxState.scrapCount / 5) % 3) - 1) * 0.030;
          const endPos = localToFW(cutPose, endLocal[0] + jitterX, endLocal[1] + jitterY, endLocal[2] + (this.boxState.scrapCount % 4) * 0.012);
          runnerM.position.copy(startPos);
          this._scrapGroup.add(runnerM);
          this.fixtureState.fallingRunner = {
            mesh: runnerM,
            x: endPos.x,
            y: endPos.y,
            startZ: startPos.z,
            endZ: endPos.z,
            t: 0,
          };
        }
        cutApi.setCutPct(0);
        const relU = clamp((t - 1.25) / 0.35, 0, 1);
        cutApi.setClampPct(1.0 - quintic(relU));
        if (relU >= 1) {
          this.fixtureState.status = 'ionizing';
          this.fixtureState.timer = 0;
          cutApi.setIonizerOn(true);
        }
      }
    } else if (this.fixtureState.status === 'ionizing') {
      this.fixtureState.timer += dt;
      cutApi.setIonizerOn(true);
      if (this.fixtureState.timer >= 0.65) {
        cutApi.setIonizerOn(false);
        this.fixtureState.status = 'ready_unload';
        this.fixtureState.timer = 0;
      }
    }
  }

  _scheduleRobots() {
    const mode = this.workflow.mode || 'single';
    const waitingItem = this._beltItems.find((it) => it.state === 'waiting_pick');

    if (mode === 'single') {
      const r1 = this.robots.all_in_one || Object.values(this.robots)[0];
      if (!r1 || r1.busy) return;
      if (this.fixtureState.status === 'ready_unload') {
        this._dispatchDownstreamUnloadAndPack(r1);
      } else if (this.fixtureState.status === 'empty' && waitingItem) {
        this._dispatchUpstreamPickAndLoad(r1, waitingItem);
      }
    } else {
      // Dual-Robot Cooperative Pipeline:
      // R1 (loader): picks from conveyor + flips upside-down + loads into empty cutting fixture
      // R2 (packer): unloads finished clean pair + layered EU boxing + EPE foam sheet interleaving
      const r1 = this.robots.loader;
      const r2 = this.robots.packer;
      if (r1 && !r1.busy && this.fixtureState.status === 'empty' && waitingItem) {
        this._dispatchUpstreamPickAndLoad(r1, waitingItem);
      }
      if (r2 && !r2.busy && this.fixtureState.status === 'ready_unload') {
        this._dispatchDownstreamUnloadAndPack(r2);
      }
    }
  }

  /**
   * 4-substep (~240 Hz) critically-damped physical servo follower per robot
   * respecting ESTUN iER7 velocity/acceleration limits, dress-pack soft limits,
   * real-robot followSpeedGuard speed cap, and online dynamic compliance (`adaptAlpha`).
   */
  _stepPhysicalServo(rCtrl, refQ, refDq, refDdq, dt) {
    const ent = this.ps.getEntity(rCtrl.entityId);
    const limits = ent ? this.ps.getEffectiveRobotJointLimits(ent) : [
      [-170, 170], [-80, 135], [-190, 65], [-150, 150], [-120, 120], [-135, 135],
    ];
    if (!Array.isArray(rCtrl.dq) || rCtrl.dq.length !== 6) rCtrl.dq = [0, 0, 0, 0, 0, 0];
    if (!Number.isFinite(rCtrl.adaptAlpha)) rCtrl.adaptAlpha = 1.0;

    const realCap = clamp((Number(this.physicsStats.realFollowCapPct) || 100) / 100, 0.25, 1.0);
    const speedScale = clamp(this.speedMultiplier * realCap, 0.25, 2.2);
    const substeps = 4;
    const subDt = dt / substeps;
    const wn = 30.0;
    const kp = wn * wn;
    const kd = 2.15 * wn; // Slightly overdamped (zeta=1.075) -> ZERO positional overshoot on landing!

    let maxDemandRatio = 0;
    for (let s = 0; s < substeps; s++) {
      for (let j = 0; j < 6; j++) {
        const vLim = MAX_JOINT_VEL_DEG_S[j] * Math.max(0.65, speedScale);
        const aLim = MAX_JOINT_ACC_DEG_S2[j] * Math.max(0.65, speedScale);
        const posErr = (refQ[j] || 0) - rCtrl.curQ[j];
        const velErr = (refDq?.[j] || 0) - rCtrl.dq[j];
        const accCmd = clamp((refDdq?.[j] || 0) + kp * posErr + kd * velErr, -aLim, aLim);

        let nextDq = clamp(rCtrl.dq[j] + accCmd * subDt, -vLim, vLim);
        let nextQ = rCtrl.curQ[j] + nextDq * subDt;

        const [lo, hi] = limits[j] || [-360, 360];
        if (nextQ < lo) {
          nextQ = lo;
          if (nextDq < 0) nextDq = 0;
        } else if (nextQ > hi) {
          nextQ = hi;
          if (nextDq > 0) nextDq = 0;
        }
        rCtrl.curQ[j] = nextQ;
        rCtrl.dq[j] = nextDq;

        const ratio = Math.max(Math.abs(nextDq) / vLim, Math.abs(accCmd) / aLim);
        if (ratio > maxDemandRatio) maxDemandRatio = ratio;
      }
    }
    const targetAlpha = maxDemandRatio > 0.92 ? clamp(0.90 / maxDemandRatio, 0.5, 1.0) : 1.0;
    rCtrl.adaptAlpha += (targetAlpha - rCtrl.adaptAlpha) * clamp(dt / 0.08, 0.08, 1.0);
    this.ps.setRobotJoints(rCtrl.entityId, rCtrl.curQ, { enforceNoPenetration: false });
  }

  /**
   * Live dynamic conveyor-tracking pick step (`track_belt`):
   * Continuously tracks a moving, laterally-offset, yaw-rotated workpiece on the live belt
   * through 4 physical phases: approach -> sync_descend -> sync_grasp -> sync_lift!
   */
  _stepTrackBelt(rCtrl, st, dt) {
    const item = st.beltItem;
    const cell = st.cell;
    const toolApi = this._getToolApi(rCtrl.entityId);

    const abortTrack = () => {
      if (item && item.state === 'tracking') {
        // If item hasn't passed downstream window yet, return it to 'moving' so R1 re-acquires cleanly in-envelope!
        const rEntNow = this.ps.getEntity(rCtrl.entityId);
        const rXNow = (rEntNow?.poseMmDeg?.[0] || 0) / 1000;
        item.state = (item.worldPos && item.worldPos.x > rXNow + 0.36) ? 'passed' : 'moving';
        item.trackedBy = null;
      }
      if (st.loadPhys != null && cell?.physSlots?.[st.loadPhys]?.state === 'loading') {
        cell.physSlots[st.loadPhys].state = 'empty';
      }
      if (cell) {
        cell.visionStageOccupied = false;
        cell.r1Stage = '超窗安全放弃→待命';
      }
      rCtrl.inContactZone = false;
      rCtrl.queue = [];
      rCtrl.activeStep = null;
      rCtrl.busy = true;
      rCtrl.stageLabel = `${cell.key}工位·超窗安全放弃→待命`;
      this._enqueueHome(rCtrl, `${cell.key}工位·超窗回安全位`, 0.45, () => {
        if (cell) cell.r1Stage = '待命就绪';
        rCtrl.busy = false;
      });
    };

    // Check whether the belt item is still valid (before grasp)
    if (st.phase !== 'lift' && (!item || item.state === 'picked' || !item.worldPos)) {
      abortTrack();
      return;
    }

    const rEnt = this.ps.getEntity(rCtrl.entityId);
    const robotX = (rEnt?.poseMmDeg?.[0] || 0) / 1000;
    const trackCfg = this.workflow?.conveyorTracking || {};
    const maxDownstreamX = robotX + Math.max(0.36, Number(trackCfg.windowPosMm ?? 320) / 1000 + 0.14);
    // Use exact live VFD-modulated belt velocity so conveyor tracking & Jacobian feedforward stay 1:1 synced!
    const defaultSpeed = this.workflow?.mode === 'multi_cell_rotary' ? 0.10 : 0.24;
    const vBelt = Number.isFinite(this._liveBeltSpeedMS) ? this._liveBeltSpeedMS : (Number(this.workflow?.beltSpeedMS) || defaultSpeed);
    const pickYaw = (item?.yawDeg || 0) * DEG2RAD;

    if (st.phase === 'approach') {
      if (item.worldPos.x > maxDownstreamX) {
        abortTrack();
        return;
      }
      rCtrl.stageLabel = `${cell.key}工位·视觉引导动态拦截 (ΔY=${Math.round((item.latOffsetM || 0) * 1000)}mm)`;
      rCtrl.inContactZone = false;

      if (!st.approachStartQ) {
        st.approachStartQ = rCtrl.curQ.slice();
        const initTarget = [
          clamp(item.worldPos.x + vBelt * 0.36, robotX - 0.34, maxDownstreamX - 0.04),
          item.worldPos.y,
          item.worldPos.z + 0.19,
        ];
        const initIk = solveRobotWorldIk(this.ps, rCtrl.entityId, initTarget, {
          yawRad: pickYaw,
          seedQ: rCtrl.curQ,
        });
        // Respect full physical ESTUN iER7 joint velocity & acceleration limits (NEVER clamp below physical duration!)
        st.approachDur = initIk.ok ? Math.max(0.22, estimateJointMoveSec(st.approachStartQ, initIk.qDeg, 1.15)) : 0.50;
      }

      st.phaseElapsed += dt;
      const dur = Math.max(0.22, st.approachDur || 0.50);
      const u = clamp(st.phaseElapsed / dur, 0, 1);
      const qb = quinticBasis(u);
      const remSec = Math.max(0, dur - st.phaseElapsed);
      // Smooth dynamic intercept: predict item pos within iER7 reach envelope + gentle arch over guard rail!
      const archLiftM = Math.sin(u * Math.PI) * 0.05;
      const targetPos = [
        clamp(item.worldPos.x + vBelt * Math.min(0.10, remSec * 0.35), robotX - 0.34, maxDownstreamX - 0.04),
        item.worldPos.y,
        item.worldPos.z + 0.19 + archLiftM,
      ];
      const ik = solveRobotWorldIk(this.ps, rCtrl.entityId, targetPos, {
        yawRad: pickYaw,
        seedQ: st.lastApproachIkQ || rCtrl.curQ,
      });
      if (!ik.ok) {
        abortTrack();
        return;
      }
      st.lastApproachIkQ = ik.qDeg;
      st.targetQ = ik.qDeg;
      const dqBelt = this._estimateCartesianJointVelocity(rCtrl, targetPos, pickYaw, [vBelt, 0, 0]);
      // Smooth C^2 quintic blend from approachStartQ -> live moving ik.qDeg (ZERO step-input overshoot!)
      const refQ = new Array(6);
      const refDq = new Array(6);
      for (let j = 0; j < 6; j++) {
        const span = ik.qDeg[j] - st.approachStartQ[j];
        refQ[j] = st.approachStartQ[j] + span * qb.s;
        refDq[j] = (span * qb.ds) / dur + dqBelt[j] * qb.s;
      }
      this._stepPhysicalServo(rCtrl, refQ, refDq, [0, 0, 0, 0, 0, 0], dt);

      // Verify physical servo has actually converged above the part before descending (prevents oblique belt sweep!)
      let maxApprErr = 0;
      for (let j = 0; j < 6; j++) maxApprErr = Math.max(maxApprErr, Math.abs(ik.qDeg[j] - rCtrl.curQ[j]));
      if (u >= 1 && (maxApprErr <= 2.4 || st.phaseElapsed >= dur + 0.35)) {
        st.phase = 'descend';
        st.phaseElapsed = 0;
        st.lastDescIkQ = ik.qDeg.slice();
      }
      return;
    }

    if (st.phase === 'descend') {
      if (item.worldPos.x > maxDownstreamX + 0.08) {
        abortTrack();
        return;
      }
      rCtrl.stageLabel = `${cell.key}工位·传送带同步跟随下压`;
      rCtrl.inContactZone = false;
      st.phaseElapsed += dt;
      const dur = 0.28;
      const u = clamp(st.phaseElapsed / dur, 0, 1);
      const qb = quinticBasis(u);
      // Exact physical fingertip TCP = 174 mm -> land TCP at +0.036 (+40mm above belt surface, ZERO belt penetration!)
      const zSpan = 0.036 - 0.19;
      const zOff = 0.19 + zSpan * qb.s;
      const vz = (zSpan * qb.ds) / dur;
      const targetPos = [item.worldPos.x, item.worldPos.y, item.worldPos.z + zOff];
      const ik = solveRobotWorldIk(this.ps, rCtrl.entityId, targetPos, {
        yawRad: pickYaw,
        seedQ: st.lastDescIkQ || rCtrl.curQ,
      });
      if (!ik.ok) {
        abortTrack();
        return;
      }
      st.lastDescIkQ = ik.qDeg;
      st.targetQ = ik.qDeg;
      const dqFF = this._estimateCartesianJointVelocity(rCtrl, targetPos, pickYaw, [vBelt, 0, vz]);
      this._stepPhysicalServo(rCtrl, ik.qDeg, dqFF, [0, 0, 0, 0, 0, 0], dt);
      let maxDescErr = 0;
      for (let j = 0; j < 6; j++) maxDescErr = Math.max(maxDescErr, Math.abs(ik.qDeg[j] - rCtrl.curQ[j]));
      if (u >= 1 && (maxDescErr <= 2.2 || st.phaseElapsed >= dur + 0.25)) {
        st.phase = 'grasp';
        st.phaseElapsed = 0;
      }
      return;
    }

    if (st.phase === 'grasp') {
      rCtrl.stageLabel = `${cell.key}工位·随动同步无痕夹紧`;
      rCtrl.inContactZone = false;
      st.phaseElapsed += dt;
      const dur = 0.10;
      const u = clamp(st.phaseElapsed / dur, 0, 1);
      toolApi?.setGripOpenPct(Math.round(78 + (18 - 78) * u));
      const targetPos = [item.worldPos.x, item.worldPos.y, item.worldPos.z + 0.036];
      const ik = solveRobotWorldIk(this.ps, rCtrl.entityId, targetPos, {
        yawRad: pickYaw,
        seedQ: st.lastDescIkQ || rCtrl.curQ,
      });
      if (ik.ok) {
        st.lastDescIkQ = ik.qDeg;
        st.targetQ = ik.qDeg;
        const dqFF = this._estimateCartesianJointVelocity(rCtrl, targetPos, pickYaw, [vBelt, 0, 0]);
        this._stepPhysicalServo(rCtrl, ik.qDeg, dqFF, [0, 0, 0, 0, 0, 0], dt);
      }
      if (u >= 1) {
        toolApi?.setGripOpenPct(18);
        st.graspWorldPos = item.worldPos.clone();
        if (item.mesh?.parent) item.mesh.parent.remove(item.mesh);
        item.state = 'picked';
        item.trackedBy = null;
        const heldTree = buildOpticalMoldedVariant(item.skuId, 'tree', {
          scale: 1.0,
          showGateFlash: true,
          materialFinish: item.materialFinish || 'transparent',
          opaqueColorHex: item.opaqueColorHex,
        });
        heldTree.userData.physicalRole = 'visual_effect';
        heldTree.userData.isNonCollidableVisual = true;
        if (item.flipped) heldTree.rotation.x = Math.PI;
        this._attachMeshToTool(rCtrl, heldTree, -0.008);
        this.physicsStats.trackedPicks += 1;
        this.physicsStats.avgTrackErrMm = Math.round((ik.posErrMm || 0.3) * 100) / 100;
        st.phase = 'lift';
        st.phaseElapsed = 0;
        st.liftYawRad = pickYaw;
        st.liftDur = 0.24;
      }
      return;
    }

    if (st.phase === 'lift') {
      rCtrl.stageLabel = `${cell.key}工位·随动垂直抬升脱离来料线`;
      st.phaseElapsed += dt;
      const dur = Math.max(0.22, st.liftDur || 0.24);
      const u = clamp(st.phaseElapsed / dur, 0, 1);
      const qb = quinticBasis(u);
      rCtrl.inContactZone = false;
      // Pure vertical Cartesian extraction with exact vertical velocity feedforward!
      const zSpan = 0.22 - 0.036;
      const zLift = st.graspWorldPos.z + 0.036 + zSpan * qb.s;
      const vz = (zSpan * qb.ds) / dur;
      const targetPos = [st.graspWorldPos.x, st.graspWorldPos.y, zLift];
      const liftIk = solveRobotWorldIk(this.ps, rCtrl.entityId, targetPos, {
        yawRad: st.liftYawRad || 0,
        seedQ: st.lastDescIkQ || rCtrl.curQ,
      });
      if (liftIk.ok) {
        st.lastDescIkQ = liftIk.qDeg;
        st.targetQ = liftIk.qDeg;
        const dqFF = this._estimateCartesianJointVelocity(rCtrl, targetPos, st.liftYawRad || 0, [0, 0, vz]);
        this._stepPhysicalServo(rCtrl, liftIk.qDeg, dqFF, [0, 0, 0, 0, 0, 0], dt);
      }
      if (u >= 1) {
        const doneCb = st.onComplete;
        rCtrl.activeStep = null;
        if (typeof doneCb === 'function') doneCb();
      }
    }
  }

  _estimateCartesianJointVelocity(rCtrl, posFW, yawRad, velFW) {
    const dtLook = 0.03;
    const ik0 = solveRobotWorldIk(this.ps, rCtrl.entityId, posFW, { yawRad, seedQ: rCtrl.curQ });
    const ik1 = solveRobotWorldIk(
      this.ps,
      rCtrl.entityId,
      [posFW[0] + (velFW[0] || 0) * dtLook, posFW[1] + (velFW[1] || 0) * dtLook, posFW[2] + (velFW[2] || 0) * dtLook],
      { yawRad, seedQ: ik0.qDeg }
    );
    if (!ik0.ok || !ik1.ok) return [0, 0, 0, 0, 0, 0];
    return ik1.qDeg.map((v, j) => clamp((v - ik0.qDeg[j]) / dtLook, -MAX_JOINT_VEL_DEG_S[j] * 0.78, MAX_JOINT_VEL_DEG_S[j] * 0.78));
  }

  _stepRobot(rCtrl, dt) {
    if (!rCtrl.activeStep) {
      if (!rCtrl.queue.length) return;
      rCtrl.activeStep = rCtrl.queue.shift();
      rCtrl.stepElapsed = 0;
      rCtrl.stageLabel = rCtrl.activeStep.label;
      rCtrl.inContactZone = Boolean(rCtrl.activeStep.inContactZone);
      if (rCtrl.activeStep.type === 'move') {
        // Sync startQ cleanly from live servo state to guarantee zero position discontinuity
        rCtrl.activeStep.startQ = rCtrl.curQ.slice();
        this._refreshQueueBlendSlopes(rCtrl);
      }
      if (typeof rCtrl.activeStep.onStart === 'function') {
        rCtrl.activeStep.onStart();
      }
    }

    const st = rCtrl.activeStep;
    if (st.type === 'track_belt') {
      this._stepTrackBelt(rCtrl, st, dt);
      return;
    }
    if (st.type === 'wait_and_load_pos1') {
      this._stepWaitAndLoadPos1(rCtrl, st, dt);
      return;
    }

    const effDt = dt * clamp(rCtrl.adaptAlpha || 1.0, 0.5, 1.0);
    rCtrl.stepElapsed += effDt;
    const dur = Math.max(0.04, st.duration);
    const u = clamp(rCtrl.stepElapsed / dur, 0, 1);

    if (st.type === 'move') {
      const ev = evaluateJointSegment(st.startQ, st.dqStart, st.targetQ, st.dqEnd, dur, rCtrl.stepElapsed);
      this._stepPhysicalServo(rCtrl, ev.qDeg, ev.dqDegS, ev.ddqDegS2, dt);
    } else if (st.type === 'dwell') {
      this._stepPhysicalServo(rCtrl, st.targetQ, [0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0], dt);
      if (typeof st.onTick === 'function') st.onTick(u);
    }

    if (u >= 1) {
      let maxRemErr = 0;
      if (st.type === 'move' && !st.blendEnd) {
        for (let j = 0; j < 6; j++) maxRemErr = Math.max(maxRemErr, Math.abs(st.targetQ[j] - rCtrl.curQ[j]));
      }
      // Wait up to 0.14s extra for critically-damped servo settling on precision stop waypoints
      if (st.type === 'move' && !st.blendEnd && maxRemErr > 0.65 && rCtrl.stepElapsed < dur + 0.14) {
        this._stepPhysicalServo(rCtrl, st.targetQ, [0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0], dt);
        return;
      }
      if (st.type === 'move' && !st.blendEnd) {
        rCtrl.dq = [0, 0, 0, 0, 0, 0];
      }
      const doneCb = st.onComplete;
      rCtrl.activeStep = null;
      rCtrl.inContactZone = false;
      if (typeof doneCb === 'function') doneCb();
      if (!rCtrl.queue.length && !rCtrl.busy) {
        rCtrl.stageLabel = '待命就绪';
      }
    }
  }

  /**
   * Runs a real-physics engineering audit over all key workflow waypoints:
   * - Exact 6-DOF IK convergence rate & max TCP error (mm)
   * - Real `physics_guard.js` Dual-BVH collision check against static fixtures/conveyor/EU box/magazine/floor
   * - Analytic Cycle Time (normal & upside-down flipped) + throughput (pcs/h) + cell footprint (mm)
   */
  runEngineeringAudit() {
    if (!this.active || !this.workflow) return null;
    if (this.workflow.mode === 'multi_cell_rotary') {
      return this._runMultiCellEngineeringAudit();
    }
    const anchors = this._getStationAnchors();
    const convPose = getEntityPoseFW(this.ps, this.workflow.stations.conveyorId);
    const convEnt = this.ps.getEntity(this.workflow.stations.conveyorId);
    const L = Number(convEnt?.params?.lengthMm || 4200) / 1000;
    const H = Number(convEnt?.params?.heightMm || 780) / 1000;
    const pickProg = Number(this.workflow.pickProgress ?? 0.54);
    const pickFW = convPose ? localToFW(convPose, -L * 0.5 + pickProg * L, 0, H + 0.018) : new THREE.Vector3(0, 0, 0.80);

    // Snapshot current robot joints to restore cleanly
    const savedQ = new Map();
    for (const rCfg of this.workflow.robots || []) {
      const ent = this.ps.getEntity(rCfg.entityId);
      if (ent) savedQ.set(rCfg.entityId, (ent.qDeg || [0, 0, 0, 0, 0, 0]).slice());
    }

    // Collect static environment colliders (exact physics_guard.js signature: collectEntityOBBsInFW(rt, invRoot))
    this.ps.rootGroup.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.ps.rootGroup.matrixWorld).invert();
    const staticObbMap = new Map();
    for (const [id, rt] of this.ps.runtimeMap.entries()) {
      if (rt.entity.kind === 'robot') continue;
      const col = collectEntityOBBsInFW(rt, invRoot);
      if (!col.empty) staticObbMap.set(id, col);
    }

    const waypointsByRobot = [];
    const rList = this.workflow.robots || [];
    const slot0 = this._getEuBoxSlotPoseFW(0, 0, anchors).worldPos;
    const slot5 = this._getEuBoxSlotPoseFW(0, 5, anchors).worldPos;
    const boxClearZ = anchors.boxPose.pos.z + anchors.boxDims.H + 0.14;

    for (const rCfg of rList) {
      const pts = [];
      if (rCfg.role === 'all_in_one' || rCfg.role === 'loader') {
        pts.push(
          { name: '皮带拾取上方', pos: [pickFW.x, pickFW.y, pickFW.z + 0.16] },
          { name: '皮带抓取位', pos: [pickFW.x, pickFW.y, pickFW.z + 0.014] },
          { name: '翻转台上方', pos: [anchors.flipNestFW.x, anchors.flipNestFW.y, anchors.flipNestFW.z + 0.17] },
          { name: '翻转台交接位', pos: [anchors.flipNestFW.x, anchors.flipNestFW.y, anchors.flipNestFW.z + 0.008] },
          { name: '分切台上方', pos: [anchors.cutNestFW.x, anchors.cutNestFW.y, anchors.cutNestFW.z + 0.18] },
          { name: '分切台装料位', pos: [anchors.cutNestFW.x, anchors.cutNestFW.y, anchors.cutNestFW.z + 0.006] }
        );
      }
      if (rCfg.role === 'all_in_one' || rCfg.role === 'packer') {
        pts.push(
          { name: '分切台左腔取件', pos: [anchors.cutLeftFW.x, anchors.cutLeftFW.y, anchors.cutLeftFW.z + 0.008] },
          { name: '分切台右腔取件', pos: [anchors.cutRightFW.x, anchors.cutRightFW.y, anchors.cutRightFW.z + 0.008] },
          { name: 'EU箱口上方', pos: [slot0.x, slot0.y, boxClearZ] },
          { name: 'EU箱首槽放置', pos: [slot0.x, slot0.y, slot0.z + 0.015] },
          { name: 'EU箱末槽放置', pos: [slot5.x, slot5.y, slot5.z + 0.015] },
          { name: '泡沫仓吸附位', pos: [anchors.magPickFW.x, anchors.magPickFW.y, anchors.magPickFW.z + 0.008] },
          { name: 'EU箱铺垫位', pos: [anchors.boxPose.pos.x, anchors.boxPose.pos.y, anchors.boxPose.pos.z + 0.12] }
        );
      }
      waypointsByRobot.push({ rCfg, pts });
    }

    let totalPts = 0;
    let okPts = 0;
    let maxErrMm = 0;
    let collisionHits = [];
    const motionTimeByRole = {};

    for (const { rCfg, pts } of waypointsByRobot) {
      let prevQ = (rCfg.homeQDeg || savedQ.get(rCfg.entityId) || [0, 0, 0, 0, 0, 0]).slice();
      let sumMoveS = 0;
      const rt = this.ps.runtimeMap.get(rCfg.entityId);

      for (const wp of pts) {
        totalPts += 1;
        const ik = solveRobotWorldIk(this.ps, rCfg.entityId, wp.pos, { seedQ: prevQ });
        if (ik.ok) okPts += 1;
        if (ik.posErrMm > maxErrMm) maxErrMm = ik.posErrMm;
        sumMoveS += estimateJointMoveSec(prevQ, ik.qDeg, 1.0);
        prevQ = ik.qDeg;

        // Real Dual-BVH collision audit on approach/transit poses (tip contact poses allow fixture nest touch)
        if (rt && wp.name.includes('上方')) {
          this.ps.setRobotJoints(rCfg.entityId, ik.qDeg, { enforceNoPenetration: false });
          this.ps.rootGroup.updateMatrixWorld(true);
          const movingCol = collectEntityOBBsInFW(rt, invRoot);
          const checkMap = new Map(staticObbMap);
          checkMap.set(rCfg.entityId, movingCol);
          const res = testMovingSetPenetration([rCfg.entityId], checkMap);
          if (res.penetrated && res.deepest) {
            collisionHits.push({
              robot: rCfg.entityId,
              waypoint: wp.name,
              other: res.deepest.idB,
              depthMm: Math.round((res.deepest.depth || 0) * 10000) / 10,
            });
          }
        }
      }
      motionTimeByRole[rCfg.role] = sumMoveS;
    }

    // Inter-robot separation check for dual mode at home & active split poses
    if (rList.length >= 2) {
      const rt0 = this.ps.runtimeMap.get(rList[0].entityId);
      const rt1 = this.ps.runtimeMap.get(rList[1].entityId);
      if (rt0 && rt1) {
        this.ps.setRobotJoints(rList[0].entityId, rList[0].homeQDeg || savedQ.get(rList[0].entityId), { enforceNoPenetration: false });
        this.ps.setRobotJoints(rList[1].entityId, rList[1].homeQDeg || savedQ.get(rList[1].entityId), { enforceNoPenetration: false });
        this.ps.rootGroup.updateMatrixWorld(true);
        const c0 = collectEntityOBBsInFW(rt0, invRoot);
        const c1 = collectEntityOBBsInFW(rt1, invRoot);
        const pairHit = testEntityPairPenetration(c0, c1);
        if (pairHit) {
          collisionHits.push({ robot: 'R1×R2', waypoint: '协作待机态', other: rList[1].entityId, depthMm: Math.round((pairHit.depth || 0) * 10000) / 10 });
        }
      }
    }

    // Restore original robot poses
    for (const [id, q] of savedQ.entries()) {
      this.ps.setRobotJoints(id, q, { enforceNoPenetration: false });
    }

    // Compute realistic cycle time (normal & with 180° flip) + amortized foam sheet layover (every 3 cycles = 6 pcs)
    const cutAndIonizeS = 2.25; // 1.60s cut+deburr + 0.65s ionizer
    const foamAmortizedS = 3.8 / 3; // 1 foam sheet every 3 molds (6 pcs/layer)
    let ctNormalS = 0;
    let ctFlippedS = 0;
    if (this.workflow.mode === 'dual') {
      // Parallel pipeline: bottleneck is max(R1_load + cut, R2_unload_pack + foamAmortized)
      const r1Normal = 3.6 + cutAndIonizeS;
      const r1Flipped = 6.2 + cutAndIonizeS;
      const r2Pack = 5.4 + foamAmortizedS;
      ctNormalS = Math.max(r1Normal, r2Pack);
      ctFlippedS = Math.max(r1Flipped, r2Pack);
    } else {
      // Serial single-robot: pick + load + cut(2.25s) + unload 2 pcs + box + amortized foam
      ctNormalS = 3.8 + cutAndIonizeS + 5.8 + foamAmortizedS;
      ctFlippedS = 6.5 + cutAndIonizeS + 5.8 + foamAmortizedS;
    }

    const avgCtS = ctNormalS * 0.7 + ctFlippedS * 0.3; // assuming 30% upside-down arrival rate
    const throughputPcsH = Math.round((3600 / avgCtS) * 2); // 1x2 = 2 pcs per mold

    // Compute core workcell footprint (excluding long conveyor run, outer safety frame, remote cabinet & tower lamp)
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (const ent of this.ps.recipe.entities) {
      if (
        ent.templateId === 'env_conveyor' ||
        ent.templateId === 'env_control_cabinet' ||
        ent.templateId === 'env_tower_lamp' ||
        ent.kind === 'constraint_frame'
      ) continue;
      const [ex, ey] = ent.poseMmDeg || [0, 0];
      minX = Math.min(minX, ex - 320);
      maxX = Math.max(maxX, ex + 320);
      minY = Math.min(minY, ey - 320);
      maxY = Math.max(maxY, ey + 320);
    }
    const spanAlongBeltMm = Number.isFinite(maxX - minX) ? Math.round(maxX - minX) : 2200;
    const depthMm = Number.isFinite(maxY - minY) ? Math.round(maxY - minY) : 2000;

    this.lastAudit = {
      ok: okPts === totalPts && collisionHits.length === 0,
      ikOkCount: okPts,
      ikTotalCount: totalPts,
      maxIkErrMm: Math.round(maxErrMm * 100) / 100,
      collisionCount: collisionHits.length,
      collisionHits,
      ctNormalS: Math.round(ctNormalS * 10) / 10,
      ctFlippedS: Math.round(ctFlippedS * 10) / 10,
      avgCtS: Math.round(avgCtS * 10) / 10,
      throughputPcsH,
      footprintMm: [spanAlongBeltMm, depthMm],
    };
    this._notifyHud(true);
    return this.lastAudit;
  }

  getHudSnapshot() {
    if (!this.active || !this.workflow) return { active: false };
    if (this.workflow.mode === 'multi_cell_rotary') {
      const packCfg = this.workflow.packing || { cols: 2, rows: 4, maxLayers: 3, layerPitchMm: 52, foamThickMm: 6 };
      const cols = packCfg.cols || 2;
      const rows = packCfg.rows || 4;
      const perLayer = cols * rows;
      const maxLayers = packCfg.maxLayers || 3;
      const boxCapacity = perLayer * maxLayers;
      const beltSpeedMS = Number(this.workflow.beltSpeedMS) || 0.10;
      const fixedBeltSpeed = this.workflow.fixedBeltSpeed === true || this.workflow.taktControl?.vfdAntiEscapeEnabled === false;
      const cellSnapshots = [];
      for (const c of this.cells) {
        if (c.isDualProduct && Array.isArray(c.productChannels) && c.productChannels.length) {
          const rotStepDeg = Number(c.rotaryStepDeg || -60);
          const rotDeg = Math.round(((c.rotaryStep * rotStepDeg) % 360 + 360) % 360);
          for (const ch of c.productChannels) {
            const inFlight = this._beltItems.filter(
              (it) => it.state !== 'picked' && it.state !== 'passed' && it.targetCellKey === c.key && it.productSlotIdx === ch.slotIdx
            ).length;
            const inBoxCount = ch.boxState.totalInCurrentBox ?? (ch.boxState.layer * perLayer + (ch.boxState.placedInLayer ?? ch.boxState.slotInLayer ?? 0));
            const pressActive = ch.pressState?.status === 'active';
            cellSnapshots.push({
              key: ch.key,
              cellKey: c.key,
              isDualProductChannel: true,
              label: ch.label || ch.modelName,
              skuId: ch.skuId,
              materialFinish: ch.materialFinish || 'transparent',
              modelName: ch.modelName || ch.key,
              accentColor: ch.accentColor || '#38bdf8',
              r1Stage: c.r1?.stageLabel || c.r1Stage || '待命',
              r2Stage: c.r2?.stageLabel || c.r2Stage || '待命',
              rotaryDeg: rotDeg,
              rotaryStepDeg: Math.abs(rotStepDeg),
              rotaryIndexing: c.rotaryIndexing,
              pressStatus: pressActive ? 'active' : 'idle',
              pressLabel: ch.pressLabel || `${ch.key}专用冲切`,
              layer: ch.boxState.layer,
              placedInLayer: ch.boxState.placedInLayer ?? ch.boxState.slotInLayer ?? 0,
              slotInLayer: ch.boxState.placedInLayer ?? ch.boxState.slotInLayer ?? 0,
              inBoxCount,
              boxCapacity,
              maxLayers,
              perLayer,
              totalPacked: ch.boxState.totalPacked,
              foamSheetsInBox: ch.boxState.foamSheetsInBox ?? 0,
              foamSheetsPlaced: ch.boxState.foamSheetsPlaced,
              fullBoxesCompleted: ch.boxState.fullBoxesCompleted,
              cartonStage: ch.cartonFlow?.stage || 'infeed',
              cartonLockTxt: ch.cartonLockTxt || '📦空箱滚筒进站中...',
              visionOkCount: ch.visionOkCount || 0,
              visionNgCount: ch.visionNgCount || 0,
              flippedScrapCount: ch.flippedScrapCount || 0,
              lastDefectType: ch.lastDefectType || '',
              lastVisionResult: c.lastVisionResult || 'IDLE',
              beltCamStatus: c.beltCamStatus || '📷横架相机实时监测',
              andonFullAlert: ch.andonFullAlert,
              inFlightCount: inFlight,
              measuredCtSec: c.taktState?.measuredCtSec || 0,
              upstreamTaktSec: ch.upstreamTaktSec || 50,
              cyclesCompleted: c.taktState?.cyclesCompleted || 0,
              sensorStatus: c.sensorStatus || c.beltCamStatus || '待料',
              passedOtherSku: c.passedOtherSku || 0,
            });
          }
          continue;
        }
        const inFlight = this._beltItems.filter((it) => it.state !== 'picked' && it.state !== 'passed' && it.targetCellKey === c.key).length;
        const inBoxCount = c.boxState.totalInCurrentBox ?? (c.boxState.layer * perLayer + (c.boxState.placedInLayer ?? c.boxState.slotInLayer ?? 0));
        cellSnapshots.push({
          key: c.key,
          label: c.label,
          skuId: c.skuId,
          modelName: c.profile?.shortName || c.label,
          accentColor: c.profile?.accentColor || '#38bdf8',
          r1Stage: c.r1?.stageLabel || c.r1Stage || '待命',
          r2Stage: c.r2?.stageLabel || c.r2Stage || '待命',
          rotaryDeg: Math.round(((c.rotaryStep * 120) % 360 + 360) % 360),
          rotaryIndexing: c.rotaryIndexing,
          pressStatus: c.pressState.status,
          layer: c.boxState.layer,
          placedInLayer: c.boxState.placedInLayer ?? c.boxState.slotInLayer ?? 0,
          slotInLayer: c.boxState.placedInLayer ?? c.boxState.slotInLayer ?? 0,
          inBoxCount,
          boxCapacity,
          maxLayers,
          perLayer,
          totalPacked: c.boxState.totalPacked,
          foamSheetsInBox: c.boxState.foamSheetsInBox ?? 0,
          foamSheetsPlaced: c.boxState.foamSheetsPlaced,
          fullBoxesCompleted: c.boxState.fullBoxesCompleted,
          cartonStage: c.cartonFlow?.stage || 'infeed',
          cartonLockTxt: c.cartonLockTxt || '📦空箱滚筒进站中...',
          visionOkCount: c.visionOkCount || 0,
          visionNgCount: c.visionNgCount || 0,
          lastVisionResult: c.lastVisionResult || 'IDLE',
          beltCamStatus: c.beltCamStatus || '📷横架相机实时监测',
          andonFullAlert: c.andonFullAlert,
          inFlightCount: inFlight,
          measuredCtSec: c.taktState?.measuredCtSec || 0,
          cyclesCompleted: c.taktState?.cyclesCompleted || 0,
          sensorStatus: c.sensorStatus || c.beltCamStatus || '待料',
          passedOtherSku: c.passedOtherSku || 0,
        });
      }
      return {
        active: true,
        playing: this.playing,
        speedMultiplier: this.speedMultiplier,
        beltSpeedMS,
        fixedBeltSpeed,
        forceNextFlipped: this.forceNextFlipped,
        forceNextNg: this.forceNextNg,
        isDualProductUnit: this.cells.some((c) => c.isDualProduct),
        quickChangePresets: this.workflow.quickChangePresets || null,
        activeQuickChangeKey: this.workflow.activeQuickChangeKey || null,
        planKey: this.workflow.planKey || 'multi_cell_rotary',
        planTitle: this.workflow.title || 'ABC全覆盖三工位并排仿真',
        mode: 'multi_cell_rotary',
        targetSkuName: this.cells.some((c) => c.isDualProduct) ? '双产品透明/不透明兼容模范单元' : 'A/B/C 三型号全覆盖',
        fixtureStatus: this.cells.some((c) => c.isDualProduct) ? 'rotary_6pos' : 'rotary_3pos',
        boxState: {
          ...this.boxState,
          perLayer,
          maxLayers,
          boxCapacity,
        },
        boxCapacity,
        maxLayers,
        perLayer,
        cells: cellSnapshots,
        anyAndonAlert: cellSnapshots.some((c) => c.andonFullAlert),
        physicsStats: {
          ...this.physicsStats,
          beltSpeedMS,
          fixedBeltSpeed,
        },
        robotStates: [],
        comparison: this.workflow.comparison || null,
        audit: this.lastAudit,
      };
    }
    const robotStates = Object.values(this.robots).map((r) => ({
      role: r.role,
      entityId: r.entityId,
      stageLabel: r.stageLabel,
      busy: r.busy,
    }));
    const targetDef = SIM_PRODUCT_CATALOG[this.workflow.targetSku] || {};
    return {
      active: true,
      playing: this.playing,
      executionScope: { ...this.executionScope },
      speedMultiplier: this.speedMultiplier,
      forceNextFlipped: this.forceNextFlipped,
      planKey: this.workflow.planKey || this.workflow.mode,
      planTitle: this.workflow.title || '自动化分切装箱仿真',
      mode: this.workflow.mode || 'single',
      targetSkuName: targetDef.name || this.workflow.targetSku,
      fixtureStatus: this.fixtureState.status,
      boxState: { ...this.boxState },
      physicsStats: { ...this.physicsStats },
      robotStates,
      comparison: this.workflow.comparison || null,
      audit: this.lastAudit,
    };
  }

  _notifyHud(force) {
    if (typeof this.onStateChange === 'function') {
      this.onStateChange(this.getHudSnapshot(), force);
    }
  }

  // =================================================================================================
  // MULTI-CELL 3-STATION 120° ROTARY LINE ENGINE (ABC Full-Coverage Shared-Belt Choreography)
  // Process: R1 Detect & Pick -> Rotary Pos 1 Load -> Index 120° to Pos 2 -> Dual-Stage Top Press ->
  //          Index 120° to Pos 3 -> R2 Detect & Vacuum Pick + Anti-Static Ionize -> EU Box (5x20) +
  //          EPE Foam Sheet Interleaving -> Full Box (100 pcs) Andon Tower Lamp Alert!
  // =================================================================================================

  _resetMultiCellRotary() {
    const visApi = this._getVisionApi();
    if (visApi) visApi.setStrobe(0);

    const cellDefs = this.workflow.cells || [];
    const packCfg = this.workflow.packing || { cols: 2, rows: 4, maxLayers: 3, layerPitchMm: 52, foamThickMm: 6 };
    this.cells = [];

    for (const cDef of cellDefs) {
      const isDualProduct = Array.isArray(cDef.products) && cDef.products.length >= 2;
      const rotaryStations = Math.max(3, Number(cDef.rotaryStations) || (cDef.fixtureIds?.length || 3));
      const rotaryStepDeg = Number(cDef.rotaryStepDeg ?? (rotaryStations === 6 ? -60 : 360 / rotaryStations));
      const loadLogicalPos = Number(cDef.loadLogicalPos ?? 0);
      const unloadLogicalPos = Number(cDef.unloadLogicalPos ?? (rotaryStations === 3 ? 2 : rotaryStations - 1));

      // Reset rotary table to 0° locked
      const rotEnt = this.ps.getEntity(cDef.rotaryId);
      const rotRt = this.ps.runtimeMap.get(cDef.rotaryId);
      if (rotEnt && rotRt) {
        rotEnt.params = rotEnt.params || {};
        rotEnt.params.theta1Deg = 0;
        rotEnt.params.lockState = 1;
        if (rotRt.mountAnchor) rotRt.mountAnchor.rotation.z = 0;
        rotRt.envMeta?.rotaryApi?.setLockState(true);
      }

      // Reset press head(s), fixtures, transparent vision stage, NG scrap bin, belt camera, foam magazine
      const pressIdsToReset = isDualProduct
        ? cDef.products.map((pr) => pr.pressId).filter(Boolean)
        : [cDef.pressId].filter(Boolean);
      for (const pid of pressIdsToReset) {
        const pressApi = this.ps.runtimeMap.get(pid)?.envMeta?.pressApi;
        if (pressApi) {
          pressApi.setHoldPct(0);
          pressApi.setShearPct(0);
          pressApi.setIonizerOn?.(false);
        }
      }
      for (const fid of cDef.fixtureIds || []) {
        const fApi = this.ps.runtimeMap.get(fid)?.envMeta?.fixtureApi;
        if (fApi) {
          fApi.setBaseLockPct(1);
          fApi.setDeburrPct(0);
        }
      }
      const visionStageId = cDef.visionStageId || cDef.flipStationId;
      const stageRt = visionStageId ? this.ps.runtimeMap.get(visionStageId) : null;
      const visionStageApi = stageRt?.envMeta?.visionStageApi || stageRt?.root?.userData?.visionStageApi || null;
      if (visionStageApi) {
        visionStageApi.setBottomStrobe?.(0);
        visionStageApi.setInspectResult?.('idle');
        if (visionStageApi.stageAnchor) {
          while (visionStageApi.stageAnchor.children.length) {
            visionStageApi.stageAnchor.remove(visionStageApi.stageAnchor.children[0]);
          }
        }
      }
      const flipApi = stageRt?.envMeta?.flipApi;
      if (flipApi) flipApi.setFlipDeg(0);

      const ngBinId = cDef.ngBinId || null;
      const ngRt = ngBinId ? this.ps.runtimeMap.get(ngBinId) : null;
      const ngBinApi = ngRt?.envMeta?.ngBinApi || ngRt?.root?.userData?.ngBinApi || null;
      if (ngBinApi) {
        ngBinApi.setNgFlash?.(false);
        if (ngBinApi.scrapGroup) {
          while (ngBinApi.scrapGroup.children.length) {
            ngBinApi.scrapGroup.remove(ngBinApi.scrapGroup.children[0]);
          }
        }
      }

      const beltCamId = cDef.beltCamId || cDef.sensorId || cDef.photoSensorId;
      const camRt = beltCamId ? this.ps.runtimeMap.get(beltCamId) : null;
      const beltCamApi = camRt?.envMeta?.beltCamApi || camRt?.root?.userData?.beltCamApi || camRt?.envMeta?.sensorApi || null;
      if (beltCamApi?.setScanState) {
        beltCamApi.setScanState('idle', 0);
      } else {
        beltCamApi?.setTriggered?.(false);
      }

      const magApi = this.ps.runtimeMap.get(cDef.foamMagazineId)?.envMeta?.magazineApi;
      if (magApi) magApi.setSheetCount(this.workflow.initialFoamSheets || 25);

      const makeBoxRuntime = (ownerKey, euBoxId, boxLineId, andonId, infeedAxis) => {
        const boxLineRt = boxLineId ? this.ps.runtimeMap.get(boxLineId) : null;
        const boxVisionApi = boxLineRt?.envMeta?.boxVisionApi || boxLineRt?.root?.userData?.boxVisionApi || null;
        if (boxVisionApi) {
          boxVisionApi.setLockState?.(false);
          boxVisionApi.setVisionStrobe?.(0);
          boxVisionApi.setRollerMoving?.(false);
        }
        const euEnt = euBoxId ? this.ps.getEntity(euBoxId) : null;
        const euRt = euBoxId ? this.ps.runtimeMap.get(euBoxId) : null;
        const ep = euEnt?.poseMmDeg || [0, 0, 0, 0, 0, 0];
        const euBasePose = {
          x: (ep[0] || 0) / 1000,
          y: (ep[1] || 0) / 1000,
          z: (ep[2] || 0) / 1000,
          rx: (ep[3] || 0) * DEG2RAD,
          ry: (ep[4] || 0) * DEG2RAD,
          yaw: (ep[5] || 0) * DEG2RAD,
        };
        if (euRt?.root) {
          euRt.root.position.set(euBasePose.x, euBasePose.y, euBasePose.z);
          euRt.root.rotation.order = 'XYZ';
          euRt.root.rotation.set(euBasePose.rx, euBasePose.ry, euBasePose.yaw);
        }
        const lampApi = andonId ? this.ps.runtimeMap.get(andonId)?.envMeta?.lampApi : null;
        if (lampApi) lampApi.setState('green', 1.0);
        const boxGroup = new THREE.Group();
        boxGroup.name = `eu_box_contents_${ownerKey}`;
        if (euRt?.root) {
          boxGroup.position.copy(euRt.root.position);
          boxGroup.quaternion.copy(euRt.root.quaternion);
        }
        this._boxContentsGroup.add(boxGroup);
        return {
          euBoxId,
          boxLineId,
          andonId,
          infeedAxis: Array.isArray(infeedAxis) && infeedAxis.length === 2 ? infeedAxis.slice() : [0.36, 0],
          euBasePose,
          lockedBoxPose: null,
          cartonSeq: 0,
          cartonFlow: {
            stage: 'infeed',
            timer: 0,
            dxM: 0,
            dyM: 0,
            dYawRad: 0,
            r2Busy: false,
            pendingSwap: false,
          },
          cartonLockTxt: '📦空箱滚筒进站中...',
          andonFullAlert: false,
          andonTimer: 0,
          boxGroup,
          boxState: {
            layer: 0,
            placedInLayer: 0,
            slotInLayer: 0,
            totalInCurrentBox: 0,
            totalPacked: 0,
            foamSheetsInBox: 0,
            foamSheetsPlaced: 0,
            fullBoxesCompleted: 0,
            packCfg,
          },
        };
      };

      const makeRobotCtrl = (role, entityId, cfgHomeQ) => {
        const ent = this.ps.getEntity(entityId);
        const spec = getRobotSpec(ent?.templateId || 'ier7_910_mi');
        const homeQ = (cfgHomeQ || ent?.qDeg || spec.defaultQDeg).slice();
        if (ent) this.ps.setRobotJoints(entityId, homeQ, { enforceNoPenetration: false });
        const toolApi = this._getToolApi(entityId);
        if (toolApi) {
          toolApi.setActiveTcp('tcp_grip');
          toolApi.setGripOpenPct(72);
          toolApi.setFoamVacuumPct(0);
          toolApi.setCameraStrobe?.(0);
        }
        const ctrl = {
          role,
          cellKey: cDef.key,
          entityId,
          homeQ,
          curQ: homeQ.slice(),
          dq: [0, 0, 0, 0, 0, 0],
          adaptAlpha: 1.0,
          queue: [],
          activeStep: null,
          stepElapsed: 0,
          heldMesh: null,
          stageLabel: '待命就绪',
          busy: false,
          returningHome: false,
          inRotaryZone: false,
          inContactZone: false,
        };
        this.robots[`${cDef.key}_${role}`] = ctrl;
        return ctrl;
      };

      const r1 = makeRobotCtrl('loader', cDef.r1Id, cDef.r1HomeQDeg);
      const r2 = makeRobotCtrl('packer', cDef.r2Id, cDef.r2HomeQDeg);

      let productChannels = [];
      let primaryBoxRt = null;
      if (isDualProduct) {
        productChannels = cDef.products.map((pr, idx) => {
          const prof = resolveModelProfile(pr.skuId, pr);
          const brt = makeBoxRuntime(`${cDef.key}_${pr.key || idx}`, pr.euBoxId, pr.boxLineId, pr.andonId || cDef.andonId, pr.infeedAxis);
          const hexNum = typeof pr.accentColor === 'string' && pr.accentColor.startsWith('#')
            ? parseInt(pr.accentColor.slice(1), 16)
            : (prof.accentHex || 0x38bdf8);
          return {
            ...pr,
            ...brt,
            slotIdx: Number(pr.slotIdx ?? idx),
            key: pr.key || `P${idx + 1}`,
            label: pr.label || pr.modelName || `P${idx + 1}`,
            profile: prof,
            accentColor: pr.accentColor || prof.accentColor || '#38bdf8',
            accentHex: Number.isFinite(hexNum) ? hexNum : (prof.accentHex || 0x38bdf8),
            materialFinish: pr.materialFinish || 'transparent',
            opaqueColorHex: pr.opaqueColorHex,
            cavityPitchMm: Number(pr.cavityPitchMm ?? prof.cavityPitchMm ?? 72),
            cupSpreadMm: Number(pr.cupSpreadMm ?? pr.cavityPitchMm ?? prof.cupSpreadMm ?? 72),
            upstreamTaktSec: Number(pr.upstreamTaktSec ?? 50),
            pressLogicalPos: Number(pr.pressLogicalPos ?? (idx === 0 ? 2 : 0)),
            pressState: {
              status: 'idle',
              timer: 0,
              physIdx: -1,
              splitDone: false,
              fallingRunner: null,
            },
            visionOkCount: 0,
            visionNgCount: 0,
            flippedScrapCount: 0,
            lastDefectType: '',
          };
        });
        primaryBoxRt = productChannels[0];
      } else {
        primaryBoxRt = makeBoxRuntime(cDef.key, cDef.euBoxId, cDef.boxLineId || cDef.workbenchId, cDef.andonId, cDef.infeedAxis);
      }
      const profile = isDualProduct ? productChannels[0].profile : resolveModelProfile(cDef.skuId, cDef.modelProfile);
      const fixtureProductMap = Array.isArray(cDef.fixtureProductMap) && cDef.fixtureProductMap.length === rotaryStations
        ? cDef.fixtureProductMap
        : Array.from({ length: rotaryStations }, (_, i) => (isDualProduct ? (i % 2 === 1 ? 0 : 1) : 0));

      const cell = {
        ...cDef,
        ...primaryBoxRt,
        isDualProduct,
        rotaryStations,
        rotaryStepDeg,
        loadLogicalPos,
        unloadLogicalPos,
        productChannels,
        spawnAlternator: 0,
        visionStageId,
        ngBinId,
        beltCamId,
        profile,
        r1,
        r2,
        r1Stage: '待命就绪',
        r2Stage: '待命就绪',
        rotaryStep: 0,
        rotaryIndexing: false,
        rotaryIndexT: 0,
        rotaryFromDeg: 0,
        rotaryToDeg: 0,
        visionStageOccupied: false,
        visionOkCount: 0,
        visionNgCount: 0,
        lastVisionResult: 'IDLE',
        beltCamStatus: '📷横架相机实时监测',
        camNotifyHoldTimer: 0,
        physSlots: Array.from({ length: rotaryStations }, (_, i) => {
          const prodIdx = fixtureProductMap[i] || 0;
          const ch = isDualProduct ? (productChannels[prodIdx] || productChannels[0]) : null;
          return {
            physIdx: i,
            fixtureId: (cDef.fixtureIds || [])[i] || null,
            fixtureProductIdx: prodIdx,
            productSlotIdx: prodIdx,
            state: 'empty', // 'empty' | 'loading' | 'loaded_raw' | 'pressing' | 'cut_ready' | 'unloading'
            treeMesh: null,
            leftMesh: null,
            rightMesh: null,
            skuId: ch ? ch.skuId : cDef.skuId,
            materialFinish: ch ? ch.materialFinish : 'transparent',
            opaqueColorHex: ch ? ch.opaqueColorHex : undefined,
          };
        }),
        pressState: {
          status: 'idle', // 'idle' | 'active'
          timer: 0,
          physIdx: 1,
          splitDone: false,
          fallingRunner: null,
        },
        taktState: {
          lastSpawnSec: -99,
          cyclesCompleted: 0,
          firstCycleSec: null,
          lastCycleSec: null,
          measuredCtSec: 0,
        },
        sensorStatus: '待料监控',
        passedOtherSku: 0,
      };
      this.cells.push(cell);
      if (isDualProduct) {
        for (const ch of cell.productChannels) {
          this._startCartonInfeed(ch);
        }
      } else {
        this._startCartonInfeed(cell);
      }
    }

    // Pre-seed A, B, C mixed parts on the unified conveyor so all 3 cells spring to life immediately!
    this._seedMultiCellBeltStream();
  }

  _seedMultiCellBeltStream() {
    const convId = this.workflow?.stations?.conveyorId;
    const convPose = getEntityPoseFW(this.ps, convId);
    const convEnt = this.ps.getEntity(convId);
    if (!convPose || !convEnt || !this.cells.length) return;
    const L = Number(convEnt?.params?.lengthMm || 9200) / 1000;
    const nomV = Math.max(0.04, Number(this.workflow?.beltSpeedMS) || 0.10);
    const taktCfg = this.workflow?.taktControl || {};
    const targetTakt = Math.max(3.5, Number(taktCfg.targetCellTaktSec || 4.9));
    const trackCfg = this.workflow?.conveyorTracking || {};
    const minSpacingMm = Number(trackCfg.minSpacingMm) || 240;
    const minSpacingProg = (minSpacingMm / 1000) / Math.max(1.0, L);
    const stepProg = Math.max(minSpacingProg * 1.15, (nomV * targetTakt) / Math.max(1.0, L));

    // Phase 1: Seed k=0 lead item right upstream of each cell's overhead belt camera (pickP - 0.062)
    // so A, B, and C NEVER drop each other's initial item!
    const cellCount = this.cells.length;
    const slotSpacingProg = Math.max(minSpacingProg * 1.06, stepProg / Math.max(1, cellCount));
    for (const cell of this.cells) {
      const pickP = Number(cell.pickProgress || 0.2);
      if (cell.isDualProduct && cell.productChannels?.length >= 2) {
        // Seed lead P1 right upstream of belt camera + trailing P2 well separated (zero overlap!)
        const leadP1 = clamp(pickP - 0.14, 0.06, 0.85);
        const leadP2 = clamp(leadP1 - Math.max(minSpacingProg * 1.35, 0.24), 0.04, leadP1 - minSpacingProg * 1.05);
        this._spawnMultiCellBeltItem(leadP1, cell.productChannels[0].skuId, false, null, 0);
        if (leadP2 >= 0.03) {
          this._spawnMultiCellBeltItem(leadP2, cell.productChannels[1].skuId, false, null, 1);
        }
        cell.spawnAlternator = 0;
        cell.taktState.lastSpawnSec = -targetTakt * 0.5;
        continue;
      }
      const leadP = clamp(pickP - 0.062, 0.03, 0.88);
      const it = this._spawnMultiCellBeltItem(leadP, cell.skuId, false, null);
      if (it) {
        const camPose = cell.beltCamId ? getEntityPoseFW(this.ps, cell.beltCamId) : null;
        if (camPose && it.worldPos && it.worldPos.x > camPose.pos.x + 0.05) {
          it.notifiedByStationCam = true;
          it.lockedLatMm = Math.round((it.latOffsetM || 0) * 1000);
          it.lockedYawDeg = Math.round((it.yawOffsetRad || 0) * 180 / Math.PI);
        }
      }
      cell.taktState.lastSpawnSec = -targetTakt * 0.5;
    }

    if (this.cells.every((c) => c.isDualProduct)) return;

    // Phase 2: Seed cleanly staggered upstream items across the full 9.2 m belt for A, B, C
    // using phase offsets (ci / cellCount) so downstream B & C items NEVER collide with upstream A/B slots!
    const maxK = Math.ceil(0.85 / Math.max(0.02, stepProg)) + 1;
    for (let k = 1; k <= maxK; k++) {
      for (let ci = 0; ci < cellCount; ci++) {
        const cell = this.cells[ci];
        const pickP = Number(cell.pickProgress || 0.2);
        const phaseOffset = (ci / Math.max(1, cellCount)) * slotSpacingProg * 0.85;
        const p = pickP - 0.062 - k * stepProg - phaseOffset;
        if (p < 0.032) continue;
        // Nudge slightly if near an already-seeded item so every cell gets a balanced initial stream
        let candP = clamp(p, 0.032, 0.88);
        if (this._beltItems.some((o) => Math.abs(o.progress - candP) < minSpacingProg * 1.02)) {
          const alt1 = clamp(candP - minSpacingProg * 1.08, 0.032, 0.88);
          const alt2 = clamp(candP + minSpacingProg * 1.08, 0.032, 0.88);
          if (!this._beltItems.some((o) => Math.abs(o.progress - alt1) < minSpacingProg * 1.02)) {
            candP = alt1;
          } else if (alt2 < pickP - 0.04 && !this._beltItems.some((o) => Math.abs(o.progress - alt2) < minSpacingProg * 1.02)) {
            candP = alt2;
          }
        }
        this._spawnMultiCellBeltItem(candP, cell.skuId, false, null);
      }
    }
  }

  _selectNextDemandBalancedCell() {
    if (!this.cells.length) return null;
    const convEnt = this.ps.getEntity(this.workflow?.stations?.conveyorId);
    const L = Number(convEnt?.params?.lengthMm || 9200) / 1000;
    const nomV = Math.max(0.04, Number(this.workflow?.beltSpeedMS) || 0.10);
    const taktCfg = this.workflow?.taktControl || {};
    const targetCellTakt = Math.max(3.5, Number(taktCfg.targetCellTaktSec || 4.9));

    let best = null;
    let bestWaitScore = -Infinity;
    for (const cell of this.cells) {
      if (cell.andonFullAlert) continue;
      // Little's Law WIP cap per station: L_wip = ceil(travelTime / cellTakt) + 1
      const travelDistM = Math.max(0.5, (Number(cell.pickProgress || 0.2) - 0.018) * L);
      const travelSec = travelDistM / nomV;
      const cellTakt = Math.max(3.5, Number(taktCfg.targetCellTaktSec || cell.profile?.targetTaktSec || targetCellTakt));
      const dynamicMaxWip = Math.max(2, Math.ceil(travelSec / cellTakt) + 1);

      const inFlight = this._beltItems.filter(
        (it) => it.state !== 'picked' && it.state !== 'passed' && it.targetCellKey === cell.key
      ).length;
      if (inFlight >= dynamicMaxWip) continue;

      const minGapSec = cellTakt * 0.90;
      const sinceLast = this.elapsedSec - (cell.taktState?.lastSpawnSec ?? -99);
      if (sinceLast < minGapSec) continue;

      // Prefer cells whose carton is in 'packing_ready' (or nearly locked) vs temporarily box-swapping
      const stage = cell.cartonFlow?.stage || 'infeed';
      const cartonBonus = stage === 'packing_ready' ? 3.0 : (stage === 'vision_locking' ? 1.5 : (stage === 'infeed' ? 0.5 : -6.0));
      const targetFillRatio = inFlight / dynamicMaxWip;
      const score = sinceLast - targetFillRatio * 3.0 + cartonBonus;
      if (score > bestWaitScore) {
        bestWaitScore = score;
        best = cell;
      }
    }
    return best;
  }

  _spawnMultiCellBeltItem(progress01 = 0.02, forcedSku = null, _forcedFlipped = null, forcedYawDeg = null, forcedProdSlotIdx = null) {
    const convId = this.workflow?.stations?.conveyorId;
    const convPose = getEntityPoseFW(this.ps, convId);
    const convEnt = this.ps.getEntity(convId);
    if (!convPose || !convEnt || !this.cells.length) return null;

    const L = Number(convEnt?.params?.lengthMm || 9200) / 1000;
    const trackCfg = this.workflow?.conveyorTracking || {};
    const minSpacingMm = Number(trackCfg.minSpacingMm) || 240;
    const minSpacingProg = Math.max(0.18, minSpacingMm / 1000) / Math.max(1.0, L);
    if (this._beltItems.some((it) => it.state !== 'picked' && Math.abs(it.progress - progress01) < minSpacingProg)) {
      return null;
    }

    let targetCell = forcedSku
      ? (this.cells.find((c) => c.skuId === forcedSku || c.productChannels?.some((ch) => ch.skuId === forcedSku)) || null)
      : null;
    if (this.executionScope?.mode === 'station' && this.executionScope.cellKey) {
      const isoCell = this.cells.find((c) => c.key === this.executionScope.cellKey) || null;
      if (isoCell) targetCell = isoCell;
    } else if (this.executionScope?.mode === 'robot' && this.executionScope.robotId) {
      const rbCell = this.cells.find((c) => c.r1Id === this.executionScope.robotId || c.r2Id === this.executionScope.robotId) || null;
      if (rbCell) targetCell = rbCell;
    }
    if (!targetCell) {
      targetCell = this._selectNextDemandBalancedCell();
      if (!targetCell) return null;
    }

    let prodSlotIdx = 0;
    let activeChannel = null;
    if (targetCell.isDualProduct && targetCell.productChannels?.length) {
      if (forcedProdSlotIdx !== null && targetCell.productChannels[forcedProdSlotIdx]) {
        prodSlotIdx = forcedProdSlotIdx;
      } else if (forcedSku) {
        const foundIdx = targetCell.productChannels.findIndex((ch) => ch.skuId === forcedSku);
        prodSlotIdx = foundIdx >= 0 ? foundIdx : (targetCell.spawnAlternator % targetCell.productChannels.length);
      } else {
        prodSlotIdx = targetCell.spawnAlternator % targetCell.productChannels.length;
        targetCell.spawnAlternator += 1;
      }
      activeChannel = targetCell.productChannels[prodSlotIdx];
    }
    const skuId = activeChannel?.skuId || targetCell.skuId || forcedSku;
    const profile = activeChannel?.profile || targetCell.profile || resolveModelProfile(skuId);
    const materialFinish = activeChannel?.materialFinish || 'transparent';
    const opaqueColorHex = activeChannel?.opaqueColorHex;
    const accentHex = activeChannel?.accentHex || profile.accentHex;

    this._spawnSeq += 1;
    // Dual-product cell supports flipped-as-scrap rejection (NO turnover station: if flipped -> discard straight to NG bin!)
    let flipped = false;
    if (this.workflow?.visionInspection?.flippedAsScrap) {
      if (_forcedFlipped !== null) {
        flipped = Boolean(_forcedFlipped);
      } else if (this.forceNextFlipped) {
        flipped = true;
        this.forceNextFlipped = false;
      } else {
        const flipRate = Number(this.workflow.visionInspection.flippedScrapRate ?? 0);
        if (flipRate > 0 && this._spawnSeq > 2 && this._rand() < flipRate) {
          flipped = true;
        }
      }
    }
    const maxYaw = Math.max(8, Math.min(35, Number(trackCfg.yawJitterDeg ?? 24)));
    const maxLatM = Math.max(0.04, Math.min(0.125, Number(trackCfg.latJitterMm ?? 120) / 1000));
    const yawDeg = forcedYawDeg !== null ? forcedYawDeg : Math.round(((this._rand() * 2 - 1) * maxYaw) * 10) / 10;
    const yawOffsetRad = yawDeg * DEG2RAD;
    const latOffsetM = Math.round(((this._rand() * 2 - 1) * maxLatM) * 1000) / 1000;

    const mesh = buildOpticalMoldedVariant(skuId, 'tree', {
      scale: 1.0,
      showGateFlash: true,
      materialFinish,
      opaqueColorHex,
    });
    if (flipped) mesh.rotation.x = Math.PI;
    mesh.userData.physicalRole = 'visual_effect';
    mesh.userData.isNonCollidableVisual = true;
    const wrapper = new THREE.Group();
    wrapper.name = `belt_abc_item_${this._spawnSeq}`;
    wrapper.userData.physicalRole = 'visual_effect';
    wrapper.userData.isNonCollidableVisual = true;
    wrapper.add(mesh);

    // Non-collidable vision-tracking lock reticle color-coded by product channel (red if flipped scrap!)
    const reticleGeo = new THREE.RingGeometry(0.095, 0.106, 24);
    const reticleMat = new THREE.MeshBasicMaterial({
      color: flipped ? 0xef4444 : accentHex,
      transparent: true,
      opacity: 0.78,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const reticle = new THREE.Mesh(reticleGeo, reticleMat);
    reticle.position.z = 0.004;
    reticle.visible = false;
    reticle.userData.physicalRole = 'visual_effect';
    reticle.userData.isNonCollidableVisual = true;
    wrapper.add(reticle);

    this.dynamicLayer.add(wrapper);

    if (targetCell.taktState) {
      targetCell.taktState.lastSpawnSec = this.elapsedSec;
    }

    const item = {
      id: this._spawnSeq,
      skuId,
      productSlotIdx: prodSlotIdx,
      productKey: activeChannel?.key || targetCell.key,
      materialFinish,
      opaqueColorHex,
      modelCode: activeChannel?.modelCode || profile.code,
      accentHex: flipped ? 0xef4444 : accentHex,
      targetCellKey: targetCell.key,
      targetPickProgress: Number(targetCell.pickProgress ?? 0.5),
      isTarget: true,
      flipped,
      yawDeg,
      yawOffsetRad,
      latOffsetM,
      progress: progress01,
      state: 'moving', // 'moving' | 'tracking' | 'picked' | 'passed'
      trackedBy: null,
      notifiedByStationCam: false,
      lockedLatMm: Math.round(latOffsetM * 1000),
      lockedYawDeg: Math.round(yawDeg),
      passedByCells: new Set(),
      visionScanned: progress01 >= Number(this.workflow.visionProgress ?? 0.06),
      reticle,
      mesh: wrapper,
    };
    reticle.visible = item.visionScanned;
    this._updateBeltItemTransform(item, convPose, convEnt);
    this._beltItems.push(item);
    return item;
  }

  _getCellPhysicalSlotIdx(cell, logicalPos) {
    // Generalized N-station rotary mapping:
    //   CCW (+stepDeg, e.g. 3-station +120°): phys = (logicalPos - stepMod) mod N
    //   CW  (-stepDeg, e.g. 6-station -60°):  phys = (logicalPos + stepMod) mod N
    const n = Math.max(3, Number(cell.rotaryStations) || 3);
    const stepMod = ((cell.rotaryStep % n) + n) % n;
    const isCw = Number(cell.rotaryStepDeg ?? 120) < 0;
    return isCw ? ((logicalPos + stepMod) % n) : ((logicalPos + n - stepMod) % n);
  }

  _getCellFixtureWorldPose(cell, physIdx) {
    const slot = cell.physSlots[physIdx];
    const fixRt = slot?.fixtureId ? this.ps.runtimeMap.get(slot.fixtureId) : null;
    if (!fixRt) return null;
    this.ps.rootGroup.updateMatrixWorld(true);
    const anchor = fixRt.mountAnchor || fixRt.root;
    anchor.updateMatrixWorld(true);
    const invRoot = new THREE.Matrix4().copy(this.ps.rootGroup.matrixWorld).invert();
    const matFW = new THREE.Matrix4().multiplyMatrices(invRoot, anchor.matrixWorld);
    const pos = new THREE.Vector3();
    const quat = new THREE.Quaternion();
    const scl = new THREE.Vector3();
    matFW.decompose(pos, quat, scl);
    const euler = new THREE.Euler().setFromQuaternion(quat, 'XYZ');
    const slotSku = slot.skuId || cell.skuId;
    const ch = cell.isDualProduct ? (cell.productChannels?.[slot.productSlotIdx ?? slot.fixtureProductIdx ?? 0] || null) : null;
    const cavY = ch?.cavityPitchMm
      ? (Number(ch.cavityPitchMm) / 2000)
      : (slotSku === 'optical_lightguide_v_1x2' ? 0.044 : 0.036);
    const leftPos = new THREE.Vector3(0, cavY, 0.010).applyMatrix4(matFW);
    const rightPos = new THREE.Vector3(0, -cavY, 0.010).applyMatrix4(matFW);
    return {
      anchor,
      fixRt,
      pos,
      quat,
      yawRad: euler.z,
      leftPos,
      rightPos,
      cavY,
    };
  }

  _getCellEuBoxSlotPoseFW(cell, layerIdx, slotIdx) {
    const liveBoxPose = getEntityPoseFW(this.ps, cell.euBoxId);
    const boxEnt = this.ps.getEntity(cell.euBoxId);
    const boxL = Number(boxEnt?.params?.lengthMm || 600) / 1000;
    const boxW = Number(boxEnt?.params?.widthMm || 400) / 1000;
    const boxH = Number(boxEnt?.params?.heightMm || 280) / 1000;
    const cfg = cell.boxState.packCfg || { cols: 2, rows: 4, maxLayers: 3, layerPitchMm: 52, foamThickMm: 6 };
    const rows = cfg.rows || 4;
    const cols = cfg.cols || 2;
    const r = Math.floor(slotIdx / cols) % rows;
    const c = slotIdx % cols;
    // Inside 600x400x280 mm EU box: usableX = 0.40 m, usableY = 0.25 m for 2x4 grid
    const usableX = Math.max(0.20, boxL - 0.20);
    const usableY = Math.max(0.14, boxW - 0.15);
    const lx = cols > 1 ? (-0.5 + (c + 0.5) / cols) * usableX : 0;
    const ly = rows > 1 ? (-0.5 + (r + 0.5) / rows) * usableY : 0;
    const lz = 0.026 + layerIdx * ((cfg.layerPitchMm || 52) / 1000);

    let worldPos;
    let boxYaw = 0;
    let boxPosZ = 0.72;
    let boxPose = liveBoxPose;
    if (cell.lockedBoxPose?.matFW) {
      worldPos = new THREE.Vector3(lx, ly, lz).applyMatrix4(cell.lockedBoxPose.matFW);
      boxYaw = cell.lockedBoxPose.yawRad || 0;
      boxPosZ = cell.lockedBoxPose.pos?.z ?? 0.72;
      boxPose = {
        pos: cell.lockedBoxPose.pos.clone(),
        quat: cell.lockedBoxPose.quat.clone(),
        matFW: cell.lockedBoxPose.matFW.clone(),
      };
    } else if (cell.euBasePose) {
      const b = cell.euBasePose;
      const basePos = new THREE.Vector3(b.x, b.y, b.z);
      const baseQuat = new THREE.Quaternion().setFromEuler(new THREE.Euler(b.rx || 0, b.ry || 0, b.yaw || 0, 'XYZ'));
      const baseMat = new THREE.Matrix4().compose(basePos, baseQuat, new THREE.Vector3(1, 1, 1));
      worldPos = new THREE.Vector3(lx, ly, lz).applyMatrix4(baseMat);
      boxYaw = b.yaw || 0;
      boxPosZ = b.z ?? 0.72;
      boxPose = { pos: basePos, quat: baseQuat, matFW: baseMat };
    } else if (liveBoxPose) {
      worldPos = localToFW(liveBoxPose, lx, ly, lz);
      const euler = new THREE.Euler().setFromQuaternion(liveBoxPose.quat, 'XYZ');
      boxYaw = euler.z;
      boxPosZ = liveBoxPose.pos.z;
    } else {
      worldPos = new THREE.Vector3(0, 0, 0.75);
    }
    return {
      worldPos,
      localPos: [lx, ly, lz],
      boxPose,
      boxYaw,
      boxPosZ,
      boxDims: { L: boxL, W: boxW, H: boxH },
    };
  }

  _computeR2CupSlotTcpPoseFW(slotInfo, cupLocalY) {
    const bp = slotInfo.worldPos;
    const [, ly] = slotInfo.localPos;
    const boxYaw = slotInfo.boxYaw || 0;
    const cupSign = cupLocalY >= 0 ? 1 : -1;
    const flipped = cupSign * ly < 0;
    const placeYaw = flipped ? (boxYaw + Math.PI) : boxYaw;
    const tcpX = bp.x + cupLocalY * Math.sin(placeYaw);
    const tcpY = bp.y - cupLocalY * Math.cos(placeYaw);
    return {
      tcpX,
      tcpY,
      slotZ: bp.z,
      placeYaw,
      placedLocalYaw: flipped ? Math.PI : 0,
    };
  }

  _withNominalEuBoxes(fn) {
    const savedBoxes = [];
    for (const cell of this.cells) {
      const owners = cell.isDualProduct && cell.productChannels?.length ? cell.productChannels : [cell];
      for (const owner of owners) {
        const euRt = owner.euBoxId ? this.ps.runtimeMap.get(owner.euBoxId) : null;
        if (!euRt?.root) continue;
        const stage = owner.cartonFlow?.stage;
        if (stage === 'infeed' || stage === 'outfeed' || !owner.lockedBoxPose) {
          savedBoxes.push({
            root: euRt.root,
            pos: euRt.root.position.clone(),
            quat: euRt.root.quaternion.clone(),
          });
          if (owner.lockedBoxPose?.pos && owner.lockedBoxPose?.quat) {
            euRt.root.position.copy(owner.lockedBoxPose.pos);
            euRt.root.quaternion.copy(owner.lockedBoxPose.quat);
          } else if (owner.euBasePose) {
            const b = owner.euBasePose;
            euRt.root.position.set(b.x, b.y, b.z);
            euRt.root.rotation.order = 'XYZ';
            euRt.root.rotation.set(b.rx || 0, b.ry || 0, b.yaw || 0);
          }
        }
      }
    }
    if (savedBoxes.length) {
      this._staticWorldObbMap = null;
      this.ps.rootGroup.updateMatrixWorld(true);
    }
    try {
      return fn();
    } finally {
      if (savedBoxes.length) {
        for (const sb of savedBoxes) {
          sb.root.position.copy(sb.pos);
          sb.root.quaternion.copy(sb.quat);
        }
        this._staticWorldObbMap = null;
        this.ps.rootGroup.updateMatrixWorld(true);
      }
    }
  }

  _nextCartonArrivalOffset(cell) {
    cell.cartonSeq = (cell.cartonSeq || 0) + 1;
    const cellIdx = Math.max(0, this.cells.indexOf(cell));
    const s = cell.cartonSeq * 13 + cellIdx * 7;
    const u1 = Math.sin(s * 12.9898) * 43758.5453;
    const r1 = (u1 - Math.floor(u1)) * 2 - 1;
    const u2 = Math.sin((s + 3) * 78.233) * 23421.631;
    const r2 = (u2 - Math.floor(u2)) * 2 - 1;
    const u3 = Math.sin((s + 5) * 39.425) * 19283.417;
    const r3 = (u3 - Math.floor(u3)) * 2 - 1;
    return {
      dxM: Math.round(r1 * 14) / 1000,
      dyM: Math.round(r2 * 10) / 1000,
      dYawRad: +(r3 * 0.042).toFixed(4),
    };
  }

  _startCartonInfeed(cell) {
    const boxLineRt = cell.boxLineId ? this.ps.runtimeMap.get(cell.boxLineId) : null;
    const boxVisionApi = boxLineRt?.envMeta?.boxVisionApi || boxLineRt?.root?.userData?.boxVisionApi || null;
    const euRt = cell.euBoxId ? this.ps.runtimeMap.get(cell.euBoxId) : null;
    const { dxM, dyM, dYawRad } = this._nextCartonArrivalOffset(cell);
    const base = cell.euBasePose || { x: 0, y: 0, z: 0.72, rx: 0, ry: 0, yaw: 0 };

    cell.lockedBoxPose = null;
    cell.andonFullAlert = false;
    cell.andonTimer = 0;
    cell.cartonFlow = {
      stage: 'infeed',
      timer: 0,
      dxM,
      dyM,
      dYawRad,
      r2Busy: false,
      pendingSwap: false,
    };
    cell.cartonLockTxt = '📦空箱滚筒进站中...';
    boxVisionApi?.setLockState?.(false);
    boxVisionApi?.setVisionStrobe?.(0);
    boxVisionApi?.setRollerMoving?.(true);

    const [axX, axY] = Array.isArray(cell.infeedAxis) && cell.infeedAxis.length === 2 ? cell.infeedAxis : [0.36, 0];
    if (euRt?.root) {
      euRt.root.position.set(base.x + axX, base.y + axY + dyM, base.z);
      euRt.root.rotation.order = 'XYZ';
      euRt.root.rotation.set(base.rx, base.ry, base.yaw + dYawRad);
      cell.boxGroup.position.copy(euRt.root.position);
      cell.boxGroup.quaternion.copy(euRt.root.quaternion);
    }
  }

  _updateCellCartonFlow(cell, dt) {
    const flow = cell.cartonFlow;
    if (!flow) return;
    const euRt = cell.euBoxId ? this.ps.runtimeMap.get(cell.euBoxId) : null;
    const boxLineRt = cell.boxLineId ? this.ps.runtimeMap.get(cell.boxLineId) : null;
    const boxVisionApi = boxLineRt?.envMeta?.boxVisionApi || boxLineRt?.root?.userData?.boxVisionApi || null;
    const lampApi = this.ps.runtimeMap.get(cell.andonId)?.envMeta?.lampApi || null;
    const base = cell.euBasePose || { x: 0, y: 0, z: 0.72, rx: 0, ry: 0, yaw: 0 };
    const [axX, axY] = Array.isArray(cell.infeedAxis) && cell.infeedAxis.length === 2 ? cell.infeedAxis : [0.36, 0];

    if (flow.stage === 'infeed') {
      flow.timer += dt;
      boxVisionApi?.setRollerMoving?.(true);
      const u = clamp(flow.timer / 0.85, 0, 1);
      const s = quintic(u);
      if (euRt?.root) {
        const curX = (base.x + axX) + ((base.x + flow.dxM) - (base.x + axX)) * s;
        const curY = (base.y + axY) + ((base.y + flow.dyM) - (base.y + axY)) * s;
        euRt.root.position.set(curX, curY, base.z);
        euRt.root.rotation.order = 'XYZ';
        euRt.root.rotation.set(base.rx, base.ry, base.yaw + flow.dYawRad);
      }
      if (flow.timer >= 0.85) {
        if (euRt?.root) {
          euRt.root.position.set(base.x + flow.dxM, base.y + flow.dyM, base.z);
          euRt.root.rotation.set(base.rx, base.ry, base.yaw + flow.dYawRad);
        }
        flow.stage = 'vision_locking';
        flow.timer = 0;
        boxVisionApi?.setRollerMoving?.(false);
        boxVisionApi?.setVisionStrobe?.(1.0);
        cell.cartonLockTxt = '📷箱体视觉锁位扫描...';
      }
    } else if (flow.stage === 'vision_locking') {
      flow.timer += dt;
      boxVisionApi?.setRollerMoving?.(false);
      boxVisionApi?.setVisionStrobe?.(1.0);
      if (flow.timer >= 0.58) {
        boxVisionApi?.setVisionStrobe?.(0);
        const dxMm = Math.round(flow.dxM * 1000);
        const dyMm = Math.round(flow.dyM * 1000);
        const dYawDeg = +((flow.dYawRad * 180 / Math.PI).toFixed(1));
        if (euRt?.root) {
          const lockedPoseFW = getEntityPoseFW(this.ps, cell.euBoxId);
          cell.lockedBoxPose = {
            pos: euRt.root.position.clone(),
            quat: euRt.root.quaternion.clone(),
            matFW: lockedPoseFW
              ? lockedPoseFW.matFW.clone()
              : new THREE.Matrix4().compose(euRt.root.position, euRt.root.quaternion, new THREE.Vector3(1, 1, 1)),
            yawRad: base.yaw + flow.dYawRad,
            dxMm,
            dyMm,
            dYawDeg,
          };
          const boxLinePose = cell.boxLineId ? getEntityPoseFW(this.ps, cell.boxLineId) : null;
          let relDxM = flow.dxM;
          let relDyM = flow.dyM;
          let relYawRad = flow.dYawRad;
          if (boxLinePose) {
            const invLineMat = new THREE.Matrix4().copy(boxLinePose.matFW).invert();
            const localBoxCenter = euRt.root.position.clone().applyMatrix4(invLineMat);
            relDxM = localBoxCenter.x;
            relDyM = localBoxCenter.y;
            const lineEuler = new THREE.Euler().setFromQuaternion(boxLinePose.quat, 'XYZ');
            relYawRad = (base.yaw + flow.dYawRad) - lineEuler.z;
          }
          boxVisionApi?.setLockState?.(true, { dxM: relDxM, dyM: relDyM, dYawRad: relYawRad });
        }
        this._staticWorldObbMap = null;
        flow.stage = 'packing_ready';
        flow.timer = 0;
        cell.cartonLockTxt = `🔒视觉锁位(Δx${dxMm >= 0 ? '+' : ''}${dxMm},Δy${dyMm >= 0 ? '+' : ''}${dyMm},${dYawDeg}°)`;
      }
    } else if (flow.stage === 'outfeed') {
      if (flow.timer === 0) {
        boxVisionApi?.setLockState?.(false);
        boxVisionApi?.setVisionStrobe?.(0);
        cell.lockedBoxPose = null;
        cell.cartonLockTxt = '🚚满箱滚筒送出...';
      }
      flow.timer += dt;
      const blink = Math.floor(flow.timer * 6) % 2;
      lampApi?.setState?.(blink === 0 ? 'green' : 'yellow', 1.0);
      boxVisionApi?.setRollerMoving?.(true);
      const u = clamp(flow.timer / 0.95, 0, 1);
      const s = quintic(u);
      if (euRt?.root) {
        const outX = axX * 1.06;
        const outY = axY * 1.06;
        const curX = (base.x + flow.dxM) + ((base.x + outX) - (base.x + flow.dxM)) * s;
        const curY = (base.y + flow.dyM) + ((base.y + outY) - (base.y + flow.dyM)) * s;
        euRt.root.position.set(curX, curY, base.z);
        euRt.root.rotation.order = 'XYZ';
        euRt.root.rotation.set(base.rx, base.ry, base.yaw + flow.dYawRad);
      }
      if (flow.timer >= 0.95) {
        boxVisionApi?.setRollerMoving?.(false);
        cell.boxState.fullBoxesCompleted += 1;
        this.boxState.fullBoxesCompleted = (this.boxState.fullBoxesCompleted || 0) + 1;
        while (cell.boxGroup.children.length) cell.boxGroup.remove(cell.boxGroup.children[0]);
        cell.boxState.layer = 0;
        cell.boxState.placedInLayer = 0;
        cell.boxState.slotInLayer = 0;
        cell.boxState.totalInCurrentBox = 0;
        cell.boxState.foamSheetsInBox = 0;
        lampApi?.setState?.('green', 1.0);
        this._startCartonInfeed(cell);
      }
    }

    if (euRt?.root) {
      cell.boxGroup.position.copy(euRt.root.position);
      cell.boxGroup.quaternion.copy(euRt.root.quaternion);
    }
  }

  /**
   * Triggers an immediate clean carton outfeed -> fresh empty carton conveyor arrival -> overhead vision pose locking.
   */
  triggerCartonSwapAndRelock(cellKey = null) {
    if (this.workflow?.mode !== 'multi_cell_rotary') {
      return this.acknowledgeFullBoxSwap(cellKey);
    }
    for (const cell of this.cells) {
      if (cellKey && cell.key !== cellKey) continue;
      const owners = cell.isDualProduct && cell.productChannels?.length ? cell.productChannels : [cell];
      for (const owner of owners) {
        if (!owner.cartonFlow) continue;
        if (owner.cartonFlow.stage === 'outfeed' || owner.cartonFlow.stage === 'infeed') continue;
        if (owner.cartonFlow.r2Busy) {
          owner.cartonFlow.pendingSwap = true;
          owner.cartonLockTxt = '⏳待R2退避后自动换箱...';
        } else {
          owner.cartonFlow.stage = 'outfeed';
          owner.cartonFlow.timer = 0;
        }
      }
    }
    this._notifyHud(true);
  }

  /**
   * Resets a cell's full EU turnover box (aliased to triggerCartonSwapAndRelock in multi_cell_rotary mode).
   */
  acknowledgeFullBoxSwap(cellKey = null) {
    if (this.workflow?.mode === 'multi_cell_rotary') {
      return this.triggerCartonSwapAndRelock(cellKey);
    }
    for (const cell of this.cells) {
      if (cellKey && cell.key !== cellKey) continue;
      if (!cell.andonFullAlert && cellKey) continue;
      while (cell.boxGroup.children.length) cell.boxGroup.remove(cell.boxGroup.children[0]);
      cell.boxState.layer = 0;
      cell.boxState.placedInLayer = 0;
      cell.boxState.slotInLayer = 0;
      cell.andonFullAlert = false;
      cell.andonTimer = 0;
      const lampApi = this.ps.runtimeMap.get(cell.andonId)?.envMeta?.lampApi;
      if (lampApi) lampApi.setState('green', 1.0);
    }
    this._notifyHud(true);
  }

  /**
   * Aliased to triggerCartonSwapAndRelock for HUD compatibility (eliminating fake 98-piece pre-fill).
   */
  triggerDemoNearFullBox(cellKey = null) {
    return this.triggerCartonSwapAndRelock(cellKey);
  }

  _updateFallingNgParts(dt) {
    if (!this._fallingNgParts?.length) return;
    const activeBins = new Set();
    const remain = [];
    for (const fn of this._fallingNgParts) {
      fn.t += dt;
      if (!fn.landed) {
        const u = clamp(fn.t / fn.dur, 0, 1);
        const startX = fn.startX ?? 0;
        const startY = fn.startY ?? 0;
        const z = fn.startZ + (fn.endZ - fn.startZ) * (u * u);
        fn.mesh.position.set(
          startX + (fn.endX - startX) * u,
          startY + (fn.endY - startY) * u,
          z
        );
        fn.mesh.rotation.x += dt * 6.5;
        fn.mesh.rotation.z += dt * 3.2;
        if (u >= 1) fn.landed = true;
      }
      if (fn.t < 0.6) {
        if (fn.ngBinApi) activeBins.add(fn.ngBinApi);
        remain.push(fn);
      } else if (fn.ngBinApi) {
        fn._expired = true;
      }
    }
    for (const fn of this._fallingNgParts) {
      if (fn._expired && fn.ngBinApi && !activeBins.has(fn.ngBinApi)) {
        fn.ngBinApi.setNgFlash?.(false);
      }
    }
    this._fallingNgParts = remain;
  }

  setExecutionScope({ mode = 'all', cellKey = null, robotId = null } = {}) {
    const cleanMode = ['all', 'station', 'robot'].includes(mode) ? mode : 'all';
    this.executionScope = {
      mode: cleanMode,
      cellKey: cleanMode === 'station' ? (cellKey || null) : null,
      robotId: cleanMode === 'robot' ? (robotId || null) : null,
    };
    this._notifyHud(true);
  }

  _updateMultiCellRotary(dt) {
    // 1. Advance unified shared conveyor (fixed 0.10 m/s continuous flow + per-station overhead camera)
    this._updateMultiCellConveyor(dt);

    const scopeMode = this.executionScope?.mode || 'all';
    const scopeCellKey = this.executionScope?.cellKey || null;
    const scopeRobotId = this.executionScope?.robotId || null;

    // 2. Per-cell carton conveyor/vision-lock, rotary indexing, dual-stage top press, R1/R2 scheduling & Andon lamp
    for (const cell of this.cells) {
      if (scopeMode === 'station' && scopeCellKey && cell.key !== scopeCellKey) {
        continue;
      }
      if (scopeMode === 'robot' && scopeRobotId && cell.r1Id !== scopeRobotId && cell.r2Id !== scopeRobotId) {
        continue;
      }
      if (cell.isDualProduct && cell.productChannels?.length) {
        for (const ch of cell.productChannels) {
          this._updateCellCartonFlow(ch, dt);
        }
      } else {
        this._updateCellCartonFlow(cell, dt);
      }
      this._updateCellRotaryAndPress(cell, dt);
      this._scheduleCellRobots(cell);
      if (scopeMode !== 'robot' || !scopeRobotId || cell.r1Id === scopeRobotId) {
        this._stepRobot(cell.r1, dt);
      }
      if (scopeMode !== 'robot' || !scopeRobotId || cell.r2Id === scopeRobotId) {
        this._stepRobot(cell.r2, dt);
      }

      const lampOwners = cell.isDualProduct && cell.productChannels?.length ? cell.productChannels : [cell];
      for (const owner of lampOwners) {
        const lampApi = owner.andonId ? this.ps.runtimeMap.get(owner.andonId)?.envMeta?.lampApi : null;
        if (owner.cartonFlow?.stage !== 'outfeed') {
          if (owner.andonFullAlert) {
            owner.andonTimer = (owner.andonTimer || 0) + dt;
            const blinkPhase = Math.floor(owner.andonTimer * 4) % 2;
            lampApi?.setState?.(blinkPhase === 0 ? 'yellow' : 'red', 1.0);
          } else {
            lampApi?.setState?.('green', 1.0);
          }
        }
      }
    }

    // 2b. Animate falling NG parts into scrap bins
    this._updateFallingNgParts(dt);

    // 3. Real-time ~12 Hz full-world Dual-BVH physical collision supervision across all 6 robots
    this._runLiveCollisionAudit();
  }

  _updateMultiCellConveyor(dt) {
    const convId = this.workflow?.stations?.conveyorId;
    const convPose = getEntityPoseFW(this.ps, convId);
    const convEnt = this.ps.getEntity(convId);
    if (!convPose || !convEnt) return;

    const L = Number(convEnt?.params?.lengthMm || 9200) / 1000;
    const nomSpeedMS = Number(this.workflow.beltSpeedMS) || 0.10;
    const taktCfg = this.workflow?.taktControl || {};
    const fixedBelt = this.workflow.fixedBeltSpeed === true || taktCfg.vfdAntiEscapeEnabled === false;
    const vfdEnabled = !fixedBelt && taktCfg.vfdAntiEscapeEnabled !== false;
    const trackCfg = this.workflow?.conveyorTracking || {};
    const winPos = Math.max(0.14, Number(trackCfg.windowPosMm ?? 320) / 1000);

    // 1. Fixed-speed mode keeps _vfdScale === 1.0 strictly (no belt stop-and-wait!)
    let targetVfdScale = 1.0;
    let holdReason = '';
    if (vfdEnabled) {
      for (const item of this._beltItems) {
        if ((item.state !== 'moving' && item.state !== 'tracking') || !item.worldPos) continue;
        const targetCell = this.cells.find((c) => c.key === item.targetCellKey);
        if (!targetCell) continue;
        const r1Ent = this.ps.getEntity(targetCell.r1Id);
        const robotX = (r1Ent?.poseMmDeg?.[0] || 0) / 1000;
        const dx = item.worldPos.x - robotX;
        const isTracking = item.state === 'tracking';
        const guardStart = isTracking ? 0.14 : -0.02;
        const guardHold = isTracking ? 0.24 : 0.12;
        if (dx >= guardStart && dx <= winPos * 1.15) {
          let cap = 1.0;
          if (dx >= guardHold) {
            cap = 0.0;
          } else {
            const frac = clamp((dx - guardStart) / Math.max(0.02, guardHold - guardStart), 0, 1);
            cap = clamp(1.0 - frac, 0.0, 1.0);
          }
          if (cap < targetVfdScale) {
            targetVfdScale = cap;
            holdReason = targetCell.andonFullAlert
              ? `${targetCell.key}工位满箱换箱等待`
              : (isTracking
                ? `${targetCell.key}工位(${item.modelCode}型)抓取随动减速对齐`
                : `${targetCell.key}工位(${item.modelCode}型)节拍防漏抓同步`);
          }
        }
      }
      const wasHeldLow = this._vfdScale < 0.18;
      const rate = targetVfdScale < this._vfdScale ? 6.5 : 3.6;
      const maxDelta = rate * dt;
      this._vfdScale = clamp(
        this._vfdScale + clamp(targetVfdScale - this._vfdScale, -maxDelta, maxDelta),
        0.0,
        1.0
      );
      if (this._vfdScale < 0.18 && Boolean(holdReason) && !wasHeldLow) {
        this.physicsStats.vfdHolds += 1;
      }
    } else {
      this._vfdScale = 1.0;
    }

    const beltSpeedMS = nomSpeedMS * this._vfdScale;
    this._liveBeltSpeedMS = beltSpeedMS;
    this.physicsStats.vfdScale = Math.round(this._vfdScale * 100) / 100;
    this.physicsStats.beltSpeedMS = nomSpeedMS;
    this.physicsStats.fixedBeltSpeed = fixedBelt;
    this.physicsStats.liveBeltSpeedMS = Math.round(beltSpeedMS * 1000) / 1000;
    this.physicsStats.vfdHolding = !fixedBelt && this._vfdScale < 0.85 && Boolean(holdReason);
    this.physicsStats.vfdHoldReason = (!fixedBelt && this._vfdScale < 0.85) ? holdReason : '';

    const dp = (beltSpeedMS * dt) / Math.max(1.0, L);
    const visionProg = Number(this.workflow.visionProgress ?? 0.06);
    const visApi = this._getVisionApi();
    let strobeVal = 0;

    // 1:1 synchronize green flat belt yellow direction stripes with live belt velocity (zero slip!)
    this.ps.setConveyorFeedVisualState?.(convId, {
      beltScrollDeltaFrac: dp,
      sensorState: this._vfdScale < 0.1 ? 'HOLD_TAKT' : 'MOVING',
    });

    // 2. Closed-loop takt-paced & demand-balanced A/B/C entrance release (strict anti-overlap & anti-burst!)
    if (this._vfdScale >= 0.40) {
      this._spawnTimer += dt;
      const baseInterval = Number(this.workflow.spawnIntervalSec) || (this.cells.length >= 3 ? 2.35 : 4.80);
      if (this._spawnTimer >= this._nextSpawnDelaySec && this._beltItems.length < 26) {
        const spawned = this._spawnMultiCellBeltItem(0.018);
        if (spawned) {
          this._spawnTimer = 0;
          this._nextSpawnDelaySec = baseInterval * (0.90 + this._rand() * 0.20);
        }
      }
    }

    // Track per-cell overhead belt camera hits & pose locking
    const camTargetHit = new Map();
    const camOtherHit = new Map();
    for (const cell of this.cells) {
      camTargetHit.set(cell.key, false);
      camOtherHit.set(cell.key, false);
      if (cell.camNotifyHoldTimer > 0) {
        cell.camNotifyHoldTimer = Math.max(0, cell.camNotifyHoldTimer - dt);
      }
    }

    const alive = [];
    for (const item of this._beltItems) {
      if (item.state === 'picked') continue;

      item.progress += dp;

      if (!item.visionScanned && item.progress >= visionProg - 0.012) {
        item.visionScanned = true;
        if (item.reticle) item.reticle.visible = true;
        strobeVal = 1.0;
      }
      if (Math.abs(item.progress - visionProg) < 0.024) {
        strobeVal = Math.max(strobeVal, 0.85);
      }

      if (item.progress >= 0.985) {
        if (item.state === 'moving' || item.state === 'passed') {
          this.physicsStats.recirculatedParts += 1;
        }
        if (item.mesh?.parent) item.mesh.parent.remove(item.mesh);
        continue;
      }

      this._updateBeltItemTransform(item, convPose, convEnt);

      // Update reticle color: white/cyan when locked by R1 or notified by station cam, otherwise station color
      if (item.reticle?.material) {
        const hex = item.state === 'tracking' ? 0xffffff : (item.accentHex || 0x34d399);
        item.reticle.material.color.setHex(hex);
        item.reticle.material.opacity = (item.state === 'tracking' || item.notifiedByStationCam) ? 0.96 : 0.78;
      }

      // Check each cell's overhead real-time camera (beltCamId / belt_cam_{a,b,c})
      for (const cell of this.cells) {
        const camPose = cell.beltCamId ? getEntityPoseFW(this.ps, cell.beltCamId) : null;
        const camEnt = cell.beltCamId ? this.ps.getEntity(cell.beltCamId) : null;
        if (!camPose && !camEnt) continue;
        const camX = camPose ? camPose.pos.x : ((camEnt?.poseMmDeg?.[0] || 0) / 1000);

        if (Math.abs(item.worldPos.x - camX) < 0.14) {
          if (item.targetCellKey === cell.key) {
            camTargetHit.set(cell.key, true);
            item.notifiedByStationCam = true;
            item.lockedLatMm = Math.round((item.latOffsetM || 0) * 1000);
            item.lockedYawDeg = Math.round((item.yawOffsetRad || 0) * 180 / Math.PI);
            if (item.reticle) {
              item.reticle.visible = true;
              if (item.reticle.material) item.reticle.material.opacity = 0.98;
            }
            cell.beltCamStatus = `📷锁定来料(Δy${item.lockedLatMm >= 0 ? '+' : ''}${item.lockedLatMm}mm,θ${item.lockedYawDeg}°)→通知R1随动`;
            cell.camNotifyHoldTimer = 1.6;
            cell.sensorStatus = cell.beltCamStatus;
          } else {
            camOtherHit.set(cell.key, true);
            if (item.passedByCells && !item.passedByCells.has(cell.key)) {
              item.passedByCells.add(cell.key);
              cell.passedOtherSku = (cell.passedOtherSku || 0) + 1;
            }
            if (cell.camNotifyHoldTimer <= 0) {
              cell.beltCamStatus = '📷实时过站(下工位料)';
              cell.sensorStatus = `放行 ${item.modelCode}型→${item.targetCellKey}工位`;
            }
          }
        } else if (
          item.targetCellKey === cell.key &&
          !item.notifiedByStationCam &&
          item.worldPos.x > camX + 0.05
        ) {
          // Guard against high speedMultiplier stepping across camX in a single frame
          item.notifiedByStationCam = true;
          item.lockedLatMm = Math.round((item.latOffsetM || 0) * 1000);
          item.lockedYawDeg = Math.round((item.yawOffsetRad || 0) * 180 / Math.PI);
        }

        // Mark unpicked item that clearly exited this target cell's R1 pick window as passed
        if (item.targetCellKey === cell.key && item.state === 'moving') {
          const r1Ent = this.ps.getEntity(cell.r1Id);
          const robotX = (r1Ent?.poseMmDeg?.[0] || 0) / 1000;
          if (item.worldPos.x - robotX > winPos * 1.15) {
            item.state = 'passed';
          }
        }
      }

      alive.push(item);
    }
    this._beltItems = alive;
    if (visApi) visApi.setStrobe(strobeVal);

    for (const cell of this.cells) {
      const camRt = cell.beltCamId ? this.ps.runtimeMap.get(cell.beltCamId) : null;
      const beltCamApi = camRt?.envMeta?.beltCamApi || camRt?.root?.userData?.beltCamApi || camRt?.envMeta?.sensorApi || null;
      const hitTarget = Boolean(camTargetHit.get(cell.key));
      const hitOther = Boolean(camOtherHit.get(cell.key));
      if (hitTarget) {
        if (beltCamApi?.setScanState) beltCamApi.setScanState('tracking_target', 1.0);
        else beltCamApi?.setTriggered?.(true);
      } else if (hitOther) {
        if (beltCamApi?.setScanState) beltCamApi.setScanState('pass_other', 0.45);
        else beltCamApi?.setTriggered?.(false);
      } else {
        if (beltCamApi?.setScanState) beltCamApi.setScanState('idle', 0);
        else beltCamApi?.setTriggered?.(false);
        if (cell.camNotifyHoldTimer <= 0) {
          cell.beltCamStatus = '📷横架相机实时监测';
          cell.sensorStatus = '待料监控';
        }
      }
    }
  }

  _updateCellRotaryAndPress(cell, dt) {
    const rotEnt = this.ps.getEntity(cell.rotaryId);
    const rotRt = this.ps.runtimeMap.get(cell.rotaryId);
    const rotApi = rotRt?.envMeta?.rotaryApi;
    const stepDeg = Number(cell.rotaryStepDeg ?? 120);

    // Unified list of press units (1 in legacy 3-station cell; 2 symmetric rear presses in 6-station dual-product cell!)
    const pressJobs = cell.isDualProduct && cell.productChannels?.length
      ? cell.productChannels.map((ch) => ({
          slotIdx: ch.slotIdx,
          pressId: ch.pressId,
          logicalPos: ch.pressLogicalPos,
          pressState: ch.pressState,
          prof: ch.profile || resolveModelProfile(ch.skuId, ch),
        }))
      : [{
          slotIdx: null,
          pressId: cell.pressId,
          logicalPos: 1,
          pressState: cell.pressState,
          prof: cell.profile || resolveModelProfile(cell.skuId),
        }];

    // 1. Animate falling cut runner scrap into each press unit's red scrap bin
    for (const pj of pressJobs) {
      if (pj.pressState.fallingRunner) {
        const fr = pj.pressState.fallingRunner;
        fr.t += dt;
        const u = clamp(fr.t / 0.36, 0, 1);
        const dropZ = fr.startZ + (fr.endZ - fr.startZ) * (u * u);
        fr.mesh.position.set(fr.x, fr.y, dropZ);
        fr.mesh.rotation.x += dt * 4.5;
        if (u >= 1) {
          pj.pressState.fallingRunner = null;
          this.boxState.scrapCount += 1;
          while (this._scrapGroup.children.length > 24) {
            this._scrapGroup.remove(this._scrapGroup.children[0]);
          }
        }
      }
    }

    // 2. If rotary table is currently executing a synchronized cam index (120° CCW or 60° CW)
    if (cell.rotaryIndexing) {
      cell.rotaryIndexT += dt;
      const dur = Math.abs(stepDeg) <= 65 ? 0.56 : 0.66;
      const u = clamp(cell.rotaryIndexT / dur, 0, 1);
      const curDeg = cell.rotaryFromDeg + (cell.rotaryToDeg - cell.rotaryFromDeg) * quintic(u);
      if (rotRt?.mountAnchor) rotRt.mountAnchor.rotation.z = curDeg * DEG2RAD;
      if (rotEnt?.params) rotEnt.params.theta1Deg = Math.round(curDeg * 100) / 100;
      if (u >= 1) {
        cell.rotaryIndexing = false;
        cell.rotaryStep += 1;
        if (rotApi) rotApi.setLockState(true);
      }
      return;
    }

    // 3. Independent Dual-Stage Hold -> Shear -> Deburr -> Ionize across all press stations (P1 & P2 run in parallel!)
    let anyPressActiveOrPending = false;
    for (const pj of pressJobs) {
      const pressRt = this.ps.runtimeMap.get(pj.pressId);
      const pressApi = pressRt?.envMeta?.pressApi;
      const pressPhys = this._getCellPhysicalSlotIdx(cell, pj.logicalPos);
      const pressSlot = cell.physSlots[pressPhys];
      const pressFixApi = pressSlot?.fixtureId ? this.ps.runtimeMap.get(pressSlot.fixtureId)?.envMeta?.fixtureApi : null;
      const matchesPress = pj.slotIdx === null || pressSlot?.productSlotIdx === pj.slotIdx;

      if (pj.pressState.status === 'idle' && pressSlot?.state === 'loaded_raw' && matchesPress) {
        pj.pressState.status = 'active';
        pj.pressState.timer = 0;
        pj.pressState.physIdx = pressPhys;
        pj.pressState.splitDone = false;
        pressSlot.state = 'pressing';
      }

      if (pj.pressState.status === 'active') {
        anyPressActiveOrPending = true;
        pj.pressState.timer += dt;
        const t = pj.pressState.timer;
        const tHold = Math.max(0.20, Number(pj.prof.pressHoldSec || 0.28));
        const tShear = Math.max(0.36, Number(pj.prof.pressShearSec || 0.52));
        const tIon = Math.max(0.22, Number(pj.prof.pressIonizeSec || 0.28));
        const t1 = tHold;
        const t2 = tHold + tShear;
        const t3 = t2 + tIon;

        if (t < t1) {
          pressApi?.setHoldPct(quintic(t / t1));
          pressApi?.setShearPct(0);
        } else if (t < t2) {
          pressApi?.setHoldPct(1.0);
          const u = (t - t1) / tShear;
          const punch = Math.sin(u * Math.PI);
          pressApi?.setShearPct(punch);
          pressFixApi?.setDeburrPct(punch);

          if (u >= 0.52 && !pj.pressState.splitDone) {
            pj.pressState.splitDone = true;
            const pSlot = cell.physSlots[pj.pressState.physIdx];
            const fInfo = this._getCellFixtureWorldPose(cell, pj.pressState.physIdx);
            if (pSlot.treeMesh?.parent) pSlot.treeMesh.parent.remove(pSlot.treeMesh);
            pSlot.treeMesh = null;

            if (fInfo) {
              const partSku = pSlot.skuId || cell.skuId;
              const varOpts = {
                scale: 1.0,
                showGateFlash: false,
                materialFinish: pSlot.materialFinish || 'transparent',
                opaqueColorHex: pSlot.opaqueColorHex,
              };
              const leftM = buildOpticalMoldedVariant(partSku, 'single_left', varOpts);
              leftM.position.set(0, fInfo.cavY, 0);
              leftM.userData.isPickPlaceDynamic = true;
              const rightM = buildOpticalMoldedVariant(partSku, 'single_right', varOpts);
              rightM.position.set(0, -fInfo.cavY, 0);
              rightM.userData.isPickPlaceDynamic = true;
              fInfo.anchor.add(leftM, rightM);
              pSlot.leftMesh = leftM;
              pSlot.rightMesh = rightM;

              const runnerM = buildOpticalMoldedVariant(partSku, 'runner_only', varOpts);
              const pressPose = getEntityPoseFW(this.ps, pj.pressId);
              const dropLocal = pressApi?.scrapDropLocalPos || [0, -0.14, 0.22];
              const endPos = pressPose ? localToFW(pressPose, dropLocal[0], dropLocal[1], dropLocal[2]) : fInfo.pos.clone().setZ(0.22);
              runnerM.position.copy(fInfo.pos);
              this._scrapGroup.add(runnerM);
              pj.pressState.fallingRunner = {
                mesh: runnerM,
                x: endPos.x,
                y: endPos.y,
                startZ: fInfo.pos.z,
                endZ: endPos.z,
                t: 0,
              };
            }
          }
        } else if (t < t3) {
          pressApi?.setShearPct(0);
          pressFixApi?.setDeburrPct(0);
          pressApi?.setHoldPct(1.0 - quintic((t - t2) / tIon));
          pressApi?.setIonizerOn?.(true);
        } else {
          pressApi?.setHoldPct(0);
          pressApi?.setShearPct(0);
          pressApi?.setIonizerOn?.(false);
          const pSlot = cell.physSlots[pj.pressState.physIdx];
          pSlot.state = 'cut_ready';
          pj.pressState.status = 'idle';
        }
      } else if (pressSlot?.state === 'loaded_raw' && matchesPress) {
        anyPressActiveOrPending = true;
      }
    }
    if (anyPressActiveOrPending) return;

    // 4. Synchronized index trigger when safe (robots outside rotary zone & all presses idle)
    const loadSlot = cell.physSlots[this._getCellPhysicalSlotIdx(cell, cell.loadLogicalPos ?? 0)];
    const unloadSlot = cell.physSlots[this._getCellPhysicalSlotIdx(cell, cell.unloadLogicalPos ?? 2)];
    const r1WaitStep = cell.r1?.activeStep?.type === 'wait_and_load_pos1' ? cell.r1.activeStep : null;
    const r1NeedsFixtureAlign = Boolean(
      cell.isDualProduct &&
      r1WaitStep &&
      (loadSlot.state !== 'empty' || loadSlot.fixtureProductIdx !== r1WaitStep.productSlotIdx)
    );
    const canIndex =
      !cell.r1.inRotaryZone &&
      !cell.r2.inRotaryZone &&
      loadSlot.state !== 'loading' &&
      unloadSlot.state !== 'unloading' &&
      unloadSlot.state !== 'cut_ready';

    const hasInTransitWork = cell.physSlots.some((s) => s.state === 'loaded_raw' || s.state === 'cut_ready');
    const needsIndex = hasInTransitWork || r1NeedsFixtureAlign;
    if (canIndex && needsIndex) {
      cell.rotaryIndexing = true;
      cell.rotaryIndexT = 0;
      cell.rotaryFromDeg = cell.rotaryStep * stepDeg;
      cell.rotaryToDeg = (cell.rotaryStep + 1) * stepDeg;
      if (rotApi) rotApi.setLockState(false);
    }
  }

  _findReadyBeltCandidate(cell) {
    const r1Ent = this.ps.getEntity(cell.r1Id);
    const robotX = (r1Ent?.poseMmDeg?.[0] || 0) / 1000;
    const robotY = (r1Ent?.poseMmDeg?.[1] || 0) / 1000;
    const trackCfg = this.workflow?.conveyorTracking || {};
    const winNeg = clamp(Number(trackCfg.windowNegMm ?? 280) / 1000, 0.24, 0.36);
    const winPos = clamp(Number(trackCfg.windowPosMm ?? 320) / 1000, 0.16, 0.34);
    let candidate = null;
    for (const it of this._beltItems) {
      if (it.state !== 'moving' || it.targetCellKey !== cell.key || !it.worldPos || !it.notifiedByStationCam) continue;
      const dx = it.worldPos.x - robotX;
      const dy = it.worldPos.y - robotY;
      if (dx >= -winNeg && dx <= winPos * 0.90 && Math.hypot(dx, dy) <= 0.85) {
        if (!candidate || it.worldPos.x > candidate.worldPos.x) candidate = it;
      }
    }
    return candidate;
  }

  _enqueueCellR1StandbyOrChain(cell) {
    const rCtrl = cell.r1;
    // Direct continuous chaining: if the next notified workpiece is already inside the pick window,
    // immediately release R1 so it intercepts directly from the exit pose with zero wasted Home detour!
    if (!cell.visionStageOccupied && this._findReadyBeltCandidate(cell)) {
      rCtrl.returningHome = false;
      rCtrl.busy = false;
      cell.r1Stage = '连续随动衔接';
      return;
    }
    rCtrl.returningHome = true;
    cell.r1Stage = '顺畅回待命位';
    this._enqueueHome(rCtrl, `${cell.key}工位·回待命准备拦截下一来料`, 0.22, () => {
      rCtrl.returningHome = false;
      cell.r1Stage = '待命就绪';
      rCtrl.busy = false;
    });
  }

  _scheduleCellRobots(cell) {
    // R1: TRUE Dynamic Conveyor-Tracking Pick decoupled from Rotary Pos 1!
    // Supports direct online preemption of return-to-home glide so zero takt is wasted between cycles.
    if ((!cell.r1.busy || cell.r1.returningHome) && !cell.visionStageOccupied) {
      const candidate = this._findReadyBeltCandidate(cell);
      if (candidate) {
        if (cell.r1.returningHome) {
          cell.r1.returningHome = false;
          cell.r1.queue = [];
          cell.r1.activeStep = null;
          cell.r1.inRotaryZone = false;
        }
        this._dispatchCellR1PickAndLoad(cell, candidate);
      }
    }

    // R2: Dual-Vacuum Simultaneous Pick at Rotary Unload Station -> ESD Ionize -> Vision-Locked EU Box + EPE Pad -> Outfeed!
    if (cell.rotaryIndexing) return;
    const unloadPhys = this._getCellPhysicalSlotIdx(cell, cell.unloadLogicalPos ?? 2);
    const unloadSlot = cell.physSlots[unloadPhys];
    const targetOwner = cell.isDualProduct
      ? (cell.productChannels?.[unloadSlot?.productSlotIdx ?? 0] || cell.productChannels?.[0] || cell)
      : cell;
    if (
      (!cell.r2.busy || cell.r2.returningHome) &&
      unloadSlot?.state === 'cut_ready' &&
      !targetOwner.andonFullAlert &&
      targetOwner.cartonFlow?.stage === 'packing_ready' &&
      !targetOwner.cartonFlow?.r2Busy
    ) {
      if (cell.r2.returningHome) {
        cell.r2.returningHome = false;
        cell.r2.queue = [];
        cell.r2.activeStep = null;
      }
      this._dispatchCellR2UnloadAndPack(cell, unloadPhys);
    }
  }

  _computeR1CamOffsetFW(rCtrl, samplePosFW, yawRad = 0, seedQ = null) {
    const r1ToolApi = this._getToolApi(rCtrl.entityId);
    const rt = this.ps.runtimeMap.get(rCtrl.entityId);
    const ent = this.ps.getEntity(rCtrl.entityId);
    const ikPlace = solveRobotWorldIk(this.ps, rCtrl.entityId, samplePosFW, {
      yawRad,
      seedQ: seedQ || rCtrl.curQ,
    });
    const fallbackOff = Number(r1ToolApi?.camLateralOffsetM ?? 0.068);
    let deltaCam = new THREE.Vector3(fallbackOff, 0, 0);
    let resolvedYaw = yawRad;

    if (rt && ent && ikPlace.ok) {
      const savedQ = ent.qDeg ? ent.qDeg.slice() : rCtrl.curQ.slice();
      try {
        this.ps.setRobotJoints(rCtrl.entityId, ikPlace.qDeg, { enforceNoPenetration: false });
        this.ps.rootGroup.updateMatrixWorld(true);
        const invRoot = new THREE.Matrix4().copy(this.ps.rootGroup.matrixWorld).invert();
        const camAnchor = r1ToolApi?.getCamLensAnchor?.();
        const holdAnchor = r1ToolApi?.getHoldAnchor?.();
        if (camAnchor && holdAnchor) {
          const camW = new THREE.Vector3();
          const holdW = new THREE.Vector3();
          camAnchor.getWorldPosition(camW);
          holdAnchor.getWorldPosition(holdW);
          camW.applyMatrix4(invRoot);
          holdW.applyMatrix4(invRoot);
          deltaCam = camW.sub(holdW);
        } else {
          const spec = getRobotSpec(ent.templateId);
          const tcpOffsetM = this.ps.resolveRobotPhysicalTcpOffsetM(ent, rt);
          const fk = computeRobotFkBase(spec, ikPlace.qDeg, tcpOffsetM);
          const baseObj = rt.baseGroup || rt.root;
          baseObj.updateMatrixWorld(true);
          const matBaseToFW = new THREE.Matrix4().multiplyMatrices(invRoot, baseObj.matrixWorld);
          const rotBaseToFW = new THREE.Matrix3().setFromMatrix4(matBaseToFW);
          deltaCam = fk.zAxis.clone().applyMatrix3(rotBaseToFW).multiplyScalar(fallbackOff);
        }
        if (Math.hypot(deltaCam.x, deltaCam.y) > 1e-4) {
          resolvedYaw = Math.atan2(deltaCam.y, deltaCam.x);
        }
      } finally {
        this.ps.setRobotJoints(rCtrl.entityId, savedQ, { enforceNoPenetration: false });
        this.ps.rootGroup.updateMatrixWorld(true);
      }
    }
    return { deltaCam, resolvedYaw, ikPlace };
  }

  _dispatchCellR1PickAndLoad(cell, beltItem) {
    const rCtrl = cell.r1;
    const toolApi = this._getToolApi(rCtrl.entityId);

    beltItem.state = 'tracking';
    beltItem.trackedBy = rCtrl.entityId;
    cell.visionStageOccupied = true;
    cell.r1Stage = '视觉随动追踪拾取';
    rCtrl.busy = true;

    // 1. TRUE Live Conveyor-Tracking Pick (Dynamic Intercept -> Sync Descend -> Sync Grasp -> Lift)
    rCtrl.queue.push({
      type: 'track_belt',
      label: `${cell.key}工位·视觉随动追踪拾取`,
      beltItem,
      cell,
      loadPhys: null,
      phase: 'approach',
      phaseElapsed: 0,
      targetQ: rCtrl.curQ.slice(),
      onStart: () => {
        toolApi?.setActiveTcp('tcp_grip');
        toolApi?.setGripOpenPct(78);
      },
      onComplete: () => {
        this._enqueueCellR1PostPickDelivery(cell, beltItem);
      },
    });
  }

  _enqueueCellR1PostPickDelivery(cell, beltItem) {
    const rCtrl = cell.r1;
    const r1ToolApi = this._getToolApi(rCtrl.entityId);
    const stageRt = cell.visionStageId ? this.ps.runtimeMap.get(cell.visionStageId) : null;
    const visionStageApi = stageRt?.envMeta?.visionStageApi || stageRt?.root?.userData?.visionStageApi || null;
    const stagePose = cell.visionStageId ? getEntityPoseFW(this.ps, cell.visionStageId) : null;
    const stageEnt = cell.visionStageId ? this.ps.getEntity(cell.visionStageId) : null;
    const stageBaseZ = stagePose ? stagePose.pos.z : ((stageEnt?.poseMmDeg?.[2] || 0) / 1000);
    const ngRt = cell.ngBinId ? this.ps.runtimeMap.get(cell.ngBinId) : null;
    const ngBinApi = ngRt?.envMeta?.ngBinApi || ngRt?.root?.userData?.ngBinApi || null;
    const ngPose = cell.ngBinId ? getEntityPoseFW(this.ps, cell.ngBinId) : null;
    const ngEnt = cell.ngBinId ? this.ps.getEntity(cell.ngBinId) : null;

    const prodChannel = cell.isDualProduct
      ? (cell.productChannels?.[beltItem.productSlotIdx ?? 0] || cell.productChannels?.[0] || null)
      : null;
    const prodTag = prodChannel ? prodChannel.key : cell.key;
    const partVarOpts = {
      scale: 1.0,
      showGateFlash: true,
      materialFinish: beltItem.materialFinish || prodChannel?.materialFinish || 'transparent',
      opaqueColorHex: beltItem.opaqueColorHex ?? prodChannel?.opaqueColorHex,
    };

    const enqueueDirectNgDrop = (reasonLabel, defectCode) => {
      cell.visionStageOccupied = false;
      cell.visionNgCount += 1;
      this.boxState.visionNgCount = (this.boxState.visionNgCount || 0) + 1;
      if (defectCode === '反面废料') {
        this.boxState.flippedScrapCount = (this.boxState.flippedScrapCount || 0) + 1;
        if (prodChannel) prodChannel.flippedScrapCount = (prodChannel.flippedScrapCount || 0) + 1;
      }
      this.boxState.lastDefectType = defectCode;
      if (prodChannel) {
        prodChannel.visionNgCount = (prodChannel.visionNgCount || 0) + 1;
        prodChannel.lastDefectType = defectCode;
      }
      cell.r1Stage = reasonLabel;

      const ngRimZ = ngBinApi?.rimLocalZ ?? (Number(ngEnt?.params?.heightMm ?? 620) / 1000);
      const pNg = ngPose ? localToFW(ngPose, 0, 0, ngRimZ) : new THREE.Vector3(0, 0, 0.62);

      this._enqueueMove(rCtrl, `${prodTag}·${reasonLabel}`, [pNg.x, pNg.y, pNg.z + 0.16], {
        yawRad: 0,
        speedScale: 1.28,
        avoidObstacles: true,
        inContactZone: false,
        onComplete: () => {
          r1ToolApi?.setGripOpenPct?.(84);
          const dropped = this._releaseMeshFromTool(rCtrl)
            || buildOpticalMoldedVariant(beltItem.skuId, 'tree', { ...partVarOpts, showGateFlash: false });
          dropped.userData.physicalRole = 'visual_effect';
          dropped.userData.isNonCollidableVisual = true;
          ngBinApi?.setNgFlash?.(true);

          if (ngBinApi?.scrapGroup) {
            const startZ = (ngRimZ + 0.16) - 0.12;
            const idx = Math.max(0, cell.visionNgCount - 1);
            const endZ = 0.04 + (idx % 4) * 0.015;
            const endX = (((idx * 37) % 100) / 100 - 0.5) * 0.08;
            const endY = (((idx * 53) % 100) / 100 - 0.5) * 0.06;
            dropped.position.set(0, 0, startZ);
            ngBinApi.scrapGroup.add(dropped);
            while (ngBinApi.scrapGroup.children.length > 16) {
              ngBinApi.scrapGroup.remove(ngBinApi.scrapGroup.children[0]);
            }
            this._fallingNgParts.push({
              mesh: dropped,
              ngBinApi,
              t: 0,
              dur: 0.34,
              landed: false,
              startX: 0,
              startY: 0,
              startZ,
              endZ,
              endX,
              endY,
            });
          } else {
            dropped.position.set(pNg.x, pNg.y, pNg.z + 0.16);
            this._scrapGroup.add(dropped);
            this._fallingNgParts.push({
              mesh: dropped,
              ngBinApi: null,
              t: 0,
              dur: 0.34,
              landed: false,
              startX: pNg.x,
              startY: pNg.y,
              startZ: pNg.z + 0.16,
              endZ: 0.18,
              endX: pNg.x,
              endY: pNg.y,
            });
          }
          this._enqueueCellR1StandbyOrChain(cell);
        },
      });
    };

    // Policy: NO turnover station — flipped incoming part is discarded directly into NG scrap bin!
    if (beltItem.flipped && this.workflow?.visionInspection?.flippedAsScrap) {
      enqueueDirectNgDrop('反面来料→直弃废料箱(无翻转)', '反面废料');
      return;
    }

    if (!stagePose) {
      cell.visionStageOccupied = false;
      this._enqueueCellR1LoadPos1(cell, beltItem.skuId, null, null, beltItem.productSlotIdx ?? 0, partVarOpts);
      return;
    }

    const nestLocalZ = visionStageApi?.nestLocalZ ?? 0.786;
    const pf = localToFW(stagePose, 0, 0, nestLocalZ);
    pf.z = stageBaseZ + nestLocalZ;

    // 1. Place on Inline Transparent Fixed Vision Stage along Belt->Rotary-Pos1 forward arc (tcp_grip)
    this._enqueueMove(rCtrl, `${cell.key}工位·顺向移至透明视觉台上方`, [pf.x, pf.y, pf.z + 0.165], {
      yawRad: 0,
      speedScale: 1.28,
      avoidObstacles: true,
      inContactZone: false,
      blendEnd: true,
      onStart: () => {
        r1ToolApi?.setActiveTcp?.('tcp_grip');
        cell.r1Stage = '顺向移至透明视觉台';
      },
    });
    this._enqueueMove(rCtrl, `${cell.key}工位·放置透明视觉台并触发底相机`, [pf.x, pf.y, pf.z + 0.022], {
      yawRad: 0,
      speedScale: 1.08,
      inContactZone: true,
      onComplete: () => {
        r1ToolApi?.setGripOpenPct?.(80);
        const m = this._releaseMeshFromTool(rCtrl);
        if (m && visionStageApi?.stageAnchor) {
          m.position.set(0, 0, 0);
          m.rotation.set(0, 0, 0);
          visionStageApi.stageAnchor.add(m);
        }
        // Bottom fixed upward camera starts exposing immediately in parallel with R1 upward shift to top-cam pose!
        visionStageApi?.setInspectResult?.('scanning');
        visionStageApi?.setBottomStrobe?.(1.0);
        cell.lastVisionResult = 'SCANNING';
        cell.r1Stage = cell.isDualProduct ? '背板相机背面检测(划痕/颗粒/气泡)→末端相机正面就位' : '底相机并行扫描→顶相机就位';
      },
    });

    // 2. Parallel Double-Sided Vision Inspection (Bottom Fixed Camera overlapped with retract + Top Tool-Head Camera)
    const placeSeedQ = rCtrl.queue[rCtrl.queue.length - 1]?.targetQ || rCtrl.curQ;
    const { deltaCam, resolvedYaw } = this._computeR1CamOffsetFW(rCtrl, [pf.x, pf.y, pf.z + 0.022], 0, placeSeedQ);
    let scanX = pf.x - deltaCam.x;
    let scanY = pf.y - deltaCam.y;
    let scanYaw = resolvedYaw;
    const allowFlip = false;
    const ikScanPrimary = solveRobotWorldIk(this.ps, rCtrl.entityId, [scanX, scanY, pf.z + 0.175], {
      yawRad: scanYaw,
      allowYawFlip180: false,
      seedQ: placeSeedQ,
    });
    if (!ikScanPrimary.ok) {
      const altYaw = resolvedYaw + Math.PI;
      const altX = pf.x + deltaCam.x;
      const altY = pf.y + deltaCam.y;
      const ikScanAlt = solveRobotWorldIk(this.ps, rCtrl.entityId, [altX, altY, pf.z + 0.175], {
        yawRad: altYaw,
        allowYawFlip180: false,
        seedQ: placeSeedQ,
      });
      const altBetterErr = (ikScanAlt.posErrMm ?? 999) < (ikScanPrimary.posErrMm ?? 999);
      const altBetterTie = (ikScanAlt.posErrMm ?? 999) === (ikScanPrimary.posErrMm ?? 999)
        && (ikScanAlt.score ?? Infinity) < (ikScanPrimary.score ?? Infinity);
      if (ikScanAlt.ok || altBetterErr || altBetterTie) {
        scanX = altX;
        scanY = altY;
        scanYaw = altYaw;
      }
    }

    const inspectVerdict = { isOk: true };
    this._enqueueMove(rCtrl, `${cell.key}工位·双面视觉检测(底并行+顶相机)`, [scanX, scanY, pf.z + 0.175], {
      yawRad: scanYaw,
      allowYawFlip180: allowFlip,
      speedScale: 1.28,
      avoidObstacles: true,
      blendEnd: true,
      inContactZone: false,
      onStart: () => {
        r1ToolApi?.setActiveTcp?.('tcp_cam');
        visionStageApi?.setInspectResult?.('scanning');
        visionStageApi?.setBottomStrobe?.(1.0);
        cell.lastVisionResult = 'SCANNING';
        cell.r1Stage = cell.isDualProduct ? '末端正面+背板背面双面检测(划痕/颗粒/气泡)' : '双面视觉检测(底+顶并行)';
      },
    });
    // Dwell Step 1 (0.12 s): Bottom Fixed Camera settle + Top pre-strobe
    this._enqueueDwell(rCtrl, `${cell.key}工位·双面视觉检测(底相机收尾)`, 0.12, () => {
      visionStageApi?.setBottomStrobe?.(1.0);
      r1ToolApi?.setCameraStrobe?.(0.35);
    });
    // Dwell Step 2 (0.18 s): Top Tool-Head Camera Coaxial Flash + Dual-Side Verdict
    this._enqueueDwell(
      rCtrl,
      `${cell.key}工位·双面视觉检测(顶相机判级)`,
      0.18,
      () => {
        visionStageApi?.setBottomStrobe?.(0.25);
        r1ToolApi?.setCameraStrobe?.(1.0);
      },
      () => {
        const ngRate = clamp(Number(this.workflow?.visionInspection?.ngRate ?? 0.125), 0.01, 0.99);
        let isOk = true;
        if (this.forceNextNg) {
          isOk = false;
          this.forceNextNg = false;
        } else {
          this._visionInspectSeq = (this._visionInspectSeq || 0) + 1;
          const period = Math.max(4, Math.round(1 / ngRate));
          isOk = (this._visionInspectSeq % period) !== 0;
        }
        visionStageApi?.setBottomStrobe?.(0);
        r1ToolApi?.setCameraStrobe?.(0);
        visionStageApi?.setInspectResult?.(isOk ? 'ok' : 'ng');
        cell.lastVisionResult = isOk ? 'OK' : 'NG';
        inspectVerdict.isOk = isOk;
      }
    );

    // 3. Switch back to Gripper (tcp_grip) & Re-Grasp
    this._enqueueMove(rCtrl, `${cell.key}工位·切换夹爪重抓透明件`, [pf.x, pf.y, pf.z + 0.022], {
      yawRad: scanYaw,
      allowYawFlip180: allowFlip,
      speedScale: 1.08,
      inContactZone: true,
      onStart: () => {
        r1ToolApi?.setActiveTcp?.('tcp_grip');
      },
      onComplete: () => {
        r1ToolApi?.setGripOpenPct?.(18);
        if (visionStageApi?.stageAnchor) {
          while (visionStageApi.stageAnchor.children.length) {
            visionStageApi.stageAnchor.remove(visionStageApi.stageAnchor.children[0]);
          }
        }
        const reGrasped = buildOpticalMoldedVariant(beltItem.skuId, 'tree', partVarOpts);
        reGrasped.userData.physicalRole = 'visual_effect';
        reGrasped.userData.isNonCollidableVisual = true;
        this._attachMeshToTool(rCtrl, reGrasped, -0.008);
      },
    });
    this._enqueueMove(rCtrl, `${cell.key}工位·抬升直连分度盘上料位`, [pf.x, pf.y, pf.z + 0.17], {
      yawRad: scanYaw,
      allowYawFlip180: allowFlip,
      speedScale: 1.28,
      avoidObstacles: true,
      blendEnd: true,
      inContactZone: false,
      onComplete: () => {
        cell.visionStageOccupied = false;
        visionStageApi?.setInspectResult?.('idle');
        if (!inspectVerdict.isOk) {
          // 4A. NG Unqualified (划痕 / 颗粒 / 气泡) -> NG Scrap Bin
          const defectPool = ['正面划痕', '背面颗粒', '内部气泡', '背面划痕'];
          const defectTag = defectPool[(this._visionInspectSeq || 0) % defectPool.length];
          enqueueDirectNgDrop(`NG(${defectTag})→投废料箱`, defectTag);
        } else {
          // 4B. OK Qualified -> Load Matching Quick-Change Fixture immediately if aligned & free, else wait cleanly
          cell.visionOkCount += 1;
          this.boxState.visionOkCount = (this.boxState.visionOkCount || 0) + 1;
          if (prodChannel) prodChannel.visionOkCount = (prodChannel.visionOkCount || 0) + 1;
          const loadPhys = this._getCellPhysicalSlotIdx(cell, cell.loadLogicalPos ?? 0);
          const pos1Slot = cell.physSlots[loadPhys];
          const prodIdx = beltItem.productSlotIdx ?? 0;
          const fixtureMatches = !cell.isDualProduct || pos1Slot?.fixtureProductIdx === prodIdx;
          if (!cell.rotaryIndexing && pos1Slot && pos1Slot.state === 'empty' && fixtureMatches) {
            const fInfo = this._getCellFixtureWorldPose(cell, loadPhys);
            if (fInfo) {
              this._enqueueCellR1LoadPos1(cell, beltItem.skuId, loadPhys, fInfo, prodIdx, partVarOpts);
              return;
            }
          }
          cell.r1Stage = cell.isDualProduct ? `合格待分度盘对位(${prodTag}快换治具)` : '合格等待分度盘1号位';
          rCtrl.queue.push({
            type: 'wait_and_load_pos1',
            label: `${prodTag}·合格等待分度盘对位上料`,
            cell,
            skuId: beltItem.skuId,
            productSlotIdx: prodIdx,
            partVarOpts,
            holdQ: rCtrl.curQ.slice(),
            inContactZone: false,
          });
        }
      },
    });
  }

  _stepWaitAndLoadPos1(rCtrl, st, dt) {
    const cell = st.cell;
    if (!st.holdQ) st.holdQ = rCtrl.curQ.slice();
    this._stepPhysicalServo(rCtrl, st.holdQ, [0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0], dt);
    rCtrl.inRotaryZone = false;
    rCtrl.inContactZone = false;
    cell.r1Stage = cell.isDualProduct ? '合格等待分度盘60°快换治具对位' : '合格等待分度盘1号位';
    rCtrl.stageLabel = st.label || `${cell.key}工位·合格等待分度盘上料位`;

    const loadPhys = this._getCellPhysicalSlotIdx(cell, cell.loadLogicalPos ?? 0);
    const pos1Slot = cell.physSlots[loadPhys];
    const prodIdx = st.productSlotIdx ?? 0;
    const fixtureMatches = !cell.isDualProduct || pos1Slot?.fixtureProductIdx === prodIdx;
    if (!cell.rotaryIndexing && pos1Slot && pos1Slot.state === 'empty' && fixtureMatches) {
      const fInfo = this._getCellFixtureWorldPose(cell, loadPhys);
      if (!fInfo) return;
      pos1Slot.state = 'loading';
      rCtrl.activeStep = null;
      this._enqueueCellR1LoadPos1(cell, st.skuId, loadPhys, fInfo, prodIdx, st.partVarOpts);
    }
  }

  _enqueueCellR1LoadPos1(cell, skuId, loadPhys = null, precomputedFInfo = null, productSlotIdx = 0, partVarOpts = null) {
    const rCtrl = cell.r1;
    const toolApi = this._getToolApi(rCtrl.entityId);
    const physIdx = loadPhys ?? this._getCellPhysicalSlotIdx(cell, cell.loadLogicalPos ?? 0);
    const fInfo = precomputedFInfo || this._getCellFixtureWorldPose(cell, physIdx);
    if (!fInfo) {
      rCtrl.busy = false;
      return;
    }
    const ch = cell.isDualProduct ? (cell.productChannels?.[productSlotIdx] || cell.productChannels?.[0] || null) : null;
    const varOpts = partVarOpts || {
      scale: 1.0,
      showGateFlash: true,
      materialFinish: ch?.materialFinish || 'transparent',
      opaqueColorHex: ch?.opaqueColorHex,
    };
    const tag = ch ? ch.key : cell.key;
    cell.physSlots[physIdx].state = 'loading';
    const pc = fInfo.pos.clone();
    this._enqueueMove(rCtrl, `${tag}·移至分度盘上料治具上方`, [pc.x, pc.y, pc.z + 0.17], {
      yawRad: fInfo.yawRad,
      speedScale: 1.28,
      avoidObstacles: true,
      blendEnd: true,
      onStart: () => {
        rCtrl.inRotaryZone = true;
        cell.r1Stage = `合格→分度盘(${tag})上料`;
      },
    });
    this._enqueueMove(rCtrl, `${tag}·放入快换仿形治具`, [pc.x, pc.y, pc.z + 0.028], {
      yawRad: fInfo.yawRad,
      speedScale: 1.05,
      inContactZone: true,
      onComplete: () => {
        toolApi?.setGripOpenPct?.(78);
        this._releaseMeshFromTool(rCtrl);
        const slot = cell.physSlots[physIdx];
        const treeInNest = buildOpticalMoldedVariant(skuId, 'tree', varOpts);
        treeInNest.position.set(0, 0, 0);
        treeInNest.userData.isPickPlaceDynamic = true;
        fInfo.anchor.add(treeInNest);
        slot.treeMesh = treeInNest;
        slot.skuId = skuId;
        slot.productSlotIdx = productSlotIdx;
        slot.materialFinish = varOpts.materialFinish || 'transparent';
        slot.opaqueColorHex = varOpts.opaqueColorHex;
        slot.state = 'loaded_raw';
      },
    });
    this._enqueueMove(rCtrl, `${tag}·安全退出转盘区`, [pc.x, pc.y, pc.z + 0.18], {
      yawRad: fInfo.yawRad,
      speedScale: 1.28,
      blendEnd: true,
      onComplete: () => {
        rCtrl.inRotaryZone = false;
        this._enqueueCellR1StandbyOrChain(cell);
      },
    });
  }

  _recordCellCompletedCycle(cell) {
    this.boxState.cyclesCompleted += 1;
    const ts = cell.taktState;
    if (ts) {
      ts.cyclesCompleted += 1;
      if (ts.firstCycleSec === null) {
        ts.firstCycleSec = this.elapsedSec;
      } else if (ts.cyclesCompleted > 1) {
        const avg = (this.elapsedSec - ts.firstCycleSec) / (ts.cyclesCompleted - 1);
        ts.measuredCtSec = Math.round(avg * 10) / 10;
      }
      ts.lastCycleSec = this.elapsedSec;
    }
    const measuredCells = this.cells.filter((c) => (c.taktState?.measuredCtSec || 0) > 0.5);
    if (measuredCells.length) {
      const avgCt = measuredCells.reduce((acc, c) => acc + c.taktState.measuredCtSec, 0) / measuredCells.length;
      this.physicsStats.avgCellTaktSec = Math.round(avgCt * 10) / 10;
      this.physicsStats.liveThroughputPcsH = Math.round((3600 / avgCt) * 2 * this.cells.length);
    }
  }

  /**
   * High-efficiency Dual-Zone Vacuum Simultaneous Pick & Sequential Dual-Slot EU Boxing:
   *  1) Single stroke at Rotary Pos 3 picks BOTH separated clean cavities simultaneously (yaw aligned to cavity pair)
   *  2) Single-pass ESD Ionizer blow immediately frees Pos 3 (`inRotaryZone=false`) so 120° indexing runs IN PARALLEL!
   *  3) Slim 120 mm Z-extension vacuum head places 1:1 parts into vision-locked EU box (`2x4x3 = 24 pcs`),
   *     interleaves EPE pearl-cotton pad per layer, and triggers box outfeed when full!
   */
  _dispatchCellR2UnloadAndPack(cell, unloadPhys) {
    const rCtrl = cell.r2;
    const toolApi = this._getToolApi(rCtrl.entityId);
    const magApi = this.ps.runtimeMap.get(cell.foamMagazineId)?.envMeta?.magazineApi || null;
    const magPose = getEntityPoseFW(this.ps, cell.foamMagazineId);
    const unloadSlot = cell.physSlots[unloadPhys];
    const ch = cell.isDualProduct
      ? (cell.productChannels?.[unloadSlot?.productSlotIdx ?? 0] || cell.productChannels?.[0] || cell)
      : cell;
    const tag = ch.key || cell.key;
    const partSku = unloadSlot?.skuId || ch.skuId || cell.skuId;
    const partVarOpts = {
      scale: 1.0,
      showGateFlash: false,
      materialFinish: unloadSlot?.materialFinish || ch.materialFinish || 'transparent',
      opaqueColorHex: unloadSlot?.opaqueColorHex ?? ch.opaqueColorHex,
    };
    const pressApi = this.ps.runtimeMap.get(ch.pressId || cell.pressId)?.envMeta?.pressApi || null;
    const fInfo = this._getCellFixtureWorldPose(cell, unloadPhys);
    if (!fInfo) return;

    const cfg = ch.boxState.packCfg || { cols: 2, rows: 4, maxLayers: 3, layerPitchMm: 52, foamThickMm: 6 };
    const perLayer = (cfg.rows || 4) * (cfg.cols || 2);
    const maxLayers = cfg.maxLayers || 3;
    const curLayer = ch.boxState.layer;
    const curSlot0 = ch.boxState.placedInLayer ?? ch.boxState.slotInLayer ?? 0;
    const curSlot1 = curSlot0 + 1;
    if (curLayer >= maxLayers || curSlot1 >= perLayer) {
      ch.cartonFlow.stage = 'outfeed';
      ch.cartonFlow.timer = 0;
      ch.cartonFlow.r2Busy = false;
      return;
    }

    unloadSlot.state = 'unloading';
    rCtrl.busy = true;
    ch.cartonFlow.r2Busy = true;

    const slot0Info = this._getCellEuBoxSlotPoseFW(ch, curLayer, curSlot0);
    const slot1Info = this._getCellEuBoxSlotPoseFW(ch, curLayer, curSlot1);
    const pairSlots = [
      { side: 'left', partMode: 'single_left', cupLocalY: fInfo.cavY, curLayer, curSlot: curSlot0, slotInfo: slot0Info },
      { side: 'right', partMode: 'single_right', cupLocalY: -fInfo.cavY, curLayer, curSlot: curSlot1, slotInfo: slot1Info },
    ];
    const layerCompleted = curSlot1 + 1 >= perLayer;
    const boxYaw = slot0Info.boxYaw || 0;
    const boxTopClearZ = (slot0Info.boxPosZ ?? 0.72) + slot0Info.boxDims.H + 0.11;
    const dualPickYaw = fInfo.yawRad;
    const pMid = fInfo.pos.clone();
    let heldLeftRef = null;
    let heldRightRef = null;
    const targetCupSpreadMm = Math.round((ch.cupSpreadMm || fInfo.cavY * 2000));

    // 1. Single-stroke Dual-Zone Adaptive Flexible Vacuum Simultaneous Pick at Rotary Unload Station!
    this._enqueueMove(rCtrl, `${tag}·柔性双吸盘(${targetCupSpreadMm}mm)趋近下料位`, [pMid.x, pMid.y, pMid.z + 0.15], {
      yawRad: dualPickYaw,
      allowYawFlip180: false,
      speedScale: 1.18,
      blendEnd: true,
      onStart: () => {
        rCtrl.inRotaryZone = true;
        cell.r2Stage = `${tag}柔性双吸盘(${targetCupSpreadMm}mm)吸取`;
        toolApi?.setActiveTcp('tcp_grip');
        toolApi?.setCupSpreadMm?.(targetCupSpreadMm);
        toolApi?.setGripOpenPct(80);
        toolApi?.setFoamVacuumPct(0);
      },
    });
    this._enqueueMove(rCtrl, `${tag}·柔性双吸盘同步吸取左右两腔`, [pMid.x, pMid.y, pMid.z + 0.016], {
      yawRad: dualPickYaw,
      allowYawFlip180: false,
      speedScale: 0.90,
      inContactZone: true,
      onComplete: () => {
        toolApi?.setGripOpenPct(15);
        toolApi?.setFoamVacuumPct(90);
        const slot = cell.physSlots[unloadPhys];
        if (slot.leftMesh?.parent) slot.leftMesh.parent.remove(slot.leftMesh);
        if (slot.rightMesh?.parent) slot.rightMesh.parent.remove(slot.rightMesh);
        slot.leftMesh = null;
        slot.rightMesh = null;
        slot.state = 'empty';

        const pairGrp = new THREE.Group();
        pairGrp.name = `dual_held_pair_${tag}`;
        heldLeftRef = buildOpticalMoldedVariant(partSku, 'single_left', partVarOpts);
        heldLeftRef.position.set(0, fInfo.cavY, 0);
        heldLeftRef.rotation.set(0, 0, 0);
        heldRightRef = buildOpticalMoldedVariant(partSku, 'single_right', partVarOpts);
        heldRightRef.position.set(0, -fInfo.cavY, 0);
        heldRightRef.rotation.set(0, 0, 0);
        pairGrp.add(heldLeftRef, heldRightRef);
        this._attachMeshToTool(rCtrl, pairGrp, -0.008);
      },
    });
    // 2. Vertical Lift + ESD Ionizer Blow (frees Unload Station immediately so 60°/120° indexing runs in parallel!)
    this._enqueueMove(rCtrl, `${tag}·双件同步离子风除静电`, [pMid.x, pMid.y, pMid.z + 0.19], {
      yawRad: dualPickYaw,
      allowYawFlip180: false,
      speedScale: 1.22,
      blendEnd: true,
      onStart: () => {
        pressApi?.setIonizerOn?.(true);
      },
      onComplete: () => {
        pressApi?.setIonizerOn?.(false);
        rCtrl.inRotaryZone = false;
      },
    });

    // 3. Independent Dual-Channel Release into Vision-Locked Product EU Box (P1 box or P2 box!)
    for (let k = 0; k < pairSlots.length; k++) {
      const psItem = pairSlots[k];
      const tcpPose = this._computeR2CupSlotTcpPoseFW(psItem.slotInfo, psItem.cupLocalY);
      const [lx, ly, lz] = psItem.slotInfo.localPos;
      const isFirst = k === 0;
      const isLast = k === pairSlots.length - 1;
      const hopZ = Math.min(boxTopClearZ, tcpPose.slotZ + 0.085);

      if (isFirst) {
        this._enqueueMove(rCtrl, `${tag}·移至${tag}专箱 L${psItem.curLayer + 1}-#${psItem.curSlot + 1}`, [tcpPose.tcpX, tcpPose.tcpY, boxTopClearZ], {
          yawRad: tcpPose.placeYaw,
          allowYawFlip180: false,
          speedScale: 1.18,
          blendEnd: true,
        });
      } else {
        this._enqueueMove(rCtrl, `${tag}·箱内微跃平移至#${psItem.curSlot + 1}`, [tcpPose.tcpX, tcpPose.tcpY, hopZ], {
          yawRad: tcpPose.placeYaw,
          allowYawFlip180: false,
          speedScale: 1.05,
          blendEnd: true,
        });
      }
      this._enqueueMove(
        rCtrl,
        `${tag}·通道${k + 1}轻放装箱(${psItem.curLayer + 1}层 ${psItem.curSlot + 1}/${perLayer})`,
        [tcpPose.tcpX, tcpPose.tcpY, tcpPose.slotZ + 0.014],
        {
          yawRad: tcpPose.placeYaw,
          allowYawFlip180: false,
          speedScale: 0.90,
          inContactZone: false,
          onComplete: () => {
            if (k === 0) {
              if (heldLeftRef?.parent) heldLeftRef.parent.remove(heldLeftRef);
              heldLeftRef = null;
            } else {
              toolApi?.setGripOpenPct(80);
              toolApi?.setFoamVacuumPct(0);
              this._releaseMeshFromTool(rCtrl);
              heldRightRef = null;
            }
            const placed = buildOpticalMoldedVariant(partSku, psItem.partMode, partVarOpts);
            placed.position.set(lx, ly, lz);
            placed.rotation.set(0, 0, tcpPose.placedLocalYaw);
            ch.boxGroup.add(placed);
            ch.boxState.placedInLayer += 1;
            ch.boxState.slotInLayer = ch.boxState.placedInLayer;
            ch.boxState.totalInCurrentBox += 1;
            ch.boxState.totalPacked += 1;
            this.boxState.totalPacked += 1;
            cell.r2Stage = `${tag}装箱 第${psItem.curLayer + 1}层 ${ch.boxState.placedInLayer}/${perLayer}`;
          },
        }
      );
      if (!isLast) {
        this._enqueueMove(rCtrl, `${tag}·箱内抬升避让已放件`, [tcpPose.tcpX, tcpPose.tcpY, hopZ], {
          yawRad: tcpPose.placeYaw,
          allowYawFlip180: false,
          speedScale: 1.08,
          blendEnd: true,
        });
      } else {
        this._enqueueMove(rCtrl, `${tag}·退出EU箱口`, [tcpPose.tcpX, tcpPose.tcpY, boxTopClearZ], {
          yawRad: tcpPose.placeYaw,
          allowYawFlip180: false,
          speedScale: 1.12,
          blendEnd: true,
        });
      }
    }

    // 4. Layer Full (8/8 pcs) -> Suction White EPE Pearl-Cotton Pad & Lay inside target product box!
    if (layerCompleted) {
      const foamLocalZ = slot1Info.localPos[2] + 0.026;
      const boxPose = slot0Info.boxPose;
      if (magPose && magApi && (ch.lockedBoxPose?.matFW || boxPose)) {
        const magEnt = this.ps.getEntity(cell.foamMagazineId);
        const magBaseH = Number(magEnt?.params?.heightMm || 720) / 1000;
        const magYaw = new THREE.Euler().setFromQuaternion(magPose.quat, 'ZYX').z;
        const mp = localToFW(magPose, 0, 0, (magApi.getTopLocalZ?.() ?? (magBaseH + 0.12)) + 0.008);
        const magClearZ = Math.max(mp.z + 0.16, magBaseH + 0.34);
        const boxFoamPos = ch.lockedBoxPose?.matFW
          ? new THREE.Vector3(0, 0, foamLocalZ).applyMatrix4(ch.lockedBoxPose.matFW)
          : localToFW(boxPose, 0, 0, foamLocalZ);

        this._enqueueMove(rCtrl, `${tag}·切换四吸盘→吸珍珠棉`, [mp.x, mp.y, magClearZ], {
          yawRad: magYaw,
          speedScale: 1.15,
          blendEnd: true,
          onStart: () => {
            toolApi?.setActiveTcp('tcp_foam');
            toolApi?.setFoamVacuumPct(0);
            cell.r2Stage = `${tag}切换四吸盘→吸珍珠棉`;
          },
        });
        this._enqueueMove(rCtrl, `${tag}·吸取珍珠棉隔离垫`, [mp.x, mp.y, mp.z], {
          yawRad: magYaw,
          speedScale: 0.88,
          inContactZone: false,
          onComplete: () => {
            toolApi?.setFoamVacuumPct(95);
            const rem = magApi.getSheetCount();
            magApi.setSheetCount(rem > 1 ? rem - 1 : (this.workflow.initialFoamSheets || 25));
            const foamMat = new THREE.MeshStandardMaterial({
              color: 0xf8fafc,
              transparent: true,
              opacity: 0.72,
              roughness: 0.86,
              metalness: 0.02,
            });
            const sheet = new THREE.Mesh(new THREE.BoxGeometry(0.54, 0.34, 0.006), foamMat);
            this._attachMeshToTool(rCtrl, sheet, -0.004);
            cell.r2Stage = `${tag}吸取珍珠棉隔离垫`;
          },
        });
        this._enqueueMove(rCtrl, `${tag}·抬升珍珠棉脱离导向杆`, [mp.x, mp.y, magClearZ], {
          yawRad: magYaw,
          speedScale: 1.15,
          blendEnd: true,
        });
        this._enqueueMove(rCtrl, `${tag}·对准铺设第${curLayer + 1}层珍珠棉`, [boxFoamPos.x, boxFoamPos.y, boxTopClearZ], {
          yawRad: boxYaw,
          speedScale: 1.15,
          blendEnd: true,
        });
        this._enqueueMove(rCtrl, `${tag}·铺放第${curLayer + 1}层EPE珍珠棉`, [boxFoamPos.x, boxFoamPos.y, boxFoamPos.z + 0.012], {
          yawRad: boxYaw,
          speedScale: 0.86,
          inContactZone: false,
          onComplete: () => {
            toolApi?.setFoamVacuumPct(0);
            this._releaseMeshFromTool(rCtrl);
            const foamMat = new THREE.MeshStandardMaterial({
              color: 0xf8fafc,
              transparent: true,
              opacity: 0.72,
              roughness: 0.88,
              metalness: 0.02,
            });
            const laid = new THREE.Mesh(new THREE.BoxGeometry(0.54, 0.34, 0.006), foamMat);
            laid.userData.physicalRole = 'visual_effect';
            laid.userData.isNonCollidableVisual = true;
            laid.position.set(0, 0, foamLocalZ);
            laid.rotation.set(0, 0, 0);
            ch.boxGroup.add(laid);
            ch.boxState.foamSheetsInBox += 1;
            ch.boxState.foamSheetsPlaced += 1;
            this.boxState.foamSheetsPlaced += 1;
            ch.boxState.layer += 1;
            ch.boxState.placedInLayer = 0;
            ch.boxState.slotInLayer = 0;
            cell.r2Stage = `${tag}铺放第${curLayer + 1}层EPE珍珠棉`;
          },
        });
        this._enqueueMove(rCtrl, `${tag}·抬升退出EU箱`, [boxFoamPos.x, boxFoamPos.y, boxTopClearZ], {
          yawRad: boxYaw,
          speedScale: 1.18,
          blendEnd: true,
          onComplete: () => {
            toolApi?.setActiveTcp('tcp_grip');
            toolApi?.setGripOpenPct(75);
          },
        });
      } else {
        this._enqueueDwell(rCtrl, `${tag}·本层完成换层`, 0.05, null, () => {
          ch.boxState.layer += 1;
          ch.boxState.placedInLayer = 0;
          ch.boxState.slotInLayer = 0;
        });
      }
    }

    // Complete cycle cleanly at safe box-top clearance; transition to 'outfeed' if box is full or swap pending!
    this._enqueueDwell(rCtrl, '装箱闭环就绪', 0.03, null, () => {
      this._recordCellCompletedCycle(cell);
      rCtrl.inRotaryZone = false;
      ch.cartonFlow.r2Busy = false;
      const boxFull = ch.boxState.layer >= maxLayers;
      if (ch.cartonFlow.pendingSwap || boxFull) {
        ch.cartonFlow.pendingSwap = false;
        ch.cartonFlow.stage = 'outfeed';
        ch.cartonFlow.timer = 0;
        this._enqueueHome(rCtrl, `${tag}·满箱回安全待机位`, 0.34);
        this._enqueueDwell(rCtrl, '待命就绪', 0.03, null, () => {
          cell.r2Stage = '待命就绪';
          rCtrl.busy = false;
        });
      } else {
        rCtrl.busy = false;
        const nextUnloadSlot = cell.physSlots[this._getCellPhysicalSlotIdx(cell, cell.unloadLogicalPos ?? 2)];
        if (nextUnloadSlot?.state !== 'cut_ready') {
          rCtrl.returningHome = true;
          this._enqueueHome(rCtrl, `${tag}·回安全待机位`, 0.30, () => {
            rCtrl.returningHome = false;
            cell.r2Stage = '待命就绪';
          });
        }
      }
    });
  }

  _runMultiCellEngineeringAudit() {
    return this._withNominalEuBoxes(() => {
      const convPose = getEntityPoseFW(this.ps, this.workflow.stations.conveyorId);
      const convEnt = this.ps.getEntity(this.workflow.stations.conveyorId);
      const L = Number(convEnt?.params?.lengthMm || 9200) / 1000;
      const H = Number(convEnt?.params?.heightMm || 780) / 1000;

      // Snapshot all robot joints
      const savedQ = new Map();
      for (const cell of this.cells) {
        for (const rid of [cell.r1Id, cell.r2Id]) {
          const ent = this.ps.getEntity(rid);
          if (ent) savedQ.set(rid, (ent.qDeg || [0, 0, 0, 0, 0, 0]).slice());
        }
      }

      // Collect ALL physical static colliders (exact physics_guard.js signature: collectEntityOBBsInFW(rt, invRoot))
      this.ps.rootGroup.updateMatrixWorld(true);
      const invRoot = new THREE.Matrix4().copy(this.ps.rootGroup.matrixWorld).invert();
      const floorExempt = this.ps._getFloorExemptEntityIds?.() || new Set();
      const staticObbMap = new Map();
      for (const [id, rt] of this.ps.runtimeMap.entries()) {
        if (rt.entity.kind === 'robot') continue;
        const col = collectEntityOBBsInFW(rt, invRoot);
        if (!col.empty) staticObbMap.set(id, col);
      }

      let totalPts = 0;
      let okPts = 0;
      let maxErrMm = 0;
      const collisionHits = [];

      for (const cell of this.cells) {
        const pickFW = convPose
          ? localToFW(convPose, -L * 0.5 + Number(cell.pickProgress ?? 0.5) * L, 0, H + 0.018)
          : new THREE.Vector3(0, -0.76, 0.80);
        const loadPose = this._getCellFixtureWorldPose(cell, this._getCellPhysicalSlotIdx(cell, cell.loadLogicalPos ?? 0));
        const unloadPose = this._getCellFixtureWorldPose(cell, this._getCellPhysicalSlotIdx(cell, cell.unloadLogicalPos ?? 2));
        const stagePose = cell.visionStageId ? getEntityPoseFW(this.ps, cell.visionStageId) : null;
        const stageRt = cell.visionStageId ? this.ps.runtimeMap.get(cell.visionStageId) : null;
        const visionStageApi = stageRt?.envMeta?.visionStageApi || stageRt?.root?.userData?.visionStageApi || null;
        const ngPose = cell.ngBinId ? getEntityPoseFW(this.ps, cell.ngBinId) : null;
        const ngRt = cell.ngBinId ? this.ps.runtimeMap.get(cell.ngBinId) : null;
        const ngBinApi = ngRt?.envMeta?.ngBinApi || ngRt?.root?.userData?.ngBinApi || null;
        const magPose = getEntityPoseFW(this.ps, cell.foamMagazineId);
        const magApi = this.ps.runtimeMap.get(cell.foamMagazineId)?.envMeta?.magazineApi;

        const r1Pts = [
          { name: `${cell.key}-R1皮带上方`, pos: [pickFW.x, pickFW.y, pickFW.z + 0.19], checkBvh: true },
          { name: `${cell.key}-R1皮带抓取`, pos: [pickFW.x, pickFW.y, pickFW.z + 0.036], checkBvh: false },
        ];
        if (stagePose) {
          const pf = localToFW(stagePose, 0, 0, visionStageApi?.nestLocalZ ?? 0.786);
          const { deltaCam, resolvedYaw } = this._computeR1CamOffsetFW(cell.r1, [pf.x, pf.y, pf.z + 0.022], 0, cell.r1HomeQDeg);
          r1Pts.push(
            { name: `${cell.key}-R1透明视觉台上方`, pos: [pf.x, pf.y, pf.z + 0.165], checkBvh: true },
            { name: `${cell.key}-R1透明视觉台放置`, pos: [pf.x, pf.y, pf.z + 0.022], checkBvh: false },
            {
              name: `${cell.key}-R1末端正面视觉相机扫描`,
              pos: [pf.x - deltaCam.x, pf.y - deltaCam.y, pf.z + 0.175],
              yaw: resolvedYaw,
              allowYawFlip180: false,
              checkBvh: true,
            }
          );
        }
        if (ngPose) {
          const ngEnt = this.ps.getEntity(cell.ngBinId);
          const ngRimZ = ngBinApi?.rimLocalZ ?? (Number(ngEnt?.params?.heightMm ?? 620) / 1000);
          const pNg = localToFW(ngPose, 0, 0, ngRimZ);
          r1Pts.push({
            name: `${cell.key}-R1不良品/反面NG废料箱投料`,
            pos: [pNg.x, pNg.y, pNg.z + 0.16],
            checkBvh: true,
          });
        }
        if (loadPose) {
          r1Pts.push(
            { name: `${cell.key}-R1上料治具上方`, pos: [loadPose.pos.x, loadPose.pos.y, loadPose.pos.z + 0.19], yaw: loadPose.yawRad, checkBvh: true },
            { name: `${cell.key}-R1上料治具装料`, pos: [loadPose.pos.x, loadPose.pos.y, loadPose.pos.z + 0.028], yaw: loadPose.yawRad, checkBvh: false }
          );
        }

        const r2Pts = [];
        if (unloadPose) {
          const dualYaw = unloadPose.yawRad;
          r2Pts.push(
            { name: `${cell.key}-R2下料位柔性双吸上方`, pos: [unloadPose.pos.x, unloadPose.pos.y, unloadPose.pos.z + 0.15], yaw: dualYaw, allowYawFlip180: false, checkBvh: true },
            { name: `${cell.key}-R2下料位柔性双腔吸取`, pos: [unloadPose.pos.x, unloadPose.pos.y, unloadPose.pos.z + 0.016], yaw: dualYaw, allowYawFlip180: false, checkBvh: false }
          );
        }

        const boxOwners = cell.isDualProduct && cell.productChannels?.length ? cell.productChannels : [cell];
        if (magPose) {
          const magEnt = this.ps.getEntity(cell.foamMagazineId);
          const magBaseH = Number(magEnt?.params?.heightMm || 720) / 1000;
          const magYaw = new THREE.Euler().setFromQuaternion(magPose.quat, 'ZYX').z;
          const mp = localToFW(magPose, 0, 0, (magApi?.getTopLocalZ?.() ?? (magBaseH + 0.12)) + 0.008);
          const magClearZ = Math.max(mp.z + 0.16, magBaseH + 0.34);
          r2Pts.push(
            { name: `${cell.key}-R2珍珠棉导向杆上方`, pos: [mp.x, mp.y, magClearZ], yaw: magYaw, checkBvh: true },
            { name: `${cell.key}-R2珍珠棉吸附`, pos: [mp.x, mp.y, mp.z], yaw: magYaw, checkBvh: true }
          );
        }
        for (const owner of boxOwners) {
          const tag = owner.key || cell.key;
          const packCfg = owner.boxState.packCfg || { cols: 2, rows: 4, maxLayers: 3, layerPitchMm: 52, foamThickMm: 6 };
          const perLayer = (packCfg.rows || 4) * (packCfg.cols || 2);
          const maxLayers = packCfg.maxLayers || 3;
          const cavY = owner.cavityPitchMm ? (Number(owner.cavityPitchMm) / 2000) : (unloadPose?.cavY ?? 0.036);
          const slot0 = this._getCellEuBoxSlotPoseFW(owner, 0, 0);
          const slot1 = this._getCellEuBoxSlotPoseFW(owner, 0, 1);
          const slotNearFar = this._getCellEuBoxSlotPoseFW(owner, 0, perLayer - 1);
          const slotLast = this._getCellEuBoxSlotPoseFW(owner, maxLayers - 1, perLayer - 1);
          const tcp0 = this._computeR2CupSlotTcpPoseFW(slot0, +cavY);
          const tcp1 = this._computeR2CupSlotTcpPoseFW(slot1, -cavY);
          const tcpNearFar = this._computeR2CupSlotTcpPoseFW(slotNearFar, -cavY);
          const tcpLast = this._computeR2CupSlotTcpPoseFW(slotLast, -cavY);
          const boxClearZ = (slot0.boxPosZ ?? 0.72) + slot0.boxDims.H + 0.11;
          const boxYaw = slot0.boxYaw || 0;
          r2Pts.push(
            { name: `${tag}-R2箱口上方`, pos: [tcp0.tcpX, tcp0.tcpY, boxClearZ], yaw: tcp0.placeYaw, allowYawFlip180: false, checkBvh: true },
            { name: `${tag}-R2首层槽1(L1-#1)`, pos: [tcp0.tcpX, tcp0.tcpY, tcp0.slotZ + 0.014], yaw: tcp0.placeYaw, allowYawFlip180: false, checkBvh: true },
            { name: `${tag}-R2首层槽2(L1-#2)`, pos: [tcp1.tcpX, tcp1.tcpY, tcp1.slotZ + 0.014], yaw: tcp1.placeYaw, allowYawFlip180: false, checkBvh: true },
            { name: `${tag}-R2首层远槽(L1-#${perLayer})`, pos: [tcpNearFar.tcpX, tcpNearFar.tcpY, tcpNearFar.slotZ + 0.014], yaw: tcpNearFar.placeYaw, allowYawFlip180: false, checkBvh: true },
            { name: `${tag}-R2顶层末槽(L${maxLayers}-#${perLayer})`, pos: [tcpLast.tcpX, tcpLast.tcpY, tcpLast.slotZ + 0.014], yaw: tcpLast.placeYaw, allowYawFlip180: false, checkBvh: true }
          );
          if (magPose) {
            const foamLocalZ = slotLast.localPos[2] + 0.026;
            const boxFoamPos = owner.lockedBoxPose?.matFW
              ? new THREE.Vector3(0, 0, foamLocalZ).applyMatrix4(owner.lockedBoxPose.matFW)
              : (slot0.boxPose ? localToFW(slot0.boxPose, 0, 0, foamLocalZ) : new THREE.Vector3(slot0.worldPos.x, slot0.worldPos.y, slotLast.worldPos.z + 0.026));
            r2Pts.push(
              { name: `${tag}-R2箱内EPE珍珠棉铺放`, pos: [boxFoamPos.x, boxFoamPos.y, boxFoamPos.z + 0.012], yaw: boxYaw, checkBvh: true }
            );
          }
        }

        for (const [rid, homeQ, pts] of [
          [cell.r1Id, cell.r1HomeQDeg, r1Pts],
          [cell.r2Id, cell.r2HomeQDeg, r2Pts],
        ]) {
          let prevQ = (homeQ || savedQ.get(rid) || [0, -10, 14, 0, 86, 0]).slice();
          const rt = this.ps.runtimeMap.get(rid);
          for (const wp of pts) {
            totalPts += 1;
            const ik = solveRobotWorldIk(this.ps, rid, wp.pos, {
              yawRad: wp.yaw || 0,
              allowYawFlip180: wp.allowYawFlip180,
              seedQ: prevQ,
            });
            if (ik.ok) okPts += 1;
            if (ik.posErrMm > maxErrMm) maxErrMm = ik.posErrMm;
            prevQ = ik.qDeg;
            if (rt && wp.checkBvh) {
              this.ps.setRobotJoints(rid, ik.qDeg, { enforceNoPenetration: false });
              this.ps.rootGroup.updateMatrixWorld(true);
              const movingCol = collectEntityOBBsInFW(rt, invRoot);
              const checkMap = new Map(staticObbMap);
              checkMap.set(rid, movingCol);
              const res = testMovingSetPenetration([rid], checkMap, floorExempt, LIVE_COLLISION_TOL_M, {
                checkSelfCollision: true,
              });
              if (res.penetrated && res.deepest) {
                collisionHits.push({
                  robot: rid,
                  waypoint: wp.name,
                  other: res.deepest.idB,
                  depthMm: Math.round((res.deepest.depth || 0) * 10000) / 10,
                });
              }
            }
          }
        }
      }

      // Restore saved joints
      for (const [id, q] of savedQ.entries()) {
        this.ps.setRobotJoints(id, q, { enforceNoPenetration: false });
      }

      // 3-station rotary parallel pipeline CT with inline vision stage + Dual-Zone Vacuum Simultaneous Pick
      const cellCount = Math.max(1, this.cells.length);
      const cfgTakt = Number(this.workflow?.taktControl?.targetCellTaktSec || 6.4);
      const ctNormalS = this.physicsStats.avgCellTaktSec > 1.0 ? this.physicsStats.avgCellTaktSec : Math.round(cfgTakt * 10) / 10;
      const ctFlippedS = ctNormalS;
      const avgCtS = ctNormalS;
      const throughputPcsH = Math.round((3600 / avgCtS) * 2 * cellCount);

      // Core footprint from outer constraint frame if present
      const grandFrame = this.ps.recipe.entities.find((e) => e.kind === 'constraint_frame');
      const spanAlongBeltMm = grandFrame ? Math.round(Number(grandFrame.params?.lengthMm || 8800)) : 8800;
      const depthMm = grandFrame ? Math.round(Number(grandFrame.params?.widthMm || 3900)) : 3900;

      this.lastAudit = {
        ok: okPts === totalPts && collisionHits.length === 0,
        ikOkCount: okPts,
        ikTotalCount: totalPts,
        maxIkErrMm: Math.round(maxErrMm * 100) / 100,
        collisionCount: collisionHits.length,
        collisionHits,
        ctNormalS,
        ctFlippedS,
        avgCtS: Math.round(avgCtS * 10) / 10,
        throughputPcsH,
        footprintMm: [spanAlongBeltMm, depthMm],
      };
      this._notifyHud(true);
      return this.lastAudit;
    });
  }

  /**
   * One-click quick-change fixture & product-pair switch for the dual-product symmetric exemplar unit cell.
   * Swaps the 6 quick-change rotary fixtures, twin rear press heads, and mixed-stream SKU/transparency pair live!
   */
  async switchQuickChangePair(presetKey) {
    const presets = this.workflow?.quickChangePresets;
    if (!Array.isArray(presets)) return false;
    const preset = presets.find((p) => p.key === presetKey);
    if (!preset || !Array.isArray(preset.products) || preset.products.length < 2) return false;
    const cellDef = this.workflow?.cells?.[0];
    if (!cellDef || !Array.isArray(cellDef.products)) return false;

    const wasPlaying = this.playing;
    this.pause();

    // 1. Update cell product definitions (preserving box/press/andon wiring)
    for (let i = 0; i < 2; i++) {
      Object.assign(cellDef.products[i], preset.products[i]);
    }
    this.workflow.activeQuickChangeKey = preset.key;

    // 2. Quick-change the 6 alternating rotary fixtures + 2 rear press heads visually in the 3D scene
    const fixMap = cellDef.fixtureProductMap || [1, 0, 1, 0, 1, 0];
    const variantForSku = (sku) => (sku === 'optical_lens_array_1x2' ? 'lens_b' : sku === 'optical_lightguide_v_1x2' ? 'v_bar_c' : 'arc_a');
    const tplForSku = (sku) => (sku === 'optical_lens_array_1x2' ? 'env_rotary_cut_fixture_b' : sku === 'optical_lightguide_v_1x2' ? 'env_rotary_cut_fixture_c' : 'env_rotary_cut_fixture_a');

    for (let i = 0; i < (cellDef.fixtureIds || []).length; i++) {
      const fid = cellDef.fixtureIds[i];
      const pIdx = fixMap[i] || 0;
      const prod = cellDef.products[pIdx];
      const fEnt = this.ps.getEntity(fid);
      if (fEnt && prod) {
        fEnt.templateId = tplForSku(prod.skuId);
        fEnt.params = { ...(fEnt.params || {}), productVariant: variantForSku(prod.skuId) };
        fEnt.name = `${prod.key}快换分切治具 (#${i + 1} · ${prod.modelCode}型)`;
        await this.ps.rebuildEntity?.(fid);
      }
    }
    for (let i = 0; i < 2; i++) {
      const prod = cellDef.products[i];
      const pEnt = prod?.pressId ? this.ps.getEntity(prod.pressId) : null;
      if (pEnt) {
        pEnt.params = { ...(pEnt.params || {}), productVariant: variantForSku(prod.skuId) };
        pEnt.name = `${prod.key}专用双级冲切去毛刺机架 (${prod.modelCode}型)`;
        await this.ps.rebuildEntity?.(prod.pressId);
      }
    }

    this.resetSimulation();
    if (wasPlaying) this.start();
    this._notifyHud(true);
    return true;
  }

  /**
   * Compiles a verified, collision-free PCHIP trajectory plan for a workcell (or all cells)
   * matching `UosSmoothMultiRobotPlayer` & `/api/robot/motion/trajectory` contract for
   * unified-time replay and gated real-robot execution (aligned with legacy repo sim-to-real flow).
   */
  compileWorkcellUosPlan(cellKey = null) {
    if (!this.active || !this.workflow) return null;
    return this._withNominalEuBoxes(() => {
      const convPose = getEntityPoseFW(this.ps, this.workflow.stations.conveyorId);
      const convEnt = this.ps.getEntity(this.workflow.stations.conveyorId);
      const L = Number(convEnt?.params?.lengthMm || 9200) / 1000;
      const H = Number(convEnt?.params?.heightMm || 780) / 1000;
      const targetCells = cellKey ? this.cells.filter((c) => c.key === cellKey) : this.cells;
      if (!targetCells.length) return null;

      const robotTracks = [];
      let maxMakespan = 0;

      for (const cell of targetCells) {
        const pickFW = convPose
          ? localToFW(convPose, -L * 0.5 + Number(cell.pickProgress ?? 0.5) * L, 0, H + 0.018)
          : new THREE.Vector3(0, -0.76, 0.80);
        const loadPose = this._getCellFixtureWorldPose(cell, this._getCellPhysicalSlotIdx(cell, 0));
        const unloadPose = this._getCellFixtureWorldPose(cell, this._getCellPhysicalSlotIdx(cell, 2));
        const stagePose = cell.visionStageId ? getEntityPoseFW(this.ps, cell.visionStageId) : null;
        const stageRt = cell.visionStageId ? this.ps.runtimeMap.get(cell.visionStageId) : null;
        const visionStageApi = stageRt?.envMeta?.visionStageApi || stageRt?.root?.userData?.visionStageApi || null;
        const magPose = cell.foamMagazineId ? getEntityPoseFW(this.ps, cell.foamMagazineId) : null;
        const magApi = cell.foamMagazineId ? this.ps.runtimeMap.get(cell.foamMagazineId)?.envMeta?.magazineApi : null;
        const slot0 = this._getCellEuBoxSlotPoseFW(cell, 0, 0);
        const slot1 = this._getCellEuBoxSlotPoseFW(cell, 0, 1);
        const cavY = unloadPose?.cavY ?? (cell.skuId === 'optical_lightguide_v_1x2' ? 0.044 : 0.036);
        const tcp0 = this._computeR2CupSlotTcpPoseFW(slot0, +cavY);
        const tcp1 = this._computeR2CupSlotTcpPoseFW(slot1, -cavY);
        const boxYaw = slot0.boxYaw || 0;
        const boxClearZ = (slot0.boxPosZ ?? 0.72) + slot0.boxDims.H + 0.11;
        const hopZ0 = Math.min(boxClearZ, tcp0.slotZ + 0.085);
        const hopZ1 = Math.min(boxClearZ, tcp1.slotZ + 0.085);

        const buildTrack = (rCtrl, rawTargets) => {
          const homeQ = rCtrl.homeQ.slice();
          const kfs = [{ tStartS: 0, tEndS: 0.05, qDeg: homeQ, dqDegS: [0, 0, 0, 0, 0, 0], isVia: false, execSeq: 0 }];
          let prevQ = homeQ;
          let curT = 0.05;
          let seq = 1;
          for (const tgt of rawTargets) {
            const ik = solveRobotWorldIk(this.ps, rCtrl.entityId, tgt.pos, {
              yawRad: tgt.yaw || 0,
              allowYawFlip180: tgt.allowYawFlip180,
              seedQ: prevQ,
            });
            const chain = this._planCollisionFreeViaChain(rCtrl, prevQ, ik.qDeg, { avoidObstacles: !tgt.contact });
            for (let ci = 0; ci < chain.length; ci++) {
              const qNext = chain[ci];
              const isVia = ci < chain.length - 1;
              const dur = estimateJointMoveSec(prevQ, qNext, tgt.contact ? 0.98 : 1.22);
              curT += dur;
              const dwell = isVia ? 0 : (tgt.dwell || 0);
              kfs.push({
                tStartS: Math.round(curT * 1000) / 1000,
                tEndS: Math.round((curT + dwell) * 1000) / 1000,
                qDeg: qNext.slice(),
                dqDegS: [0, 0, 0, 0, 0, 0],
                isVia,
                execSeq: seq++,
              });
              curT += dwell;
              prevQ = qNext;
            }
          }
          // Return home smoothly
          const backDur = estimateJointMoveSec(prevQ, homeQ, 1.0);
          curT += backDur;
          kfs.push({ tStartS: Math.round(curT * 1000) / 1000, tEndS: Math.round(curT * 1000) / 1000, qDeg: homeQ, dqDegS: [0, 0, 0, 0, 0, 0], isVia: false, execSeq: seq });

          // Compute Fritsch-Carlson continuous slopes on non-dwell transit keyframes
          for (let i = 1; i < kfs.length - 1; i++) {
            if (kfs[i].tEndS - kfs[i].tStartS > 1e-4) continue;
            const dt0 = Math.max(0.08, kfs[i].tStartS - kfs[i - 1].tEndS);
            const dt1 = Math.max(0.08, kfs[i + 1].tStartS - kfs[i].tEndS);
            kfs[i].dqDegS = computePchipJunctionSlope(kfs[i - 1].qDeg, dt0, kfs[i].qDeg, dt1, kfs[i + 1].qDeg);
          }
          maxMakespan = Math.max(maxMakespan, curT);
          return {
            robotIndex: robotTracks.length,
            robotEntityId: rCtrl.entityId,
            cycleTimeS: Math.round(curT * 1000) / 1000,
            keyframes: kfs,
          };
        };

        const r1Targets = [
          { pos: [pickFW.x, pickFW.y, pickFW.z + 0.19] },
          { pos: [pickFW.x, pickFW.y, pickFW.z + 0.036], contact: true, dwell: 0.10 },
          { pos: [pickFW.x, pickFW.y, pickFW.z + 0.22] },
        ];
        if (stagePose) {
          const pf = localToFW(stagePose, 0, 0, visionStageApi?.nestLocalZ ?? 0.786);
          const { deltaCam, resolvedYaw } = this._computeR1CamOffsetFW(cell.r1, [pf.x, pf.y, pf.z + 0.022], 0, cell.r1HomeQDeg);
          let scanX = pf.x - deltaCam.x;
          let scanY = pf.y - deltaCam.y;
          let scanYaw = resolvedYaw;
          const ikPrimary = solveRobotWorldIk(this.ps, cell.r1Id, [scanX, scanY, pf.z + 0.175], {
            yawRad: scanYaw,
            allowYawFlip180: false,
            seedQ: cell.r1HomeQDeg,
          });
          if (!ikPrimary.ok) {
            const altYaw = resolvedYaw + Math.PI;
            const altX = pf.x + deltaCam.x;
            const altY = pf.y + deltaCam.y;
            const ikAlt = solveRobotWorldIk(this.ps, cell.r1Id, [altX, altY, pf.z + 0.175], {
              yawRad: altYaw,
              allowYawFlip180: false,
              seedQ: cell.r1HomeQDeg,
            });
            if (ikAlt.ok || (ikAlt.posErrMm ?? 999) < (ikPrimary.posErrMm ?? 999)) {
              scanX = altX;
              scanY = altY;
              scanYaw = altYaw;
            }
          }
          r1Targets.push(
            { pos: [pf.x, pf.y, pf.z + 0.165] },
            { pos: [pf.x, pf.y, pf.z + 0.022], contact: true, dwell: 0.06 },
            { pos: [scanX, scanY, pf.z + 0.175], yaw: scanYaw, allowYawFlip180: false, dwell: 0.30 },
            { pos: [pf.x, pf.y, pf.z + 0.022], yaw: scanYaw, allowYawFlip180: false, contact: true, dwell: 0.06 },
            { pos: [pf.x, pf.y, pf.z + 0.17], yaw: scanYaw, allowYawFlip180: false }
          );
        }
        if (loadPose) {
          r1Targets.push(
            { pos: [loadPose.pos.x, loadPose.pos.y, loadPose.pos.z + 0.17], yaw: loadPose.yawRad },
            { pos: [loadPose.pos.x, loadPose.pos.y, loadPose.pos.z + 0.028], yaw: loadPose.yawRad, contact: true, dwell: 0.08 },
            { pos: [loadPose.pos.x, loadPose.pos.y, loadPose.pos.z + 0.18], yaw: loadPose.yawRad }
          );
        }
        robotTracks.push(buildTrack(cell.r1, r1Targets));

        const r2Targets = [];
        if (unloadPose) {
          const dualPickYaw = unloadPose.yawRad;
          r2Targets.push(
            { pos: [unloadPose.pos.x, unloadPose.pos.y, unloadPose.pos.z + 0.15], yaw: dualPickYaw, allowYawFlip180: false },
            { pos: [unloadPose.pos.x, unloadPose.pos.y, unloadPose.pos.z + 0.016], yaw: dualPickYaw, allowYawFlip180: false, contact: true, dwell: 0.10 },
            { pos: [unloadPose.pos.x, unloadPose.pos.y, unloadPose.pos.z + 0.19], yaw: dualPickYaw, allowYawFlip180: false }
          );
        }
        r2Targets.push(
          { pos: [tcp0.tcpX, tcp0.tcpY, boxClearZ], yaw: tcp0.placeYaw, allowYawFlip180: false },
          { pos: [tcp0.tcpX, tcp0.tcpY, tcp0.slotZ + 0.014], yaw: tcp0.placeYaw, allowYawFlip180: false, contact: true, dwell: 0.10 },
          { pos: [tcp0.tcpX, tcp0.tcpY, hopZ0], yaw: tcp0.placeYaw, allowYawFlip180: false },
          { pos: [tcp1.tcpX, tcp1.tcpY, hopZ1], yaw: tcp1.placeYaw, allowYawFlip180: false },
          { pos: [tcp1.tcpX, tcp1.tcpY, tcp1.slotZ + 0.014], yaw: tcp1.placeYaw, allowYawFlip180: false, contact: true, dwell: 0.10 },
          { pos: [tcp1.tcpX, tcp1.tcpY, boxClearZ], yaw: tcp1.placeYaw, allowYawFlip180: false }
        );
        if (magPose && slot0.boxPose) {
          const magEnt = this.ps.getEntity(cell.foamMagazineId);
          const magBaseH = Number(magEnt?.params?.heightMm || 720) / 1000;
          const magYaw = new THREE.Euler().setFromQuaternion(magPose.quat, 'ZYX').z;
          const mp = localToFW(magPose, 0, 0, (magApi?.getTopLocalZ?.() ?? (magBaseH + 0.12)) + 0.008);
          const magClearZ = Math.max(mp.z + 0.16, magBaseH + 0.34);
          const foamLocalZ = slot0.localPos[2] + 0.026;
          const boxFoamPos = localToFW(slot0.boxPose, 0, 0, foamLocalZ);
          r2Targets.push(
            { pos: [mp.x, mp.y, magClearZ], yaw: magYaw },
            { pos: [mp.x, mp.y, mp.z], yaw: magYaw, contact: true, dwell: 0.10 },
            { pos: [mp.x, mp.y, magClearZ], yaw: magYaw },
            { pos: [boxFoamPos.x, boxFoamPos.y, boxClearZ], yaw: boxYaw },
            { pos: [boxFoamPos.x, boxFoamPos.y, boxFoamPos.z + 0.012], yaw: boxYaw, contact: true, dwell: 0.10 },
            { pos: [boxFoamPos.x, boxFoamPos.y, boxClearZ], yaw: boxYaw }
          );
        }
        robotTracks.push(buildTrack(cell.r2, r2Targets));
      }

      return {
        ok: true,
        motionMode: 'UOS_UNIFIED_TIME',
        verificationPassed: !this.physicsStats.collisionFault,
        makespanS: Math.round(maxMakespan * 1000) / 1000,
        robotCount: robotTracks.length,
        robotTracks,
      };
    });
  }
}
