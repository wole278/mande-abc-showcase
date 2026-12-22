import * as THREE from '../vendor/three/build/three.module.js';

const DEG2RAD = Math.PI / 180;

function cross3(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

function rodriguesMat(axis, rad) {
  const [ux, uy, uz] = axis;
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  const omc = 1 - c;
  return [
    [c + ux * ux * omc, ux * uy * omc - uz * s, ux * uz * omc + uy * s],
    [uy * ux * omc + uz * s, c + uy * uy * omc, uy * uz * omc - ux * s],
    [uz * ux * omc - uy * s, uz * uy * omc + ux * s, c + uz * uz * omc],
  ];
}

function matMulVec(m, v) {
  return [
    m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
    m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
    m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
  ];
}

function matMulMat(a, b) {
  const out = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
    }
  }
  return out;
}

function det3x3(m) {
  return (
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
    m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
    m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
  );
}

/**
 * Evaluates single-robot "身前三尺" PostureCell metrics (identical math to C++20 SolveWorldForwardKinematics).
 * Runs locally at 60fps for smooth visual feedback, and can be cross-checked via `/api/kinematics/fk-world`.
 */
export function evaluatePostureCellLocal(robotSpec, qDeg, tcpOffsetM = [0, 0, 0]) {
  const links = robotSpec.links;
  let r = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  let p = [0, 0, 0];
  const origins = [];
  const axes = [];
  let minMarginDeg = 999;
  let inLimits = true;

  for (let i = 0; i < 6; i++) {
    const cfg = links[i + 1];
    const q = Number(qDeg?.[i] || 0);
    const [lo, hi] = cfg.limitDeg;
    const margin = Math.min(q - lo, hi - q);
    if (margin < minMarginDeg) minMarginDeg = margin;
    if (margin < 0) inLimits = false;

    const dp = matMulVec(r, cfg.parentXyz);
    p = [p[0] + dp[0], p[1] + dp[1], p[2] + dp[2]];
    origins.push(p.slice());
    axes.push(matMulVec(r, cfg.axis));
    r = matMulMat(r, rodriguesMat(cfg.axis, q * DEG2RAD));
  }

  const tcpDelta = matMulVec(r, tcpOffsetM);
  const tcpLocal = [p[0] + tcpDelta[0], p[1] + tcpDelta[1], p[2] + tcpDelta[2]];

  const jjt = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let k = 0; k < 6; k++) {
    const rv = [tcpLocal[0] - origins[k][0], tcpLocal[1] - origins[k][1], tcpLocal[2] - origins[k][2]];
    const col = cross3(axes[k], rv);
    for (let row = 0; row < 3; row++) {
      for (let c = 0; c < 3; c++) {
        jjt[row][c] += col[row] * col[c];
      }
    }
  }
  const det = det3x3(jjt);
  const maxReachM = (robotSpec.maxReachMm || 917) / 1000;
  const normScale = 0.42 * maxReachM * maxReachM * maxReachM;
  const manipulability = Math.min(1.0, det > 0 ? Math.sqrt(det) / normScale : 0);

  const sh = origins[1] || links[2].parentXyz;
  const dx = tcpLocal[0] - sh[0];
  const dy = tcpLocal[1] - sh[1];
  const dz = tcpLocal[2] - sh[2];
  const reachRatio = Math.hypot(dx, dy, dz) / maxReachM;

  let zone = 'caution';
  if (!inLimits || reachRatio > 0.94 || reachRatio < 0.14 || manipulability < 0.08) {
    zone = 'danger';
  } else if (minMarginDeg >= 10 && reachRatio >= 0.25 && reachRatio <= 0.80 && manipulability >= 0.22) {
    zone = 'golden';
  }

  return {
    flangeLocalM: p,
    tcpLocalM: tcpLocal,
    manipulability: Math.round(manipulability * 1000) / 1000,
    minJointMarginDeg: Math.round(minMarginDeg * 10) / 10,
    reachRatio: Math.round(reachRatio * 1000) / 1000,
    inLimits,
    zone,
  };
}

/**
 * 3D "身前三尺" Comfort Zone Envelope (PostureCell_i) attached to each robot's base frame F_Bi.
 * Visualizes:
 *   - Golden comfort workspace shell (green, 0.30R..0.80R)
 *   - Outer maximum reach boundary dome (red/amber wireframe, 0.94R)
 *   - Inner shoulder singularity blind column (amber/red cylinder, 0.15R)
 *   - Real-time TCP zone beacon (green / yellow / red)
 */
export class PostureCellVisual {
  constructor(robotSpec) {
    this.robotSpec = robotSpec;
    this.group = new THREE.Group();
    this.group.name = `posture_cell_${robotSpec.id}`;

    const R = (robotSpec.maxReachMm || 917) / 1000;
    const sh = robotSpec.links[2].parentXyz;
    const center = new THREE.Vector3(sh[0], sh[1], sh[2]);

    // 1. Golden comfort front-hemisphere shell ("身前三尺"黄金舒适区, 0.78 R)
    this.goldenMat = new THREE.MeshBasicMaterial({
      color: 0x34d399,
      transparent: true,
      opacity: 0.11,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const goldenGeo = new THREE.SphereGeometry(R * 0.78, 28, 18, -Math.PI * 0.65, Math.PI * 1.3, 0.15, Math.PI * 0.72);
    // SphereGeometry is Y-up; rotate so polar axis aligns with Z-up and front faces +X
    goldenGeo.rotateX(Math.PI / 2);
    const goldenShell = new THREE.Mesh(goldenGeo, this.goldenMat);
    goldenShell.position.copy(center);
    this.group.add(goldenShell);

    // Golden comfort equatorial ring
    const ringPts = [];
    for (let i = 0; i <= 48; i++) {
      const a = (i / 48) * Math.PI * 2;
      ringPts.push(new THREE.Vector3(center.x + Math.cos(a) * R * 0.78, center.y + Math.sin(a) * R * 0.78, center.z));
    }
    this.goldenRingMat = new THREE.LineBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.6 });
    this.group.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(ringPts), this.goldenRingMat));

    // 2. Outer max-reach caution/redline boundary wireframe (0.94 R)
    const outerGeo = new THREE.SphereGeometry(R * 0.94, 20, 12);
    outerGeo.rotateX(Math.PI / 2);
    this.outerWire = new THREE.Mesh(
      outerGeo,
      new THREE.MeshBasicMaterial({
        color: 0xfacc15,
        wireframe: true,
        transparent: true,
        opacity: 0.11,
        depthWrite: false,
      })
    );
    this.outerWire.position.copy(center);
    this.group.add(this.outerWire);

    // 3. Inner singularity blind cylinder around J1 axis (0.15 R)
    const singGeo = new THREE.CylinderGeometry(R * 0.15, R * 0.15, R * 1.15, 20, 1, true);
    singGeo.rotateX(Math.PI / 2);
    const singMesh = new THREE.Mesh(
      singGeo,
      new THREE.MeshBasicMaterial({
        color: 0xef4444,
        transparent: true,
        opacity: 0.13,
        side: THREE.DoubleSide,
        depthWrite: false,
      })
    );
    singMesh.position.set(0, 0, center.z);
    this.group.add(singMesh);

    // 4. Real-time TCP Posture Beacon
    this.beaconMat = new THREE.MeshBasicMaterial({
      color: 0x34d399,
      transparent: true,
      opacity: 0.72,
      depthTest: false,
    });
    this.beacon = new THREE.Mesh(new THREE.SphereGeometry(Math.max(0.024, R * 0.032), 16, 12), this.beaconMat);
    this.beacon.renderOrder = 22;
    this.group.add(this.beacon);
  }

  updateFromMetrics(metrics) {
    if (!metrics) return;
    const [tx, ty, tz] = metrics.tcpLocalM;
    this.beacon.position.set(tx, ty, tz);

    if (metrics.zone === 'golden') {
      this.beaconMat.color.setHex(0x34d399);
      this.goldenMat.color.setHex(0x34d399);
      this.goldenRingMat.color.setHex(0x34d399);
      this.goldenMat.opacity = 0.12;
    } else if (metrics.zone === 'caution') {
      this.beaconMat.color.setHex(0xfacc15);
      this.goldenMat.color.setHex(0xfacc15);
      this.goldenRingMat.color.setHex(0xfacc15);
      this.goldenMat.opacity = 0.14;
    } else {
      this.beaconMat.color.setHex(0xef4444);
      this.goldenMat.color.setHex(0xef4444);
      this.goldenRingMat.color.setHex(0xef4444);
      this.goldenMat.opacity = 0.18;
    }
  }
}
