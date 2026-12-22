import * as THREE from '../vendor/three/build/three.module.js';

/**
 * JiShen-PIADP Unified Physical Anti-Penetration Engine (PhysicsGuard)
 *
 * Enforces strict zero physical penetration based on ACTUAL SOLID MESH GEOMETRY
 * (never material opacity thresholds, and never final bounding-box approximations):
 *  - Explicit Physical Role Tagging:
 *      * `physicalRole === 'solid'` (default for physical CAD/structural meshes, including
 *        transparent glass/polycarbonate guards) participates in collision.
 *      * `physicalRole === 'visual_effect'` (FOV frustums, focus planes, laser beams,
 *        spray plumes, weld arcs, TCP markers, posture cells, safety scan floor sectors)
 *        NEVER participates in physical interference calculations.
 *  - Two-Phase Exact Interference Detection:
 *      * Broad-Phase: Entity AABB -> Mesh OBB 15-axis SAT (mathematical zero-false-negative cull)
 *      * Narrow-Phase: Cached per-geometry Local Triangle BVH -> Dual-BVH traversal ->
 *        Exact 3D Triangle-Triangle proper penetration (Möller interval + plane-crossing depth > CONTACT_EPS_M)
 *  - Exact Vertex-Level Support/Floor Clearance:
 *      * Uses BVH branch-and-bound lowest-vertex query in reference frame (eliminates rotated OBB sag).
 */

export const CONTACT_EPS_M = 0.0005; // 0.5 mm flush-contact tolerance
export const FLOOR_Z_M = 0.0;
export const PHYSICAL_ROLE = Object.freeze({
  SOLID: 'solid',
  VISUAL_EFFECT: 'visual_effect',
});

const THIN_PANEL_MIN_HALF_M = 0.0004;
const BVH_LEAF_SIZE = 6;
const MAX_CONFIRMED_TRI_HITS = 128;

const _matFW = new THREE.Matrix4();
const _matBA = new THREE.Matrix4();
const _vCenter = new THREE.Vector3();
const _vExt = new THREE.Vector3();
const _vAxisX = new THREE.Vector3();
const _vAxisY = new THREE.Vector3();
const _vAxisZ = new THREE.Vector3();
const _vDiff = new THREE.Vector3();
const _vCross = new THREE.Vector3();

/**
 * Explicitly marks a Three.js object (and its descendants) as a non-physical visual effect
 * so it can NEVER participate in physical collision or support-surface calculations.
 */
export function markVisualEffect(obj) {
  if (!obj) return obj;
  obj.userData.physicalRole = PHYSICAL_ROLE.VISUAL_EFFECT;
  obj.userData.isNonCollidableVisual = true;
  if (typeof obj.traverse === 'function') {
    obj.traverse((child) => {
      child.userData.physicalRole = PHYSICAL_ROLE.VISUAL_EFFECT;
      child.userData.isNonCollidableVisual = true;
    });
  }
  return obj;
}

function _isVisualEffectObject(obj) {
  if (!obj) return true;
  if (obj.userData?.physicalRole === PHYSICAL_ROLE.VISUAL_EFFECT) return true;
  if (obj.userData?.isNonCollidableVisual === true) return true;
  if (obj.userData?.isToolVfx === true) return true;
  if (
    obj.name &&
    (obj.name.startsWith('task_overlay_') ||
      obj.name === 'posture_cell_visual' ||
      obj.name.endsWith('_vfx'))
  ) {
    return true;
  }
  return false;
}

/**
 * Strict label-driven solid eligibility check (ZERO material opacity/transparency heuristics).
 * Transparent solid parts (e.g. polycarbonate doors, glass windows) remain collidable solids;
 * visual effects (e.g. FOV cones, laser sheets, TCP dots) are excluded strictly by role tag.
 */
export function isPhysicalSolidObject(obj, stopAt) {
  let cur = obj;
  while (cur && cur !== stopAt) {
    if (!cur.visible || _isVisualEffectObject(cur)) return false;
    cur = cur.parent;
  }
  return cur ? cur.visible && !_isVisualEffectObject(cur) : true;
}

const _GENERIC_NODE_NAMES = new Set([
  '',
  'scene',
  'root',
  'rootnode',
  'group',
  'mesh',
  'tool_flange_align',
  'robot_base_link_frame',
]);

function _resolvePartName(obj, stopAt) {
  let cur = obj;
  let fallback = '';
  while (cur && cur !== stopAt) {
    const label = typeof cur.userData?.partLabel === 'string' ? cur.userData.partLabel.trim() : '';
    if (label) return label;
    const raw = typeof cur.name === 'string' ? cur.name.trim() : '';
    const lower = raw.toLowerCase();
    if (raw && !_GENERIC_NODE_NAMES.has(lower)) {
      if (!/^(mesh|object|node|geometry|primitive)[_\-\s]?\d*$/i.test(raw)) {
        return raw;
      }
      if (!fallback) fallback = raw;
    }
    cur = cur.parent;
  }
  return fallback;
}

function _resolveSelfCollisionGroup(obj, stopAt) {
  let cur = obj;
  while (cur && cur !== stopAt) {
    const g = cur.userData?.selfCollisionGroup;
    if (typeof g === 'number' && Number.isFinite(g)) return g;
    cur = cur.parent;
  }
  return null;
}

/**
 * Determines whether two solid meshes belonging to the SAME articulated entity
 * (e.g. a 6-axis serial arm OR a 23-DoF branching tree humanoid)
 * must be checked for physical self-penetration.
 */
export function shouldTestSelfCollisionPair(gA, gB, exemptPairs = null) {
  if (gA === null || gB === null) return false;
  const lo = gA < gB ? gA : gB;
  const hi = gA < gB ? gB : gA;
  if (lo === hi) return false;
  // Branching tree robots (e.g. YanShi01 23-DoF humanoid) supply exact kinematic graph exemptions
  if (exemptPairs instanceof Set) {
    return !exemptPairs.has(`${lo}:${hi}`);
  }
  // Serial 6-axis industrial arm: immediate kinematic neighbors sharing a joint/flange bearing
  if (hi - lo <= 1) return false;
  // Thin J6 flange wafer (group 6): link5(5)-vs-tool(7) and link4(4)-vs-link6(6)
  // are structurally coupled across J6/J5 mechanical hard stops; tool(7) vs link4(4) IS checked.
  if ((lo === 5 && hi === 7) || (lo === 4 && hi === 6)) return false;
  return true;
}

/* ==================== Cached Local Triangle BVH ==================== */

/**
 * Builds (once) and caches a compact flat binary AABB-BVH in geometry local space.
 * Motion/transforms never require rebuilding the BVH.
 */
export function getOrBuildTriBVH(geometry) {
  if (!geometry) return null;
  if (geometry.userData && geometry.userData._piadpTriBvh) {
    return geometry.userData._piadpTriBvh;
  }
  const posAttr = geometry.attributes?.position;
  if (!posAttr || posAttr.count < 3) return null;

  const indexAttr = geometry.index;
  const rawTriCount = indexAttr ? Math.floor(indexAttr.count / 3) : Math.floor(posAttr.count / 3);
  if (rawTriCount <= 0) return null;

  const triVerts = new Float32Array(rawTriCount * 9);
  const triBounds = new Float32Array(rawTriCount * 6);
  const triCentroids = new Float32Array(rawTriCount * 3);
  let triCount = 0;

  for (let t = 0; t < rawTriCount; t++) {
    const i0 = indexAttr ? indexAttr.getX(t * 3) : t * 3;
    const i1 = indexAttr ? indexAttr.getX(t * 3 + 1) : t * 3 + 1;
    const i2 = indexAttr ? indexAttr.getX(t * 3 + 2) : t * 3 + 2;

    const ax = posAttr.getX(i0), ay = posAttr.getY(i0), az = posAttr.getZ(i0);
    const bx = posAttr.getX(i1), by = posAttr.getY(i1), bz = posAttr.getZ(i1);
    const cx = posAttr.getX(i2), cy = posAttr.getY(i2), cz = posAttr.getZ(i2);

    // Skip degenerate zero-area triangles
    const e1x = bx - ax, e1y = by - ay, e1z = bz - az;
    const e2x = cx - ax, e2y = cy - ay, e2z = cz - az;
    const nx = e1y * e2z - e1z * e2y;
    const ny = e1z * e2x - e1x * e2z;
    const nz = e1x * e2y - e1y * e2x;
    if (nx * nx + ny * ny + nz * nz < 1e-18) continue;

    const vOff = triCount * 9;
    triVerts[vOff] = ax;     triVerts[vOff + 1] = ay; triVerts[vOff + 2] = az;
    triVerts[vOff + 3] = bx; triVerts[vOff + 4] = by; triVerts[vOff + 5] = bz;
    triVerts[vOff + 6] = cx; triVerts[vOff + 7] = cy; triVerts[vOff + 8] = cz;

    const bOff = triCount * 6;
    triBounds[bOff]     = Math.min(ax, bx, cx);
    triBounds[bOff + 1] = Math.min(ay, by, cy);
    triBounds[bOff + 2] = Math.min(az, bz, cz);
    triBounds[bOff + 3] = Math.max(ax, bx, cx);
    triBounds[bOff + 4] = Math.max(ay, by, cy);
    triBounds[bOff + 5] = Math.max(az, bz, cz);

    const cOff = triCount * 3;
    triCentroids[cOff]     = (ax + bx + cx) * (1 / 3);
    triCentroids[cOff + 1] = (ay + by + cy) * (1 / 3);
    triCentroids[cOff + 2] = (az + bz + cz) * (1 / 3);
    triCount++;
  }

  if (triCount === 0) return null;

  const triOrder = new Int32Array(triCount);
  for (let i = 0; i < triCount; i++) triOrder[i] = i;

  const maxNodes = Math.max(1, triCount * 2);
  const nodesMin = new Float32Array(maxNodes * 3);
  const nodesMax = new Float32Array(maxNodes * 3);
  const nodeLeft = new Int32Array(maxNodes);  // >= 0: left child index; < 0: -(start + 1) leaf
  const nodeRight = new Int32Array(maxNodes); // >= 0: right child index (internal) or tri count (leaf)
  let nodeCount = 0;

  const buildNode = (start, end) => {
    const idx = nodeCount++;
    let minX = Infinity, minY = Infinity, minZ = Infinity;
    let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
    let cMinX = Infinity, cMinY = Infinity, cMinZ = Infinity;
    let cMaxX = -Infinity, cMaxY = -Infinity, cMaxZ = -Infinity;

    for (let i = start; i < end; i++) {
      const ti = triOrder[i];
      const bOff = ti * 6;
      if (triBounds[bOff] < minX) minX = triBounds[bOff];
      if (triBounds[bOff + 1] < minY) minY = triBounds[bOff + 1];
      if (triBounds[bOff + 2] < minZ) minZ = triBounds[bOff + 2];
      if (triBounds[bOff + 3] > maxX) maxX = triBounds[bOff + 3];
      if (triBounds[bOff + 4] > maxY) maxY = triBounds[bOff + 4];
      if (triBounds[bOff + 5] > maxZ) maxZ = triBounds[bOff + 5];

      const cOff = ti * 3;
      const cx = triCentroids[cOff], cy = triCentroids[cOff + 1], cz = triCentroids[cOff + 2];
      if (cx < cMinX) cMinX = cx; if (cx > cMaxX) cMaxX = cx;
      if (cy < cMinY) cMinY = cy; if (cy > cMaxY) cMaxY = cy;
      if (cz < cMinZ) cMinZ = cz; if (cz > cMaxZ) cMaxZ = cz;
    }

    const nOff = idx * 3;
    nodesMin[nOff] = minX; nodesMin[nOff + 1] = minY; nodesMin[nOff + 2] = minZ;
    nodesMax[nOff] = maxX; nodesMax[nOff + 1] = maxY; nodesMax[nOff + 2] = maxZ;

    const count = end - start;
    if (count <= BVH_LEAF_SIZE) {
      nodeLeft[idx] = -(start + 1);
      nodeRight[idx] = count;
      return idx;
    }

    const sx = cMaxX - cMinX;
    const sy = cMaxY - cMinY;
    const sz = cMaxZ - cMinZ;
    let axis = 0;
    let span = sx;
    if (sy > span) { axis = 1; span = sy; }
    if (sz > span) { axis = 2; span = sz; }

    let mid = start + (count >> 1);
    if (span > 1e-7) {
      const pivot = (axis === 0 ? (cMinX + cMaxX) : axis === 1 ? (cMinY + cMaxY) : (cMinZ + cMaxZ)) * 0.5;
      let i = start;
      let j = end - 1;
      while (i <= j) {
        if (triCentroids[triOrder[i] * 3 + axis] < pivot) {
          i++;
        } else {
          const tmp = triOrder[i];
          triOrder[i] = triOrder[j];
          triOrder[j] = tmp;
          j--;
        }
      }
      if (i > start && i < end) mid = i;
    }

    nodeLeft[idx] = buildNode(start, mid);
    nodeRight[idx] = buildNode(mid, end);
    return idx;
  };

  buildNode(0, triCount);

  const bvh = {
    triCount,
    triVerts: triVerts.subarray(0, triCount * 9),
    triOrder,
    nodeCount,
    nodesMin: nodesMin.subarray(0, nodeCount * 3),
    nodesMax: nodesMax.subarray(0, nodeCount * 3),
    nodeLeft: nodeLeft.subarray(0, nodeCount),
    nodeRight: nodeRight.subarray(0, nodeCount),
  };

  if (!geometry.userData) geometry.userData = {};
  geometry.userData._piadpTriBvh = bvh;
  return bvh;
}

/**
 * Exact lowest vertex Z of a mesh in the frame defined by `matRef` using BVH branch-and-bound.
 * Avoids the artificial downward overhang of rotated OBB corners on curved/angled CAD parts.
 */
function _computeExactMinZFromBVH(bvh, matRef) {
  if (!bvh || bvh.nodeCount === 0) return Infinity;
  const e = matRef.elements;
  // World Z = e[2]*x + e[6]*y + e[10]*z + e[14]
  const zx = e[2], zy = e[6], zz = e[10], zt = e[14];
  const nodesMin = bvh.nodesMin;
  const nodesMax = bvh.nodesMax;
  const nodeLeft = bvh.nodeLeft;
  const nodeRight = bvh.nodeRight;
  const triOrder = bvh.triOrder;
  const triVerts = bvh.triVerts;

  const nodeLowerBoundZ = (idx) => {
    const o = idx * 3;
    return (
      (zx >= 0 ? nodesMin[o] : nodesMax[o]) * zx +
      (zy >= 0 ? nodesMin[o + 1] : nodesMax[o + 1]) * zy +
      (zz >= 0 ? nodesMin[o + 2] : nodesMax[o + 2]) * zz +
      zt
    );
  };

  let bestZ = Infinity;
  const stack = [0];
  while (stack.length > 0) {
    const idx = stack.pop();
    if (nodeLowerBoundZ(idx) >= bestZ) continue;
    const left = nodeLeft[idx];
    if (left < 0) {
      const start = -(left + 1);
      const count = nodeRight[idx];
      for (let i = 0; i < count; i++) {
        const vOff = triOrder[start + i] * 9;
        for (let k = 0; k < 9; k += 3) {
          const z = zx * triVerts[vOff + k] + zy * triVerts[vOff + k + 1] + zz * triVerts[vOff + k + 2] + zt;
          if (z < bestZ) bestZ = z;
        }
      }
    } else {
      const right = nodeRight[idx];
      const lbL = nodeLowerBoundZ(left);
      const lbR = nodeLowerBoundZ(right);
      // Push farther child first so closer child pops first (tighter pruning)
      if (lbL <= lbR) {
        if (lbR < bestZ) stack.push(right);
        if (lbL < bestZ) stack.push(left);
      } else {
        if (lbL < bestZ) stack.push(left);
        if (lbR < bestZ) stack.push(right);
      }
    }
  }
  return bestZ;
}

/**
 * Extracts all PHYSICAL SOLID meshes belonging strictly to `rt.entity.id` in reference frame
 * (`invRootMatrix`), binding each mesh to its cached exact local Triangle BVH plus broad-phase OBB.
 */
export function collectEntityOBBsInFW(rt, invRootMatrix) {
  const obbs = [];
  const entityMin = new THREE.Vector3(Infinity, Infinity, Infinity);
  const entityMax = new THREE.Vector3(-Infinity, -Infinity, -Infinity);
  let exactMinZ = Infinity;

  if (!rt || !rt.root) {
    return {
      entityId: rt?.entity?.id || '',
      obbs,
      aabbMin: entityMin,
      aabbMax: entityMax,
      exactMinZ: Infinity,
      empty: true,
    };
  }

  const targetId = rt.entity.id;
  let hasSelfGroups = false;

  rt.root.traverse((obj) => {
    if (!obj.isMesh) return;
    if (obj.userData?.sceneEntityId !== targetId) return;
    if (!isPhysicalSolidObject(obj, rt.root)) return;

    const geom = obj.geometry;
    if (!geom) return;
    const triBvh = getOrBuildTriBVH(geom);
    if (!triBvh) return;

    if (!geom.boundingBox) {
      geom.computeBoundingBox();
    }
    const bb = geom.boundingBox;
    if (!bb || bb.isEmpty()) return;

    bb.getCenter(_vCenter);
    bb.getSize(_vExt).multiplyScalar(0.5);
    if (_vExt.x < 1e-5 && _vExt.y < 1e-5 && _vExt.z < 1e-5) return;

    _matFW.multiplyMatrices(invRootMatrix, obj.matrixWorld);
    _matFW.extractBasis(_vAxisX, _vAxisY, _vAxisZ);

    const sx = _vAxisX.length();
    const sy = _vAxisY.length();
    const sz = _vAxisZ.length();
    if (sx < 1e-6 || sy < 1e-6 || sz < 1e-6) return;

    const u0 = _vAxisX.clone().divideScalar(sx);
    const u1 = _vAxisY.clone().divideScalar(sy);
    const u2 = _vAxisZ.clone().divideScalar(sz);

    const ex = Math.max(THIN_PANEL_MIN_HALF_M, _vExt.x * sx);
    const ey = Math.max(THIN_PANEL_MIN_HALF_M, _vExt.y * sy);
    const ez = Math.max(THIN_PANEL_MIN_HALF_M, _vExt.z * sz);

    const center = _vCenter.clone().applyMatrix4(_matFW);

    // Tight broad-phase AABB of this mesh OBB in F_W
    const hx = Math.abs(u0.x) * ex + Math.abs(u1.x) * ey + Math.abs(u2.x) * ez;
    const hy = Math.abs(u0.y) * ex + Math.abs(u1.y) * ey + Math.abs(u2.y) * ez;
    const hz = Math.abs(u0.z) * ex + Math.abs(u1.z) * ey + Math.abs(u2.z) * ez;

    const aabbMin = new THREE.Vector3(center.x - hx, center.y - hy, center.z - hz);
    const aabbMax = new THREE.Vector3(center.x + hx, center.y + hy, center.z + hz);

    const meshMinZ = _computeExactMinZFromBVH(triBvh, _matFW);
    if (meshMinZ < exactMinZ) exactMinZ = meshMinZ;
    if (Number.isFinite(meshMinZ) && meshMinZ > aabbMin.z) {
      aabbMin.z = meshMinZ;
    }

    entityMin.min(aabbMin);
    entityMax.max(aabbMax);

    const matFW = _matFW.clone();
    const invMatFW = matFW.clone().invert();
    const isClosedBox = geom.type === 'BoxGeometry';

    const selfGroup = _resolveSelfCollisionGroup(obj, rt.root);
    if (selfGroup !== null) hasSelfGroups = true;

    obbs.push({
      c: center,
      u: [u0, u1, u2],
      e: [ex, ey, ez],
      aabbMin,
      aabbMax,
      matFW,
      invMatFW,
      triBvh,
      isClosedBox,
      localCenter: _vCenter.clone(),
      localHalfExtents: _vExt.clone(),
      partName: _resolvePartName(obj, rt.root),
      selfGroup,
    });
  });

  if (Number.isFinite(exactMinZ) && obbs.length > 0) {
    entityMin.z = exactMinZ;
  }

  return {
    entityId: targetId,
    obbs,
    aabbMin: entityMin,
    aabbMax: entityMax,
    exactMinZ,
    hasSelfGroups,
    selfCollisionExemptPairs: rt.root?.userData?.selfCollisionExemptPairs || null,
    empty: obbs.length === 0,
  };
}

/* ==================== Broad-Phase: Exact 15-Axis OBB SAT ==================== */

/**
 * Broad-phase 15-axis Separating Axis Theorem OBB vs OBB test.
 * Used ONLY as a zero-false-negative spatial filter before exact triangle-triangle narrow-phase.
 */
export function testOBBOverlapSAT(a, b, contactEps = CONTACT_EPS_M) {
  if (
    a.aabbMax.x - b.aabbMin.x <= contactEps ||
    b.aabbMax.x - a.aabbMin.x <= contactEps ||
    a.aabbMax.y - b.aabbMin.y <= contactEps ||
    b.aabbMax.y - a.aabbMin.y <= contactEps ||
    a.aabbMax.z - b.aabbMin.z <= contactEps ||
    b.aabbMax.z - a.aabbMin.z <= contactEps
  ) {
    return null;
  }

  _vDiff.subVectors(a.c, b.c);

  let minOverlap = Infinity;
  let bestAxisX = 0;
  let bestAxisY = 0;
  let bestAxisZ = 1;

  const testAxis = (ax, ay, az) => {
    const lenSq = ax * ax + ay * ay + az * az;
    if (lenSq < 1e-10) return true;
    const invLen = 1 / Math.sqrt(lenSq);
    const nx = ax * invLen;
    const ny = ay * invLen;
    const nz = az * invLen;

    const ra =
      a.e[0] * Math.abs(a.u[0].x * nx + a.u[0].y * ny + a.u[0].z * nz) +
      a.e[1] * Math.abs(a.u[1].x * nx + a.u[1].y * ny + a.u[1].z * nz) +
      a.e[2] * Math.abs(a.u[2].x * nx + a.u[2].y * ny + a.u[2].z * nz);

    const rb =
      b.e[0] * Math.abs(b.u[0].x * nx + b.u[0].y * ny + b.u[0].z * nz) +
      b.e[1] * Math.abs(b.u[1].x * nx + b.u[1].y * ny + b.u[1].z * nz) +
      b.e[2] * Math.abs(b.u[2].x * nx + b.u[2].y * ny + b.u[2].z * nz);

    const dist = _vDiff.x * nx + _vDiff.y * ny + _vDiff.z * nz;
    const overlap = ra + rb - Math.abs(dist);
    if (overlap <= contactEps) return false;

    if (overlap < minOverlap) {
      minOverlap = overlap;
      const sign = dist >= 0 ? 1 : -1;
      bestAxisX = nx * sign;
      bestAxisY = ny * sign;
      bestAxisZ = nz * sign;
    }
    return true;
  };

  for (let i = 0; i < 3; i++) {
    if (!testAxis(a.u[i].x, a.u[i].y, a.u[i].z)) return null;
  }
  for (let j = 0; j < 3; j++) {
    if (!testAxis(b.u[j].x, b.u[j].y, b.u[j].z)) return null;
  }
  for (let i = 0; i < 3; i++) {
    const ai = a.u[i];
    for (let j = 0; j < 3; j++) {
      const bj = b.u[j];
      _vCross.crossVectors(ai, bj);
      if (!testAxis(_vCross.x, _vCross.y, _vCross.z)) return null;
    }
  }

  if (!Number.isFinite(minOverlap) || minOverlap <= contactEps) return null;
  return {
    depth: minOverlap,
    mtv: new THREE.Vector3(bestAxisX * minOverlap, bestAxisY * minOverlap, bestAxisZ * minOverlap),
  };
}

/* ==================== Narrow-Phase: Exact Dual-BVH Triangle-Triangle ==================== */

/**
 * Computes the 1D interval [t0, t1] and endpoint coordinates (p0, p1) where a triangle
 * straddling a plane intersects that plane, projected onto unit line direction L.
 */
function _triPlaneCutAlongLine(
  x0, y0, z0, d0,
  x1, y1, z1, d1,
  x2, y2, z2, d2,
  lx, ly, lz,
  out
) {
  let count = 0;
  let px0 = 0, py0 = 0, pz0 = 0, t0 = 0;
  let px1 = 0, py1 = 0, pz1 = 0, t1 = 0;

  const pushPt = (px, py, pz) => {
    const t = px * lx + py * ly + pz * lz;
    if (count === 0) {
      px0 = px; py0 = py; pz0 = pz; t0 = t;
      px1 = px; py1 = py; pz1 = pz; t1 = t;
      count = 1;
    } else {
      if (t < t0) {
        px0 = px; py0 = py; pz0 = pz; t0 = t;
      }
      if (t > t1) {
        px1 = px; py1 = py; pz1 = pz; t1 = t;
      }
      count++;
    }
  };

  const testEdge = (ax, ay, az, da, bx, by, bz, db) => {
    if (Math.abs(da) <= 1e-12) {
      pushPt(ax, ay, az);
    }
    if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
      const alpha = da / (da - db);
      pushPt(ax + (bx - ax) * alpha, ay + (by - ay) * alpha, az + (bz - az) * alpha);
    }
  };

  testEdge(x0, y0, z0, d0, x1, y1, z1, d1);
  testEdge(x1, y1, z1, d1, x2, y2, z2, d2);
  testEdge(x2, y2, z2, d2, x0, y0, z0, d0);

  if (count < 2) return false;
  out[0] = t0; out[1] = t1;
  out[2] = px0; out[3] = py0; out[4] = pz0;
  out[5] = px1; out[6] = py1; out[7] = pz1;
  return true;
}

const _cutA = new Float64Array(8);
const _cutB = new Float64Array(8);

/**
 * Exact 3D Triangle-Triangle proper penetration test in world meters (F_W).
 * Rejects flush-touching/coplanar faces within `contactEps` (0.5 mm).
 * Returns `{ depth, cx, cy, cz, nx, ny, nz }` when two real surfaces cross strictly beyond `contactEps`.
 */
function _triTriProperPenetration(
  a0x, a0y, a0z, a1x, a1y, a1z, a2x, a2y, a2z,
  b0x, b0y, b0z, b1x, b1y, b1z, b2x, b2y, b2z,
  contactEps
) {
  // 1. Fast triangle AABB reject
  if (
    Math.max(a0x, a1x, a2x) < Math.min(b0x, b1x, b2x) ||
    Math.max(b0x, b1x, b2x) < Math.min(a0x, a1x, a2x) ||
    Math.max(a0y, a1y, a2y) < Math.min(b0y, b1y, b2y) ||
    Math.max(b0y, b1y, b2y) < Math.min(a0y, a1y, a2y) ||
    Math.max(a0z, a1z, a2z) < Math.min(b0z, b1z, b2z) ||
    Math.max(b0z, b1z, b2z) < Math.min(a0z, a1z, a2z)
  ) {
    return null;
  }

  // 2. Plane of B: check that A strictly crosses plane B by > contactEps on BOTH sides
  const be1x = b1x - b0x, be1y = b1y - b0y, be1z = b1z - b0z;
  const be2x = b2x - b0x, be2y = b2y - b0y, be2z = b2z - b0z;
  let nBx = be1y * be2z - be1z * be2y;
  let nBy = be1z * be2x - be1x * be2z;
  let nBz = be1x * be2y - be1y * be2x;
  const nBLen = Math.hypot(nBx, nBy, nBz);
  if (nBLen < 1e-12) return null;
  nBx /= nBLen; nBy /= nBLen; nBz /= nBLen;

  const da0 = (a0x - b0x) * nBx + (a0y - b0y) * nBy + (a0z - b0z) * nBz;
  const da1 = (a1x - b0x) * nBx + (a1y - b0y) * nBy + (a1z - b0z) * nBz;
  const da2 = (a2x - b0x) * nBx + (a2y - b0y) * nBy + (a2z - b0z) * nBz;
  const minDa = Math.min(da0, da1, da2);
  const maxDa = Math.max(da0, da1, da2);
  if (minDa >= -contactEps || maxDa <= contactEps) return null;

  // 3. Plane of A: check that B strictly crosses plane A by > contactEps on BOTH sides
  const ae1x = a1x - a0x, ae1y = a1y - a0y, ae1z = a1z - a0z;
  const ae2x = a2x - a0x, ae2y = a2y - a0y, ae2z = a2z - a0z;
  let nAx = ae1y * ae2z - ae1z * ae2y;
  let nAy = ae1z * ae2x - ae1x * ae2z;
  let nAz = ae1x * ae2y - ae1y * ae2x;
  const nALen = Math.hypot(nAx, nAy, nAz);
  if (nALen < 1e-12) return null;
  nAx /= nALen; nAy /= nALen; nAz /= nALen;

  const db0 = (b0x - a0x) * nAx + (b0y - a0y) * nAy + (b0z - a0z) * nAz;
  const db1 = (b1x - a0x) * nAx + (b1y - a0y) * nAy + (b1z - a0z) * nAz;
  const db2 = (b2x - a0x) * nAx + (b2y - a0y) * nAy + (b2z - a0z) * nAz;
  const minDb = Math.min(db0, db1, db2);
  const maxDb = Math.max(db0, db1, db2);
  if (minDb >= -contactEps || maxDb <= contactEps) return null;

  // 4. Intersection line L = normalize(nA x nB)
  let lx = nAy * nBz - nAz * nBy;
  let ly = nAz * nBx - nAx * nBz;
  let lz = nAx * nBy - nAy * nBx;
  const lLen = Math.hypot(lx, ly, lz);
  if (lLen < 1e-8) return null;
  lx /= lLen; ly /= lLen; lz /= lLen;

  if (!_triPlaneCutAlongLine(a0x, a0y, a0z, da0, a1x, a1y, a1z, da1, a2x, a2y, a2z, da2, lx, ly, lz, _cutA)) {
    return null;
  }
  if (!_triPlaneCutAlongLine(b0x, b0y, b0z, db0, b1x, b1y, b1z, db1, b2x, b2y, b2z, db2, lx, ly, lz, _cutB)) {
    return null;
  }

  const lo = Math.max(_cutA[0], _cutB[0]);
  const hi = Math.min(_cutA[1], _cutB[1]);
  if (hi - lo <= 1e-7) return null;

  // Exact 3D midpoint on the true surface-surface intersection segment
  const tMid = 0.5 * (lo + hi);
  const spanA = _cutA[1] - _cutA[0];
  const fA = spanA > 1e-9 ? Math.max(0, Math.min(1, (tMid - _cutA[0]) / spanA)) : 0.5;
  const cx = _cutA[2] + (_cutA[5] - _cutA[2]) * fA;
  const cy = _cutA[3] + (_cutA[6] - _cutA[3]) * fA;
  const cz = _cutA[4] + (_cutA[7] - _cutA[4]) * fA;

  // Penetration depth across the intersecting planes
  const depthA = Math.min(-minDa, maxDa);
  const depthB = Math.min(-minDb, maxDb);
  const depth = Math.min(depthA, depthB);
  if (depth <= contactEps) return null;

  // Orient separation normal from B toward A
  const caX = (a0x + a1x + a2x) * (1 / 3) - (b0x + b1x + b2x) * (1 / 3);
  const caY = (a0y + a1y + a2y) * (1 / 3) - (b0y + b1y + b2y) * (1 / 3);
  const caZ = (a0z + a1z + a2z) * (1 / 3) - (b0z + b1z + b2z) * (1 / 3);
  const sign = caX * nBx + caY * nBy + caZ * nBz >= 0 ? 1 : -1;

  return {
    depth,
    cx,
    cy,
    cz,
    nx: nBx * sign,
    ny: nBy * sign,
    nz: nBz * sign,
  };
}

/**
 * Checks whether a closed BoxGeometry completely encloses a point of the other mesh
 * (handles 100% interior containment where zero surface triangles cross).
 */
function _testClosedBoxContainment(meshInner, meshOuterBox, obbRes, contactEps) {
  if (!meshOuterBox.isClosedBox) return null;
  const invE = meshOuterBox.invMatFW.elements;
  const mIn = meshInner.matFW.elements;
  const v = meshInner.triBvh.triVerts;
  const lc = meshOuterBox.localCenter;
  const lh = meshOuterBox.localHalfExtents;
  const sx = Math.hypot(meshOuterBox.matFW.elements[0], meshOuterBox.matFW.elements[1], meshOuterBox.matFW.elements[2]) || 1;
  const sy = Math.hypot(meshOuterBox.matFW.elements[4], meshOuterBox.matFW.elements[5], meshOuterBox.matFW.elements[6]) || 1;
  const sz = Math.hypot(meshOuterBox.matFW.elements[8], meshOuterBox.matFW.elements[9], meshOuterBox.matFW.elements[10]) || 1;
  const epsX = contactEps / sx;
  const epsY = contactEps / sy;
  const epsZ = contactEps / sz;

  // Sample first vertex of meshInner in world space then into meshOuterBox local space
  const wx = mIn[0] * v[0] + mIn[4] * v[1] + mIn[8] * v[2] + mIn[12];
  const wy = mIn[1] * v[0] + mIn[5] * v[1] + mIn[9] * v[2] + mIn[13];
  const wz = mIn[2] * v[0] + mIn[6] * v[1] + mIn[10] * v[2] + mIn[14];

  const lx = invE[0] * wx + invE[4] * wy + invE[8] * wz + invE[12] - lc.x;
  const ly = invE[1] * wx + invE[5] * wy + invE[9] * wz + invE[13] - lc.y;
  const lz = invE[2] * wx + invE[6] * wy + invE[10] * wz + invE[14] - lc.z;

  if (Math.abs(lx) < lh.x - epsX && Math.abs(ly) < lh.y - epsY && Math.abs(lz) < lh.z - epsZ) {
    return {
      depth: obbRes.depth,
      mtv: obbRes.mtv.clone(),
      contactPoint: new THREE.Vector3(wx, wy, wz),
    };
  }
  return null;
}

/**
 * Exact two-phase mesh-vs-mesh physical penetration test:
 *  1) OBB 15-axis SAT broad-phase cull (0 false negatives)
 *  2) Dual-BVH traversal + exact 3D triangle-triangle intersection in F_W meters
 */
export function testMeshPairExact(meshA, meshB, contactEps = CONTACT_EPS_M) {
  const obbRes = testOBBOverlapSAT(meshA, meshB, contactEps);
  if (!obbRes) return null;

  const bvhA = meshA.triBvh;
  const bvhB = meshB.triBvh;
  if (!bvhA || !bvhB) return null;

  // Relative matrix mapping B's local space -> A's local space for fast Dual-BVH pruning
  _matBA.multiplyMatrices(meshA.invMatFW, meshB.matFW);
  const ba = _matBA.elements;
  const abs00 = Math.abs(ba[0]), abs04 = Math.abs(ba[4]), abs08 = Math.abs(ba[8]);
  const abs01 = Math.abs(ba[1]), abs05 = Math.abs(ba[5]), abs09 = Math.abs(ba[9]);
  const abs02 = Math.abs(ba[2]), abs06 = Math.abs(ba[6]), abs10 = Math.abs(ba[10]);

  const aMin = bvhA.nodesMin, aMax = bvhA.nodesMax, aLeft = bvhA.nodeLeft, aRight = bvhA.nodeRight;
  const bMin = bvhB.nodesMin, bMax = bvhB.nodesMax, bLeft = bvhB.nodeLeft, bRight = bvhB.nodeRight;
  const aOrd = bvhA.triOrder, aVerts = bvhA.triVerts;
  const bOrd = bvhB.triOrder, bVerts = bvhB.triVerts;
  const mA = meshA.matFW.elements;
  const mB = meshB.matFW.elements;

  const nodesOverlap = (idxA, idxB) => {
    const oB = idxB * 3;
    const cbx = (bMin[oB] + bMax[oB]) * 0.5;
    const cby = (bMin[oB + 1] + bMax[oB + 1]) * 0.5;
    const cbz = (bMin[oB + 2] + bMax[oB + 2]) * 0.5;
    const ebx = (bMax[oB] - bMin[oB]) * 0.5;
    const eby = (bMax[oB + 1] - bMin[oB + 1]) * 0.5;
    const ebz = (bMax[oB + 2] - bMin[oB + 2]) * 0.5;

    const cx = ba[0] * cbx + ba[4] * cby + ba[8] * cbz + ba[12];
    const cy = ba[1] * cbx + ba[5] * cby + ba[9] * cbz + ba[13];
    const cz = ba[2] * cbx + ba[6] * cby + ba[10] * cbz + ba[14];
    const hx = abs00 * ebx + abs04 * eby + abs08 * ebz + 1e-6;
    const hy = abs01 * ebx + abs05 * eby + abs09 * ebz + 1e-6;
    const hz = abs02 * ebx + abs06 * eby + abs10 * ebz + 1e-6;

    const oA = idxA * 3;
    return !(
      cx + hx < aMin[oA] || cx - hx > aMax[oA] ||
      cy + hy < aMin[oA + 1] || cy - hy > aMax[oA + 1] ||
      cz + hz < aMin[oA + 2] || cz - hz > aMax[oA + 2]
    );
  };

  let bestHit = null;
  let confirmedHits = 0;

  // Dual-BVH explicit stack (pairs stored as [idxA, idxB])
  const stackA = [0];
  const stackB = [0];

  while (stackA.length > 0 && confirmedHits < MAX_CONFIRMED_TRI_HITS) {
    const idxA = stackA.pop();
    const idxB = stackB.pop();
    if (!nodesOverlap(idxA, idxB)) continue;

    const lA = aLeft[idxA];
    const lB = bLeft[idxB];
    const leafA = lA < 0;
    const leafB = lB < 0;

    if (leafA && leafB) {
      const startA = -(lA + 1);
      const countA = aRight[idxA];
      const startB = -(lB + 1);
      const countB = bRight[idxB];

      for (let i = 0; i < countA; i++) {
        const va = aOrd[startA + i] * 9;
        const a0x = mA[0] * aVerts[va]     + mA[4] * aVerts[va + 1] + mA[8] * aVerts[va + 2] + mA[12];
        const a0y = mA[1] * aVerts[va]     + mA[5] * aVerts[va + 1] + mA[9] * aVerts[va + 2] + mA[13];
        const a0z = mA[2] * aVerts[va]     + mA[6] * aVerts[va + 1] + mA[10] * aVerts[va + 2] + mA[14];
        const a1x = mA[0] * aVerts[va + 3] + mA[4] * aVerts[va + 4] + mA[8] * aVerts[va + 5] + mA[12];
        const a1y = mA[1] * aVerts[va + 3] + mA[5] * aVerts[va + 4] + mA[9] * aVerts[va + 5] + mA[13];
        const a1z = mA[2] * aVerts[va + 3] + mA[6] * aVerts[va + 4] + mA[10] * aVerts[va + 5] + mA[14];
        const a2x = mA[0] * aVerts[va + 6] + mA[4] * aVerts[va + 7] + mA[8] * aVerts[va + 8] + mA[12];
        const a2y = mA[1] * aVerts[va + 6] + mA[5] * aVerts[va + 7] + mA[9] * aVerts[va + 8] + mA[13];
        const a2z = mA[2] * aVerts[va + 6] + mA[6] * aVerts[va + 7] + mA[10] * aVerts[va + 8] + mA[14];

        for (let j = 0; j < countB; j++) {
          const vb = bOrd[startB + j] * 9;
          const b0x = mB[0] * bVerts[vb]     + mB[4] * bVerts[vb + 1] + mB[8] * bVerts[vb + 2] + mB[12];
          const b0y = mB[1] * bVerts[vb]     + mB[5] * bVerts[vb + 1] + mB[9] * bVerts[vb + 2] + mB[13];
          const b0z = mB[2] * bVerts[vb]     + mB[6] * bVerts[vb + 1] + mB[10] * bVerts[vb + 2] + mB[14];
          const b1x = mB[0] * bVerts[vb + 3] + mB[4] * bVerts[vb + 4] + mB[8] * bVerts[vb + 5] + mB[12];
          const b1y = mB[1] * bVerts[vb + 3] + mB[5] * bVerts[vb + 4] + mB[9] * bVerts[vb + 5] + mB[13];
          const b1z = mB[2] * bVerts[vb + 3] + mB[6] * bVerts[vb + 4] + mB[10] * bVerts[vb + 5] + mB[14];
          const b2x = mB[0] * bVerts[vb + 6] + mB[4] * bVerts[vb + 7] + mB[8] * bVerts[vb + 8] + mB[12];
          const b2y = mB[1] * bVerts[vb + 6] + mB[5] * bVerts[vb + 7] + mB[9] * bVerts[vb + 8] + mB[13];
          const b2z = mB[2] * bVerts[vb + 6] + mB[6] * bVerts[vb + 7] + mB[10] * bVerts[vb + 8] + mB[14];

          const hit = _triTriProperPenetration(
            a0x, a0y, a0z, a1x, a1y, a1z, a2x, a2y, a2z,
            b0x, b0y, b0z, b1x, b1y, b1z, b2x, b2y, b2z,
            contactEps
          );
          if (hit) {
            confirmedHits++;
            if (!bestHit || hit.depth > bestHit.depth) {
              bestHit = hit;
            }
            if (confirmedHits >= MAX_CONFIRMED_TRI_HITS) break;
          }
        }
        if (confirmedHits >= MAX_CONFIRMED_TRI_HITS) break;
      }
    } else if (!leafA && (leafB || _nodeVolume(aMin, aMax, idxA) >= _nodeVolume(bMin, bMax, idxB))) {
      stackA.push(lA, aRight[idxA]);
      stackB.push(idxB, idxB);
    } else {
      stackA.push(idxA, idxA);
      stackB.push(lB, bRight[idxB]);
    }
  }

  if (bestHit) {
    const depth = Math.min(obbRes.depth, bestHit.depth);
    // Use OBB separation vector when its direction agrees with surface crossing; otherwise use triangle normal
    const mtv = obbRes.mtv.clone();
    const mtvLen = mtv.length();
    if (mtvLen > 1e-7) {
      mtv.multiplyScalar(depth / mtvLen);
    } else {
      mtv.set(bestHit.nx * depth, bestHit.ny * depth, bestHit.nz * depth);
    }
    return {
      depth,
      mtv,
      contactPoint: new THREE.Vector3(bestHit.cx, bestHit.cy, bestHit.cz),
    };
  }

  // Fallback for 100% interior containment inside closed BoxGeometry solids (zero surface crossings)
  const encA = _testClosedBoxContainment(meshA, meshB, obbRes, contactEps);
  if (encA) return encA;
  const encB = _testClosedBoxContainment(meshB, meshA, obbRes, contactEps);
  if (encB) return encB;

  return null;
}

function _nodeVolume(nMin, nMax, idx) {
  const o = idx * 3;
  return (nMax[o] - nMin[o]) + (nMax[o + 1] - nMin[o + 1]) + (nMax[o + 2] - nMin[o + 2]);
}

function _aabbsOverlap(a, b, contactEps) {
  return !(
    a.aabbMax.x - b.aabbMin.x <= contactEps ||
    b.aabbMax.x - a.aabbMin.x <= contactEps ||
    a.aabbMax.y - b.aabbMin.y <= contactEps ||
    b.aabbMax.y - a.aabbMin.y <= contactEps ||
    a.aabbMax.z - b.aabbMin.z <= contactEps ||
    b.aabbMax.z - a.aabbMin.z <= contactEps
  );
}

/**
 * Tests two entity solid collections for deepest real-mesh physical penetration.
 */
export function testEntityPairPenetration(colA, colB, contactEps = CONTACT_EPS_M) {
  if (!colA || !colB || colA.empty || colB.empty) return null;
  if (!_aabbsOverlap(colA, colB, contactEps)) return null;

  let deepest = null;
  for (let i = 0; i < colA.obbs.length; i++) {
    const oa = colA.obbs[i];
    for (let j = 0; j < colB.obbs.length; j++) {
      const ob = colB.obbs[j];
      const res = testMeshPairExact(oa, ob, contactEps);
      if (res && (!deepest || res.depth > deepest.depth)) {
        deepest = {
          ...res,
          partA: oa.partName || '',
          partB: ob.partName || '',
        };
      }
    }
  }
  return deepest;
}

/**
 * Tests non-adjacent solid links of a single articulated entity (e.g., robot pedestal,
 * base_link, link1..link6, end-effector tool) for exact Dual-BVH self-penetration.
 */
export function testEntitySelfPenetration(col, contactEps = CONTACT_EPS_M) {
  if (!col || col.empty || !col.hasSelfGroups || col.obbs.length < 2) return null;

  let deepest = null;
  const obbs = col.obbs;
  for (let i = 0; i < obbs.length; i++) {
    const oa = obbs[i];
    if (oa.selfGroup === null || oa.selfGroup === undefined) continue;
    for (let j = i + 1; j < obbs.length; j++) {
      const ob = obbs[j];
      if (!shouldTestSelfCollisionPair(oa.selfGroup, ob.selfGroup, col.selfCollisionExemptPairs)) continue;
      const res = testMeshPairExact(oa, ob, contactEps);
      if (res && (!deepest || res.depth > deepest.depth)) {
        // Put the distal (moving) link in partA and the proximal (base/pedestal/upper-arm) link in partB
        const swap = oa.selfGroup < ob.selfGroup;
        deepest = {
          ...res,
          partA: (swap ? ob.partName : oa.partName) || '',
          partB: (swap ? oa.partName : ob.partName) || '',
          selfCollision: true,
        };
      }
    }
  }
  return deepest;
}

/**
 * Checks whether a moving set of entities (an entity + its mounted descendants)
 * penetrates the floor (Z < 0), itself (articulated non-adjacent links), or ANY other entity in the scene.
 */
export function testMovingSetPenetration(
  movingIds,
  obbMap,
  floorExemptIds = new Set(),
  contactEps = CONTACT_EPS_M,
  { checkSelfCollision = true } = {}
) {
  const movingSet = movingIds instanceof Set ? movingIds : new Set(movingIds);
  const hits = [];
  let deepest = null;

  for (const idA of movingSet) {
    const colA = obbMap.get(idA);
    if (!colA || colA.empty) continue;

    // 1. Exact lowest-vertex floor penetration check (Z >= 0)
    const minZ = Number.isFinite(colA.exactMinZ) ? colA.exactMinZ : colA.aabbMin.z;
    if (!floorExemptIds.has(idA) && minZ < FLOOR_Z_M - contactEps) {
      const depth = FLOOR_Z_M - minZ;
      const hit = {
        idA,
        idB: '__floor__',
        depth,
        mtv: new THREE.Vector3(0, 0, depth),
        partA: '',
        partB: '',
        contactPoint: null,
      };
      hits.push(hit);
      if (!deepest || hit.depth > deepest.depth) deepest = hit;
    }

    // 1b. Articulated intra-entity self-collision check (non-adjacent robot links / base / pedestal / tool)
    if (checkSelfCollision && colA.hasSelfGroups) {
      const selfRes = testEntitySelfPenetration(colA, contactEps);
      if (selfRes) {
        const hit = {
          idA,
          idB: idA,
          depth: selfRes.depth,
          mtv: selfRes.mtv,
          partA: selfRes.partA || '',
          partB: selfRes.partB || '',
          contactPoint: selfRes.contactPoint || null,
          selfCollision: true,
        };
        hits.push(hit);
        if (!deepest || hit.depth > deepest.depth) deepest = hit;
      }
    }

    // 2. Against every other entity NOT in movingSet (including parent!)
    for (const [idB, colB] of obbMap.entries()) {
      if (movingSet.has(idB) || !colB || colB.empty) continue;
      const res = testEntityPairPenetration(colA, colB, contactEps);
      if (res) {
        const hit = {
          idA,
          idB,
          depth: res.depth,
          mtv: res.mtv,
          partA: res.partA || '',
          partB: res.partB || '',
          contactPoint: res.contactPoint || null,
        };
        hits.push(hit);
        if (!deepest || hit.depth > deepest.depth) deepest = hit;
      }
    }
  }

  return {
    penetrated: hits.length > 0,
    maxDepthM: deepest ? deepest.depth : 0,
    deepest,
    hits,
  };
}

/**
 * Full-scene exact-mesh physical penetration audit across ALL entities (including robot self-collision) and the floor plane.
 */
export function auditFullScenePenetrations(obbMap, floorExemptIds = new Set(), contactEps = CONTACT_EPS_M) {
  const ids = [...obbMap.keys()];
  const hits = [];

  for (let i = 0; i < ids.length; i++) {
    const idA = ids[i];
    const colA = obbMap.get(idA);
    if (!colA || colA.empty) continue;

    const minZ = Number.isFinite(colA.exactMinZ) ? colA.exactMinZ : colA.aabbMin.z;
    if (!floorExemptIds.has(idA) && minZ < FLOOR_Z_M - contactEps) {
      const depth = FLOOR_Z_M - minZ;
      hits.push({
        idA,
        idB: '__floor__',
        depth,
        depthMm: Math.round(depth * 10000) / 10,
        mtv: new THREE.Vector3(0, 0, depth),
        partA: '',
        partB: '',
        contactPoint: null,
      });
    }

    if (colA.hasSelfGroups) {
      const selfRes = testEntitySelfPenetration(colA, contactEps);
      if (selfRes) {
        hits.push({
          idA,
          idB: idA,
          depth: selfRes.depth,
          depthMm: Math.round(selfRes.depth * 10000) / 10,
          mtv: selfRes.mtv,
          partA: selfRes.partA || '',
          partB: selfRes.partB || '',
          contactPoint: selfRes.contactPoint || null,
          selfCollision: true,
        });
      }
    }

    for (let j = i + 1; j < ids.length; j++) {
      const idB = ids[j];
      const colB = obbMap.get(idB);
      if (!colB || colB.empty) continue;
      const res = testEntityPairPenetration(colA, colB, contactEps);
      if (res) {
        hits.push({
          idA,
          idB,
          depth: res.depth,
          depthMm: Math.round(res.depth * 10000) / 10,
          mtv: res.mtv,
          partA: res.partA || '',
          partB: res.partB || '',
          contactPoint: res.contactPoint || null,
        });
      }
    }
  }

  hits.sort((x, y) => y.depth - x.depth);
  return {
    ok: hits.length === 0,
    count: hits.length,
    maxDepthMm: hits.length ? hits[0].depthMm : 0,
    hits,
  };
}

/**
 * Computes the minimum Z-axis lift (in mm, in parent attach-target frame or F_W)
 * from the entity's exact lowest solid vertex so it sits flush at z = 0 on its support surface.
 */
export function computeSupportLiftMm(rt, refFrameWorldMatrix) {
  if (!rt || !rt.root || !refFrameWorldMatrix) return 0;
  const invRef = new THREE.Matrix4().copy(refFrameWorldMatrix).invert();
  const col = collectEntityOBBsInFW(rt, invRef);
  const minZ = Number.isFinite(col.exactMinZ) ? col.exactMinZ : col.aabbMin.z;
  if (col.empty || !Number.isFinite(minZ)) return 0;
  if (minZ < -0.0001) {
    return Math.ceil(-minZ * 10000) / 10;
  }
  return 0;
}

/**
 * Computes the exact downward drop (negative deltaZ in mm) to seat an entity's true lowest
 * solid vertex flush onto z = 0 of its reference frame (floor or parent mountAnchor).
 */
export function computeSnapToSupportDeltaZMm(rt, refFrameWorldMatrix) {
  if (!rt || !rt.root || !refFrameWorldMatrix) return 0;
  const invRef = new THREE.Matrix4().copy(refFrameWorldMatrix).invert();
  const col = collectEntityOBBsInFW(rt, invRef);
  const minZ = Number.isFinite(col.exactMinZ) ? col.exactMinZ : col.aabbMin.z;
  if (col.empty || !Number.isFinite(minZ)) return 0;
  return -Math.round(minZ * 10000) / 10;
}
