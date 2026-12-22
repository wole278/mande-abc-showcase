import * as THREE from '../vendor/three/build/three.module.js';

/**
 * JiShen-PIADP Self-Built Simulation Library (自建仿真库/)
 * Faithfully imported from the legacy JiShen digital twin parametric workpiece library (read-only copy).
 * All geometries are closed watertight Z-up solid meshes resting on z = 0 in meters (F_P).
 */
export const SIM_PRODUCT_GROUPS = [
  { id: 'weld', name: '焊接仿真件' },
  { id: 'spray', name: '喷涂仿真件' },
  { id: 'glue', name: '涂胶仿真件' },
  { id: 'optical_mold', name: '光学注塑连体件' },
];

export const SIM_PRODUCT_CATALOG = {
  // --- 5 WELDING GROOVED METAL PARTS ---
  weld_l_bracket: {
    id: 'weld_l_bracket',
    group: 'weld',
    name: 'L形折弯加强筋槽金属件',
    process: 'weld',
    materialType: 'metal',
    colorHex: 0x94a3b8,
    metalness: 0.82,
    roughness: 0.34,
    dimsM: { lenX: 0.28, lenY: 0.44, heightZ: 0.115, massKg: 4.8 },
    surfaceZ(u, v, d) {
      const base = d.heightZ * 0.34;
      const rib = (u < -0.15 ? 0.55 : 0.0) + (v < -0.25 ? 0.42 : 0.0);
      const ridge = Math.min(0.62, rib) * d.heightZ;
      const distSeam = Math.min(
        v > -0.30 ? Math.abs(u + 0.15) : Math.hypot(u + 0.15, v + 0.25),
        u > -0.20 ? Math.abs(v + 0.25) : Math.hypot(u + 0.15, v + 0.25)
      );
      const groove = -d.heightZ * 0.18 * Math.exp(-Math.pow(distSeam / 0.11, 2));
      return Math.max(0.012, base + ridge * (1 - 0.12 * u * u) + groove);
    },
  },
  weld_s_channel: {
    id: 'weld_s_channel',
    group: 'weld',
    name: 'S形蛇形曲面焊槽金属件',
    process: 'weld',
    materialType: 'metal',
    colorHex: 0x7c8ea3,
    metalness: 0.85,
    roughness: 0.30,
    dimsM: { lenX: 0.30, lenY: 0.48, heightZ: 0.120, massKg: 5.2 },
    surfaceZ(u, v, d) {
      const sCenter = 0.34 * Math.sin(v * Math.PI * 0.95);
      const dist = Math.abs(u - sCenter);
      const dome = d.heightZ * (0.58 + 0.24 * Math.cos(u * 1.3) * Math.cos(v * 0.9));
      const groove = -d.heightZ * 0.28 * Math.exp(-Math.pow(dist / 0.12, 2));
      const bevel = d.heightZ * 0.08 * Math.exp(-Math.pow((dist - 0.16) / 0.08, 2));
      return Math.max(0.014, dome + groove + bevel);
    },
  },
  weld_saddle_pipe: {
    id: 'weld_saddle_pipe',
    group: 'weld',
    name: '马鞍形相贯线管槽金属件',
    process: 'weld',
    materialType: 'metal',
    colorHex: 0x8695a6,
    metalness: 0.86,
    roughness: 0.28,
    dimsM: { lenX: 0.30, lenY: 0.44, heightZ: 0.145, massKg: 5.6 },
    surfaceZ(u, v, d) {
      const cyl = Math.sqrt(Math.max(0.05, 1 - 0.72 * u * u)) * d.heightZ * 0.62;
      const r = Math.hypot(u * 1.1, v * 0.95);
      const collar = d.heightZ * 0.34 * Math.exp(-Math.pow(r / 0.42, 4));
      const groove = -d.heightZ * 0.22 * Math.exp(-Math.pow((r - 0.54) / 0.09, 2));
      return Math.max(0.015, cyl + collar + groove);
    },
  },
  weld_step_box: {
    id: 'weld_step_box',
    group: 'weld',
    name: '阶梯多面折角箱体凹槽件',
    process: 'weld',
    materialType: 'metal',
    colorHex: 0x64748b,
    metalness: 0.80,
    roughness: 0.36,
    dimsM: { lenX: 0.32, lenY: 0.46, heightZ: 0.135, massKg: 5.9 },
    surfaceZ(u, v, d) {
      const stepV = v < -0.2 ? 0.35 : v < 0.35 ? 0.66 : 0.92;
      const smooth1 = 1 / (1 + Math.exp(-(v + 0.2) * 14));
      const smooth2 = 1 / (1 + Math.exp(-(v - 0.35) * 14));
      const zStep = d.heightZ * (0.35 + 0.31 * smooth1 + 0.26 * smooth2);
      const groove1 = -d.heightZ * 0.19 * Math.exp(-Math.pow((v + 0.20) / 0.08, 2));
      const groove2 = -d.heightZ * 0.19 * Math.exp(-Math.pow((v - 0.35) / 0.08, 2));
      const grooveCenter = -d.heightZ * 0.16 * Math.exp(-Math.pow(u / 0.10, 2));
      return Math.max(0.015, zStep + groove1 + groove2 + grooveCenter * (0.5 + 0.5 * stepV));
    },
  },
  weld_arc_flange: {
    id: 'weld_arc_flange',
    group: 'weld',
    name: '圆弧扇形法兰环槽金属件',
    process: 'weld',
    materialType: 'metal',
    colorHex: 0x9ca3af,
    metalness: 0.88,
    roughness: 0.26,
    dimsM: { lenX: 0.32, lenY: 0.46, heightZ: 0.110, massKg: 4.9 },
    surfaceZ(u, v, d) {
      const r = Math.hypot(u + 0.45, v * 0.92);
      const ringHeight = d.heightZ * (0.48 + 0.38 * Math.exp(-Math.pow((r - 0.78) / 0.35, 2)));
      const arcGroove = -d.heightZ * 0.26 * Math.exp(-Math.pow((r - 0.78) / 0.085, 2));
      return Math.max(0.015, ringHeight + arcGroove);
    },
  },

  // --- 3 SPRAYING CONVEX CURVED PARTS ---
  spray_headlight: {
    id: 'spray_headlight',
    group: 'spray',
    name: '凸曲面汽车车灯外罩',
    process: 'spray',
    materialType: 'plastic',
    colorHex: 0x38bdf8,
    metalness: 0.18,
    roughness: 0.18,
    dimsM: { lenX: 0.30, lenY: 0.50, heightZ: 0.145, massKg: 2.2 },
    surfaceZ(u, v, d) {
      const taper = 1 - 0.18 * v;
      const dome = Math.max(0, 1 - 0.78 * u * u - 0.62 * v * v);
      const brow = 0.14 * Math.sin((v + 0.5) * 2.1) * (1 - u * u);
      return Math.max(0.012, d.heightZ * (0.20 + 0.76 * Math.pow(dome, 0.65) * taper + brow));
    },
  },
  spray_helmet: {
    id: 'spray_helmet',
    group: 'spray',
    name: '摩托车头盔外壳',
    process: 'spray',
    materialType: 'plastic',
    colorHex: 0xef4444,
    metalness: 0.28,
    roughness: 0.16,
    dimsM: { lenX: 0.31, lenY: 0.36, heightZ: 0.195, massKg: 1.8 },
    surfaceZ(u, v, d) {
      const r2 = Math.min(0.96, 0.85 * u * u + 0.82 * v * v);
      const crown = Math.sqrt(1 - r2);
      const ridge = 0.09 * Math.exp(-Math.pow(u / 0.22, 2)) * Math.max(0, v);
      return Math.max(0.015, d.heightZ * (0.16 + 0.82 * crown + ridge));
    },
  },
  spray_hood_trim: {
    id: 'spray_hood_trim',
    group: 'spray',
    name: '汽车前盖异形饰件',
    process: 'spray',
    materialType: 'plastic',
    colorHex: 0x6366f1,
    metalness: 0.42,
    roughness: 0.22,
    dimsM: { lenX: 0.34, lenY: 0.54, heightZ: 0.130, massKg: 3.1 },
    surfaceZ(u, v, d) {
      const arch = Math.cos(u * 1.25) * Math.cos(v * 0.95);
      const twinBulge = 0.22 * Math.exp(-Math.pow((Math.abs(v) - 0.42) / 0.28, 2)) * (1 - 0.5 * u * u);
      const slope = -0.14 * u;
      return Math.max(0.014, d.heightZ * (0.34 + 0.48 * arch + twinBulge + slope));
    },
  },

  // --- 4 GLUING CONCAVE-CONVEX PLASTIC TRIM PARTS ---
  glue_lamp_trim: {
    id: 'glue_lamp_trim',
    group: 'glue',
    name: '车灯外饰凹凸塑料框件',
    process: 'glue',
    materialType: 'plastic',
    colorHex: 0x0ea5e9,
    metalness: 0.15,
    roughness: 0.35,
    dimsM: { lenX: 0.30, lenY: 0.48, heightZ: 0.125, massKg: 1.9 },
    surfaceZ(u, v, d) {
      const wave = 0.28 * Math.sin(v * Math.PI * 1.1) * Math.cos(u * 1.2) + 0.16 * Math.cos(u * Math.PI * 1.4);
      const rimDist = Math.max(Math.abs(u), Math.abs(v));
      const rim = rimDist > 0.58 ? 0.24 * Math.exp(-Math.pow((rimDist - 0.74) / 0.16, 2)) : -0.14 * (1 - rimDist);
      return Math.max(0.014, d.heightZ * (0.50 + wave + rim));
    },
  },
  glue_auto_panel: {
    id: 'glue_auto_panel',
    group: 'glue',
    name: '汽车内饰异形凹凸饰板',
    process: 'glue',
    materialType: 'plastic',
    colorHex: 0x14b8a6,
    metalness: 0.12,
    roughness: 0.42,
    dimsM: { lenX: 0.32, lenY: 0.52, heightZ: 0.118, massKg: 2.3 },
    surfaceZ(u, v, d) {
      const h1 = 0.28 * Math.sin(u * 2.4 + v * 1.6);
      const h2 = 0.22 * Math.cos(v * 3.1 - u * 1.1);
      const arch = 0.18 * (1 - 0.6 * u * u);
      return Math.max(0.014, d.heightZ * (0.48 + h1 + h2 + arch));
    },
  },
  glue_laptop_shell: {
    id: 'glue_laptop_shell',
    group: 'glue',
    name: '笔记本电脑异形凹凸壳体',
    process: 'glue',
    materialType: 'plastic',
    colorHex: 0x64748b,
    metalness: 0.35,
    roughness: 0.32,
    dimsM: { lenX: 0.31, lenY: 0.44, heightZ: 0.088, massKg: 1.7 },
    surfaceZ(u, v, d) {
      const inBay = Math.abs(u) < 0.62 && Math.abs(v) < 0.68;
      const bayDrop = inBay ? -0.26 * Math.cos(u * 2.1) * Math.cos(v * 1.9) : 0.18;
      const hinge = 0.28 * Math.exp(-Math.pow((u + 0.72) / 0.18, 2));
      const rib = 0.10 * Math.sin(v * Math.PI * 2.0) * (1 - Math.abs(u) * 0.5);
      return Math.max(0.012, d.heightZ * (0.52 + bayDrop + hinge + rib));
    },
  },
  glue_phone_frame: {
    id: 'glue_phone_frame',
    group: 'glue',
    name: '手机曲面中框/异形壳体',
    process: 'glue',
    materialType: 'plastic',
    colorHex: 0x8b5cf6,
    metalness: 0.38,
    roughness: 0.24,
    dimsM: { lenX: 0.22, lenY: 0.40, heightZ: 0.075, massKg: 1.1 },
    surfaceZ(u, v, d) {
      const edgeCurve = -0.24 * Math.pow(Math.abs(u), 2.4) - 0.16 * Math.pow(Math.abs(v), 2.8);
      const camIsland = 0.34 * Math.exp(-(Math.pow((u + 0.32) / 0.30, 2) + Math.pow((v - 0.46) / 0.26, 2)));
      const midChannel = -0.14 * Math.exp(-Math.pow((Math.abs(u) - 0.72) / 0.09, 2));
      return Math.max(0.010, d.heightZ * (0.64 + edgeCurve + camIsland + midChannel));
    },
  },

  // --- 3 TRANSPARENT AUTOMOTIVE OPTICAL INJECTION-MOLDED PARTS (1x2 RUNNER TREES) ---
  optical_lightguide_arc_1x2: {
    id: 'optical_lightguide_arc_1x2',
    group: 'optical_mold',
    name: '1出2 弧形车灯光导条连体件 (A型)',
    process: 'pick_cut_pack',
    materialType: 'transparent_pc',
    colorHex: 0xdff4ff,
    metalness: 0.05,
    roughness: 0.09,
    cavities: 2,
    opticalVariant: 'arc_lightguide',
    dimsM: { lenX: 0.220, lenY: 0.120, heightZ: 0.024, massKg: 0.14 },
    singleDimsM: { lenX: 0.212, lenY: 0.030, heightZ: 0.022, massKg: 0.055 },
  },
  optical_lens_array_1x2: {
    id: 'optical_lens_array_1x2',
    group: 'optical_mold',
    name: '1出2 阵列车灯光学透镜连体件 (B型)',
    process: 'pick_cut_pack',
    materialType: 'transparent_pc',
    colorHex: 0xe6f8ff,
    metalness: 0.05,
    roughness: 0.08,
    cavities: 2,
    opticalVariant: 'lens_array',
    dimsM: { lenX: 0.210, lenY: 0.115, heightZ: 0.026, massKg: 0.16 },
    singleDimsM: { lenX: 0.198, lenY: 0.032, heightZ: 0.024, massKg: 0.065 },
  },
  optical_lightguide_v_1x2: {
    id: 'optical_lightguide_v_1x2',
    group: 'optical_mold',
    name: '1出2 长臂 V 型光导条连体件 (C型)',
    process: 'pick_cut_pack',
    materialType: 'transparent_pc',
    colorHex: 0xd8f3ff,
    metalness: 0.05,
    roughness: 0.08,
    cavities: 2,
    opticalVariant: 'v_lightguide',
    dimsM: { lenX: 0.285, lenY: 0.140, heightZ: 0.020, massKg: 0.15 },
    singleDimsM: { lenX: 0.278, lenY: 0.036, heightZ: 0.018, massKg: 0.058 },
  },
};

export const SIM_PRODUCT_ORDER = Object.keys(SIM_PRODUCT_CATALOG);

export function getSimProductDef(productId) {
  return SIM_PRODUCT_CATALOG[productId] || null;
}

/**
 * Builds high-fidelity transparent PC/PMMA automotive optical molded parts (1x2 runner trees & trimmed singles).
 * Supports `partMode`: 'tree' (default 1x2 with sprue/runner & micro gate flashes),
 * 'single_left', 'single_right', or 'runner_only' (cut sprue scrap).
 */
export function buildOpticalMoldedVariant(productId, partMode = 'tree', options = {}) {
  const def = SIM_PRODUCT_CATALOG[productId] || SIM_PRODUCT_CATALOG.optical_lens_array_1x2;
  const scale = Math.max(0.25, Math.min(3.0, Number(options.scale ?? 1.0)));
  const showGateFlash = options.showGateFlash !== false && partMode === 'tree';
  const variant = def.opticalVariant || 'lens_array';
  const isOpaque = String(options.materialFinish || 'transparent') === 'opaque';
  const opaqueColorHex = options.opaqueColorHex ?? (variant === 'v_lightguide' ? 0x334155 : variant === 'lens_array' ? 0x1e293b : 0x475569);

  const group = new THREE.Group();
  group.name = `sim_product_root_${def.id}_${partMode}`;

  // Supports BOTH crystal-clear transparent PC/PMMA and opaque matte/gloss automotive polymer parts
  const pcMat = isOpaque
    ? new THREE.MeshPhysicalMaterial({
        color: opaqueColorHex,
        metalness: 0.14,
        roughness: 0.28,
        transparent: false,
        opacity: 1.0,
        clearcoat: 0.55,
        clearcoatRoughness: 0.22,
        side: THREE.DoubleSide,
      })
    : new THREE.MeshPhysicalMaterial({
        color: def.colorHex || 0xe6f8ff,
        metalness: 0.04,
        roughness: 0.08,
        transparent: true,
        opacity: 0.64,
        clearcoat: 1.0,
        clearcoatRoughness: 0.06,
        reflectivity: 0.92,
        ior: 1.58,
        side: THREE.DoubleSide,
      });
  const runnerMat = isOpaque
    ? new THREE.MeshPhysicalMaterial({
        color: 0x475569,
        metalness: 0.10,
        roughness: 0.36,
        transparent: false,
        opacity: 1.0,
      })
    : new THREE.MeshPhysicalMaterial({
        color: 0xcbe8f8,
        metalness: 0.02,
        roughness: 0.16,
        transparent: true,
        opacity: 0.56,
        clearcoat: 0.8,
      });
  const flashMat = new THREE.MeshStandardMaterial({
    color: 0xfde68a,
    emissive: 0xf59e0b,
    emissiveIntensity: 0.18,
    transparent: true,
    opacity: 0.72,
    roughness: 0.25,
  });
  const rimEdgeMat = new THREE.LineBasicMaterial({
    color: isOpaque ? 0xf59e0b : 0xbae6fd,
    transparent: true,
    opacity: isOpaque ? 0.42 : 0.52,
  });

  const addSolid = (parent, geo, mat, x, y, z, rx = 0, ry = 0, rz = 0, withEdges = true) => {
    const m = new THREE.Mesh(geo, mat);
    m.position.set(x, y, z);
    m.rotation.set(rx, ry, rz);
    m.castShadow = true;
    m.receiveShadow = true;
    m.userData.physicalRole = 'solid';
    parent.add(m);
    if (withEdges) {
      const edge = new THREE.LineSegments(new THREE.EdgesGeometry(geo, 32), rimEdgeMat);
      edge.userData.physicalRole = 'visual_effect';
      edge.userData.isNonCollidableVisual = true;
      m.add(edge);
    }
    return m;
  };

  // Single cavity builder (centered around y = 0, resting on z = 0)
  const buildSingleCavity = (mirrorSign = 1) => {
    const cavity = new THREE.Group();
    if (variant === 'lens_array') {
      // Product B (49s hero part): 7-cell thick-wall scalloped automotive optical lens array bar
      const L = 0.196 * scale;
      const W = 0.028 * scale;
      const H = 0.011 * scale;
      // Optical carrier spine & stepped locating flanges
      addSolid(cavity, new THREE.BoxGeometry(L, W * 0.72, H), pcMat, 0, 0, H * 0.5);
      addSolid(cavity, new THREE.BoxGeometry(L * 0.94, W * 1.06, H * 0.42), pcMat, 0, mirrorSign * W * 0.08, H * 0.21);
      // 7 crystalline domed optical lens cells along X
      const cellCount = 7;
      for (let i = 0; i < cellCount; i++) {
        const cx = (-0.5 + (i + 0.5) / cellCount) * (L * 0.88);
        addSolid(
          cavity,
          new THREE.CylinderGeometry(0.0105 * scale, 0.0122 * scale, 0.012 * scale, 14),
          pcMat,
          cx,
          mirrorSign * 0.001 * scale,
          H + 0.0055 * scale,
          Math.PI / 2,
          0,
          0,
          false
        );
        addSolid(
          cavity,
          new THREE.SphereGeometry(0.0098 * scale, 12, 8, 0, Math.PI * 2, 0, Math.PI * 0.55),
          pcMat,
          cx,
          mirrorSign * 0.001 * scale,
          H + 0.011 * scale,
          Math.PI / 2,
          0,
          0,
          false
        );
      }
      // End locating ears (non-optical clamping tabs)
      for (const sx of [-1, 1]) {
        addSolid(cavity, new THREE.BoxGeometry(0.014 * scale, 0.014 * scale, 0.008 * scale), pcMat, sx * (L * 0.5 + 0.004 * scale), 0, 0.004 * scale);
      }
    } else if (variant === 'arc_lightguide') {
      // Product A: Smooth curved automotive optical light-guide bar (watertight ExtrudeGeometry resting on z = 0)
      const segs = 24;
      const spanX = 0.205 * scale;
      const arcDepthY = 0.018 * scale * mirrorSign;
      const halfW = 0.0072 * scale;
      const bodyH = 0.0175 * scale;

      const centerPts = [];
      for (let i = 0; i <= segs; i++) {
        const u = -1 + (2 * i) / segs;
        const x = u * spanX * 0.5;
        const y = arcDepthY * (1 - u * u);
        // Tangent vector (dx/du, dy/du) -> normal in XY plane
        const tx = spanX * 0.5;
        const ty = -2 * arcDepthY * u;
        const tLen = Math.hypot(tx, ty) || 1;
        const nx = -ty / tLen;
        const ny = tx / tLen;
        centerPts.push({ x, y, nx, ny });
      }
      const shape = new THREE.Shape();
      for (let i = 0; i <= segs; i++) {
        const p = centerPts[i];
        const ox = p.x + p.nx * halfW;
        const oy = p.y + p.ny * halfW;
        if (i === 0) shape.moveTo(ox, oy);
        else shape.lineTo(ox, oy);
      }
      for (let i = segs; i >= 0; i--) {
        const p = centerPts[i];
        const ix = p.x - p.nx * halfW;
        const iy = p.y - p.ny * halfW;
        shape.lineTo(ix, iy);
      }
      shape.closePath();

      const arcGeo = new THREE.ExtrudeGeometry(shape, {
        depth: bodyH,
        bevelEnabled: false,
        curveSegments: 1,
      });
      addSolid(cavity, arcGeo, pcMat, 0, 0, 0, 0, 0, 0, true);

      // Raised smooth optical diffuser rib along the crown of the arc
      const ribShape = new THREE.Shape();
      const ribHalfW = 0.0038 * scale;
      for (let i = 0; i <= segs; i++) {
        const p = centerPts[i];
        const ox = p.x + p.nx * ribHalfW;
        const oy = p.y + p.ny * ribHalfW;
        if (i === 0) ribShape.moveTo(ox, oy);
        else ribShape.lineTo(ox, oy);
      }
      for (let i = segs; i >= 0; i--) {
        const p = centerPts[i];
        const ix = p.x - p.nx * ribHalfW;
        const iy = p.y - p.ny * ribHalfW;
        ribShape.lineTo(ix, iy);
      }
      ribShape.closePath();
      const ribGeo = new THREE.ExtrudeGeometry(ribShape, {
        depth: 0.0045 * scale,
        bevelEnabled: false,
        curveSegments: 1,
      });
      addSolid(cavity, ribGeo, pcMat, 0, 0, bodyH - 0.0005 * scale, 0, 0, 0, false);

      // End mounting clip feet fused smoothly with both tips of the arc
      for (const sx of [-1, 1]) {
        addSolid(cavity, new THREE.BoxGeometry(0.016 * scale, 0.018 * scale, 0.011 * scale), pcMat, sx * spanX * 0.485, 0, 0.0055 * scale);
      }
    } else {
      // Product C: Long slender V-shaped boomerang light-guide bar
      const armLen = 0.145 * scale;
      const bendY = 0.022 * scale * mirrorSign;
      for (const sx of [-1, 1]) {
        const ang = sx * mirrorSign * 0.19;
        addSolid(
          cavity,
          new THREE.BoxGeometry(armLen, 0.013 * scale, 0.015 * scale),
          pcMat,
          sx * (armLen * 0.46),
          bendY * 0.35,
          0.0075 * scale,
          0,
          0,
          -ang
        );
        // Cylindrical optical diffuser rib on top
        addSolid(
          cavity,
          new THREE.CylinderGeometry(0.0055 * scale, 0.0055 * scale, armLen * 0.92, 10),
          pcMat,
          sx * (armLen * 0.46),
          bendY * 0.35,
          0.015 * scale,
          0,
          0,
          Math.PI / 2 - ang,
          false
        );
      }
      // Apex coupler prism aligned flush with V-arm apex intersection
      addSolid(cavity, new THREE.BoxGeometry(0.028 * scale, 0.018 * scale, 0.018 * scale), pcMat, 0, bendY * 0.88, 0.009 * scale);
    }
    return cavity;
  };

  const cavityOffsetY = (variant === 'v_lightguide' ? 0.044 : 0.036) * scale;

  // Analytical inner-wall junction Y at transverse gate coordinate x = ±gx so sub-runners fuse solidly with zero air gap
  const getGateGeometrySpec = () => {
    const spanX = (variant === 'v_lightguide' ? 0.165 : 0.125) * scale;
    const gx = spanX * 0.38;
    let innerWallY;
    if (variant === 'arc_lightguide') {
      const arcSpanX = 0.205 * scale;
      const u = gx / (arcSpanX * 0.5);
      const yCenter = cavityOffsetY + 0.018 * scale * (1 - u * u);
      const slope = (-2 * 0.018 * u) / (0.205 * 0.5);
      const halfY = (0.0072 * scale) * Math.hypot(1, slope);
      innerWallY = yCenter - halfY;
    } else if (variant === 'v_lightguide') {
      const armLen = 0.145 * scale;
      const xCenter = armLen * 0.46;
      const yCenterLocal = 0.022 * scale * 0.35;
      const yCenter = cavityOffsetY + yCenterLocal - (gx - xCenter) * Math.tan(0.19);
      const halfY = (0.0065 * scale) / Math.cos(0.19);
      innerWallY = yCenter - halfY;
    } else {
      // lens_array: stepped flange inner face
      innerWallY = cavityOffsetY - 0.0126 * scale;
    }
    return { spanX, gx, innerWallY };
  };

  // Central injection runner / sprue tree (rests on z = 0..0.018)
  const buildRunnerTree = () => {
    const runner = new THREE.Group();
    const { spanX, gx, innerWallY } = getGateGeometrySpec();
    // In 'tree' mode penetrate ~5 mm cleanly into both cavities (solid union, zero air gap);
    // in 'runner_only' mode stop cleanly right at the trimmed gate cut plane.
    const embedDepth = partMode === 'runner_only' ? -0.001 * scale : 0.0052 * scale;
    const gateSpanY = 2 * (innerWallY + embedDepth);
    const rMain = 0.0042 * scale;
    const rSub = 0.0028 * scale;
    // Main central cold-runner spine along X
    addSolid(runner, new THREE.CylinderGeometry(rMain, rMain, spanX, 10), runnerMat, 0, 0, 0.006 * scale, 0, 0, Math.PI / 2, false);
    // Vertical injection sprue stub (center boss — robot non-optical grip handle!)
    addSolid(runner, new THREE.CylinderGeometry(0.0046 * scale, 0.0062 * scale, 0.018 * scale, 12), runnerMat, 0, 0, 0.009 * scale, Math.PI / 2, 0, 0, false);
    // Dual transverse sub-runners / gates connecting left & right cavities seamlessly
    for (const xPos of [-gx, gx]) {
      addSolid(runner, new THREE.CylinderGeometry(rSub, rSub, gateSpanY, 8), runnerMat, xPos, 0, 0.0058 * scale, 0, 0, 0, false);
      if (showGateFlash) {
        // Tiny amber-tinted micro gate-vestige/flash markers right at the cut junction (removed after deburring!)
        for (const sy of [-1, 1]) {
          addSolid(
            runner,
            new THREE.BoxGeometry(0.0062 * scale, 0.0048 * scale, 0.0045 * scale),
            flashMat,
            xPos,
            sy * (innerWallY - 0.0006 * scale),
            0.0058 * scale,
            0,
            0,
            0,
            false
          );
        }
      }
    }
    return runner;
  };

  if (partMode === 'single_left') {
    const c = buildSingleCavity(1);
    group.add(c);
  } else if (partMode === 'single_right') {
    const c = buildSingleCavity(-1);
    group.add(c);
  } else if (partMode === 'runner_only') {
    group.add(buildRunnerTree());
  } else {
    const leftC = buildSingleCavity(1);
    leftC.position.y = cavityOffsetY;
    const rightC = buildSingleCavity(-1);
    rightC.position.y = -cavityOffsetY;
    group.add(leftC, rightC, buildRunnerTree());
  }

  group.userData.opticalProductId = def.id;
  group.userData.partMode = partMode;
  return group;
}

/**
 * Builds a closed solid Z-up Three.js Group for a self-built simulation workpiece (resting on z = 0).
 */
export function buildSimProductGroup(productId, options = {}) {
  const def = SIM_PRODUCT_CATALOG[productId] || SIM_PRODUCT_CATALOG.weld_l_bracket;
  if (def.group === 'optical_mold' || typeof def.surfaceZ !== 'function') {
    return buildOpticalMoldedVariant(def.id, options.partMode || 'tree', options);
  }
  const scale = Math.max(0.25, Math.min(3.0, Number(options.scale ?? 1.0)));
  const d = {
    lenX: def.dimsM.lenX * scale,
    lenY: def.dimsM.lenY * scale,
    heightZ: def.dimsM.heightZ * scale,
  };

  const segU = 36;
  const segV = 44;
  const positions = [];
  const indices = [];

  const minFloorZ = d.heightZ * 0.28;
  for (let iu = 0; iu <= segU; iu++) {
    const u = -1 + (2 * iu) / segU;
    for (let iv = 0; iv <= segV; iv++) {
      const v = -1 + (2 * iv) / segV;
      const x = u * d.lenX * 0.5;
      const y = v * d.lenY * 0.5;
      const z = Math.max(minFloorZ, def.surfaceZ(u, v, d));
      positions.push(x, y, z);
    }
  }

  const stride = segV + 1;
  for (let iu = 0; iu < segU; iu++) {
    for (let iv = 0; iv < segV; iv++) {
      const a = iu * stride + iv;
      const b = (iu + 1) * stride + iv;
      const c = (iu + 1) * stride + (iv + 1);
      const dd = iu * stride + (iv + 1);
      indices.push(a, b, c, a, c, dd);
    }
  }

  // Side skirts down to z = 0
  const addSkirt = (ringIndices) => {
    const startIdx = positions.length / 3;
    for (const topIdx of ringIndices) {
      positions.push(positions[topIdx * 3], positions[topIdx * 3 + 1], 0);
    }
    for (let i = 0; i < ringIndices.length - 1; i++) {
      const t0 = ringIndices[i];
      const t1 = ringIndices[i + 1];
      const b0 = startIdx + i;
      const b1 = startIdx + i + 1;
      indices.push(t0, b0, b1, t0, b1, t1);
    }
  };

  const edgeU0 = [];
  const edgeU1 = [];
  const edgeV0 = [];
  const edgeV1 = [];
  for (let iv = 0; iv <= segV; iv++) {
    edgeU0.push(0 * stride + iv);
    edgeU1.push(segU * stride + (segV - iv));
  }
  for (let iu = 0; iu <= segU; iu++) {
    edgeV0.push((segU - iu) * stride + 0);
    edgeV1.push(iu * stride + segV);
  }
  addSkirt(edgeU0);
  addSkirt(edgeV1);
  addSkirt(edgeU1);
  addSkirt(edgeV0);

  // Bottom closure face at z = 0
  const bStart = positions.length / 3;
  const hx = d.lenX * 0.5;
  const hy = d.lenY * 0.5;
  positions.push(-hx, -hy, 0, hx, -hy, 0, hx, hy, 0, -hx, hy, 0);
  indices.push(bStart, bStart + 2, bStart + 1, bStart, bStart + 3, bStart + 2);

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setIndex(indices);
  geo.computeVertexNormals();

  const mat = new THREE.MeshStandardMaterial({
    color: def.colorHex,
    metalness: def.metalness,
    roughness: def.roughness,
    side: THREE.DoubleSide,
  });

  const mesh = new THREE.Mesh(geo, mat);
  mesh.name = `sim_product_${def.id}`;
  mesh.castShadow = true;
  mesh.receiveShadow = true;

  const group = new THREE.Group();
  group.name = `sim_product_root_${def.id}`;
  group.add(mesh);
  return group;
}
