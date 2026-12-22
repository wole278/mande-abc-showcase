import * as THREE from '../vendor/three/build/three.module.js';

const DEG2RAD = Math.PI / 180;

function makeMat(hex, metalness = 0.55, roughness = 0.35, extra = {}) {
  return new THREE.MeshStandardMaterial({ color: hex, metalness, roughness, ...extra });
}

function addBox(parent, sx, sy, sz, x, y, z, mat, castShadow = true) {
  const m = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), mat);
  m.position.set(x, y, z);
  m.castShadow = castShadow;
  m.receiveShadow = true;
  parent.add(m);
  return m;
}

function addCylZ(parent, rTop, rBot, h, x, y, z, mat, seg = 24) {
  const geo = new THREE.CylinderGeometry(rTop, rBot, h, seg);
  geo.rotateX(Math.PI / 2);
  const m = new THREE.Mesh(geo, mat);
  m.position.set(x, y, z);
  m.castShadow = true;
  m.receiveShadow = true;
  parent.add(m);
  return m;
}

function addCylX(parent, rTop, rBot, h, x, y, z, mat, seg = 20) {
  const geo = new THREE.CylinderGeometry(rTop, rBot, h, seg);
  geo.rotateZ(Math.PI / 2);
  const m = new THREE.Mesh(geo, mat);
  m.position.set(x, y, z);
  m.castShadow = true;
  m.receiveShadow = true;
  parent.add(m);
  return m;
}

function addCylY(parent, rTop, rBot, h, x, y, z, mat, seg = 20) {
  const geo = new THREE.CylinderGeometry(rTop, rBot, h, seg);
  const m = new THREE.Mesh(geo, mat);
  m.position.set(x, y, z);
  m.castShadow = true;
  m.receiveShadow = true;
  parent.add(m);
  return m;
}

function markVfx(obj) {
  if (!obj) return obj;
  obj.userData.physicalRole = 'visual_effect';
  obj.userData.isToolVfx = true;
  obj.userData.isNonCollidableVisual = true;
  if (typeof obj.traverse === 'function') {
    obj.traverse((c) => {
      c.userData.physicalRole = 'visual_effect';
      c.userData.isToolVfx = true;
      c.userData.isNonCollidableVisual = true;
    });
  }
  return obj;
}

function addStatusLedStrip(parent, w, x, y, z, ledHex, count = 4) {
  addBox(parent, w, 0.004, 0.011, x, y, z, makeMat(0x0f172a, 0.3, 0.5), false);
  const ledMat = new THREE.MeshStandardMaterial({
    color: ledHex,
    emissive: ledHex,
    emissiveIntensity: 1.4,
    roughness: 0.25,
  });
  const step = w / (count + 1);
  for (let i = 0; i < count; i++) {
    addBox(parent, step * 0.55, 0.005, 0.006, x - w * 0.5 + step * (i + 1), y + 0.001, z, ledMat, false);
  }
}

function addTubeCurve(parent, pts, radius, mat) {
  const curve = new THREE.CatmullRomCurve3(pts);
  const geo = new THREE.TubeGeometry(curve, 20, radius, 10, false);
  const m = new THREE.Mesh(geo, mat);
  m.castShadow = true;
  parent.add(m);
  return m;
}

/**
 * Builds any of the 15 industrial grasping modules (authored along -Z from ISO flange Z=0).
 * Colors faithfully follow the reference industrial taxonomy:
 *   01-05 Mechanical Clamping (silver + orange + charcoal rubber)
 *   06-10 Adhesion & Suction (silver + industrial blue + copper/gold)
 *   11-15 Soft & Special Grasping (silver + emerald green + stainless)
 */
export function buildGripperTool(toolId, p = {}, bodyGroup) {
  const silverAlu = makeMat(0xd4dce6, 0.78, 0.28);
  const midSteel = makeMat(0x475569, 0.72, 0.36);
  const darkMetal = makeMat(0x1f2937, 0.65, 0.40);
  const rubberMat = makeMat(0x111827, 0.12, 0.85);
  const orangeMat = makeMat(0xea580c, 0.45, 0.36);
  const blueMat = makeMat(0x2563eb, 0.42, 0.35);
  const cyanMat = makeMat(0x0284c7, 0.40, 0.35);
  const copperMat = makeMat(0xd97706, 0.86, 0.24);
  const goldMat = makeMat(0xeab308, 0.78, 0.30);
  const greenMat = makeMat(0x10b981, 0.22, 0.50);
  const darkGreenMat = makeMat(0x047857, 0.32, 0.44);
  const whiteMat = makeMat(0xf1f5f9, 0.25, 0.42);

  // Common wrist collar below ISO flange
  addCylZ(bodyGroup, 0.032, 0.036, 0.014, 0, 0, -0.022, darkMetal, 28);
  addCylZ(bodyGroup, 0.026, 0.028, 0.012, 0, 0, -0.034, silverAlu, 28);

  const tcpLocal = new THREE.Vector3(0, 0, -0.16);
  let workPointLocal = null;
  const engagementMode = 'contact_conformal';
  let recommendedStandoffMm = 0;
  let updateVfx = () => {};
  let toolApi = null;

  // ==================== 01. PARALLEL JAW GRIPPER ====================
  if (toolId === 'grip_parallel') {
    const strokeM = Math.max(0.02, Math.min(0.45, Number(p.strokeMm ?? 140) / 1000));
    const fingerLenM = Math.max(0.025, Math.min(0.28, Number(p.fingerLenMm ?? 90) / 1000));
    const jawW = Math.max(0.012, Math.min(0.15, Number(p.jawWidthMm ?? 36) / 1000));
    const open01 = Math.max(0, Math.min(1, Number(p.openPct ?? 65) / 100));

    const bodyL = Math.max(0.09, strokeM + 0.075);
    const bodyW = Math.max(0.044, jawW * 1.15);
    const bodyH = 0.046;
    const bodyZ = -0.040 - bodyH * 0.5;

    // Linear rail housing + dark end caps + recessed precision rail + LED status
    addBox(bodyGroup, bodyL, bodyW, bodyH, 0, 0, bodyZ, silverAlu);
    addBox(bodyGroup, 0.016, bodyW + 0.004, bodyH + 0.006, -bodyL * 0.5 - 0.006, 0, bodyZ, darkMetal);
    addBox(bodyGroup, 0.016, bodyW + 0.004, bodyH + 0.006, bodyL * 0.5 + 0.006, 0, bodyZ, darkMetal);
    addBox(bodyGroup, bodyL * 0.88, bodyW + 0.002, 0.010, 0, 0, bodyZ - bodyH * 0.35, midSteel);
    addStatusLedStrip(bodyGroup, Math.min(0.06, bodyL * 0.35), 0, bodyW * 0.5 + 0.002, bodyZ, 0xf97316, 4);

    // Twin sliding jaws
    const jawThick = Math.max(0.016, Math.min(0.032, strokeM * 0.14));
    const padThick = Math.max(0.006, jawThick * 0.35);
    const makeJaw = (sign) => {
      const g = new THREE.Group();
      addBox(g, jawThick * 1.35, bodyW * 0.82, 0.022, 0, 0, bodyZ - bodyH * 0.5 - 0.010, darkMetal);
      addBox(g, jawThick, jawW, fingerLenM, 0, 0, bodyZ - bodyH * 0.5 - 0.020 - fingerLenM * 0.5, orangeMat);
      // High-friction dark rubber pad on inner grasping face
      addBox(
        g,
        padThick,
        jawW * 0.94,
        fingerLenM * 0.72,
        -sign * (jawThick * 0.5 + padThick * 0.45),
        0,
        bodyZ - bodyH * 0.5 - 0.020 - fingerLenM * 0.62,
        rubberMat
      );
      bodyGroup.add(g);
      return g;
    };
    const leftJaw = makeJaw(-1);
    const rightJaw = makeJaw(1);

    const setOpening = (frac) => {
      const halfGap = Math.max(jawThick * 0.5 + padThick + 0.002, (strokeM * 0.5) * frac + jawThick * 0.5 + padThick);
      leftJaw.position.x = -halfGap;
      rightJaw.position.x = halfGap;
    };
    setOpening(open01);

    const tipZ = bodyZ - bodyH * 0.5 - 0.020 - fingerLenM * 0.75;
    tcpLocal.set(0, 0, tipZ);
    updateVfx = (_dt, jogActive, elapsed) => {
      const f = jogActive ? 0.12 + 0.88 * (0.5 + 0.5 * Math.sin(elapsed * 3.0)) : open01;
      setOpening(f);
    };
  }

  // ==================== 02. ANGULAR GRIPPER ====================
  else if (toolId === 'grip_angular') {
    const bodyW = Math.max(0.045, Math.min(0.38, Number(p.bodyWidthMm ?? 130) / 1000));
    const fingerLenM = Math.max(0.035, Math.min(0.30, Number(p.fingerLenMm ?? 105) / 1000));
    const maxAngRad = Math.max(20, Math.min(120, Number(p.maxAngleDeg ?? 60))) * DEG2RAD;
    const open01 = Math.max(0, Math.min(1, Number(p.openPct ?? 60) / 100));

    const bodyD = Math.max(0.046, bodyW * 0.42);
    const bodyH = 0.048;
    const bodyZ = -0.040 - bodyH * 0.5;

    addBox(bodyGroup, bodyW, bodyD, bodyH, 0, 0, bodyZ, silverAlu);
    addStatusLedStrip(bodyGroup, Math.min(0.05, bodyW * 0.4), 0, bodyD * 0.5 + 0.002, bodyZ + 0.004, 0x38bdf8, 3);

    const pivotX = bodyW * 0.38;
    const pivotZ = bodyZ - bodyH * 0.45;
    const makePivotJaw = (sign) => {
      const piv = new THREE.Group();
      piv.position.set(sign * pivotX, 0, pivotZ);
      addCylY(piv, 0.015, 0.015, bodyD * 1.15, 0, 0, 0, darkMetal, 20);
      addCylY(piv, 0.008, 0.008, bodyD * 1.24, 0, 0, 0, orangeMat, 16);
      // Two-segment angled finger for clean curved enclosure
      const seg1 = fingerLenM * 0.52;
      const seg2 = fingerLenM * 0.52;
      addBox(piv, 0.020, bodyD * 0.62, seg1, sign * 0.010, 0, -seg1 * 0.5, orangeMat);
      addCylY(piv, 0.011, 0.011, bodyD * 0.72, sign * 0.010, 0, -seg1, darkMetal, 16);
      const lower = new THREE.Group();
      lower.position.set(sign * 0.010, 0, -seg1);
      lower.rotation.y = sign * 0.34;
      addBox(lower, 0.018, bodyD * 0.58, seg2, 0, 0, -seg2 * 0.5, orangeMat);
      addBox(lower, 0.008, bodyD * 0.56, seg2 * 0.76, -sign * 0.011, 0, -seg2 * 0.56, rubberMat);
      piv.add(lower);
      bodyGroup.add(piv);
      return piv;
    };
    const leftPiv = makePivotJaw(-1);
    const rightPiv = makePivotJaw(1);

    const applyAng = (frac) => {
      const half = maxAngRad * 0.5 * (frac - 0.15);
      leftPiv.rotation.y = half;
      rightPiv.rotation.y = -half;
    };
    applyAng(open01);

    tcpLocal.set(0, 0, pivotZ - fingerLenM * 0.82);
    updateVfx = (_dt, jogActive, elapsed) => {
      const f = jogActive ? 0.1 + 0.9 * (0.5 + 0.5 * Math.sin(elapsed * 2.8)) : open01;
      applyAng(f);
    };
  }

  // ==================== 03. THREE-JAW CENTRIC GRIPPER ====================
  else if (toolId === 'grip_three_jaw') {
    const outerD = Math.max(0.05, Math.min(0.46, Number(p.outerDiamMm ?? 160) / 1000));
    const fingerLenM = Math.max(0.025, Math.min(0.26, Number(p.fingerLenMm ?? 85) / 1000));
    const open01 = Math.max(0, Math.min(1, Number(p.openPct ?? 60) / 100));

    const hubR = Math.max(0.028, outerD * 0.24);
    const armLen = Math.max(0.032, outerD * 0.42);
    const hubZ = -0.062;
    addCylZ(bodyGroup, hubR, hubR * 1.05, 0.044, 0, 0, hubZ, silverAlu, 32);
    addCylZ(bodyGroup, hubR * 0.85, hubR * 0.85, 0.010, 0, 0, hubZ + 0.024, orangeMat, 28);

    const jaws = [];
    const jawThick = Math.max(0.014, outerD * 0.10);
    for (let i = 0; i < 3; i++) {
      const ang = (i * 120) * DEG2RAD;
      const armGrp = new THREE.Group();
      armGrp.rotation.z = ang;
      // Radial linear guide housing
      addBox(armGrp, armLen, jawThick * 1.7, 0.034, armLen * 0.5, 0, hubZ, silverAlu);
      addBox(armGrp, armLen * 0.85, jawThick * 0.7, 0.008, armLen * 0.5, 0, hubZ - 0.018, darkMetal);

      // Sliding jaw along +X in armGrp
      const slider = new THREE.Group();
      addBox(slider, jawThick * 1.2, jawThick * 1.4, 0.018, 0, 0, hubZ - 0.024, darkMetal);
      addBox(slider, jawThick, jawThick * 1.25, fingerLenM, 0, 0, hubZ - 0.032 - fingerLenM * 0.5, orangeMat);
      addBox(slider, jawThick * 0.35, jawThick * 1.15, fingerLenM * 0.72, -jawThick * 0.55, 0, hubZ - 0.032 - fingerLenM * 0.62, rubberMat);
      armGrp.add(slider);
      bodyGroup.add(armGrp);
      jaws.push(slider);
    }

    const applyRadial = (frac) => {
      const rMin = jawThick * 0.95;
      const rMax = Math.max(rMin + 0.01, armLen - jawThick * 0.7);
      const r = rMin + (rMax - rMin) * frac;
      for (const j of jaws) j.position.x = r;
    };
    applyRadial(open01);

    tcpLocal.set(0, 0, hubZ - 0.032 - fingerLenM * 0.75);
    updateVfx = (_dt, jogActive, elapsed) => {
      const f = jogActive ? 0.1 + 0.9 * (0.5 + 0.5 * Math.sin(elapsed * 3.0)) : open01;
      applyRadial(f);
    };
  }

  // ==================== 04. ADAPTIVE UNDERACTUATED FINGERS ====================
  else if (toolId === 'grip_adaptive_fingers') {
    const spanM = Math.max(0.045, Math.min(0.42, Number(p.spanMm ?? 150) / 1000));
    const fingerLenM = Math.max(0.05, Math.min(0.32, Number(p.fingerLenMm ?? 120) / 1000));
    const curl01 = Math.max(0, Math.min(1, Number(p.curlPct ?? 45) / 100));

    const palmW = Math.max(0.055, spanM * 0.72);
    const palmD = Math.max(0.042, spanM * 0.28);
    const palmZ = -0.058;
    addBox(bodyGroup, palmW, palmD, 0.038, 0, 0, palmZ, silverAlu);
    addStatusLedStrip(bodyGroup, Math.min(0.05, palmW * 0.45), 0, palmD * 0.5 + 0.002, palmZ, 0x38bdf8, 4);

    const l1 = fingerLenM * 0.42;
    const l2 = fingerLenM * 0.34;
    const l3 = fingerLenM * 0.28;
    const fw = Math.max(0.016, palmD * 0.55);

    const makeAdaptiveFinger = (sign) => {
      const j1 = new THREE.Group();
      j1.position.set(sign * palmW * 0.42, 0, palmZ - 0.018);
      addCylY(j1, 0.011, 0.011, fw * 1.25, 0, 0, 0, darkMetal, 16);
      addBox(j1, 0.016, fw, l1, 0, 0, -l1 * 0.5, darkMetal);
      addBox(j1, 0.006, fw * 0.85, l1 * 0.78, -sign * 0.009, 0, -l1 * 0.5, orangeMat);

      const j2 = new THREE.Group();
      j2.position.set(0, 0, -l1);
      addCylY(j2, 0.010, 0.010, fw * 1.22, 0, 0, 0, silverAlu, 16);
      addBox(j2, 0.015, fw * 0.94, l2, 0, 0, -l2 * 0.5, darkMetal);
      addBox(j2, 0.006, fw * 0.82, l2 * 0.78, -sign * 0.0085, 0, -l2 * 0.5, orangeMat);
      j1.add(j2);

      const j3 = new THREE.Group();
      j3.position.set(0, 0, -l2);
      addCylY(j3, 0.009, 0.009, fw * 1.15, 0, 0, 0, silverAlu, 14);
      addBox(j3, 0.013, fw * 0.86, l3, 0, 0, -l3 * 0.5, darkMetal);
      addBox(j3, 0.006, fw * 0.78, l3 * 0.82, -sign * 0.0075, 0, -l3 * 0.5, orangeMat);
      j2.add(j3);

      bodyGroup.add(j1);
      return { j1, j2, j3, sign };
    };
    const fingers = [makeAdaptiveFinger(-1), makeAdaptiveFinger(1)];

    const applyCurl = (frac) => {
      for (const f of fingers) {
        // Negative sign wraps inward toward center
        f.j1.rotation.y = f.sign * (-0.52 + frac * 0.25);
        f.j2.rotation.y = f.sign * (0.35 + frac * 0.55);
        f.j3.rotation.y = f.sign * (0.20 + frac * 0.65);
      }
    };
    applyCurl(curl01);

    tcpLocal.set(0, 0, palmZ - 0.018 - fingerLenM * 0.78);
    updateVfx = (_dt, jogActive, elapsed) => {
      const f = jogActive ? 0.5 + 0.5 * Math.sin(elapsed * 2.6) : curl01;
      applyCurl(f);
    };
  }

  // ==================== 05. FIN RAY ADAPTIVE FINGERS ====================
  else if (toolId === 'grip_fin_ray') {
    const spanM = Math.max(0.045, Math.min(0.45, Number(p.spanMm ?? 160) / 1000));
    const fingerLenM = Math.max(0.05, Math.min(0.30, Number(p.fingerLenMm ?? 125) / 1000));
    const conform01 = Math.max(0, Math.min(1, Number(p.conformPct ?? 40) / 100));

    const railL = Math.max(0.09, spanM + 0.06);
    const railD = Math.max(0.036, spanM * 0.20);
    const railZ = -0.055;
    addBox(bodyGroup, railL, railD, 0.034, 0, 0, railZ, silverAlu);
    addStatusLedStrip(bodyGroup, Math.min(0.05, railL * 0.35), 0, railD * 0.5 + 0.002, railZ, 0xf97316, 4);

    // Triangular compliant ribbed Fin Ray fingers (segmented ribs so they smoothly bend!)
    const ribCount = 7;
    const baseThick = Math.max(0.024, fingerLenM * 0.28);
    const fw = Math.max(0.020, railD * 0.72);

    const buildFinFinger = (sign) => {
      const rootF = new THREE.Group();
      rootF.position.set(sign * spanM * 0.44, 0, railZ - 0.017);
      const segs = [];
      let parentSeg = rootF;
      const dz = fingerLenM / ribCount;
      for (let i = 0; i < ribCount; i++) {
        const g = new THREE.Group();
        g.position.set(0, 0, i === 0 ? 0 : -dz);
        const t0 = 1 - i / ribCount;
        const t1 = 1 - (i + 1) / ribCount;
        const wMid = Math.max(0.005, baseThick * (t0 + t1) * 0.5);
        // Inner compliant belly strip + outer diagonal rib + horizontal cross-strut
        addBox(g, 0.005, fw, dz * 1.04, 0, 0, -dz * 0.5, orangeMat);
        addBox(g, 0.005, fw, dz * 1.08, sign * wMid, 0, -dz * 0.5, darkMetal);
        addBox(g, wMid, fw * 0.88, 0.004, sign * wMid * 0.5, 0, -dz * 0.5, orangeMat);
        parentSeg.add(g);
        segs.push(g);
        parentSeg = g;
      }
      bodyGroup.add(rootF);
      return { rootF, segs, sign };
    };
    const fins = [buildFinFinger(-1), buildFinFinger(1)];

    const applyConform = (frac) => {
      for (const fn of fins) {
        fn.rootF.position.x = fn.sign * (spanM * 0.44 - frac * spanM * 0.14);
        fn.segs.forEach((g, idx) => {
          // Fin-ray effect: base bulges slightly outward, tip wraps inward around contour
          const bend = idx < 2 ? -fn.sign * frac * 0.12 : fn.sign * frac * 0.18;
          g.rotation.y = bend;
        });
      }
    };
    applyConform(conform01);

    tcpLocal.set(0, 0, railZ - 0.017 - fingerLenM * 0.72);
    const holdAnchor = new THREE.Group();
    holdAnchor.name = 'grip_fin_ray_hold_anchor';
    holdAnchor.position.copy(tcpLocal);
    bodyGroup.add(holdAnchor);
    let liveConform = conform01;
    toolApi = {
      setActiveTcp() {},
      setGripOpenPct(pct) {
        const open01 = Math.max(0, Math.min(1, Number(pct) / 100));
        liveConform = Math.max(0.05, Math.min(0.95, 1.0 - open01 * 0.85));
        applyConform(liveConform);
      },
      setFoamVacuumPct() {},
      getHoldAnchor() {
        return holdAnchor;
      },
    };
    updateVfx = (_dt, jogActive, elapsed) => {
      const f = jogActive ? 0.5 + 0.5 * Math.sin(elapsed * 2.8) : liveConform;
      applyConform(f);
    };
  }

  // ==================== 06. VACUUM CUP ====================
  else if (toolId === 'grip_vacuum_cup') {
    const cupD = Math.max(0.015, Math.min(0.28, Number(p.cupDiamMm ?? 80) / 1000));
    const belH = Math.max(0.02, Math.min(0.16, Number(p.bellowsHeightMm ?? 55) / 1000));
    const extM = Math.max(0.0, Math.min(0.24, Number(p.extensionMm ?? 0) / 1000));
    const cupCount = Number(p.cupCount ?? 1);
    const spreadM = Math.max(cupD * 1.2, Math.min(0.65, Number(p.cupSpreadMm ?? 140) / 1000));
    const vac01 = Math.max(0, Math.min(1, Number(p.vacuumPct ?? 85) / 100));

    // Vacuum generator manifold + analog pressure gauge + blue pneumatic tube (kept high near ISO flange for deep-box clearance!)
    const manZ = -0.062;
    addBox(bodyGroup, 0.068, 0.048, 0.042, 0, 0, manZ, silverAlu);
    addStatusLedStrip(bodyGroup, 0.036, 0, 0.025, manZ, 0x38bdf8, 4);

    // Side analog vacuum gauge
    const gaugeX = 0.056;
    addCylY(bodyGroup, 0.022, 0.022, 0.016, gaugeX, 0, manZ, darkMetal, 24);
    addCylY(bodyGroup, 0.018, 0.018, 0.017, gaugeX, 0, manZ, whiteMat, 24);
    const needle = addBox(bodyGroup, 0.0025, 0.003, 0.014, gaugeX, 0.010, manZ, makeMat(0xef4444, 0.2, 0.3), false);
    // Blue supply loop on opposite side
    addTubeCurve(
      bodyGroup,
      [
        new THREE.Vector3(-0.034, 0, manZ + 0.006),
        new THREE.Vector3(-0.066, 0, manZ - 0.008),
        new THREE.Vector3(-0.056, 0, manZ - 0.038),
        new THREE.Vector3(-0.016, 0, manZ - 0.040),
      ],
      0.0055,
      blueMat
    );

    // Optional slim anodized Z-extension stem (for deep EU turnover box / magazine reach without wrist-rim collision)
    if (extM > 0.005) {
      const stemTopZ = manZ - 0.021;
      const stemBotZ = stemTopZ - extM;
      addCylZ(bodyGroup, 0.018, 0.016, 0.016, 0, 0, stemTopZ - 0.008, darkMetal, 20);
      addCylZ(bodyGroup, 0.012, 0.012, extM, 0, 0, (stemTopZ + stemBotZ) * 0.5, silverAlu, 20);
      addCylZ(bodyGroup, 0.015, 0.017, 0.014, 0, 0, stemBotZ + 0.007, darkMetal, 20);
    }

    const positions = cupCount === 1
      ? [[0, 0]]
      : cupCount === 2
        ? [[-spreadM * 0.5, 0], [spreadM * 0.5, 0]]
        : [
          [-spreadM * 0.5, -spreadM * 0.35],
          [spreadM * 0.5, -spreadM * 0.35],
          [-spreadM * 0.5, spreadM * 0.35],
          [spreadM * 0.5, spreadM * 0.35],
        ];

    const beamZ = manZ - 0.032 - extM;
    if (cupCount === 2) {
      addBox(bodyGroup, spreadM + 0.036, 0.028, 0.020, 0, 0, beamZ, silverAlu);
    } else if (cupCount >= 4) {
      addBox(bodyGroup, spreadM + 0.04, 0.032, 0.022, 0, -spreadM * 0.35, beamZ, silverAlu);
      addBox(bodyGroup, spreadM + 0.04, 0.032, 0.022, 0, spreadM * 0.35, beamZ, silverAlu);
      addBox(bodyGroup, 0.034, spreadM * 0.72 + 0.04, 0.022, 0, 0, beamZ, silverAlu);
    }

    const cupBaseZ = cupCount === 1 ? manZ - 0.024 - extM : beamZ - 0.012;
    const cupGroups = [];
    const suctionRings = [];
    for (const [cx, cy] of positions) {
      const cg = new THREE.Group();
      cg.position.set(cx, cy, cupBaseZ);
      addCylZ(cg, cupD * 0.24, cupD * 0.28, 0.014, 0, 0, -0.007, midSteel, 20);
      // 2.5 bellows convolutions
      const convs = 3;
      const segH = (belH * 0.65) / convs;
      for (let k = 0; k < convs; k++) {
        const zc = -0.014 - segH * (k + 0.5);
        addCylZ(cg, cupD * 0.24, cupD * 0.38, segH * 0.52, 0, 0, zc + segH * 0.24, blueMat, 24);
        addCylZ(cg, cupD * 0.38, cupD * 0.24, segH * 0.52, 0, 0, zc - segH * 0.24, cyanMat, 24);
      }
      // Wide flared sealing lip
      const lipH = belH * 0.35;
      addCylZ(cg, cupD * 0.28, cupD * 0.50, lipH, 0, 0, -0.014 - belH * 0.65 - lipH * 0.5, blueMat, 28);
      bodyGroup.add(cg);
      cupGroups.push(cg);

      const sRing = markVfx(new THREE.Mesh(
        new THREE.RingGeometry(cupD * 0.22, cupD * 0.48, 24),
        new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.35, side: THREE.DoubleSide, depthWrite: false })
      ));
      sRing.position.set(cx, cy, cupBaseZ - 0.014 - belH - 0.004);
      bodyGroup.add(sRing);
      suctionRings.push(sRing);
    }

    tcpLocal.set(0, 0, cupBaseZ - 0.014 - belH);
    const holdAnchor = new THREE.Group();
    holdAnchor.name = 'grip_vacuum_cup_hold_anchor';
    holdAnchor.position.copy(tcpLocal);
    bodyGroup.add(holdAnchor);
    let liveVac01 = 0;
    const applyVacState = () => {
      const comp = 1.0 - 0.14 * liveVac01;
      for (const cg of cupGroups) cg.scale.z = comp;
      needle.rotation.y = -0.85 * liveVac01;
      for (const sr of suctionRings) {
        sr.visible = liveVac01 > 0.08;
      }
    };
    toolApi = {
      setActiveTcp() {},
      setGripOpenPct(pct) {
        liveVac01 = Number(pct) < 50 ? 0.92 : 0.0;
        applyVacState();
      },
      setFoamVacuumPct(pct) {
        liveVac01 = Math.max(0, Math.min(1, Number(pct) / 100));
        applyVacState();
      },
      getHoldAnchor() {
        return holdAnchor;
      },
    };
    updateVfx = (_dt, jogActive, elapsed) => {
      const pulse = 0.5 + 0.5 * Math.sin(elapsed * 8.0);
      if (jogActive) {
        const comp = 1.0 - 0.16 * pulse * vac01;
        for (const cg of cupGroups) cg.scale.z = comp;
        needle.rotation.y = -0.9 * vac01 * pulse;
        for (const sr of suctionRings) {
          sr.visible = vac01 > 0.05;
          sr.scale.setScalar(0.85 + 0.25 * (1 - pulse));
        }
      } else {
        applyVacState();
        for (const sr of suctionRings) {
          if (sr.visible) sr.scale.setScalar(0.88 + 0.22 * pulse);
        }
      }
    };
  }

  // ==================== 07. VACUUM FOAM GRIPPER ====================
  else if (toolId === 'grip_vacuum_foam') {
    const L = Math.max(0.09, Math.min(1.05, Number(p.lengthMm ?? 320) / 1000));
    const W = Math.max(0.05, Math.min(0.55, Number(p.widthMm ?? 160) / 1000));
    const foamT = Math.max(0.012, Math.min(0.07, Number(p.foamThickMm ?? 28) / 1000));
    const vac01 = Math.max(0, Math.min(1, Number(p.vacuumPct ?? 80) / 100));

    // Central vacuum generator top module
    const genZ = -0.058;
    addBox(bodyGroup, Math.min(0.11, L * 0.45), Math.min(0.075, W * 0.6), 0.036, 0, 0, genZ, silverAlu);
    addStatusLedStrip(bodyGroup, Math.min(0.05, L * 0.22), 0, Math.min(0.038, W * 0.31), genZ, 0x38bdf8, 4);

    // Wide aluminum plenum + blue side trim + thick dark-blue/charcoal micro-cell foam pad
    const plenumZ = -0.092;
    addBox(bodyGroup, L, W, 0.032, 0, 0, plenumZ, silverAlu);
    addBox(bodyGroup, L + 0.004, W + 0.004, 0.008, 0, 0, plenumZ - 0.014, blueMat);
    const foamMesh = addBox(bodyGroup, L * 0.98, W * 0.98, foamT, 0, 0, plenumZ - 0.018 - foamT * 0.5, makeMat(0x1e293b, 0.08, 0.92));

    // Twin arched blue pneumatic distribution tubes
    for (const sx of [-1, 1]) {
      addTubeCurve(
        bodyGroup,
        [
          new THREE.Vector3(sx * Math.min(0.052, L * 0.2), 0, genZ),
          new THREE.Vector3(sx * L * 0.34, 0, genZ + 0.004),
          new THREE.Vector3(sx * L * 0.38, 0, plenumZ + 0.016),
        ],
        0.006,
        blueMat
      );
    }

    // Zoned flow-valve suction aura VFX beneath foam
    const aura = markVfx(new THREE.Mesh(
      new THREE.PlaneGeometry(L * 0.94, W * 0.94),
      new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.26, side: THREE.DoubleSide, depthWrite: false })
    ));
    aura.position.set(0, 0, plenumZ - 0.018 - foamT - 0.004);
    aura.visible = false;
    bodyGroup.add(aura);

    tcpLocal.set(0, 0, plenumZ - 0.018 - foamT);
    updateVfx = (_dt, jogActive, elapsed) => {
      const pulse = 0.5 + 0.5 * Math.sin(elapsed * 5.0);
      foamMesh.scale.z = jogActive ? 1.0 - 0.14 * vac01 * pulse : 1.0;
      aura.visible = jogActive && vac01 > 0.05;
      aura.material.opacity = 0.14 + 0.24 * vac01 * pulse;
    };
  }

  // ==================== 08. ELECTROMAGNETIC GRIPPER ====================
  else if (toolId === 'grip_electromagnetic') {
    const L = Math.max(0.07, Math.min(0.58, Number(p.lengthMm ?? 190) / 1000));
    const W = Math.max(0.04, Math.min(0.34, Number(p.widthMm ?? 100) / 1000));
    const coilH = Math.max(0.035, Math.min(0.22, Number(p.coilHeightMm ?? 75) / 1000));
    const pwr01 = Math.max(0, Math.min(1, Number(p.powerPct ?? 85) / 100));

    // Top magnetic yoke + blue cap
    const yokeZ = -0.058;
    addBox(bodyGroup, L, W, 0.036, 0, 0, yokeZ, silverAlu);
    addBox(bodyGroup, L * 0.96, W * 0.96, 0.008, 0, 0, yokeZ - 0.020, blueMat);
    addStatusLedStrip(bodyGroup, Math.min(0.06, L * 0.35), 0, W * 0.5 + 0.002, yokeZ, 0x38bdf8, 5);

    // Twin copper-wound solenoid coils + bottom laminated pole shoes
    const coilR = Math.min(W * 0.38, L * 0.19);
    const coilX = L * 0.27;
    const coilCenterZ = yokeZ - 0.024 - coilH * 0.5;
    for (const sx of [-1, 1]) {
      addCylZ(bodyGroup, coilR * 0.58, coilR * 0.58, coilH + 0.012, sx * coilX, 0, coilCenterZ, darkMetal, 20);
      addCylZ(bodyGroup, coilR, coilR, coilH * 0.88, sx * coilX, 0, coilCenterZ, copperMat, 28);
      // Winding grooves visual rings
      const rings = Math.max(3, Math.min(8, Math.round(coilH / 0.014)));
      for (let r = 0; r < rings; r++) {
        const rz = coilCenterZ - coilH * 0.40 + (r / Math.max(1, rings - 1)) * coilH * 0.80;
        addCylZ(bodyGroup, coilR * 1.04, coilR * 1.04, 0.003, sx * coilX, 0, rz, goldMat, 24);
      }
      // Bottom pole shoe
      addBox(bodyGroup, coilR * 2.15, W * 0.86, 0.014, sx * coilX, 0, yokeZ - 0.024 - coilH - 0.007, midSteel);
    }

    // Dashed magnetic field lines VFX
    const fieldGroup = markVfx(new THREE.Group());
    const tipZ = yokeZ - 0.024 - coilH - 0.014;
    for (const sign of [-1, 1]) {
      const pts = [];
      for (let i = 0; i <= 16; i++) {
        const t = i / 16;
        const a = Math.PI * t;
        pts.push(new THREE.Vector3(
          sign * (coilX + Math.sin(a) * coilR * 1.45),
          0,
          yokeZ - 0.015 - t * (coilH + 0.055)
        ));
      }
      fieldGroup.add(new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(pts),
        new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.78 })
      ));
    }
    fieldGroup.visible = false;
    bodyGroup.add(fieldGroup);

    tcpLocal.set(0, 0, tipZ);
    updateVfx = (_dt, jogActive, elapsed) => {
      fieldGroup.visible = jogActive && pwr01 > 0.05;
      if (fieldGroup.visible) {
        fieldGroup.scale.x = 0.92 + 0.12 * Math.sin(elapsed * 8.0);
      }
    };
  }

  // ==================== 09. ELECTROADHESION ====================
  else if (toolId === 'grip_electroadhesion') {
    const L = Math.max(0.08, Math.min(0.85, Number(p.lengthMm ?? 240) / 1000));
    const W = Math.max(0.06, Math.min(0.65, Number(p.widthMm ?? 160) / 1000));
    const kv = Math.max(1.0, Math.min(8.0, Number(p.voltageKv ?? 4.5)));

    // Stepped HV controller box + red/blue HV supply leads
    addBox(bodyGroup, Math.min(0.11, L * 0.45), Math.min(0.08, W * 0.55), 0.034, 0, 0, -0.056, silverAlu);
    addStatusLedStrip(bodyGroup, Math.min(0.048, L * 0.25), 0, Math.min(0.041, W * 0.28), -0.056, 0x38bdf8, 4);
    addTubeCurve(
      bodyGroup,
      [new THREE.Vector3(-Math.min(0.054, L * 0.22), 0, -0.058), new THREE.Vector3(-L * 0.34, 0, -0.062), new THREE.Vector3(-L * 0.36, 0, -0.084)],
      0.0045,
      makeMat(0xef4444, 0.2, 0.45)
    );
    addTubeCurve(
      bodyGroup,
      [new THREE.Vector3(Math.min(0.054, L * 0.22), 0, -0.058), new THREE.Vector3(L * 0.34, 0, -0.062), new THREE.Vector3(L * 0.36, 0, -0.084)],
      0.0045,
      blueMat
    );

    // Wide dielectric pad with visible alternating +/- interdigitated electrodes
    const padZ = -0.098;
    addBox(bodyGroup, L, W, 0.022, 0, 0, padZ, silverAlu);
    addBox(bodyGroup, L * 1.01, W * 1.01, 0.012, 0, 0, padZ - 0.016, blueMat);
    const elecCount = Math.max(4, Math.min(12, Math.round(L / 0.032)));
    const stepX = (L * 0.88) / elecCount;
    for (let i = 0; i < elecCount; i++) {
      const ex = -L * 0.44 + (i + 0.5) * stepX;
      const mat = i % 2 === 0 ? makeMat(0xef4444, 0.5, 0.3) : makeMat(0x38bdf8, 0.5, 0.3);
      addBox(bodyGroup, stepX * 0.58, W * 0.90, 0.004, ex, 0, padZ - 0.024, mat);
    }

    const eField = markVfx(new THREE.Mesh(
      new THREE.PlaneGeometry(L * 0.96, W * 0.96),
      new THREE.MeshBasicMaterial({ color: 0xfacc15, transparent: true, opacity: 0.22, side: THREE.DoubleSide, depthWrite: false })
    ));
    eField.position.set(0, 0, padZ - 0.030);
    eField.visible = false;
    bodyGroup.add(eField);

    tcpLocal.set(0, 0, padZ - 0.026);
    updateVfx = (_dt, jogActive, elapsed) => {
      eField.visible = jogActive;
      if (jogActive) {
        eField.material.opacity = 0.14 + 0.26 * (kv / 8.0) * (0.5 + 0.5 * Math.sin(elapsed * 9.0));
      }
    };
  }

  // ==================== 10. GECKO ADHESIVE ====================
  else if (toolId === 'grip_gecko') {
    const L = Math.max(0.07, Math.min(0.58, Number(p.lengthMm ?? 210) / 1000));
    const W = Math.max(0.04, Math.min(0.32, Number(p.widthMm ?? 100) / 1000));
    const shear01 = Math.max(0, Math.min(1, Number(p.shearPct ?? 55) / 100));

    const bodyZ = -0.060;
    addBox(bodyGroup, L * 0.78, W * 0.86, 0.022, 0, 0, bodyZ + 0.016, silverAlu);
    addBox(bodyGroup, L, W, 0.030, 0, 0, bodyZ - 0.006, silverAlu);
    addStatusLedStrip(bodyGroup, Math.min(0.06, L * 0.3), 0, W * 0.5 + 0.002, bodyZ - 0.006, 0x38bdf8, 4);

    // Twin sliding blue actuator pads + angled golden micro-fibril stalks
    const padL = L * 0.38;
    const makePad = (sign) => {
      const g = new THREE.Group();
      addBox(g, padL, W * 0.90, 0.022, 0, 0, bodyZ - 0.034, blueMat);
      addBox(g, padL * 0.94, W * 0.86, 0.006, 0, 0, bodyZ - 0.047, goldMat);
      // Angled micro-setae slats
      const slats = 5;
      for (let i = 0; i < slats; i++) {
        const sx = -padL * 0.38 + (i / (slats - 1)) * padL * 0.76;
        const slat = addBox(g, 0.004, W * 0.78, 0.018, sx, 0, bodyZ - 0.057, goldMat, false);
        slat.rotation.y = sign * 0.25;
      }
      bodyGroup.add(g);
      return g;
    };
    const leftPad = makePad(-1);
    const rightPad = makePad(1);

    const applyShear = (frac) => {
      const shift = L * 0.26 - frac * L * 0.055;
      leftPad.position.x = -shift;
      rightPad.position.x = shift;
    };
    applyShear(shear01);

    tcpLocal.set(0, 0, bodyZ - 0.066);
    updateVfx = (_dt, jogActive, elapsed) => {
      const f = jogActive ? 0.5 + 0.5 * Math.sin(elapsed * 3.5) : shear01;
      applyShear(f);
    };
  }

  // ==================== 11. SOFT PNEUMATIC FINGERS ====================
  else if (toolId === 'grip_soft_pneumatic') {
    const spanM = Math.max(0.035, Math.min(0.40, Number(p.spanMm ?? 130) / 1000));
    const fingerLenM = Math.max(0.045, Math.min(0.28, Number(p.fingerLenMm ?? 115) / 1000));
    const count = Number(p.fingerCount ?? 2);
    const press01 = Math.max(0, Math.min(1, Number(p.pressureKpa ?? 65) / 120));

    const manZ = -0.056;
    if (count === 2) {
      addBox(bodyGroup, spanM + 0.036, 0.042, 0.026, 0, 0, manZ, silverAlu);
    } else {
      addCylZ(bodyGroup, spanM * 0.55 + 0.018, spanM * 0.55 + 0.018, 0.026, 0, 0, manZ, silverAlu, 28);
    }

    const chambers = 7;
    const segH = fingerLenM / chambers;
    const fw = Math.max(0.016, Math.min(0.036, spanM * 0.18));
    const softFingers = [];

    for (let f = 0; f < count; f++) {
      const ang = count === 2 ? (f === 0 ? Math.PI : 0) : (f / count) * Math.PI * 2;
      const mount = new THREE.Group();
      mount.rotation.z = ang;

      // Green pneumatic tube arch from center to finger mount
      addTubeCurve(
        bodyGroup,
        [
          new THREE.Vector3(Math.cos(ang) * 0.018, Math.sin(ang) * 0.018, manZ + 0.020),
          new THREE.Vector3(Math.cos(ang) * spanM * 0.34, Math.sin(ang) * spanM * 0.34, manZ + 0.034),
          new THREE.Vector3(Math.cos(ang) * spanM * 0.46, Math.sin(ang) * spanM * 0.46, manZ + 0.012),
        ],
        0.004,
        darkGreenMat
      );

      const base = new THREE.Group();
      base.position.set(spanM * 0.46, 0, manZ - 0.013);
      addBox(base, fw * 1.1, fw * 1.1, 0.012, 0, 0, -0.006, darkMetal);

      const segs = [];
      let parentSeg = base;
      for (let k = 0; k < chambers; k++) {
        const cg = new THREE.Group();
        cg.position.set(0, 0, k === 0 ? -0.012 : -segH);
        // Smooth inner strain-limiting layer + inflated outer bellows chamber
        addBox(cg, 0.006, fw * 0.88, segH * 1.02, -fw * 0.25, 0, -segH * 0.5, darkGreenMat);
        addBox(cg, fw * 0.78, fw * 0.94, segH * 0.76, fw * 0.14, 0, -segH * 0.5, greenMat);
        parentSeg.add(cg);
        segs.push(cg);
        parentSeg = cg;
      }
      mount.add(base);
      bodyGroup.add(mount);
      softFingers.push(segs);
    }

    const applyInflate = (frac) => {
      const perSegBend = frac * 0.24;
      for (const segs of softFingers) {
        for (const cg of segs) {
          cg.rotation.y = perSegBend; // curls inward toward -X in local radial frame
        }
      }
    };
    applyInflate(press01);

    tcpLocal.set(0, 0, manZ - 0.025 - fingerLenM * 0.78);
    updateVfx = (_dt, jogActive, elapsed) => {
      const f = jogActive ? 0.1 + 0.9 * (0.5 + 0.5 * Math.sin(elapsed * 2.6)) : press01;
      applyInflate(f);
    };
  }

  // ==================== 12. GRANULAR JAMMING GRIPPER ====================
  else if (toolId === 'grip_granular_jamming') {
    const diamM = Math.max(0.035, Math.min(0.34, Number(p.pouchDiamMm ?? 110) / 1000));
    const jam01 = Math.max(0, Math.min(1, Number(p.jamPct ?? 50) / 100));
    const r = diamM * 0.5;

    // Collar + green vacuum relief tube
    const colZ = -0.056;
    addCylZ(bodyGroup, r * 0.62, r * 0.68, 0.024, 0, 0, colZ, silverAlu, 28);
    addCylZ(bodyGroup, r * 0.70, r * 0.70, 0.010, 0, 0, colZ - 0.014, darkGreenMat, 28);
    addTubeCurve(
      bodyGroup,
      [
        new THREE.Vector3(-r * 0.55, 0, colZ + 0.008),
        new THREE.Vector3(-r * 1.15, 0, colZ + 0.002),
        new THREE.Vector3(-r * 0.95, 0, colZ - 0.026),
        new THREE.Vector3(-r * 0.65, 0, colZ - 0.024),
      ],
      0.005,
      darkGreenMat
    );

    const pouchCenterZ = colZ - 0.018 - r * 0.88;
    const pouchGroup = new THREE.Group();
    pouchGroup.position.set(0, 0, pouchCenterZ);

    // Translucent flexible elastomer membrane + visible packed micro-granules
    const bagMat = new THREE.MeshStandardMaterial({
      color: 0x10b981,
      transparent: true,
      opacity: 0.42,
      roughness: 0.45,
      metalness: 0.08,
    });
    const bag = new THREE.Mesh(new THREE.SphereGeometry(r, 28, 22), bagMat);
    bag.castShadow = true;
    pouchGroup.add(bag);

    // Packed granular spheres inside (instanced for smooth 60 FPS)
    const grainR = Math.max(0.0035, r * 0.11);
    const grainGeo = new THREE.SphereGeometry(grainR, 8, 6);
    const grainMat = makeMat(0xe2e8f0, 0.2, 0.55);
    const grainCount = 72;
    const inst = new THREE.InstancedMesh(grainGeo, grainMat, grainCount);
    const dummy = new THREE.Object3D();
    for (let i = 0; i < grainCount; i++) {
      // Deterministic golden-spiral spherical distribution
      const phi = Math.acos(1 - (2 * (i + 0.5)) / grainCount);
      const theta = Math.PI * (1 + Math.sqrt(5)) * i;
      const rad = r * (0.28 + 0.54 * ((i * 37) % 100) / 100);
      dummy.position.set(
        rad * Math.sin(phi) * Math.cos(theta),
        rad * Math.sin(phi) * Math.sin(theta),
        rad * Math.cos(phi)
      );
      dummy.updateMatrix();
      inst.setMatrixAt(i, dummy.matrix);
    }
    inst.instanceMatrix.needsUpdate = true;
    pouchGroup.add(inst);
    bodyGroup.add(pouchGroup);

    const applyJam = (frac) => {
      pouchGroup.scale.set(1 + frac * 0.08, 1 + frac * 0.08, 1 - frac * 0.18);
      bagMat.opacity = 0.36 + frac * 0.28;
    };
    applyJam(jam01);

    tcpLocal.set(0, 0, pouchCenterZ - r);
    updateVfx = (_dt, jogActive, elapsed) => {
      const f = jogActive ? 0.5 + 0.5 * Math.sin(elapsed * 3.0) : jam01;
      applyJam(f);
    };
  }

  // ==================== 13. NEEDLE GRIPPER ====================
  else if (toolId === 'grip_needle') {
    const L = Math.max(0.06, Math.min(0.50, Number(p.lengthMm ?? 180) / 1000));
    const W = Math.max(0.04, Math.min(0.30, Number(p.widthMm ?? 95) / 1000));
    const depthM = Math.max(0.002, Math.min(0.032, Number(p.needleDepthMm ?? 10) / 1000));
    const ext01 = Math.max(0, Math.min(1, Number(p.extendPct ?? 60) / 100));

    const bodyZ = -0.064;
    addBox(bodyGroup, L, W, 0.040, 0, 0, bodyZ, silverAlu);
    addBox(bodyGroup, L * 0.96, W * 0.96, 0.008, 0, 0, bodyZ - 0.022, darkMetal);
    addStatusLedStrip(bodyGroup, Math.min(0.06, L * 0.35), 0, W * 0.5 + 0.002, bodyZ, 0x10b981, 4);

    // Opposing arrays of angled stainless needles
    const needleGroup = new THREE.Group();
    const cols = Math.max(3, Math.min(9, Math.round(L / 0.032)));
    const rows = Math.max(2, Math.min(4, Math.round(W / 0.036)));
    const needleLen = depthM + 0.018;
    const needleMat = makeMat(0xe2e8f0, 0.92, 0.16);
    for (let c = 0; c < cols; c++) {
      const nx = -L * 0.38 + (c / Math.max(1, cols - 1)) * L * 0.76;
      const tiltSign = c % 2 === 0 ? 1 : -1;
      for (let r = 0; r < rows; r++) {
        const ny = -W * 0.32 + (r / Math.max(1, rows - 1)) * W * 0.64;
        const n = addCylZ(needleGroup, 0.0014, 0.0004, needleLen, nx, ny, 0, needleMat, 8);
        n.rotation.y = tiltSign * 0.42;
      }
    }
    bodyGroup.add(needleGroup);

    const baseNeedleZ = bodyZ - 0.022;
    const applyExt = (frac) => {
      needleGroup.position.z = baseNeedleZ - frac * depthM;
    };
    applyExt(ext01);

    tcpLocal.set(0, 0, baseNeedleZ - depthM);
    updateVfx = (_dt, jogActive, elapsed) => {
      const f = jogActive ? 0.5 + 0.5 * Math.sin(elapsed * 4.0) : ext01;
      applyExt(f);
    };
  }

  // ==================== 14. BERNOULLI GRIPPER ====================
  else if (toolId === 'grip_bernoulli') {
    const discD = Math.max(0.035, Math.min(0.38, Number(p.discDiamMm ?? 120) / 1000));
    const airGapMm = Math.max(0.5, Math.min(5.0, Number(p.airGapMm ?? 1.5)));
    const flow01 = Math.max(0.1, Math.min(1, Number(p.flowPct ?? 85) / 100));
    const r = discD * 0.5;

    // Valve neck + green supply loop + precision circular Bernoulli disc
    const neckZ = -0.064;
    addBox(bodyGroup, 0.044, 0.044, 0.042, 0, 0, neckZ, silverAlu);
    addStatusLedStrip(bodyGroup, 0.028, 0, 0.023, neckZ, 0x10b981, 3);
    addTubeCurve(
      bodyGroup,
      [
        new THREE.Vector3(-0.022, 0, neckZ + 0.006),
        new THREE.Vector3(-Math.max(0.052, r * 0.9), 0, neckZ - 0.006),
        new THREE.Vector3(-Math.max(0.046, r * 0.8), 0, neckZ - 0.036),
        new THREE.Vector3(-0.018, 0, neckZ - 0.038),
      ],
      0.005,
      darkGreenMat
    );

    const discZ = -0.104;
    addCylZ(bodyGroup, r * 0.94, r, 0.018, 0, 0, discZ, silverAlu, 36);
    addCylZ(bodyGroup, r * 1.02, r * 1.02, 0.008, 0, 0, discZ - 0.011, greenMat, 36);
    addCylZ(bodyGroup, r * 0.26, r * 0.20, 0.005, 0, 0, discZ - 0.015, darkMetal, 24);

    // Swirling radial air-cushion vortex VFX
    const flowVfx = markVfx(new THREE.Group());
    flowVfx.position.set(0, 0, discZ - 0.018 - airGapMm / 1000);
    const cushionMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.30,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    flowVfx.add(new THREE.Mesh(new THREE.RingGeometry(r * 0.25, r * 1.25, 32), cushionMat));
    for (let i = 0; i < 6; i++) {
      const a = (i / 6) * Math.PI * 2;
      const arrow = new THREE.Mesh(
        new THREE.ConeGeometry(0.005, 0.018, 8),
        new THREE.MeshBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.85 })
      );
      arrow.position.set(Math.cos(a) * r * 1.12, Math.sin(a) * r * 1.12, 0);
      arrow.rotation.z = a - Math.PI / 2;
      flowVfx.add(arrow);
    }
    flowVfx.visible = false;
    bodyGroup.add(flowVfx);

    tcpLocal.set(0, 0, discZ - 0.015);
    recommendedStandoffMm = airGapMm;
    updateVfx = (dt, jogActive, elapsed) => {
      flowVfx.visible = jogActive;
      if (jogActive) {
        flowVfx.rotation.z += dt * (4.0 + flow01 * 8.0);
        cushionMat.opacity = 0.16 + 0.28 * flow01 * (0.6 + 0.4 * Math.sin(elapsed * 10.0));
      }
    };
  }

  // ==================== 15. FIVE-FINGER DEXTEROUS HAND ====================
  else if (toolId === 'grip_dexterous_hand') {
    const s = Math.max(0.55, Math.min(2.4, Number(p.handScalePct ?? 100) / 100));
    const grasp01 = Math.max(0, Math.min(1, Number(p.graspPct ?? 45) / 100));

    const handRoot = new THREE.Group();
    handRoot.position.set(0, 0, -0.042);
    handRoot.scale.setScalar(s);
    bodyGroup.add(handRoot);

    // Sculpted palm chassis + wrist knuckle + green LED bar
    const palmW = 0.084;
    const palmT = 0.032;
    const palmH = 0.088;
    addBox(handRoot, palmW, palmT, palmH, 0, 0, -palmH * 0.5, silverAlu);
    addBox(handRoot, palmW * 0.88, 0.006, palmH * 0.78, 0, palmT * 0.5 + 0.002, -palmH * 0.5, darkMetal);
    addStatusLedStrip(handRoot, 0.036, 0, -palmT * 0.5 - 0.002, -palmH * 0.42, 0x10b981, 3);

    // 4 multi-phalanx articulated fingers (index, middle, ring, pinky)
    const fingerSpecs = [
      { x: -0.030, len: 0.078, w: 0.015 },
      { x: -0.010, len: 0.086, w: 0.0155 },
      { x: 0.010, len: 0.082, w: 0.015 },
      { x: 0.030, len: 0.068, w: 0.0135 },
    ];
    const fingerJoints = [];
    for (const fs of fingerSpecs) {
      const l1 = fs.len * 0.42;
      const l2 = fs.len * 0.32;
      const l3 = fs.len * 0.26;
      const j1 = new THREE.Group();
      j1.position.set(fs.x, 0, -palmH);
      addCylX(j1, 0.008, 0.008, fs.w * 1.05, 0, 0, 0, darkMetal, 12);
      addBox(j1, fs.w, 0.015, l1, 0, 0, -l1 * 0.5, silverAlu);
      addBox(j1, fs.w * 0.82, 0.005, l1 * 0.72, 0, 0.0085, -l1 * 0.5, greenMat);

      const j2 = new THREE.Group();
      j2.position.set(0, 0, -l1);
      addCylX(j2, 0.007, 0.007, fs.w, 0, 0, 0, darkMetal, 12);
      addBox(j2, fs.w * 0.92, 0.013, l2, 0, 0, -l2 * 0.5, silverAlu);
      addBox(j2, fs.w * 0.76, 0.005, l2 * 0.72, 0, 0.0075, -l2 * 0.5, greenMat);
      j1.add(j2);

      const j3 = new THREE.Group();
      j3.position.set(0, 0, -l2);
      addCylX(j3, 0.006, 0.006, fs.w * 0.9, 0, 0, 0, darkMetal, 12);
      addBox(j3, fs.w * 0.84, 0.012, l3, 0, 0, -l3 * 0.5, silverAlu);
      addBox(j3, fs.w * 0.74, 0.006, l3 * 0.8, 0, 0.007, -l3 * 0.5, greenMat);
      j2.add(j3);

      handRoot.add(j1);
      fingerJoints.push({ j1, j2, j3 });
    }

    // Opposable 2-joint thumb on -X palm side
    const thumbBase = new THREE.Group();
    thumbBase.position.set(-palmW * 0.52, 0.012, -palmH * 0.55);
    thumbBase.rotation.z = -0.55;
    addCylZ(thumbBase, 0.010, 0.010, 0.016, 0, 0, 0, darkMetal, 14);
    const tj1 = new THREE.Group();
    addBox(tj1, 0.016, 0.016, 0.036, 0, 0, -0.018, silverAlu);
    addBox(tj1, 0.013, 0.005, 0.026, 0, 0.009, -0.018, greenMat);
    const tj2 = new THREE.Group();
    tj2.position.set(0, 0, -0.036);
    addCylX(tj2, 0.007, 0.007, 0.016, 0, 0, 0, darkMetal, 12);
    addBox(tj2, 0.014, 0.014, 0.028, 0, 0, -0.014, silverAlu);
    addBox(tj2, 0.012, 0.006, 0.022, 0, 0.008, -0.014, greenMat);
    tj1.add(tj2);
    thumbBase.add(tj1);
    handRoot.add(thumbBase);

    const applyGrasp = (frac) => {
      for (const fj of fingerJoints) {
        fj.j1.rotation.x = -(0.12 + frac * 0.85);
        fj.j2.rotation.x = -(0.15 + frac * 0.95);
        fj.j3.rotation.x = -(0.10 + frac * 0.75);
      }
      tj1.rotation.y = 0.28 + frac * 0.58;
      tj1.rotation.x = -(0.22 + frac * 0.45);
      tj2.rotation.x = -(0.15 + frac * 0.65);
    };
    applyGrasp(grasp01);

    tcpLocal.set(0, 0.025 * s, -0.042 - (palmH + 0.068) * s);
    updateVfx = (_dt, jogActive, elapsed) => {
      const f = jogActive ? 0.08 + 0.92 * (0.5 + 0.5 * Math.sin(elapsed * 2.5)) : grasp01;
      applyGrasp(f);
    };
  }

  return {
    tcpLocal,
    workPointLocal: workPointLocal || tcpLocal.clone(),
    engagementMode,
    recommendedStandoffMm,
    updateVfx,
    toolApi,
  };
}
