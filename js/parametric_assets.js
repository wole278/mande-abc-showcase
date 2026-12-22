import * as THREE from '../vendor/three/build/three.module.js';
import { buildGripperTool } from './gripper_assets.js';
import { buildOpticalMoldedVariant } from './sim_products.js';

const DEG2RAD = Math.PI / 180;

function makeMat(hex, metalness = 0.55, roughness = 0.38, extra = {}) {
  return new THREE.MeshStandardMaterial({
    color: hex,
    metalness,
    roughness,
    ...extra,
  });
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
  geo.rotateX(Math.PI / 2); // Align cylinder axis to Z-up engineering frame
  const m = new THREE.Mesh(geo, mat);
  m.position.set(x, y, z);
  m.castShadow = true;
  m.receiveShadow = true;
  parent.add(m);
  return m;
}

function makeWireRect(w, h, color, z = 0, cx = 0, cy = 0) {
  const hw = w * 0.5;
  const hh = h * 0.5;
  const pts = [
    new THREE.Vector3(cx - hw, cy - hh, z),
    new THREE.Vector3(cx + hw, cy - hh, z),
    new THREE.Vector3(cx + hw, cy + hh, z),
    new THREE.Vector3(cx - hw, cy + hh, z),
    new THREE.Vector3(cx - hw, cy - hh, z),
  ];
  const geo = new THREE.BufferGeometry().setFromPoints(pts);
  return new THREE.Line(geo, new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.92 }));
}

function makeWireCircle(radius, color, z = 0, seg = 48) {
  const pts = [];
  for (let i = 0; i <= seg; i++) {
    const a = (i / seg) * Math.PI * 2;
    pts.push(new THREE.Vector3(Math.cos(a) * radius, Math.sin(a) * radius, z));
  }
  const geo = new THREE.BufferGeometry().setFromPoints(pts);
  return new THREE.Line(geo, new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.9 }));
}

/**
 * Builds an industrial robot base mount assembly (floor anchor plate, adjustable steel pedestal,
 * or manufacturing-floor semi-open integrated cabinet).
 * Robot base_link is rigidly centered at (0, 0, mountZ).
 */
export function buildRobotBaseMount(baseMountConfig = {}, robotSpec = null) {
  const root = new THREE.Group();
  root.name = 'robot_base_mount';
  const cfg = baseMountConfig || {};
  const mode = String(cfg.mode || 'floor_direct');

  if (mode === 'external_mounted') {
    return { group: root, mountZ: 0, mode };
  }

  const darkSteel = makeMat(0x232c3b, 0.72, 0.42);
  const midSteel = makeMat(0x475569, 0.65, 0.38);
  const aluMat = makeMat(0x9aa7b8, 0.76, 0.32);
  const cabinetBody = makeMat(0x334155, 0.52, 0.46);
  const safetyYellow = makeMat(0xeab308, 0.35, 0.42);
  const redMat = makeMat(0xef4444, 0.25, 0.35);
  const greenLed = makeMat(0x22c55e, 0.2, 0.3, { emissive: 0x22c55e, emissiveIntensity: 0.9 });
  const footprintM = robotSpec?.id === 'ier12_2000_hw' ? 0.56 : 0.42;

  if (mode === 'floor_direct') {
    const hPlate = Math.max(0, Math.min(0.15, Number(cfg.heightMm ?? 0) / 1000));
    const plateW = Math.max(footprintM, Number(cfg.widthMm ?? Math.round(footprintM * 1000)) / 1000);
    const visH = Math.max(0.016, hPlate);
    addBox(root, plateW, plateW, visH, 0, 0, visH * 0.5, darkSteel);
    // Machined center flange boss (flush with top plane visH) + 4 recessed anchor bolts
    const boss = addCylZ(root, plateW * 0.36, plateW * 0.38, 0.004, 0, 0, visH - 0.002, aluMat, 28);
    boss.userData.isNonCollidableVisual = true;
    const boltOff = plateW * 0.41;
    for (const sx of [-boltOff, boltOff]) {
      for (const sy of [-boltOff, boltOff]) {
        const bolt = addCylZ(root, 0.016, 0.016, visH, sx, sy, visH * 0.5, aluMat, 12);
        bolt.userData.isNonCollidableVisual = true;
      }
    }
    return { group: root, mountZ: visH, mode };
  }

  if (mode === 'pedestal_adjustable') {
    const H = Math.max(0.15, Math.min(1.5, Number(cfg.heightMm ?? 600) / 1000));
    const W = Math.max(footprintM, Math.min(1.0, Number(cfg.widthMm ?? 480) / 1000));
    const footH = 0.035;
    const plateT = 0.026;
    const colH = Math.max(0.06, H - footH - plateT * 2);

    // 4 adjustable leveling feet at corners
    const fOff = W * 0.42;
    for (const sx of [-fOff, fOff]) {
      for (const sy of [-fOff, fOff]) {
        addCylZ(root, 0.032, 0.038, 0.014, sx, sy, 0.007, darkSteel, 14);
        addCylZ(root, 0.012, 0.012, footH, sx, sy, footH * 0.5, aluMat, 10);
      }
    }
    // Bottom base plate
    addBox(root, W, W, plateT, 0, 0, footH + plateT * 0.5, midSteel);
    // Welded steel column + 4 triangular-style gusset ribs
    const colW = W * 0.64;
    addBox(root, colW, colW, colH, 0, 0, footH + plateT + colH * 0.5, darkSteel);
    const ribH = Math.min(colH * 0.45, 0.18);
    addBox(root, W * 0.88, 0.016, ribH, 0, 0, footH + plateT + ribH * 0.5, midSteel);
    addBox(root, 0.016, W * 0.88, ribH, 0, 0, footH + plateT + ribH * 0.5, midSteel);
    // Top precision mounting flange centered flush at (0, 0, H)
    addBox(root, W * 0.86, W * 0.86, plateT, 0, 0, H - plateT * 0.5, aluMat);
    const boss = addCylZ(root, W * 0.34, W * 0.34, 0.004, 0, 0, H - 0.002, midSteel, 28);
    boss.userData.isNonCollidableVisual = true;
    return { group: root, mountZ: H, mode };
  }

  // integrated_cabinet: manufacturing-floor semi-open integrated robot cabinet base
  const H = Math.max(0.5, Math.min(1.4, Number(cfg.heightMm ?? 800) / 1000));
  const W = Math.max(0.55, Math.min(1.2, Number(cfg.widthMm ?? 760) / 1000));
  const D = Math.max(0.55, Math.min(1.2, Number(cfg.depthMm ?? 760) / 1000));
  const topT = 0.036;
  const footH = 0.04;
  const bodyH = Math.max(0.38, H - topT - footH);
  const frameT = 0.042;

  // Heavy base skid + 4 leveling feet
  for (const sx of [-W * 0.42, W * 0.42]) {
    for (const sy of [-D * 0.42, D * 0.42]) {
      addCylZ(root, 0.034, 0.04, 0.016, sx, sy, 0.008, darkSteel, 14);
      addCylZ(root, 0.014, 0.014, footH, sx, sy, footH * 0.5, aluMat, 10);
    }
  }
  addBox(root, W, D, 0.03, 0, 0, footH + 0.015, darkSteel);
  // 4 corner structural steel posts
  for (const sx of [-W * 0.5 + frameT * 0.5, W * 0.5 - frameT * 0.5]) {
    for (const sy of [-D * 0.5 + frameT * 0.5, D * 0.5 - frameT * 0.5]) {
      addBox(root, frameT, frameT, bodyH, sx, sy, footH + bodyH * 0.5, darkSteel);
    }
  }
  // Back & side enclosure sheets (semi-open front +Y for maintenance/controller visibility)
  addBox(root, W - frameT, 0.018, bodyH - 0.04, 0, -D * 0.5 + 0.015, footH + bodyH * 0.5, cabinetBody);
  addBox(root, 0.018, D - frameT, bodyH - 0.04, -W * 0.5 + 0.015, 0, footH + bodyH * 0.5, cabinetBody);
  addBox(root, 0.018, D - frameT, bodyH - 0.04, W * 0.5 - 0.015, 0, footH + bodyH * 0.5, cabinetBody);
  // Internal middle shelf + recessed industrial controller unit + IPC module
  const shelfZ = footH + bodyH * 0.54;
  addBox(root, W - frameT * 2, D - frameT * 2, 0.018, 0, 0, shelfZ, midSteel);
  // Lower controller chassis (ERC3-class)
  addBox(root, W * 0.68, D * 0.72, bodyH * 0.42, 0, -D * 0.04, footH + 0.03 + bodyH * 0.21, midSteel);
  // Upper IPC / IO module + status LEDs
  addBox(root, W * 0.64, D * 0.56, bodyH * 0.26, -W * 0.04, -D * 0.06, shelfZ + 0.01 + bodyH * 0.13, darkSteel);
  addCylZ(root, 0.012, 0.012, 0.016, W * 0.22, D * 0.24, shelfZ + bodyH * 0.16, greenLed, 12);
  // Semi-open front protective guard bar + translucent lower inspection door
  const glassMat = new THREE.MeshStandardMaterial({
    color: 0x38bdf8,
    transparent: true,
    opacity: 0.16,
    roughness: 0.22,
    metalness: 0.1,
    side: THREE.DoubleSide,
  });
  const frontGlass = new THREE.Mesh(new THREE.PlaneGeometry(W - frameT * 2.2, bodyH * 0.48), glassMat);
  frontGlass.rotation.x = Math.PI / 2;
  frontGlass.position.set(0, D * 0.5 - 0.016, footH + bodyH * 0.27);
  root.add(frontGlass);
  addBox(root, W - frameT * 2, 0.022, 0.022, 0, D * 0.5 - 0.016, shelfZ, safetyYellow);
  // Side E-stop mushroom button box
  addBox(root, 0.04, 0.09, 0.09, W * 0.5 + 0.02, D * 0.3, H - 0.14, safetyYellow);
  addCylZ(root, 0.022, 0.022, 0.024, W * 0.5 + 0.05, D * 0.3, H - 0.14, redMat, 16);
  // Thick top load-bearing deck + centered robot flange mounting pad (flush at H)
  addBox(root, W + 0.02, D + 0.02, topT, 0, 0, H - topT * 0.5, aluMat);
  const cabBoss = addCylZ(root, Math.min(W, D) * 0.32, Math.min(W, D) * 0.34, 0.004, 0, 0, H - 0.002, midSteel, 32);
  cabBoss.userData.isNonCollidableVisual = true;

  return { group: root, mountZ: H, mode };
}

function markToolVisualOnly(obj) {
  if (!obj) return obj;
  obj.userData.physicalRole = 'visual_effect';
  obj.userData.isToolVfx = true;
  obj.userData.isNonCollidableVisual = true;
  if (typeof obj.traverse === 'function') {
    obj.traverse((child) => {
      child.userData.physicalRole = 'visual_effect';
      child.userData.isToolVfx = true;
      child.userData.isNonCollidableVisual = true;
    });
  }
  return obj;
}

/**
 * Builds an industrial end-effector tool 3D assembly + live jog simulation VFX controller.
 * Internal geometry is authored along -Z; when mounted on robot Link6 flange (whose axis is +X),
 * non-custom-2D tools are coaxially aligned along +X via Ry(-90 deg) so flange faces mate flush.
 */
export function buildToolAssembly(toolId, params = {}, options = {}) {
  const root = new THREE.Group();
  root.name = `tool_${toolId}`;
  const isCustomElbow2D = toolId === 'vision_2d_fly';
  const mountOrientation =
    options.mountOrientation || (isCustomElbow2D ? 'elbow_90_custom' : 'axial_flange');
  const alignToFlange =
    options.alignToFlange !== undefined ? Boolean(options.alignToFlange) : !options.showTestBed;

  const alignGroup = new THREE.Group();
  alignGroup.name = 'tool_flange_align';
  if (alignToFlange && mountOrientation === 'axial_flange') {
    // Rotate tool-local -Z to Link6 flange +X (right-handed Ry(-90°): (0,0,-1) -> (+1,0,0))
    alignGroup.rotation.y = -Math.PI / 2;
  }
  root.add(alignGroup);

  const bodyGroup = new THREE.Group();
  alignGroup.add(bodyGroup);

  const p = { ...params };
  const tiltRad = Number(p.tiltDeg || 0) * DEG2RAD;
  bodyGroup.rotation.y = tiltRad;

  const aluMat = makeMat(0x94a3b8, 0.78, 0.3);
  const darkMetal = makeMat(0x1f2937, 0.68, 0.36);
  const slateMat = makeMat(0x334155, 0.62, 0.42);
  const copperMat = makeMat(0xc2703e, 0.85, 0.25);
  const blueAccent = makeMat(0x2563eb, 0.4, 0.35);
  const goldMat = makeMat(0xd4a017, 0.82, 0.28);

  // Common ISO 9409-1-50-4-M6 flange adapter ring at Z=0 (skip when CAD GLB provides real flange)
  const hasRealFlyGlb = toolId === 'vision_2d_fly' && Boolean(options.flyGlbClone);
  if (!hasRealFlyGlb) {
    addCylZ(bodyGroup, 0.036, 0.036, 0.016, 0, 0, -0.008, aluMat);
  }

  let tcpLocal = new THREE.Vector3(0, 0, -0.15);
  let workPointLocal = null;
  let engagementMode = 'contact_conformal';
  let recommendedStandoffMm = 0;
  let updateVfx = () => {};

  // ==================== 1. INDUSTRIAL VISION CAMERAS ====================
  if (toolId === 'vision_2d_fly' || toolId === 'vision_3d_laser' || toolId === 'vision_stereo') {
    const wdM = Math.max(0.05, Number(p.wdMm ?? 145) / 1000);
    const fovWM = Math.max(0.03, Number(p.fovWMm ?? 120) / 1000);
    const fovHM = Math.max(0.02, Number(p.fovHMm ?? 90) / 1000);
    const dofM = Math.max(0.002, Number(p.dofMm ?? 16) / 1000);
    const lightPct = Math.max(0.1, Math.min(1.0, Number(p.lightIntensity ?? 85) / 100));

    let lensZ = -0.115;

    if (toolId === 'vision_2d_fly') {
      let camX = 0;
      let camY = 0;
      let opticalApexZ = -0.122;
      let diffuserMat = null;

      if (options.flyGlbClone) {
        const glb = options.flyGlbClone.clone(true);
        // CAD GLB is authored in exact Link6 flange local frame (flange at X=+6.5 mm,
        // MV-CS200 + 12FA2524-25MP lens & DR120-A45 ring light coaxially centered at X=+136 mm, Y=0 mm).
        glb.position.set(0, 0, 0);
        glb.traverse((obj) => {
          if (
            obj.isMesh &&
            (obj.name === 'ringlight_led_diffuser' || obj.material?.name === 'ringlight_led_diffuser')
          ) {
            const clonedMat = obj.material.clone();
            clonedMat.emissive = new THREE.Color(0x38bdf8);
            clonedMat.emissiveIntensity = 0.65 * lightPct;
            obj.material = clonedMat;
            diffuserMat = clonedMat;
          }
        });
        bodyGroup.add(glb);
        camX = 0.136;
        camY = 0.0;
        opticalApexZ = -0.100; // Front optical glass element (FK20S03-G1 at Z=-99.8 mm)
        lensZ = -0.142; // Physical DR120-A45 ring-light exit plane (Z=-142.0 mm, SSOT physical TCP)
      } else {
        // Fallback procedural bracket + MV camera body + C-mount lens + LED ring light
        addBox(bodyGroup, 0.064, 0.052, 0.072, 0, 0, -0.052, darkMetal);
        addBox(bodyGroup, 0.068, 0.056, 0.012, 0, 0, -0.032, blueAccent);
        addCylZ(bodyGroup, 0.018, 0.016, 0.038, 0, 0, -0.102, slateMat);
        lensZ = -0.122;
        opticalApexZ = -0.122;

        diffuserMat = new THREE.MeshStandardMaterial({
          color: 0xe0f2fe,
          emissive: 0x38bdf8,
          emissiveIntensity: 0.45 * lightPct,
          roughness: 0.25,
          metalness: 0.2,
        });
        const ring = new THREE.Mesh(new THREE.TorusGeometry(0.038, 0.0065, 14, 36), diffuserMat);
        ring.position.set(camX, camY, lensZ + 0.006);
        bodyGroup.add(ring);
      }

      // Semi-transparent FOV pyramid frustum emerging from optical glass to focus plane (lensZ - wdM)
      const v0 = new THREE.Vector3(camX, camY, opticalApexZ);
      const hw = fovWM * 0.5;
      const hh = fovHM * 0.5;
      const zFocus = lensZ - wdM;
      const c1 = new THREE.Vector3(camX - hw, camY - hh, zFocus);
      const c2 = new THREE.Vector3(camX + hw, camY - hh, zFocus);
      const c3 = new THREE.Vector3(camX + hw, camY + hh, zFocus);
      const c4 = new THREE.Vector3(camX - hw, camY + hh, zFocus);

      const frustumPositions = new Float32Array([
        v0.x, v0.y, v0.z, c1.x, c1.y, c1.z, c2.x, c2.y, c2.z,
        v0.x, v0.y, v0.z, c2.x, c2.y, c2.z, c3.x, c3.y, c3.z,
        v0.x, v0.y, v0.z, c3.x, c3.y, c3.z, c4.x, c4.y, c4.z,
        v0.x, v0.y, v0.z, c4.x, c4.y, c4.z, c1.x, c1.y, c1.z,
      ]);
      const frustumGeo = new THREE.BufferGeometry();
      frustumGeo.setAttribute('position', new THREE.BufferAttribute(frustumPositions, 3));
      const frustumMat = new THREE.MeshBasicMaterial({
        color: 0x4c8df6,
        transparent: true,
        opacity: 0.13,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const frustumMesh = markToolVisualOnly(new THREE.Mesh(frustumGeo, frustumMat));
      frustumMesh.name = 'fov_frustum_vfx';
      bodyGroup.add(frustumMesh);

      // Pyramid edge lines + coaxial optical centerline
      const edgePts = [v0, c1, v0, c2, v0, c3, v0, c4];
      const edgeGeo = new THREE.BufferGeometry().setFromPoints(edgePts);
      bodyGroup.add(markToolVisualOnly(new THREE.LineSegments(edgeGeo, new THREE.LineBasicMaterial({ color: 0x60a5fa, transparent: true, opacity: 0.65 }))));

      const axisGeo = new THREE.BufferGeometry().setFromPoints([
        v0,
        new THREE.Vector3(camX, camY, zFocus),
      ]);
      bodyGroup.add(markToolVisualOnly(new THREE.Line(axisGeo, new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.55 }))));

      // Best focus emerald frame + translucent capture plane centered on camera optical axis
      bodyGroup.add(markToolVisualOnly(makeWireRect(fovWM, fovHM, 0x34d399, zFocus, camX, camY)));
      const focusPlaneMat = new THREE.MeshBasicMaterial({
        color: 0x34d399,
        transparent: true,
        opacity: 0.12,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const focusPlane = markToolVisualOnly(new THREE.Mesh(new THREE.PlaneGeometry(fovWM, fovHM), focusPlaneMat));
      focusPlane.name = 'fov_focus_plane_vfx';
      focusPlane.position.set(camX, camY, zFocus);
      bodyGroup.add(focusPlane);

      // DOF upper / lower boundary frames (amber) centered on camera optical axis
      const zNear = zFocus + dofM * 0.5;
      const zFar = zFocus - dofM * 0.5;
      const sNear = Math.max(0.2, (wdM - dofM * 0.5) / wdM);
      const sFar = (wdM + dofM * 0.5) / wdM;
      bodyGroup.add(markToolVisualOnly(makeWireRect(fovWM * sNear, fovHM * sNear, 0xfacc15, zNear, camX, camY)));
      bodyGroup.add(markToolVisualOnly(makeWireRect(fovWM * sFar, fovHM * sFar, 0xfacc15, zFar, camX, camY)));

      // Physical hardware TCP sits strictly at camera/ring-light exit (lensZ), NOT air focus plane!
      tcpLocal.set(camX, camY, lensZ);
      workPointLocal = new THREE.Vector3(camX, camY, zFocus);
      engagementMode = 'non_contact_optical';
      recommendedStandoffMm = Math.round(wdM * 1000 * 10) / 10;

      updateVfx = (_dt, jogActive, elapsed) => {
        if (jogActive) {
          // 6 Hz crisp fly-photo strobe flash pulse on actual DR120-A45 LED diffuser
          const pulse = Math.pow(Math.max(0, Math.sin(elapsed * Math.PI * 12)), 6);
          if (diffuserMat) diffuserMat.emissiveIntensity = 0.65 * lightPct + pulse * 3.8 * lightPct;
          focusPlaneMat.opacity = 0.12 + pulse * 0.42;
          frustumMat.opacity = 0.13 + pulse * 0.2;
        } else {
          if (diffuserMat) diffuserMat.emissiveIntensity = 0.65 * lightPct;
          focusPlaneMat.opacity = 0.12;
          frustumMat.opacity = 0.13;
        }
      };
    } else if (toolId === 'vision_3d_laser') {
      // Twin-window 3D laser line profiler
      addBox(bodyGroup, 0.13, 0.044, 0.068, 0, 0, -0.05, darkMetal);
      addBox(bodyGroup, 0.134, 0.046, 0.01, 0, 0, -0.026, makeMat(0xdc2626, 0.4, 0.35));
      addBox(bodyGroup, 0.026, 0.022, 0.01, -0.036, 0, -0.088, slateMat);
      addBox(bodyGroup, 0.026, 0.022, 0.01, 0.036, 0, -0.088, slateMat);
      lensZ = -0.092;

      const zFocus = lensZ - wdM;
      const hw = fovWM * 0.5;
      const fanGeo = new THREE.BufferGeometry();
      fanGeo.setAttribute(
        'position',
        new THREE.BufferAttribute(
          new Float32Array([
            0, 0, lensZ, -hw, 0, zFocus - dofM * 0.5, hw, 0, zFocus - dofM * 0.5,
          ]),
          3
        )
      );
      const fanMat = new THREE.MeshBasicMaterial({
        color: 0xef4444,
        transparent: true,
        opacity: 0.26,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const laserFan = markToolVisualOnly(new THREE.Mesh(fanGeo, fanMat));
      laserFan.name = 'laser_fan_vfx';
      bodyGroup.add(laserFan);

      const scanLineMat = new THREE.MeshBasicMaterial({
        color: 0xff3b3b,
        transparent: true,
        opacity: 0.92,
      });
      const scanLine = markToolVisualOnly(new THREE.Mesh(new THREE.BoxGeometry(fovWM, 0.004, 0.004), scanLineMat));
      scanLine.name = 'laser_scan_line_vfx';
      scanLine.position.set(0, 0, zFocus);
      bodyGroup.add(scanLine);

      // Z measurement range guide (intensity-aware)
      bodyGroup.add(markToolVisualOnly(makeWireRect(fovWM, dofM * 0.25, 0xf87171, zFocus)));
      // Physical hardware TCP sits at laser emitter window (lensZ); laser scan line sits at zFocus
      tcpLocal.set(0, 0, lensZ);
      workPointLocal = new THREE.Vector3(0, 0, zFocus);
      engagementMode = 'non_contact_optical';
      recommendedStandoffMm = Math.round(wdM * 1000 * 10) / 10;

      updateVfx = (_dt, jogActive, elapsed) => {
        if (jogActive) {
          const sweepY = Math.sin(elapsed * 4.2) * (fovWM * 0.35);
          laserFan.position.y = sweepY;
          scanLine.position.y = sweepY;
          fanMat.opacity = (0.24 + 0.2 * lightPct) + 0.12 * Math.sin(elapsed * 22);
          scanLineMat.opacity = 0.65 + 0.35 * lightPct;
        } else {
          laserFan.position.y = 0;
          scanLine.position.y = 0;
          fanMat.opacity = 0.14 + 0.14 * lightPct;
          scanLineMat.opacity = 0.5 + 0.4 * lightPct;
        }
      };
    } else {
      // Dual-lens Stereo Structured Light Camera
      addBox(bodyGroup, 0.21, 0.048, 0.056, 0, 0, -0.046, darkMetal);
      addCylZ(bodyGroup, 0.017, 0.015, 0.024, -0.072, 0, -0.082, slateMat);
      addCylZ(bodyGroup, 0.017, 0.015, 0.024, 0.072, 0, -0.082, slateMat);
      addCylZ(bodyGroup, 0.014, 0.014, 0.02, 0, 0, -0.08, blueAccent);
      lensZ = -0.094;
      const zFocus = lensZ - wdM;

      // Overlapping stereo frustum lines + structured-light stripe plane
      const hw = fovWM * 0.5;
      const hh = fovHM * 0.5;
      const pts = [
        new THREE.Vector3(-0.072, 0, lensZ), new THREE.Vector3(-hw, -hh, zFocus),
        new THREE.Vector3(-0.072, 0, lensZ), new THREE.Vector3(hw, hh, zFocus),
        new THREE.Vector3(0.072, 0, lensZ), new THREE.Vector3(hw, -hh, zFocus),
        new THREE.Vector3(0.072, 0, lensZ), new THREE.Vector3(-hw, hh, zFocus),
      ];
      bodyGroup.add(markToolVisualOnly(new THREE.LineSegments(
        new THREE.BufferGeometry().setFromPoints(pts),
        new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.6 })
      )));
      bodyGroup.add(markToolVisualOnly(makeWireRect(fovWM, fovHM, 0x34d399, zFocus)));
      // Stereo DOF near / far boundary frames
      const stNear = zFocus + dofM * 0.5;
      const stFar = zFocus - dofM * 0.5;
      const stSNear = Math.max(0.25, (wdM - dofM * 0.5) / wdM);
      const stSFar = (wdM + dofM * 0.5) / wdM;
      bodyGroup.add(markToolVisualOnly(makeWireRect(fovWM * stSNear, fovHM * stSNear, 0xfacc15, stNear)));
      bodyGroup.add(markToolVisualOnly(makeWireRect(fovWM * stSFar, fovHM * stSFar, 0xfacc15, stFar)));

      // Structured light fringe stripes
      const stripeGroup = new THREE.Group();
      stripeGroup.name = 'stereo_fringe_vfx';
      stripeGroup.position.set(0, 0, zFocus);
      const stripeMats = [];
      for (let i = -4; i <= 4; i++) {
        const sm = new THREE.MeshBasicMaterial({
          color: 0x38bdf8,
          transparent: true,
          opacity: 0.16,
          side: THREE.DoubleSide,
          depthWrite: false,
        });
        stripeMats.push(sm);
        const bar = new THREE.Mesh(new THREE.PlaneGeometry(fovWM / 14, fovHM), sm);
        bar.position.x = (i / 4.5) * (fovWM * 0.44);
        stripeGroup.add(bar);
      }
      bodyGroup.add(markToolVisualOnly(stripeGroup));
      // Physical hardware TCP sits at stereo lens exit (lensZ); structured-light focus sits at zFocus
      tcpLocal.set(0, 0, lensZ);
      workPointLocal = new THREE.Vector3(0, 0, zFocus);
      engagementMode = 'non_contact_optical';
      recommendedStandoffMm = Math.round(wdM * 1000 * 10) / 10;

      updateVfx = (_dt, jogActive, elapsed) => {
        for (let i = 0; i < stripeMats.length; i++) {
          stripeMats[i].opacity = jogActive
            ? 0.08 + 0.45 * Math.pow(0.5 + 0.5 * Math.sin(elapsed * 14 + i * 0.9), 2)
            : 0.12;
        }
      };
    }
  }

  // ==================== 2. WELDING TOOLS (Ø 1 - 10 mm) ====================
  else if (toolId === 'weld_ultrasonic' || toolId === 'weld_arc' || toolId === 'weld_solder') {
    const diamM = Math.max(0.001, Math.min(0.01, Number(p.diameterMm ?? 4.0) / 1000));
    const stickM = Math.max(0.008, Number(p.stickoutMm ?? 30) / 1000);

    if (toolId === 'weld_ultrasonic') {
      const powerPct = Math.max(0.2, Math.min(1.0, Number(p.powerPct ?? 80) / 100));
      addCylZ(bodyGroup, 0.028, 0.028, 0.085, 0, 0, -0.058, darkMetal);
      addCylZ(bodyGroup, 0.024, 0.018, 0.055, 0, 0, -0.128, goldMat);
      const hornGroup = new THREE.Group();
      bodyGroup.add(hornGroup);
      const tipR = Math.max(0.0025, diamM * 0.65);
      addCylZ(hornGroup, 0.016, tipR, stickM, 0, 0, -0.155 - stickM * 0.5, aluMat);

      const tipZ = -0.155 - stickM;
      tcpLocal.set(0, 0, tipZ);
      engagementMode = 'contact_conformal';
      recommendedStandoffMm = 0;

      // Concentric acoustic ripple rings at contact plane
      const ripples = [];
      for (let i = 0; i < 4; i++) {
        const rm = new THREE.MeshBasicMaterial({
          color: 0x38bdf8,
          transparent: true,
          opacity: 0.0,
          side: THREE.DoubleSide,
          depthWrite: false,
        });
        const ring = markToolVisualOnly(new THREE.Mesh(new THREE.RingGeometry(0.006, 0.0085, 32), rm));
        ring.position.set(0, 0, tipZ);
        bodyGroup.add(ring);
        ripples.push({ mesh: ring, mat: rm, phase: i * 0.25 });
      }
      // Workpiece spot indicator scaled by diameterMm
      const weldSpot = markToolVisualOnly(new THREE.Mesh(
        new THREE.CircleGeometry(Math.max(0.001, diamM * 0.5), 24),
        new THREE.MeshBasicMaterial({ color: 0x60a5fa, transparent: true, opacity: 0.75, side: THREE.DoubleSide })
      ));
      weldSpot.position.set(0, 0, tipZ - 0.0008);
      bodyGroup.add(weldSpot);

      updateVfx = (_dt, jogActive, elapsed) => {
        if (jogActive) {
          hornGroup.position.z = Math.sin(elapsed * 95) * 0.0028 * powerPct;
          for (const rp of ripples) {
            const t = (elapsed * 1.9 + rp.phase) % 1.0;
            const s = 0.6 + t * (4.5 + powerPct * 3.0);
            rp.mesh.scale.setScalar(s);
            rp.mat.opacity = (1.0 - t) * 0.78 * powerPct;
          }
        } else {
          hornGroup.position.z = 0;
          for (const rp of ripples) rp.mat.opacity = 0;
        }
      };
    } else if (toolId === 'weld_arc') {
      // Gooseneck MIG/MAG torch: keep flange & handle aligned on Z axis;
      // tiltDeg bends the gooseneck smoothly via CubicBezierCurve3 + TubeGeometry.
      bodyGroup.rotation.y = 0;
      const wireFeed = Number(p.wireFeedMMin ?? 6.5);
      const neckAngleRad = Math.max(0, Math.min(45, Number(p.tiltDeg ?? 22))) * DEG2RAD;

      const rubberMat = makeMat(0x111827, 0.22, 0.72);
      const chromeMat = makeMat(0xcbd5e1, 0.9, 0.18);
      const brassMat = makeMat(0xd97706, 0.86, 0.24);
      const ceramicMat = makeMat(0xf1f5f9, 0.15, 0.45);
      const nozzleCopperMat = makeMat(0xd97736, 0.88, 0.22);

      // 1. Collision-clutch mount & quick-change collar on Z axis (below ISO flange)
      addCylZ(bodyGroup, 0.032, 0.030, 0.014, 0, 0, -0.023, darkMetal, 28);
      addCylZ(bodyGroup, 0.0335, 0.0335, 0.005, 0, 0, -0.020, blueAccent, 28);
      for (let i = 0; i < 4; i++) {
        const a = (i * Math.PI) / 2 + Math.PI / 4;
        addCylZ(bodyGroup, 0.0032, 0.0032, 0.006, Math.cos(a) * 0.025, Math.sin(a) * 0.025, -0.015, chromeMat, 12);
      }

      // 2. Torch body / insulated handle + brass lock nut
      addCylZ(bodyGroup, 0.020, 0.017, 0.056, 0, 0, -0.058, rubberMat, 24);
      addCylZ(bodyGroup, 0.0185, 0.0185, 0.012, 0, 0, -0.091, brassMat, 24);
      addCylZ(bodyGroup, 0.0135, 0.012, 0.016, 0, 0, -0.104, slateMat, 24);

      // Rear power/wire-feed cable strain relief & short flexible whip
      const cableCurve = new THREE.CubicBezierCurve3(
        new THREE.Vector3(-0.014, 0, -0.048),
        new THREE.Vector3(-0.038, 0, -0.038),
        new THREE.Vector3(-0.052, 0, -0.018),
        new THREE.Vector3(-0.058, 0, 0.008)
      );
      const cableMesh = new THREE.Mesh(
        new THREE.TubeGeometry(cableCurve, 14, 0.0068, 12, false),
        rubberMat
      );
      cableMesh.castShadow = true;
      bodyGroup.add(cableMesh);

      // 3. Smooth gooseneck tube (CubicBezierCurve3) curving toward +X / -Z by neckAngleRad
      const dir = new THREE.Vector3(Math.sin(neckAngleRad), 0, -Math.cos(neckAngleRad)).normalize();
      const neckStart = new THREE.Vector3(0, 0, -0.110);
      const neckEnd = new THREE.Vector3(
        Math.sin(neckAngleRad) * 0.058,
        0,
        -0.110 - (0.042 + 0.036 * Math.cos(neckAngleRad))
      );
      const ctrl1 = new THREE.Vector3(0, 0, -0.146);
      const ctrl2 = neckEnd.clone().addScaledVector(dir, -0.036);

      const neckCurve = new THREE.CubicBezierCurve3(neckStart, ctrl1, ctrl2, neckEnd);
      const neckMesh = new THREE.Mesh(
        new THREE.TubeGeometry(neckCurve, 24, 0.0092, 18, false),
        chromeMat
      );
      neckMesh.castShadow = true;
      neckMesh.receiveShadow = true;
      bodyGroup.add(neckMesh);

      // 4. Coaxial front assembly aligned strictly along neck end tangent `dir`
      const frontGroup = new THREE.Group();
      frontGroup.position.copy(neckEnd);
      frontGroup.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, -1), dir);
      bodyGroup.add(frontGroup);

      // Ceramic insulator ring + brass diffuser collar
      addCylZ(frontGroup, 0.0108, 0.0108, 0.009, 0, 0, -0.003, ceramicMat, 22);
      // Tapered copper gas nozzle
      addCylZ(frontGroup, 0.0112, 0.0082, 0.038, 0, 0, -0.026, nozzleCopperMat, 24);
      // Dark inner gas bore at nozzle mouth
      addCylZ(frontGroup, 0.0062, 0.0062, 0.002, 0, 0, -0.0445, rubberMat, 18);
      // Contact tip protruding slightly inside/at mouth
      addCylZ(frontGroup, 0.0032, 0.0024, 0.012, 0, 0, -0.044, brassMat, 16);
      // Filler wire along exact nozzle axis
      const wireR = Math.max(0.0007, diamM * 0.22);
      addCylZ(frontGroup, wireR, wireR, stickM, 0, 0, -0.045 - stickM * 0.5, chromeMat, 12);

      const nozzleTipPos = neckEnd.clone().addScaledVector(dir, 0.045);
      const tipPos = neckEnd.clone().addScaledVector(dir, 0.045 + stickM);
      const tipX = tipPos.x;
      const tipZ = tipPos.z;
      const tcpRef = String(p.tcpReference || 'wire_tip');
      // Supports BOTH welding TCP calibration conventions:
      // - 'wire_tip': physical TCP at wire tip (process standoff = 2.5 mm arc gap)
      // - 'nozzle_tip': physical TCP at gas nozzle / contact-tip exit (process standoff = stickoutMm)
      tcpLocal.copy(tcpRef === 'nozzle_tip' ? nozzleTipPos : tipPos);
      workPointLocal = tipPos.clone();
      engagementMode = 'near_field_contour';
      recommendedStandoffMm = tcpRef === 'nozzle_tip' ? Math.round(stickM * 1000 * 10) / 10 : 2.5;

      // Electric blue-white arc plasma core
      const arcMat = new THREE.MeshBasicMaterial({ color: 0xe0f2fe, transparent: true, opacity: 0.0 });
      const arcCore = markToolVisualOnly(new THREE.Mesh(new THREE.SphereGeometry(Math.max(0.004, diamM * 0.9), 16, 14), arcMat));
      arcCore.position.copy(tipPos);
      const haloMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.0 });
      const arcHalo = markToolVisualOnly(new THREE.Mesh(new THREE.SphereGeometry(Math.max(0.012, diamM * 2.4), 16, 14), haloMat));
      arcHalo.position.copy(tipPos);
      bodyGroup.add(arcCore, arcHalo);

      // 64 Gravity-driven spark particles
      const SPARK_N = 64;
      const sparkPos = new Float32Array(SPARK_N * 3);
      const sparkVel = Array.from({ length: SPARK_N }, () => new THREE.Vector3());
      const sparkLife = new Float32Array(SPARK_N);
      const resetSpark = (i) => {
        const a = Math.random() * Math.PI * 2;
        const spd = 0.28 + Math.random() * (0.45 + wireFeed * 0.04);
        sparkPos[i * 3] = tipX;
        sparkPos[i * 3 + 1] = 0;
        sparkPos[i * 3 + 2] = tipZ;
        sparkVel[i].set(Math.cos(a) * spd, Math.sin(a) * spd, (Math.random() * 0.55 - 0.15) * spd);
        sparkLife[i] = 0.15 + Math.random() * 0.45;
      };
      for (let i = 0; i < SPARK_N; i++) resetSpark(i);

      const sparkGeo = new THREE.BufferGeometry();
      sparkGeo.setAttribute('position', new THREE.BufferAttribute(sparkPos, 3));
      const sparkMat = new THREE.PointsMaterial({
        color: 0xfbbf24,
        size: 0.0075,
        transparent: true,
        opacity: 0.0,
      });
      const sparks = markToolVisualOnly(new THREE.Points(sparkGeo, sparkMat));
      bodyGroup.add(sparks);

      updateVfx = (dt, jogActive, elapsed) => {
        if (jogActive) {
          const flicker = 0.72 + 0.28 * Math.sin(elapsed * 78) * Math.cos(elapsed * 53);
          arcMat.opacity = 0.92 * flicker;
          haloMat.opacity = 0.34 * flicker;
          arcCore.scale.setScalar(0.85 + 0.35 * flicker);
          sparkMat.opacity = 0.95;
          const step = Math.min(0.05, dt || 0.016);
          for (let i = 0; i < SPARK_N; i++) {
            sparkLife[i] -= step;
            if (sparkLife[i] <= 0) {
              resetSpark(i);
            } else {
              sparkVel[i].z -= 1.8 * step; // gravity along -Z
              sparkPos[i * 3] += sparkVel[i].x * step;
              sparkPos[i * 3 + 1] += sparkVel[i].y * step;
              sparkPos[i * 3 + 2] += sparkVel[i].z * step;
            }
          }
          sparkGeo.attributes.position.needsUpdate = true;
        } else {
          arcMat.opacity = 0;
          haloMat.opacity = 0;
          sparkMat.opacity = 0;
        }
      };
    } else {
      // Automatic Solder-Wire Soldering Iron Head
      const tempC = Number(p.tempC ?? 365);
      addCylZ(bodyGroup, 0.018, 0.016, 0.09, 0, 0, -0.06, darkMetal);
      addCylZ(bodyGroup, 0.011, 0.008, 0.048, 0, 0, -0.128, aluMat);
      // Side wire feeder tube
      const feeder = addCylZ(bodyGroup, 0.003, 0.003, 0.085, 0.022, 0, -0.142, slateMat);
      feeder.rotation.y = -0.32;

      const tipMat = new THREE.MeshStandardMaterial({
        color: 0xb45309,
        emissive: 0xff5500,
        emissiveIntensity: 0.12,
        metalness: 0.75,
        roughness: 0.3,
      });
      const tipR = Math.max(0.001, diamM * 0.5);
      addCylZ(bodyGroup, Math.max(0.004, tipR * 1.6), tipR * 0.55, stickM, 0, 0, -0.152 - stickM * 0.5, tipMat);
      const tipZ = -0.152 - stickM;
      tcpLocal.set(0, 0, tipZ);
      engagementMode = 'near_field_contour';
      recommendedStandoffMm = 0.5;

      // Molten solder bead + gentle flux smoke
      const dropMat = new THREE.MeshStandardMaterial({
        color: 0xe2e8f0,
        emissive: 0xf97316,
        emissiveIntensity: 0.0,
        metalness: 0.9,
        roughness: 0.15,
      });
      const droplet = markToolVisualOnly(new THREE.Mesh(new THREE.SphereGeometry(Math.max(0.0015, diamM * 0.55), 14, 12), dropMat));
      droplet.position.set(0, 0, tipZ);
      bodyGroup.add(droplet);

      const SMOKE_N = 28;
      const smokePos = new Float32Array(SMOKE_N * 3);
      const smokePhase = Float32Array.from({ length: SMOKE_N }, () => Math.random());
      const smokeGeo = new THREE.BufferGeometry();
      smokeGeo.setAttribute('position', new THREE.BufferAttribute(smokePos, 3));
      const smokeMat = new THREE.PointsMaterial({ color: 0xcbd5e1, size: 0.012, transparent: true, opacity: 0.0 });
      bodyGroup.add(markToolVisualOnly(new THREE.Points(smokeGeo, smokeMat)));

      updateVfx = (dt, jogActive, elapsed) => {
        const heatRatio = Math.max(0.2, Math.min(1.0, (tempC - 220) / 230));
        if (jogActive) {
          tipMat.emissiveIntensity = 0.8 + 1.4 * heatRatio + 0.25 * Math.sin(elapsed * 10);
          dropMat.emissiveIntensity = 0.9 * heatRatio;
          droplet.scale.setScalar(1.0 + 0.18 * Math.sin(elapsed * 8));
          smokeMat.opacity = 0.36;
          const step = Math.min(0.05, dt || 0.016);
          for (let i = 0; i < SMOKE_N; i++) {
            smokePhase[i] = (smokePhase[i] + step * 0.55) % 1.0;
            const t = smokePhase[i];
            smokePos[i * 3] = Math.sin(elapsed * 2 + i) * 0.012 * t;
            smokePos[i * 3 + 1] = Math.cos(elapsed * 1.7 + i) * 0.012 * t;
            smokePos[i * 3 + 2] = tipZ + t * 0.095;
          }
          smokeGeo.attributes.position.needsUpdate = true;
        } else {
          tipMat.emissiveIntensity = 0.14;
          dropMat.emissiveIntensity = 0;
          droplet.scale.setScalar(0.8);
          smokeMat.opacity = 0;
        }
      };
    }
  }

  // ==================== 3. SPRAYING TOOLS (Cone/Fan/Spot, 10 - 200 mm) ====================
  else if (toolId === 'spray_air' || toolId === 'spray_rotary' || toolId === 'spray_micro') {
    const pattern = String(p.pattern || 'fan'); // 'cone' | 'fan' | 'spot'
    const widthM = Math.max(0.01, Math.min(0.2, Number(p.widthMm ?? 110) / 1000));
    const distM = Math.max(0.04, Math.min(0.42, Number(p.distanceMm ?? 200) / 1000));
    const fanRotRad = Number(p.fanAngleDeg ?? 0) * DEG2RAD;

    // Industrial spray gun body
    addBox(bodyGroup, 0.044, 0.036, 0.078, 0, 0, -0.052, aluMat);
    addBox(bodyGroup, 0.034, 0.03, 0.042, 0.036, 0, -0.06, darkMetal);
    let bellCup = null;
    if (toolId === 'spray_rotary') {
      bellCup = addCylZ(bodyGroup, 0.014, 0.026, 0.028, 0, 0, -0.106, blueAccent, 24);
    } else if (toolId === 'spray_micro') {
      addCylZ(bodyGroup, 0.008, 0.004, 0.034, 0, 0, -0.108, copperMat);
    } else {
      addCylZ(bodyGroup, 0.015, 0.011, 0.028, 0, 0, -0.105, goldMat);
    }

    const nozzleZ = -0.122;
    const targetZ = nozzleZ - distM;
    // Physical hardware TCP sits strictly at spray nozzle exit (nozzleZ), NOT air spray landing spot!
    tcpLocal.set(0, 0, nozzleZ);
    workPointLocal = new THREE.Vector3(0, 0, targetZ);
    engagementMode = 'non_contact_spray';
    recommendedStandoffMm = Math.round(distM * 1000 * 10) / 10;

    const sprayGroup = new THREE.Group();
    sprayGroup.name = 'spray_plume_vfx';
    sprayGroup.rotation.z = fanRotRad;
    bodyGroup.add(sprayGroup);

    const rX = widthM * 0.5;
    const rY = pattern === 'fan' ? Math.max(0.005, widthM * 0.09) : rX;
    const rTop = pattern === 'spot' ? rX * 0.72 : 0.004;

    // Translucent spray volume envelope
    const coneGeo = new THREE.CylinderGeometry(rTop, 1.0, distM, 28, 1, true);
    coneGeo.rotateX(Math.PI / 2);
    coneGeo.scale(1, 1, 1);
    // Scale bottom ring elliptically via vertex transform
    const posAttr = coneGeo.attributes.position;
    for (let i = 0; i < posAttr.count; i++) {
      const z = posAttr.getZ(i);
      const t = (distM * 0.5 - z) / distM; // 0 at nozzle (+distM/2), 1 at target (-distM/2)
      const scaleX = rTop * (1 - t) + rX * t;
      const scaleY = rTop * (1 - t) + rY * t;
      const vx = posAttr.getX(i);
      const vy = posAttr.getY(i);
      const len = Math.hypot(vx, vy) || 1;
      posAttr.setXY(i, (vx / len) * scaleX, (vy / len) * scaleY);
    }
    coneGeo.computeVertexNormals();

    const coneMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.16,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const coneMesh = new THREE.Mesh(coneGeo, coneMat);
    coneMesh.position.set(0, 0, nozzleZ - distM * 0.5);
    sprayGroup.add(coneMesh);

    // Virtual coverage footprint on target plane
    const spotGeo = new THREE.CircleGeometry(1.0, 36);
    spotGeo.scale(rX, rY, 1);
    const spotMat = new THREE.MeshBasicMaterial({
      color: 0x34d399,
      transparent: true,
      opacity: 0.28,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const spotMesh = new THREE.Mesh(spotGeo, spotMat);
    spotMesh.position.set(0, 0, targetZ);
    sprayGroup.add(spotMesh);

    const spotOutline = makeWireCircle(1.0, 0x34d399, targetZ, 40);
    spotOutline.scale.set(rX, rY, 1);
    sprayGroup.add(spotOutline);

    // 140 Lightweight GPU spray mist particles strictly matching pattern & widthMm
    const PART_N = 140;
    const partPos = new Float32Array(PART_N * 3);
    const partU = Float32Array.from({ length: PART_N }, () => Math.random());
    const partAng = Float32Array.from({ length: PART_N }, () => Math.random() * Math.PI * 2);
    const partRad = Float32Array.from({ length: PART_N }, () => Math.sqrt(Math.random()));
    const partGeo = new THREE.BufferGeometry();
    partGeo.setAttribute('position', new THREE.BufferAttribute(partPos, 3));
    const partMat = new THREE.PointsMaterial({
      color: 0x7dd3fc,
      size: 0.0055,
      transparent: true,
      opacity: 0.0,
    });
    sprayGroup.add(new THREE.Points(partGeo, partMat));
    markToolVisualOnly(sprayGroup);

    updateVfx = (dt, jogActive, elapsed) => {
      if (bellCup && jogActive) {
        bellCup.rotation.z += (dt || 0.016) * 28;
      }
      if (jogActive) {
        coneMat.opacity = 0.24 + 0.06 * Math.sin(elapsed * 18);
        spotMat.opacity = 0.48 + 0.14 * Math.sin(elapsed * 12);
        partMat.opacity = 0.88;
        const step = Math.min(0.05, dt || 0.016);
        for (let i = 0; i < PART_N; i++) {
          partU[i] = (partU[i] + step * 2.4) % 1.0;
          const t = partU[i];
          const curRx = rTop * (1 - t) + rX * t;
          const curRy = rTop * (1 - t) + rY * t;
          const r = partRad[i];
          partPos[i * 3] = Math.cos(partAng[i]) * curRx * r;
          partPos[i * 3 + 1] = Math.sin(partAng[i]) * curRy * r;
          partPos[i * 3 + 2] = nozzleZ - t * distM;
        }
        partGeo.attributes.position.needsUpdate = true;
      } else {
        coneMat.opacity = 0.14;
        spotMat.opacity = 0.22;
        partMat.opacity = 0;
      }
    };
  }

  // ==================== 4. GLUING TOOLS (Ø 0.1 - 10 mm) ====================
  else if (toolId === 'glue_needle' || toolId === 'glue_jet' || toolId === 'glue_bulk') {
    const diamMm = Math.max(0.1, Math.min(10.0, Number(p.diameterMm ?? 1.2)));
    const flowRate = Math.max(0.2, Number(p.flowRateMlMin ?? 4.0));
    const boost = Math.max(1.0, Math.min(5.0, Number(p.visualBoost ?? 1.5)));
    const beadColorHex = new THREE.Color(String(p.beadColor || '#38bdf8'));

    if (toolId === 'glue_bulk') {
      addCylZ(bodyGroup, 0.032, 0.032, 0.12, 0, 0, -0.072, darkMetal);
      addCylZ(bodyGroup, 0.022, 0.008, 0.048, 0, 0, -0.156, aluMat);
    } else if (toolId === 'glue_jet') {
      addBox(bodyGroup, 0.048, 0.038, 0.095, 0, 0, -0.06, darkMetal);
      addCylZ(bodyGroup, 0.012, 0.006, 0.045, 0, 0, -0.13, goldMat);
    } else {
      addCylZ(bodyGroup, 0.015, 0.014, 0.095, 0, 0, -0.062, makeMat(0xcbd5e1, 0.25, 0.2, { transparent: true, opacity: 0.78 }));
      addCylZ(bodyGroup, 0.011, 0.007, 0.022, 0, 0, -0.12, blueAccent);
    }

    const needleOuterR = Math.max(0.0008, (diamMm / 2000) * 1.4);
    addCylZ(bodyGroup, Math.max(0.003, needleOuterR * 1.8), needleOuterR, 0.038, 0, 0, -0.15, aluMat);
    const tipZ = -0.17;
    tcpLocal.set(0, 0, tipZ);
    engagementMode = 'near_field_contour';
    recommendedStandoffMm = toolId === 'glue_jet' ? 5.0 : 1.5;

    // Dispense / suck-back status indicator ring
    const statusMat = new THREE.MeshBasicMaterial({ color: 0xfacc15, transparent: true, opacity: 0.85, side: THREE.DoubleSide });
    const statusRing = markToolVisualOnly(new THREE.Mesh(new THREE.RingGeometry(0.012, 0.016, 28), statusMat));
    statusRing.position.set(0, 0, -0.125);
    bodyGroup.add(statusRing);

    // Continuous 3D extruded glue bead along a figure-8 / loop test bed beneath the nozzle
    const BEAD_PTS = 90;
    const beadRadiusM = Math.max(0.00035, (diamMm / 2000) * boost);
    const beadMat = new THREE.MeshStandardMaterial({
      color: beadColorHex,
      emissive: beadColorHex,
      emissiveIntensity: 0.22,
      roughness: 0.22,
      metalness: 0.08,
    });
    const beadGeo = new THREE.SphereGeometry(beadRadiusM, 10, 8);
    const beadInst = markToolVisualOnly(new THREE.InstancedMesh(beadGeo, beadMat, BEAD_PTS));
    beadInst.count = 0;
    beadInst.frustumCulled = false;
    bodyGroup.add(beadInst);

    // Glass substrate reference disk under nozzle (Floating Inspection Stage ONLY)
    if (options.showTestBed) {
      const bed = markToolVisualOnly(new THREE.Mesh(
        new THREE.CylinderGeometry(0.085, 0.085, 0.004, 36),
        makeMat(0x1e293b, 0.3, 0.65, { transparent: true, opacity: 0.5 })
      ));
      bed.rotation.x = Math.PI / 2;
      bed.position.set(0, 0, tipZ - 0.005);
      bodyGroup.add(bed);
    }

    const dummy = new THREE.Object3D();
    let beadProgress = 0;

    updateVfx = (dt, jogActive, _elapsed) => {
      if (jogActive) {
        statusMat.color.setHex(0x34d399);
        const speed = 18 + Math.min(45, flowRate * 1.1);
        beadProgress = (beadProgress + (dt || 0.016) * speed) % (BEAD_PTS + 12);
        const visibleCount = Math.min(BEAD_PTS, Math.floor(beadProgress));
        for (let i = 0; i < visibleCount; i++) {
          const u = (i / BEAD_PTS) * Math.PI * 2;
          const x = Math.sin(u) * 0.052;
          const y = Math.sin(u) * Math.cos(u) * 0.052;
          dummy.position.set(x, y, tipZ - 0.002 + beadRadiusM);
          dummy.scale.setScalar(1.0);
          dummy.updateMatrix();
          beadInst.setMatrixAt(i, dummy.matrix);
        }
        beadInst.count = visibleCount;
        beadInst.instanceMatrix.needsUpdate = true;
      } else {
        // Suck-back (回吸断胶) amber indicator
        statusMat.color.setHex(0xfacc15);
        beadInst.count = 0;
        beadProgress = 0;
      }
    };
  }

  // ==================== 5. ROBOTIC GRASPING MODULES (15 TYPES) ====================
  else if (toolId.startsWith('grip_')) {
    const gRes = buildGripperTool(toolId, p, bodyGroup);
    tcpLocal.copy(gRes.tcpLocal);
    workPointLocal = gRes.workPointLocal;
    engagementMode = gRes.engagementMode;
    recommendedStandoffMm = gRes.recommendedStandoffMm;
    updateVfx = gRes.updateVfx;
    if (gRes.toolApi) {
      root.userData.toolApi = gRes.toolApi;
    }
  }

  // ==================== 6. CUSTOM DUAL-TCP END EFFECTORS ====================
  else if (toolId === 'custom_optical_pack_dual_tcp') {
    const activeTcpInit = String(p.activeTcp || 'tcp_grip');
    const openPctInit = Math.max(0, Math.min(100, Number(p.openPct ?? 68)));
    const vacPctInit = Math.max(0, Math.min(100, Number(p.vacuumPct ?? 0)));
    const spanM = Math.max(0.14, Math.min(0.38, Number(p.foamFrameSpanMm ?? 240) / 1000));
    const widthM = spanM * 0.64;

    const pomWhite = makeMat(0xf1f5f9, 0.12, 0.34);
    const softBluePad = makeMat(0x38bdf8, 0.14, 0.42);
    const carbonMat = makeMat(0x1e293b, 0.38, 0.45);

    // Compact flange adapter & pneumatic distribution block
    addCylZ(bodyGroup, 0.036, 0.036, 0.022, 0, 0, -0.011, aluMat, 24);
    addBox(bodyGroup, 0.068, 0.092, 0.036, 0, 0, -0.040, darkMetal);

    // TCP-1: Center slim anti-scratch silicone-padded parallel gripper (protrudes down to -0.172)
    const gripAssembly = new THREE.Group();
    gripAssembly.name = 'optical_soft_gripper';
    addBox(gripAssembly, 0.044, 0.088, 0.034, 0, 0, -0.075, slateMat);
    const leftFinger = new THREE.Group();
    const rightFinger = new THREE.Group();
    for (const [fg, sgn] of [[leftFinger, -1], [rightFinger, 1]]) {
      // Aluminum finger blade + white POM/silicone anti-scratch optical cushion tip
      addBox(fg, 0.014, 0.010, 0.064, 0, 0, -0.124, aluMat);
      addBox(fg, 0.022, 0.014, 0.034, 0, -sgn * 0.002, -0.155, pomWhite);
      addBox(fg, 0.020, 0.004, 0.028, 0, -sgn * 0.008, -0.156, softBluePad);
      gripAssembly.add(fg);
    }
    bodyGroup.add(gripAssembly);

    // TCP-2: Retractable lightweight carbon 4-cup vacuum suction frame for EPE foam separator sheets
    const foamFrame = new THREE.Group();
    foamFrame.name = 'foam_suction_frame';
    // Twin pneumatic lift guide rods
    for (const sx of [-0.026, 0.026]) {
      addCylZ(foamFrame, 0.006, 0.006, 0.072, sx, 0, -0.072, aluMat, 12);
    }
    // Lightweight X-crossbar frame (non-interfering with center fingers)
    const barZ = -0.106;
    addBox(foamFrame, spanM, 0.016, 0.012, 0, widthM * 0.5, barZ, carbonMat);
    addBox(foamFrame, spanM, 0.016, 0.012, 0, -widthM * 0.5, barZ, carbonMat);
    addBox(foamFrame, 0.016, widthM, 0.012, spanM * 0.5, 0, barZ, carbonMat);
    addBox(foamFrame, 0.016, widthM, 0.012, -spanM * 0.5, 0, barZ, carbonMat);
    addBox(foamFrame, spanM, 0.012, 0.010, 0, 0, barZ + 0.008, aluMat);

    const cupRings = [];
    const suctionRingMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.72,
      side: THREE.DoubleSide,
    });
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        const cx = sx * (spanM * 0.44);
        const cy = sy * (widthM * 0.44);
        addCylZ(foamFrame, 0.007, 0.007, 0.024, cx, cy, barZ - 0.015, aluMat, 12);
        addCylZ(foamFrame, 0.010, 0.018, 0.020, cx, cy, barZ - 0.036, softBluePad, 16);
        const ring = markToolVisualOnly(new THREE.Mesh(new THREE.RingGeometry(0.014, 0.024, 20), suctionRingMat));
        ring.position.set(cx, cy, barZ - 0.048);
        ring.visible = vacPctInit > 5;
        foamFrame.add(ring);
        cupRings.push(ring);
      }
    }
    bodyGroup.add(foamFrame);

    // Dynamic workpiece/foam hold anchor right at active TCP tip
    const holdAnchor = new THREE.Group();
    holdAnchor.name = 'tool_dynamic_hold_anchor';
    holdAnchor.position.set(0, 0, -0.172);
    bodyGroup.add(holdAnchor);

    let curActiveTcp = activeTcpInit;
    let curOpenPct = openPctInit;
    let curVacPct = vacPctInit;

    const applyToolState = () => {
      const halfSpread = 0.009 + (curOpenPct / 100) * 0.032;
      leftFinger.position.y = -halfSpread;
      rightFinger.position.y = halfSpread;
      // When foam TCP is active, foam suction frame extends down to -0.172 (z shift -0.020) while fingers retract slightly
      const foamMode = curActiveTcp === 'tcp_foam';
      foamFrame.position.z = foamMode ? -0.020 : 0.024;
      gripAssembly.position.z = foamMode ? 0.024 : 0.0;
      const showVac = foamMode || curVacPct > 5;
      for (const r of cupRings) r.visible = showVac && curVacPct > 5;
    };
    applyToolState();

    // Expose live animation API on root.userData.toolApi for dynamic pick-and-place choreography
    root.userData.toolApi = {
      setActiveTcp(mode) {
        curActiveTcp = mode === 'tcp_foam' ? 'tcp_foam' : 'tcp_grip';
        applyToolState();
      },
      setGripOpenPct(pct) {
        curOpenPct = Math.max(0, Math.min(100, Number(pct) || 0));
        applyToolState();
      },
      setFoamVacuumPct(pct) {
        curVacPct = Math.max(0, Math.min(100, Number(pct) || 0));
        applyToolState();
      },
      getHoldAnchor() {
        return holdAnchor;
      },
    };

    tcpLocal.set(0, 0, -0.172);
    workPointLocal = new THREE.Vector3(0, 0, -0.172);
    engagementMode = 'contact_grip';
    recommendedStandoffMm = 0;

    updateVfx = (_dt, jogActive, elapsed) => {
      const pulse = 0.85 + 0.25 * Math.sin(elapsed * 12);
      for (const r of cupRings) {
        if (r.visible) r.scale.setScalar(pulse);
      }
      if (jogActive && curVacPct === 0) {
        const s = 50 + 38 * Math.sin(elapsed * 3.0);
        curOpenPct = s;
        applyToolState();
      }
    };
  } else if (toolId === 'custom_vision_grip_dual_tcp') {
    const spanM = Math.max(0.04, Math.min(0.14, Number(p.spanMm ?? 84) / 1000));
    const fingerLenM = Math.max(0.06, Math.min(0.14, Number(p.fingerLenMm ?? 100) / 1000));
    const camOffM = Math.max(0.052, Math.min(0.085, Number(p.camOffsetMm ?? 68) / 1000));
    const pomWhite = makeMat(0xf1f5f9, 0.12, 0.34);
    const softBluePad = makeMat(0x38bdf8, 0.14, 0.42);
    const tipZ = -0.074 - fingerLenM; // -0.174 m at default 100 mm fingerLen

    // Compact anodized dark-gray ISO flange & dual-mode manifold block (z = 0 .. -0.052 m)
    addBox(bodyGroup, 0.064, 0.072, 0.036, 0, 0, -0.034, darkMetal);

    // Gripper Branch (tcp_grip, axial center (0, 0, -0.174))
    addBox(bodyGroup, 0.036, spanM + 0.024, 0.022, 0, 0, -0.063, slateMat);
    const leftFinger = new THREE.Group();
    const rightFinger = new THREE.Group();
    for (const [fg, sgn] of [[leftFinger, -1], [rightFinger, 1]]) {
      addBox(fg, 0.020, 0.010, fingerLenM * 0.45, 0, sgn * 0.006, -0.074 - fingerLenM * 0.225, aluMat);
      addBox(fg, 0.022, 0.011, fingerLenM * 0.62, 0, sgn * 0.005, -0.074 - fingerLenM * 0.69, pomWhite);
      addBox(fg, 0.018, 0.004, fingerLenM * 0.56, 0, sgn * 0.001, -0.074 - fingerLenM * 0.72, softBluePad);
      bodyGroup.add(fg);
    }

    const gripLedMat = new THREE.MeshStandardMaterial({
      color: 0x10b981,
      emissive: 0x10b981,
      emissiveIntensity: 1.4,
      roughness: 0.25,
    });
    const gripLed = markToolVisualOnly(new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.008, 0.005), gripLedMat));
    gripLed.position.set(-0.020, 0, -0.063);
    bodyGroup.add(gripLed);

    const holdAnchor = new THREE.Group();
    holdAnchor.name = 'tool_dynamic_hold_anchor';
    holdAnchor.position.set(0, 0, tipZ);
    bodyGroup.add(holdAnchor);

    // Tool-Head Camera Branch (tcp_cam, side-mounted at (camOffM, 0, -0.115), 59 mm recessed from -0.174)
    addBox(bodyGroup, camOffM + 0.024, 0.038, 0.016, camOffM * 0.5, 0, -0.044, aluMat);
    addBox(bodyGroup, 0.042, 0.042, 0.048, camOffM, 0, -0.076, darkMetal);
    addCylZ(bodyGroup, 0.014, 0.012, 0.015, camOffM, 0, -0.1075, slateMat, 20);

    const camRingMat = new THREE.MeshBasicMaterial({
      color: 0x22d3ee,
      transparent: true,
      opacity: 0.35,
      side: THREE.DoubleSide,
    });
    const camRing = markToolVisualOnly(new THREE.Mesh(new THREE.RingGeometry(0.013, 0.021, 24), camRingMat));
    camRing.position.set(camOffM, 0, -0.1155);
    bodyGroup.add(camRing);

    const camLedMat = new THREE.MeshStandardMaterial({
      color: 0x06b6d4,
      emissive: 0x06b6d4,
      emissiveIntensity: 0.5,
      roughness: 0.25,
    });
    const camLed = markToolVisualOnly(new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, 0.006, 12), camLedMat));
    camLed.rotation.x = Math.PI / 2;
    camLed.position.set(camOffM + 0.014, 0.014, -0.052);
    bodyGroup.add(camLed);

    const camLensAnchor = new THREE.Group();
    camLensAnchor.name = 'tool_cam_lens_anchor';
    camLensAnchor.position.set(camOffM, 0, -0.115);
    markToolVisualOnly(camLensAnchor);
    bodyGroup.add(camLensAnchor);

    // Non-collidable downward/forward (-Z) translucent cyan FOV scan cone & laser crosshair
    // Focal plane at tipZ - 0.185 (z = -0.359 m at default 100 mm fingerLen) so scanning at pf.z + 0.185 lands flush on pf.z
    const focalZ = tipZ - 0.185;
    const coneLen = Math.max(0.08, -0.115 - focalZ);
    const camFovGroup = new THREE.Group();
    camFovGroup.name = 'tool_cam_fov_vfx';
    const fovConeMat = new THREE.MeshBasicMaterial({
      color: 0x06b6d4,
      transparent: true,
      opacity: 0.18,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const fovConeMesh = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.078, coneLen, 4, 1, true), fovConeMat);
    fovConeMesh.rotation.x = Math.PI / 2;
    fovConeMesh.rotation.z = Math.PI / 4;
    fovConeMesh.position.set(camOffM, 0, -0.115 - coneLen * 0.5);
    camFovGroup.add(fovConeMesh);

    const crossMat = new THREE.LineBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.85 });
    const crossHGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(camOffM - 0.036, 0, focalZ),
      new THREE.Vector3(camOffM + 0.036, 0, focalZ),
    ]);
    const crossVGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(camOffM, -0.036, focalZ),
      new THREE.Vector3(camOffM, 0.036, focalZ),
    ]);
    camFovGroup.add(new THREE.Line(crossHGeo, crossMat));
    camFovGroup.add(new THREE.Line(crossVGeo, crossMat));
    camFovGroup.add(makeWireRect(0.096, 0.096, 0x22d3ee, focalZ, camOffM, 0));
    camFovGroup.visible = false;
    bodyGroup.add(markToolVisualOnly(camFovGroup));

    let curMode = String(p.activeMode || p.activeTcp || 'tcp_grip') === 'tcp_cam' ? 'tcp_cam' : 'tcp_grip';
    let curOpenPct = Math.max(0, Math.min(100, Number(p.openPct ?? 72)));
    let curStrobe = 0;

    const applyDualModeState = () => {
      const openSpanM = spanM * (0.25 + 0.75 * (curOpenPct / 100));
      leftFinger.position.y = -openSpanM * 0.5;
      rightFinger.position.y = openSpanM * 0.5;

      const camActive = curMode === 'tcp_cam';
      gripLedMat.emissiveIntensity = camActive ? 0.2 : 1.8;
      camLedMat.emissiveIntensity = camActive ? 1.8 : 0.3;
      camRingMat.opacity = Math.max(camActive ? 0.58 : 0.16, 0.2 + curStrobe * 0.75);
      fovConeMat.opacity = 0.12 + curStrobe * 0.28;
      crossMat.opacity = 0.35 + curStrobe * 0.65;
      camFovGroup.visible = curStrobe > 0.04;
    };
    applyDualModeState();

    root.userData.toolApi = {
      setActiveTcp(mode) {
        curMode = mode === 'tcp_cam' ? 'tcp_cam' : 'tcp_grip';
        applyDualModeState();
      },
      getActiveTcp() {
        return curMode;
      },
      setGripOpenPct(pct) {
        curOpenPct = Math.max(0, Math.min(100, Number(pct) || 0));
        applyDualModeState();
      },
      setCameraStrobe(level) {
        curStrobe = Math.max(0, Math.min(1, Number(level) || 0));
        applyDualModeState();
      },
      setFoamVacuumPct() {},
      getHoldAnchor() {
        return holdAnchor;
      },
      getCamLensAnchor() {
        return camLensAnchor;
      },
      camLateralOffsetM: camOffM,
    };

    tcpLocal.set(0, 0, tipZ);
    workPointLocal = new THREE.Vector3(0, 0, tipZ);
    engagementMode = 'contact_grip';
    recommendedStandoffMm = 0;

    updateVfx = (_dt, jogActive, elapsed) => {
      if (!jogActive) return;
      if (curMode === 'tcp_cam') {
        camFovGroup.visible = true;
        fovConeMat.opacity = 0.18 + 0.14 * Math.abs(Math.sin(elapsed * 8));
      } else {
        curOpenPct = 55 + 35 * Math.sin(elapsed * 3.0);
        applyDualModeState();
      }
    };
  } else if (toolId === 'custom_pack_foam_vacuum_dual_tcp') {
    const extM = Math.max(0.06, Math.min(0.18, Number(p.extensionMm ?? 120) / 1000));
    const cupSpreadM = Math.max(0.04, Math.min(0.12, Number(p.cupSpreadMm ?? 72) / 1000));
    const cupDiamM = Math.max(0.018, Math.min(0.05, Number(p.cupDiamMm ?? 34) / 1000));
    const foamSpanX = Math.max(0.14, Math.min(0.28, Number(p.foamSpanXMm ?? 180) / 1000));
    const foamSpanY = Math.max(0.09, Math.min(0.20, Number(p.foamSpanYMm ?? 120) / 1000));

    const carbonMat = makeMat(0x1e293b, 0.38, 0.45);
    const softBluePad = makeMat(0x38bdf8, 0.14, 0.42);
    const tealFoamCup = makeMat(0x2dd4bf, 0.14, 0.42);
    const tcpZ = -(0.175 + extM); // -0.295 m at default 120 mm extension
    const stemTopZ = -0.035;
    const stemBotZ = -(0.115 + extM); // -0.235 m
    const barZ = -(0.120 + extM); // -0.240 m

    // Compact flange adapter & slim central carbon extension stem
    addCylZ(bodyGroup, 0.034, 0.028, 0.019, 0, 0, -0.0255, darkMetal, 24);
    addCylZ(bodyGroup, 0.014, 0.014, stemTopZ - stemBotZ, 0, 0, (stemTopZ + stemBotZ) * 0.5, carbonMat, 20);

    // Narrow dual-cavity optical suction crossbar + 2 blue silicone bellows cups (tips at tcpZ)
    addBox(bodyGroup, 0.024, cupSpreadM + 0.028, 0.016, 0, 0, barZ, aluMat);
    const mainVacRingMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.72,
      side: THREE.DoubleSide,
    });
    const mainVacRings = [];
    for (const sy of [-1, 1]) {
      const cy = sy * (cupSpreadM * 0.5);
      addCylZ(bodyGroup, 0.007, 0.007, 0.012, 0, cy, barZ - 0.014, slateMat, 14);
      addCylZ(bodyGroup, cupDiamM * 0.28, cupDiamM * 0.42, 0.016, 0, cy, barZ - 0.028, softBluePad, 20);
      addCylZ(bodyGroup, cupDiamM * 0.30, cupDiamM * 0.50, 0.019, 0, cy, barZ - 0.0455, softBluePad, 22);
      const mRing = markToolVisualOnly(new THREE.Mesh(new THREE.RingGeometry(cupDiamM * 0.24, cupDiamM * 0.54, 20), mainVacRingMat));
      mRing.position.set(0, cy, tcpZ - 0.002);
      mRing.visible = false;
      bodyGroup.add(mRing);
      mainVacRings.push(mRing);
    }

    // Retractable 4-Cup EPE Pearl-Cotton Suction Frame (marked visual-only to prevent transient rim snag)
    const foamFrameGroup = new THREE.Group();
    foamFrameGroup.name = 'foam_suction_frame';
    const hx = foamSpanX * 0.5;
    const hy = foamSpanY * 0.5;
    const armLen = Math.hypot(hx, hy) * 2;
    const armAngle = Math.atan2(hy, hx);
    for (const ang of [armAngle, -armAngle]) {
      const arm = new THREE.Mesh(new THREE.BoxGeometry(armLen, 0.014, 0.010), carbonMat);
      arm.rotation.z = ang;
      foamFrameGroup.add(arm);
    }
    addCylZ(foamFrameGroup, 0.022, 0.022, 0.012, 0, 0, 0, aluMat, 16);

    const foamRingMat = new THREE.MeshBasicMaterial({
      color: 0x2dd4bf,
      transparent: true,
      opacity: 0.78,
      side: THREE.DoubleSide,
    });
    const foamVacRings = [];
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        const cx = sx * hx;
        const cy = sy * hy;
        addCylZ(foamFrameGroup, 0.006, 0.006, 0.018, cx, cy, -0.014, aluMat, 12);
        addCylZ(foamFrameGroup, 0.009, 0.017, 0.027, cx, cy, -0.0365, tealFoamCup, 16);
        const fRing = new THREE.Mesh(new THREE.RingGeometry(0.013, 0.023, 20), foamRingMat);
        fRing.position.set(cx, cy, -0.052);
        fRing.visible = false;
        foamFrameGroup.add(fRing);
        foamVacRings.push(fRing);
      }
    }
    bodyGroup.add(markToolVisualOnly(foamFrameGroup));

    const holdAnchor = new THREE.Group();
    holdAnchor.name = 'tool_dynamic_hold_anchor';
    holdAnchor.position.set(0, 0, tcpZ);
    bodyGroup.add(holdAnchor);

    let curActiveTcp = String(p.activeTcp || 'tcp_grip') === 'tcp_foam' ? 'tcp_foam' : 'tcp_grip';
    let curOpenPct = 100;
    let curVacPct = 0;

    const applyPackFoamState = () => {
      const foamMode = curActiveTcp === 'tcp_foam';
      foamFrameGroup.position.z = foamMode ? -(0.125 + extM) : -0.026;
      const showMainVac = !foamMode && curOpenPct < 50;
      for (const r of mainVacRings) r.visible = showMainVac;
      const showFoamVac = curVacPct > 20;
      for (const r of foamVacRings) r.visible = showFoamVac;
    };
    applyPackFoamState();

    root.userData.toolApi = {
      setActiveTcp(mode) {
        curActiveTcp = mode === 'tcp_foam' ? 'tcp_foam' : 'tcp_grip';
        applyPackFoamState();
      },
      getActiveTcp() {
        return curActiveTcp;
      },
      setGripOpenPct(pct) {
        curOpenPct = Math.max(0, Math.min(100, Number(pct) || 0));
        applyPackFoamState();
      },
      setFoamVacuumPct(pct) {
        curVacPct = Math.max(0, Math.min(100, Number(pct) || 0));
        applyPackFoamState();
      },
      getHoldAnchor() {
        return holdAnchor;
      },
    };

    tcpLocal.set(0, 0, tcpZ);
    workPointLocal = new THREE.Vector3(0, 0, tcpZ);
    engagementMode = 'contact_grip';
    recommendedStandoffMm = 0;

    updateVfx = (_dt, jogActive, elapsed) => {
      const pulse = 0.86 + 0.22 * Math.sin(elapsed * 12);
      for (const r of mainVacRings) {
        if (r.visible) r.scale.setScalar(pulse);
      }
      for (const r of foamVacRings) {
        if (r.visible) r.scale.setScalar(pulse);
      }
      if (jogActive && curVacPct === 0) {
        for (const r of mainVacRings) {
          r.visible = curActiveTcp === 'tcp_grip';
          if (r.visible) r.scale.setScalar(pulse);
        }
      }
    };
  } else if (toolId === 'custom_r1_compat_vac_cam_dual_tcp') {
    // R1 Dual-Product Compatible Flexible Bellows Vacuum Cup + High-Visibility Front Vision Inspection Camera
    // TCP-1 (tcp_grip): Compliant multi-fold soft silicone bellows cup (0-scratch compatible across transparent/opaque P1 & P2)
    // TCP-2 (tcp_cam): Dedicated front-surface industrial area camera + coaxial/ring LED dome for scratch/particle/bubble inspection
    const cupDiamM = Math.max(0.022, Math.min(0.058, Number(p.cupDiamMm ?? 36) / 1000));
    const bellowsLenM = Math.max(0.050, Math.min(0.115, Number(p.bellowsLenMm ?? 78) / 1000));
    const camOffM = Math.max(0.060, Math.min(0.105, Number(p.camOffsetMm ?? 78) / 1000));
    const softBlueSilicone = makeMat(0x38bdf8, 0.12, 0.42);
    const camBlueHousing = makeMat(0x0284c7, 0.42, 0.28);
    const carbonMat = makeMat(0x1e293b, 0.36, 0.46);
    const tipZ = -(0.098 + bellowsLenM); // -0.176 m at default 78 mm bellows

    // Compact anodized ISO flange + dual-branch manifold + vacuum ejector block
    addCylZ(bodyGroup, 0.036, 0.032, 0.024, 0, 0, -0.024, darkMetal, 24);
    addBox(bodyGroup, 0.056, 0.064, 0.034, 0, 0, -0.053, slateMat);
    // Side pneumatic vacuum generator cartridge + pressure gauge
    addBox(bodyGroup, 0.022, 0.036, 0.044, -0.036, 0, -0.056, carbonMat);
    const gauge = addCylZ(bodyGroup, 0.010, 0.010, 0.008, -0.050, 0, -0.056, aluMat, 16);
    gauge.rotation.y = Math.PI / 2;

    // TCP-1 Branch: Spring-compensated stem + 3-fold flexible soft silicone bellows suction cup
    const stemLen = Math.max(0.022, bellowsLenM - 0.036);
    addCylZ(bodyGroup, 0.011, 0.011, stemLen, 0, 0, -0.070 - stemLen * 0.5, aluMat, 18);
    addCylZ(bodyGroup, 0.014, 0.014, 0.016, 0, 0, -0.070 - stemLen, goldMat, 16);
    const bellowsGroup = new THREE.Group();
    bellowsGroup.name = 'r1_flexible_bellows_cup';
    const cupTopZ = -0.070 - stemLen - 0.008;
    // 3 soft compliant bellows folds + wide optical-safe lip
    addCylZ(bellowsGroup, cupDiamM * 0.26, cupDiamM * 0.40, 0.012, 0, 0, cupTopZ - 0.006, softBlueSilicone, 22);
    addCylZ(bellowsGroup, cupDiamM * 0.38, cupDiamM * 0.26, 0.010, 0, 0, cupTopZ - 0.017, softBlueSilicone, 22);
    addCylZ(bellowsGroup, cupDiamM * 0.28, cupDiamM * 0.44, 0.011, 0, 0, cupTopZ - 0.027, softBlueSilicone, 22);
    addCylZ(bellowsGroup, cupDiamM * 0.42, cupDiamM * 0.52, 0.012, 0, 0, tipZ + 0.006, softBlueSilicone, 24);
    bodyGroup.add(bellowsGroup);

    const vacRingMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.78,
      side: THREE.DoubleSide,
    });
    const vacRing = markToolVisualOnly(new THREE.Mesh(new THREE.RingGeometry(cupDiamM * 0.25, cupDiamM * 0.58, 24), vacRingMat));
    vacRing.position.set(0, 0, tipZ - 0.002);
    vacRing.visible = false;
    bodyGroup.add(vacRing);

    const gripLedMat = new THREE.MeshStandardMaterial({
      color: 0x10b981,
      emissive: 0x10b981,
      emissiveIntensity: 1.4,
      roughness: 0.25,
    });
    const gripLed = markToolVisualOnly(new THREE.Mesh(new THREE.BoxGeometry(0.026, 0.008, 0.006), gripLedMat));
    gripLed.position.set(-0.024, 0, -0.044);
    bodyGroup.add(gripLed);

    const holdAnchor = new THREE.Group();
    holdAnchor.name = 'tool_dynamic_hold_anchor';
    holdAnchor.position.set(0, 0, tipZ);
    bodyGroup.add(holdAnchor);

    // TCP-2 Branch: High-Visibility Front Surface Vision Camera (Scratch / Particle / Bubble Inspection)
    // Rigid machined cantilever bracket + industrial blue area-scan camera + C-mount lens + dual-mode coaxial/ring LED illuminator
    addBox(bodyGroup, camOffM + 0.028, 0.044, 0.018, camOffM * 0.5, 0, -0.042, aluMat);
    addBox(bodyGroup, 0.052, 0.048, 0.056, camOffM, 0, -0.078, camBlueHousing);
    addBox(bodyGroup, 0.056, 0.052, 0.010, camOffM, 0, -0.052, darkMetal);
    addCylZ(bodyGroup, 0.017, 0.015, 0.024, camOffM, 0, -0.116, slateMat, 22);
    // Low-angle + coaxial dual-mode LED dome ring (compatible with both transparent & opaque surfaces)
    addCylZ(bodyGroup, 0.028, 0.032, 0.014, camOffM, 0, -0.130, darkMetal, 24);
    const camRingMat = new THREE.MeshBasicMaterial({
      color: 0x22d3ee,
      transparent: true,
      opacity: 0.45,
      side: THREE.DoubleSide,
    });
    const camRing = markToolVisualOnly(new THREE.Mesh(new THREE.RingGeometry(0.016, 0.029, 28), camRingMat));
    camRing.position.set(camOffM, 0, -0.138);
    bodyGroup.add(camRing);

    const camLedMat = new THREE.MeshStandardMaterial({
      color: 0x06b6d4,
      emissive: 0x06b6d4,
      emissiveIntensity: 0.7,
      roughness: 0.22,
    });
    const camLed = markToolVisualOnly(new THREE.Mesh(new THREE.CylinderGeometry(0.005, 0.005, 0.008, 12), camLedMat));
    camLed.rotation.x = Math.PI / 2;
    camLed.position.set(camOffM + 0.020, 0.018, -0.062);
    bodyGroup.add(camLed);

    const camLensAnchor = new THREE.Group();
    camLensAnchor.name = 'tool_cam_lens_anchor';
    camLensAnchor.position.set(camOffM, 0, -0.136);
    markToolVisualOnly(camLensAnchor);
    bodyGroup.add(camLensAnchor);

    const focalZ = tipZ - 0.185;
    const coneLen = Math.max(0.08, -0.136 - focalZ);
    const camFovGroup = new THREE.Group();
    camFovGroup.name = 'tool_cam_fov_vfx';
    const fovConeMat = new THREE.MeshBasicMaterial({
      color: 0x22d3ee,
      transparent: true,
      opacity: 0.22,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const fovConeMesh = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.095, coneLen, 4, 1, true), fovConeMat);
    fovConeMesh.rotation.x = Math.PI / 2;
    fovConeMesh.rotation.z = Math.PI / 4;
    fovConeMesh.position.set(camOffM, 0, -0.136 - coneLen * 0.5);
    camFovGroup.add(fovConeMesh);

    const crossMat = new THREE.LineBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.9 });
    camFovGroup.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(camOffM - 0.048, 0, focalZ),
      new THREE.Vector3(camOffM + 0.048, 0, focalZ),
    ]), crossMat));
    camFovGroup.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(camOffM, -0.048, focalZ),
      new THREE.Vector3(camOffM, 0.048, focalZ),
    ]), crossMat));
    camFovGroup.add(makeWireRect(0.115, 0.115, 0x22d3ee, focalZ, camOffM, 0));
    camFovGroup.visible = false;
    bodyGroup.add(markToolVisualOnly(camFovGroup));

    let curMode = String(p.activeMode || p.activeTcp || 'tcp_grip') === 'tcp_cam' ? 'tcp_cam' : 'tcp_grip';
    let curOpenPct = Math.max(0, Math.min(100, Number(p.openPct ?? 78)));
    let curStrobe = 0;

    const applyCompatR1State = () => {
      const camActive = curMode === 'tcp_cam';
      const sucking = !camActive && curOpenPct < 50;
      bellowsGroup.scale.z = sucking ? 0.94 : 1.0;
      vacRing.visible = sucking;
      gripLedMat.emissiveIntensity = sucking ? 2.2 : (camActive ? 0.25 : 1.2);
      camLedMat.emissiveIntensity = camActive ? 2.2 : 0.45;
      camRingMat.opacity = Math.max(camActive ? 0.72 : 0.25, 0.28 + curStrobe * 0.72);
      fovConeMat.opacity = 0.16 + curStrobe * 0.30;
      crossMat.opacity = 0.45 + curStrobe * 0.55;
      camFovGroup.visible = curStrobe > 0.04;
    };
    applyCompatR1State();

    root.userData.toolApi = {
      setActiveTcp(mode) {
        curMode = mode === 'tcp_cam' ? 'tcp_cam' : 'tcp_grip';
        applyCompatR1State();
      },
      getActiveTcp() {
        return curMode;
      },
      setGripOpenPct(pct) {
        curOpenPct = Math.max(0, Math.min(100, Number(pct) || 0));
        applyCompatR1State();
      },
      setCameraStrobe(level) {
        curStrobe = Math.max(0, Math.min(1, Number(level) || 0));
        applyCompatR1State();
      },
      setFoamVacuumPct() {},
      getHoldAnchor() {
        return holdAnchor;
      },
      getCamLensAnchor() {
        return camLensAnchor;
      },
      camLateralOffsetM: camOffM,
    };

    tcpLocal.set(0, 0, tipZ);
    workPointLocal = new THREE.Vector3(0, 0, tipZ);
    engagementMode = 'contact_grip';
    recommendedStandoffMm = 0;

    updateVfx = (_dt, jogActive, elapsed) => {
      const pulse = 0.88 + 0.18 * Math.sin(elapsed * 12);
      if (vacRing.visible) vacRing.scale.setScalar(pulse);
      if (!jogActive) return;
      if (curMode === 'tcp_cam') {
        camFovGroup.visible = true;
        fovConeMat.opacity = 0.22 + 0.14 * Math.abs(Math.sin(elapsed * 8));
      } else {
        vacRing.visible = true;
        vacRing.scale.setScalar(pulse);
      }
    };
  } else if (toolId === 'custom_r2_compat_dual_vac_foam_tcp') {
    // R2 Dual-Product Compatible Adaptive-Spread Flexible Dual Bellows Suction + Retractable 4-Cup EPE Foam Frame
    // Automatically adapts cup spacing (e.g. 72 mm <-> 88 mm) on a slim linear guide to pick P1 or P2 cut cavities!
    const extM = Math.max(0.06, Math.min(0.18, Number(p.extensionMm ?? 120) / 1000));
    const initSpreadM = Math.max(0.060, Math.min(0.110, Number(p.cupSpreadMm ?? 72) / 1000));
    const cupDiamM = Math.max(0.020, Math.min(0.050, Number(p.cupDiamMm ?? 34) / 1000));
    const foamSpanX = Math.max(0.14, Math.min(0.28, Number(p.foamSpanXMm ?? 180) / 1000));
    const foamSpanY = Math.max(0.09, Math.min(0.20, Number(p.foamSpanYMm ?? 120) / 1000));

    const carbonMat = makeMat(0x1e293b, 0.38, 0.45);
    const softBluePad = makeMat(0x38bdf8, 0.14, 0.42);
    const tealFoamCup = makeMat(0x2dd4bf, 0.14, 0.42);
    const tcpZ = -(0.175 + extM); // -0.295 m at default 120 mm extension
    const stemTopZ = -0.035;
    const stemBotZ = -(0.115 + extM);
    const barZ = -(0.120 + extM);

    // Compact flange adapter + slim central carbon extension stem
    addCylZ(bodyGroup, 0.034, 0.028, 0.019, 0, 0, -0.0255, darkMetal, 24);
    addCylZ(bodyGroup, 0.014, 0.014, stemTopZ - stemBotZ, 0, 0, (stemTopZ + stemBotZ) * 0.5, carbonMat, 20);

    // Adaptive-spread linear guide rail (accommodates up to 104 mm dual-product cavity pitch)
    addBox(bodyGroup, 0.026, 0.116, 0.018, 0, 0, barZ, aluMat);
    addBox(bodyGroup, 0.012, 0.106, 0.006, 0, 0, barZ - 0.010, darkMetal);

    const mainVacRingMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.76,
      side: THREE.DoubleSide,
    });
    const cupCarriages = [];
    const mainVacRings = [];
    for (const sy of [-1, 1]) {
      const carriage = new THREE.Group();
      carriage.position.set(0, sy * (initSpreadM * 0.5), 0);
      addBox(carriage, 0.024, 0.020, 0.014, 0, 0, barZ - 0.008, goldMat);
      addCylZ(carriage, 0.007, 0.007, 0.012, 0, 0, barZ - 0.017, slateMat, 14);
      addCylZ(carriage, cupDiamM * 0.28, cupDiamM * 0.42, 0.016, 0, 0, barZ - 0.030, softBluePad, 20);
      addCylZ(carriage, cupDiamM * 0.30, cupDiamM * 0.50, 0.019, 0, 0, barZ - 0.0465, softBluePad, 22);
      const mRing = markToolVisualOnly(new THREE.Mesh(new THREE.RingGeometry(cupDiamM * 0.24, cupDiamM * 0.55, 20), mainVacRingMat));
      mRing.position.set(0, 0, tcpZ - 0.002);
      mRing.visible = false;
      carriage.add(mRing);
      bodyGroup.add(carriage);
      cupCarriages.push({ grp: carriage, sy });
      mainVacRings.push(mRing);
    }

    // Retractable 4-Cup EPE Pearl-Cotton Suction Frame (visual-only to prevent transient rim snag)
    const foamFrameGroup = new THREE.Group();
    foamFrameGroup.name = 'foam_suction_frame';
    const hx = foamSpanX * 0.5;
    const hy = foamSpanY * 0.5;
    const armLen = Math.hypot(hx, hy) * 2;
    const armAngle = Math.atan2(hy, hx);
    for (const ang of [armAngle, -armAngle]) {
      const arm = new THREE.Mesh(new THREE.BoxGeometry(armLen, 0.014, 0.010), carbonMat);
      arm.rotation.z = ang;
      foamFrameGroup.add(arm);
    }
    addCylZ(foamFrameGroup, 0.022, 0.022, 0.012, 0, 0, 0, aluMat, 16);

    const foamRingMat = new THREE.MeshBasicMaterial({
      color: 0x2dd4bf,
      transparent: true,
      opacity: 0.78,
      side: THREE.DoubleSide,
    });
    const foamVacRings = [];
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        const cx = sx * hx;
        const cy = sy * hy;
        addCylZ(foamFrameGroup, 0.006, 0.006, 0.018, cx, cy, -0.014, aluMat, 12);
        addCylZ(foamFrameGroup, 0.009, 0.017, 0.027, cx, cy, -0.0365, tealFoamCup, 16);
        const fRing = new THREE.Mesh(new THREE.RingGeometry(0.013, 0.023, 20), foamRingMat);
        fRing.position.set(cx, cy, -0.052);
        fRing.visible = false;
        foamFrameGroup.add(fRing);
        foamVacRings.push(fRing);
      }
    }
    bodyGroup.add(markToolVisualOnly(foamFrameGroup));

    const holdAnchor = new THREE.Group();
    holdAnchor.name = 'tool_dynamic_hold_anchor';
    holdAnchor.position.set(0, 0, tcpZ);
    bodyGroup.add(holdAnchor);

    let curActiveTcp = String(p.activeTcp || 'tcp_grip') === 'tcp_foam' ? 'tcp_foam' : 'tcp_grip';
    let curOpenPct = 100;
    let curVacPct = 0;
    let curSpreadM = initSpreadM;

    const applyCompatR2State = () => {
      const foamMode = curActiveTcp === 'tcp_foam';
      foamFrameGroup.position.z = foamMode ? -(0.125 + extM) : -0.026;
      for (const c of cupCarriages) {
        c.grp.position.y = c.sy * (curSpreadM * 0.5);
      }
      const showMainVac = !foamMode && curOpenPct < 50;
      for (const r of mainVacRings) r.visible = showMainVac;
      const showFoamVac = curVacPct > 20;
      for (const r of foamVacRings) r.visible = showFoamVac;
    };
    applyCompatR2State();

    root.userData.toolApi = {
      setActiveTcp(mode) {
        curActiveTcp = mode === 'tcp_foam' ? 'tcp_foam' : 'tcp_grip';
        applyCompatR2State();
      },
      getActiveTcp() {
        return curActiveTcp;
      },
      setGripOpenPct(pct) {
        curOpenPct = Math.max(0, Math.min(100, Number(pct) || 0));
        applyCompatR2State();
      },
      setFoamVacuumPct(pct) {
        curVacPct = Math.max(0, Math.min(100, Number(pct) || 0));
        applyCompatR2State();
      },
      setCupSpreadMm(mm) {
        const clamped = Math.max(56, Math.min(104, Number(mm) || 72));
        curSpreadM = clamped / 1000;
        applyCompatR2State();
      },
      getHoldAnchor() {
        return holdAnchor;
      },
    };

    tcpLocal.set(0, 0, tcpZ);
    workPointLocal = new THREE.Vector3(0, 0, tcpZ);
    engagementMode = 'contact_grip';
    recommendedStandoffMm = 0;

    updateVfx = (_dt, jogActive, elapsed) => {
      const pulse = 0.86 + 0.22 * Math.sin(elapsed * 12);
      for (const r of mainVacRings) {
        if (r.visible) r.scale.setScalar(pulse);
      }
      for (const r of foamVacRings) {
        if (r.visible) r.scale.setScalar(pulse);
      }
      if (jogActive && curVacPct === 0) {
        for (const r of mainVacRings) {
          r.visible = curActiveTcp === 'tcp_grip';
          if (r.visible) r.scale.setScalar(pulse);
        }
      }
    };
  } else {
    const activeTcp = String(p.activeTcp || 'tcp_cam');
    const wdM = Math.max(0.06, Number(p.wdMm ?? 140) / 1000);
    const glueDiamM = Math.max(0.0002, Math.min(0.01, Number(p.diameterMm ?? 1.8) / 1000));
    const showEnv = Number(p.showEnvelope ?? 1) >= 0.5;

    // Crossbar mounting manifold
    addBox(bodyGroup, 0.04, 0.16, 0.022, 0, 0, -0.026, aluMat);
    // Left: compact vision camera (Y = -0.06)
    addBox(bodyGroup, 0.048, 0.042, 0.062, 0, -0.06, -0.068, darkMetal);
    addCylZ(bodyGroup, 0.014, 0.012, 0.025, 0, -0.06, -0.108, blueAccent);
    // Right: precision dispenser (Y = +0.06)
    addCylZ(bodyGroup, 0.015, 0.013, 0.088, 0, 0.06, -0.078, slateMat);
    addCylZ(bodyGroup, 0.006, Math.max(0.001, glueDiamM * 0.7), 0.036, 0, 0.06, -0.138, goldMat);

    const camCone = markToolVisualOnly(makeWireRect(0.09, 0.07, 0x34d399, -0.12 - wdM));
    camCone.position.y = -0.06;
    camCone.visible = activeTcp === 'tcp_cam';
    bodyGroup.add(camCone);

    const glueDotMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.85 });
    const glueDot = markToolVisualOnly(new THREE.Mesh(new THREE.SphereGeometry(Math.max(0.0025, glueDiamM * 1.4), 12, 10), glueDotMat));
    glueDot.position.set(0, 0.06, -0.158);
    glueDot.visible = activeTcp === 'tcp_glue';
    bodyGroup.add(glueDot);

    if (showEnv) {
      const envMat = new THREE.MeshBasicMaterial({ color: 0xfacc15, wireframe: true, transparent: true, opacity: 0.3 });
      for (const [ex, ey, ez, er] of [[0, 0, -0.03, 0.055], [0, -0.06, -0.08, 0.048], [0, 0.06, -0.09, 0.046]]) {
        const sp = markToolVisualOnly(new THREE.Mesh(new THREE.SphereGeometry(er, 12, 10), envMat));
        sp.position.set(ex, ey, ez);
        bodyGroup.add(sp);
      }
    }

    // Physical hardware TCP sits at active sub-tool exit (lens exit -0.120 or glue tip -0.158)
    tcpLocal.set(0, activeTcp === 'tcp_cam' ? -0.06 : 0.06, activeTcp === 'tcp_cam' ? -0.120 : -0.158);
    workPointLocal = new THREE.Vector3(0, activeTcp === 'tcp_cam' ? -0.06 : 0.06, activeTcp === 'tcp_cam' ? -0.120 - wdM : -0.158);
    engagementMode = activeTcp === 'tcp_cam' ? 'non_contact_optical' : 'near_field_contour';
    recommendedStandoffMm = activeTcp === 'tcp_cam' ? Math.round(wdM * 1000 * 10) / 10 : 1.5;

    updateVfx = (_dt, jogActive, elapsed) => {
      if (!jogActive) {
        camCone.scale.setScalar(1.0);
        glueDot.scale.setScalar(1.0);
        return;
      }
      if (activeTcp === 'tcp_cam') {
        camCone.scale.setScalar(1 + 0.08 * Math.sin(elapsed * 16));
      } else {
        glueDot.scale.setScalar(0.8 + 0.5 * Math.abs(Math.sin(elapsed * 8)));
      }
    };
  }

  // TCP coordinate axes + crisp origin dot (pure visual overlay, never physical collision solid)
  const tcpMarker = new THREE.Group();
  tcpMarker.name = 'tool_tcp_marker_vfx';
  tcpMarker.position.copy(tcpLocal);
  tcpMarker.add(new THREE.AxesHelper(0.055));
  const tcpDot = new THREE.Mesh(
    new THREE.SphereGeometry(0.005, 12, 10),
    new THREE.MeshBasicMaterial({ color: 0xfacc15 })
  );
  tcpDot.name = 'tool_tcp_dot_vfx';
  tcpMarker.add(tcpDot);
  bodyGroup.add(markToolVisualOnly(tcpMarker));

  if (!root.userData.toolApi) {
    const fallbackHold = new THREE.Group();
    fallbackHold.name = 'tool_default_hold_anchor';
    fallbackHold.position.copy(tcpLocal);
    bodyGroup.add(fallbackHold);
    root.userData.toolApi = {
      setActiveTcp() {},
      setGripOpenPct() {},
      setFoamVacuumPct() {},
      getHoldAnchor() {
        return fallbackHold;
      },
    };
  }

  // Compute physical TCP & virtual work-point in root (flange) frame matching actual bodyGroup.rotation.y & Ry(-90°)
  const effectiveBodyRotY = bodyGroup.rotation.y;
  const toFlangeFrame = (vec) => {
    const v = vec.clone();
    v.applyAxisAngle(new THREE.Vector3(0, 1, 0), effectiveBodyRotY);
    if (alignToFlange && mountOrientation === 'axial_flange') {
      v.applyAxisAngle(new THREE.Vector3(0, 1, 0), -Math.PI / 2);
    }
    return [
      Math.round(v.x * 100000) / 100000,
      Math.round(v.y * 100000) / 100000,
      Math.round(v.z * 100000) / 100000,
    ];
  };
  const tcpInRootArr = toFlangeFrame(tcpLocal);
  const workPointInRootArr = workPointLocal ? toFlangeFrame(workPointLocal) : [...tcpInRootArr];

  return {
    group: root,
    tcpMarker,
    tcpLocalM: tcpInRootArr,
    workPointLocalM: workPointInRootArr,
    engagementMode,
    recommendedStandoffMm,
    mountOrientation,
    updateVfx,
  };
}

/**
 * Style presets for multi-form industrial constraint frames.
 */
export const CONSTRAINT_FRAME_PRESETS = {
  semi_open_cell: {
    sidePosX: 'closed_panel',
    sideNegX: 'closed_panel',
    sidePosY: 'light_curtain',
    sideNegY: 'closed_panel',
    topStyle: 'open',
  },
  ergo_semi_rack: {
    sidePosX: 'closed_panel',
    sideNegX: 'closed_panel',
    sidePosY: 'open',
    sideNegY: 'closed_panel',
    topStyle: 'open',
  },
  open_work_table_frame: {
    sidePosX: 'open',
    sideNegX: 'open',
    sidePosY: 'open',
    sideNegY: 'open',
    topStyle: 'open',
  },
  safety_fence: {
    sidePosX: 'mesh_fence',
    sideNegX: 'mesh_fence',
    sidePosY: 'light_curtain',
    sideNegY: 'mesh_fence',
    topStyle: 'open',
  },
  full_enclosure: {
    sidePosX: 'closed_panel',
    sideNegX: 'closed_panel',
    sidePosY: 'closed_panel',
    sideNegY: 'closed_panel',
    topStyle: 'closed',
  },
  light_curtain_open: {
    sidePosX: 'light_curtain',
    sideNegX: 'light_curtain',
    sidePosY: 'light_curtain',
    sideNegY: 'open',
    topStyle: 'open',
  },
  gantry_portal: {
    sidePosX: 'open',
    sideNegX: 'open',
    sidePosY: 'open',
    sideNegY: 'open',
    topStyle: 'gantry_beams',
  },
  pass_through_tunnel: {
    sidePosX: 'pass_through',
    sideNegX: 'pass_through',
    sidePosY: 'closed_panel',
    sideNegY: 'closed_panel',
    topStyle: 'closed',
  },
  open: {
    sidePosX: 'open',
    sideNegX: 'open',
    sidePosY: 'open',
    sideNegY: 'open',
    topStyle: 'open',
  },
  // Legacy aliases
  gantry: {
    sidePosX: 'open',
    sideNegX: 'open',
    sidePosY: 'open',
    sideNegY: 'open',
    topStyle: 'gantry_beams',
  },
  semi_closed: {
    sidePosX: 'closed_panel',
    sideNegX: 'closed_panel',
    sidePosY: 'open',
    sideNegY: 'closed_panel',
    topStyle: 'open',
  },
};

/**
 * Builds normalized C1-continuous conveyor path segments and dense pose samples.
 * Supports: straight, curved_arc, l_shape, u_shape, closed_loop, custom_path.
 */
export function buildConveyorPath(params = {}) {
  const p = params || {};
  const mode = String(p.layoutMode || 'straight');
  const len1 = Math.max(0, Number(p.lengthMm ?? 2400) / 1000);
  const len2 = Math.max(0.4, Number(p.straightLen2Mm ?? 1600) / 1000);
  const radius = Math.max(0.35, Number(p.radiusMm ?? 900) / 1000);
  const arcDeg = Math.max(15, Math.min(360, Number(p.arcDeg ?? 90)));
  const turnSign = String(p.turnDir || 'left') === 'right' ? -1 : 1;

  let segs = [];
  if (mode === 'straight') {
    segs = [{ type: 'straight', length: Math.max(0.6, len1) }];
  } else if (mode === 'curved_arc') {
    segs = [{ type: 'arc', radius, arcRad: arcDeg * DEG2RAD, turnSign }];
  } else if (mode === 'l_shape') {
    segs = [
      { type: 'straight', length: Math.max(0.4, len1) },
      { type: 'arc', radius, arcRad: Math.PI * 0.5, turnSign },
      { type: 'straight', length: len2 },
    ];
  } else if (mode === 'u_shape') {
    segs = [
      { type: 'straight', length: Math.max(0.4, len1) },
      { type: 'arc', radius, arcRad: Math.PI, turnSign },
      { type: 'straight', length: len2 },
    ];
  } else if (mode === 'closed_loop') {
    if (len1 >= 0.1) {
      segs = [
        { type: 'straight', length: len1 },
        { type: 'arc', radius, arcRad: Math.PI, turnSign },
        { type: 'straight', length: len1 },
        { type: 'arc', radius, arcRad: Math.PI, turnSign },
      ];
    } else {
      segs = [{ type: 'arc', radius, arcRad: Math.PI * 2, turnSign }];
    }
  } else if (mode === 'custom_path') {
    const rawSegs = Array.isArray(p.segments) && p.segments.length ? p.segments : [
      { type: 'straight', lengthMm: 1600 },
      { type: 'arc', radiusMm: 850, arcDeg: 90, turnDir: 'left' },
      { type: 'straight', lengthMm: 1400 },
    ];
    segs = rawSegs.map((s) => {
      if (s.type === 'arc') {
        return {
          type: 'arc',
          radius: Math.max(0.35, Number(s.radiusMm ?? 850) / 1000),
          arcRad: Math.max(10, Math.min(360, Number(s.arcDeg ?? 90))) * DEG2RAD,
          turnSign: String(s.turnDir || 'left') === 'right' ? -1 : 1,
        };
      }
      return { type: 'straight', length: Math.max(0.25, Number(s.lengthMm ?? 1200) / 1000) };
    });
  } else {
    segs = [{ type: 'straight', length: Math.max(0.6, len1) }];
  }

  // Walk segments from (0, 0, heading=0)
  const rawPts = [];
  let x = 0;
  let y = 0;
  let heading = 0;
  let totalLength = 0;

  rawPts.push({ x, y, heading, s: 0 });
  for (const seg of segs) {
    if (seg.type === 'straight') {
      const steps = Math.max(2, Math.ceil(seg.length / 0.25));
      for (let i = 1; i <= steps; i++) {
        const ds = seg.length / steps;
        x += Math.cos(heading) * ds;
        y += Math.sin(heading) * ds;
        totalLength += ds;
        rawPts.push({ x, y, heading, s: totalLength });
      }
    } else {
      const arcLen = seg.radius * seg.arcRad;
      const steps = Math.max(6, Math.ceil((seg.arcRad * 180) / Math.PI / 7.5));
      const cx = x - seg.turnSign * seg.radius * Math.sin(heading);
      const cy = y + seg.turnSign * seg.radius * Math.cos(heading);
      const startAngle = Math.atan2(y - cy, x - cx);
      for (let i = 1; i <= steps; i++) {
        const frac = i / steps;
        const a = startAngle + seg.turnSign * seg.arcRad * frac;
        x = cx + Math.cos(a) * seg.radius;
        y = cy + Math.sin(a) * seg.radius;
        heading = heading + seg.turnSign * (seg.arcRad / steps);
        totalLength += arcLen / steps;
        rawPts.push({ x, y, heading, s: totalLength });
      }
    }
  }

  // Center the path around its XY bounding box midpoint so entity origin is always intuitive
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const pt of rawPts) {
    if (pt.x < minX) minX = pt.x;
    if (pt.x > maxX) maxX = pt.x;
    if (pt.y < minY) minY = pt.y;
    if (pt.y > maxY) maxY = pt.y;
  }
  const cx = (minX + maxX) * 0.5;
  const cy = (minY + maxY) * 0.5;
  const points = rawPts.map((pt) => ({
    x: pt.x - cx,
    y: pt.y - cy,
    heading: pt.heading,
    s: pt.s,
  }));

  return {
    mode,
    isClosed: mode === 'closed_loop',
    totalLength: Math.max(0.01, totalLength),
    points,
    bounds: {
      minX: minX - cx,
      maxX: maxX - cx,
      minY: minY - cy,
      maxY: maxY - cy,
    },
  };
}

export function sampleConveyorPath(pathInfo, progress01 = 0.5) {
  const pts = pathInfo?.points || [];
  if (!pts.length) return { x: 0, y: 0, heading: 0 };
  const clamped = Math.max(0, Math.min(1, Number(progress01) || 0));
  const targetS = clamped * pathInfo.totalLength;
  for (let i = 1; i < pts.length; i++) {
    if (pts[i].s >= targetS || i === pts.length - 1) {
      const a = pts[i - 1];
      const b = pts[i];
      const span = Math.max(1e-6, b.s - a.s);
      const t = Math.max(0, Math.min(1, (targetS - a.s) / span));
      return {
        x: a.x + (b.x - a.x) * t,
        y: a.y + (b.y - a.y) * t,
        heading: a.heading + (b.heading - a.heading) * t,
      };
    }
  }
  const last = pts[pts.length - 1];
  return { x: last.x, y: last.y, heading: last.heading };
}

function addFloorPitVisual(root, radiusOrW, depthOrD, isCircle, darkSteel, safetyYellow) {
  const pitDepth = 0.24;
  const pitMat = new THREE.MeshStandardMaterial({
    color: 0x0f172a,
    transparent: true,
    opacity: 0.42,
    roughness: 0.65,
    metalness: 0.2,
    depthWrite: false,
  });
  if (isCircle) {
    const r = radiusOrW;
    // Translucent recessed pit cylinder below Z=0 (pure visual floor-recess representation)
    const pit = markToolVisualOnly(addCylZ(root, r + 0.04, r + 0.04, pitDepth, 0, 0, -pitDepth * 0.5 - 0.005, pitMat, 40));
    pit.castShadow = false;
    // Flush floor steel collar + yellow safety ring
    const ring = markToolVisualOnly(new THREE.Mesh(
      new THREE.RingGeometry(r + 0.008, r + 0.055, 48),
      new THREE.MeshBasicMaterial({ color: 0xeab308, transparent: true, opacity: 0.72, side: THREE.DoubleSide })
    ));
    ring.position.z = 0.003;
    root.add(ring);
    const outerCollar = markToolVisualOnly(new THREE.Mesh(
      new THREE.RingGeometry(r + 0.055, r + 0.09, 48),
      darkSteel
    ));
    outerCollar.position.z = 0.002;
    root.add(outerCollar);
  } else {
    const w = radiusOrW;
    const d = depthOrD;
    const pit = markToolVisualOnly(addBox(root, w + 0.08, d + 0.08, pitDepth, 0, 0, -pitDepth * 0.5 - 0.005, pitMat, false));
    pit.castShadow = false;
    const borderT = 0.04;
    addBox(root, w + borderT * 2, borderT, 0.006, 0, -d * 0.5 - borderT * 0.5, 0.003, safetyYellow, false);
    addBox(root, w + borderT * 2, borderT, 0.006, 0, d * 0.5 + borderT * 0.5, 0.003, safetyYellow, false);
    addBox(root, borderT, d, 0.006, -w * 0.5 - borderT * 0.5, 0, 0.003, safetyYellow, false);
    addBox(root, borderT, d, 0.006, w * 0.5 + borderT * 0.5, 0, 0.003, safetyYellow, false);
  }
}

/**
 * Builds any of the 6 discrete manufacturing environment categories in Z-up engineering meters.
 * External axes and tables expose `.mountAnchor` (THREE.Group) for zero-drift child mounting!
 */
export function buildEnvironmentElement(templateId, params = {}) {
  const root = new THREE.Group();
  root.name = `env_${templateId}`;
  const p = { ...params };
  let mountAnchor = null;
  let meta = { templateId, boundsM: null };

  // Unified bright anodized silver for aluminum extrusion profiles
  const aluMat = makeMat(0xd4dce6, 0.78, 0.28);
  const silverGrayMat = makeMat(0x94a3b8, 0.62, 0.36);
  const darkSteel = makeMat(0x283242, 0.7, 0.42);
  const midSteel = makeMat(0x475569, 0.65, 0.38);
  const safetyYellow = makeMat(0xeab308, 0.35, 0.42);
  const hazardBlack = makeMat(0x181c24, 0.4, 0.55);
  const bluePanel = makeMat(0x2563eb, 0.35, 0.48);
  const palletWood = makeMat(0x9c7a4c, 0.08, 0.85);

  const resolveSolidColorMat = (colorKey, fallbackMat = darkSteel) => {
    const map = {
      yellow: makeMat(0xeab308, 0.38, 0.38),
      silver: makeMat(0xd4dce6, 0.78, 0.26),
      silver_gray: makeMat(0x9aa7b8, 0.58, 0.36),
      blue: makeMat(0x2563eb, 0.42, 0.38),
      green: makeMat(0x15803d, 0.24, 0.48),
      dark_red: makeMat(0x881337, 0.28, 0.46),
      white: makeMat(0xf1f5f9, 0.16, 0.42),
      black: makeMat(0x1e293b, 0.22, 0.56),
      dark_gray: makeMat(0x334155, 0.58, 0.42),
    };
    return map[String(colorKey || '')] || fallbackMat;
  };

  // ==================== ① CONSTRAINT FRAME (Multi-Form + Ergo Semi-Rack + Open Table + Rounded Corners + 6-Color Shroud) ====================
  if (templateId === 'env_constraint_frame') {
    const L = Math.max(0.2, Number(p.lengthMm ?? 2400) / 1000);
    const W = Math.max(0.2, Number(p.widthMm ?? 1800) / 1000);
    const H = Math.max(0.2, Number(p.heightMm ?? 2200) / 1000);
    const prof = Math.max(0.025, Math.min(0.12, Number(p.profileMm ?? 50) / 1000));
    const zBase = Math.max(0, Number(p.groundClearanceMm ?? 0) / 1000);
    const postCount = Number(p.postCount ?? 4);
    const style = String(p.style || 'semi_open_cell');
    const showSafeWall = Number(p.showSafeWall ?? 1) >= 0.5;
    const preset = CONSTRAINT_FRAME_PRESETS[style] || CONSTRAINT_FRAME_PRESETS.open;

    const sideModes = {
      posX: String(p.sidePosX || preset.sidePosX),
      negX: String(p.sideNegX || preset.sideNegX),
      posY: String(p.sidePosY || preset.sidePosY),
      negY: String(p.sideNegY || preset.sideNegY),
    };
    const topStyle = String(p.topStyle || preset.topStyle);
    const openW = Math.max(0.25, Number(p.openingWidthMm ?? 900) / 1000);
    const openBot = Math.max(0, Number(p.openingBottomMm ?? 0) / 1000);
    const openTop = Math.max(openBot + 0.25, Math.min(H - prof, Number(p.openingTopMm ?? 1400) / 1000));
    const fallbackOffsetM = Number(p.openingOffsetMm ?? 0) / 1000;
    const openingOffsetsM = {
      negX: Number(p.openingOffsetNegXMm ?? p.openingOffsetMm ?? 0) / 1000,
      posX: Number(p.openingOffsetPosXMm ?? p.openingOffsetMm ?? 0) / 1000,
      posY: Number(p.openingOffsetPosYMm ?? p.openingOffsetMm ?? 0) / 1000,
      negY: Number(p.openingOffsetNegYMm ?? p.openingOffsetMm ?? 0) / 1000,
    };
    const resolveOpeningSpan = (axis, sign, innerSpan) => {
      const cutW = Math.min(Math.max(0.22, innerSpan - 0.12), openW);
      const key = axis === 'x' ? (sign > 0 ? 'posX' : 'negX') : (sign > 0 ? 'posY' : 'negY');
      const rawOff = Number.isFinite(openingOffsetsM[key]) ? openingOffsetsM[key] : fallbackOffsetM;
      const maxOff = Math.max(0, (innerSpan - cutW) * 0.5 - 0.02);
      const uCenter = Math.max(-maxOff, Math.min(maxOff, rawOff));
      return {
        cutW,
        uCenter,
        cutLo: uCenter - cutW * 0.5,
        cutHi: uCenter + cutW * 0.5,
      };
    };

    // Rounded corner config for top & side brackets
    const cornerStyle = String(p.cornerStyle || 'rounded');
    const rawCornerR = cornerStyle === 'rounded' ? Number(p.cornerRadiusMm ?? 90) / 1000 : 0;
    const cornerR = rawCornerR > 0.005
      ? Math.max(prof * 0.7, Math.min(rawCornerR, L * 0.22, W * 0.22, H * 0.28))
      : 0;

    // Project-configurable outer guard/shroud panel color (while extruded frame stays unified silver!)
    const panelColorKey = String(p.panelColor || 'transparent');
    const panelPresets = {
      transparent: { color: 0x38bdf8, transparent: true, opacity: 0.16, roughness: 0.18, metalness: 0.08, kickHex: 0x334155, kickOp: 1.0 },
      translucent: { color: 0xe2e8f0, transparent: true, opacity: 0.48, roughness: 0.58, metalness: 0.04, kickHex: 0xcbd5e1, kickOp: 0.85 },
      green:       { color: 0x16a34a, transparent: true, opacity: 0.74, roughness: 0.34, metalness: 0.12, kickHex: 0x15803d, kickOp: 1.0 },
      blue:        { color: 0x2563eb, transparent: true, opacity: 0.74, roughness: 0.34, metalness: 0.15, kickHex: 0x1d4ed8, kickOp: 1.0 },
      yellow:      { color: 0xeab308, transparent: true, opacity: 0.78, roughness: 0.36, metalness: 0.12, kickHex: 0xca8a04, kickOp: 1.0 },
      white:       { color: 0xf8fafc, transparent: true, opacity: 0.86, roughness: 0.38, metalness: 0.08, kickHex: 0xe2e8f0, kickOp: 1.0 },
    };
    const pCfg = panelPresets[panelColorKey] || panelPresets.transparent;
    const panelMat = new THREE.MeshStandardMaterial({
      color: pCfg.color,
      transparent: pCfg.transparent,
      opacity: pCfg.opacity,
      roughness: pCfg.roughness,
      metalness: pCfg.metalness,
      side: THREE.DoubleSide,
      depthWrite: pCfg.opacity >= 0.82,
    });
    const kickMat = new THREE.MeshStandardMaterial({
      color: pCfg.kickHex,
      transparent: pCfg.kickOp < 0.99,
      opacity: pCfg.kickOp,
      roughness: 0.42,
      metalness: 0.25,
    });

    const hx = L * 0.5;
    const hy = W * 0.5;
    const zTop = zBase + H;
    const px = Math.max(0, hx - prof * 0.5);
    const py = Math.max(0, hy - prof * 0.5);

    // Unified silver aluminum extrusion frame (never painted yellow/dark)
    const postMat = aluMat;
    const addBeam = (sx, sy, sz, x, y, z, mat = aluMat) => {
      const m = addBox(root, sx, sy, sz, x, y, z, mat);
      m.userData.isFrameBeam = true;
      return m;
    };

    // Helper: smooth quarter-arc rounded corner elbow tube connecting two orthogonal profile axes
    const addRoundedElbow = (center, uDir, vDir, rad) => {
      if (rad <= 0.005) return;
      const pts = [];
      const steps = 10;
      for (let i = 0; i <= steps; i++) {
        const a = (i / steps) * (Math.PI * 0.5);
        const pt = center.clone()
          .addScaledVector(uDir, Math.cos(a) * rad)
          .addScaledVector(vDir, Math.sin(a) * rad);
        pts.push(pt);
      }
      const curve = new THREE.CatmullRomCurve3(pts);
      const tube = new THREE.Mesh(new THREE.TubeGeometry(curve, 12, prof * 0.5, 10, false), aluMat);
      tube.castShadow = true;
      tube.receiveShadow = true;
      root.add(tube);
    };

    const isErgoSemiRack = style === 'ergo_semi_rack';
    const isOpenWorkTable = style === 'open_work_table_frame';
    const hasTopFrame = style !== 'light_curtain_open' && !isOpenWorkTable;

    // Vertical corner posts (silver aluminum; trimmed by cornerR at top when rounded, with flush foot pads)
    const postTopTrim = hasTopFrame && cornerR > 0 ? cornerR : 0;
    const postH = Math.max(prof, H - postTopTrim);
    const xPosts = postCount >= 6 ? [-px, 0, px] : [-px, px];
    const innerSpanX = Math.max(0.1, L - prof * 2);
    const innerSpanY = Math.max(0.1, W - prof * 2);
    const midPostBlocked = (axis, sign) => {
      const fm = axis === 'x' ? (sign > 0 ? sideModes.posX : sideModes.negX) : (sign > 0 ? sideModes.posY : sideModes.negY);
      if (fm !== 'pass_through') return false;
      const sp = resolveOpeningSpan(axis, sign, axis === 'x' ? innerSpanY : innerSpanX);
      return sp.cutLo - prof * 1.1 <= 0 && sp.cutHi + prof * 1.1 >= 0;
    };
    for (const sx of xPosts) {
      for (const sy of [-py, py]) {
        if (sx === 0 && midPostBlocked('y', sy > 0 ? 1 : -1)) {
          continue;
        }
        const isCorner = sx !== 0;
        const hHere = isCorner ? postH : H;
        addBeam(prof, prof, hHere, sx, sy, zBase + hHere * 0.5, postMat);
        // Stainless leveling foot baseplate (within outer profile footprint so Box3 stays exact)
        addBox(root, prof * 1.45, prof * 1.45, 0.012, sx, sy, zBase + 0.006, darkSteel);
      }
    }
    if (postCount >= 8) {
      for (const sx of [-px, px]) {
        if (midPostBlocked('x', sx > 0 ? 1 : -1)) {
          continue;
        }
        addBeam(prof, prof, H, sx, 0, zBase + H * 0.5, postMat);
      }
    }

    // Add rounded vertical-to-top AND top-plane horizontal corner transition arcs
    if (hasTopFrame && cornerR > 0) {
      const zArcC = zTop - prof * 0.5 - cornerR;
      for (const sxSign of [-1, 1]) {
        for (const sySign of [-1, 1]) {
          // Side-bracket vertical-to-X-beam rounded transition
          addRoundedElbow(
            new THREE.Vector3(sxSign * (px - cornerR), sySign * py, zArcC),
            new THREE.Vector3(sxSign, 0, 0),
            new THREE.Vector3(0, 0, 1),
            cornerR
          );
          // Side-bracket vertical-to-Y-beam rounded transition
          addRoundedElbow(
            new THREE.Vector3(sxSign * px, sySign * (py - cornerR), zArcC),
            new THREE.Vector3(0, sySign, 0),
            new THREE.Vector3(0, 0, 1),
            cornerR
          );
          // Top horizontal plane corner rounded transition (X-Y plane)
          addRoundedElbow(
            new THREE.Vector3(sxSign * (px - cornerR), sySign * (py - cornerR), zTop - prof * 0.5),
            new THREE.Vector3(sxSign, 0, 0),
            new THREE.Vector3(0, sySign, 0),
            cornerR
          );
        }
      }
    }

    const meshMat = new THREE.MeshBasicMaterial({
      color: 0x475569,
      wireframe: true,
      transparent: true,
      opacity: 0.45,
      side: THREE.DoubleSide,
    });
    const curtainMat = new THREE.MeshBasicMaterial({
      color: 0xef4444,
      transparent: true,
      opacity: 0.14,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const stripCurtainMat = new THREE.MeshStandardMaterial({
      color: 0xfacc15,
      transparent: true,
      opacity: 0.28,
      roughness: 0.35,
      side: THREE.DoubleSide,
      depthWrite: false,
    });

    // Special discrete-manufacturing presets:
    // A) Standard Ergonomic Semi-Rack Manual Workstation Frame (标准人体工学半架半框式人工作业架)
    if (isErgoSemiRack) {
      const deskZ = zBase + Math.min(H * 0.46, Math.max(0.68, Math.min(0.86, H * 0.40)));
      const upperShelfZ = zBase + Math.min(H - prof * 2, deskZ + Math.max(0.45, (H - (deskZ - zBase)) * 0.58));
      const topTrimSpanX = Math.max(0.1, L - cornerR * 2);
      const topTrimSpanY = Math.max(0.1, W - cornerR * 2);

      // Top silver frame rails (respecting rounded corner trim)
      addBeam(topTrimSpanX, prof, prof, 0, -py, zTop - prof * 0.5, aluMat);
      addBeam(topTrimSpanX, prof, prof, 0, py, zTop - prof * 0.5, aluMat);
      addBeam(prof, topTrimSpanY, prof, -px, 0, zTop - prof * 0.5, aluMat);
      addBeam(prof, topTrimSpanY, prof, px, 0, zTop - prof * 0.5, aluMat);

      // Waist-height ergonomic work deck + front edge bumper + lower footrest crossbar
      addBeam(L - prof, prof, prof, 0, -py, deskZ, aluMat);
      addBeam(L - prof, prof, prof, 0, py, deskZ, aluMat);
      addBeam(prof, W - prof, prof, -px, 0, deskZ, aluMat);
      addBeam(prof, W - prof, prof, px, 0, deskZ, aluMat);
      addBox(root, L - prof * 2, W - prof * 2, 0.028, 0, 0, deskZ + 0.014, silverGrayMat);
      // Lower rear & side braces (front open for ergonomic operator legroom!)
      const footZ = zBase + Math.min(0.22, H * 0.12);
      addBeam(L - prof, prof, prof, 0, -py, footZ, aluMat);
      addBeam(prof, W - prof, prof, -px, 0, footZ, aluMat);
      addBeam(prof, W - prof, prof, px, 0, footZ, aluMat);

      // Rear half-height pegboard/panel & upper angled parts-bin shelf + overhead tool rail
      const rearPanelH = Math.max(0.25, zTop - deskZ - prof * 1.5);
      addBox(root, L - prof * 2, 0.014, rearPanelH, 0, -py + prof * 0.2, deskZ + rearPanelH * 0.5 + 0.02, panelMat);
      addBeam(L - prof, prof * 0.85, prof * 0.85, 0, -py + W * 0.16, upperShelfZ, aluMat);
      const shelf = addBox(root, L - prof * 2, Math.min(0.32, W * 0.34), 0.020, 0, -py + Math.min(0.18, W * 0.19), upperShelfZ + 0.015, aluMat);
      shelf.rotation.x = 0.14; // Ergonomic forward tilt toward operator
      // Side half-frame partial guard wings above desk
      const wingH = Math.max(0.2, rearPanelH * 0.72);
      const wingD = Math.min(W * 0.55, W - prof * 2);
      addBox(root, 0.012, wingD, wingH, -px, -hy + prof + wingD * 0.5, deskZ + wingH * 0.5 + 0.02, panelMat);
      addBox(root, 0.012, wingD, wingH, px, -hy + prof + wingD * 0.5, deskZ + wingH * 0.5 + 0.02, panelMat);
      // Overhead LED bar mounted along front-upper silver rail
      addBox(root, L * 0.68, 0.048, 0.026, 0, py * 0.35, zTop - prof - 0.015, makeMat(0xf8fafc, 0.2, 0.25, { emissive: 0xe0f2fe, emissiveIntensity: 0.7 }));

      mountAnchor = new THREE.Group();
      mountAnchor.position.set(0, 0, deskZ + 0.028);
      root.add(mountAnchor);
    }
    // B) Unobstructed Open Worktable Frame (无遮挡作业桌框架 — zero overhead bars!)
    else if (isOpenWorkTable) {
      const topThick = Math.min(0.04, Math.max(0.024, prof * 0.65));
      const railZ = zTop - topThick - prof * 0.5;
      // Exact top perimeter apron beams & tabletop flush to zTop (0.000 mm Box3 match)
      addBeam(L, prof, prof, 0, -py, railZ, aluMat);
      addBeam(L, prof, prof, 0, py, railZ, aluMat);
      addBeam(prof, W, prof, -px, 0, railZ, aluMat);
      addBeam(prof, W, prof, px, 0, railZ, aluMat);
      const topPlate = addBox(root, L, W, topThick, 0, 0, zTop - topThick * 0.5, panelColorKey === 'transparent' ? silverGrayMat : kickMat);
      topPlate.userData.isFrameBeam = true;
      // Lower 3-side H-brace for knee clearance
      const braceZ = zBase + Math.min(0.20, H * 0.22);
      addBeam(L - prof, prof * 0.85, prof * 0.85, 0, -py, braceZ, aluMat);
      addBeam(prof * 0.85, W - prof, prof * 0.85, -px, 0, braceZ, aluMat);
      addBeam(prof * 0.85, W - prof, prof * 0.85, px, 0, braceZ, aluMat);

      mountAnchor = new THREE.Group();
      mountAnchor.position.set(0, 0, zTop);
      root.add(mountAnchor);
    } else {
      // Standard multi-form 4-face industrial constraint frame
      const buildFace = (axis, sign, faceMode) => {
        const isXFace = axis === 'x';
        const span = isXFace ? W : L;
        const facePos = sign * (isXFace ? px : py);
        const faceOuter = sign * (isXFace ? hx : hy);
        const innerSpan = Math.max(0.1, span - prof * 2);

        const addFaceBox = (du, thick, dz, u, z, mat, isBeam = false) => {
          const sx = isXFace ? thick : du;
          const sy = isXFace ? du : thick;
          const x = isXFace ? facePos : u;
          const y = isXFace ? u : facePos;
          return isBeam ? addBeam(sx, sy, dz, x, y, z, mat) : addBox(root, sx, sy, dz, x, y, z, mat);
        };

        const addFacePlane = (du, dz, u, z, mat, nonCollidable = false) => {
          if (du <= 0.02 || dz <= 0.02) return null;
          const m = new THREE.Mesh(new THREE.PlaneGeometry(du, dz), mat);
          if (nonCollidable) {
            m.userData.physicalRole = 'visual_effect';
            m.userData.isNonCollidableVisual = true;
          } else {
            m.userData.physicalRole = 'solid';
          }
          if (isXFace) {
            m.rotation.y = Math.PI / 2;
            m.rotation.x = Math.PI / 2;
            m.position.set(faceOuter - sign * prof * 0.5, u, z);
          } else {
            m.rotation.x = Math.PI / 2;
            m.position.set(u, faceOuter - sign * prof * 0.5, z);
          }
          root.add(m);
          return m;
        };

        // Top rail (trimmed cleanly by cornerR when rounded)
        if (style !== 'light_curtain_open') {
          const topSpan = cornerR > 0 ? Math.max(0.08, span - cornerR * 2) : span;
          addFaceBox(topSpan, prof, prof, 0, zTop - prof * 0.5, aluMat, true);
        }

        if (faceMode === 'open') return;

        if (faceMode === 'light_curtain') {
          const strip = addFaceBox(innerSpan, 0.04, 0.002, 0, zBase + 0.001, safetyYellow, false);
          strip.userData.isNonCollidableVisual = true;
          addFacePlane(innerSpan, Math.max(0.2, H - 0.25), 0, zBase + H * 0.5, curtainMat, true);
          for (let i = 1; i <= 6; i++) {
            const bz = zBase + 0.18 + (i / 7) * Math.max(0.2, H - 0.32);
            const pA = isXFace ? new THREE.Vector3(facePos, -innerSpan * 0.5, bz) : new THREE.Vector3(-innerSpan * 0.5, facePos, bz);
            const pB = isXFace ? new THREE.Vector3(facePos, innerSpan * 0.5, bz) : new THREE.Vector3(innerSpan * 0.5, facePos, bz);
            root.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([pA, pB]), new THREE.LineBasicMaterial({ color: 0xf87171, transparent: true, opacity: 0.6 })));
          }
          return;
        }

        if (faceMode === 'pass_through') {
          const { cutW, uCenter, cutLo, cutHi } = resolveOpeningSpan(axis, sign, innerSpan);
          const uMin = -innerSpan * 0.5;
          const uMax = innerSpan * 0.5;
          const leftW = Math.max(0, cutLo - uMin);
          const rightW = Math.max(0, uMax - cutHi);
          const zCutBot = zBase + Math.min(H - 0.3, openBot);
          const zCutTop = zBase + Math.max(openBot + 0.25, Math.min(H - prof, openTop));
          const cutH = Math.max(0.2, zCutTop - zCutBot);

          // Independent left & right side jambs and opaque/transparent side infill panels
          if (leftW > 0.04) {
            const leftCenter = uMin + leftW * 0.5;
            addFaceBox(prof * 0.9, prof * 0.9, H - postTopTrim, cutLo - prof * 0.45, zBase + (H - postTopTrim) * 0.5, aluMat, false);
            addFaceBox(leftW, prof, prof, leftCenter, zBase + prof * 0.5, aluMat, true);
            addFacePlane(leftW, H - prof * 2, leftCenter, zBase + H * 0.5, panelMat);
          }
          if (rightW > 0.04) {
            const rightCenter = cutHi + rightW * 0.5;
            addFaceBox(prof * 0.9, prof * 0.9, H - postTopTrim, cutHi + prof * 0.45, zBase + (H - postTopTrim) * 0.5, aluMat, false);
            addFaceBox(rightW, prof, prof, rightCenter, zBase + prof * 0.5, aluMat, true);
            addFacePlane(rightW, H - prof * 2, rightCenter, zBase + H * 0.5, panelMat);
          }
          const lintelW = Math.min(innerSpan, cutW + (leftW > 0.04 ? prof * 0.9 : 0) + (rightW > 0.04 ? prof * 0.9 : 0));
          const lintelCenter = Math.max(uMin + lintelW * 0.5, Math.min(uMax - lintelW * 0.5, uCenter));
          addFaceBox(lintelW, prof, prof * 1.1, lintelCenter, zCutTop, safetyYellow, false);
          if (openBot > 0.05) {
            addFaceBox(cutW, prof, prof, uCenter, zCutBot, aluMat, false);
            addFacePlane(cutW, Math.max(0.05, zCutBot - zBase), uCenter, zBase + (zCutBot - zBase) * 0.5, panelMat);
          }
          const transomH = Math.max(0, zTop - prof - zCutTop);
          if (transomH > 0.06) {
            addFacePlane(cutW, transomH, uCenter, zCutTop + transomH * 0.5, panelMat);
          }
          const stripH = Math.min(0.22, cutH * 0.25);
          addFacePlane(cutW, stripH, uCenter, zCutTop - stripH * 0.5 - 0.02, stripCurtainMat, true);
          return;
        }

        // closed_panel or mesh_fence
        addFaceBox(span, prof, prof, 0, zBase + prof * 0.5, aluMat, true);
        if (faceMode === 'mesh_fence') {
          addFacePlane(innerSpan, H - prof * 2, 0, zBase + H * 0.5, meshMat);
        } else {
          const kickH = Math.min(0.45, H * 0.22);
          addFaceBox(innerSpan, 0.014, kickH, 0, zBase + prof + kickH * 0.5, kickMat, false);
          const upperH = Math.max(0.1, H - prof * 2 - kickH - cornerR * 0.35);
          addFacePlane(innerSpan, upperH, 0, zBase + prof + kickH + upperH * 0.5, panelMat);
        }
      };

      buildFace('x', 1, sideModes.posX);
      buildFace('x', -1, sideModes.negX);
      buildFace('y', 1, sideModes.posY);
      buildFace('y', -1, sideModes.negY);

      if (topStyle === 'gantry_beams') {
        addBox(root, prof * 1.4, W - prof, prof * 1.8, -hx * 0.35, 0, zTop - prof * 0.9, aluMat);
        addBox(root, prof * 1.4, W - prof, prof * 1.8, hx * 0.35, 0, zTop - prof * 0.9, aluMat);
        addBox(root, L - prof, prof * 1.2, prof * 1.5, 0, 0, zTop - prof * 0.75, safetyYellow);
      } else if (topStyle === 'closed') {
        const roof = new THREE.Mesh(new THREE.PlaneGeometry(Math.max(0.1, L - prof - cornerR), Math.max(0.1, W - prof - cornerR)), panelMat);
        roof.position.set(0, 0, zTop - prof * 0.3);
        root.add(roof);
      }
    }

    if (showSafeWall) {
      const envGeo = new THREE.BoxGeometry(L - prof, W - prof, H - prof);
      const envWire = new THREE.LineSegments(
        new THREE.EdgesGeometry(envGeo),
        new THREE.LineBasicMaterial({ color: 0x4c8df6, transparent: true, opacity: 0.45 })
      );
      envWire.position.set(0, 0, zBase + H * 0.5);
      root.add(envWire);

      const envFill = new THREE.Mesh(
        envGeo,
        new THREE.MeshBasicMaterial({
          color: 0x4c8df6,
          transparent: true,
          opacity: 0.04,
          depthWrite: false,
        })
      );
      envFill.position.set(0, 0, zBase + H * 0.5);
      envFill.userData.isNonCollidableVisual = true;
      root.add(envFill);
    }

    meta.boundsM = { minX: -hx, maxX: hx, minY: -hy, maxY: hy, minZ: zBase, maxZ: zTop };
    meta.sideModes = sideModes;
  }

  // ==================== ② EXTERNAL AXES (7th-Axis Rail / Positioners / Rotary) ====================
  else if (templateId === 'env_linear_rail') {
    const strokeM = Math.max(1.0, Number(p.strokeMm ?? 2600) / 1000);
    const widthM = Math.max(0.32, Number(p.widthMm ?? 520) / 1000);
    const mountStyle = String(p.mountStyle || 'floor');
    const isOverhead = mountStyle === 'overhead';
    const isEmbedded = mountStyle === 'floor_embedded' || (!isOverhead && Number(p.heightMm ?? 320) <= 20);
    const heightM = isEmbedded ? 0.0 : Math.max(0.0, Number(p.heightMm ?? 320) / 1000);
    const halfStroke = strokeM * 0.5;
    const sM = Math.max(-halfStroke, Math.min(halfStroke, Number(p.sMm ?? 0) / 1000));

    const bedLen = strokeM + 0.65;
    const visBedH = isEmbedded ? 0.18 : Math.max(0.14, heightM);
    const bedZ = isOverhead ? 2.4 : isEmbedded ? -visBedH * 0.5 : heightM * 0.5;

    if (isEmbedded) {
      addFloorPitVisual(root, bedLen, widthM + 0.08, false, darkSteel, safetyYellow);
    }

    addBox(root, bedLen, widthM, visBedH * 0.68, 0, 0, bedZ - visBedH * 0.12, darkSteel);
    addBox(root, bedLen - 0.08, 0.04, 0.036, 0, -widthM * 0.34, isEmbedded ? -0.018 : bedZ + visBedH * 0.25, aluMat);
    addBox(root, bedLen - 0.08, 0.04, 0.036, 0, widthM * 0.34, isEmbedded ? -0.018 : bedZ + visBedH * 0.25, aluMat);
    addBox(root, 0.26, 0.22, 0.22, -bedLen * 0.5 - 0.13, 0, isEmbedded ? -0.08 : bedZ, midSteel);
    addBox(root, 0.05, widthM * 0.85, 0.05, -bedLen * 0.5 + 0.03, 0, isEmbedded ? 0.025 : bedZ + visBedH * 0.3, safetyYellow);
    addBox(root, 0.05, widthM * 0.85, 0.05, bedLen * 0.5 - 0.03, 0, isEmbedded ? 0.025 : bedZ + visBedH * 0.3, safetyYellow);

    if (isOverhead) {
      for (const sx of [-bedLen * 0.45, bedLen * 0.45]) {
        addBox(root, 0.14, 0.14, bedZ, sx, -widthM * 0.42, bedZ * 0.5, midSteel);
        addBox(root, 0.14, 0.14, bedZ, sx, widthM * 0.42, bedZ * 0.5, midSteel);
      }
    }

    const carriage = new THREE.Group();
    carriage.name = 'rail_carriage';
    carriage.position.set(sM, 0, isOverhead ? bedZ - visBedH * 0.46 : heightM);
    const sledPlate = addBox(
      carriage,
      0.56,
      widthM * 0.92,
      0.036,
      0,
      0,
      isOverhead ? 0.018 : -0.018,
      bluePanel
    );
    sledPlate.castShadow = true;
    carriage.add(new THREE.AxesHelper(0.22));
    root.add(carriage);

    mountAnchor = carriage;
    meta.axisKind = 'linear_rail';
    meta.couplingFamily = 'robot';
    meta.sM = sM;
    meta.strokeM = strokeM;
    meta.floorEmbedded = isEmbedded;
  } else if (templateId === 'env_positioner_1ax') {
    const spanM = Math.max(0.6, Number(p.spanMm ?? 1400) / 1000);
    const isEmbedded = Number(p.floorEmbedded ?? 0) >= 0.5 || Number(p.centerHeightMm ?? 850) <= 20;
    const chM = isEmbedded ? 0.0 : Math.max(0.0, Number(p.centerHeightMm ?? 850) / 1000);
    const theta1 = Number(p.theta1Deg ?? 0) * DEG2RAD;
    const baseMat = resolveSolidColorMat(p.baseColor || 'blue', bluePanel);

    if (isEmbedded) {
      addFloorPitVisual(root, spanM + 0.55, 0.65, false, darkSteel, safetyYellow);
      addBox(root, 0.34, 0.36, 0.24, -spanM * 0.5 - 0.17, 0, -0.08, baseMat);
      addBox(root, 0.22, 0.32, 0.24, spanM * 0.5 + 0.11, 0, -0.08, baseMat);
    } else {
      addBox(root, 0.36, 0.38, chM + 0.16, -spanM * 0.5 - 0.18, 0, (chM + 0.16) * 0.5, baseMat);
      addBox(root, 0.24, 0.34, chM + 0.16, spanM * 0.5 + 0.12, 0, (chM + 0.16) * 0.5, baseMat);
      addBox(root, spanM + 0.6, 0.32, 0.06, 0, 0, 0.03, darkSteel);
      // Servo drive reducer housing on headstock
      addBox(root, 0.20, 0.20, 0.22, -spanM * 0.5 - 0.44, 0, chM, darkSteel);
    }

    const rotGroup = new THREE.Group();
    rotGroup.position.set(0, 0, chM);
    rotGroup.rotation.x = theta1;
    addBox(rotGroup, spanM - 0.06, 0.34, 0.04, 0, 0, -0.02, aluMat);
    rotGroup.add(new THREE.AxesHelper(0.22));
    root.add(rotGroup);

    mountAnchor = rotGroup;
    meta.axisKind = 'positioner_1ax';
    meta.couplingFamily = 'workpiece';
    meta.floorEmbedded = isEmbedded;
    meta.indexAngleDeg = Number(p.indexAngleDeg ?? 90);
    meta.speedDegPerSec = Number(p.speedDegPerSec ?? 45);
  } else if (templateId === 'env_positioner_2ax') {
    const diamM = Math.max(0.35, Number(p.tableDiameterMm ?? 700) / 1000);
    const isEmbedded = Number(p.floorEmbedded ?? 0) >= 0.5 || Number(p.baseHeightMm ?? 720) <= 20;
    const baseH = isEmbedded ? 0.0 : Math.max(0.0, Number(p.baseHeightMm ?? 720) / 1000);
    const t1 = Number(p.theta1Deg ?? 0) * DEG2RAD;
    const t2 = Number(p.theta2Deg ?? 0) * DEG2RAD;
    const baseMat = resolveSolidColorMat(p.baseColor || 'yellow', safetyYellow);

    if (isEmbedded) {
      addFloorPitVisual(root, diamM * 0.52, 0, true, darkSteel, safetyYellow);
    } else {
      addBox(root, 0.58, 0.58, 0.06, 0, 0, 0.03, darkSteel);
      const colH = Math.max(0.08, baseH - 0.16);
      addBox(root, 0.24, 0.44, colH, -0.18, 0, colH * 0.5 + 0.06, baseMat);
      // Tilt bearing drum
      addCylZ(root, 0.13, 0.13, 0.22, -0.06, 0, baseH - 0.12, darkSteel, 24);
    }

    const tiltGroup = new THREE.Group();
    tiltGroup.position.set(0, 0, baseH - 0.12);
    tiltGroup.rotation.y = t1;
    addBox(tiltGroup, 0.34, 0.30, 0.08, 0, 0, 0.04, baseMat);

    const tableGroup = new THREE.Group();
    tableGroup.position.set(0, 0, 0.12);
    tableGroup.rotation.z = t2;
    addCylZ(tableGroup, diamM * 0.5, diamM * 0.5, 0.036, 0, 0, -0.018, aluMat, 36);
    const ch1 = addBox(tableGroup, diamM * 0.88, 0.014, 0.0008, 0, 0, 0.0004, bluePanel, false);
    const ch2 = addBox(tableGroup, 0.014, diamM * 0.88, 0.0008, 0, 0, 0.0004, bluePanel, false);
    ch1.userData.isNonCollidableVisual = true;
    ch2.userData.isNonCollidableVisual = true;
    tableGroup.add(new THREE.AxesHelper(0.22));
    tiltGroup.add(tableGroup);
    root.add(tiltGroup);

    mountAnchor = tableGroup;
    meta.axisKind = 'positioner_2ax';
    meta.couplingFamily = 'workpiece';
    meta.floorEmbedded = isEmbedded;
    meta.indexAngle1Deg = Number(p.indexAngle1Deg ?? 45);
    meta.indexAngle2Deg = Number(p.indexAngle2Deg ?? 90);
    meta.speedDegPerSec = Number(p.speedDegPerSec ?? 45);
  } else if (templateId === 'env_rotary_table') {
    const diamM = Math.max(0.6, Number(p.diameterMm ?? 1200) / 1000);
    const isEmbedded = Number(p.floorEmbedded ?? 0) >= 0.5 || Number(p.heightMm ?? 750) <= 20;
    const hM = isEmbedded ? 0.0 : Math.max(0.0, Number(p.heightMm ?? 750) / 1000);
    // Preserve backward compatibility for saved scenes with explicit `stations`, default to 3-station 120° for new tables
    const layoutMode = String(p.stationLayout || (p.stations === 6 ? 'hex_60' : p.stations === 4 ? 'quad_90' : p.stations === 3 ? 'tri_120' : 'custom'));
    const defaultStations = layoutMode === 'hex_60' ? 6 : layoutMode === 'quad_90' ? 4 : 3;
    const stations = Math.max(1, Math.min(8, Math.round(Number(p.stations ?? defaultStations))));
    const pitchFrac = Math.max(0.24, Math.min(0.42, Number(p.stationPitchPct ?? 34) / 100));
    const t1 = Number(p.theta1Deg ?? 0) * DEG2RAD;
    const baseMat = resolveSolidColorMat(p.baseColor || 'silver', aluMat);
    const lockInit = Number(p.lockState ?? 1) >= 0.5;

    if (isEmbedded) {
      addFloorPitVisual(root, diamM * 0.5, 0, true, darkSteel, safetyYellow);
    } else if (hM > 0.06) {
      addCylZ(root, diamM * 0.42, diamM * 0.44, 0.04, 0, 0, 0.02, darkSteel, 36);
      addCylZ(root, diamM * 0.34, diamM * 0.40, hM - 0.09, 0, 0, (hM - 0.09) * 0.5 + 0.04, baseMat, 36);
      // Heavy stationary indexing ring collar directly beneath rotating disc
      addCylZ(root, diamM * 0.47, diamM * 0.47, 0.028, 0, 0, hM - 0.064, darkSteel, 48);
    }

    // Stationary Pneumatic Full-Station Locking Shot-Pin Actuators (unlock before indexing -> lock at station)
    const lockLedMat = new THREE.MeshStandardMaterial({
      color: lockInit ? 0x22c55e : 0xf59e0b,
      emissive: lockInit ? 0x22c55e : 0xf59e0b,
      emissiveIntensity: 1.25,
      roughness: 0.25,
    });
    const lockPins = [];
    const pinCount = stations >= 2 ? stations : 1;
    const pinRadius = diamM * 0.485;
    const pinBaseZ = Math.max(0.05, hM - 0.058);
    for (let i = 0; i < pinCount; i++) {
      const a = (i / pinCount) * Math.PI * 2;
      const px = Math.cos(a) * pinRadius;
      const py = Math.sin(a) * pinRadius;
      // Fixed pneumatic shot-pin cylinder body on stationary rim
      const housing = new THREE.Group();
      housing.position.set(px, py, pinBaseZ);
      housing.rotation.z = a;
      addBox(housing, 0.044, 0.052, 0.056, 0.008, 0, -0.012, darkSteel);
      addCylZ(housing, 0.014, 0.014, 0.028, 0.018, 0, -0.048, aluMat, 14);
      // Status LED bezel on outer side of lock block
      const led = addBox(housing, 0.008, 0.032, 0.012, 0.032, 0, 0.004, lockLedMat, false);
      led.userData.isNonCollidableVisual = true;
      // Moving hardened tapered locking pin engaging disc rim notch
      const pin = addCylZ(housing, 0.008, 0.010, 0.032, -0.004, 0, 0.024, safetyYellow, 12);
      root.add(housing);
      lockPins.push(pin);
    }

    const discGroup = new THREE.Group();
    discGroup.position.set(0, 0, hM);
    discGroup.rotation.z = t1;
    // Main precision machined rotary dial disc
    addCylZ(discGroup, diamM * 0.5, diamM * 0.5, 0.05, 0, 0, -0.025, aluMat, 60);
    // Machined center hub cap with hollow center slip-ring / scrap-clearing bore ring
    addCylZ(discGroup, Math.min(0.11, diamM * 0.095), Math.min(0.12, diamM * 0.102), 0.014, 0, 0, 0.007, darkSteel, 28);
    addCylZ(discGroup, Math.min(0.072, diamM * 0.062), Math.min(0.072, diamM * 0.062), 0.016, 0, 0, 0.008, midSteel, 24);

    // Dynamic N-way radial index centerlines + mid-sector dividing lines (exact 3-way 120° spokes for 3-station!)
    const spokeLen = diamM * 0.455;
    if (stations >= 2) {
      for (let i = 0; i < stations; i++) {
        const a = (i / stations) * Math.PI * 2;
        const spoke = addBox(discGroup, spokeLen, 0.011, 0.001, Math.cos(a) * spokeLen * 0.5, Math.sin(a) * spokeLen * 0.5, 0.0005, darkSteel, false);
        spoke.rotation.z = a;
        spoke.userData.isNonCollidableVisual = true;
        // Thin sector boundary line midway between stations
        const aMid = a + Math.PI / stations;
        const div = addBox(discGroup, spokeLen * 0.94, 0.005, 0.0008, Math.cos(aMid) * spokeLen * 0.47, Math.sin(aMid) * spokeLen * 0.47, 0.0004, midSteel, false);
        div.rotation.z = aMid;
        div.userData.isNonCollidableVisual = true;
      }
    } else {
      const rtCh1 = addBox(discGroup, diamM * 0.90, 0.010, 0.0008, 0, 0, 0.0004, darkSteel, false);
      const rtCh2 = addBox(discGroup, 0.010, diamM * 0.90, 0.0008, 0, 0, 0.0004, darkSteel, false);
      rtCh1.userData.isNonCollidableVisual = true;
      rtCh2.userData.isNonCollidableVisual = true;
    }

    // Distinct role accent colors: 3-station (上料/冲切/下料), 6-station (双产品3+3交替快换工位)
    const triRoleMats = [
      bluePanel,
      makeMat(0xd97706, 0.35, 0.36),
      makeMat(0x059669, 0.32, 0.38),
    ];
    const hexDualMats = [
      bluePanel,
      makeMat(0xd97706, 0.35, 0.36),
    ];

    const stationAnchors = [];
    if (stations === 1) {
      const centerAnchor = new THREE.Group();
      centerAnchor.name = 'station_0';
      centerAnchor.position.set(0, 0, 0);
      discGroup.add(centerAnchor);
      stationAnchors.push(centerAnchor);
    } else {
      const pitchR = diamM * pitchFrac;
      const padR = Math.min(0.115, Math.max(0.075, diamM * 0.095));
      for (let i = 0; i < stations; i++) {
        const a = (i / stations) * Math.PI * 2;
        const sx = Math.cos(a) * pitchR;
        const sy = Math.sin(a) * pitchR;
        const padMat = stations === 3
          ? triRoleMats[i % 3]
          : (stations === 6 ? hexDualMats[i % 2] : (i === 0 ? bluePanel : midSteel));
        // Unified quick-change station mounting pad + precision dowel pins + center scrap drop recess
        const padGroup = new THREE.Group();
        padGroup.position.set(sx, sy, 0);
        padGroup.rotation.z = a;
        addCylZ(padGroup, padR, padR * 1.03, 0.010, 0, 0, 0.005, padMat, 28);
        const innerPad = addCylZ(padGroup, padR * 0.78, padR * 0.78, 0.010, 0, 0, 0.0051, darkSteel, 24);
        innerPad.userData.isNonCollidableVisual = true;
        // Center runner-drop relief opening indicator (dark pass-through pocket)
        const chuteMark = addBox(padGroup, 0.036, 0.110, 0.0102, 0, 0, 0.0052, hazardBlack, false);
        chuteMark.userData.isNonCollidableVisual = true;
        // 2 zero-point quick-change locating dowel studs (tangential ±65 mm) matching unified fixture base
        for (const dy of [-0.065, 0.065]) {
          const pin = addCylZ(padGroup, 0.006, 0.006, 0.006, 0, dy, 0.013, aluMat, 12);
          pin.userData.isNonCollidableVisual = true;
        }
        discGroup.add(padGroup);

        const stAnchor = new THREE.Group();
        stAnchor.name = `station_${i}`;
        stAnchor.position.set(sx, sy, 0.010);
        stAnchor.rotation.z = a;
        discGroup.add(stAnchor);
        stationAnchors.push(stAnchor);
      }
    }
    discGroup.add(new THREE.AxesHelper(0.24));
    root.add(discGroup);

    let isLocked = lockInit;
    const rotaryApi = {
      setLockState(locked) {
        isLocked = Boolean(locked);
        const zPin = isLocked ? 0.024 : 0.008;
        for (const pin of lockPins) {
          pin.position.z = zPin;
        }
        const hex = isLocked ? 0x22c55e : 0xf59e0b;
        lockLedMat.color.setHex(hex);
        lockLedMat.emissive.setHex(hex);
      },
      getLockState() {
        return isLocked;
      },
      getStations() {
        return stations;
      },
      getStationRoleLabel(idx) {
        if (stations === 3) {
          return ['位置1 · 机器人一上料位 (0°)', '位置2 · 顶部下压冲切位 (120°)', '位置3 · 机器人二下料位 (240°)'][idx] || `工位 #${idx + 1}`;
        }
        if (stations === 6) {
          return [
            '工位0 · P2右后冲切位 / 交替快换 (30°)',
            '工位1 · 正后过渡吹屑位 (90°)',
            '工位2 · P1左后冲切位 / 交替快换 (150°)',
            '工位3 · 左前R1上料位 (210°)',
            '工位4 · 正前空检清零位 (270°)',
            '工位5 · 右前R2下料位 (330°)',
          ][idx] || `工位 #${idx + 1}`;
        }
        return `工位 #${idx + 1} (${Math.round((idx / stations) * 360)}°)`;
      },
    };
    rotaryApi.setLockState(lockInit);

    mountAnchor = discGroup;
    root.userData.rotaryApi = rotaryApi;
    meta.axisKind = 'rotary_table';
    meta.couplingFamily = 'workpiece';
    meta.floorEmbedded = isEmbedded;
    meta.stations = stations;
    meta.stationAnchors = stationAnchors;
    meta.rotaryApi = rotaryApi;
    meta.indexAngleDeg = Number(p.indexAngleDeg ?? Math.round(360 / Math.max(1, stations)));
    meta.speedDegPerSec = Number(p.speedDegPerSec ?? 60);
  }

  // ==================== ③ TABLES, LIGHTING & BASES ====================
  else if (templateId === 'env_workbench' || templateId === 'env_weld_table') {
    const L = Math.max(0.4, Number(p.lengthMm ?? 900) / 1000);
    const W = Math.max(0.4, Number(p.widthMm ?? 750) / 1000);
    const H = Math.max(0.4, Number(p.heightMm ?? 720) / 1000);
    const topThick = templateId === 'env_weld_table' ? 0.065 : 0.036;
    const defaultTopColor = 'silver_gray';
    const topMat = resolveSolidColorMat(p.topColor || defaultTopColor, silverGrayMat);

    addBox(root, L, W, topThick, 0, 0, H - topThick * 0.5, topMat);
    // Silver aluminum perimeter edge trim
    const legH = H - topThick;
    const legW = templateId === 'env_weld_table' ? 0.065 : 0.042;
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        addBox(root, legW, legW, legH, sx * (L * 0.5 - 0.05), sy * (W * 0.5 - 0.05), legH * 0.5, aluMat);
        addCylZ(root, legW * 0.68, legW * 0.72, 0.014, sx * (L * 0.5 - 0.05), sy * (W * 0.5 - 0.05), 0.007, darkSteel, 14);
      }
    }
    // Lower perimeter stretchers for realistic industrial rigidity
    const braceZ = Math.min(0.18, legH * 0.25);
    addBox(root, L - 0.1, legW * 0.75, legW * 0.75, 0, -(W * 0.5 - 0.05), braceZ, aluMat);
    addBox(root, legW * 0.75, W - 0.1, legW * 0.75, -(L * 0.5 - 0.05), 0, braceZ, aluMat);
    addBox(root, legW * 0.75, W - 0.1, legW * 0.75, (L * 0.5 - 0.05), 0, braceZ, aluMat);

    if (templateId === 'env_weld_table') {
      const holeMat = makeMat(0x0f172a, 0.3, 0.7);
      const nx = Math.min(10, Math.floor(L / 0.16));
      const ny = Math.min(8, Math.floor(W / 0.16));
      for (let ix = 0; ix < nx; ix++) {
        for (let iy = 0; iy < ny; iy++) {
          const hx = -L * 0.4 + (ix / Math.max(1, nx - 1)) * L * 0.8;
          const hy = -W * 0.4 + (iy / Math.max(1, ny - 1)) * W * 0.8;
          const hole = addCylZ(root, 0.014, 0.014, 0.0008, hx, hy, H + 0.0004, holeMat, 10);
          hole.userData.isNonCollidableVisual = true;
        }
      }
    }
    mountAnchor = new THREE.Group();
    mountAnchor.position.set(0, 0, H);
    root.add(mountAnchor);
  } else if (templateId === 'env_pedestal') {
    const W = Math.max(0.32, Number(p.widthMm ?? 480) / 1000);
    const H = Math.max(0.2, Number(p.heightMm ?? 600) / 1000);
    addBox(root, W, W, 0.028, 0, 0, 0.014, midSteel);
    addBox(root, W * 0.68, W * 0.68, H - 0.056, 0, 0, H * 0.5, darkSteel);
    addBox(root, W * 0.86, W * 0.86, 0.028, 0, 0, H - 0.014, midSteel);
    mountAnchor = new THREE.Group();
    mountAnchor.position.set(0, 0, H);
    root.add(mountAnchor);
  } else if (templateId === 'env_work_light') {
    const lightType = String(p.lightType || 'gantry_overhead');
    const L = Math.max(0.24, Math.min(2.8, Number(p.lengthMm ?? 1200) / 1000));
    const H = Math.max(0.3, Math.min(3.8, Number(p.mountHeightMm ?? 1950) / 1000));
    const tiltRad = Number(p.tiltDeg ?? 0) * DEG2RAD;
    const bright = Math.max(0.1, Math.min(1.0, Number(p.brightnessPct ?? 85) / 100));
    const ctMap = {
      '5000k_white': 0xf0f9ff,
      '4000k_neutral': 0xfefce8,
      '3000k_warm': 0xfde68a,
      '6500k_daylight': 0xe0f2fe,
    };
    const emitHex = ctMap[String(p.colorTemp || '5000k_white')] || 0xf0f9ff;
    const lensMat = new THREE.MeshStandardMaterial({
      color: emitHex,
      emissive: emitHex,
      emissiveIntensity: 0.4 + bright * 1.45,
      roughness: 0.18,
      metalness: 0.05,
    });
    const coneMat = new THREE.MeshBasicMaterial({
      color: emitHex,
      transparent: true,
      opacity: 0.05 + bright * 0.09,
      side: THREE.DoubleSide,
      depthWrite: false,
    });

    const addBarFixture = (parent, barL, yOff, zPos) => {
      const fix = new THREE.Group();
      fix.position.set(0, yOff, zPos);
      fix.rotation.x = tiltRad;
      // Anodized extruded aluminum heat-sink housing + black waterproof end caps + glowing LED diffuser
      addBox(fix, barL, 0.068, 0.036, 0, 0, 0, aluMat);
      addBox(fix, 0.018, 0.072, 0.040, -barL * 0.5 - 0.008, 0, 0, darkSteel);
      addBox(fix, 0.018, 0.072, 0.040, barL * 0.5 + 0.008, 0, 0, darkSteel);
      addBox(fix, barL * 0.96, 0.054, 0.008, 0, 0, -0.020, lensMat, false);
      // Soft illumination curtain VFX downward
      const coneH = Math.min(1.4, Math.max(0.35, H * 0.65));
      const beam = markToolVisualOnly(new THREE.Mesh(
        new THREE.CylinderGeometry(barL * 0.22, barL * 0.62, coneH, 4, 1, true),
        coneMat
      ));
      beam.rotation.x = Math.PI / 2;
      beam.rotation.y = Math.PI / 4;
      beam.position.set(0, 0, -0.024 - coneH * 0.5);
      fix.add(beam);
      parent.add(fix);
    };

    if (lightType === 'gantry_overhead') {
      // Twin silver aluminum columns + crossbeam + dual industrial LED bars
      const halfSpan = L * 0.5;
      addBox(root, 0.045, 0.045, H, -halfSpan, 0, H * 0.5, aluMat);
      addBox(root, 0.045, 0.045, H, halfSpan, 0, H * 0.5, aluMat);
      addBox(root, 0.14, 0.22, 0.014, -halfSpan, 0, 0.007, darkSteel);
      addBox(root, 0.14, 0.22, 0.014, halfSpan, 0, 0.007, darkSteel);
      addBox(root, L + 0.05, 0.045, 0.045, 0, 0, H - 0.022, aluMat);
      addBarFixture(root, L * 0.88, -0.09, H - 0.07);
      addBarFixture(root, L * 0.88, 0.09, H - 0.07);
    } else if (lightType === 'linear_bar') {
      // Wall/equipment-mounted linear LED tri-proof lamp + twin L-brackets
      addBarFixture(root, L, 0, H);
      for (const sx of [-L * 0.36, L * 0.36]) {
        addBox(root, 0.026, 0.040, 0.075, sx, 0, H + 0.048, midSteel);
      }
    } else if (lightType === 'gooseneck_spot') {
      // Magnetic/flange base + articulated cantilevered arm + industrial CNC/workbench spotlight head
      const armReach = Math.min(0.85, Math.max(0.22, L * 0.55));
      addCylZ(root, 0.055, 0.062, 0.024, 0, 0, 0.012, darkSteel, 20);
      addCylZ(root, 0.014, 0.014, H * 0.65, 0, 0, H * 0.325 + 0.024, midSteel, 14);
      addBox(root, 0.026, armReach, 0.022, 0, armReach * 0.5, H * 0.68, aluMat);
      const head = new THREE.Group();
      head.position.set(0, armReach, H * 0.68 - 0.02);
      head.rotation.x = tiltRad;
      addCylZ(head, 0.042, 0.058, 0.088, 0, 0, -0.044, darkSteel, 24);
      addCylZ(head, 0.052, 0.052, 0.008, 0, 0, -0.090, lensMat, 24);
      const cone = markToolVisualOnly(new THREE.Mesh(new THREE.ConeGeometry(0.28, 0.72, 24, 1, true), coneMat));
      cone.rotation.x = Math.PI / 2;
      cone.position.set(0, 0, -0.094 - 0.36);
      head.add(cone);
      root.add(head);
    } else {
      // Highbay UFO industrial factory fixture
      const ufoR = Math.max(0.14, Math.min(0.32, L * 0.22));
      addCylZ(root, 0.010, 0.010, 0.28, 0, 0, H + 0.14, midSteel, 12);
      addCylZ(root, ufoR * 0.42, ufoR * 0.55, 0.075, 0, 0, H + 0.025, darkSteel, 24);
      addCylZ(root, ufoR * 0.92, ufoR, 0.042, 0, 0, H - 0.025, darkSteel, 32);
      addCylZ(root, ufoR * 0.88, ufoR * 0.88, 0.010, 0, 0, H - 0.050, lensMat, 32);
      const coneH = Math.min(2.2, Math.max(0.6, H * 0.72));
      const cone = markToolVisualOnly(new THREE.Mesh(new THREE.CylinderGeometry(ufoR * 0.85, ufoR * 2.8, coneH, 28, 1, true), coneMat));
      cone.rotation.x = Math.PI / 2;
      cone.position.set(0, 0, H - 0.055 - coneH * 0.5);
      root.add(cone);
    }
  }

  // ==================== ④ CARRIERS, BOXES & ARRAY TRAYS ====================
  else if (templateId === 'env_eu_box') {
    const L = Math.max(0.24, Number(p.lengthMm ?? 600) / 1000);
    const W = Math.max(0.18, Number(p.widthMm ?? 400) / 1000);
    const H = Math.max(0.10, Number(p.heightMm ?? 280) / 1000);
    const t = 0.016;
    const boxColorKey = String(p.boxColor || 'blue');
    const boxColorMap = {
      blue:   makeMat(0x2563eb, 0.14, 0.52),
      yellow: makeMat(0xeab308, 0.14, 0.48),
      white:  makeMat(0xf1f5f9, 0.10, 0.46),
      black:  makeMat(0x1e293b, 0.16, 0.58),
    };
    const boxMat = boxColorMap[boxColorKey] || boxColorMap.blue;
    addBox(root, L, W, t, 0, 0, t * 0.5, boxMat);
    addBox(root, L, t, H, 0, -W * 0.5 + t * 0.5, H * 0.5, boxMat);
    addBox(root, L, t, H, 0, W * 0.5 - t * 0.5, H * 0.5, boxMat);
    addBox(root, t, W, H, -L * 0.5 + t * 0.5, 0, H * 0.5, boxMat);
    addBox(root, t, W, H, L * 0.5 - t * 0.5, 0, H * 0.5, boxMat);
    // Molded top stacking rim & side reinforcing ribs
    const rimH = 0.022;
    addBox(root, L + 0.012, 0.022, rimH, 0, -W * 0.5 + 0.006, H - rimH * 0.5, boxMat);
    addBox(root, L + 0.012, 0.022, rimH, 0, W * 0.5 - 0.006, H - rimH * 0.5, boxMat);
    addBox(root, 0.022, W + 0.012, rimH, -L * 0.5 + 0.006, 0, H - rimH * 0.5, boxMat);
    addBox(root, 0.022, W + 0.012, rimH, L * 0.5 - 0.006, 0, H - rimH * 0.5, boxMat);
    // Label holder placard on front
    addBox(root, Math.min(0.14, L * 0.35), 0.004, Math.min(0.08, H * 0.32), 0, W * 0.5 + 0.002, H * 0.56, makeMat(0xf8fafc, 0.05, 0.7), false);

    mountAnchor = new THREE.Group();
    mountAnchor.position.set(0, 0, t);
    root.add(mountAnchor);
  } else if (templateId === 'env_pallet') {
    const L = Math.max(0.6, Number(p.lengthMm ?? 1200) / 1000);
    const W = Math.max(0.6, Number(p.widthMm ?? 1000) / 1000);
    const H = Math.max(0.1, Number(p.heightMm ?? 150) / 1000);
    for (const sy of [-W * 0.42, 0, W * 0.42]) {
      addBox(root, L, 0.09, H - 0.026, 0, sy, (H - 0.026) * 0.5, palletWood);
    }
    for (let i = 0; i < 7; i++) {
      const sx = -L * 0.45 + (i / 6) * L * 0.9;
      addBox(root, L * 0.11, W, 0.026, sx, 0, H - 0.013, palletWood);
    }
    mountAnchor = new THREE.Group();
    mountAnchor.position.set(0, 0, H);
    root.add(mountAnchor);
  } else if (templateId === 'env_array_tray') {
    const L = Math.max(0.2, Number(p.lengthMm ?? 520) / 1000);
    const W = Math.max(0.2, Number(p.widthMm ?? 360) / 1000);
    const rows = Math.max(1, Math.min(12, Math.round(Number(p.rows ?? 4))));
    const cols = Math.max(1, Math.min(16, Math.round(Number(p.cols ?? 6))));
    const trayH = 0.028;

    addBox(root, L, W, trayH, 0, 0, trayH * 0.5, darkSteel);
    const cellW = (L * 0.86) / cols;
    const cellH = (W * 0.86) / rows;
    const slotMat = makeMat(0x34d399, 0.35, 0.35);
    const pocketMat = makeMat(0x1e293b, 0.25, 0.6);

    for (let r = 0; r < rows; r++) {
      for (let c = 0; c < cols; c++) {
        const cx = -L * 0.43 + (c + 0.5) * cellW;
        const cy = -W * 0.43 + (r + 0.5) * cellH;
        const pk = addBox(root, cellW * 0.82, cellH * 0.82, 0.008, cx, cy, trayH + 0.004, pocketMat, false);
        const sl = addCylZ(root, Math.min(cellW, cellH) * 0.16, Math.min(cellW, cellH) * 0.16, 0.001, cx, cy, trayH + 0.0085, slotMat, 12);
        pk.userData.isNonCollidableVisual = true;
        sl.userData.isNonCollidableVisual = true;
      }
    }
    mountAnchor = new THREE.Group();
    mountAnchor.position.set(0, 0, trayH + 0.008);
    root.add(mountAnchor);
    meta.slotCount = rows * cols;
  }

  // ==================== ⑤ MACHINES, CONVEYORS, PHOTO-SENSOR & CABINETS ====================
  else if (templateId === 'env_conveyor') {
    const conveyorStyle = String(p.conveyorStyle || 'flat_belt');
    const isRoller = conveyorStyle === 'roller';
    const beltColor = String(p.beltColor || 'black');
    const beltColorMap = {
      blue: makeMat(0x1d5fa7, 0.08, 0.62),
      green: makeMat(0x1f7a4f, 0.08, 0.65),
      black: makeMat(0x1e222a, 0.08, 0.70),
      gray: makeMat(0x6b7280, 0.08, 0.66),
      white: makeMat(0xeef2f6, 0.05, 0.58),
    };
    const beltMat = beltColorMap[beltColor] || beltColorMap.black;
    const beltStripeMat = beltColor === 'white' ? makeMat(0x334155, 0.25, 0.55) : safetyYellow;
    const speedMMin = Math.max(1, Number(p.speedMMin ?? 12));
    const W = Math.max(0.25, Number(p.widthMm ?? 600) / 1000);
    const H = Math.max(0.0, Number(p.heightMm ?? 750) / 1000);
    const deckThick = H < 0.08 ? 0.036 : 0.085;
    const beltZ = Math.max(deckThick + 0.012, H);
    const pathInfo = buildConveyorPath(p);
    const pts = pathInfo.points;
    const obstacleBoxes = [];
    const beltStripes = [];
    const rollerMeshes = [];

    let legAccum = 0;
    const legSpacing = 1.25;
    const guardH = 0.034;
    const guardW = 0.024;
    const guardOffY = W * 0.5 + 0.028;

    let runStartIdx = 0;
    const flushObstacleRun = (startI, endI) => {
      if (endI <= startI) return;
      const a = pts[startI];
      const b = pts[endI];
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const runLen = Math.hypot(dx, dy);
      if (runLen < 1e-4) return;
      const yaw = Math.atan2(dy, dx);
      const mx = (a.x + b.x) * 0.5;
      const my = (a.y + b.y) * 0.5;
      obstacleBoxes.push({
        cx: mx,
        cy: my,
        cz: beltZ * 0.5,
        sx: runLen + 0.025,
        sy: W + 0.08,
        sz: beltZ,
        yawRad: yaw,
      });
      const sinY = Math.sin(yaw);
      const cosY = Math.cos(yaw);
      for (const sideSign of [-1, 1]) {
        const ly = sideSign * guardOffY;
        obstacleBoxes.push({
          cx: mx - sinY * ly,
          cy: my + cosY * ly,
          cz: beltZ + guardH * 0.5,
          sx: runLen + 0.02,
          sy: guardW,
          sz: guardH,
          yawRad: yaw,
        });
      }
    };

    let prevYaw = null;
    const rollerMat = makeMat(0xcbd5e1, 0.86, 0.22);
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1];
      const b = pts[i];
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const segLen = Math.hypot(dx, dy);
      if (segLen < 1e-4) continue;
      const yaw = Math.atan2(dy, dx);
      const mx = (a.x + b.x) * 0.5;
      const my = (a.y + b.y) * 0.5;

      const slice = new THREE.Group();
      slice.position.set(mx, my, 0);
      slice.rotation.z = yaw;

      if (isRoller) {
        // Side channel rails only (hollow roller bed between side rails!)
        const sideBeamH = Math.max(0.065, deckThick);
        addBox(slice, segLen + 0.024, 0.036, sideBeamH, 0, -(W * 0.5 + 0.018), beltZ - sideBeamH * 0.5, aluMat);
        addBox(slice, segLen + 0.024, 0.036, sideBeamH, 0, (W * 0.5 + 0.018), beltZ - sideBeamH * 0.5, aluMat);
        addBox(slice, segLen + 0.02, guardW, guardH, 0, -guardOffY, beltZ + guardH * 0.5, aluMat, false);
        addBox(slice, segLen + 0.02, guardW, guardH, 0, guardOffY, beltZ + guardH * 0.5, aluMat, false);
      } else {
        // Continuous flat PVC/PU industrial belt + silver aluminum deck + side guard rails
        addBox(slice, segLen + 0.025, W + 0.08, deckThick, 0, 0, beltZ - 0.012 - deckThick * 0.5, aluMat);
        addBox(slice, segLen + 0.02, W, 0.022, 0, 0, beltZ - 0.011, beltMat);
        addBox(slice, segLen + 0.02, guardW, guardH, 0, -guardOffY, beltZ + guardH * 0.5, aluMat, false);
        addBox(slice, segLen + 0.02, guardW, guardH, 0, guardOffY, beltZ + guardH * 0.5, aluMat, false);
      }

      legAccum += segLen;
      const legH = beltZ - 0.012 - deckThick;
      if (legH > 0.02 && (i === 1 || i === pts.length - 1 || legAccum >= legSpacing)) {
        legAccum = 0;
        addBox(slice, 0.048, 0.048, legH, 0, -W * 0.48, legH * 0.5, aluMat);
        addBox(slice, 0.048, 0.048, legH, 0, W * 0.48, legH * 0.5, aluMat);
        // Crossbar between legs
        addBox(slice, 0.036, W * 0.96, 0.036, 0, 0, Math.min(0.22, legH * 0.32), aluMat);
      }

      root.add(slice);

      if (prevYaw !== null && Math.abs(Math.atan2(Math.sin(yaw - prevYaw), Math.cos(yaw - prevYaw))) > 0.018) {
        flushObstacleRun(runStartIdx, i - 1);
        runStartIdx = i - 1;
      }
      prevYaw = yaw;
    }
    flushObstacleRun(runStartIdx, pts.length - 1);

    // Side drive motor unit near start of conveyor
    if (pts.length >= 2) {
      const p0 = pts[0];
      const motorGrp = new THREE.Group();
      motorGrp.position.set(p0.x, p0.y, Math.max(0.12, beltZ - 0.10));
      motorGrp.rotation.z = p0.heading;
      addBox(motorGrp, 0.24, 0.16, 0.16, 0.12, -(W * 0.5 + 0.12), 0, bluePanel);
      root.add(motorGrp);
    }

    const totalPathLen = Math.max(0.5, pathInfo.totalLength || 1.0);
    if (isRoller) {
      // Dense array of galvanized steel rollers sampled evenly along pathInfo
      const rollerRadius = 0.025;
      const rollerPitch = 0.088;
      const rollerCount = Math.max(6, Math.min(120, Math.round(totalPathLen / rollerPitch)));
      const rollerGeo = new THREE.CylinderGeometry(rollerRadius, rollerRadius, W - 0.01, 14);
      for (let ri = 0; ri < rollerCount; ri++) {
        const frac = (ri + 0.5) / rollerCount;
        const sp = sampleConveyorPath(pathInfo, frac);
        const holder = new THREE.Group();
        holder.position.set(sp.x, sp.y, beltZ - rollerRadius);
        holder.rotation.z = sp.heading;
        const rMesh = new THREE.Mesh(rollerGeo, rollerMat);
        rMesh.castShadow = false;
        rMesh.receiveShadow = true;
        holder.add(rMesh);
        // Yellow rotation-indicator stripe on roller surface
        const mark = new THREE.Mesh(new THREE.BoxGeometry(0.008, W * 0.25, 0.003), safetyYellow);
        mark.position.set(0, 0, rollerRadius + 0.0005);
        rMesh.add(mark);
        root.add(holder);
        rollerMeshes.push(rMesh);
      }
    } else {
      // Animated flat belt direction stripes sampled uniformly along pathInfo
      const stripeCount = Math.max(4, Math.min(28, Math.round(totalPathLen / 0.52)));
      for (let si = 0; si < stripeCount; si++) {
        const frac = (si + 0.5) / stripeCount;
        const sp = sampleConveyorPath(pathInfo, frac);
        const stripe = new THREE.Mesh(new THREE.BoxGeometry(0.028, W * 0.52, 0.0008), beltStripeMat);
        stripe.position.set(sp.x, sp.y, beltZ + 0.0004);
        stripe.rotation.z = sp.heading;
        stripe.userData.isNonCollidableVisual = true;
        stripe.userData.baseFrac = frac;
        root.add(stripe);
        beltStripes.push(stripe);
      }
    }

    const progress01 = Math.max(0, Math.min(1, Number(p.workstationProgress ?? 50) / 100));
    const anchorPose = sampleConveyorPath(pathInfo, progress01);

    const sensorGroup = new THREE.Group();
    sensorGroup.name = 'conveyor_arrival_sensor';
    sensorGroup.position.set(anchorPose.x, anchorPose.y, beltZ);
    sensorGroup.rotation.z = anchorPose.heading;
    const postH = 0.092;
    for (const sideSign of [-1, 1]) {
      const post = addBox(sensorGroup, 0.020, 0.024, postH, 0, sideSign * (W * 0.5 + 0.044), postH * 0.5, darkSteel, false);
      post.userData.isNonCollidableVisual = true;
    }
    const sensorBeamMat = new THREE.MeshBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.72, depthWrite: false });
    const sensorBeam = new THREE.Mesh(new THREE.CylinderGeometry(0.0026, 0.0026, W + 0.075, 8), sensorBeamMat);
    sensorBeam.position.set(0, 0, 0.045);
    sensorBeam.userData.isNonCollidableVisual = true;
    sensorGroup.add(sensorBeam);

    const sensorLampMat = new THREE.MeshStandardMaterial({
      color: 0x34d399,
      emissive: 0x10b981,
      emissiveIntensity: 0.9,
      roughness: 0.3,
    });
    const sensorLamp = new THREE.Mesh(new THREE.SphereGeometry(0.011, 12, 10), sensorLampMat);
    sensorLamp.position.set(0, W * 0.5 + 0.044, postH + 0.012);
    sensorLamp.userData.isNonCollidableVisual = true;
    sensorGroup.add(sensorLamp);
    root.add(sensorGroup);

    mountAnchor = new THREE.Group();
    mountAnchor.name = 'conveyor_workstation_anchor';
    mountAnchor.position.set(anchorPose.x, anchorPose.y, beltZ);
    mountAnchor.rotation.z = anchorPose.heading;
    mountAnchor.add(new THREE.AxesHelper(0.18));
    root.add(mountAnchor);

    meta.conveyorPath = pathInfo;
    meta.beltZ = beltZ;
    meta.conveyorStyle = conveyorStyle;
    meta.beltColor = beltColor;
    meta.speedMMin = speedMMin;
    meta.obstacleBoxes = obstacleBoxes;
    meta.beltStripes = beltStripes;
    meta.rollerMeshes = rollerMeshes;
    meta.sensorGroup = sensorGroup;
    meta.sensorBeam = sensorBeam;
    meta.sensorLamp = sensorLamp;
    meta.beltScrollFrac = 0;
  } else if (templateId === 'env_photo_sensor') {
    // Independent Photoelectric Arrival Sensor Module (through-beam / retro-reflective / diffuse)
    const sType = String(p.sensorType || 'through_beam');
    const spanM = Math.max(0.15, Math.min(3.2, Number(p.spanMm ?? 720) / 1000));
    const mountH = Math.max(0.10, Math.min(2.0, Number(p.mountHeightMm ?? 820) / 1000));
    const triggered = Number(p.triggered ?? 0) >= 0.5;
    const beamMap = { red: 0xef4444, green: 0x22c55e, amber: 0xf59e0b };
    const beamHex = triggered ? 0xf59e0b : (beamMap[String(p.beamColor || 'red')] || 0xef4444);

    const ledMats = [];
    const buildSensorPost = (yPos, mode) => {
      // Heavy bolted base + silver aluminum T-slot mounting post + adjustable L-bracket
      addBox(root, 0.09, 0.09, 0.012, 0, yPos, 0.006, darkSteel);
      addBox(root, 0.028, 0.028, mountH + 0.06, 0, yPos, (mountH + 0.06) * 0.5, aluMat);
      const dir = yPos <= 0 ? 1 : -1;
      addBox(root, 0.042, 0.048, 0.014, 0, yPos + dir * 0.02, mountH - 0.022, midSteel);

      if (mode === 'reflector') {
        // Prismatic cat's-eye retro-reflector board
        addBox(root, 0.056, 0.014, 0.068, 0, yPos + dir * 0.036, mountH, darkSteel);
        addBox(root, 0.046, 0.006, 0.056, 0, yPos + dir * 0.044, mountH, makeMat(0xf8fafc, 0.75, 0.14));
      } else {
        // Industrial photoelectric emitter / receiver / diffuse head (Keyence/Omron style)
        addBox(root, 0.036, 0.048, 0.058, 0, yPos + dir * 0.032, mountH, darkSteel);
        addBox(root, 0.038, 0.024, 0.014, 0, yPos + dir * 0.036, mountH + 0.014, bluePanel);
        // Optical glass lens facing across span
        addCylZ(root, 0.010, 0.010, 0.008, 0, yPos + dir * 0.056, mountH - 0.004, makeMat(0x0f172a, 0.9, 0.1), 16);
        // Top status LED dome (green ready / orange triggered)
        const ledColor = triggered ? 0xf97316 : 0x22c55e;
        const ledMat = new THREE.MeshStandardMaterial({ color: ledColor, emissive: ledColor, emissiveIntensity: 1.6, roughness: 0.2 });
        ledMats.push(ledMat);
        addCylZ(root, 0.007, 0.007, 0.010, 0, yPos + dir * 0.032, mountH + 0.034, ledMat, 12);
      }
    };

    if (sType === 'through_beam') {
      buildSensorPost(-spanM * 0.5, 'emitter');
      buildSensorPost(spanM * 0.5, 'receiver');
    } else if (sType === 'retro_reflective') {
      buildSensorPost(-spanM * 0.5, 'emitter');
      buildSensorPost(spanM * 0.5, 'reflector');
    } else {
      buildSensorPost(-spanM * 0.5, 'emitter');
    }

    // Optical detection beam (shortened to midpoint when workpiece triggers/blocks it!)
    const idleBeamHex = beamMap[String(p.beamColor || 'red')] || 0xef4444;
    const fullBeamLen = Math.max(0.08, spanM - 0.10);
    const beamMat = new THREE.MeshBasicMaterial({ color: beamHex, transparent: true, opacity: triggered ? 0.92 : 0.68, depthWrite: false });
    const beamMesh = markToolVisualOnly(new THREE.Mesh(
      new THREE.CylinderGeometry(0.0035, 0.0035, fullBeamLen, 10),
      beamMat
    ));
    beamMesh.position.set(0, 0, mountH - 0.004);
    root.add(beamMesh);

    const hitDot = markToolVisualOnly(new THREE.Mesh(
      new THREE.SphereGeometry(0.014, 14, 10),
      new THREE.MeshBasicMaterial({ color: 0xf97316 })
    ));
    hitDot.position.set(0, 0, mountH - 0.004);
    hitDot.visible = triggered;
    root.add(hitDot);

    const applySensorTrigger = (on) => {
      const trig = Boolean(on);
      const frac = trig ? 0.48 : 1.0;
      beamMesh.scale.set(1, frac, 1);
      beamMesh.position.y = trig ? (-spanM * 0.5 + 0.055 + fullBeamLen * frac * 0.5) : 0;
      beamMat.color.setHex(trig ? 0xf59e0b : idleBeamHex);
      beamMat.opacity = trig ? 0.95 : 0.68;
      hitDot.visible = trig;
      hitDot.position.y = beamMesh.position.y + fullBeamLen * frac * 0.5;
      const lc = trig ? 0xf97316 : 0x22c55e;
      for (const lm of ledMats) {
        lm.color.setHex(lc);
        lm.emissive.setHex(lc);
        lm.emissiveIntensity = trig ? 2.4 : 1.4;
      }
    };
    applySensorTrigger(triggered);
    meta.sensorApi = { setTriggered: applySensorTrigger };
  } else if (templateId === 'env_control_cabinet') {
    const W = Math.max(0.40, Number(p.widthMm ?? 680) / 1000);
    const D = Math.max(0.35, Number(p.depthMm ?? 600) / 1000);
    const H = Math.max(0.60, Number(p.heightMm ?? 1400) / 1000);
    const cabMat = resolveSolidColorMat(p.cabinetColor || 'silver_gray', silverGrayMat);
    const doorMat = resolveSolidColorMat(p.cabinetColor || 'silver_gray', silverGrayMat);

    // Dark plinth base + main cabinet body + recessed front door panel (NO teach pendant hanger!)
    const plinthH = Math.min(0.10, H * 0.08);
    addBox(root, W * 0.96, D * 0.94, plinthH, 0, 0, plinthH * 0.5, darkSteel);
    const bodyH = H - plinthH;
    addBox(root, W, D, bodyH, 0, 0, plinthH + bodyH * 0.5, cabMat);
    addBox(root, W * 0.90, 0.018, bodyH * 0.90, 0, D * 0.5 + 0.009, plinthH + bodyH * 0.5, doorMat);
    // Door seam gasket & vertical handle lock
    addBox(root, 0.022, 0.028, 0.14, W * 0.38, D * 0.5 + 0.024, plinthH + bodyH * 0.52, darkSteel);
    // Top ventilation louver slats
    for (let i = 0; i < 4; i++) {
      addBox(root, W * 0.42, 0.008, 0.012, -W * 0.16, D * 0.5 + 0.020, plinthH + bodyH * 0.86 - i * 0.024, darkSteel, false);
    }
    // Rotary main power disconnect switch (red/yellow) & HMI indicator screen
    addBox(root, 0.068, 0.012, 0.068, W * 0.28, D * 0.5 + 0.022, plinthH + bodyH * 0.80, safetyYellow, false);
    addBox(root, 0.036, 0.022, 0.014, W * 0.28, D * 0.5 + 0.032, plinthH + bodyH * 0.80, makeMat(0xef4444, 0.3, 0.35), false);
    addBox(root, W * 0.38, 0.010, Math.min(0.18, bodyH * 0.16), -W * 0.14, D * 0.5 + 0.021, plinthH + bodyH * 0.66, makeMat(0x0f172a, 0.2, 0.25), false);
  } else if (templateId === 'env_standalone_hanger') {
    // Independent Multi-Form Industrial Hanger / Stand Module
    const hStyle = String(p.hangerStyle || 'floor_pedestal');
    const H = Math.max(0.40, Math.min(2.4, Number(p.heightMm ?? 1250) / 1000));
    const armL = Math.max(0.15, Math.min(1.1, Number(p.armLengthMm ?? 420) / 1000));
    const bodyMat = resolveSolidColorMat(p.bodyColor || 'silver_gray', silverGrayMat);

    const buildCradleHead = (parent, x, y, z) => {
      const head = new THREE.Group();
      head.position.set(x, y, z);
      // Angled ergonomic mounting cradle + dual tool/device hooks + cable coil peg
      const plate = addBox(head, 0.24, 0.016, 0.18, 0, 0, 0, darkSteel);
      plate.rotation.x = -0.32;
      addBox(head, 0.22, 0.05, 0.012, 0, 0.03, -0.075, bodyMat);
      addBox(head, 0.016, 0.055, 0.06, -0.095, 0.03, -0.055, bodyMat);
      addBox(head, 0.016, 0.055, 0.06, 0.095, 0.03, -0.055, bodyMat);
      addCylZ(head, 0.012, 0.012, 0.09, 0, -0.05, -0.06, aluMat, 12);
      parent.add(head);
    };

    if (hStyle === 'floor_pedestal') {
      // Weighted circular/square baseplate + upright column + ergonomic dual-hook head
      addCylZ(root, 0.22, 0.24, 0.028, 0, 0, 0.014, darkSteel, 28);
      addCylZ(root, 0.032, 0.038, H - 0.14, 0, 0, (H - 0.14) * 0.5 + 0.028, bodyMat, 20);
      addBox(root, 0.042, armL * 0.55, 0.042, 0, armL * 0.24, H - 0.10, aluMat);
      buildCradleHead(root, 0, armL * 0.52, H - 0.06);
    } else if (hStyle === 'swing_arm') {
      // Heavy floor post + rotary knuckle + long horizontal swing boom + vertical drop cradle
      addBox(root, 0.34, 0.34, 0.026, 0, 0, 0.013, darkSteel);
      addBox(root, 0.075, 0.075, H, 0, 0, H * 0.5, bodyMat);
      addCylZ(root, 0.048, 0.048, 0.11, 0, 0, H - 0.06, darkSteel, 20);
      addBox(root, 0.052, armL, 0.052, 0, armL * 0.5, H - 0.06, aluMat);
      addBox(root, 0.036, 0.036, 0.20, 0, armL, H - 0.16, darkSteel);
      buildCradleHead(root, 0, armL + 0.02, H - 0.24);
    } else if (hStyle === 'wall_rail') {
      // Wall/extrusion side-mounted T-slot plate + cantilevered bracket + cradle
      addBox(root, 0.16, 0.018, 0.28, 0, 0, H, darkSteel);
      addBox(root, 0.046, armL, 0.046, 0, armL * 0.5, H, aluMat);
      buildCradleHead(root, 0, armL, H + 0.02);
    } else {
      // Mobile 4-caster caddy stand with dual columns & accessory tray
      const bw = 0.54;
      const bd = 0.46;
      const wheelZ = 0.035;
      for (const sx of [-1, 1]) {
        for (const sy of [-1, 1]) {
          addCylZ(root, 0.035, 0.035, 0.026, sx * (bw * 0.44), sy * (bd * 0.44), wheelZ, hazardBlack, 16);
        }
      }
      addBox(root, bw, 0.045, 0.045, 0, -bd * 0.44, 0.09, bodyMat);
      addBox(root, bw, 0.045, 0.045, 0, bd * 0.44, 0.09, bodyMat);
      addBox(root, 0.045, bd, 0.045, -bw * 0.44, 0, 0.09, bodyMat);
      addBox(root, 0.045, bd, 0.045, bw * 0.44, 0, 0.09, bodyMat);
      addBox(root, 0.042, 0.042, H - 0.14, -bw * 0.34, 0, (H - 0.14) * 0.5 + 0.11, aluMat);
      addBox(root, 0.042, 0.042, H - 0.14, bw * 0.34, 0, (H - 0.14) * 0.5 + 0.11, aluMat);
      addBox(root, bw * 0.80, 0.042, 0.042, 0, 0, H - 0.04, aluMat);
      // Mid accessory tray
      addBox(root, bw * 0.78, Math.min(0.36, armL * 0.75), 0.022, 0, 0.04, H * 0.55, bodyMat);
      buildCradleHead(root, 0, 0.06, H - 0.04);
    }
  }

  // ==================== ⑥ SAFETY PERIMETER (Real Industrial Morphology + Relaxed Limits + Line E-Stop) ====================
  else if (templateId === 'env_safety_fence') {
    const L = Math.max(0.4, Number(p.lengthMm ?? 2400) / 1000);
    const H = Math.max(0.8, Number(p.heightMm ?? 2000) / 1000);
    const panelStyle = String(p.panelStyle || 'wire_mesh');
    const hasDoor = Number(p.hasDoor ?? 1) >= 0.5;
    const doorOpenRad = Math.max(0, Math.min(110, Number(p.doorOpenDeg ?? 0))) * DEG2RAD;
    const postCount = Math.max(2, Math.ceil(L / 1.25) + 1);
    const postH = H;
    const clearBot = 0.14;

    // Bolted steel floor anchor plates + yellow structural posts + black weather caps
    for (let i = 0; i < postCount; i++) {
      const px = -L * 0.5 + (i / (postCount - 1)) * L;
      addBox(root, 0.14, 0.14, 0.014, px, 0, 0.007, darkSteel);
      addBox(root, 0.060, 0.060, postH, px, 0, postH * 0.5, safetyYellow);
      addBox(root, 0.066, 0.066, 0.016, px, 0, postH + 0.008, hazardBlack);
    }

    const buildFenceSection = (parent, xStart, xEnd, isDoorLeaf = false) => {
      const segW = Math.max(0.1, xEnd - xStart);
      const cx = (xStart + xEnd) * 0.5;
      const panelH = Math.max(0.4, H - clearBot - 0.06);
      const cz = clearBot + panelH * 0.5;

      // Perimeter welded black steel frame around panel
      const frameT = 0.028;
      addBox(parent, segW, frameT, frameT, cx, 0, clearBot + frameT * 0.5, hazardBlack);
      addBox(parent, segW, frameT, frameT, cx, 0, clearBot + panelH - frameT * 0.5, hazardBlack);
      addBox(parent, frameT, frameT, panelH, xStart + frameT * 0.5, 0, cz, hazardBlack);
      addBox(parent, frameT, frameT, panelH, xEnd - frameT * 0.5, 0, cz, hazardBlack);

      if (panelStyle === 'polycarbonate') {
        const pc = new THREE.Mesh(
          new THREE.PlaneGeometry(segW - frameT * 2, panelH - frameT * 2),
          new THREE.MeshStandardMaterial({ color: 0x93c5fd, transparent: true, opacity: 0.24, roughness: 0.18, side: THREE.DoubleSide, depthWrite: false })
        );
        pc.rotation.x = Math.PI / 2;
        pc.position.set(cx, 0, cz);
        parent.add(pc);
      } else {
        let meshBotZ = clearBot + frameT;
        if (panelStyle === 'hybrid') {
          const kickH = panelH * 0.42;
          addBox(parent, segW - frameT * 2, 0.012, kickH, cx, 0, clearBot + frameT + kickH * 0.5, darkSteel);
          meshBotZ = clearBot + frameT + kickH;
        }
        const meshTopZ = clearBot + panelH - frameT;
        const mH = Math.max(0.1, meshTopZ - meshBotZ);
        // Real 3D welded steel wire grid bars (much clearer than flat wireframe!)
        const wireMat = makeMat(0x1f2937, 0.65, 0.45);
        const hCount = Math.max(4, Math.min(18, Math.round(mH / 0.14)));
        const vCount = Math.max(3, Math.min(20, Math.round(segW / 0.14)));
        for (let hi = 1; hi < hCount; hi++) {
          const wz = meshBotZ + (hi / hCount) * mH;
          addBox(parent, segW - frameT * 2, 0.006, 0.006, cx, 0, wz, wireMat, false);
        }
        for (let vi = 1; vi < vCount; vi++) {
          const wx = xStart + frameT + (vi / vCount) * (segW - frameT * 2);
          addBox(parent, 0.006, 0.006, mH, wx, 0, meshBotZ + mH * 0.5, wireMat, false);
        }
      }

      if (isDoorLeaf) {
        // Ergonomic door handle + red/yellow safety interlock switch + warning placard
        addBox(parent, 0.03, 0.065, 0.18, xEnd - 0.08, 0.032, Math.min(H - 0.3, 1.05), aluMat);
        addBox(parent, 0.06, 0.055, 0.15, xEnd - 0.03, 0.035, Math.min(H - 0.25, 1.28), makeMat(0xef4444, 0.3, 0.35));
        addBox(parent, 0.22, 0.008, 0.14, cx, 0.018, Math.min(H - 0.25, 1.48), safetyYellow, false);
      }
    };

    const doorBayIdx = hasDoor ? Math.floor((postCount - 1) / 2) : -1;
    for (let i = 0; i < postCount - 1; i++) {
      const x0 = -L * 0.5 + (i / (postCount - 1)) * L + 0.032;
      const x1 = -L * 0.5 + ((i + 1) / (postCount - 1)) * L - 0.032;
      if (i === doorBayIdx) {
        // Hinged safety door pivots cleanly around x0
        const doorPivot = new THREE.Group();
        doorPivot.position.set(x0, 0, 0);
        doorPivot.rotation.z = doorOpenRad;
        buildFenceSection(doorPivot, 0, x1 - x0, true);
        root.add(doorPivot);
      } else {
        buildFenceSection(root, x0, x1, false);
      }
    }
  } else if (templateId === 'env_light_curtain') {
    const spanM = Math.max(0.2, Number(p.spanMm ?? 1400) / 1000);
    const H = Math.max(0.3, Number(p.heightMm ?? 1600) / 1000);
    const clearBot = Math.max(0, Math.min(H - 0.2, Number(p.baseClearanceMm ?? 180) / 1000));
    const optH = Math.max(0.18, H - clearBot - 0.08);

    const buildColumn = (xPos, faceSign) => {
      // Heavy bolted protective floor baseplate + yellow C-channel guard column
      addBox(root, 0.16, 0.16, 0.016, xPos, 0, 0.008, darkSteel);
      addBox(root, 0.085, 0.095, H, xPos, 0, H * 0.5, safetyYellow);
      // Recessed black optical transceiver profile facing inward
      addBox(root, 0.032, 0.044, optH, xPos + faceSign * 0.032, 0, clearBot + optH * 0.5, hazardBlack);
      // Discrete circular IR optical emitter/receiver lenses
      const lensCount = Math.max(4, Math.min(20, Math.round(optH / 0.11)));
      const lensMat = makeMat(0x0f172a, 0.9, 0.1);
      for (let i = 0; i < lensCount; i++) {
        const lz = clearBot + 0.04 + (i / Math.max(1, lensCount - 1)) * (optH - 0.08);
        addBox(root, 0.006, 0.014, 0.014, xPos + faceSign * 0.050, 0, lz, lensMat, false);
      }
      // Top M12 end cap + glowing green safety-ok status dome
      addBox(root, 0.090, 0.100, 0.024, xPos, 0, H + 0.012, hazardBlack);
      addCylZ(root, 0.022, 0.026, 0.032, xPos, 0, H + 0.038, new THREE.MeshStandardMaterial({
        color: 0x22c55e,
        emissive: 0x22c55e,
        emissiveIntensity: 1.3,
        roughness: 0.25,
      }), 16);
    };

    buildColumn(-spanM * 0.5, 1);
    buildColumn(spanM * 0.5, -1);

    const curtain = markToolVisualOnly(new THREE.Mesh(
      new THREE.PlaneGeometry(Math.max(0.05, spanM - 0.10), optH),
      new THREE.MeshBasicMaterial({
        color: 0xef4444,
        transparent: true,
        opacity: 0.16,
        side: THREE.DoubleSide,
        depthWrite: false,
      })
    ));
    curtain.name = 'light_curtain_optical_plane_vfx';
    curtain.rotation.x = Math.PI / 2;
    curtain.position.set(0, 0, clearBot + optH * 0.5);
    root.add(curtain);

    const beamCount = Math.max(4, Math.min(18, Math.round(optH / 0.13)));
    for (let i = 0; i < beamCount; i++) {
      const bz = clearBot + 0.04 + (i / Math.max(1, beamCount - 1)) * (optH - 0.08);
      const lineGeo = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(-spanM * 0.5 + 0.045, 0, bz),
        new THREE.Vector3(spanM * 0.5 - 0.045, 0, bz),
      ]);
      root.add(markToolVisualOnly(new THREE.Line(lineGeo, new THREE.LineBasicMaterial({ color: 0xf87171, transparent: true, opacity: 0.72 }))));
    }
  } else if (templateId === 'env_laser_scanner') {
    const rStop = Math.max(0.2, Number(p.stopRadiusMm ?? 1500) / 1000);
    const rWarn = Math.max(rStop + 0.15, Number(p.warnRadiusMm ?? 2800) / 1000);
    const fovRad = Math.max(60, Math.min(300, Number(p.fovDeg ?? 270))) * DEG2RAD;
    const mountZ = Math.max(0, Number(p.mountHeightMm ?? 150) / 1000);

    // Optional protective mounting pedestal when mountHeightMm > 0
    if (mountZ > 0.02) {
      addBox(root, 0.18, 0.18, 0.014, 0, 0, 0.007, darkSteel);
      addBox(root, 0.085, 0.085, mountZ, 0, 0, mountZ * 0.5, darkSteel);
    }
    // Authentic SICK/Keyence-style safety laser scanner housing
    const scanBaseZ = mountZ;
    addBox(root, 0.115, 0.115, 0.088, 0, 0, scanBaseZ + 0.044, safetyYellow);
    // Curved dark smoked 275-deg optical mirror window
    addCylZ(root, 0.056, 0.058, 0.056, 0, 0, scanBaseZ + 0.114, makeMat(0x090d16, 0.9, 0.12), 28);
    // Yellow protective overhang top hood + front status display strip
    addBox(root, 0.118, 0.118, 0.022, 0, 0, scanBaseZ + 0.152, safetyYellow);
    addBox(root, 0.010, 0.068, 0.032, 0.059, 0, scanBaseZ + 0.046, hazardBlack, false);
    addBox(root, 0.012, 0.050, 0.008, 0.060, 0, scanBaseZ + 0.052, new THREE.MeshStandardMaterial({ color: 0x22c55e, emissive: 0x22c55e, emissiveIntensity: 1.5 }), false);

    const scanPlaneZ = scanBaseZ + 0.114;
    const startAngle = -fovRad * 0.5;
    const stopSector = markToolVisualOnly(new THREE.Mesh(
      new THREE.CircleGeometry(rStop, 48, startAngle, fovRad),
      new THREE.MeshBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0.22, side: THREE.DoubleSide, depthWrite: false })
    ));
    stopSector.name = 'laser_scanner_stop_zone_vfx';
    stopSector.position.z = scanPlaneZ;
    const warnSector = markToolVisualOnly(new THREE.Mesh(
      new THREE.RingGeometry(rStop, rWarn, 48, 1, startAngle, fovRad),
      new THREE.MeshBasicMaterial({ color: 0xfacc15, transparent: true, opacity: 0.16, side: THREE.DoubleSide, depthWrite: false })
    ));
    warnSector.name = 'laser_scanner_warn_zone_vfx';
    warnSector.position.z = scanPlaneZ - 0.003;
    root.add(stopSector, warnSector);

    // Crisp arc perimeter outlines for both stop & warn fields
    for (const [rad, hex] of [[rStop, 0xf87171], [rWarn, 0xfde047]]) {
      const arcPts = [new THREE.Vector3(0, 0, scanPlaneZ + 0.002)];
      for (let i = 0; i <= 40; i++) {
        const a = startAngle + (i / 40) * fovRad;
        arcPts.push(new THREE.Vector3(Math.cos(a) * rad, Math.sin(a) * rad, scanPlaneZ + 0.002));
      }
      arcPts.push(new THREE.Vector3(0, 0, scanPlaneZ + 0.002));
      root.add(markToolVisualOnly(new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(arcPts),
        new THREE.LineBasicMaterial({ color: hex, transparent: true, opacity: 0.78 })
      )));
    }
  } else if (templateId === 'env_tower_lamp') {
    const H = Math.max(0.3, Number(p.heightMm ?? 1750) / 1000);
    const mountStyle = String(p.mountStyle || 'floor_post');
    const activeColor = String(p.activeColor || 'green');
    const buzzerOn = Number(p.buzzerOn ?? 1) >= 0.5;
    const stackH = 0.24 + (buzzerOn ? 0.045 : 0);
    const poleH = Math.max(0.06, H - stackH - 0.04);

    if (mountStyle === 'short_bracket') {
      addCylZ(root, 0.055, 0.062, 0.018, 0, 0, 0.009, darkSteel, 24);
    } else {
      addCylZ(root, 0.13, 0.15, 0.022, 0, 0, 0.011, darkSteel, 28);
      addCylZ(root, 0.045, 0.058, 0.045, 0, 0, 0.040, midSteel, 20);
    }
    // Chrome/silver mast + black modular electronics base collar
    addCylZ(root, 0.016, 0.018, poleH, 0, 0, poleH * 0.5 + 0.022, aluMat, 20);
    const stackBaseZ = poleH + 0.022;
    addCylZ(root, 0.042, 0.038, 0.042, 0, 0, stackBaseZ + 0.021, hazardBlack, 24);

    // Modular Fresnel lens tiers with metallic separator rings + live Andon API
    const tiers = [
      { key: 'green', hex: 0x22c55e, z: stackBaseZ + 0.072 },
      { key: 'yellow', hex: 0xeab308, z: stackBaseZ + 0.138 },
      { key: 'red', hex: 0xef4444, z: stackBaseZ + 0.204 },
    ];
    const tierMats = {};
    for (const lp of tiers) {
      const lit = activeColor === lp.key;
      const mat = new THREE.MeshStandardMaterial({
        color: lp.hex,
        emissive: lp.hex,
        emissiveIntensity: lit ? 2.2 : 0.08,
        transparent: true,
        opacity: lit ? 0.96 : 0.55,
        roughness: 0.2,
        metalness: 0.08,
      });
      tierMats[lp.key] = mat;
      addCylZ(root, 0.040, 0.040, 0.058, 0, 0, lp.z, mat, 28);
      addCylZ(root, 0.042, 0.042, 0.007, 0, 0, lp.z + 0.032, aluMat, 28);
    }
    // Top buzzer sounder cap or dome cap
    const topCapZ = stackBaseZ + 0.238;
    const buzzerRingMat = new THREE.MeshStandardMaterial({
      color: 0xfacc15,
      emissive: 0xfacc15,
      emissiveIntensity: 0.0,
      roughness: 0.35,
      metalness: 0.2,
    });
    if (buzzerOn) {
      addCylZ(root, 0.040, 0.042, 0.044, 0, 0, topCapZ + 0.022, hazardBlack, 24);
      addCylZ(root, 0.043, 0.043, 0.008, 0, 0, topCapZ + 0.022, buzzerRingMat, 24);
    } else {
      addCylZ(root, 0.036, 0.042, 0.020, 0, 0, topCapZ + 0.010, hazardBlack, 24);
    }
    const lampApi = {
      setState(colorKey = 'green', pulse01 = 1.0) {
        const intensity = 0.6 + 2.2 * Math.max(0, Math.min(1, Number(pulse01) || 0));
        for (const [k, m] of Object.entries(tierMats)) {
          const isLit = k === colorKey;
          m.emissiveIntensity = isLit ? intensity : 0.06;
          m.opacity = isLit ? 0.98 : 0.50;
        }
        buzzerRingMat.emissiveIntensity = (colorKey === 'yellow' || colorKey === 'red') ? intensity * 0.7 : 0.0;
      },
    };
    root.userData.lampApi = lampApi;
    meta.lampApi = lampApi;
  } else if (templateId === 'env_line_estop') {
    // Production Line Emergency Stop Module (pedestal box / pull-cord switch / wall box)
    const mStyle = String(p.mountStyle || 'pedestal_box');
    const H = Math.max(0.5, Math.min(2.0, Number(p.heightMm ?? 1050) / 1000));
    const spanM = Math.max(0.5, Math.min(10.5, Number(p.spanMm ?? 3000) / 1000));
    const triggered = Number(p.triggered ?? 0) >= 0.5;
    const redMat = makeMat(0xdc2626, 0.28, 0.30, triggered ? { emissive: 0xef4444, emissiveIntensity: 0.9 } : {});
    const greenLampMat = new THREE.MeshStandardMaterial({
      color: triggered ? 0xef4444 : 0x22c55e,
      emissive: triggered ? 0xef4444 : 0x22c55e,
      emissiveIntensity: 1.6,
      roughness: 0.2,
    });

    const addEstopHead = (parent, x, y, z, faceY = false) => {
      const grp = new THREE.Group();
      grp.position.set(x, y, z);
      if (faceY) grp.rotation.x = -Math.PI / 2;
      // Yellow IP65 E-stop shroud + black collar + depressed/raised red mushroom button
      addBox(grp, 0.115, 0.115, 0.075, 0, 0, 0, safetyYellow);
      addCylZ(grp, 0.042, 0.044, 0.016, 0, 0, 0.042, hazardBlack, 24);
      const pushDrop = triggered ? 0.012 : 0;
      addCylZ(grp, 0.014, 0.014, 0.028, 0, 0, 0.056 - pushDrop, aluMat, 16);
      addCylZ(grp, 0.036, 0.030, 0.022, 0, 0, 0.072 - pushDrop, redMat, 28);
      // Reset blue button + status pilot light
      addCylZ(grp, 0.010, 0.010, 0.012, -0.034, -0.034, 0.042, bluePanel, 14);
      addCylZ(grp, 0.009, 0.009, 0.012, 0.034, -0.034, 0.042, greenLampMat, 14);
      parent.add(grp);
    };

    if (mStyle === 'pedestal_box') {
      // Heavy bolted pedestal + yellow/silver column + tilted ergonomic E-stop console box
      addBox(root, 0.24, 0.24, 0.018, 0, 0, 0.009, darkSteel);
      addBox(root, 0.075, 0.075, H - 0.08, 0, 0, (H - 0.08) * 0.5 + 0.018, safetyYellow);
      addBox(root, 0.082, 0.082, 0.10, 0, 0, H * 0.35, hazardBlack);
      const tiltHead = new THREE.Group();
      tiltHead.position.set(0, 0.02, H - 0.03);
      tiltHead.rotation.x = 0.42;
      addEstopHead(tiltHead, 0, 0, 0, false);
      root.add(tiltHead);
    } else if (mStyle === 'pull_cord') {
      // Twin line posts + tensioned red emergency pull-wire rope + switch box + spring tensioner
      const halfSpan = spanM * 0.5;
      for (const sx of [-halfSpan, halfSpan]) {
        addBox(root, 0.16, 0.16, 0.016, sx, 0, 0.008, darkSteel);
        addBox(root, 0.055, 0.055, H + 0.12, sx, 0, (H + 0.12) * 0.5, safetyYellow);
      }
      // Pull-cord emergency switch head at -X end + blue reset lever + tension spring at +X end
      addBox(root, 0.14, 0.09, 0.12, -halfSpan + 0.08, 0.04, H, safetyYellow);
      addCylZ(root, 0.026, 0.024, 0.022, -halfSpan + 0.08, 0.04, H + 0.07, redMat, 20);
      addBox(root, 0.024, 0.030, 0.055, -halfSpan + 0.08, 0.095, H, bluePanel);
      // Red steel pull-wire rope spanning between posts (sags slightly if triggered)
      const ropePts = [
        new THREE.Vector3(-halfSpan + 0.15, 0.04, H),
        new THREE.Vector3(0, 0.04, triggered ? H - 0.09 : H),
        new THREE.Vector3(halfSpan - 0.05, 0.04, H),
      ];
      const rope = new THREE.Mesh(
        new THREE.TubeGeometry(new THREE.CatmullRomCurve3(ropePts), 24, 0.006, 8, false),
        redMat
      );
      root.add(rope);
      // Tension indicator flags along rope
      const flagCount = Math.max(1, Math.min(8, Math.floor(spanM / 1.0)));
      for (let fi = 1; fi <= flagCount; fi++) {
        const fx = -halfSpan + (fi / (flagCount + 1)) * spanM;
        addBox(root, 0.05, 0.008, 0.065, fx, 0.04, (triggered ? H - 0.05 : H) - 0.036, safetyYellow, false);
      }
    } else {
      // Compact wall/profile-mounted E-stop box
      addBox(root, 0.15, 0.016, 0.15, 0, 0, H, darkSteel);
      addEstopHead(root, 0, 0.045, H, true);
    }
  } else if (templateId === 'env_gate_cut_deburr_station') {
    // Integrated Pneumatic Gate-Cutting & Precision Deburring Fixture Table + Built-in Ionizer Curtain
    const L = Math.max(0.5, Math.min(1.4, Number(p.lengthMm ?? 780) / 1000));
    const W = Math.max(0.42, Math.min(1.1, Number(p.widthMm ?? 620) / 1000));
    const H = Math.max(0.6, Math.min(1.1, Number(p.heightMm ?? 820) / 1000));
    const hasScrapBin = Number(p.hasScrapBin ?? 1) >= 0.5;
    const prof = 0.045;

    const esdGreen = makeMat(0x166534, 0.18, 0.52);
    const pomWhite = makeMat(0xf8fafc, 0.10, 0.30);
    const redClamp = makeMat(0xdc2626, 0.32, 0.34);
    const scrapRed = makeMat(0xb91c1c, 0.22, 0.45);
    const bladeSteel = makeMat(0xe2e8f0, 0.90, 0.18);
    const goldMat = makeMat(0xf59e0b, 0.72, 0.28);
    const pcClear = new THREE.MeshPhysicalMaterial({
      color: 0xdbeafe,
      transparent: true,
      opacity: 0.22,
      roughness: 0.12,
      side: THREE.DoubleSide,
    });

    // 1. Heavy aluminum extrusion frame & ESD green benchtop
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        addBox(root, prof, prof, H - 0.025, sx * (L * 0.5 - prof * 0.5), sy * (W * 0.5 - prof * 0.5), (H - 0.025) * 0.5, aluMat);
      }
    }
    // Lower horizontal tie beams & shelf for scrap bin
    const shelfZ = 0.22;
    addBox(root, L - prof, prof, prof, 0, W * 0.5 - prof * 0.5, shelfZ, aluMat);
    addBox(root, L - prof, prof, prof, 0, -W * 0.5 + prof * 0.5, shelfZ, aluMat);
    addBox(root, L - 0.08, W - 0.08, 0.016, 0, 0, shelfZ + 0.022, silverGrayMat);
    // Benchtop with recessed center drop-chute slot
    addBox(root, L, W * 0.36, 0.024, 0, W * 0.32, H - 0.012, esdGreen);
    addBox(root, L, W * 0.36, 0.024, 0, -W * 0.32, H - 0.012, esdGreen);
    addBox(root, L * 0.34, W * 0.28, 0.024, -L * 0.33, 0, H - 0.012, esdGreen);
    addBox(root, L * 0.34, W * 0.28, 0.024, L * 0.33, 0, H - 0.012, esdGreen);

    // 2. Machined fixture subplate & anti-scratch white POM contoured nesting blocks
    const plateZ = H + 0.010;
    addBox(root, 0.42, 0.32, 0.018, 0, 0, plateZ, silverGrayMat);
    // Center drop chute collar
    addBox(root, 0.17, 0.044, 0.022, 0, 0, plateZ + 0.002, hazardBlack);
    // 4 White POM anti-scratch optical nesting cradles (left & right cavities at y = ±0.036)
    const nestTopZ = H + 0.042;
    for (const sy of [-1, 1]) {
      for (const sx of [-0.072, 0.072]) {
        addBox(root, 0.056, 0.036, 0.024, sx, sy * 0.040, H + 0.030, pomWhite);
        // Side guide pins (non-optical outer edges)
        addCylZ(root, 0.004, 0.004, 0.018, sx, sy * 0.062, H + 0.046, aluMat, 10);
      }
    }

    // 3. Dual pneumatic vertical downward toggle clamps (animated via fixtureApi.setClampPct)
    const clampMovers = [];
    for (const sx of [-0.145, 0.145]) {
      // Rear vertical clamp post & air cylinder body
      addBox(root, 0.036, 0.042, 0.16, sx, -0.115, H + 0.095, darkSteel);
      addCylZ(root, 0.018, 0.018, 0.088, sx, -0.115, H + 0.195, aluMat, 16);
      const mover = new THREE.Group();
      mover.position.set(sx, -0.055, H + 0.115);
      addBox(mover, 0.022, 0.135, 0.016, 0, 0.020, 0, redClamp);
      // Dual soft white POM contact pads pressing on outer clamp ears
      addCylZ(mover, 0.008, 0.008, 0.028, 0, 0.018, -0.020, pomWhite, 12);
      addCylZ(mover, 0.008, 0.008, 0.028, 0, 0.092, -0.020, pomWhite, 12);
      root.add(mover);
      clampMovers.push(mover);
    }

    // 4. Dual-side integrated gate-cutter & precision deburring blade carriages (animated via fixtureApi.setCutPct)
    const cutCarriages = [];
    for (const sx of [-1, 1]) {
      // Linear guide rail base
      addBox(root, 0.055, 0.24, 0.020, sx * 0.175, 0, H + 0.028, darkSteel);
      const car = new THREE.Group();
      car.position.set(sx * 0.125, 0, H + 0.052);
      addBox(car, 0.048, 0.072, 0.038, 0, 0, 0, bluePanel);
      // Twin precision flush-cut & micro-deburr rotary blades aimed at gate lines (y = ±0.020)
      addBox(car, 0.052, 0.010, 0.006, -sx * 0.032, 0.018, -0.004, bladeSteel);
      addBox(car, 0.052, 0.010, 0.006, -sx * 0.032, -0.018, -0.004, bladeSteel);
      addCylZ(car, 0.012, 0.012, 0.016, -sx * 0.016, 0, 0.024, goldMat, 14);
      root.add(car);
      cutCarriages.push({ grp: car, signX: sx });
    }

    // Cutting spark / deburr indicator glow (non-collidable VFX)
    const cutGlowMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.78 });
    const cutGlow = markToolVisualOnly(new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.052, 0.014), cutGlowMat));
    cutGlow.position.set(0, 0, H + 0.050);
    cutGlow.visible = false;
    root.add(cutGlow);

    // 5. Rear-mounted overhead ionizing air curtain bar + inspection LED (offset to -Y rear so robot top access is 100% clear)
    const archH = 0.44;
    for (const sx of [-L * 0.42, L * 0.42]) {
      addBox(root, 0.034, 0.034, archH, sx, -W * 0.42, H + archH * 0.5, safetyYellow);
    }
    addBox(root, L * 0.88, 0.042, 0.038, 0, -W * 0.42, H + archH, safetyYellow);
    // Angled ionizing air bar pointing diagonally forward-down toward nest
    const ionBar = new THREE.Group();
    ionBar.position.set(0, -W * 0.34, H + archH - 0.02);
    ionBar.rotation.x = 0.52;
    addBox(ionBar, 0.34, 0.034, 0.032, 0, 0, 0, bluePanel);
    const ionCurtainMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.28,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const ionCurtain = markToolVisualOnly(new THREE.Mesh(new THREE.PlaneGeometry(0.32, 0.42), ionCurtainMat));
    ionCurtain.position.set(0, 0, -0.22);
    ionCurtain.rotation.x = Math.PI / 2;
    ionCurtain.visible = false;
    ionBar.add(ionCurtain);
    root.add(ionBar);

    // Rear protective clear PC splash screen (strictly on -Y back, leaves +Y/top open for robots)
    const rearGlass = new THREE.Mesh(new THREE.BoxGeometry(L * 0.82, 0.008, archH * 0.82), pcClear);
    rearGlass.position.set(0, -W * 0.44, H + archH * 0.44);
    rearGlass.userData.physicalRole = 'solid';
    root.add(rearGlass);

    // Status LED strip on top beam
    const statusLedMat = new THREE.MeshStandardMaterial({
      color: 0x22c55e,
      emissive: 0x22c55e,
      emissiveIntensity: 1.2,
      roughness: 0.25,
    });
    const statusLed = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.016, 0.014), statusLedMat);
    statusLed.position.set(0, -W * 0.39, H + archH + 0.022);
    root.add(statusLed);

    // 6. Red runner-scrap collection bin underneath chute
    const scrapBinZ = shelfZ + 0.032;
    if (hasScrapBin) {
      const bL = 0.34, bW = 0.25, bH = 0.22, t = 0.010;
      addBox(root, bL, bW, t, 0, 0, scrapBinZ + t * 0.5, scrapRed);
      addBox(root, bL, t, bH, 0, bW * 0.5 - t * 0.5, scrapBinZ + bH * 0.5, scrapRed);
      addBox(root, bL, t, bH, 0, -bW * 0.5 + t * 0.5, scrapBinZ + bH * 0.5, scrapRed);
      addBox(root, t, bW, bH, bL * 0.5 - t * 0.5, 0, scrapBinZ + bH * 0.5, scrapRed);
      addBox(root, t, bW, bH, -bL * 0.5 + t * 0.5, 0, scrapBinZ + bH * 0.5, scrapRed);
    }

    const fixtureApi = {
      nestLocalZ: nestTopZ,
      scrapDropLocalPos: [0, 0, scrapBinZ + 0.05],
      setClampPct(pct) {
        const c = Math.max(0, Math.min(1, Number(pct) || 0));
        for (const m of clampMovers) {
          m.position.z = H + 0.115 - c * 0.042;
        }
      },
      setCutPct(pct) {
        const c = Math.max(0, Math.min(1, Number(pct) || 0));
        for (const item of cutCarriages) {
          item.grp.position.x = item.signX * (0.125 - c * 0.042);
        }
        cutGlow.visible = c > 0.15 && c < 0.96;
        if (c > 0.05 && c < 0.98) {
          statusLedMat.color.setHex(0xf59e0b);
          statusLedMat.emissive.setHex(0xf59e0b);
        } else {
          statusLedMat.color.setHex(0x22c55e);
          statusLedMat.emissive.setHex(0x22c55e);
        }
      },
      setIonizerOn(on) {
        const active = Boolean(on);
        ionCurtain.visible = active;
        if (active) {
          statusLedMat.color.setHex(0x38bdf8);
          statusLedMat.emissive.setHex(0x38bdf8);
        }
      },
    };
    fixtureApi.setClampPct(Number(p.clampPct ?? 0) / 100);
    fixtureApi.setCutPct(Number(p.cutPct ?? 0) / 100);
    fixtureApi.setIonizerOn(Number(p.ionizerOn ?? 0) >= 0.5);

    mountAnchor = new THREE.Group();
    mountAnchor.position.set(0, 0, nestTopZ);
    root.add(mountAnchor);
    root.userData.fixtureApi = fixtureApi;
    meta.fixtureApi = fixtureApi;
  } else if (templateId === 'env_part_flip_station') {
    // 180-deg Pneumatic Anti-Scratch Turnover / Flip Cradle Station
    const L = Math.max(0.24, Math.min(0.7, Number(p.lengthMm ?? 380) / 1000));
    const W = Math.max(0.22, Math.min(0.6, Number(p.widthMm ?? 340) / 1000));
    const H = Math.max(0.55, Math.min(1.15, Number(p.heightMm ?? 820) / 1000));
    const pomWhite = makeMat(0xf8fafc, 0.10, 0.30);

    // Compact pedestal frame
    addBox(root, L, W, 0.020, 0, 0, 0.010, darkSteel);
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        addBox(root, 0.036, 0.036, H - 0.09, sx * (L * 0.42), sy * (W * 0.40), (H - 0.09) * 0.5 + 0.02, aluMat);
      }
    }
    addBox(root, L, W, 0.018, 0, 0, H - 0.075, silverGrayMat);

    // Twin pillow blocks + rotary pneumatic actuator on -X side
    for (const sx of [-L * 0.36, L * 0.36]) {
      addBox(root, 0.032, 0.064, 0.095, sx, 0, H - 0.020, darkSteel);
    }
    addCylZ(root, 0.036, 0.036, 0.058, -L * 0.46, 0, H + 0.005, bluePanel, 20);

    // Rotating 180-deg POM V-cradle pivot around X axis at Z = H + 0.005
    const pivot = new THREE.Group();
    pivot.position.set(0, 0, H + 0.005);
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.011, L * 0.80, 14), aluMat);
    shaft.rotation.z = Math.PI / 2;
    shaft.castShadow = true;
    shaft.userData.physicalRole = 'solid';
    pivot.add(shaft);
    // White POM anti-scratch cradle rails
    addBox(pivot, L * 0.64, 0.14, 0.014, 0, 0, 0.014, pomWhite);
    addBox(pivot, L * 0.64, 0.014, 0.028, 0, 0.068, 0.026, pomWhite);
    addBox(pivot, L * 0.64, 0.014, 0.028, 0, -0.068, 0.026, pomWhite);

    const cradleAnchor = new THREE.Group();
    cradleAnchor.position.set(0, 0, 0.024);
    pivot.add(cradleAnchor);
    root.add(pivot);

    const flipApi = {
      nestLocalZ: H + 0.029,
      cradleAnchor,
      setFlipDeg(deg) {
        const d = Math.max(0, Math.min(180, Number(deg) || 0));
        pivot.rotation.x = (d * Math.PI) / 180;
      },
    };
    flipApi.setFlipDeg(Number(p.flipDeg ?? 0));

    mountAnchor = cradleAnchor;
    root.userData.flipApi = flipApi;
    meta.flipApi = flipApi;
  } else if (templateId === 'env_foam_sheet_magazine') {
    // EPE Pearl-Cotton Foam Separator Sheet Stack Magazine (for EU 600x400 boxes)
    const L = Math.max(0.36, Math.min(0.9, Number(p.lengthMm ?? 620) / 1000));
    const W = Math.max(0.26, Math.min(0.7, Number(p.widthMm ?? 420) / 1000));
    const H = Math.max(0.4, Math.min(1.05, Number(p.heightMm ?? 780) / 1000));
    const initCount = Math.max(1, Math.min(40, Math.round(Number(p.sheetCount ?? 18))));
    const sheetThick = 0.0055;
    const sheetL = L - 0.065;
    const sheetW = W - 0.065;
    const foamMat = makeMat(0xf8fafc, 0.02, 0.88);

    // Stand frame
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        addBox(root, 0.04, 0.04, H, sx * (L * 0.5 - 0.02), sy * (W * 0.5 - 0.02), H * 0.5, aluMat);
      }
    }
    addBox(root, L, W, 0.020, 0, 0, H - 0.010, silverGrayMat);
    // 4 Corner alignment guide posts (with tapered yellow lead-in tips)
    const guideH = 0.24;
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        const gx = sx * (sheetL * 0.5 + 0.012);
        const gy = sy * (sheetW * 0.5 + 0.012);
        addCylZ(root, 0.008, 0.008, guideH, gx, gy, H + guideH * 0.5, aluMat, 12);
        addCylZ(root, 0.003, 0.009, 0.022, gx, gy, H + guideH + 0.011, safetyYellow, 12);
      }
    }

    // Dynamic EPE foam stack block (scales cleanly with remaining sheetCount)
    const foamStack = new THREE.Mesh(new THREE.BoxGeometry(sheetL, sheetW, 1.0), foamMat);
    foamStack.castShadow = true;
    foamStack.receiveShadow = true;
    foamStack.userData.physicalRole = 'solid';
    root.add(foamStack);

    // Layered visual crease lines on stack edges
    const stackLinesMat = new THREE.MeshBasicMaterial({ color: 0xcbd5e1, wireframe: true, transparent: true, opacity: 0.35 });
    const stackLines = markToolVisualOnly(new THREE.Mesh(new THREE.BoxGeometry(sheetL + 0.002, sheetW + 0.002, 1.0, 1, 1, 8), stackLinesMat));
    root.add(stackLines);

    let currentCount = initCount;
    const magazineApi = {
      sheetL,
      sheetW,
      sheetThick,
      setSheetCount(n) {
        currentCount = Math.max(0, Math.min(40, Math.round(Number(n) || 0)));
        const hStack = Math.max(0.004, currentCount * sheetThick);
        foamStack.visible = currentCount > 0;
        stackLines.visible = currentCount > 0;
        foamStack.scale.z = hStack;
        foamStack.position.set(0, 0, H + hStack * 0.5);
        stackLines.scale.z = hStack;
        stackLines.position.set(0, 0, H + hStack * 0.5);
      },
      getSheetCount() {
        return currentCount;
      },
      getTopLocalZ() {
        return H + Math.max(0.004, currentCount * sheetThick);
      },
    };
    magazineApi.setSheetCount(initCount);

    mountAnchor = new THREE.Group();
    mountAnchor.position.set(0, 0, magazineApi.getTopLocalZ());
    root.add(mountAnchor);
    root.userData.magazineApi = magazineApi;
    meta.magazineApi = magazineApi;
  } else if (templateId === 'env_vision_tunnel_arch') {
    // Overhead Mixed-Line Transparent Optical Vision Inspection Arch (Polarized + Darkfield Backlight)
    const spanW = Math.max(0.42, Math.min(1.4, Number(p.spanWidthMm ?? 760) / 1000));
    const depth = Math.max(0.26, Math.min(0.9, Number(p.depthMm ?? 420) / 1000));
    const H = Math.max(1.1, Math.min(2.2, Number(p.heightMm ?? 1520) / 1000));
    const beltH = Math.max(0.5, Math.min(1.1, Number(p.beltHeightMm ?? 780) / 1000));
    const prof = 0.045;

    // Straddling aluminum gantry columns & crossbeam (straddles along Y, conveyor runs along X)
    for (const sy of [-1, 1]) {
      addBox(root, prof, prof, H, 0, sy * (spanW * 0.5), H * 0.5, aluMat);
      addBox(root, 0.14, 0.12, 0.016, 0, sy * (spanW * 0.5), 0.008, darkSteel);
    }
    addBox(root, prof, spanW + prof, prof, 0, 0, H - prof * 0.5, aluMat);

    // Matte black anti-glare vision hood + industrial GigE camera + coaxial polarized LED ring
    const camZ = H - 0.11;
    addBox(root, depth, spanW - 0.06, 0.022, 0, 0, H - 0.055, hazardBlack);
    addBox(root, 0.072, 0.072, 0.10, 0, 0, camZ, darkSteel);
    addCylZ(root, 0.024, 0.020, 0.042, 0, 0, camZ - 0.068, bluePanel, 20);
    // Dual tilted polarized LED light bars
    for (const sx of [-0.14, 0.14]) {
      const bar = new THREE.Mesh(new THREE.BoxGeometry(0.036, spanW * 0.72, 0.026), aluMat);
      bar.position.set(sx, 0, camZ - 0.065);
      bar.rotation.y = sx > 0 ? 0.35 : -0.35;
      root.add(bar);
    }

    // Non-collidable Cyan FOV Frustum & Strobe Scan Plane
    const fovH = Math.max(0.25, (camZ - 0.09) - beltH);
    const fovMat = new THREE.MeshBasicMaterial({
      color: 0x06b6d4,
      transparent: true,
      opacity: 0.14,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const fovCone = markToolVisualOnly(new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.28, fovH, 4, 1, true), fovMat));
    fovCone.rotation.x = Math.PI / 2;
    fovCone.rotation.z = Math.PI / 4;
    fovCone.position.set(0, 0, beltH + fovH * 0.5);
    root.add(fovCone);

    const scanRectMat = new THREE.MeshBasicMaterial({
      color: 0x22d3ee,
      transparent: true,
      opacity: 0.22,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const scanRect = markToolVisualOnly(new THREE.Mesh(new THREE.PlaneGeometry(0.38, spanW * 0.72), scanRectMat));
    scanRect.position.set(0, 0, beltH + 0.008);
    root.add(scanRect);

    const visionApi = {
      setStrobe(level) {
        const s = Math.max(0, Math.min(1, Number(level) || 0));
        fovMat.opacity = 0.10 + s * 0.26;
        scanRectMat.opacity = 0.16 + s * 0.42;
      },
    };
    visionApi.setStrobe(Number(p.strobeActive ?? 0));
    root.userData.visionApi = visionApi;
    meta.visionApi = visionApi;
  } else if (templateId === 'env_transparent_vision_stage') {
    // Transparent Quartz Double-Sided Fixed Vision Inspection Stage (Bottom Upward Camera + Coaxial Backlight)
    const L = Math.max(0.26, Math.min(0.60, Number(p.lengthMm ?? 360) / 1000));
    const W = Math.max(0.24, Math.min(0.50, Number(p.widthMm ?? 320) / 1000));
    const H = Math.max(0.50, Math.min(1.10, Number(p.heightMm ?? 780) / 1000));
    const glassOpacity = Math.max(0.18, Math.min(0.65, Number(p.glassOpacityPct ?? 34) / 100));
    const initStrobe = Math.max(0, Math.min(1, Number(p.bottomStrobePct ?? 0) / 100));
    const pomWhite = makeMat(0xf8fafc, 0.10, 0.30);

    // 4 corner anodized dark aluminum legs + lower cross-braces (open optical center)
    const legOffX = L * 0.5 - 0.022;
    const legOffY = W * 0.5 - 0.022;
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        addBox(root, 0.036, 0.036, H - 0.016, sx * legOffX, sy * legOffY, (H - 0.016) * 0.5, darkSteel);
      }
    }
    addBox(root, L - 0.044, 0.024, 0.024, 0, -legOffY, 0.14, darkSteel);
    addBox(root, L - 0.044, 0.024, 0.024, 0, legOffY, 0.14, darkSteel);
    addBox(root, 0.024, W - 0.044, 0.024, -legOffX, 0, 0.14, darkSteel);
    addBox(root, 0.024, W - 0.044, 0.024, legOffX, 0, 0.14, darkSteel);

    // Top perimeter frame (z = H - 0.016 .. H) with open central window ((L - 0.06) x (W - 0.06))
    addBox(root, L, 0.030, 0.016, 0, -(W * 0.5 - 0.015), H - 0.008, darkSteel);
    addBox(root, L, 0.030, 0.016, 0, W * 0.5 - 0.015, H - 0.008, darkSteel);
    addBox(root, 0.030, W - 0.06, 0.016, -(L * 0.5 - 0.015), 0, H - 0.008, darkSteel);
    addBox(root, 0.030, W - 0.06, 0.016, L * 0.5 - 0.015, 0, H - 0.008, darkSteel);

    // High-transmittance optical quartz glass plate
    const quartzMat = new THREE.MeshStandardMaterial({
      color: 0xdbeafe,
      transparent: true,
      opacity: glassOpacity,
      roughness: 0.06,
      metalness: 0.05,
    });
    const quartzPlate = new THREE.Mesh(new THREE.BoxGeometry(L - 0.04, W - 0.04, 0.010), quartzMat);
    quartzPlate.position.set(0, 0, H - 0.002);
    quartzPlate.receiveShadow = true;
    root.add(quartzPlate);

    // 4 tiny low-profile white POM corner guides (6 mm tall at z = H + 0.003)
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        addBox(root, 0.016, 0.016, 0.006, sx * (L * 0.5 - 0.055), sy * (W * 0.5 - 0.055), H + 0.003, pomWhite, false);
      }
    }

    const stageAnchor = new THREE.Group();
    stageAnchor.name = 'vision_stage_anchor';
    stageAnchor.position.set(0, 0, H + 0.006);
    root.add(stageAnchor);

    // Lower cross-bridge + Bottom Fixed Camera pointing UP (+Z) at (0, 0, H - 0.28)
    addBox(root, 0.034, W - 0.04, 0.024, 0, 0, H - 0.328, aluMat);
    addBox(root, 0.056, 0.056, 0.072, 0, 0, H - 0.28, darkSteel);
    addCylZ(root, 0.018, 0.020, 0.036, 0, 0, H - 0.226, silverGrayMat, 20);
    addCylZ(root, 0.015, 0.015, 0.006, 0, 0, H - 0.205, makeMat(0x0f172a, 0.9, 0.1), 20);

    const bottomRingMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.25,
      side: THREE.DoubleSide,
    });
    const bottomRing = markToolVisualOnly(new THREE.Mesh(new THREE.RingGeometry(0.022, 0.038, 28), bottomRingMat));
    bottomRing.position.set(0, 0, H - 0.203);
    root.add(bottomRing);

    // Upward translucent cyan FOV scan cone (H - 0.20 -> H - 0.008), marked visual-only
    const coneH = 0.192;
    const coneTopR = Math.min(L, W) * 0.36;
    const bottomFovMat = new THREE.MeshBasicMaterial({
      color: 0x06b6d4,
      transparent: true,
      opacity: 0.08,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const bottomFovCone = markToolVisualOnly(new THREE.Mesh(
      new THREE.CylinderGeometry(coneTopR, 0.024, coneH, 24, 1, true),
      bottomFovMat
    ));
    bottomFovCone.rotation.x = Math.PI / 2;
    bottomFovCone.position.set(0, 0, H - 0.20 + coneH * 0.5);
    root.add(bottomFovCone);

    // Perimeter status LED bezel (idle / scanning / ok / ng)
    const statusLedMat = new THREE.MeshStandardMaterial({
      color: 0x3b82f6,
      emissive: 0x3b82f6,
      emissiveIntensity: 0.4,
      roughness: 0.25,
    });
    const ledGroup = new THREE.Group();
    const addLedBar = (sx, sy, x, y) => {
      const m = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, 0.004), statusLedMat);
      m.position.set(x, y, H + 0.001);
      ledGroup.add(m);
    };
    addLedBar(L - 0.02, 0.006, 0, -(W * 0.5 - 0.015));
    addLedBar(L - 0.02, 0.006, 0, W * 0.5 - 0.015);
    addLedBar(0.006, W - 0.02, -(L * 0.5 - 0.015), 0);
    addLedBar(0.006, W - 0.02, L * 0.5 - 0.015, 0);
    root.add(markToolVisualOnly(ledGroup));

    const visionStageApi = {
      nestLocalZ: H + 0.006,
      stageAnchor,
      setBottomStrobe(level) {
        const s = Math.max(0, Math.min(1, Number(level) || 0));
        bottomRingMat.opacity = 0.22 + s * 0.72;
        bottomFovMat.opacity = 0.06 + s * 0.28;
      },
      setInspectResult(state) {
        const st = String(state || 'idle');
        const map = {
          idle: [0x64748b, 0.35],
          scanning: [0x06b6d4, 1.8],
          ok: [0x10b981, 2.0],
          ng: [0xef4444, 2.2],
        };
        const [hex, intensity] = map[st] || map.idle;
        statusLedMat.color.setHex(hex);
        statusLedMat.emissive.setHex(hex);
        statusLedMat.emissiveIntensity = intensity;
      },
    };
    visionStageApi.setBottomStrobe(initStrobe);
    visionStageApi.setInspectResult('idle');

    mountAnchor = stageAnchor;
    root.userData.visionStageApi = visionStageApi;
    meta.visionStageApi = visionStageApi;
  } else if (templateId === 'env_ng_scrap_bin') {
    // Hollow Industrial Crimson-Red NG Scrap Collection Bin
    const L = Math.max(0.18, Math.min(0.60, Number(p.lengthMm ?? 300) / 1000));
    const W = Math.max(0.18, Math.min(0.60, Number(p.widthMm ?? 260) / 1000));
    const H = Math.max(0.25, Math.min(1.00, Number(p.heightMm ?? 620) / 1000));
    const binColorMap = {
      red: makeMat(0xdc2626, 0.32, 0.44),
      dark_red: makeMat(0x991b1b, 0.36, 0.46),
      orange: makeMat(0xea580c, 0.30, 0.44),
    };
    const binMat = binColorMap[String(p.binColor || 'red')] || binColorMap.red;
    const t = 0.014;
    const floorZ = 0.073;
    const wallBaseZ = 0.066;
    const wallH = H - wallBaseZ;

    // 4 short leveling feet + hollow base floor + 4 separate wall slabs
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        addCylZ(root, 0.018, 0.022, 0.066, sx * (L * 0.5 - 0.028), sy * (W * 0.5 - 0.028), 0.033, darkSteel, 12);
      }
    }
    addBox(root, L, W, t, 0, 0, floorZ, binMat);
    addBox(root, L, t, wallH, 0, -(W * 0.5 - t * 0.5), wallBaseZ + wallH * 0.5, binMat);
    addBox(root, L, t, wallH, 0, W * 0.5 - t * 0.5, wallBaseZ + wallH * 0.5, binMat);
    addBox(root, t, W - t * 2, wallH, -(L * 0.5 - t * 0.5), 0, wallBaseZ + wallH * 0.5, binMat);
    addBox(root, t, W - t * 2, wallH, L * 0.5 - t * 0.5, 0, wallBaseZ + wallH * 0.5, binMat);

    // Black/yellow hazard rim trim
    addBox(root, L + 0.012, 0.018, 0.018, 0, -(W * 0.5 - 0.004), H - 0.009, safetyYellow);
    addBox(root, L + 0.012, 0.018, 0.018, 0, W * 0.5 - 0.004, H - 0.009, hazardBlack);
    addBox(root, 0.018, W + 0.012, 0.018, -(L * 0.5 - 0.004), 0, H - 0.009, hazardBlack);
    addBox(root, 0.018, W + 0.012, 0.018, L * 0.5 - 0.004, 0, H - 0.009, safetyYellow);

    // Rear corner NG red beacon LED (visual-only)
    const ngLedMat = new THREE.MeshStandardMaterial({
      color: 0xef4444,
      emissive: 0xef4444,
      emissiveIntensity: 0.45,
      roughness: 0.25,
    });
    const ngBeacon = markToolVisualOnly(new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.016, 0.030, 16), ngLedMat));
    ngBeacon.rotation.x = Math.PI / 2;
    ngBeacon.position.set(L * 0.5 - 0.025, W * 0.5 - 0.025, H + 0.015);
    root.add(ngBeacon);

    const scrapGroup = new THREE.Group();
    scrapGroup.name = 'ng_bin_scrap_group';
    scrapGroup.position.set(0, 0, 0.12);
    markToolVisualOnly(scrapGroup);
    root.add(scrapGroup);

    const ngBinApi = {
      rimLocalZ: H,
      dropLocalZ: H + 0.04,
      pileLocalZ: 0.16,
      scrapGroup,
      setNgFlash(active) {
        const on = Boolean(active);
        ngLedMat.emissiveIntensity = on ? 2.6 : 0.45;
      },
    };
    mountAnchor = scrapGroup;
    root.userData.ngBinApi = ngBinApi;
    meta.ngBinApi = ngBinApi;
  } else if (templateId === 'env_station_belt_camera') {
    // Cross-Belt High-Speed Real-Time Vision Positioning Portal Gantry
    const spanW = Math.max(0.56, Math.min(1.20, Number(p.spanWidthMm ?? 760) / 1000));
    const H = Math.max(1.15, Math.min(1.90, Number(p.heightMm ?? 1380) / 1000));
    const beltH = Math.max(0.50, Math.min(1.10, Number(p.beltHeightMm ?? 780) / 1000));
    const initStrobe = Math.max(0, Math.min(1, Number(p.strobeActive ?? 0)));
    const prof = 0.042;

    // Two vertical aluminum posts straddling outside the belt (y = ±spanW/2) + crossbeam at z = H
    for (const sy of [-1, 1]) {
      addBox(root, prof, prof, H, 0, sy * (spanW * 0.5), H * 0.5, aluMat);
      addBox(root, 0.12, 0.10, 0.014, 0, sy * (spanW * 0.5), 0.007, darkSteel);
    }
    addBox(root, prof, spanW + prof, prof, 0, 0, H - prof * 0.5, aluMat);

    // Center overhead high-speed CMOS camera + dual angled linear white LED bars
    const camZ = H - 0.08;
    addBox(root, 0.064, 0.064, 0.080, 0, 0, camZ, darkSteel);
    addCylZ(root, 0.020, 0.018, 0.032, 0, 0, camZ - 0.056, bluePanel, 20);
    for (const sx of [-0.11, 0.11]) {
      const bar = new THREE.Mesh(new THREE.BoxGeometry(0.030, spanW * 0.64, 0.022), aluMat);
      bar.position.set(sx, 0, camZ - 0.02);
      bar.rotation.y = sx > 0 ? 0.36 : -0.36;
      bar.castShadow = true;
      root.add(bar);
    }

    // Top status beacon (visual-only)
    const beaconMat = new THREE.MeshStandardMaterial({
      color: 0x3b82f6,
      emissive: 0x3b82f6,
      emissiveIntensity: 0.6,
      roughness: 0.25,
    });
    const beacon = markToolVisualOnly(new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.020, 0.038, 16), beaconMat));
    beacon.rotation.x = Math.PI / 2;
    beacon.position.set(0, 0, H + 0.019);
    root.add(beacon);

    // Downward translucent laser scan fan / FOV frustum + projected belt scan line (visual-only)
    const fovGroup = new THREE.Group();
    fovGroup.name = 'belt_cam_fov_vfx';
    const fovTopZ = H - 0.11;
    const fovBotZ = beltH + 0.015;
    const fovH = Math.max(0.18, fovTopZ - fovBotZ);
    const fanMat = new THREE.MeshBasicMaterial({
      color: 0x06b6d4,
      transparent: true,
      opacity: 0.10,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const fanCone = new THREE.Mesh(new THREE.CylinderGeometry(0.028, 0.24, fovH, 4, 1, true), fanMat);
    fanCone.rotation.x = Math.PI / 2;
    fanCone.rotation.z = Math.PI / 4;
    fanCone.position.set(0, 0, fovBotZ + fovH * 0.5);
    fovGroup.add(fanCone);

    const scanLineMat = new THREE.MeshBasicMaterial({
      color: 0x22d3ee,
      transparent: true,
      opacity: 0.22,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const scanLine = new THREE.Mesh(new THREE.PlaneGeometry(0.018, spanW * 0.68), scanLineMat);
    scanLine.position.set(0, 0, fovBotZ + 0.002);
    fovGroup.add(scanLine);
    root.add(markToolVisualOnly(fovGroup));

    const beltCamApi = {
      setScanState(mode = 'idle', strobeLevel = 1) {
        const m = String(mode || 'idle');
        const lv = Math.max(0, Math.min(1, Number(strobeLevel) || 0));
        if (m === 'tracking_target') {
          fanMat.color.setHex(0x10b981);
          fanMat.opacity = 0.20 + lv * 0.22;
          scanLineMat.color.setHex(0x22d3ee);
          scanLineMat.opacity = 0.55 + lv * 0.35;
          beaconMat.color.setHex(0x22c55e);
          beaconMat.emissive.setHex(0x22c55e);
          beaconMat.emissiveIntensity = 2.0;
        } else if (m === 'pass_other') {
          fanMat.color.setHex(0x38bdf8);
          fanMat.opacity = 0.14;
          scanLineMat.color.setHex(0xf59e0b);
          scanLineMat.opacity = 0.38;
          beaconMat.color.setHex(0xf59e0b);
          beaconMat.emissive.setHex(0xf59e0b);
          beaconMat.emissiveIntensity = 1.2;
        } else {
          fanMat.color.setHex(0x06b6d4);
          fanMat.opacity = 0.08 + lv * 0.14;
          scanLineMat.color.setHex(0x22d3ee);
          scanLineMat.opacity = 0.12 + lv * 0.22;
          beaconMat.color.setHex(0x3b82f6);
          beaconMat.emissive.setHex(0x3b82f6);
          beaconMat.emissiveIntensity = 0.55;
        }
      },
      setTriggered(flag) {
        beltCamApi.setScanState(flag ? 'tracking_target' : 'idle', flag ? 1 : 0);
      },
    };
    beltCamApi.setScanState(initStrobe > 0.5 ? 'tracking_target' : 'idle', initStrobe);
    root.userData.beltCamApi = beltCamApi;
    meta.beltCamApi = beltCamApi;
    meta.sensorApi = beltCamApi;
  } else if (templateId === 'env_carton_roller_vision') {
    // Stainless-Steel Powered Roller Carton Line + Rear Cantilever 3D Vision Box-Locking Camera
    const L = Math.max(0.80, Math.min(1.80, Number(p.lengthMm ?? 1160) / 1000));
    const W = Math.max(0.48, Math.min(0.90, Number(p.widthMm ?? 620) / 1000));
    const H = Math.max(0.50, Math.min(1.00, Number(p.heightMm ?? 720) / 1000));
    const camH = Math.max(1.25, Math.min(1.90, Number(p.camHeightMm ?? 1760) / 1000));
    const initStrobe = Math.max(0, Math.min(1, Number(p.strobeActive ?? 0)));

    // 4 heavy-duty steel legs + front/back side rails
    const legOffX = L * 0.5 - 0.06;
    const legOffY = W * 0.5 - 0.04;
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        addBox(root, 0.045, 0.045, H - 0.05, sx * legOffX, sy * legOffY, (H - 0.05) * 0.5, darkSteel);
      }
    }
    addBox(root, L, 0.036, 0.065, 0, -(W * 0.5 - 0.022), H - 0.036, midSteel);
    addBox(root, L, 0.036, 0.065, 0, W * 0.5 - 0.022, H - 0.036, midSteel);

    // 11 stainless-steel cylindrical rollers across X with top tangent right at z = H
    const rollerCount = 11;
    const rollerSpanX = L - 0.16;
    const rollerR = 0.018;
    const rollerGeo = new THREE.CylinderGeometry(rollerR, rollerR, W - 0.08, 16);
    const rollerMeshes = [];
    for (let i = 0; i < rollerCount; i++) {
      const rx = -rollerSpanX * 0.5 + (i / (rollerCount - 1)) * rollerSpanX;
      const rMesh = new THREE.Mesh(rollerGeo, aluMat);
      rMesh.position.set(rx, 0, H - rollerR);
      rMesh.castShadow = true;
      rMesh.receiveShadow = true;
      root.add(rMesh);
      rollerMeshes.push(rMesh);
    }

    // Drive motor status LED on front rail (visual-only)
    const driveLedMat = new THREE.MeshStandardMaterial({
      color: 0x3b82f6,
      emissive: 0x3b82f6,
      emissiveIntensity: 0.4,
      roughness: 0.25,
    });
    const driveLed = markToolVisualOnly(new THREE.Mesh(new THREE.BoxGeometry(0.050, 0.008, 0.014), driveLedMat));
    driveLed.position.set(0, -(W * 0.5 - 0.002), H - 0.036);
    root.add(driveLed);

    // Rear mast at local x = 0, local y = +(W/2 + 0.035) (strictly away from -Y R2 side) + forward cantilever arm
    const mastY = W * 0.5 + 0.035;
    addBox(root, 0.14, 0.14, 0.016, 0, mastY, 0.008, darkSteel);
    addBox(root, 0.045, 0.045, camH, 0, mastY, camH * 0.5, aluMat);
    const armStart = mastY;
    const armEnd = 0.12;
    const armLen = armStart - armEnd + 0.04;
    addBox(root, 0.040, armLen, 0.040, 0, (armStart + armEnd) * 0.5, camH - 0.020, aluMat);

    // Downward-angled 3D structured-light box camera at (0, 0.12, camH - 0.05)
    const camHead = new THREE.Group();
    camHead.position.set(0, armEnd, camH - 0.062);
    camHead.rotation.x = -0.14; // Tilts -Z slightly toward y = 0 center
    addBox(camHead, 0.15, 0.056, 0.052, 0, 0, 0, darkSteel);
    addCylZ(camHead, 0.016, 0.016, 0.014, -0.046, 0, -0.030, bluePanel, 16);
    addCylZ(camHead, 0.016, 0.016, 0.014, 0.046, 0, -0.030, bluePanel, 16);
    root.add(camHead);

    // Downward carton vision FOV frustum (visual-only)
    const boxFovGroup = new THREE.Group();
    boxFovGroup.name = 'carton_box_fov_vfx';
    const fovH = Math.max(0.25, (camH - 0.10) - (H + 0.14));
    const boxFovMat = new THREE.MeshBasicMaterial({
      color: 0x06b6d4,
      transparent: true,
      opacity: 0.08,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const boxFovCone = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.34, fovH, 4, 1, true), boxFovMat);
    boxFovCone.rotation.x = Math.PI / 2;
    boxFovCone.rotation.z = Math.PI / 4;
    boxFovCone.position.set(0, 0.05, H + 0.14 + fovH * 0.5);
    boxFovGroup.add(boxFovCone);
    root.add(markToolVisualOnly(boxFovGroup));

    // 3D green Vision-Locked Box Wireframe + 4 Corner L-Fiducials (616 x 416 x 286 mm, visual-only)
    const lockFrameGroup = new THREE.Group();
    lockFrameGroup.name = 'carton_vision_lock_frame_vfx';
    const lfX = 0.616;
    const lfY = 0.416;
    const lfZ = 0.286;
    const wfEdges = new THREE.EdgesGeometry(new THREE.BoxGeometry(lfX, lfY, lfZ));
    const wfLines = new THREE.LineSegments(
      wfEdges,
      new THREE.LineBasicMaterial({ color: 0x10b981, transparent: true, opacity: 0.92 })
    );
    lockFrameGroup.add(wfLines);
    const fidMat = new THREE.MeshBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.85 });
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        const legA = new THREE.Mesh(new THREE.BoxGeometry(0.064, 0.008, 0.008), fidMat);
        legA.position.set(sx * (lfX * 0.5 - 0.032), sy * (lfY * 0.5), lfZ * 0.5);
        const legB = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.064, 0.008), fidMat);
        legB.position.set(sx * (lfX * 0.5), sy * (lfY * 0.5 - 0.032), lfZ * 0.5);
        lockFrameGroup.add(legA, legB);
      }
    }
    lockFrameGroup.position.set(0, 0, H + 0.14);
    lockFrameGroup.visible = false;
    root.add(markToolVisualOnly(lockFrameGroup));

    let rollerStep = 0;
    const boxVisionApi = {
      setRollerMoving(moving) {
        const active = Boolean(moving);
        driveLedMat.color.setHex(active ? 0x10b981 : 0x3b82f6);
        driveLedMat.emissive.setHex(active ? 0x10b981 : 0x3b82f6);
        driveLedMat.emissiveIntensity = active ? 1.8 : 0.4;
        if (active) {
          rollerStep += 0.35;
          for (const rm of rollerMeshes) rm.rotation.y = rollerStep;
        }
      },
      setVisionStrobe(level) {
        const s = Math.max(0, Math.min(1, Number(level) || 0));
        boxFovMat.opacity = 0.06 + s * 0.28;
      },
      setLockState(locked, offsetObj = {}) {
        const isLocked = Boolean(locked);
        lockFrameGroup.visible = isLocked;
        if (isLocked) {
          const dxM = Number(offsetObj?.dxM ?? offsetObj?.dx ?? 0) || 0;
          const dyM = Number(offsetObj?.dyM ?? offsetObj?.dy ?? 0) || 0;
          const dzM = Number.isFinite(offsetObj?.dzM) ? offsetObj.dzM : (H + 0.14);
          const dYawRad = Number(offsetObj?.dYawRad ?? offsetObj?.yaw ?? 0) || 0;
          lockFrameGroup.position.set(dxM, dyM, dzM);
          lockFrameGroup.rotation.z = dYawRad;
        }
      },
    };
    boxVisionApi.setVisionStrobe(initStrobe);

    mountAnchor = new THREE.Group();
    mountAnchor.position.set(0, 0, H);
    root.add(mountAnchor);
    root.userData.boxVisionApi = boxVisionApi;
    meta.boxVisionApi = boxVisionApi;
  } else if (
    templateId === 'env_rotary_cut_fixture_a' ||
    templateId === 'env_rotary_cut_fixture_b' ||
    templateId === 'env_rotary_cut_fixture_c'
  ) {
    // 3-Station Rotary Quick-Change Automatic Shearing & Deburring Fixture (A/B/C Unified Base + Dedicated Product Cradles)
    const defaultVariant =
      templateId === 'env_rotary_cut_fixture_b'
        ? 'lens_b'
        : templateId === 'env_rotary_cut_fixture_c'
          ? 'v_bar_c'
          : 'arc_a';
    const variant = String(p.productVariant || defaultVariant);
    const isTangential = String(p.mountOrientation || 'tangential') !== 'radial';
    const previewMode = String(p.previewPartMode || 'none');

    const pomWhite = makeMat(0xf8fafc, 0.08, 0.28);
    const skdSteel = makeMat(0xe2e8f0, 0.90, 0.16);
    const goldAccent = makeMat(0xf59e0b, 0.72, 0.28);
    const badgeHex = variant === 'lens_b' ? 0x10b981 : variant === 'v_bar_c' ? 0xf59e0b : 0x0284c7;
    const badgeMat = makeMat(badgeHex, 0.35, 0.32);
    const lockLedMat = new THREE.MeshStandardMaterial({
      color: 0x22c55e,
      emissive: 0x22c55e,
      emissiveIntensity: 1.1,
      roughness: 0.25,
    });

    // Orient entire fixture assembly (tangential = +90° so 320 mm X-length runs tangentially on 3-station rotary table)
    const body = new THREE.Group();
    body.name = `rotary_fixture_body_${variant}`;
    if (isTangential) body.rotation.z = Math.PI / 2;
    root.add(body);

    // ==================== 1. UNIFIED QUICK-CHANGE BASE (100% IDENTICAL FOR A / B / C) ====================
    // Overall unified footprint: 320 mm (X) x 210 mm (Y) x 32 mm (Z), strict Min-Z = 0, open center chute 176 x 38 mm
    const baseL = 0.320;
    const baseW = 0.210;
    const chuteL = 0.176;
    const chuteW = 0.038;
    const botH = 0.018;
    const riserH = 0.014;
    const deckTopZ = botH + riserH; // 0.032 m
    const nestTopZ = 0.062; // Unified product resting plane across A / B / C (62.0 mm above base Z=0)

    // Lower hardened steel quick-change baseplate (4 solid perimeter slabs leaving REAL open center chute!)
    const sideStripW = (baseW - chuteW) * 0.5;
    const endCapL = (baseL - chuteL) * 0.5;
    addBox(body, baseL, sideStripW, botH, 0, (chuteW + sideStripW) * 0.5, botH * 0.5, darkSteel);
    addBox(body, baseL, sideStripW, botH, 0, -(chuteW + sideStripW) * 0.5, botH * 0.5, darkSteel);
    addBox(body, endCapL, chuteW, botH, -(chuteL + endCapL) * 0.5, 0, botH * 0.5, darkSteel);
    addBox(body, endCapL, chuteW, botH, (chuteL + endCapL) * 0.5, 0, botH * 0.5, darkSteel);

    // 4 Corner M8 quick-mount flange bosses + recessed hex bolts (identical bolt pattern)
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        addCylZ(body, 0.010, 0.010, botH + 0.003, sx * 0.142, sy * 0.088, (botH + 0.003) * 0.5, aluMat, 12);
      }
    }
    // 2 Zero-point precision locating dowel sleeves at x = ±65 mm (mate with rotary table station pad!)
    for (const sx of [-0.065, 0.065]) {
      addCylZ(body, 0.012, 0.012, 0.006, sx, 0.056, botH + 0.003, goldAccent, 14);
      addCylZ(body, 0.012, 0.012, 0.006, sx, -0.056, botH + 0.003, goldAccent, 14);
    }

    // Upper machined aluminum sub-riser deck (308 x 198 x 14 mm, open center chute)
    const rL = 0.308;
    const rW = 0.198;
    const rSideW = (rW - chuteW) * 0.5;
    const rEndL = (rL - chuteL) * 0.5;
    addBox(body, rL, rSideW, riserH, 0, (chuteW + rSideW) * 0.5, botH + riserH * 0.5, aluMat);
    addBox(body, rL, rSideW, riserH, 0, -(chuteW + rSideW) * 0.5, botH + riserH * 0.5, aluMat);
    addBox(body, rEndL, chuteW, riserH, -(chuteL + rEndL) * 0.5, 0, botH + riserH * 0.5, aluMat);
    addBox(body, rEndL, chuteW, riserH, (chuteL + rEndL) * 0.5, 0, botH + riserH * 0.5, aluMat);

    // Center scrap-chute funnel collar bevels
    addBox(body, chuteL + 0.008, 0.005, 0.008, 0, chuteW * 0.5 + 0.0025, deckTopZ + 0.004, hazardBlack);
    addBox(body, chuteL + 0.008, 0.005, 0.008, 0, -(chuteW * 0.5 + 0.0025), deckTopZ + 0.004, hazardBlack);

    // Unified side quick-lock pneumatic latch blocks + front SKU color ID plate + status LED
    const lockLatches = [];
    for (const sx of [-1, 1]) {
      addBox(body, 0.018, 0.052, 0.022, sx * (baseL * 0.5 + 0.006), 0, 0.015, midSteel);
      const latch = addBox(body, 0.014, 0.026, 0.012, sx * (baseL * 0.5 + 0.012), 0, 0.024, safetyYellow);
      lockLatches.push({ mesh: latch, signX: sx });
    }
    addBox(body, 0.088, 0.006, 0.014, 0, baseW * 0.5 + 0.002, 0.016, badgeMat);
    const lockLed = addBox(body, 0.022, 0.006, 0.008, 0.068, baseW * 0.5 + 0.002, 0.016, lockLedMat, false);
    lockLed.userData.isNonCollidableVisual = true;

    // Floating spring-loaded center runner support pin (supports central sprue during loading, retracts during punch drop)
    const centerPinGroup = new THREE.Group();
    centerPinGroup.position.set(0, 0, deckTopZ);
    addCylZ(centerPinGroup, 0.009, 0.011, 0.026, 0, 0, 0.013, midSteel, 14);
    addCylZ(centerPinGroup, 0.006, 0.006, 0.006, 0, 0, 0.027, pomWhite, 12);
    body.add(centerPinGroup);

    // ==================== 2. PRODUCT-DEDICATED CONTOURED POM CRADLES & LOWER SHEAR/DEBURR DIES ====================
    // Analytical gate cut coordinates matching `sim_products.js` 1:1
    const gx = variant === 'v_bar_c' ? 0.165 * 0.38 : 0.125 * 0.38; // ±62.7 mm (C) or ±47.5 mm (A/B)
    const innerWallY =
      variant === 'arc_a'
        ? 0.0433
        : variant === 'v_bar_c'
          ? 0.0405
          : 0.0234;
    const supportH = nestTopZ - deckTopZ; // 0.030 m (30 mm dedicated white POM support riser height)

    // Hardened SKD11 steel twin lower shear die anvils + micro-deburring wiper slides at exact gate lines (x = ±gx)
    const deburrSlides = [];
    for (const sx of [-1, 1]) {
      const dieX = sx * gx;
      // Lower fixed shear anvil posts on +Y and -Y inner gate wall (clear of center chute!)
      for (const sy of [-1, 1]) {
        const anvilY = sy * (innerWallY + 0.0045);
        addBox(body, 0.024, 0.011, supportH - 0.001, dieX, anvilY, deckTopZ + (supportH - 0.001) * 0.5, darkSteel);
        // Chamfered SKD11 cutting lip right at y = sy * innerWallY, z = nestTopZ
        addBox(body, 0.020, 0.006, 0.005, dieX, sy * (innerWallY + 0.001), nestTopZ - 0.0025, skdSteel);
      }
      // Side micro-deburring flush scraper carriage riding on low-profile linear guide
      const wiper = new THREE.Group();
      wiper.position.set(sx * 0.128, 0, deckTopZ + 0.012);
      addBox(wiper, 0.026, 0.046, 0.016, 0, 0, 0, bluePanel);
      addBox(wiper, 0.030, 0.005, 0.005, -sx * 0.018, 0.016, 0.012, skdSteel);
      addBox(wiper, 0.030, 0.005, 0.005, -sx * 0.018, -0.016, 0.012, skdSteel);
      body.add(wiper);
      deburrSlides.push({ grp: wiper, signX: sx });
    }

    if (variant === 'arc_a') {
      // PRODUCT A (1出2 弧形车灯光导条连体件): Curved multi-segment white POM parabolic arc cradles + 4 end-clip stops
      const arcSpanX = 0.205;
      const cavY = 0.036;
      const segs = 7;
      for (const sy of [-1, 1]) {
        for (let i = 0; i < segs; i++) {
          const u0 = -0.92 + (1.84 * i) / segs;
          const u1 = -0.92 + (1.84 * (i + 1)) / segs;
          const um = (u0 + u1) * 0.5;
          const x0 = u0 * arcSpanX * 0.5;
          const x1 = u1 * arcSpanX * 0.5;
          const y0 = sy * (cavY + 0.018 * (1 - u0 * u0));
          const y1 = sy * (cavY + 0.018 * (1 - u1 * u1));
          const xm = (x0 + x1) * 0.5;
          const ym = (y0 + y1) * 0.5;
          const segLen = Math.hypot(x1 - x0, y1 - y0) + 0.002;
          const segAng = Math.atan2(y1 - y0, x1 - x0);

          const cradleSeg = new THREE.Group();
          cradleSeg.position.set(xm, ym, deckTopZ);
          cradleSeg.rotation.z = segAng;
          // Anti-scratch white POM contoured support bed (top strictly flush at nestTopZ)
          addBox(cradleSeg, segLen, 0.022, supportH, 0, 0, supportH * 0.5, pomWhite);
          // Outer non-optical locating shoulder lip (keeps curved lightguide centered without touching top diffuser rib)
          addBox(cradleSeg, segLen * 0.88, 0.0045, 0.011, 0, sy * 0.011, supportH + 0.0055, pomWhite);
          body.add(cradleSeg);
        }
        // End-clip locating pocket blocks + stainless non-optical guide pins at x = ±99.4 mm
        for (const sx of [-1, 1]) {
          addBox(body, 0.022, 0.026, supportH, sx * 0.100, sy * cavY, deckTopZ + supportH * 0.5, pomWhite);
          addCylZ(body, 0.0032, 0.0032, 0.016, sx * 0.112, sy * (cavY + 0.008), nestTopZ + 0.006, skdSteel, 10);
        }
      }
    } else if (variant === 'lens_b') {
      // PRODUCT B (1出2 阵列车灯光学透镜连体件): 7-cell recessed optical relief POM cradles (supports ONLY outer flanges & ears!)
      const cavY = 0.036;
      const barL = 0.196;
      for (const sy of [-1, 1]) {
        // Outer non-optical stepped flange rail (supports perimeter edge, leaves central optical zone completely suspended!)
        addBox(body, barL, 0.0085, supportH, 0, sy * (cavY + 0.0125), deckTopZ + supportH * 0.5, pomWhite);
        // Inner stepped flange support rail (offset clear of lower shear die anvils at ±gx)
        addBox(body, 0.068, 0.007, supportH, 0, sy * (cavY - 0.010), deckTopZ + supportH * 0.5, pomWhite);
        for (const sx of [-1, 1]) {
          addBox(body, 0.036, 0.007, supportH, sx * 0.080, sy * (cavY - 0.010), deckTopZ + supportH * 0.5, pomWhite);
        }
        // 8 thin non-optical inter-cell white POM partition ribs (leaving 7 recessed air pockets under the 7 optical lenses)
        for (let i = 0; i <= 7; i++) {
          const rx = (-0.5 + i / 7) * (barL * 0.88);
          addBox(body, 0.005, 0.028, supportH - 0.003, rx, sy * cavY, deckTopZ + (supportH - 0.003) * 0.5, pomWhite);
        }
        // Outer lateral guide wall + end locating ear pockets at x = ±102 mm (0.9 mm optical-safe clearance)
        addBox(body, barL * 0.92, 0.005, 0.010, 0, sy * (cavY + 0.0205), nestTopZ + 0.005, pomWhite);
        for (const sx of [-1, 1]) {
          addBox(body, 0.022, 0.022, supportH, sx * 0.104, sy * cavY, deckTopZ + supportH * 0.5, pomWhite);
          addCylZ(body, 0.0032, 0.0032, 0.016, sx * 0.114, sy * cavY, nestTopZ + 0.006, skdSteel, 10);
        }
      }
    } else {
      // PRODUCT C (1出2 长臂 V 型光导条连体件): Dual ±10.9° V-boomerang white POM cradles + apex V-blocks + wing-tip anti-deflection pads
      const cavY = 0.044;
      const armLen = 0.145;
      const bendY = 0.022;
      for (const sy of [-1, 1]) {
        for (const sx of [-1, 1]) {
          const ang = sx * sy * 0.19;
          const armGrp = new THREE.Group();
          armGrp.position.set(sx * (armLen * 0.46), sy * (cavY + bendY * 0.35), deckTopZ);
          armGrp.rotation.z = -ang;
          // Angled V-wing white POM cradle supporting full slender arm to prevent bending during punching
          addBox(armGrp, armLen * 0.94, 0.020, supportH, 0, 0, supportH * 0.5, pomWhite);
          // Outer side locating wall
          addBox(armGrp, armLen * 0.84, 0.0045, 0.010, 0, sy * 0.0105, supportH + 0.005, pomWhite);
          body.add(armGrp);
          // Outer wing-tip anti-deflection stop pin (2.7 mm clearance from V-arm tip)
          addCylZ(body, 0.0032, 0.0032, 0.016, sx * 0.145, sy * (cavY - 0.004), nestTopZ + 0.006, skdSteel, 10);
        }
        // Apex coupler V-notch locating cradle at x = 0, y = ±63.4 mm
        addBox(body, 0.036, 0.026, supportH, 0, sy * (cavY + bendY * 0.88), deckTopZ + supportH * 0.5, pomWhite);
        addBox(body, 0.036, 0.005, 0.012, 0, sy * (cavY + bendY * 0.88 + 0.014), nestTopZ + 0.006, pomWhite);
      }
    }

    // Optional built-in calibration preview of the matched optical product (non-collidable visual reference)
    if (previewMode === 'tree' || previewMode === 'cut_singles') {
      const simProdId =
        variant === 'lens_b'
          ? 'optical_lens_array_1x2'
          : variant === 'v_bar_c'
            ? 'optical_lightguide_v_1x2'
            : 'optical_lightguide_arc_1x2';
      const cavY = variant === 'v_bar_c' ? 0.044 : 0.036;
      if (previewMode === 'tree') {
        const preview = buildOpticalMoldedVariant(simProdId, 'tree', { scale: 1.0, showGateFlash: true });
        preview.position.set(0, 0, nestTopZ);
        markToolVisualOnly(preview);
        body.add(preview);
      } else {
        const leftP = buildOpticalMoldedVariant(simProdId, 'single_left', { scale: 1.0, showGateFlash: false });
        leftP.position.set(0, cavY, nestTopZ);
        markToolVisualOnly(leftP);
        const rightP = buildOpticalMoldedVariant(simProdId, 'single_right', { scale: 1.0, showGateFlash: false });
        rightP.position.set(0, -cavY, nestTopZ);
        markToolVisualOnly(rightP);
        body.add(leftP, rightP);
      }
    }

    const fixtureApi = {
      variant,
      nestLocalZ: nestTopZ,
      baseFootprintMm: [320, 210, 32],
      setBaseLockPct(pct) {
        const c = Math.max(0, Math.min(1, Number(pct) || 0));
        for (const l of lockLatches) {
          l.mesh.position.x = l.signX * (baseL * 0.5 + 0.007 + (1 - c) * 0.010);
        }
        const hex = c >= 0.8 ? 0x22c55e : 0xf59e0b;
        lockLedMat.color.setHex(hex);
        lockLedMat.emissive.setHex(hex);
      },
      setDeburrPct(pct) {
        const c = Math.max(0, Math.min(1, Number(pct) || 0));
        // Retract center spring runner support pin downward as top punch shears & ejects sprue
        centerPinGroup.position.z = deckTopZ - c * 0.022;
        for (const s of deburrSlides) {
          s.grp.position.x = s.signX * (0.128 - c * 0.022);
        }
      },
    };
    fixtureApi.setBaseLockPct(Number(p.baseLockPct ?? 100) / 100);
    fixtureApi.setDeburrPct(Number(p.deburrPct ?? 0) / 100);

    // Mount anchor sits strictly at (0, 0, nestTopZ) aligned with the contoured POM cradle so user-placed products seat with 0.0 mm error
    mountAnchor = new THREE.Group();
    mountAnchor.position.set(0, 0, nestTopZ);
    if (isTangential) mountAnchor.rotation.z = Math.PI / 2;
    root.add(mountAnchor);

    root.userData.fixtureApi = fixtureApi;
    meta.fixtureApi = fixtureApi;
    meta.productVariant = variant;
    meta.nestLocalZ = nestTopZ;
  } else if (templateId === 'env_top_press_shear_unit') {
    // Dual-Stage Downward Press & Shearing Module (Floor Heavy C-Frame Stand / Frame Top Hang / Bench C-Frame / Standalone Gantry)
    // Stage 1 (结构1): Outer dual-cylinder anti-scratch white POM hold-down frame presses product firmly first.
    // Stage 2 (结构2): Central high-thrust hydro-pneumatic ram drives twin SKD11 gate-shearing & deburring blades downward.
    const mountMode = String(p.mountMode || 'floor_cframe_stand');
    const variant = String(p.productVariant || 'arc_a');
    const workH = Math.max(0.60, Math.min(1.30, Number(p.workHeightMm ?? 872) / 1000));
    const frameTopH = Math.max(workH + 0.52, Math.min(3.0, Number(p.frameTopHeightMm ?? 2300) / 1000));
    const spanW = Math.max(0.42, Math.min(1.60, Number(p.spanWidthMm ?? 720) / 1000));
    const reachM = Math.max(0.24, Math.min(0.68, Number(p.cantileverReachMm ?? 450) / 1000));
    const hasShield = Number(p.hasSafetyShield ?? 1) >= 0.5;
    const hasScrapBin = Number(p.hasScrapBin ?? 1) >= 0.5;
    const ionizerInit = Number(p.ionizerOn ?? 0) >= 0.5;

    const pomWhite = makeMat(0xf8fafc, 0.08, 0.28);
    const skdSteel = makeMat(0xe2e8f0, 0.92, 0.14);
    const stage1Blue = makeMat(0x2563eb, 0.36, 0.34);
    const stage2Red = makeMat(0xdc2626, 0.38, 0.32);
    const goldMat = makeMat(0xf59e0b, 0.72, 0.28);
    const scrapBinMat = makeMat(0xb91c1c, 0.22, 0.44);
    const pcClear = new THREE.MeshPhysicalMaterial({
      color: 0xdbeafe,
      transparent: true,
      opacity: 0.20,
      roughness: 0.10,
      side: THREE.DoubleSide,
    });

    // Head datum: press manifold plate sits 245 mm above product nest Z (generous clearance for rotary indexing!)
    const headBaseZ = mountMode === 'frame_bench_cframe' ? 0.34 : workH + 0.245;
    const targetProductZ = mountMode === 'frame_bench_cframe' ? 0.095 : workH;
    const headCenterY = mountMode === 'frame_bench_cframe' ? reachM : 0;

    // ==================== 1. SUPPORT STRUCTURE (OPTIMIZED ZERO-COLLISION MOUNTING) ====================
    const prof = 0.050;
    if (mountMode === 'floor_cframe_stand') {
      // Optimized Floor-Standing Heavy C-Frame Cantilever Stand:
      // Origin (0,0,0) = exact coaxial punch centerline on the floor (directly beneath Rotary Station 2!).
      // Rigid twin-column steel pedestal sits radially outward at local Y = -reachM (completely outside rotary disc sweep!),
      // cantilevering cleanly forward to (0, 0, headBaseZ) with an integrated lower scrap chute & slide-out red scrap bin!
      const colY = -reachM;
      const colTopZ = headBaseZ + 0.115;
      // Heavy bolted floor baseplate + 4 leveling feet at rear column footprint (radially clear of rotary pedestal!)
      const standY = colY - 0.02;
      addBox(root, 0.44, 0.24, 0.026, 0, standY, 0.013, darkSteel);
      for (const sx of [-0.18, 0.18]) {
        for (const sy of [-0.09, 0.09]) {
          addCylZ(root, 0.014, 0.014, 0.032, sx, standY + sy, 0.016, aluMat, 12);
        }
      }
      // Twin rigid vertical structural columns + rear welded steel shear-spine panel
      for (const sx of [-0.145, 0.145]) {
        addBox(root, 0.068, 0.088, colTopZ - 0.026, sx, standY - 0.01, 0.026 + (colTopZ - 0.026) * 0.5, aluMat);
        // Boxed upper cantilever arm reaching from rear column forward to coaxial press head (Y = 0)
        const armLen = Math.abs(standY) + 0.16;
        addBox(root, 0.068, armLen, 0.082, sx, standY * 0.5 + 0.03, headBaseZ + 0.064, aluMat);
        // Heavy triangular stiffening gusset under cantilever throat (well outside rotary disc R=400 mm)
        addBox(root, 0.028, 0.13, 0.15, sx, standY + 0.085, headBaseZ - 0.03, midSteel);
      }
      // Rear vertical tie-plate + pneumatic FRL air-prep manifold block on back side
      addBox(root, 0.38, 0.024, colTopZ - 0.10, 0, standY - 0.064, colTopZ * 0.5, darkSteel);
      addBox(root, 0.38, 0.022, 0.24, 0, standY - 0.086, Math.max(0.55, workH * 0.65), midSteel);
      // Coaxial rigid upper press-head mounting bolster plate
      addBox(root, 0.38, 0.24, 0.026, 0, 0, headBaseZ + 0.024, darkSteel);
      // Front-facing model/station badge plate on upper cantilever brow
      const badgeHex = variant === 'lens_b' ? 0x10b981 : variant === 'v_bar_c' ? 0xf59e0b : 0x0284c7;
      addBox(root, 0.24, 0.010, 0.036, 0, 0.116, headBaseZ + 0.064, makeMat(badgeHex, 0.32, 0.30));

      // Integrated under-station scrap chute & slide-out red scrap bin tucked cleanly in C-frame throat OUTSIDE rotary pedestal!
      if (hasScrapBin) {
        const binH = Math.min(0.28, Math.max(0.18, workH - 0.44));
        const binY = Math.min(-0.18, colY * 0.68);
        // Angled sheet-metal chute guiding sheared sprue radially outward into red bin (clear of rotary pedestal)
        const chuteZ = Math.min(workH - 0.16, binH + 0.16);
        const chute = addBox(root, 0.16, 0.18, 0.012, 0, binY * 0.66, chuteZ, midSteel);
        chute.rotation.x = 0.42;
        // Slide-out red runner scrap bin resting on floor cleanly tucked inside C-frame throat
        addBox(root, 0.28, 0.20, binH, 0, binY, binH * 0.5 + 0.002, scrapBinMat);
        addBox(root, 0.24, 0.16, 0.012, 0, binY, binH + 0.004, hazardBlack);
        addBox(root, 0.11, 0.016, 0.024, 0, binY - 0.106, binH * 0.65, aluMat);
      }
    } else if (mountMode === 'frame_top_hang') {
      // Top-hanging twin-beam bridge bolting cleanly directly underneath `env_constraint_frame` top rails (zero collision!)
      const hangBarZ = frameTopH - prof - prof * 0.5 - 0.002;
      const dropLen = Math.max(0.14, (hangBarZ - prof * 0.5) - (headBaseZ + 0.04));
      // Twin aluminum T-slot mounting crossbars directly beneath constraint frame top beams
      for (const sx of [-0.14, 0.14]) {
        addBox(root, prof, spanW, prof, sx, 0, hangBarZ, aluMat);
        // Quick-lock aluminum T-slot end saddle clamps embracing frame rail (non-collidable decorative flange)
        for (const sy of [-1, 1]) {
          const clamp = addBox(root, 0.072, 0.056, 0.068, sx, sy * (spanW * 0.5 - 0.02), frameTopH - prof * 0.65, darkSteel);
          clamp.userData.isNonCollidableVisual = true;
        }
        // Vertical rigid extruded drop columns down to press head manifold
        addBox(root, prof * 1.1, prof * 1.1, dropLen, sx, 0, headBaseZ + 0.04 + dropLen * 0.5, aluMat);
      }
      // Upper tie plate & reinforcing cross-web between the two drop columns
      addBox(root, 0.36, 0.16, 0.022, 0, 0, hangBarZ - prof * 0.5 - 0.011, midSteel);
      addBox(root, 0.36, 0.20, 0.024, 0, 0, headBaseZ + 0.032, darkSteel);
    } else if (mountMode === 'frame_bench_cframe') {
      // C-Frame cantilever press module resting strictly at Z = 0 (mounts flush onto 快捷约束台 tabletop or pedestal!)
      const colTopZ = headBaseZ + 0.075;
      addBox(root, 0.38, 0.28, 0.024, 0, 0, 0.012, darkSteel);
      // 4 T-slot bench clamp lugs at base corners
      for (const sx of [-0.16, 0.16]) {
        for (const sy of [-0.11, 0.11]) {
          addCylZ(root, 0.012, 0.012, 0.028, sx, sy, 0.014, aluMat, 12);
        }
      }
      // Twin heavy rear vertical columns + stiffening spine
      for (const sx of [-0.135, 0.135]) {
        addBox(root, 0.056, 0.072, colTopZ - 0.024, sx, -0.06, 0.024 + (colTopZ - 0.024) * 0.5, aluMat);
        // Cantilever top arm extending forward (+Y) over Station 2
        addBox(root, 0.056, reachM + 0.16, 0.068, sx, (reachM - 0.06) * 0.5, headBaseZ + 0.046, aluMat);
        // Gusset brace
        addBox(root, 0.026, 0.12, 0.12, sx, 0.02, headBaseZ - 0.02, midSteel);
      }
      addBox(root, 0.34, 0.024, colTopZ - 0.06, 0, -0.098, colTopZ * 0.5, darkSteel);
      addBox(root, 0.36, 0.22, 0.024, 0, headCenterY, headBaseZ + 0.022, darkSteel);
    } else {
      // Standalone straddling dual-column aluminum gantry frame resting strictly at Z = 0
      const gantryH = headBaseZ + 0.10;
      for (const sy of [-1, 1]) {
        addBox(root, 0.060, 0.060, gantryH, 0, sy * (spanW * 0.5), gantryH * 0.5, aluMat);
        addBox(root, 0.18, 0.14, 0.020, 0, sy * (spanW * 0.5), 0.010, darkSteel);
      }
      addBox(root, 0.34, spanW + 0.06, 0.064, 0, 0, headBaseZ + 0.052, aluMat);
      addBox(root, 0.36, 0.22, 0.024, 0, 0, headBaseZ + 0.018, darkSteel);
    }

    // ==================== 2. DUAL-STAGE PRESS & SHEARING HEAD (COAXIAL AT headCenterY) ====================
    const head = new THREE.Group();
    head.name = `top_press_head_${variant}`;
    head.position.set(0, headCenterY, headBaseZ);
    root.add(head);

    // Fixed upper die-set manifold plate (z = 0 in head local frame)
    addBox(head, 0.34, 0.21, 0.022, 0, 0, 0, midSteel);

    // 4 Precision Chrome Linear Guide Pillars extending downward (-Z)
    const pillarLen = 0.155;
    for (const sx of [-0.142, 0.142]) {
      for (const sy of [-0.082, 0.082]) {
        addCylZ(head, 0.009, 0.009, pillarLen, sx, sy, -pillarLen * 0.5, skdSteel, 14);
        // Brass guide bushing collars
        addCylZ(head, 0.014, 0.014, 0.022, sx, sy, -0.018, goldMat, 14);
      }
    }

    // --- STRUCTURE 1 (结构 1): OUTER DUAL-CYLINDER ANTI-SCRATCH HOLD-DOWN FRAME ---
    // Twin blue pneumatic hold cylinders mounted on top of manifold at x = ±116 mm
    for (const sx of [-0.116, 0.116]) {
      addCylZ(head, 0.024, 0.024, 0.115, sx, 0, 0.068, stage1Blue, 18);
      addCylZ(head, 0.028, 0.028, 0.014, sx, 0, 0.128, darkSteel, 18);
    }
    const stage1Group = new THREE.Group();
    stage1Group.name = 'press_stage1_hold_down';
    const stage1RestZ = -0.072; // Rest clearance ~173 mm above nest
    const holdPadY = variant === 'lens_b' ? 0.038 : variant === 'v_bar_c' ? 0.052 : 0.046;
    const holdPadSpanX = variant === 'v_bar_c' ? 0.105 : 0.084;
    // Blue anodized hold-down frame with wide open central window (so Structure 2 passes freely inside!)
    addBox(stage1Group, 0.31, 0.046, 0.016, 0, 0.066, 0, stage1Blue);
    addBox(stage1Group, 0.31, 0.046, 0.016, 0, -0.066, 0, stage1Blue);
    addBox(stage1Group, 0.052, 0.086, 0.016, -0.129, 0, 0, stage1Blue);
    addBox(stage1Group, 0.052, 0.086, 0.016, 0.129, 0, 0, stage1Blue);
    // Twin piston rods extending upward into Stage 1 cylinders
    for (const sx of [-0.116, 0.116]) {
      addCylZ(stage1Group, 0.008, 0.008, 0.11, sx, 0, 0.06, skdSteel, 12);
    }
    // 4 Spring-buffered soft white POM optical-safe hold-down shoes pressing ONLY non-optical zones
    for (const sx of [-holdPadSpanX, holdPadSpanX]) {
      for (const sy of [-1, 1]) {
        // Compression buffer spring sleeve
        addCylZ(stage1Group, 0.0085, 0.0085, 0.032, sx, sy * holdPadY, -0.024, goldMat, 12);
        // White POM anti-scratch pressure foot (bottom face at local z = -0.052)
        addBox(stage1Group, 0.036, 0.018, 0.014, sx, sy * holdPadY, -0.045, pomWhite);
      }
    }
    stage1Group.position.set(0, 0, stage1RestZ);
    head.add(stage1Group);

    // --- STRUCTURE 2 (结构 2): CENTRAL HIGH-THRUST SHEARING & DEBURRING PUNCH RAM ---
    // Heavy central hydro-pneumatic / servo press cylinder mounted coaxially at (0, 0)
    addCylZ(head, 0.044, 0.046, 0.185, 0, 0, 0.104, stage2Red, 24);
    addCylZ(head, 0.052, 0.052, 0.020, 0, 0, 0.200, darkSteel, 24);
    addCylZ(head, 0.030, 0.030, 0.022, 0, 0, 0.220, goldMat, 20);

    const stage2Group = new THREE.Group();
    stage2Group.name = 'press_stage2_shear_punch';
    const stage2RestZ = -0.056;
    const gx = variant === 'v_bar_c' ? 0.165 * 0.38 : 0.125 * 0.38;
    const innerWallY =
      variant === 'arc_a'
        ? 0.0433
        : variant === 'v_bar_c'
          ? 0.0405
          : 0.0234;

    // Central heavy chrome ram shaft + SKD11 punch toolholder crossbar (passes cleanly inside Stage 1 window!)
    addCylZ(stage2Group, 0.018, 0.018, 0.12, 0, 0, 0.06, skdSteel, 18);
    addBox(stage2Group, gx * 2 + 0.046, 0.042, 0.022, 0, 0, -0.008, stage2Red);
    // Twin precision hardened SKD11 gate-shearing & stepped micro-deburring upper punch blades
    for (const sx of [-1, 1]) {
      const bx = sx * gx;
      addBox(stage2Group, 0.022, Math.max(0.030, innerWallY * 2 - 0.004), 0.034, bx, 0, -0.036, darkSteel);
      // Gleaming twin SKD11 flush-cut blade edges (bottom cutting tip at local z = -0.068)
      for (const sy of [-1, 1]) {
        addBox(stage2Group, 0.018, 0.005, 0.018, bx, sy * (innerWallY - 0.003), -0.059, skdSteel);
      }
    }
    // Central sprue ejector pusher pin pushing sheared runner cleanly down into fixture scrap chute
    addCylZ(stage2Group, 0.007, 0.005, 0.054, 0, 0, -0.044, goldMat, 12);
    stage2Group.position.set(0, 0, stage2RestZ);
    head.add(stage2Group);

    // Non-collidable precision shear contact flash VFX
    const shearGlowMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.82 });
    const shearGlow = markToolVisualOnly(new THREE.Mesh(new THREE.BoxGeometry(gx * 2 + 0.03, 0.056, 0.010), shearGlowMat));
    shearGlow.position.set(0, 0, targetProductZ - headBaseZ + 0.008);
    shearGlow.visible = false;
    head.add(shearGlow);

    // Tri-color press status LED indicator bar on front of head manifold
    const pressLedMat = new THREE.MeshStandardMaterial({
      color: 0x22c55e,
      emissive: 0x22c55e,
      emissiveIntensity: 1.25,
      roughness: 0.22,
    });
    const pressLed = addBox(head, 0.18, 0.012, 0.014, 0, 0.112, 0.002, pressLedMat, false);
    pressLed.userData.isNonCollidableVisual = true;

    // Optional clear PC splash guard skirt around upper manifold (stops above rotary sweep zone)
    if (hasShield) {
      const shH = 0.088;
      const frontSh = new THREE.Mesh(new THREE.BoxGeometry(0.35, 0.006, shH), pcClear);
      frontSh.position.set(0, 0.118, -shH * 0.5);
      frontSh.userData.physicalRole = 'visual_effect';
      frontSh.userData.isNonCollidableVisual = true;
      head.add(frontSh);
      for (const sx of [-0.175, 0.175]) {
        const sideSh = new THREE.Mesh(new THREE.BoxGeometry(0.006, 0.23, shH), pcClear);
        sideSh.position.set(sx, 0, -shH * 0.5);
        sideSh.userData.physicalRole = 'visual_effect';
        sideSh.userData.isNonCollidableVisual = true;
        head.add(sideSh);
      }
    }

    // Side-mounted ESD anti-static ionizing air-knife bar (除静电离子风幕 VFX)
    const ionBar = addBox(head, 0.24, 0.022, 0.022, 0, 0.126, -0.026, makeMat(0x0ea5e9, 0.35, 0.30));
    ionBar.userData.isNonCollidableVisual = true;
    const ionCurtainMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.24,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const ionCurtain = markToolVisualOnly(new THREE.Mesh(new THREE.PlaneGeometry(0.24, 0.22), ionCurtainMat));
    ionCurtain.position.set(0, 0.126, -0.14);
    ionCurtain.rotation.x = Math.PI * 0.42;
    ionCurtain.visible = ionizerInit;
    head.add(ionCurtain);

    // Exact downward travel strokes so Stage 1 POM feet land at product top (~nest + 16 mm) & Stage 2 blades shear down to nest Z!
    const stage1TargetLocalZ = (targetProductZ + 0.015) - headBaseZ + 0.052;
    const stage2TargetLocalZ = (targetProductZ - 0.002) - headBaseZ + 0.068;
    const stage1Travel = Math.max(0.025, stage1RestZ - stage1TargetLocalZ);
    const stage2Travel = Math.max(0.035, stage2RestZ - stage2TargetLocalZ);

    let curHold = 0;
    let curShear = 0;
    const refreshLed = () => {
      if (curShear > 0.12) {
        pressLedMat.color.setHex(0xf97316);
        pressLedMat.emissive.setHex(0xf97316);
      } else if (curHold > 0.12) {
        pressLedMat.color.setHex(0x38bdf8);
        pressLedMat.emissive.setHex(0x38bdf8);
      } else {
        pressLedMat.color.setHex(0x22c55e);
        pressLedMat.emissive.setHex(0x22c55e);
      }
      shearGlow.visible = curShear > 0.80;
    };

    const scrapDropLocalY = mountMode === 'floor_cframe_stand' ? Math.min(-0.18, -reachM * 0.68) : 0;
    const pressApi = {
      variant,
      mountMode,
      headCenterLocalPos: [0, headCenterY, targetProductZ],
      scrapDropLocalPos: [0, scrapDropLocalY, 0.22],
      setHoldPct(pct) {
        curHold = Math.max(0, Math.min(1, Number(pct) || 0));
        stage1Group.position.z = stage1RestZ - curHold * stage1Travel;
        refreshLed();
      },
      setShearPct(pct) {
        curShear = Math.max(0, Math.min(1, Number(pct) || 0));
        stage2Group.position.z = stage2RestZ - curShear * stage2Travel;
        refreshLed();
      },
      setIonizerOn(on) {
        ionCurtain.visible = Boolean(on);
      },
    };
    pressApi.setHoldPct(Number(p.holdClampPct ?? 0) / 100);
    pressApi.setShearPct(Number(p.shearPunchPct ?? 0) / 100);
    pressApi.setIonizerOn(ionizerInit);

    mountAnchor = new THREE.Group();
    mountAnchor.position.set(0, headCenterY, targetProductZ);
    root.add(mountAnchor);
    root.userData.pressApi = pressApi;
    meta.pressApi = pressApi;
    meta.mountMode = mountMode;
    meta.productVariant = variant;
  } else {
    addBox(root, 0.4, 0.4, 0.4, 0, 0, 0.2, midSteel);
  }

  return { group: root, mountAnchor, meta };
}
