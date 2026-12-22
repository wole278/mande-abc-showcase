import * as THREE from './vendor/three/build/three.module.js';
import { PiadpScene3D } from './js/scene_3d.js?v=1797919196';

const $ = (id) => document.getElementById(id);

// Redirect robot library GLB paths to relative static showcase assets
// so scene_3d.js / project_scene.js / robot_specs.js work unmodified on GitHub Pages.
THREE.DefaultLoadingManager.setURLModifier((url) => {
  if (typeof url === 'string' && url.startsWith('/api/library/robots/')) {
    return './assets/robots/' + url.slice('/api/library/robots/'.length);
  }
  return url;
});

const ENC_MAGIC = 'JSP1';
const BUNDLE_VER = '1797919196';

let scene3d = null;
let rafId = null;
let hudBound = false;
let decryptedBundle = null; // { defaultSceneId, scenes: [{ key, id, tabTitle, tabSubtitle, badge, recipe }] }
let activeSceneId = null;
let isSwitchingScene = false;
let failedUnlockCount = 0;

async function gunzipBytes(u8) {
  if (typeof DecompressionStream !== 'function') {
    throw new Error('当前浏览器版本过低，不支持 WebCrypto/DecompressionStream，请使用最新版 Chrome 或 Edge。');
  }
  const ds = new DecompressionStream('gzip');
  const stream = new Blob([u8]).stream().pipeThrough(ds);
  const ab = await new Response(stream).arrayBuffer();
  return new Uint8Array(ab);
}

function normalizeDecryptedPayload(parsed) {
  // Support both v2 multi-scene bundle and legacy single-recipe payload
  if (parsed && Array.isArray(parsed.scenes) && parsed.scenes.length > 0) {
    return {
      defaultSceneId: parsed.defaultSceneId || parsed.scenes[0].id,
      scenes: parsed.scenes,
    };
  }
  if (parsed && Array.isArray(parsed.entities)) {
    const id = parsed.id || 'default_scene';
    return {
      defaultSceneId: id,
      scenes: [
        {
          key: 'default',
          id,
          tabTitle: parsed.name || '产线仿真方案',
          tabSubtitle: '',
          badge: '方案',
          recipe: parsed,
        },
      ],
    };
  }
  throw new Error('解密后的场景数据格式异常');
}

async function decryptSceneBundle(authCode) {
  const qs = BUNDLE_VER && !BUNDLE_VER.startsWith('__') ? `?v=${encodeURIComponent(BUNDLE_VER)}` : '';
  const resp = await fetch(`./assets/scene.enc${qs}`, { cache: 'no-store' });
  if (!resp.ok) {
    throw new Error(`加密场景包加载失败 (HTTP ${resp.status})`);
  }
  const buf = await resp.arrayBuffer();
  if (buf.byteLength < 36) {
    throw new Error('加密场景包格式损坏');
  }
  const view = new DataView(buf);
  const magic = String.fromCharCode(
    view.getUint8(0),
    view.getUint8(1),
    view.getUint8(2),
    view.getUint8(3),
  );
  if (magic !== ENC_MAGIC) {
    throw new Error('不支持的场景包格式');
  }

  const salt = new Uint8Array(buf, 4, 16);
  const iv = new Uint8Array(buf, 20, 12);
  const iterations = view.getUint32(32, false);
  const ciphertext = new Uint8Array(buf, 36);

  const enc = new TextEncoder();
  const baseKey = await crypto.subtle.importKey(
    'raw',
    enc.encode(authCode),
    { name: 'PBKDF2' },
    false,
    ['deriveKey'],
  );
  const aesKey = await crypto.subtle.deriveKey(
    {
      name: 'PBKDF2',
      salt,
      iterations,
      hash: 'SHA-256',
    },
    baseKey,
    { name: 'AES-GCM', length: 256 },
    false,
    ['decrypt'],
  );

  let plainGzip;
  try {
    const plainBuf = await crypto.subtle.decrypt(
      { name: 'AES-GCM', iv },
      aesKey,
      ciphertext,
    );
    plainGzip = new Uint8Array(plainBuf);
  } catch (_err) {
    throw new Error('口令错误，无法解密三维仿真方案，请核对后重试。');
  }

  const jsonBytes = await gunzipBytes(plainGzip);
  const jsonText = new TextDecoder('utf-8').decode(jsonBytes);
  return normalizeDecryptedPayload(JSON.parse(jsonText));
}

function startRenderLoop() {
  if (rafId !== null) cancelAnimationFrame(rafId);
  const tick = () => {
    rafId = requestAnimationFrame(tick);
    if (scene3d && !isSwitchingScene) {
      scene3d.renderFrame();
    }
  };
  rafId = requestAnimationFrame(tick);
}

function renderSchemeSwitchers() {
  const scenes = decryptedBundle?.scenes || [];
  const bar = $('scheme-switcher-bar');
  const tabsHost = $('scheme-tabs-host');
  if (bar && tabsHost) {
    if (scenes.length > 1) {
      bar.classList.remove('hidden');
      tabsHost.innerHTML = '';
      scenes.forEach((sc, idx) => {
        const btn = document.createElement('button');
        btn.type = 'button';
        btn.role = 'tab';
        btn.dataset.sceneId = sc.id;
        btn.dataset.sceneKey = sc.key || '';
        const isActive = sc.id === activeSceneId;
        btn.setAttribute('aria-selected', isActive ? 'true' : 'false');
        btn.className = `scheme-tab-btn${isActive ? ' active' : ''}`;
        btn.disabled = isSwitchingScene;
        btn.innerHTML = `
          <span class="scheme-tab-head">
            <span>${idx + 1}. ${sc.tabTitle}</span>
            <span class="scheme-tab-badge">${sc.badge || ''}</span>
          </span>
          <span class="scheme-tab-sub">${sc.tabSubtitle || ''}</span>
        `;
        btn.addEventListener('click', () => {
          if (sc.id !== activeSceneId && !isSwitchingScene) {
            void switchToScene(sc.id);
          }
        });
        tabsHost.appendChild(btn);
      });
    } else {
      bar.classList.add('hidden');
    }
  }

  // Keep right-hand HUD plan switcher in sync with bundled schemes
  const swWrap = $('pp-plan-switcher');
  if (swWrap) {
    if (scenes.length > 1) {
      swWrap.classList.remove('hidden');
      swWrap.innerHTML = '';
      for (const sc of scenes) {
        const btn = document.createElement('button');
        btn.type = 'button';
        btn.className = `pp-plan-btn${sc.id === activeSceneId ? ' active' : ''}`;
        btn.disabled = isSwitchingScene;
        btn.innerHTML = `${sc.tabTitle}<small>${sc.tabSubtitle || ''}</small>`;
        btn.addEventListener('click', () => {
          if (sc.id !== activeSceneId && !isSwitchingScene) {
            void switchToScene(sc.id);
          }
        });
        swWrap.appendChild(btn);
      }
    } else {
      swWrap.classList.add('hidden');
    }
  }
}

function setSwitchingVisual(flag) {
  isSwitchingScene = flag;
  $('scheme-loading-pill')?.classList.toggle('hidden', !flag);
  renderSchemeSwitchers();
}

function renderPickPlaceHudSnapshot(snap) {
  const hud = $('pick-place-sim-hud');
  if (!hud || !snap?.active) {
    hud?.classList.add('hidden');
    return;
  }

  const titleEl = $('pp-sim-title');
  if (titleEl) titleEl.textContent = `🤖 ${snap.planTitle}`;

  const badgeEl = $('pp-sim-badge');
  if (badgeEl) {
    badgeEl.textContent = snap.playing ? `运行中 ${snap.speedMultiplier}×` : '已暂停';
  }

  const playBtn = $('btn-pp-play');
  if (playBtn) {
    playBtn.textContent = snap.playing ? '⏸ 暂停仿真' : '▶ 启动产线仿真';
  }

  const beltSel = $('pp-belt-speed-sel');
  if (beltSel) {
    beltSel.classList.toggle('hidden', snap.mode !== 'multi_cell_rotary');
  }
  if (beltSel && document.activeElement !== beltSel && Number.isFinite(Number(snap.beltSpeedMS))) {
    const valStr = String(Number(Number(snap.beltSpeedMS).toFixed(2)));
    if (Array.from(beltSel.options).some((opt) => opt.value === valStr)) {
      beltSel.value = valStr;
    }
  }

  const flipBtn = $('btn-pp-flip-next');
  if (flipBtn) {
    if (snap.mode === 'multi_cell_rotary') {
      flipBtn.textContent = snap.forceNextNg
        ? '✓ 下件检出NG'
        : (snap.isDualProductUnit ? '🔍 注入外观NG' : '🔍 注入NG检测');
      flipBtn.title = snap.isDualProductUnit
        ? '注入下一件正/背面外观缺陷 NG（划痕/颗粒/气泡，直接分拣入废料箱）'
        : '注入下一件双面视觉检测 NG（将分拣入废料箱）';
    } else {
      flipBtn.textContent = snap.forceNextFlipped ? '✓ 下件已设反转' : '🔄 测试反转';
      flipBtn.title = '强制下一个目标透明件上下反转以演示翻转校正台';
    }
  }

  // Dual-product exemplar cell: flipped-as-scrap trigger + quick-change fixture preset selector
  const flipScrapBtn = $('btn-pp-flipped-scrap');
  if (flipScrapBtn) {
    if (snap.isDualProductUnit) {
      flipScrapBtn.classList.remove('hidden');
      flipScrapBtn.textContent = snap.forceNextFlipped ? '✓ 下件反面直弃' : '♻ 注入反面废料';
    } else {
      flipScrapBtn.classList.add('hidden');
    }
  }

  const qcSel = $('pp-quick-change-sel');
  if (qcSel) {
    if (snap.isDualProductUnit && Array.isArray(snap.quickChangePresets) && snap.quickChangePresets.length) {
      const sig = snap.quickChangePresets.map((p) => p.key).join('|');
      if (qcSel.dataset.presetSig !== sig) {
        qcSel.dataset.presetSig = sig;
        qcSel.innerHTML = snap.quickChangePresets
          .map((p) => `<option value="${p.key}">🔧 快换：${p.label}</option>`)
          .join('');
      }
      if (snap.activeQuickChangeKey && document.activeElement !== qcSel) {
        qcSel.value = snap.activeQuickChangeKey;
      }
      qcSel.classList.remove('hidden');
    } else {
      qcSel.classList.add('hidden');
    }
  }

  const demoFullBtn = $('btn-pp-demo-full');
  if (demoFullBtn) {
    demoFullBtn.classList.toggle('hidden', snap.mode !== 'multi_cell_rotary');
    demoFullBtn.textContent = '📦 换空箱视觉锁位';
  }

  const physEl = $('pp-physics-bar');
  if (physEl && snap.physicsStats) {
    const ph = snap.physicsStats;
    physEl.classList.remove('hidden', 'ok', 'warn');
    if (ph.collisionFault) {
      physEl.classList.add('warn');
      physEl.innerHTML = `⛔ <b>${ph.collisionFault}</b> · 请排查干涉障碍物后复位`;
    } else {
      const outflow = ph.recirculatedParts || 0;
      physEl.classList.add(outflow > 0 ? 'warn' : 'ok');
      const linkTag = '🟢240Hz伺服';
      const vfdPct = Math.round((ph.vfdScale ?? 1) * 100);
      const beltSpd = Number(ph.beltSpeedMS ?? ph.liveBeltSpeedMS ?? 0);
      const isFixedBelt = Boolean(ph.fixedBeltSpeed || ((ph.vfdScale ?? 1) >= 0.999 && snap.fixedBeltSpeed));
      const vfdTag = isFixedBelt
        ? `🟢恒速皮带 ${beltSpd.toFixed(2)}m/s (无停线随动)`
        : (ph.vfdHolding
          ? `🟡VFD同步等待(${vfdPct}%·${ph.vfdHoldReason || '节拍对齐'})`
          : `🟢皮带 ${Number(ph.liveBeltSpeedMS ?? beltSpd).toFixed(2)}m/s(${vfdPct}%)`);
      const ctTag = ph.avgCellTaktSec > 0 ? ` · 实测节拍 <b>${ph.avgCellTaktSec}s/模</b> (${ph.liveThroughputPcsH}pcs/h)` : '';
      physEl.innerHTML = `${linkTag} · ${vfdTag} · 跟随拾取 <b>${ph.trackedPicks || 0}</b> · 流出未处理 <b>${outflow}</b> · 实时侵入 <b>${ph.livePenetrations || 0}</b>${ctTag}`;
    }
  }

  const andonEl = $('pp-andon-banner');
  if (andonEl) {
    const alerting = (snap.cells || []).filter((c) => c.andonFullAlert);
    if (alerting.length) {
      andonEl.classList.remove('hidden');
      const names = alerting.map((c) => `${c.key}工位(${c.maxLayers}层×${c.perLayer}=${c.boxCapacity}件)`).join('、');
      andonEl.innerHTML = `<div class="row-between" style="gap:6px;"><span>🚨 <b>安灯提示 · 满箱告警</b>：${names} 请人工换箱</span><button type="button" class="btn btn-primary btn-sm" id="btn-pp-andon-ack">✅ 换空箱复位</button></div>`;
      $('btn-pp-andon-ack')?.addEventListener('click', () => {
        scene3d?.projectScene?.pickPlaceSim?.acknowledgeFullBoxSwap?.();
      });
    } else {
      andonEl.classList.add('hidden');
    }
  }

  const stagesEl = $('pp-live-stages');
  if (stagesEl && snap.mode === 'multi_cell_rotary' && Array.isArray(snap.cells)) {
    const lines = snap.cells.map((c) => {
      const stepDegTxt = c.rotaryStepDeg ? `${c.rotaryStepDeg}°` : '120°';
      const pressTag = c.pressLabel ? `⚡${c.pressLabel}` : '⚡位2双级冲切';
      const rotTag = c.rotaryIndexing ? `🔄${stepDegTxt}分度中` : (c.pressStatus === 'active' ? pressTag : `位锁定 ${c.rotaryDeg}°`);
      const lampTag = c.andonFullAlert ? '🚨满箱安灯' : '🟢运行';
      const ctTxt = c.measuredCtSec > 0
        ? (c.upstreamTaktSec ? `单元${c.measuredCtSec}s / 上游${c.upstreamTaktSec}s` : `${c.measuredCtSec}s/模`)
        : (c.upstreamTaktSec ? `上游${c.upstreamTaktSec}s/模` : '测算中');
      const swatch = `<span style="display:inline-block;width:8px;height:8px;border-radius:50%;background:${c.accentColor || '#38bdf8'};margin-right:4px;"></span>`;
      const matTag = c.isDualProductChannel
        ? (c.materialFinish === 'opaque' ? ' [不透明]' : ' [透明]')
        : '';
      const curLayer = Math.min((c.layer ?? 0) + 1, c.maxLayers || 3);
      const maxLayers = c.maxLayers || 3;
      const perLayer = c.perLayer || 8;
      const lockTxt = c.cartonLockTxt ? ` · ${c.cartonLockTxt}` : '';
      const packTxt = `箱 ${c.inBoxCount}/${c.boxCapacity}件 (第${curLayer}/${maxLayers}层 · 本层${c.placedInLayer ?? 0}/${perLayer} · 棉${c.foamSheetsPlaced ?? 0}张)${lockTxt}`;
      const defNote = c.lastDefectType ? `(${c.lastDefectType})` : '';
      const visionTxt = `正背双检 OK:${c.visionOkCount ?? 0}/NG:${c.visionNgCount ?? 0}${defNote}`;
      const camTxt = c.beltCamStatus || c.sensorStatus || '待料';
      return `<div>${swatch}<b>[${c.modelName || c.key}${matTag}] ${lampTag}</b> · ${packTxt} · 节拍 ${ctTxt} · 在途 ${c.inFlightCount || 0} · ${rotTag} · ${visionTxt}<br/><span class="muted">${camTxt} | R1: ${c.r1Stage} | R2: ${c.r2Stage}</span></div>`;
    });
    stagesEl.innerHTML = lines.join('');
  }

  const metEl = $('pp-live-metrics');
  if (metEl && snap.boxState) {
    const bs = snap.boxState;
    const totalBoxes = bs.fullBoxesCompleted ?? (snap.cells || []).reduce((acc, c) => acc + (c.fullBoxesCompleted || 0), 0);
    const packLabel = snap.isDualProductUnit
      ? `双产品分箱实装 (${bs.maxLayers || 3}层×${bs.perLayer || 8}=${bs.boxCapacity || 24}件/箱)`
      : `ABC分层实装箱 (${bs.maxLayers || 3}层×${bs.perLayer || 8}=${bs.boxCapacity || 24}件/箱)`;
    const ngLabel = snap.isDualProductUnit
      ? `正背视觉检测(划痕/颗粒/气泡 · 反面直弃${bs.flippedScrapCount ?? 0}) / 冲切排废 ${bs.scrapCount} 模`
      : `双面视觉检测 / 冲切排废 ${bs.scrapCount} 模`;
    metEl.innerHTML = `
      <div class="pp-metric-chip"><b>${bs.totalPacked} 件</b><span>${packLabel}</span></div>
      <div class="pp-metric-chip"><b>${bs.foamSheetsPlaced} 张</b><span>吸铺珍珠棉隔垫 / 满箱 ${totalBoxes} 箱</span></div>
      <div class="pp-metric-chip"><b>OK ${bs.visionOkCount ?? 0} / NG ${bs.visionNgCount ?? 0}</b><span>${ngLabel}</span></div>
    `;
  }

  const audBox = $('pp-audit-box');
  if (audBox) {
    if (snap.audit) {
      const a = snap.audit;
      audBox.classList.remove('hidden', 'ok', 'warn');
      audBox.classList.add(a.ok ? 'ok' : 'warn');
      audBox.innerHTML = `
        <div><b>${a.ok ? '✅ 实测通过' : '⚠ 存在告警'}</b> · IK 收敛 <b>${a.ikOkCount}/${a.ikTotalCount}</b> (最大误差 ${a.maxIkErrMm} mm) · Dual-BVH 碰撞 <b>${a.collisionCount}</b> 次</div>
        <div>双面视觉恒速节拍 <b>${a.ctNormalS}s/模</b> · 综合理论产能 <b>${a.throughputPcsH} 件/h</b></div>
        <div>工位占地：沿皮带 <b>${(a.footprintMm[0] / 1000).toFixed(2)} m</b> × 进深 <b>${(a.footprintMm[1] / 1000).toFixed(2)} m</b></div>
      `;
    } else {
      audBox.classList.add('hidden');
    }
  }

  const cmpEl = $('pp-compare-table-wrap');
  const renderSig = `${activeSceneId || ''}:${snap.planKey || ''}`;
  if (cmpEl && Array.isArray(snap.comparison?.rows) && cmpEl.dataset.renderedKey !== renderSig) {
    cmpEl.dataset.renderedKey = renderSig;
    const p0 = snap.comparison?.plans?.[0];
    const p1 = snap.comparison?.plans?.[1];
    const h1 = p0?.label || '方案A';
    const h2 = p1?.label || '方案B';
    const c1 = snap.planKey === p0?.key ? 'col-active' : '';
    const c2 = snap.planKey === p1?.key ? 'col-active' : '';
    const rowsHtml = snap.comparison.rows
      .map((r) => `<tr><td>${r.metric}</td><td class="${c1}">${r.plan1}</td><td class="${c2}">${r.plan2}</td></tr>`)
      .join('');
    cmpEl.innerHTML = `
      <table>
        <thead><tr><th>对比维度</th><th class="${c1}">${h1}</th><th class="${c2}">${h2}</th></tr></thead>
        <tbody>${rowsHtml}</tbody>
      </table>
    `;
  }
}

function fitOverviewCamera() {
  if (!scene3d?.projectScene?.root) {
    scene3d?.resetCamera?.();
    return;
  }
  const box = new THREE.Box3().setFromObject(scene3d.projectScene.root);
  if (box.isEmpty()) {
    scene3d.resetCamera();
    return;
  }
  const center = new THREE.Vector3();
  const size = new THREE.Vector3();
  box.getCenter(center);
  box.getSize(size);
  const radius = Math.max(size.length() * 0.5, 1.5);
  // Shift target slightly right so the full workcell sits cleanly left of the floating HUD
  const target = new THREE.Vector3(center.x + radius * 0.14, center.y - size.y * 0.08, center.z);
  scene3d.controls.maxDistance = Math.max(18, radius * 4.5);
  scene3d.controls.target.copy(target);
  scene3d.camera.position.set(
    target.x - radius * 0.82,
    target.y + radius * 0.72,
    target.z + radius * 1.12,
  );
  scene3d.controls.update();
}

function bindHudControlsOnce() {
  if (hudBound) return;
  hudBound = true;

  $('btn-pp-collapse')?.addEventListener('click', () => {
    const box = $('pick-place-sim-hud');
    if (!box) return;
    const collapsed = box.classList.toggle('collapsed');
    const btn = $('btn-pp-collapse');
    if (btn) btn.textContent = collapsed ? '+' : '−';
  });

  $('btn-pp-play')?.addEventListener('click', () => {
    const sim = scene3d?.projectScene?.pickPlaceSim;
    if (!sim?.active) return;
    sim.setSpeedMultiplier(Number($('pp-speed-sel')?.value || 2));
    if (sim.playing) sim.pause();
    else sim.start();
    renderPickPlaceHudSnapshot(sim.getHudSnapshot());
  });

  $('btn-pp-reset')?.addEventListener('click', () => {
    const sim = scene3d?.projectScene?.pickPlaceSim;
    if (!sim?.active) return;
    sim.resetSimulation();
    renderPickPlaceHudSnapshot(sim.getHudSnapshot());
  });

  $('pp-speed-sel')?.addEventListener('change', (e) => {
    const sim = scene3d?.projectScene?.pickPlaceSim;
    if (sim?.active) {
      sim.setSpeedMultiplier(Number(e.target.value) || 2);
      renderPickPlaceHudSnapshot(sim.getHudSnapshot());
    }
  });

  $('pp-belt-speed-sel')?.addEventListener('change', (e) => {
    const sim = scene3d?.projectScene?.pickPlaceSim;
    if (sim?.active) {
      sim.setBeltSpeedMS?.(parseFloat(e.target.value) || 0.10);
      renderPickPlaceHudSnapshot(sim.getHudSnapshot());
    }
  });

  $('btn-pp-flip-next')?.addEventListener('click', () => {
    const sim = scene3d?.projectScene?.pickPlaceSim;
    if (!sim?.active) return;
    sim.triggerNextVisionNg?.();
    renderPickPlaceHudSnapshot(sim.getHudSnapshot());
  });

  $('btn-pp-flipped-scrap')?.addEventListener('click', () => {
    const sim = scene3d?.projectScene?.pickPlaceSim;
    if (!sim?.active) return;
    sim.triggerNextFlippedScrap?.();
    renderPickPlaceHudSnapshot(sim.getHudSnapshot());
  });

  $('pp-quick-change-sel')?.addEventListener('change', async (e) => {
    const sim = scene3d?.projectScene?.pickPlaceSim;
    if (!sim?.active || isSwitchingScene) return;
    await sim.switchQuickChangePair?.(e.target.value);
    renderPickPlaceHudSnapshot(sim.getHudSnapshot());
  });

  $('btn-pp-demo-full')?.addEventListener('click', () => {
    const sim = scene3d?.projectScene?.pickPlaceSim;
    if (!sim?.active) return;
    if (typeof sim.triggerCartonSwapAndRelock === 'function') {
      sim.triggerCartonSwapAndRelock();
    } else {
      sim.triggerDemoNearFullBox?.();
    }
    if (!sim.playing) {
      sim.setSpeedMultiplier(Number($('pp-speed-sel')?.value || 2));
      sim.start();
    }
    renderPickPlaceHudSnapshot(sim.getHudSnapshot());
  });

  $('btn-pp-audit')?.addEventListener('click', () => {
    const sim = scene3d?.projectScene?.pickPlaceSim;
    if (!sim?.active) return;
    sim.runEngineeringAudit();
    renderPickPlaceHudSnapshot(sim.getHudSnapshot());
  });

  $('btn-reset-view')?.addEventListener('click', () => {
    fitOverviewCamera();
  });

  $('btn-lock-exit')?.addEventListener('click', () => {
    window.location.reload();
  });
}

async function switchToScene(targetIdOrKey) {
  if (!decryptedBundle?.scenes?.length || !scene3d) return;
  const entry =
    decryptedBundle.scenes.find((s) => s.id === targetIdOrKey || s.key === targetIdOrKey) ||
    decryptedBundle.scenes[0];
  if (!entry) return;
  if (isSwitchingScene) return;

  setSwitchingVisual(true);
  try {
    // Pause and detach active simulation before tearing down scene meshes
    const oldSim = scene3d.projectScene?.pickPlaceSim;
    if (oldSim) {
      oldSim.onStateChange = null;
      oldSim.stop();
      oldSim.active = false;
    }

    // Clear stale per-scene HUD artifacts
    const cmpEl = $('pp-compare-table-wrap');
    if (cmpEl) {
      cmpEl.dataset.renderedKey = '';
      cmpEl.innerHTML = '';
    }
    const qcSel = $('pp-quick-change-sel');
    if (qcSel) {
      qcSel.dataset.presetSig = '';
      qcSel.classList.add('hidden');
    }
    $('btn-pp-flipped-scrap')?.classList.add('hidden');
    $('pp-audit-box')?.classList.add('hidden');
    $('pp-andon-banner')?.classList.add('hidden');

    activeSceneId = entry.id;
    document.title = `${entry.recipe?.name || entry.tabTitle} · 三维仿真演示`;

    await scene3d.projectScene.loadRecipe(entry.recipe);
    scene3d.projectScene.selectEntity(null, { silent: true });
    scene3d.resize();
    fitOverviewCamera();

    const sim = scene3d.projectScene.pickPlaceSim;
    if (sim?.active) {
      sim.onStateChange = () => {
        if (!isSwitchingScene) renderPickPlaceHudSnapshot(sim.getHudSnapshot());
      };
      sim.setSpeedMultiplier(Number($('pp-speed-sel')?.value || 2));
      sim.start();
      $('pick-place-sim-hud')?.classList.remove('hidden');
      renderPickPlaceHudSnapshot(sim.getHudSnapshot());
    } else {
      $('pick-place-sim-hud')?.classList.add('hidden');
    }
  } finally {
    setSwitchingVisual(false);
  }
}

async function launchShowcase(bundle, initialSceneParam) {
  decryptedBundle = bundle;
  $('auth-gate').classList.add('hidden');
  $('showcase-root').classList.remove('hidden');

  const hostEl = $('viewport-host');
  scene3d = new PiadpScene3D(hostEl);
  scene3d.setStageMode('project_scene');
  window.addEventListener('resize', () => scene3d?.resize());

  bindHudControlsOnce();
  startRenderLoop();

  const initialTarget = initialSceneParam || bundle.defaultSceneId || bundle.scenes[0]?.id;
  await switchToScene(initialTarget);
}

function showAuthError(msg) {
  const errEl = $('auth-error');
  if (!errEl) return;
  errEl.textContent = msg;
  errEl.classList.remove('hidden');
}

function clearAuthError() {
  const errEl = $('auth-error');
  if (!errEl) return;
  errEl.textContent = '';
  errEl.classList.add('hidden');
}

async function handleUnlock(code, initialSceneParam) {
  const trimmed = String(code || '').trim();
  if (!trimmed) {
    showAuthError('请输入访问口令');
    return;
  }
  clearAuthError();
  const btn = $('auth-submit-btn');
  if (btn) {
    btn.disabled = true;
    btn.textContent = '正在本地解密并载入三维产线…';
  }
  try {
    const bundle = await decryptSceneBundle(trimmed);
    failedUnlockCount = 0;
    await launchShowcase(bundle, initialSceneParam);
  } catch (err) {
    failedUnlockCount += 1;
    const waitSec = failedUnlockCount >= 3 ? Math.min(8, 2 ** (failedUnlockCount - 2)) : 0;
    const baseMsg = err?.message || '解密失败，请核对访问口令';
    showAuthError(waitSec > 0 ? `${baseMsg}（请 ${waitSec} 秒后重试）` : baseMsg);
    if (btn) {
      if (waitSec > 0) {
        btn.textContent = `请稍候 (${waitSec}s)…`;
        window.setTimeout(() => {
          btn.disabled = false;
          btn.textContent = '验证口令并进入仿真';
        }, waitSec * 1000);
      } else {
        btn.disabled = false;
        btn.textContent = '验证口令并进入仿真';
      }
    }
  }
}

document.addEventListener('DOMContentLoaded', () => {
  const form = $('auth-form');
  const input = $('auth-code-input');
  const eyeBtn = $('btn-toggle-eye');

  eyeBtn?.addEventListener('click', () => {
    if (!input) return;
    const show = input.type === 'password';
    input.type = show ? 'text' : 'password';
    eyeBtn.textContent = show ? '🙈' : '👁';
  });

  const params = new URLSearchParams(window.location.search);
  const urlCode = params.get('code');
  const urlScene = params.get('scene') || '';

  form?.addEventListener('submit', (ev) => {
    ev.preventDefault();
    handleUnlock(input?.value || '', urlScene);
  });

  // Optional ?code= query parameter prefill (never auto-stored in repo)
  if (urlCode && input) {
    input.value = urlCode;
    try {
      window.history.replaceState({}, document.title, window.location.pathname);
    } catch (_e) {
      // ignore
    }
    handleUnlock(urlCode, urlScene);
  } else {
    input?.focus();
  }
});
